/*
 * PicoRuby USB-MIDI Host - reference USB Host driver (ESP-IDF)
 *
 * Owns the USB Host enumeration / class-driver loop so the host
 * application only has to call USB_MIDI_HOST_start_driver() at boot.
 * Plugging a USB-MIDI device into the host port now drives all the way
 * up to the ring buffer / TX queue exposed in usb_midi_host.c without
 * the application writing any USB-Host code itself.
 *
 * Originally lived in midori's main/usb_midi_host.c; moved here as
 * Phase 5a-2 of the picoruby-midi standardization plan.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_err.h"
#include "usb/usb_host.h"

#include "../../include/usb_midi_host.h"
#include "midi_transport.h"   /* picoruby-midi_transport */

static const char *TAG = "USB_HOST_DRV";

/* Run the host port at Full Speed only (see USB_MIDI_HOST_start_driver).
 * -1: the USB Host Library has no such mode (ESP-IDF's own, before esp-usb
 * 1.6.0) */
#ifndef USB_MIDI_HOST_FSLS_ONLY
#define USB_MIDI_HOST_FSLS_ONLY 1
#endif

/* ============================================================================
 * Class-driver task state machine
 *
 * One entry per device being enumerated or in use. Several devices come
 * through a hub: each entry runs its own actions, and a MIDI device takes a
 * slot of the bridge layer (usb_midi_host.c) with its own buffers and
 * transport bit. Other devices are closed once they are found not to be MIDI.
 * ============================================================================ */

#define CLIENT_NUM_EVENT_MSG     8
#define MAX_ENTRIES              USB_MIDI_HOST_MAX_DEVICES
/* New devices waiting for an entry (a hub may bring several at once) */
#define MAX_PENDING              8

#define ACTION_OPEN_DEV          0x01
#define ACTION_GET_DEV_INFO      0x02
#define ACTION_GET_DEV_DESC      0x04
#define ACTION_GET_CONFIG_DESC   0x08
#define ACTION_GET_STR_DESC      0x10
#define ACTION_CHECK_MIDI        0x20
#define ACTION_SETUP_MIDI        0x40
#define ACTION_CLOSE_DEV         0x100
#define ACTION_EXIT              0x200

typedef struct {
    usb_host_client_handle_t client_hdl;
    uint8_t dev_addr;                 /* 0: the entry is free */
    usb_device_handle_t dev_hdl;
    uint32_t actions;
    uint8_t midi_in_ep;
    uint8_t midi_out_ep;
    uint16_t midi_in_mps;
    uint16_t midi_out_mps;
    bool is_midi_device;
    uint8_t num_interfaces;
    int slot;                         /* Bridge slot, -1 until MIDI is set up */
    uint32_t claimed;                 /* Interfaces claimed (bit = bInterfaceNumber) */
    uint8_t alt[32];                  /* Their alternate settings */
    usb_transfer_t *in_transfer;      /* MIDI IN (single outstanding transfer) */
    volatile bool tx_pending;
    uint32_t tx_pending_since;
} class_driver_t;

typedef struct {
    usb_host_client_handle_t client_hdl;
    class_driver_t devs[MAX_ENTRIES];
    uint8_t pending[MAX_PENDING];
    int num_pending;
} host_driver_t;

#define TX_PENDING_TIMEOUT_MS 500

/* One OUT transfer carries up to this many bytes of the TX queue (16
 * USB-MIDI packets: a full-speed bulk packet), so a chord leaves in one go
 * instead of a packet a frame */
#define TX_BATCH_BYTES 64

/* The class driver waits for client events (and kicks from senders) at
 * most this long: what else it does -- the OUT transfer's timeout -- can
 * wait that long */
#define CLIENT_WAIT_MS 20

/* Above the UI task (the main task, 1), whose drawing would otherwise hold
 * the sends up a tick at a time; it blocks between events */
#define CLASS_TASK_PRIORITY 5

/* Lifecycle */
static TaskHandle_t      g_class_task = NULL;
static TaskHandle_t      g_lib_task   = NULL;
static volatile bool     g_running    = false;
/* The class driver's client while it is registered: senders unblock it */
static usb_host_client_handle_t volatile g_client_hdl = NULL;

/* Forward declarations */
static void midi_in_transfer_callback(usb_transfer_t *transfer);

/* ----------------------------------------------------------------------------
 * Per-action handlers
 * -------------------------------------------------------------------------- */

static class_driver_t *entry_of_hdl(host_driver_t *drv, usb_device_handle_t hdl)
{
    for (int i = 0; i < MAX_ENTRIES; i++) {
        if (drv->devs[i].dev_addr != 0 && drv->devs[i].dev_hdl == hdl) return &drv->devs[i];
    }
    return NULL;
}

static void client_event_callback(const usb_host_client_event_msg_t *event_msg, void *arg)
{
    host_driver_t *drv = (host_driver_t *)arg;
    ESP_LOGI(TAG, "client_event_callback called - Event: %d", event_msg->event);
    switch (event_msg->event) {
        case USB_HOST_CLIENT_EVENT_NEW_DEV:
            /* Opened from the task loop, as an entry frees up */
            if (drv->num_pending < MAX_PENDING) {
                drv->pending[drv->num_pending++] = event_msg->new_dev.address;
            } else {
                ESP_LOGW(TAG, "Too many new devices at once - ignoring address %d",
                         event_msg->new_dev.address);
            }
            break;
        case USB_HOST_CLIENT_EVENT_DEV_GONE: {
            class_driver_t *dev = entry_of_hdl(drv, event_msg->dev_gone.dev_hdl);
            ESP_LOGI(TAG, "USB_HOST_CLIENT_EVENT_DEV_GONE received (dev_hdl: %p, %s)",
                     event_msg->dev_gone.dev_hdl, dev ? "ours" : "not ours");
            if (dev != NULL) {
                dev->actions |= ACTION_CLOSE_DEV;
            }
            break;
        }
        default:
            break;
    }
}

/* Start the pending new devices on free entries */
static void take_pending(host_driver_t *drv)
{
    while (drv->num_pending > 0) {
        class_driver_t *dev = NULL;
        for (int i = 0; i < MAX_ENTRIES; i++) {
            if (drv->devs[i].dev_addr == 0) {
                dev = &drv->devs[i];
                break;
            }
        }
        if (dev == NULL) return;   /* Waits for an entry to close */
        uint8_t addr = drv->pending[0];
        drv->num_pending--;
        memmove(drv->pending, drv->pending + 1, (size_t)drv->num_pending);
        memset(dev, 0, sizeof(*dev));
        dev->client_hdl = drv->client_hdl;
        dev->dev_addr = addr;
        dev->slot = -1;
        dev->actions = ACTION_OPEN_DEV;
    }
}

/* A step that failed (the device went away mid-enumeration, typically):
 * give the entry up. */
static bool step_failed(class_driver_t *driver_obj, esp_err_t err, const char *what)
{
    if (err == ESP_OK) return false;
    ESP_LOGW(TAG, "Device at address %d: %s failed: %s", driver_obj->dev_addr, what,
             esp_err_to_name(err));
    driver_obj->actions = ACTION_CLOSE_DEV;
    return true;
}

static void action_open_dev(class_driver_t *driver_obj)
{
    assert(driver_obj->dev_addr != 0);
    ESP_LOGI(TAG, "Opening device at address %d", driver_obj->dev_addr);
    driver_obj->actions &= ~ACTION_OPEN_DEV;
    if (step_failed(driver_obj, usb_host_device_open(driver_obj->client_hdl, driver_obj->dev_addr,
                                                     &driver_obj->dev_hdl), "open")) {
        driver_obj->dev_hdl = NULL;
        return;
    }
    driver_obj->actions |= ACTION_GET_DEV_INFO;
}

static void action_get_info(class_driver_t *driver_obj)
{
    assert(driver_obj->dev_hdl != NULL);
    ESP_LOGI(TAG, "Getting device information");
    usb_device_info_t dev_info;
    driver_obj->actions &= ~ACTION_GET_DEV_INFO;
    if (step_failed(driver_obj, usb_host_device_info(driver_obj->dev_hdl, &dev_info), "info")) return;
    ESP_LOGI(TAG, "\t%s speed",
             (dev_info.speed == USB_SPEED_LOW) ? "Low" :
             (dev_info.speed == USB_SPEED_FULL) ? "Full" : "High");
    ESP_LOGI(TAG, "\tbConfigurationValue %d", dev_info.bConfigurationValue);
    driver_obj->actions |= ACTION_GET_DEV_DESC;
}

static void action_get_dev_desc(class_driver_t *driver_obj)
{
    assert(driver_obj->dev_hdl != NULL);
    ESP_LOGI(TAG, "Getting device descriptor");
    const usb_device_desc_t *dev_desc;
    driver_obj->actions &= ~ACTION_GET_DEV_DESC;
    if (step_failed(driver_obj, usb_host_get_device_descriptor(driver_obj->dev_hdl, &dev_desc),
                    "device descriptor")) return;
    usb_print_device_descriptor(dev_desc);
    driver_obj->actions |= ACTION_GET_CONFIG_DESC;
}

static void action_get_config_desc(class_driver_t *driver_obj)
{
    assert(driver_obj->dev_hdl != NULL);
    ESP_LOGI(TAG, "Getting config descriptor");
    const usb_config_desc_t *config_desc;
    driver_obj->actions &= ~ACTION_GET_CONFIG_DESC;
    if (step_failed(driver_obj, usb_host_get_active_config_descriptor(driver_obj->dev_hdl, &config_desc),
                    "config descriptor")) return;
    usb_print_config_descriptor(config_desc, NULL);
    driver_obj->actions |= ACTION_GET_STR_DESC;
}

static void action_get_str_desc(class_driver_t *driver_obj)
{
    assert(driver_obj->dev_hdl != NULL);
    usb_device_info_t dev_info;
    driver_obj->actions &= ~ACTION_GET_STR_DESC;
    if (step_failed(driver_obj, usb_host_device_info(driver_obj->dev_hdl, &dev_info), "info")) return;
    if (dev_info.str_desc_manufacturer) {
        ESP_LOGI(TAG, "Getting manufacturer string descriptor");
        usb_print_string_descriptor(dev_info.str_desc_manufacturer);
    }
    if (dev_info.str_desc_product) {
        ESP_LOGI(TAG, "Getting product string descriptor");
        usb_print_string_descriptor(dev_info.str_desc_product);
    }
    if (dev_info.str_desc_serial_num) {
        ESP_LOGI(TAG, "Getting serial number string descriptor");
        usb_print_string_descriptor(dev_info.str_desc_serial_num);
    }
    driver_obj->actions |= ACTION_CHECK_MIDI;
}

static void action_check_midi(class_driver_t *driver_obj)
{
    assert(driver_obj->dev_hdl != NULL);
    ESP_LOGI(TAG, "Checking if device is MIDI device");
    driver_obj->actions &= ~ACTION_CHECK_MIDI;

    const usb_device_desc_t *dev_desc;
    if (step_failed(driver_obj, usb_host_get_device_descriptor(driver_obj->dev_hdl, &dev_desc),
                    "device descriptor")) return;

    const usb_config_desc_t *config_desc;
    if (step_failed(driver_obj, usb_host_get_active_config_descriptor(driver_obj->dev_hdl, &config_desc),
                    "config descriptor")) return;

    bool is_midi_device = false;

    /* Look for an Audio (0x01) interface with MIDI Streaming (0x03)
     * subclass; works on both pure-MIDI and composite devices. */
    ESP_LOGI(TAG, "Scanning interfaces for MIDI streaming...");
    ESP_LOGI(TAG, "Number of interfaces: %d", config_desc->bNumInterfaces);

    for (int intf_num = 0; intf_num < config_desc->bNumInterfaces; intf_num++) {
        int offset = 0;
        const usb_intf_desc_t *intf_desc =
            usb_parse_interface_descriptor(config_desc, intf_num, 0, &offset);
        if (intf_desc != NULL) {
            ESP_LOGI(TAG, "Interface %d: Class=0x%02x, SubClass=0x%02x, Protocol=0x%02x",
                     intf_desc->bInterfaceNumber,
                     intf_desc->bInterfaceClass,
                     intf_desc->bInterfaceSubClass,
                     intf_desc->bInterfaceProtocol);

            if (intf_desc->bInterfaceClass == 0x01 &&
                intf_desc->bInterfaceSubClass == 0x03) {
                ESP_LOGI(TAG, "MIDI streaming interface found!");
                is_midi_device = true;
                break;
            }
        }
    }

    if (is_midi_device) {
        ESP_LOGI(TAG, "*** MIDI DEVICE DETECTED ***");
        ESP_LOGI(TAG, "Vendor ID: 0x%04x, Product ID: 0x%04x",
                 dev_desc->idVendor, dev_desc->idProduct);
        driver_obj->slot = USB_MIDI_HOST_pick_slot(dev_desc->idVendor, dev_desc->idProduct);
        if (driver_obj->slot < 0) {
            ESP_LOGW(TAG, "No free MIDI device slot (%d in use) - ignoring this device",
                     USB_MIDI_HOST_MAX_DEVICES);
            driver_obj->actions |= ACTION_CLOSE_DEV;
            return;
        }
        ESP_LOGI(TAG, "MIDI device slot %d (transport 0x%04X)",
                 driver_obj->slot, (unsigned)USB_MIDI_HOST_dev_bit(driver_obj->slot));
        driver_obj->is_midi_device = true;
        driver_obj->actions |= ACTION_SETUP_MIDI;
    } else {
        ESP_LOGI(TAG, "Device is not a MIDI device");
        ESP_LOGI(TAG, "Device class: 0x%02x, Subclass: 0x%02x",
                 dev_desc->bDeviceClass, dev_desc->bDeviceSubClass);
        driver_obj->actions |= ACTION_CLOSE_DEV;
    }
}

/* --- Standard requests (no data stage) on the default pipe ---
 * Run from the class driver task, which keeps handling client events while
 * it waits (that is where the callback runs). One at a time, so the state is
 * static: a request that times out is freed by its callback when it ends. */
static struct {
    volatile bool done;
    volatile bool abandoned;
} s_ctrl;

static void ctrl_transfer_callback(usb_transfer_t *transfer)
{
    s_ctrl.done = true;
    if (s_ctrl.abandoned) {
        s_ctrl.abandoned = false;
        usb_host_transfer_free(transfer);
    }
}

static esp_err_t control_request(class_driver_t *driver_obj, uint8_t bmRequestType,
                                 uint8_t bRequest, uint16_t wValue, uint16_t wIndex)
{
    if (s_ctrl.abandoned) return ESP_ERR_INVALID_STATE;   /* The last one never ended */
    usb_transfer_t *transfer;
    esp_err_t ret = usb_host_transfer_alloc(sizeof(usb_setup_packet_t), 0, &transfer);
    if (ret != ESP_OK) return ret;
    usb_setup_packet_t *setup = (usb_setup_packet_t *)transfer->data_buffer;
    setup->bmRequestType = bmRequestType;
    setup->bRequest = bRequest;
    setup->wValue = wValue;
    setup->wIndex = wIndex;
    setup->wLength = 0;
    transfer->num_bytes = sizeof(usb_setup_packet_t);
    transfer->device_handle = driver_obj->dev_hdl;
    transfer->bEndpointAddress = 0;
    transfer->callback = ctrl_transfer_callback;
    transfer->context = NULL;
    transfer->timeout_ms = 500;

    s_ctrl.done = false;
    ret = usb_host_transfer_submit_control(driver_obj->client_hdl, transfer);
    if (ret != ESP_OK) {
        usb_host_transfer_free(transfer);
        return ret;
    }
    TickType_t start = xTaskGetTickCount();
    while (!s_ctrl.done && (xTaskGetTickCount() - start) < pdMS_TO_TICKS(500)) {
        usb_host_client_handle_events(driver_obj->client_hdl, pdMS_TO_TICKS(10));
    }
    if (!s_ctrl.done) {
        s_ctrl.abandoned = true;
        return ESP_ERR_TIMEOUT;
    }
    ret = (transfer->status == USB_TRANSFER_STATUS_COMPLETED) ? ESP_OK : ESP_FAIL;
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Request 0x%02x/0x%02x ended with status %d",
                 bmRequestType, bRequest, transfer->status);
    }
    usb_host_transfer_free(transfer);
    return ret;
}

/* Put the device's side of the MIDI interfaces in a known state before the
 * first transfer, as desktop hosts do: SET_INTERFACE on each claimed one
 * (selects its alternate setting, resets its endpoints' data toggles) and
 * CLEAR_FEATURE(ENDPOINT_HALT) on MIDI IN. usb_host_interface_claim() only
 * records the claim on the host. A device that stalls either (an interface
 * with a single alternate setting may) is no worse off. */
static void reset_midi_interfaces(class_driver_t *driver_obj, const usb_config_desc_t *config_desc)
{
    for (int intf_num = 0; intf_num < config_desc->bNumInterfaces; intf_num++) {
        int offset = 0;
        const usb_intf_desc_t *intf_desc =
            usb_parse_interface_descriptor(config_desc, intf_num, 0, &offset);
        if (intf_desc == NULL || intf_desc->bInterfaceNumber >= 32 ||
            !(driver_obj->claimed & (1u << intf_desc->bInterfaceNumber))) {
            continue;
        }
        esp_err_t ret = control_request(driver_obj, 0x01, USB_B_REQUEST_SET_INTERFACE,
                                        driver_obj->alt[intf_desc->bInterfaceNumber],
                                        intf_desc->bInterfaceNumber);
        ESP_LOGI(TAG, "SET_INTERFACE(%d, alt %d): %s", intf_desc->bInterfaceNumber,
                 driver_obj->alt[intf_desc->bInterfaceNumber], esp_err_to_name(ret));
    }
    if (driver_obj->midi_in_ep != 0) {
        esp_err_t ret = control_request(driver_obj, 0x02, USB_B_REQUEST_CLEAR_FEATURE,
                                        0 /* ENDPOINT_HALT */, driver_obj->midi_in_ep);
        ESP_LOGI(TAG, "CLEAR_FEATURE(ENDPOINT_HALT, 0x%02x): %s", driver_obj->midi_in_ep,
                 esp_err_to_name(ret));
    }
}

/* Copy a string descriptor (UTF-16LE) into out[len] as ASCII, '?' for the
 * rest (the screen's font has nothing else) */
static void copy_str_desc(const usb_str_desc_t *desc, char *out, size_t len)
{
    if (desc == NULL) return;
    size_t n = desc->bLength > 2 ? (desc->bLength - 2) / 2 : 0;
    for (size_t i = 0; i < n && i < len - 1; i++) {
        uint16_t c = desc->wData[i];
        out[i] = (c >= 0x20 && c < 0x7F) ? (char)c : '?';
    }
}

static void action_setup_midi(class_driver_t *driver_obj)
{
    assert(driver_obj->dev_hdl != NULL);
    ESP_LOGI(TAG, "Setting up MIDI endpoints");
    driver_obj->actions &= ~ACTION_SETUP_MIDI;

    const usb_config_desc_t *config_desc;
    if (step_failed(driver_obj, usb_host_get_active_config_descriptor(driver_obj->dev_hdl, &config_desc),
                    "config descriptor")) return;

    /* Pass 1: dump all interfaces for diagnosis */
    ESP_LOGI(TAG, "=== ANALYZING ALL INTERFACES ===");
    for (int intf_num = 0; intf_num < config_desc->bNumInterfaces; intf_num++) {
        int offset = 0;
        const usb_intf_desc_t *intf_desc =
            usb_parse_interface_descriptor(config_desc, intf_num, 0, &offset);
        if (intf_desc != NULL) {
            ESP_LOGI(TAG, "Interface %d: Class=0x%02x, SubClass=0x%02x, Protocol=0x%02x, AltSetting=%d, NumEP=%d",
                     intf_desc->bInterfaceNumber,
                     intf_desc->bInterfaceClass,
                     intf_desc->bInterfaceSubClass,
                     intf_desc->bInterfaceProtocol,
                     intf_desc->bAlternateSetting,
                     intf_desc->bNumEndpoints);
        }
    }

    /* Pass 2: claim the MIDI streaming interface */
    ESP_LOGI(TAG, "=== SEARCHING FOR MIDI INTERFACE ===");
    for (int intf_num = 0; intf_num < config_desc->bNumInterfaces; intf_num++) {
        int offset = 0;
        const usb_intf_desc_t *intf_desc =
            usb_parse_interface_descriptor(config_desc, intf_num, 0, &offset);

        if (intf_desc != NULL &&
            intf_desc->bInterfaceClass == 0x01 &&
            intf_desc->bInterfaceSubClass == 0x03) {

            ESP_LOGI(TAG, "Found MIDI interface %d with %d endpoints",
                     intf_desc->bInterfaceNumber, intf_desc->bNumEndpoints);

            driver_obj->num_interfaces = config_desc->bNumInterfaces;

            /* Roland J-6 etc.: complex composite devices - just warn. */
            if (config_desc->bNumInterfaces > 2) {
                ESP_LOGW(TAG, "Complex Composite device detected (%d interfaces)",
                         config_desc->bNumInterfaces);
                ESP_LOGW(TAG, "This may cause issues with ESP32-S3 USB Host limitations");
                ESP_LOGW(TAG, "Attempting MIDI-only operation...");
            }

            ESP_LOGI(TAG, "Attempting to claim MIDI interface %d (alt setting %d)",
                     intf_desc->bInterfaceNumber, intf_desc->bAlternateSetting);

            /* Some devices split IN and OUT over two MIDI Streaming
             * interfaces: claim each one that has an endpoint still missing */
            bool wants = false;
            {
                const uint8_t *p = (const uint8_t *)intf_desc + intf_desc->bLength;
                for (int e = 0; e < intf_desc->bNumEndpoints; e++) {
                    while (p[1] != USB_B_DESCRIPTOR_TYPE_ENDPOINT) p += p[0];
                    const usb_ep_desc_t *ep = (const usb_ep_desc_t *)p;
                    if ((ep->bEndpointAddress & 0x80) ? driver_obj->midi_in_ep == 0
                                                      : driver_obj->midi_out_ep == 0) {
                        wants = true;
                    }
                    p += ep->bLength;
                }
            }
            if (!wants) {
                ESP_LOGI(TAG, "MIDI interface %d: endpoints found already - skipped",
                         intf_desc->bInterfaceNumber);
                continue;
            }

            esp_err_t ret = usb_host_interface_claim(driver_obj->client_hdl, driver_obj->dev_hdl,
                                                    intf_desc->bInterfaceNumber,
                                                    intf_desc->bAlternateSetting);
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "Failed to claim MIDI interface %d: %s",
                         intf_desc->bInterfaceNumber, esp_err_to_name(ret));
                if (ret == ESP_ERR_NO_MEM) {
                    /* The endpoints' pipes are DMA memory (512-byte aligned
                     * descriptor lists; internal RAM unless
                     * CONFIG_USB_HOST_DWC_DMA_CAP_MEMORY_IN_PSRAM) */
                    ESP_LOGE(TAG, "Internal DMA RAM: %u free, largest block %u",
                             (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL),
                             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
                }

                if (intf_desc->bAlternateSetting == 0) {
                    ESP_LOGI(TAG, "Trying alternate setting 1 for interface %d",
                             intf_desc->bInterfaceNumber);
                    ret = usb_host_interface_claim(driver_obj->client_hdl, driver_obj->dev_hdl,
                                                   intf_desc->bInterfaceNumber, 1);
                    if (ret != ESP_OK) {
                        ESP_LOGE(TAG, "Failed to claim MIDI interface with alt setting 1: %s",
                                 esp_err_to_name(ret));
                        continue;
                    } else {
                        ESP_LOGI(TAG, "Successfully claimed MIDI interface %d with alt setting 1",
                                 intf_desc->bInterfaceNumber);
                        if (intf_desc->bInterfaceNumber < 32) driver_obj->alt[intf_desc->bInterfaceNumber] = 1;
                    }
                } else {
                    continue;
                }
            } else {
                ESP_LOGI(TAG, "Successfully claimed MIDI interface %d with alt setting %d",
                         intf_desc->bInterfaceNumber, intf_desc->bAlternateSetting);
            }

            if (intf_desc->bInterfaceNumber < 32) {
                driver_obj->claimed |= 1u << intf_desc->bInterfaceNumber;
                if (driver_obj->alt[intf_desc->bInterfaceNumber] == 0) {
                    driver_obj->alt[intf_desc->bInterfaceNumber] = intf_desc->bAlternateSetting;
                }
            }

            /* Walk endpoints. */
            ESP_LOGI(TAG, "Parsing %d endpoints for MIDI interface", intf_desc->bNumEndpoints);
            const uint8_t *desc_ptr = (const uint8_t *)intf_desc;
            desc_ptr += intf_desc->bLength;
            for (int ep_idx = 0; ep_idx < intf_desc->bNumEndpoints; ep_idx++) {
                while (desc_ptr[1] != USB_B_DESCRIPTOR_TYPE_ENDPOINT) {
                    desc_ptr += desc_ptr[0];
                }
                const usb_ep_desc_t *ep_desc = (const usb_ep_desc_t *)desc_ptr;
                ESP_LOGI(TAG, "Endpoint %d: Address=0x%02x, Type=%d, MaxPacket=%d",
                         ep_idx, ep_desc->bEndpointAddress,
                         ep_desc->bmAttributes & 0x03, ep_desc->wMaxPacketSize);

                if ((ep_desc->bEndpointAddress & 0x80) == 0) {
                    if (driver_obj->midi_out_ep == 0) {
                        driver_obj->midi_out_ep = ep_desc->bEndpointAddress;
                        driver_obj->midi_out_mps = USB_EP_DESC_GET_MPS(ep_desc);
                    }
                    ESP_LOGI(TAG, "MIDI OUT endpoint: 0x%02x", driver_obj->midi_out_ep);
                } else if (driver_obj->midi_in_ep == 0) {
                    driver_obj->midi_in_ep = ep_desc->bEndpointAddress;
                    driver_obj->midi_in_mps = USB_EP_DESC_GET_MPS(ep_desc);
                    ESP_LOGI(TAG, "MIDI IN endpoint: 0x%02x", driver_obj->midi_in_ep);
                }
                desc_ptr += ep_desc->bLength;
            }

            if (driver_obj->midi_out_ep == 0) {
                ESP_LOGW(TAG, "No MIDI OUT endpoint found");
            }
            if (driver_obj->midi_in_ep == 0) {
                ESP_LOGW(TAG, "No MIDI IN endpoint found - checking other interfaces");
            }
            if (driver_obj->midi_in_ep != 0 && driver_obj->midi_out_ep != 0) {
                break;
            }
        }
    }

    ESP_LOGI(TAG, "MIDI endpoint discovery complete:");
    ESP_LOGI(TAG, "  OUT endpoint: 0x%02x (for sending to device)", driver_obj->midi_out_ep);
    ESP_LOGI(TAG, "  IN endpoint: 0x%02x (for receiving from device)", driver_obj->midi_in_ep);
    if (driver_obj->midi_in_ep == 0) {
        ESP_LOGW(TAG, "No MIDI IN endpoint found - device may be output-only");
    }
    reset_midi_interfaces(driver_obj, config_desc);
    if (driver_obj->actions & ACTION_CLOSE_DEV) return;   /* Gone meanwhile */

    /* Build the device-info struct for the gem's bridge layer. */
    {
        const usb_device_desc_t *dev_desc;
        usb_device_info_t dev_info;
        if (step_failed(driver_obj, usb_host_get_device_descriptor(driver_obj->dev_hdl, &dev_desc),
                        "device descriptor") ||
            step_failed(driver_obj, usb_host_device_info(driver_obj->dev_hdl, &dev_info), "info")) {
            return;
        }

        usb_midi_host_device_info_t midi_info = {
            .vendor_id = dev_desc->idVendor,
            .product_id = dev_desc->idProduct,
            .midi_in_ep = driver_obj->midi_in_ep,
            .midi_out_ep = driver_obj->midi_out_ep
        };
        copy_str_desc(dev_info.str_desc_manufacturer, midi_info.manufacturer,
                      sizeof(midi_info.manufacturer));
        copy_str_desc(dev_info.str_desc_product, midi_info.product, sizeof(midi_info.product));

        /* Set up the MIDI IN transfer BEFORE telling the bridge layer
         * we're connected, so the moment Ruby starts polling there's
         * already a transfer outstanding. */
        ESP_LOGI(TAG, "MIDI IN setup check: midi_in_ep=0x%02x, in_transfer=%p",
                 driver_obj->midi_in_ep, (void*)driver_obj->in_transfer);
        if (driver_obj->midi_in_ep != 0 && driver_obj->in_transfer == NULL) {
            ESP_LOGI(TAG, "Starting MIDI IN transfer on endpoint 0x%02x (MPS %u)",
                     driver_obj->midi_in_ep, driver_obj->midi_in_mps);
            /* The host stack requires IN transfer sizes to be a multiple
             * of the endpoint's MPS. A High-Speed device (e.g. OP-1 field
             * on the P4's HS host port) has 512-byte bulk endpoints, so a
             * fixed 64-byte transfer is rejected with ESP_ERR_INVALID_ARG. */
            size_t in_size = driver_obj->midi_in_mps;
            if (in_size == 0) {
                in_size = 64;
            }
            while (in_size < 64) {
                in_size += driver_obj->midi_in_mps;
            }
            usb_transfer_t *transfer;
            esp_err_t ret = usb_host_transfer_alloc(in_size, 0, &transfer);
            if (ret == ESP_OK) {
                transfer->device_handle = driver_obj->dev_hdl;
                transfer->callback = midi_in_transfer_callback;
                transfer->context = driver_obj;
                transfer->bEndpointAddress = driver_obj->midi_in_ep;
                /* Roland J-6 may need longer timeout due to complex audio interfaces */
                transfer->timeout_ms =
                    (driver_obj->num_interfaces > 2) ? 5000 : 1000;
                transfer->num_bytes = in_size;

                driver_obj->in_transfer = transfer;
                ret = usb_host_transfer_submit(transfer);
                if (ret == ESP_OK) {
                    ESP_LOGI(TAG, "MIDI IN transfer submitted successfully");
                    /* Brief pause so the host stack settles before
                     * Ruby starts requesting events. */
                    vTaskDelay(pdMS_TO_TICKS(100));
                    ESP_LOGI(TAG, "MIDI IN transfer ready after stabilization delay");
                } else {
                    ESP_LOGE(TAG, "Failed to submit MIDI IN transfer: %s",
                             esp_err_to_name(ret));
                    driver_obj->in_transfer = NULL;
                    usb_host_transfer_free(transfer);
                }
            } else {
                ESP_LOGE(TAG, "Failed to allocate MIDI IN transfer: %s",
                         esp_err_to_name(ret));
            }
        }

        USB_MIDI_HOST_notify_connected(driver_obj->slot, &midi_info);
    }

    ESP_LOGI(TAG, "MIDI setup complete on slot %d - ready for PicoRuby control", driver_obj->slot);
}

/* ----------------------------------------------------------------------------
 * Transfer callbacks
 * -------------------------------------------------------------------------- */

static void midi_out_transfer_callback(usb_transfer_t *transfer)
{
    class_driver_t *driver_obj = (class_driver_t *)transfer->context;
    driver_obj->tx_pending = false;
    driver_obj->tx_pending_since = 0;

    if (transfer->status != USB_TRANSFER_STATUS_COMPLETED) {
        ESP_LOGE(TAG, "MIDI OUT failed: %d", transfer->status);
    }

    usb_host_transfer_free(transfer);
}

/* The IN transfer stopped: ask the task to close the device */
static void midi_in_stopped(class_driver_t *driver_obj, usb_transfer_t *transfer, bool close)
{
    if (close && driver_obj->dev_addr != 0) {
        ESP_LOGI(TAG, "Setting ACTION_CLOSE_DEV from MIDI IN callback");
        driver_obj->actions |= ACTION_CLOSE_DEV;
    }
    driver_obj->in_transfer = NULL;
    usb_host_transfer_free(transfer);
}

static void midi_in_transfer_callback(usb_transfer_t *transfer)
{
    class_driver_t *driver_obj = (class_driver_t *)transfer->context;

    /* One the entry dropped when it closed (it may have a new device by now) */
    if (driver_obj->in_transfer != transfer) {
        ESP_LOGW(TAG, "MIDI IN transfer %p (status %d) is not the entry's (%p) - dropped",
                 transfer, transfer->status, driver_obj->in_transfer);
        usb_host_transfer_free(transfer);
        return;
    }
    USB_MIDI_HOST_note_in(driver_obj->slot, (int)transfer->status, transfer->actual_num_bytes);

    /* Disconnection / hard error: shut the transfer down and ask the
     * driver task to clean up. */
    if (transfer->status == USB_TRANSFER_STATUS_CANCELED ||
        transfer->status == USB_TRANSFER_STATUS_NO_DEVICE ||
        transfer->status == USB_TRANSFER_STATUS_ERROR) {

        ESP_LOGI(TAG, "MIDI IN transfer ended (status: %d) - device disconnected",
                 transfer->status);
        midi_in_stopped(driver_obj, transfer, true);
        return;
    }

    /* Timeouts are fine - just resubmit. */
    if (transfer->status == USB_TRANSFER_STATUS_TIMED_OUT) {
        esp_err_t ret = usb_host_transfer_submit(transfer);
        if (ret != ESP_OK) {
            if (ret == ESP_ERR_INVALID_STATE) {
                ESP_LOGI(TAG, "MIDI IN stopped after timeout - device disconnected");
            } else {
                ESP_LOGW(TAG, "Failed to resubmit MIDI IN after timeout: %s",
                         esp_err_to_name(ret));
            }
            midi_in_stopped(driver_obj, transfer, ret == ESP_ERR_INVALID_STATE);
        }
        return;
    }

    if (transfer->status == USB_TRANSFER_STATUS_COMPLETED) {
        if (transfer->actual_num_bytes > 0) {
            USB_MIDI_HOST_push_rx_data(driver_obj->slot, transfer->data_buffer,
                                       transfer->actual_num_bytes);
        }

        esp_err_t ret = usb_host_transfer_submit(transfer);
        if (ret != ESP_OK) {
            if (ret == ESP_ERR_INVALID_STATE) {
                ESP_LOGI(TAG, "MIDI IN stopped - device disconnected");
            } else {
                ESP_LOGE(TAG, "Failed to resubmit MIDI IN: %s", esp_err_to_name(ret));
            }
            midi_in_stopped(driver_obj, transfer, ret == ESP_ERR_INVALID_STATE);
        }
    } else {
        ESP_LOGW(TAG, "MIDI IN transfer failed with status: %d", transfer->status);
        midi_in_stopped(driver_obj, transfer, true);
    }
}

/* ----------------------------------------------------------------------------
 * Disconnect & TX queue
 * -------------------------------------------------------------------------- */

static void action_close_dev(class_driver_t *driver_obj)
{
    ESP_LOGI(TAG, "Closing device - cleaning up");
    ESP_LOGI(TAG, "  dev_hdl: %p, dev_addr: %d, is_midi_device: %d, slot: %d",
             driver_obj->dev_hdl, driver_obj->dev_addr,
             driver_obj->is_midi_device, driver_obj->slot);

    if (driver_obj->dev_hdl != NULL && driver_obj->is_midi_device) {
        ESP_LOGI(TAG, "Releasing MIDI interface...");
        const usb_config_desc_t *config_desc;
        esp_err_t ret = usb_host_get_active_config_descriptor(driver_obj->dev_hdl, &config_desc);
        if (ret == ESP_OK) {
            for (int intf_num = 0; intf_num < config_desc->bNumInterfaces; intf_num++) {
                int offset = 0;
                const usb_intf_desc_t *intf_desc =
                    usb_parse_interface_descriptor(config_desc, intf_num, 0, &offset);
                if (intf_desc != NULL && intf_desc->bInterfaceNumber < 32 &&
                    (driver_obj->claimed & (1u << intf_desc->bInterfaceNumber))) {
                    ESP_LOGI(TAG, "Releasing interface %d", intf_desc->bInterfaceNumber);
                    ret = usb_host_interface_release(driver_obj->client_hdl,
                                                     driver_obj->dev_hdl,
                                                     intf_desc->bInterfaceNumber);
                    if (ret != ESP_OK) {
                        ESP_LOGW(TAG, "Interface release failed: %s",
                                 esp_err_to_name(ret));
                    } else {
                        ESP_LOGI(TAG, "Interface %d released successfully",
                                 intf_desc->bInterfaceNumber);
                    }
                }
            }
        } else {
            ESP_LOGW(TAG, "Could not get config descriptor for interface release: %s",
                     esp_err_to_name(ret));
        }
    }

    if (driver_obj->dev_hdl != NULL) {
        ESP_LOGI(TAG, "Closing device handle...");
        esp_err_t ret = usb_host_device_close(driver_obj->client_hdl,
                                              driver_obj->dev_hdl);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "Device close failed (expected during disconnect): %s",
                     esp_err_to_name(ret));
        } else {
            ESP_LOGI(TAG, "Device closed successfully");
        }
        driver_obj->dev_hdl = NULL;
    }

    if (driver_obj->in_transfer != NULL) {
        ESP_LOGW(TAG, "Force cleanup: MIDI IN transfer still exists during disconnect");
        /* Don't free - the callback may still be in flight - just drop our ref. */
        driver_obj->in_transfer = NULL;
    }
    if (driver_obj->slot >= 0) {
        USB_MIDI_HOST_notify_disconnected(driver_obj->slot);
    }

    /* The entry is free for the next device */
    memset(driver_obj, 0, sizeof(*driver_obj));
    driver_obj->slot = -1;

    ESP_LOGI(TAG, "Cleanup complete - monitoring for new device connections");
}

static void process_midi_tx_queue(class_driver_t *driver_obj)
{
    int slot = driver_obj->slot;
    if (driver_obj->dev_hdl == NULL || driver_obj->midi_out_ep == 0) {
        /* Drain pending packets so they don't pile up while disconnected. */
        uint8_t discard[4];
        int discarded = 0;
        while (USB_MIDI_HOST_pop_tx_packet(slot, discard)) {
            discarded++;
        }
        if (discarded > 0) {
            ESP_LOGD(TAG, "Discarded %d TX packets (device unavailable)", discarded);
        }
        return;
    }

    /* Only allow one OUT transfer at a time so it doesn't starve IN. */
    if (driver_obj->tx_pending) {
        uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        if (driver_obj->tx_pending_since > 0 &&
            (now - driver_obj->tx_pending_since) > TX_PENDING_TIMEOUT_MS) {
            ESP_LOGW(TAG, "TX pending timeout (%lu ms) - forcing reset",
                     now - driver_obj->tx_pending_since);
            driver_obj->tx_pending = false;
            driver_obj->tx_pending_since = 0;
        } else {
            return;
        }
    }

    /* As many queued packets as one transfer takes (whole USB-MIDI packets
     * within the endpoint's max packet size) */
    size_t cap = TX_BATCH_BYTES;
    if (driver_obj->midi_out_mps >= 4 && driver_obj->midi_out_mps < cap) {
        cap = driver_obj->midi_out_mps;
    }
    cap &= ~(size_t)3;
    uint8_t packet[4];
    if (!USB_MIDI_HOST_pop_tx_packet(slot, packet)) return;

    usb_transfer_t *transfer;
    esp_err_t ret = usb_host_transfer_alloc(TX_BATCH_BYTES, 0, &transfer);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Failed to alloc TX transfer");
        return;
    }
    memcpy(transfer->data_buffer, packet, 4);
    size_t len = 4;
    while (len + 4 <= cap && USB_MIDI_HOST_pop_tx_packet(slot, transfer->data_buffer + len)) {
        len += 4;
    }
    transfer->device_handle = driver_obj->dev_hdl;
    transfer->bEndpointAddress = driver_obj->midi_out_ep;
    transfer->num_bytes = (int)len;
    transfer->timeout_ms = 100;
    transfer->callback = midi_out_transfer_callback;
    transfer->context = driver_obj;

    driver_obj->tx_pending = true;
    driver_obj->tx_pending_since = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    ret = usb_host_transfer_submit(transfer);
    if (ret != ESP_OK) {
        driver_obj->tx_pending = false;
        driver_obj->tx_pending_since = 0;
        usb_host_transfer_free(transfer);
        if (ret == ESP_ERR_INVALID_STATE) {
            /* Disconnect mid-flight - say so now, so that whoever reads
             * the slot stops promptly (picoruby-midi stops its input task
             * for slot 0, which MIDI::Input reads). The disconnect event
             * that follows says it again. (The MIDI clock is not ours: it
             * goes to whatever it is routed to.) */
            MIDI_transport_notify(USB_MIDI_HOST_dev_bit(slot), MIDI_TRANSPORT_EV_DISCONNECTED);
            int discarded = (int)(len / 4);
            while (USB_MIDI_HOST_pop_tx_packet(slot, packet)) {
                discarded++;
            }
            ESP_LOGI(TAG, "Device disconnected during TX, stopped MIDI, discarded %d packets",
                     discarded);
        } else {
            ESP_LOGW(TAG, "TX submit failed: %s", esp_err_to_name(ret));
        }
    }
}

/* ----------------------------------------------------------------------------
 * Tasks
 * -------------------------------------------------------------------------- */

/* Run the pending actions of one entry */
static void run_actions(class_driver_t *dev)
{
    if (dev->actions & ACTION_OPEN_DEV)        action_open_dev(dev);
    if (dev->actions & ACTION_GET_DEV_INFO)    action_get_info(dev);
    if (dev->actions & ACTION_GET_DEV_DESC)    action_get_dev_desc(dev);
    if (dev->actions & ACTION_GET_CONFIG_DESC) action_get_config_desc(dev);
    if (dev->actions & ACTION_GET_STR_DESC)    action_get_str_desc(dev);
    if (dev->actions & ACTION_CHECK_MIDI)      action_check_midi(dev);
    if (dev->actions & ACTION_SETUP_MIDI)      action_setup_midi(dev);
    if (dev->actions & ACTION_CLOSE_DEV) {
        ESP_LOGI(TAG, "ACTION_CLOSE_DEV detected in main loop");
        action_close_dev(dev);
    }
}

static void class_driver_task(void *arg)
{
    SemaphoreHandle_t signaling_sem = (SemaphoreHandle_t)arg;
    /* ~300 bytes: off this task's stack, and never freed (in-flight
     * transfers point at its entries) */
    host_driver_t *drv = (host_driver_t *)calloc(1, sizeof(host_driver_t));
    if (drv == NULL) {
        ESP_LOGE(TAG, "Failed to allocate the class driver");
        if (signaling_sem) xSemaphoreGive(signaling_sem);
        g_class_task = NULL;
        vTaskDelete(NULL);
        return;
    }
    for (int i = 0; i < MAX_ENTRIES; i++) drv->devs[i].slot = -1;

    USB_MIDI_HOST_init();

    usb_host_client_config_t client_config = {
        .is_synchronous = false,
        .max_num_event_msg = CLIENT_NUM_EVENT_MSG,
        .async = {
            .client_event_callback = client_event_callback,
            .callback_arg = drv,
        },
    };
    ESP_ERROR_CHECK(usb_host_client_register(&client_config, &drv->client_hdl));
    g_client_hdl = drv->client_hdl;

    if (signaling_sem) xSemaphoreGive(signaling_sem);
    vTaskDelay(10);

    while (g_running) {
        for (int i = 0; i < MAX_ENTRIES; i++) {
            class_driver_t *dev = &drv->devs[i];
            if (dev->dev_hdl != NULL && dev->is_midi_device && dev->slot >= 0 &&
                !(dev->actions & (ACTION_SETUP_MIDI | ACTION_CLOSE_DEV))) {
                process_midi_tx_queue(dev);
            }
        }

        /* Sleeps until a client event (a transfer done, a device come or
         * gone) or a sender's kick (USB_MIDI_HOST_kick_tx). (It used to
         * poll every "5 ms", which at 100 Hz is no wait at all: a busy
         * loop sharing the core with the UI task at its priority.) */
        usb_host_client_handle_events(drv->client_hdl, pdMS_TO_TICKS(CLIENT_WAIT_MS));

        take_pending(drv);
        for (int i = 0; i < MAX_ENTRIES; i++) {
            if (drv->devs[i].actions) run_actions(&drv->devs[i]);
        }
        /* Entries a close freed take the devices still waiting */
        take_pending(drv);
    }

    g_client_hdl = NULL;
    ESP_LOGI(TAG, "Deregistering client");
    ESP_ERROR_CHECK(usb_host_client_deregister(drv->client_hdl));
    g_class_task = NULL;
    vTaskDelete(NULL);
}

static void usb_lib_events_task(void *arg)
{
    (void)arg;
    while (g_running) {
        uint32_t event_flags;
        usb_host_lib_handle_events(pdMS_TO_TICKS(10), &event_flags);
        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            ESP_LOGI(TAG, "No more clients");
            usb_host_device_free_all();
        }
        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_ALL_FREE) {
            ESP_LOGI(TAG, "All devices freed - ready for new connections");
        }
    }
    g_lib_task = NULL;
    vTaskDelete(NULL);
}

/* ----------------------------------------------------------------------------
 * Public lifecycle
 * -------------------------------------------------------------------------- */

int USB_MIDI_HOST_start_driver(void)
{
    if (g_running) {
        ESP_LOGW(TAG, "USB host driver already running");
        return 0;
    }

    ESP_LOGI(TAG, "Installing USB Host Library (%s)",
             USB_MIDI_HOST_FSLS_ONLY > 0 ? "Full Speed only" :
             USB_MIDI_HOST_FSLS_ONLY == 0 ? "High Speed allowed" : "ESP-IDF's, no Full-Speed-only mode");
    usb_host_config_t host_config = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
        /* The P4's HS port would bring a USB 2.0 hub up at HS, and the host
         * stack has no split transactions (TT) for the FS MIDI devices behind
         * it. Run the root port at FS instead; no effect on FS-only S3. */
#if USB_MIDI_HOST_FSLS_ONLY >= 0
        .fsls_only = USB_MIDI_HOST_FSLS_ONLY,
#endif
    };
    esp_err_t ret = usb_host_install(&host_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_install failed: %s", esp_err_to_name(ret));
        return -1;
    }

    g_running = true;

    SemaphoreHandle_t signaling_sem = xSemaphoreCreateBinary();
    BaseType_t ok;

    ok = xTaskCreatePinnedToCore(class_driver_task, "usb_midi_drv",
                                 4096, signaling_sem, CLASS_TASK_PRIORITY, &g_class_task, 0);
    if (ok != pdTRUE) {
        ESP_LOGE(TAG, "Failed to create class driver task");
        g_running = false;
        if (signaling_sem) vSemaphoreDelete(signaling_sem);
        usb_host_uninstall();
        return -1;
    }

    ok = xTaskCreatePinnedToCore(usb_lib_events_task, "usb_lib_evt",
                                 3072, NULL, 1, &g_lib_task, 0);
    if (ok != pdTRUE) {
        ESP_LOGE(TAG, "Failed to create usb lib events task");
        /* Class driver task is already running with g_running=true; let
         * it spin briefly until we tear down. */
        g_running = false;
        vTaskDelay(pdMS_TO_TICKS(50));
        if (signaling_sem) vSemaphoreDelete(signaling_sem);
        usb_host_uninstall();
        return -1;
    }

    /* Wait for class driver task to register its client before
     * returning - matches the original main_app behavior. */
    if (signaling_sem) {
        xSemaphoreTake(signaling_sem, portMAX_DELAY);
        vSemaphoreDelete(signaling_sem);
    }

    ESP_LOGI(TAG, "USB host driver started");
    return 0;
}

void USB_MIDI_HOST_kick_tx(void)
{
    usb_host_client_handle_t hdl = g_client_hdl;
    if (hdl != NULL && g_running) usb_host_client_unblock(hdl);
}

void USB_MIDI_HOST_stop_driver(void)
{
    if (!g_running) return;
    g_running = false;
    /* Give tasks a tick to notice and exit. */
    vTaskDelay(pdMS_TO_TICKS(50));
    usb_host_uninstall();
    ESP_LOGI(TAG, "USB host driver stopped");
}
