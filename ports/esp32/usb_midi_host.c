/*
 * PicoRuby USB-MIDI ESP32 Port Implementation
 *
 * Thread-safe communication between USB Host task (Core 0)
 * and PicoRuby task (Core 1)
 *
 * One slot per device on the host port (several through a hub), each a
 * transport of its own in picoruby-midi_transport's registry. Slot 0 is
 * also reached through the functions without a slot argument and registers
 * when the host starts; the other slots register the first time a device
 * takes them.
 */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "../../include/usb_midi_host.h"
#include "midi_transport.h"   /* picoruby-midi_transport */

static const char *TAG = "USB_MIDI_HOST";

/* TX Queue for MIDI OUT. Deep enough for a beat's notes and their offs
 * with a clock in between: senders never wait on it (the clock and the
 * note scheduler send from the esp_timer task, where a wait would hold up
 * every timer). */
#define MIDI_TX_QUEUE_SIZE 128

/* Ring buffer mask (size must be power of 2) */
#define RX_BUFFER_MASK (USB_MIDI_HOST_RX_BUFFER_SIZE - 1)

typedef struct {
    QueueHandle_t tx_queue;
    usb_midi_host_rx_buffer_t rx;
    volatile usb_midi_host_status_t status;
    usb_midi_host_device_info_t info;
    uint16_t last_vid, last_pid;        /* The device that had the slot last */
    bool used;                          /* A device has had it since boot */
    midi_transport_t transport;         /* Slots 1..: registered under `bit` */
    midi_tmask_t bit;
    uint32_t send_fail_count;
    usb_midi_host_stats_t stats;
} host_dev_t;

/* Heap, not .bss: see CLAUDE.md (inline buffers in .bss disturbed LCD init) */
static host_dev_t *g_devs = NULL;
static SemaphoreHandle_t g_info_mutex = NULL;

static host_dev_t *dev_at(int slot)
{
    if (g_devs == NULL || slot < 0 || slot >= USB_MIDI_HOST_MAX_DEVICES) return NULL;
    return &g_devs[slot];
}

static void register_slot(int slot);

/* The slots and the mutex; the buffers come with the first device on a slot.
 * Slot 0 takes its transport bit now, so that a script can name the first
 * device (USB_MIDI_HOST.instance, MIDI.route) before one is plugged in;
 * further slots take theirs when a device first comes to them. */
static int alloc_devs(void)
{
    if (g_info_mutex == NULL) {
        g_info_mutex = xSemaphoreCreateMutex();
        if (g_info_mutex == NULL) {
            ESP_LOGE(TAG, "Failed to create mutex");
            return -1;
        }
    }
    if (g_devs == NULL) {
        g_devs = (host_dev_t *)heap_caps_calloc(USB_MIDI_HOST_MAX_DEVICES, sizeof(host_dev_t),
                                                MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (g_devs == NULL) {
            ESP_LOGE(TAG, "Failed to allocate device slots");
            return -1;
        }
        register_slot(0);
    }
    return 0;
}

/* The TX queue and the 1KB ring buffer, in internal RAM */
static int alloc_buffers(host_dev_t *d)
{
    if (d->tx_queue == NULL) {
        d->tx_queue = xQueueCreate(MIDI_TX_QUEUE_SIZE, sizeof(usb_midi_host_tx_event_t));
        if (d->tx_queue == NULL) {
            ESP_LOGE(TAG, "Failed to create TX queue");
            return -1;
        }
    }
    if (d->rx.data == NULL) {
        d->rx.data = (volatile uint8_t *)heap_caps_malloc(
            USB_MIDI_HOST_RX_BUFFER_SIZE, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (d->rx.data == NULL) {
            ESP_LOGE(TAG, "Failed to allocate RX buffer (%d bytes)",
                     USB_MIDI_HOST_RX_BUFFER_SIZE);
            return -1;
        }
        d->rx.head = 0;
        d->rx.tail = 0;
    }
    return 0;
}

/* --- The slots' transports --- */

static int dyn_send_packet(void *ctx, uint8_t cable, uint8_t cin,
                           uint8_t b1, uint8_t b2, uint8_t b3)
{
    return USB_MIDI_HOST_dev_send_packet((int)(intptr_t)ctx, cable, cin, b1, b2, b3);
}

static int dyn_read_bytes(void *ctx, uint8_t *buf, size_t maxlen)
{
    return USB_MIDI_HOST_dev_read_packet((int)(intptr_t)ctx, buf, maxlen);
}

static int dyn_bytes_available(void *ctx)
{
    return USB_MIDI_HOST_dev_bytes_available((int)(intptr_t)ctx);
}

static bool dyn_is_connected(void *ctx)
{
    return USB_MIDI_HOST_dev_status((int)(intptr_t)ctx) == USB_MIDI_HOST_CONNECTED;
}

static const midi_transport_ops_t g_dyn_ops = {
    .send_packet     = dyn_send_packet,
    .read_bytes      = dyn_read_bytes,
    .bytes_available = dyn_bytes_available,
    .is_connected    = dyn_is_connected,
    .transport_id    = MIDI_TRANSPORT_ID_USB,
};

/* Give a slot its transport bit, once (the registry never frees one; no bit
 * is reserved, so the bit is whichever was free). A packet source whose
 * clock is measured: whoever reads the transports (picoruby-midi's input
 * task) reads it and its external BPM. */
static void register_slot(int slot)
{
    host_dev_t *d = &g_devs[slot];
    if (d->bit != 0) return;
    d->transport.ops = &g_dyn_ops;
    d->transport.ctx = (void *)(intptr_t)slot;
    d->bit = MIDI_transport_register_with(&d->transport,
                                          MIDI_TRANSPORT_F_PACKET_SOURCE | MIDI_TRANSPORT_F_TRACK_CLOCK);
    if (d->bit == 0) {
        ESP_LOGW(TAG, "No transport bit left for USB device slot %d", slot);
        return;
    }
    ESP_LOGI(TAG, "USB device slot %d is transport 0x%04X", slot, (unsigned)d->bit);
}

/*
 * Initialize USB MIDI subsystem
 */
int USB_MIDI_HOST_init(void)
{
    if (alloc_devs() != 0) return -1;
    host_dev_t *d = &g_devs[0];
    if (alloc_buffers(d) != 0) return -1;

    /* Initialize RX buffer only if not already connected
     * (preserves data if device connected before Ruby calls init) */
    if (d->status != USB_MIDI_HOST_CONNECTED) {
        d->rx.head = 0;
        d->rx.tail = 0;
        memset((void *)d->rx.data, 0, USB_MIDI_HOST_RX_BUFFER_SIZE);

        /* Reset device info and status only if not connected */
        if (d->status != USB_MIDI_HOST_INITIALIZING) {
            memset(&d->info, 0, sizeof(d->info));
            d->status = USB_MIDI_HOST_DISCONNECTED;
        }
        ESP_LOGI(TAG, "USB MIDI initialized");
    } else {
        ESP_LOGI(TAG, "USB MIDI already connected, preserving state");
    }
    return 0;
}

/*
 * Deinitialize USB MIDI subsystem (slot 0)
 */
void USB_MIDI_HOST_deinit(void)
{
    host_dev_t *d = dev_at(0);
    if (d == NULL) return;
    if (d->tx_queue != NULL) {
        vQueueDelete(d->tx_queue);
        d->tx_queue = NULL;
    }
    d->status = USB_MIDI_HOST_DISCONNECTED;
    ESP_LOGI(TAG, "USB MIDI deinitialized");
}

/*
 * Connection status
 */
usb_midi_host_status_t USB_MIDI_HOST_dev_status(int slot)
{
    host_dev_t *d = dev_at(slot);
    return d ? d->status : USB_MIDI_HOST_DISCONNECTED;
}

usb_midi_host_status_t USB_MIDI_HOST_get_status(void)
{
    return USB_MIDI_HOST_dev_status(0);
}

uint16_t USB_MIDI_HOST_dev_bit(int slot)
{
    host_dev_t *d = dev_at(slot);
    return d ? d->bit : 0;
}

bool USB_MIDI_HOST_dev_stats(int slot, usb_midi_host_stats_t *st)
{
    host_dev_t *d = dev_at(slot);
    if (d == NULL || st == NULL) return false;
    *st = d->stats;
    return true;
}

void USB_MIDI_HOST_note_in(int slot, int status, int bytes)
{
    host_dev_t *d = dev_at(slot);
    if (d == NULL) return;
    if (d->stats.in_done == 0) {
        ESP_LOGI(TAG, "First MIDI IN transfer on slot %d: status %d, %d bytes", slot, status, bytes);
    }
    d->stats.in_done++;
    if (bytes > 0) d->stats.in_bytes += (uint32_t)bytes;
    d->stats.last_status = status;
}

/*
 * Connected device info
 */
bool USB_MIDI_HOST_dev_info(int slot, usb_midi_host_device_info_t *info)
{
    host_dev_t *d = dev_at(slot);
    if (d == NULL || d->status != USB_MIDI_HOST_CONNECTED || info == NULL) {
        return false;
    }
    if (xSemaphoreTake(g_info_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        memcpy(info, &d->info, sizeof(usb_midi_host_device_info_t));
        xSemaphoreGive(g_info_mutex);
        return true;
    }
    return false;
}

bool USB_MIDI_HOST_get_device_info(usb_midi_host_device_info_t *info)
{
    return USB_MIDI_HOST_dev_info(0, info);
}

/*
 * Send a single USB-MIDI packet
 */
int USB_MIDI_HOST_dev_send_packet(int slot, uint8_t cable, uint8_t cin,
                                  uint8_t midi1, uint8_t midi2, uint8_t midi3)
{
    host_dev_t *d = dev_at(slot);
    if (d == NULL) return -1;
    if (d->status != USB_MIDI_HOST_CONNECTED || d->tx_queue == NULL) {
        /* Track consecutive send failures */
        d->send_fail_count++;
        if (d->send_fail_count == 1 || (d->send_fail_count % 100) == 0) {
            ESP_LOGW(TAG, "send_packet failed: slot=%d, status=%d, queue=%p (fail_count=%lu)",
                     slot, d->status, d->tx_queue, d->send_fail_count);
        }
        return -1;
    }
    d->send_fail_count = 0;  // Reset on success

    usb_midi_host_tx_event_t event;
    event.packet[0] = (cable << 4) | (cin & 0x0F);
    event.packet[1] = midi1;
    event.packet[2] = midi2;
    event.packet[3] = midi3;

    if (xQueueSend(d->tx_queue, &event, 0) != pdTRUE) {
        d->stats.tx_dropped++;
        if (d->stats.tx_dropped == 1 || (d->stats.tx_dropped % 100) == 0) {
            ESP_LOGW(TAG, "TX queue full (slot %d, %lu dropped)", slot,
                     (unsigned long)d->stats.tx_dropped);
        }
        return -1;
    }
    USB_MIDI_HOST_kick_tx();
    return 0;
}

int USB_MIDI_HOST_send_packet(uint8_t cable, uint8_t cin,
                              uint8_t midi1, uint8_t midi2, uint8_t midi3)
{
    return USB_MIDI_HOST_dev_send_packet(0, cable, cin, midi1, midi2, midi3);
}

/*
 * Send raw data (multiple 4-byte packets) to slot 0
 */
int USB_MIDI_HOST_send_raw(const uint8_t *data, size_t len)
{
    host_dev_t *d = dev_at(0);
    if (d == NULL || d->status != USB_MIDI_HOST_CONNECTED || d->tx_queue == NULL) {
        return -1;
    }

    /* Must be multiple of 4 bytes */
    if (len % 4 != 0) {
        return -1;
    }

    int sent = 0;
    for (size_t i = 0; i < len; i += 4) {
        usb_midi_host_tx_event_t event;
        memcpy(event.packet, &data[i], 4);

        if (xQueueSend(d->tx_queue, &event, pdMS_TO_TICKS(10)) != pdTRUE) {
            /* (A script's bulk send: it may wait, the driver is sending) */
            ESP_LOGW(TAG, "TX queue full at packet %d", sent);
            break;
        }
        sent++;
        if ((sent & 7) == 0) USB_MIDI_HOST_kick_tx();
    }
    if (sent > 0) USB_MIDI_HOST_kick_tx();

    return sent;
}

/*
 * Get number of bytes available in RX buffer
 */
int USB_MIDI_HOST_dev_bytes_available(int slot)
{
    host_dev_t *d = dev_at(slot);
    if (d == NULL || d->rx.data == NULL) return 0;
    uint32_t head = d->rx.head;
    uint32_t tail = d->rx.tail;
    return (int)((head - tail) & RX_BUFFER_MASK);
}

int USB_MIDI_HOST_bytes_available(void)
{
    return USB_MIDI_HOST_dev_bytes_available(0);
}

/*
 * Read packets from RX buffer
 */
int USB_MIDI_HOST_dev_read_packet(int slot, uint8_t *out_buffer, size_t max_len)
{
    host_dev_t *d = dev_at(slot);
    if (d == NULL || out_buffer == NULL || max_len < 4) {
        return 0;
    }

    int available = USB_MIDI_HOST_dev_bytes_available(slot);
    if (available < 4) {
        return 0;
    }

    /* Read in 4-byte chunks */
    size_t to_read = (available < (int)max_len) ? available : max_len;
    to_read = (to_read / 4) * 4;  /* Align to 4 bytes */

    uint32_t tail = d->rx.tail;
    for (size_t i = 0; i < to_read; i++) {
        out_buffer[i] = d->rx.data[(tail + i) & RX_BUFFER_MASK];
    }

    /* Memory barrier before updating tail */
    __sync_synchronize();
    d->rx.tail = (tail + to_read) & RX_BUFFER_MASK;
    d->stats.read_bytes += (uint32_t)to_read;

    return (int)to_read;
}

int USB_MIDI_HOST_read_packet(uint8_t *out_buffer, size_t max_len)
{
    return USB_MIDI_HOST_dev_read_packet(0, out_buffer, max_len);
}

/*
 * Bridge functions (called from USB Host task on Core 0)
 */

/*
 * Push received data to RX buffer
 * Called from midi_in_transfer_callback
 * Uses overwriting ring buffer - old data is discarded when full
 */
void USB_MIDI_HOST_push_rx_data(int slot, const uint8_t *data, size_t len)
{
    host_dev_t *d = dev_at(slot);
    if (d == NULL || d->rx.data == NULL || data == NULL || len == 0) {
        return;
    }

    uint32_t head = d->rx.head;
    uint32_t tail = d->rx.tail;

    /* Write data to buffer */
    for (size_t i = 0; i < len; i++) {
        d->rx.data[(head + i) & RX_BUFFER_MASK] = data[i];
    }

    uint32_t new_head = (head + len) & RX_BUFFER_MASK;

    /* Check if we've overwritten unread data */
    uint32_t used_before = (head - tail) & RX_BUFFER_MASK;
    uint32_t used_after = (new_head - tail) & RX_BUFFER_MASK;

    /* If buffer would overflow, advance tail to discard old data */
    if (used_after >= USB_MIDI_HOST_RX_BUFFER_SIZE - 1 || used_after < used_before) {
        /* Advance tail to make room, keeping some margin */
        uint32_t new_tail = (new_head + 4) & RX_BUFFER_MASK;  /* Keep 4 bytes margin */
        ESP_LOGD(TAG, "RX buffer overwrite, discarding old data");
        __sync_synchronize();
        d->rx.tail = new_tail;
    }

    /* Memory barrier before updating head */
    __sync_synchronize();
    d->rx.head = new_head;
}

/*
 * Pop TX packet from queue
 * Called from USB Host task main loop
 */
bool USB_MIDI_HOST_pop_tx_packet(int slot, uint8_t *out_packet)
{
    host_dev_t *d = dev_at(slot);
    if (d == NULL || d->tx_queue == NULL || out_packet == NULL) {
        return false;
    }

    usb_midi_host_tx_event_t event;
    if (xQueueReceive(d->tx_queue, &event, 0) == pdTRUE) {
        memcpy(out_packet, event.packet, 4);
        return true;
    }

    return false;
}

/*
 * Get number of packets waiting in slot 0's TX queue
 */
int USB_MIDI_HOST_tx_queue_depth(void)
{
    host_dev_t *d = dev_at(0);
    if (d == NULL || d->tx_queue == NULL) {
        return -1;
    }
    return (int)uxQueueMessagesWaiting(d->tx_queue);
}

/*
 * Take a slot for a device (see the header)
 */
int USB_MIDI_HOST_pick_slot(uint16_t vendor_id, uint16_t product_id)
{
    if (alloc_devs() != 0) return -1;
    int pick = -1;
    /* The slot it had, then one never used, then any free one */
    for (int pass = 0; pass < 3 && pick < 0; pass++) {
        for (int i = 0; i < USB_MIDI_HOST_MAX_DEVICES; i++) {
            host_dev_t *d = &g_devs[i];
            if (d->status != USB_MIDI_HOST_DISCONNECTED) continue;
            if ((pass == 0 && d->used && d->last_vid == vendor_id && d->last_pid == product_id) ||
                (pass == 1 && !d->used) || pass == 2) {
                pick = i;
                break;
            }
        }
    }
    if (pick < 0) return -1;
    host_dev_t *d = &g_devs[pick];
    if (alloc_buffers(d) != 0) return -1;
    register_slot(pick);
    memset(&d->stats, 0, sizeof(d->stats));   /* Counted from this device on */
    d->stats.last_status = -1;
    d->status = USB_MIDI_HOST_INITIALIZING;   /* Taken until notify_disconnected */
    d->used = true;
    d->last_vid = vendor_id;
    d->last_pid = product_id;
    return pick;
}

/*
 * Notify device connection
 */
void USB_MIDI_HOST_notify_connected(int slot, const usb_midi_host_device_info_t *info)
{
    host_dev_t *d = dev_at(slot);
    if (d == NULL || info == NULL) {
        return;
    }

    d->rx.head = 0;
    d->rx.tail = 0;
    if (xSemaphoreTake(g_info_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        memcpy(&d->info, info, sizeof(usb_midi_host_device_info_t));
        d->status = USB_MIDI_HOST_CONNECTED;
        xSemaphoreGive(g_info_mutex);
        ESP_LOGI(TAG, "MIDI device connected on slot %d: %s", slot, d->info.product);
    } else {
        /* Mutex take failed, but still try to set status */
        ESP_LOGW(TAG, "Mutex take failed, setting status without lock");
        d->status = USB_MIDI_HOST_CONNECTED;
    }

    /* Whoever reads the transports starts its input again if a disconnect
     * stopped it (picoruby-midi's input task) */
    MIDI_transport_notify(d->bit, MIDI_TRANSPORT_EV_CONNECTED);
}

/*
 * Notify device disconnection
 */
void USB_MIDI_HOST_notify_disconnected(int slot)
{
    host_dev_t *d = dev_at(slot);
    if (d == NULL) return;

    /* Set status first to stop new sends */
    bool was_connected = d->status == USB_MIDI_HOST_CONNECTED;
    d->status = USB_MIDI_HOST_DISCONNECTED;

    /* picoruby-midi stops its input task when slot 0 goes (MIDI::Input reads
     * slot 0 only) */
    if (was_connected) MIDI_transport_notify(d->bit, MIDI_TRANSPORT_EV_DISCONNECTED);

    /* Clear RX buffer */
    d->rx.head = 0;
    d->rx.tail = 0;

    /* Clear TX queue */
    if (d->tx_queue != NULL) {
        xQueueReset(d->tx_queue);
    }

    /* Clear device info */
    if (xSemaphoreTake(g_info_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        memset(&d->info, 0, sizeof(usb_midi_host_device_info_t));
        xSemaphoreGive(g_info_mutex);
    }

    if (was_connected) ESP_LOGI(TAG, "MIDI device disconnected from slot %d", slot);
}
