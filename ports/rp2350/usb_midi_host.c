/*
 * PicoRuby USB-MIDI Host - RP2040 / RP2350 port (TinyUSB)
 *
 * TinyUSB 0.18 (pico-sdk 2.x) has no MIDI host class driver, so this file
 * provides one and hands it to the host stack through
 * usbh_app_driver_get_cb(). The host stack itself belongs to the
 * application (it configures the controller, calls tusb_init() and pumps
 * tuh_task()); this gem only claims the USB-MIDI interfaces of the devices
 * that enumerate, so a keyboard and MIDI devices can share the port through
 * a hub.
 *
 * One slot per device, as on ESP32 (include/usb_midi_host.h): each slot is
 * a transport of its own in picoruby-midi_transport's registry.
 *
 *   TX: caller -> slot TX ring -> bulk OUT transfer (started at once when
 *       the endpoint is idle, else from the transfer-complete callback)
 *   RX: bulk IN transfer -> slot RX ring -> USB_MIDI_HOST_dev_read_packet()
 *
 * Threading: the application may run tuh_task(), and with it this class
 * driver, in an interrupt handler (so devices are served whatever the VM
 * is doing), while the API is called from task context. So:
 *   - the class driver allocates nothing and reports nothing to the
 *     transport registry: every slot and buffer is set up, and every slot
 *     registered, by USB_MIDI_HOST_start_driver(); connects and
 *     disconnects are passed on by USB_MIDI_HOST_service() in task context
 *   - the API takes USB_MIDI_HOST_port_lock() around what the driver also
 *     touches (the rings, the endpoints). The default lock does nothing,
 *     which is right when tuh_task() runs in task context too.
 * All of it on one core.
 */

#include <stdlib.h>
#include <string.h>

/* tusb.h first: usb_midi_host.h defines MIDI_STATUS_* as macros, and
 * TinyUSB's class/midi/midi.h declares an enum with the same names. In
 * this order the macros come second and harmlessly shadow the enum. */
#include "tusb.h"

#include "../../include/usb_midi_host.h"
#include "midi_transport.h"   /* picoruby-midi_transport */
#include "usb_midi_host_rp2350.h"

#if CFG_TUH_ENABLED

#include "class/audio/audio.h"
#include "host/usbh_pvt.h"

/* Received bytes per slot (power of two). The header's size by default;
 * a board that keeps these buffers in a small SRAM heap can lower it.
 * picoruby-midi's MIDI_task() empties the ring every time the USB stack
 * is pumped, while a route or listener starts from the device. */
#ifndef USB_MIDI_HOST_RP2350_RX_SIZE
#define USB_MIDI_HOST_RP2350_RX_SIZE USB_MIDI_HOST_RX_BUFFER_SIZE
#endif
#define RX_BUFFER_MASK (USB_MIDI_HOST_RP2350_RX_SIZE - 1)

/* Packets waiting for the OUT endpoint, per slot (power of two). Enough
 * for All Sound Off + All Notes Off on all 16 channels at once. */
#ifndef MIDI_TX_QUEUE_SIZE
#define MIDI_TX_QUEUE_SIZE 64
#endif
#define TX_QUEUE_MASK      (MIDI_TX_QUEUE_SIZE - 1)

/* One transfer's worth of packets. Full-speed MIDI endpoints are 64 bytes
 * at most; a longer queue goes out in several transfers. */
#define MIDI_EP_BUF_SIZE 64

typedef struct {
    /* What the API sees (as on ESP32) */
    volatile usb_midi_host_status_t status;
    usb_midi_host_device_info_t info;
    uint16_t last_vid, last_pid;      /* The device that had the slot last */
    bool used;                        /* A device has had it since boot */
    midi_transport_t transport;
    midi_tmask_t bit;
    usb_midi_host_stats_t stats;
    usb_midi_host_rx_buffer_t rx;     /* rx.data: heap, with the first device */
    usb_midi_host_tx_event_t *tx;     /* Heap, with the first device */
    uint32_t tx_head, tx_tail;

    /* Connects and disconnects for USB_MIDI_HOST_service() to report */
    volatile uint8_t pending;

    /* The device on the slot, for the class driver */
    uint8_t dev_addr;                 /* 0: none */
    uint8_t itf_num;                  /* First interface bound to the slot */
    uint8_t ep_in, ep_out;
    uint16_t ep_in_size, ep_out_size;
    bool out_busy;
} host_dev_t;

static host_dev_t *g_devs = NULL;

#define PENDING_CONNECTED    0x01
#define PENDING_DISCONNECTED 0x02

/* Default lock: nothing to exclude when tuh_task() runs in task context */
__attribute__((weak)) void USB_MIDI_HOST_port_lock(void) {}
__attribute__((weak)) void USB_MIDI_HOST_port_unlock(void) {}

/* The slot table and buffers live as long as the firmware: only the
 * allocating half of the allocator is used */
static void *(*g_realloc)(void *, size_t) = realloc;

void USB_MIDI_HOST_set_allocator(void *(*realloc_fn)(void *, size_t), void (*free_fn)(void *))
{
    if (realloc_fn == NULL || free_fn == NULL) return;
    g_realloc = realloc_fn;
}

static void *port_calloc(size_t count, size_t size)
{
    void *p = g_realloc(NULL, count * size);
    if (p) memset(p, 0, count * size);
    return p;
}

/* Transfer buffers. Static so the host controller's alignment applies. */
CFG_TUH_MEM_SECTION CFG_TUH_MEM_ALIGN
static uint8_t g_ep_in_buf[USB_MIDI_HOST_MAX_DEVICES][MIDI_EP_BUF_SIZE];
CFG_TUH_MEM_SECTION CFG_TUH_MEM_ALIGN
static uint8_t g_ep_out_buf[USB_MIDI_HOST_MAX_DEVICES][MIDI_EP_BUF_SIZE];

/* String descriptors while a device configures. Enumeration goes one
 * device at a time, so one buffer serves them all. */
CFG_TUH_MEM_SECTION CFG_TUH_MEM_ALIGN
static uint16_t g_str_buf[64];

static host_dev_t *dev_at(int slot)
{
    if (g_devs == NULL || slot < 0 || slot >= USB_MIDI_HOST_MAX_DEVICES) return NULL;
    return &g_devs[slot];
}

static int slot_of_addr(uint8_t dev_addr)
{
    if (g_devs == NULL || dev_addr == 0) return -1;
    for (int i = 0; i < USB_MIDI_HOST_MAX_DEVICES; i++) {
        if (g_devs[i].dev_addr == dev_addr) return i;
    }
    return -1;
}

static void midih_start_rx(int slot);
static void midih_drain_tx(int slot);

/*====================================================================
 * Slots and their transports
 *===================================================================*/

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

/* Give a slot its transport bit, once (see ports/esp32) */
static void register_slot(int slot)
{
    host_dev_t *d = &g_devs[slot];
    if (d->bit != 0) return;
    d->transport.ops = &g_dyn_ops;
    d->transport.ctx = (void *)(intptr_t)slot;
    d->bit = MIDI_transport_register_with(&d->transport,
                                          MIDI_TRANSPORT_F_PACKET_SOURCE | MIDI_TRANSPORT_F_TRACK_CLOCK);
}

static int alloc_buffers(host_dev_t *d);

/* Every slot with its buffers and its transport bit, up front: the class
 * driver may run in an interrupt handler, where it cannot allocate memory
 * or register a transport (the registry calls its listener) */
static int alloc_devs(void)
{
    if (g_devs != NULL) return 0;
    host_dev_t *devs = (host_dev_t *)port_calloc(USB_MIDI_HOST_MAX_DEVICES, sizeof(host_dev_t));
    if (devs == NULL) return -1;
    for (int i = 0; i < USB_MIDI_HOST_MAX_DEVICES; i++) {
        if (alloc_buffers(&devs[i]) != 0) return -1;
    }
    g_devs = devs;
    for (int i = 0; i < USB_MIDI_HOST_MAX_DEVICES; i++) register_slot(i);
    return 0;
}

static int alloc_buffers(host_dev_t *d)
{
    if (d->tx == NULL) {
        d->tx = (usb_midi_host_tx_event_t *)port_calloc(MIDI_TX_QUEUE_SIZE, sizeof(*d->tx));
        if (d->tx == NULL) return -1;
        d->tx_head = d->tx_tail = 0;
    }
    if (d->rx.data == NULL) {
        d->rx.data = (volatile uint8_t *)g_realloc(NULL, USB_MIDI_HOST_RP2350_RX_SIZE);
        if (d->rx.data == NULL) return -1;
        d->rx.head = d->rx.tail = 0;
    }
    return 0;
}

/*====================================================================
 * Core API
 *===================================================================*/

int USB_MIDI_HOST_init(void)
{
    if (alloc_devs() != 0) return -1;
    host_dev_t *d = &g_devs[0];
    /* A device that enumerated before Ruby got here keeps its input */
    USB_MIDI_HOST_port_lock();
    if (d->status == USB_MIDI_HOST_DISCONNECTED) {
        d->rx.head = d->rx.tail = 0;
        memset(&d->info, 0, sizeof(d->info));
    }
    USB_MIDI_HOST_port_unlock();
    return 0;
}

void USB_MIDI_HOST_deinit(void)
{
    /* The slot stays: the device on it is the class driver's */
}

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
    d->stats.in_done++;
    if (bytes > 0) d->stats.in_bytes += (uint32_t)bytes;
    d->stats.last_status = status;
}

bool USB_MIDI_HOST_dev_info(int slot, usb_midi_host_device_info_t *info)
{
    host_dev_t *d = dev_at(slot);
    if (d == NULL || info == NULL) return false;
    USB_MIDI_HOST_port_lock();
    bool ok = d->status == USB_MIDI_HOST_CONNECTED;
    if (ok) memcpy(info, &d->info, sizeof(*info));
    USB_MIDI_HOST_port_unlock();
    return ok;
}

bool USB_MIDI_HOST_get_device_info(usb_midi_host_device_info_t *info)
{
    return USB_MIDI_HOST_dev_info(0, info);
}

/*--------------------------------------------------------------------
 * MIDI OUT
 *------------------------------------------------------------------*/

static bool tx_push(host_dev_t *d, const uint8_t packet[4])
{
    if (d->tx == NULL || d->tx_head - d->tx_tail >= MIDI_TX_QUEUE_SIZE) return false;
    memcpy(d->tx[d->tx_head & TX_QUEUE_MASK].packet, packet, 4);
    d->tx_head++;
    return true;
}

int USB_MIDI_HOST_dev_send_packet(int slot, uint8_t cable, uint8_t cin,
                                  uint8_t midi1, uint8_t midi2, uint8_t midi3)
{
    host_dev_t *d = dev_at(slot);
    if (d == NULL || d->status != USB_MIDI_HOST_CONNECTED) return -1;

    uint8_t packet[4] = {
        (uint8_t)((cable << 4) | (cin & 0x0F)), midi1, midi2, midi3
    };
    USB_MIDI_HOST_port_lock();
    bool queued = tx_push(d, packet);
    if (queued) midih_drain_tx(slot);
    USB_MIDI_HOST_port_unlock();
    return queued ? 0 : -1;
}

int USB_MIDI_HOST_send_packet(uint8_t cable, uint8_t cin,
                              uint8_t midi1, uint8_t midi2, uint8_t midi3)
{
    return USB_MIDI_HOST_dev_send_packet(0, cable, cin, midi1, midi2, midi3);
}

int USB_MIDI_HOST_send_raw(const uint8_t *data, size_t len)
{
    host_dev_t *d = dev_at(0);
    if (d == NULL || d->status != USB_MIDI_HOST_CONNECTED || data == NULL) return -1;
    if (len % 4 != 0) return -1;

    int sent = 0;
    USB_MIDI_HOST_port_lock();
    for (size_t i = 0; i < len; i += 4) {
        if (!tx_push(d, &data[i])) break;
        sent++;
    }
    midih_drain_tx(0);
    USB_MIDI_HOST_port_unlock();
    return sent;
}

bool USB_MIDI_HOST_pop_tx_packet(int slot, uint8_t *out_packet)
{
    host_dev_t *d = dev_at(slot);
    if (d == NULL || d->tx == NULL || out_packet == NULL) return false;
    USB_MIDI_HOST_port_lock();
    bool got = d->tx_head != d->tx_tail;
    if (got) {
        memcpy(out_packet, d->tx[d->tx_tail & TX_QUEUE_MASK].packet, 4);
        d->tx_tail++;
    }
    USB_MIDI_HOST_port_unlock();
    return got;
}

int USB_MIDI_HOST_tx_queue_depth(void)
{
    host_dev_t *d = dev_at(0);
    if (d == NULL || d->tx == NULL) return -1;
    return (int)(d->tx_head - d->tx_tail);
}

/*--------------------------------------------------------------------
 * MIDI IN
 *------------------------------------------------------------------*/

int USB_MIDI_HOST_dev_bytes_available(int slot)
{
    host_dev_t *d = dev_at(slot);
    if (d == NULL || d->rx.data == NULL) return 0;
    return (int)(d->rx.head - d->rx.tail);
}

int USB_MIDI_HOST_bytes_available(void)
{
    return USB_MIDI_HOST_dev_bytes_available(0);
}

int USB_MIDI_HOST_dev_read_packet(int slot, uint8_t *out_buffer, size_t max_len)
{
    host_dev_t *d = dev_at(slot);
    if (d == NULL || d->rx.data == NULL || out_buffer == NULL || max_len < 4) return 0;

    /* The driver may push (and, when full, move the tail) meanwhile */
    USB_MIDI_HOST_port_lock();
    uint32_t tail = d->rx.tail;
    uint32_t avail = d->rx.head - tail;
    if (avail > max_len) avail = (uint32_t)max_len;
    avail &= ~3u;   /* Whole packets only */
    for (uint32_t i = 0; i < avail; i++) {
        out_buffer[i] = d->rx.data[(tail + i) & RX_BUFFER_MASK];
    }
    d->rx.tail = tail + avail;
    d->stats.read_bytes += avail;
    USB_MIDI_HOST_port_unlock();
    return (int)avail;
}

int USB_MIDI_HOST_read_packet(uint8_t *out_buffer, size_t max_len)
{
    return USB_MIDI_HOST_dev_read_packet(0, out_buffer, max_len);
}

/* Overwriting ring: a reader that falls behind loses the oldest input
 * rather than holding up the transfer that brought it. head and tail are
 * free-running counters. */
void USB_MIDI_HOST_push_rx_data(int slot, const uint8_t *data, size_t len)
{
    host_dev_t *d = dev_at(slot);
    if (d == NULL || d->rx.data == NULL || data == NULL || len == 0) return;

    uint32_t head = d->rx.head;
    for (size_t i = 0; i < len; i++) {
        d->rx.data[(head + i) & RX_BUFFER_MASK] = data[i];
    }
    head += (uint32_t)len;
    if (head - d->rx.tail > USB_MIDI_HOST_RP2350_RX_SIZE) {
        d->rx.tail = head - USB_MIDI_HOST_RP2350_RX_SIZE;
    }
    d->rx.head = head;
}

/*--------------------------------------------------------------------
 * Slots and connections
 *------------------------------------------------------------------*/

/* Called by the class driver: no allocation here (see alloc_devs) */
int USB_MIDI_HOST_pick_slot(uint16_t vendor_id, uint16_t product_id)
{
    if (g_devs == NULL) return -1;   /* USB_MIDI_HOST_start_driver() not run */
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
    memset(&d->stats, 0, sizeof(d->stats));
    d->stats.last_status = -1;
    d->status = USB_MIDI_HOST_INITIALIZING;   /* Taken until notify_disconnected */
    d->used = true;
    d->last_vid = vendor_id;
    d->last_pid = product_id;
    return pick;
}

/* Called by the class driver. The transport registry hears of it from
 * USB_MIDI_HOST_service(), in task context. */
void USB_MIDI_HOST_notify_connected(int slot, const usb_midi_host_device_info_t *info)
{
    host_dev_t *d = dev_at(slot);
    if (d == NULL || info == NULL) return;
    d->rx.head = d->rx.tail = 0;
    memcpy(&d->info, info, sizeof(d->info));
    d->status = USB_MIDI_HOST_CONNECTED;
    d->pending |= PENDING_CONNECTED;
}

void USB_MIDI_HOST_notify_disconnected(int slot)
{
    host_dev_t *d = dev_at(slot);
    if (d == NULL) return;
    bool was_connected = d->status == USB_MIDI_HOST_CONNECTED;
    d->status = USB_MIDI_HOST_DISCONNECTED;
    if (was_connected) d->pending |= PENDING_DISCONNECTED;
    d->rx.head = d->rx.tail = 0;
    d->tx_head = d->tx_tail = 0;
    memset(&d->info, 0, sizeof(d->info));
}

void USB_MIDI_HOST_service(void)
{
    if (g_devs == NULL) return;
    for (int i = 0; i < USB_MIDI_HOST_MAX_DEVICES; i++) {
        host_dev_t *d = &g_devs[i];
        if (d->pending == 0) continue;
        USB_MIDI_HOST_port_lock();
        uint8_t pending = d->pending;
        d->pending = 0;
        bool connected = d->status == USB_MIDI_HOST_CONNECTED;
        USB_MIDI_HOST_port_unlock();
        /* In order: a replug seen at once is a disconnect, then a connect */
        if (pending & PENDING_DISCONNECTED) {
            MIDI_transport_notify(d->bit, MIDI_TRANSPORT_EV_DISCONNECTED);
        }
        if ((pending & PENDING_CONNECTED) && connected) {
            MIDI_transport_notify(d->bit, MIDI_TRANSPORT_EV_CONNECTED);
        }
    }
}

/*====================================================================
 * TinyUSB host class driver (Audio class, MIDIStreaming subclass)
 *===================================================================*/

static void midih_start_rx(int slot)
{
    host_dev_t *d = dev_at(slot);
    if (d == NULL || d->dev_addr == 0 || d->ep_in == 0) return;
    if (usbh_edpt_busy(d->dev_addr, d->ep_in)) return;

    uint16_t len = d->ep_in_size;
    if (len == 0 || len > MIDI_EP_BUF_SIZE) len = MIDI_EP_BUF_SIZE;
    usbh_edpt_xfer(d->dev_addr, d->ep_in, g_ep_in_buf[slot], len);
}

static void midih_drain_tx(int slot)
{
    host_dev_t *d = dev_at(slot);
    if (d == NULL || d->dev_addr == 0 || d->ep_out == 0 || d->tx == NULL) return;
    if (d->out_busy || d->tx_head == d->tx_tail) return;

    uint16_t cap = d->ep_out_size;
    if (cap == 0 || cap > MIDI_EP_BUF_SIZE) cap = MIDI_EP_BUF_SIZE;

    /* Copy without consuming, so a transfer that does not start leaves the
     * packets to be retried */
    uint8_t *buf = g_ep_out_buf[slot];
    uint16_t len = 0;
    uint32_t taken = 0;
    uint32_t queued = d->tx_head - d->tx_tail;
    while (len + 4 <= cap && taken < queued) {
        memcpy(&buf[len], d->tx[(d->tx_tail + taken) & TX_QUEUE_MASK].packet, 4);
        taken++;
        len += 4;
    }
    if (len == 0) return;

    d->out_busy = true;
    if (usbh_edpt_xfer(d->dev_addr, d->ep_out, buf, len)) {
        d->tx_tail += taken;
    } else {
        d->out_busy = false;
    }
}

static bool midih_init(void)
{
    return true;
}

static bool midih_deinit(void)
{
    return true;
}

/* Called for an Audio Control interface (with the interfaces usbh groups
 * with it) or a lone MIDIStreaming interface. Takes the bulk (or, on some
 * devices, interrupt) endpoints of the MIDIStreaming interface in it. A
 * device whose MIDI IN and OUT are on two MIDIStreaming interfaces comes
 * here twice and keeps one slot. */
static bool midih_open(uint8_t rhport, uint8_t dev_addr,
                       tusb_desc_interface_t const *itf_desc, uint16_t max_len)
{
    (void)rhport;

    if (itf_desc->bInterfaceClass != TUSB_CLASS_AUDIO) return false;
    if (itf_desc->bInterfaceSubClass != AUDIO_SUBCLASS_CONTROL &&
        itf_desc->bInterfaceSubClass != AUDIO_SUBCLASS_MIDI_STREAMING) {
        return false;
    }

    uint8_t const *p_desc = (uint8_t const *)itf_desc;
    uint8_t const *desc_end = p_desc + max_len;
    bool in_ms = (itf_desc->bInterfaceSubClass == AUDIO_SUBCLASS_MIDI_STREAMING);
    tusb_desc_endpoint_t const *desc_ep_in = NULL;
    tusb_desc_endpoint_t const *desc_ep_out = NULL;

    p_desc = tu_desc_next(p_desc);
    while (p_desc < desc_end && tu_desc_len(p_desc) > 0) {
        if (tu_desc_type(p_desc) == TUSB_DESC_INTERFACE) {
            tusb_desc_interface_t const *itf = (tusb_desc_interface_t const *)p_desc;
            in_ms = itf->bInterfaceClass == TUSB_CLASS_AUDIO &&
                    itf->bInterfaceSubClass == AUDIO_SUBCLASS_MIDI_STREAMING;
        } else if (in_ms && tu_desc_type(p_desc) == TUSB_DESC_ENDPOINT) {
            tusb_desc_endpoint_t const *ep = (tusb_desc_endpoint_t const *)p_desc;
            if (ep->bmAttributes.xfer == TUSB_XFER_BULK ||
                ep->bmAttributes.xfer == TUSB_XFER_INTERRUPT) {
                if (tu_edpt_dir(ep->bEndpointAddress) == TUSB_DIR_IN) {
                    if (desc_ep_in == NULL) desc_ep_in = ep;
                } else if (desc_ep_out == NULL) {
                    desc_ep_out = ep;
                }
            }
        }
        p_desc = tu_desc_next(p_desc);
    }
    if (desc_ep_in == NULL && desc_ep_out == NULL) return false;

    int slot = slot_of_addr(dev_addr);
    bool first = slot < 0;
    if (first) {
        uint16_t vid = 0, pid = 0;
        tuh_vid_pid_get(dev_addr, &vid, &pid);
        slot = USB_MIDI_HOST_pick_slot(vid, pid);
        if (slot < 0) return false;   /* All slots taken: leave it unclaimed */
    }
    host_dev_t *d = &g_devs[slot];

    if (desc_ep_in && d->ep_in == 0) {
        if (!tuh_edpt_open(dev_addr, desc_ep_in)) desc_ep_in = NULL;
    } else {
        desc_ep_in = NULL;
    }
    if (desc_ep_out && d->ep_out == 0) {
        if (!tuh_edpt_open(dev_addr, desc_ep_out)) desc_ep_out = NULL;
    } else {
        desc_ep_out = NULL;
    }
    if (first && desc_ep_in == NULL && desc_ep_out == NULL) {
        USB_MIDI_HOST_notify_disconnected(slot);   /* Give the slot back */
        return false;
    }

    if (first) {
        d->dev_addr = dev_addr;
        d->itf_num = itf_desc->bInterfaceNumber;
        d->out_busy = false;
        memset(&d->info, 0, sizeof(d->info));
    }
    if (desc_ep_in) {
        d->ep_in = desc_ep_in->bEndpointAddress;
        d->ep_in_size = tu_edpt_packet_size(desc_ep_in);
    }
    if (desc_ep_out) {
        d->ep_out = desc_ep_out->bEndpointAddress;
        d->ep_out_size = tu_edpt_packet_size(desc_ep_out);
    }
    return true;
}

/* UTF-16LE string descriptor to ASCII, best effort */
static void utf16_to_ascii(const uint16_t *desc, char *out, size_t out_size)
{
    if (out_size == 0) return;
    out[0] = '\0';
    uint8_t bytes = (uint8_t)(desc[0] & 0xFF);
    if (bytes < 2) return;
    size_t chars = (size_t)((bytes - 2) / 2);
    if (chars > out_size - 1) chars = out_size - 1;
    for (size_t i = 0; i < chars; i++) {
        uint16_t c = desc[1 + i];
        out[i] = (c >= 0x20 && c < 0x80) ? (char)c : '?';
    }
    out[chars] = '\0';
}

static void midih_config_complete(uint8_t dev_addr)
{
    int slot = slot_of_addr(dev_addr);
    if (slot >= 0) {
        host_dev_t *d = &g_devs[slot];
        uint16_t vid = 0, pid = 0;
        tuh_vid_pid_get(dev_addr, &vid, &pid);
        d->info.vendor_id = vid;
        d->info.product_id = pid;
        d->info.midi_in_ep = d->ep_in;
        d->info.midi_out_ep = d->ep_out;
        USB_MIDI_HOST_notify_connected(slot, &d->info);
        midih_start_rx(slot);
        midih_drain_tx(slot);
        usbh_driver_set_config_complete(dev_addr, d->itf_num);
    }
}

/* The names are read in a chain of control transfers: the LANGID table
 * (devices without US English still have names), the manufacturer, the
 * product. A step that fails ends the chain; the names are optional. */
static uint16_t g_langid;

static void midih_product_cb(tuh_xfer_t *xfer)
{
    int slot = slot_of_addr((uint8_t)xfer->daddr);
    if (slot >= 0 && xfer->result == XFER_RESULT_SUCCESS) {
        utf16_to_ascii(g_str_buf, g_devs[slot].info.product, sizeof(g_devs[slot].info.product));
    }
    midih_config_complete((uint8_t)xfer->daddr);
}

static void midih_manufacturer_cb(tuh_xfer_t *xfer)
{
    uint8_t daddr = (uint8_t)xfer->daddr;
    int slot = slot_of_addr(daddr);
    if (slot >= 0 && xfer->result == XFER_RESULT_SUCCESS) {
        utf16_to_ascii(g_str_buf, g_devs[slot].info.manufacturer,
                       sizeof(g_devs[slot].info.manufacturer));
    }
    if (!tuh_descriptor_get_product_string(daddr, g_langid, g_str_buf, sizeof(g_str_buf),
                                           midih_product_cb, 0)) {
        midih_config_complete(daddr);
    }
}

static void midih_langid_cb(tuh_xfer_t *xfer)
{
    uint8_t daddr = (uint8_t)xfer->daddr;
    g_langid = 0x0409;
    if (xfer->result != XFER_RESULT_SUCCESS || (g_str_buf[0] & 0xFF) < 4) {
        midih_config_complete(daddr);
        return;
    }
    g_langid = g_str_buf[1];
    if (!tuh_descriptor_get_manufacturer_string(daddr, g_langid, g_str_buf, sizeof(g_str_buf),
                                                midih_manufacturer_cb, 0)) {
        midih_config_complete(daddr);
    }
}

static bool midih_set_config(uint8_t dev_addr, uint8_t itf_num)
{
    int slot = slot_of_addr(dev_addr);
    if (slot < 0 || itf_num != g_devs[slot].itf_num) {
        /* Another interface of the same device: configured with the first */
        usbh_driver_set_config_complete(dev_addr, itf_num);
        return true;
    }
    if (!tuh_descriptor_get_string(dev_addr, 0, 0, g_str_buf, sizeof(g_str_buf),
                                   midih_langid_cb, 0)) {
        midih_config_complete(dev_addr);
    }
    return true;
}

static bool midih_xfer_cb(uint8_t dev_addr, uint8_t ep_addr, xfer_result_t result,
                          uint32_t xferred_bytes)
{
    int slot = slot_of_addr(dev_addr);
    if (slot < 0) return false;
    host_dev_t *d = &g_devs[slot];

    if (ep_addr == d->ep_in) {
        USB_MIDI_HOST_note_in(slot, (int)result, (int)xferred_bytes);
        if (result == XFER_RESULT_SUCCESS && xferred_bytes >= 4) {
            /* No DATA_READY: the reader polls (picoruby-midi's MIDI_task) */
            USB_MIDI_HOST_push_rx_data(slot, g_ep_in_buf[slot], xferred_bytes & ~3u);
        }
        /* Keep an IN transfer outstanding: that is what lets MIDI IN arrive.
         * A STALL halts the endpoint until it is cleared, so resubmitting
         * after one would only spin. */
        if (result != XFER_RESULT_STALLED) midih_start_rx(slot);
        return true;
    }
    if (ep_addr == d->ep_out) {
        d->out_busy = false;
        if (result == XFER_RESULT_SUCCESS) midih_drain_tx(slot);
        return true;
    }
    return false;
}

static void midih_close(uint8_t dev_addr)
{
    int slot = slot_of_addr(dev_addr);
    if (slot < 0) return;
    host_dev_t *d = &g_devs[slot];
    d->dev_addr = 0;
    d->itf_num = 0;
    d->ep_in = d->ep_out = 0;
    d->ep_in_size = d->ep_out_size = 0;
    d->out_busy = false;
    USB_MIDI_HOST_notify_disconnected(slot);
}

static usbh_class_driver_t const g_midih_driver = {
    .name       = "MIDIH",
    .init       = midih_init,
    .deinit     = midih_deinit,
    .open       = midih_open,
    .set_config = midih_set_config,
    .xfer_cb    = midih_xfer_cb,
    .close      = midih_close,
};

usbh_class_driver_t const *usbh_app_driver_get_cb(uint8_t *driver_count)
{
    *driver_count = 1;
    return &g_midih_driver;
}

/*====================================================================
 * Driver lifecycle
 *
 * The application owns the host stack. Starting the driver here only sets
 * up every slot (buffers and transport bit), before the host stack starts:
 * the class driver must find them ready.
 *===================================================================*/

int USB_MIDI_HOST_start_driver(void)
{
    return alloc_devs();
}

void USB_MIDI_HOST_stop_driver(void)
{
}

#else /* !CFG_TUH_ENABLED */

int  USB_MIDI_HOST_init(void) { return -1; }
void USB_MIDI_HOST_deinit(void) {}
usb_midi_host_status_t USB_MIDI_HOST_get_status(void) { return USB_MIDI_HOST_DISCONNECTED; }
bool USB_MIDI_HOST_get_device_info(usb_midi_host_device_info_t *info) { (void)info; return false; }
int  USB_MIDI_HOST_send_packet(uint8_t c, uint8_t i, uint8_t a, uint8_t b, uint8_t d)
{ (void)c; (void)i; (void)a; (void)b; (void)d; return -1; }
int  USB_MIDI_HOST_send_raw(const uint8_t *data, size_t len) { (void)data; (void)len; return -1; }
int  USB_MIDI_HOST_bytes_available(void) { return 0; }
int  USB_MIDI_HOST_read_packet(uint8_t *out, size_t max_len) { (void)out; (void)max_len; return 0; }
usb_midi_host_status_t USB_MIDI_HOST_dev_status(int slot) { (void)slot; return USB_MIDI_HOST_DISCONNECTED; }
bool USB_MIDI_HOST_dev_info(int slot, usb_midi_host_device_info_t *info) { (void)slot; (void)info; return false; }
int  USB_MIDI_HOST_dev_send_packet(int slot, uint8_t c, uint8_t i, uint8_t a, uint8_t b, uint8_t d)
{ (void)slot; (void)c; (void)i; (void)a; (void)b; (void)d; return -1; }
int  USB_MIDI_HOST_dev_bytes_available(int slot) { (void)slot; return 0; }
int  USB_MIDI_HOST_dev_read_packet(int slot, uint8_t *out, size_t max_len)
{ (void)slot; (void)out; (void)max_len; return 0; }
uint16_t USB_MIDI_HOST_dev_bit(int slot) { (void)slot; return 0; }
bool USB_MIDI_HOST_dev_stats(int slot, usb_midi_host_stats_t *st) { (void)slot; (void)st; return false; }
void USB_MIDI_HOST_note_in(int slot, int status, int bytes) { (void)slot; (void)status; (void)bytes; }
void USB_MIDI_HOST_push_rx_data(int slot, const uint8_t *data, size_t len) { (void)slot; (void)data; (void)len; }
bool USB_MIDI_HOST_pop_tx_packet(int slot, uint8_t *out) { (void)slot; (void)out; return false; }
int  USB_MIDI_HOST_tx_queue_depth(void) { return 0; }
int  USB_MIDI_HOST_pick_slot(uint16_t vid, uint16_t pid) { (void)vid; (void)pid; return -1; }
void USB_MIDI_HOST_notify_connected(int slot, const usb_midi_host_device_info_t *info) { (void)slot; (void)info; }
void USB_MIDI_HOST_notify_disconnected(int slot) { (void)slot; }
int  USB_MIDI_HOST_start_driver(void) { return -1; }
void USB_MIDI_HOST_stop_driver(void) {}
void USB_MIDI_HOST_set_allocator(void *(*r)(void *, size_t), void (*f)(void *)) { (void)r; (void)f; }
void USB_MIDI_HOST_service(void) {}

#endif /* CFG_TUH_ENABLED */
