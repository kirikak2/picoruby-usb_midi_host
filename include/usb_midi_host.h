/*
 * PicoRuby USB-MIDI Host Driver
 *
 * USB MIDI transport layer for PicoRuby
 */

#ifndef USB_MIDI_HOST_DEFINED_H_
#define USB_MIDI_HOST_DEFINED_H_

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Devices: up to USB_MIDI_HOST_MAX_DEVICES at once (through a hub), each in
 * a slot of its own with its own buffers and transport bit
 * (picoruby-midi_transport; no bit is reserved). Slot 0 is the historical
 * one: the functions without a slot argument, USB_MIDI.instance; it takes
 * its bit when the host starts. Slots 1.. take theirs the first time a
 * device takes them; a device that comes back goes to the slot it had
 * (same VID / PID), so its bit stays. USB_MIDI_HOST_dev_bit() tells it.
 */
#ifndef USB_MIDI_HOST_MAX_DEVICES
#define USB_MIDI_HOST_MAX_DEVICES 4
#endif

/*
 * Device status enumeration
 */
typedef enum {
    USB_MIDI_HOST_DISCONNECTED = 0,
    USB_MIDI_HOST_CONNECTED,
    USB_MIDI_HOST_INITIALIZING,
    USB_MIDI_HOST_ERROR
} usb_midi_host_status_t;

/*
 * Device information structure
 */
typedef struct {
    uint16_t vendor_id;
    uint16_t product_id;
    char manufacturer[64];
    char product[64];
    uint8_t midi_in_ep;
    uint8_t midi_out_ep;
} usb_midi_host_device_info_t;

/*
 * Ring buffer for MIDI IN (SPSC - Single Producer Single Consumer)
 */
#define USB_MIDI_HOST_RX_BUFFER_SIZE 1024

/* SPSC ring buffer. The 1KB payload used to live inline in this struct,
 * but on ESP32-P4 keeping ~1KB of inline buffer in .bss perturbed the
 * internal-DRAM .bss layout enough to cause LCD-blank-on-boot under
 * idf.py monitor (see CLAUDE.md: "static 変数に 数百 byte 以上の inline
 * buffer を持たせると..."). The data buffer is now heap-allocated at
 * init time. */
typedef struct {
    volatile uint32_t head;  /* Written by USB task */
    volatile uint32_t tail;  /* Written by Ruby task */
    volatile uint8_t *data;
} usb_midi_host_rx_buffer_t;

/*
 * TX event for FreeRTOS queue
 */
typedef struct {
    uint8_t packet[4];  /* USB-MIDI packet: [CIN+Cable][MIDI1][MIDI2][MIDI3] */
} usb_midi_host_tx_event_t;

/*
 * USB-MIDI Code Index Numbers (CIN)
 */
#define USB_MIDI_HOST_CIN_MISC              0x00
#define USB_MIDI_HOST_CIN_CABLE_EVENT       0x01
#define USB_MIDI_HOST_CIN_SYSCOMMON_2       0x02
#define USB_MIDI_HOST_CIN_SYSCOMMON_3       0x03
#define USB_MIDI_HOST_CIN_SYSEX_START       0x04
#define USB_MIDI_HOST_CIN_SYSCOMMON_1       0x05
#define USB_MIDI_HOST_CIN_SYSEX_END_2       0x06
#define USB_MIDI_HOST_CIN_SYSEX_END_3       0x07
#define USB_MIDI_HOST_CIN_NOTE_OFF          0x08
#define USB_MIDI_HOST_CIN_NOTE_ON           0x09
#define USB_MIDI_HOST_CIN_POLY_KEY          0x0A
#define USB_MIDI_HOST_CIN_CONTROL_CHANGE    0x0B
#define USB_MIDI_HOST_CIN_PROGRAM_CHANGE    0x0C
#define USB_MIDI_HOST_CIN_CHANNEL_PRESSURE  0x0D
#define USB_MIDI_HOST_CIN_PITCH_BEND        0x0E
#define USB_MIDI_HOST_CIN_SINGLE_BYTE       0x0F

/*
 * MIDI Status bytes
 */
#define MIDI_STATUS_NOTE_OFF           0x80
#define MIDI_STATUS_NOTE_ON            0x90
#define MIDI_STATUS_POLY_AFTERTOUCH    0xA0
#define MIDI_STATUS_CONTROL_CHANGE     0xB0
#define MIDI_STATUS_PROGRAM_CHANGE     0xC0
#define MIDI_STATUS_CHANNEL_PRESSURE   0xD0
#define MIDI_STATUS_PITCH_BEND         0xE0
#define MIDI_STATUS_SYSEX_START        0xF0
#define MIDI_STATUS_MTC_QUARTER        0xF1
#define MIDI_STATUS_SONG_POSITION      0xF2
#define MIDI_STATUS_SONG_SELECT        0xF3
#define MIDI_STATUS_TUNE_REQUEST       0xF6
#define MIDI_STATUS_SYSEX_END          0xF7
#define MIDI_STATUS_TIMING_CLOCK       0xF8
#define MIDI_STATUS_START              0xFA
#define MIDI_STATUS_CONTINUE           0xFB
#define MIDI_STATUS_STOP               0xFC
#define MIDI_STATUS_ACTIVE_SENSING     0xFE
#define MIDI_STATUS_SYSTEM_RESET       0xFF

/*
 * Core API
 */

/* Initialize USB MIDI subsystem */
int USB_MIDI_HOST_init(void);

/* Deinitialize USB MIDI subsystem */
void USB_MIDI_HOST_deinit(void);

/* Get current connection status */
usb_midi_host_status_t USB_MIDI_HOST_get_status(void);

/* Get connected device info (returns false if not connected) */
bool USB_MIDI_HOST_get_device_info(usb_midi_host_device_info_t *info);

/*
 * MIDI OUT (Ruby -> USB Device)
 */

/* Send a single USB-MIDI packet */
int USB_MIDI_HOST_send_packet(uint8_t cable, uint8_t cin,
                         uint8_t midi1, uint8_t midi2, uint8_t midi3);

/* Send raw data (multiple packets) */
int USB_MIDI_HOST_send_raw(const uint8_t *data, size_t len);

/*
 * MIDI IN (USB Device -> Ruby)
 */

/* Get number of bytes available in RX buffer */
int USB_MIDI_HOST_bytes_available(void);

/* Read packets from RX buffer */
int USB_MIDI_HOST_read_packet(uint8_t *out_buffer, size_t max_len);

/*
 * Per slot (0..USB_MIDI_HOST_MAX_DEVICES-1). The functions above are these
 * for slot 0.
 */
usb_midi_host_status_t USB_MIDI_HOST_dev_status(int slot);
bool USB_MIDI_HOST_dev_info(int slot, usb_midi_host_device_info_t *info);
int  USB_MIDI_HOST_dev_send_packet(int slot, uint8_t cable, uint8_t cin,
                                   uint8_t midi1, uint8_t midi2, uint8_t midi3);
int  USB_MIDI_HOST_dev_bytes_available(int slot);
int  USB_MIDI_HOST_dev_read_packet(int slot, uint8_t *out_buffer, size_t max_len);

/* The slot's transport bit (whichever was free when it registered: slot 0
 * once the host started, the others once a device first took them; 0
 * before that) */
uint16_t USB_MIDI_HOST_dev_bit(int slot);

/* What has come in on a slot since its device connected (for the screen) */
typedef struct {
    uint32_t in_done;       /* MIDI IN transfers completed (any status) */
    uint32_t in_bytes;      /* Bytes they brought */
    uint32_t read_bytes;    /* Bytes read out of the RX buffer */
    int last_status;        /* usb_transfer_status_t of the last one, -1: none yet */
    uint32_t tx_dropped;    /* Packets sent while the TX queue was full */
} usb_midi_host_stats_t;

bool USB_MIDI_HOST_dev_stats(int slot, usb_midi_host_stats_t *st);

/*
 * Bridge functions (called from USB Host task)
 */

/* A MIDI IN transfer completed with `status` and `bytes` (for the stats) */
void USB_MIDI_HOST_note_in(int slot, int status, int bytes);

/* Push received data to the slot's RX buffer */
void USB_MIDI_HOST_push_rx_data(int slot, const uint8_t *data, size_t len);

/* Pop a TX packet from the slot's queue */
bool USB_MIDI_HOST_pop_tx_packet(int slot, uint8_t *out_packet);

/* Packets were queued: wake the driver task to send them (the driver
 * implements it; safe from any task, not from an ISR) */
void USB_MIDI_HOST_kick_tx(void);

/* Get number of packets waiting in slot 0's TX queue */
int USB_MIDI_HOST_tx_queue_depth(void);

/* The slot for a device with these IDs: the free one it had before, else a
 * free one no device had, else any free one (-1 when all are taken). The
 * driver calls it once it knows the device is MIDI. */
int USB_MIDI_HOST_pick_slot(uint16_t vendor_id, uint16_t product_id);

/* Notify device connection / disconnection on a slot */
void USB_MIDI_HOST_notify_connected(int slot, const usb_midi_host_device_info_t *info);
void USB_MIDI_HOST_notify_disconnected(int slot);

/*
 * Reference USB Host driver (ports/esp32)
 *
 * USB_MIDI_HOST_start_driver() bootstraps the ESP-IDF USB Host stack,
 * pins a class-driver task to Core 0 (handles enumeration / interface
 * claim / endpoint setup / hot-plug), and pins a USB-lib-events task
 * to Core 0 that drives usb_host_lib_handle_events(). After this call
 * the gem fully owns the USB Host stack: MIDI devices plugged into
 * the host port enumerate automatically and the ring buffer / TX
 * queue API above just works.
 *
 * Returns 0 on success, -1 on error.
 */
int  USB_MIDI_HOST_start_driver(void);
void USB_MIDI_HOST_stop_driver(void);

#ifdef __cplusplus
}
#endif

#endif /* USB_MIDI_HOST_DEFINED_H_ */
