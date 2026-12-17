/*
 * PicoRuby USB-MIDI - mruby bindings
 */

#include <mruby.h>
#include <mruby/presym.h>
#include <mruby/data.h>
#include <mruby/class.h>
#include <mruby/variable.h>
#include <mruby/string.h>
#include <mruby/hash.h>
#include <mruby/array.h>

#include "../../include/usb_midi_host.h"
#include "midi_packet.h"   /* picoruby-midi_transport */

/*
 * USB_MIDI_HOST._init
 * Initialize USB MIDI subsystem
 */
static mrb_value
mrb_usb_midi_init(mrb_state *mrb, mrb_value self)
{
    int ret = USB_MIDI_HOST_init();
    return mrb_fixnum_value(ret);
}

/* The optional slot argument of the methods below (default 0, the first
 * device); see USB_MIDI_HOST_MAX_DEVICES */
static int
get_slot(mrb_state *mrb)
{
    mrb_int slot = 0;
    mrb_get_args(mrb, "|i", &slot);
    return (int)slot;
}

/*
 * USB_MIDI_HOST._get_status(slot = 0)
 * Returns status as integer
 */
static mrb_value
mrb_usb_midi_get_status(mrb_state *mrb, mrb_value self)
{
    usb_midi_host_status_t status = USB_MIDI_HOST_dev_status(get_slot(mrb));
    return mrb_fixnum_value((mrb_int)status);
}

/*
 * USB_MIDI_HOST._bit(slot = 0)
 * The slot's transport bit (0 until a device has taken the slot)
 */
static mrb_value
mrb_usb_midi_bit(mrb_state *mrb, mrb_value self)
{
    return mrb_fixnum_value((mrb_int)USB_MIDI_HOST_dev_bit(get_slot(mrb)));
}

/*
 * USB_MIDI_HOST._stats(slot = 0)
 * What has come in on the slot since its device connected:
 * [in_done, in_bytes, read_bytes, last_status] (usb_midi_host_stats_t)
 */
static mrb_value
mrb_usb_midi_stats(mrb_state *mrb, mrb_value self)
{
    usb_midi_host_stats_t st;
    if (!USB_MIDI_HOST_dev_stats(get_slot(mrb), &st)) return mrb_nil_value();
    mrb_value ary = mrb_ary_new_capa(mrb, 4);
    mrb_ary_push(mrb, ary, mrb_fixnum_value((mrb_int)st.in_done));
    mrb_ary_push(mrb, ary, mrb_fixnum_value((mrb_int)st.in_bytes));
    mrb_ary_push(mrb, ary, mrb_fixnum_value((mrb_int)st.read_bytes));
    mrb_ary_push(mrb, ary, mrb_fixnum_value((mrb_int)st.last_status));
    return ary;
}

/*
 * USB_MIDI_HOST._get_device_info(slot = 0)
 * Returns device info as Hash or nil
 */
static mrb_value
mrb_usb_midi_get_device_info(mrb_state *mrb, mrb_value self)
{
    usb_midi_host_device_info_t info;

    if (!USB_MIDI_HOST_dev_info(get_slot(mrb), &info)) {
        return mrb_nil_value();
    }

    mrb_value hash = mrb_hash_new(mrb);

    mrb_hash_set(mrb, hash,
                 mrb_symbol_value(MRB_SYM(vendor_id)),
                 mrb_fixnum_value(info.vendor_id));

    mrb_hash_set(mrb, hash,
                 mrb_symbol_value(MRB_SYM(product_id)),
                 mrb_fixnum_value(info.product_id));

    mrb_hash_set(mrb, hash,
                 mrb_symbol_value(MRB_SYM(manufacturer)),
                 mrb_str_new_cstr(mrb, info.manufacturer));

    mrb_hash_set(mrb, hash,
                 mrb_symbol_value(MRB_SYM(product)),
                 mrb_str_new_cstr(mrb, info.product));

    mrb_hash_set(mrb, hash,
                 mrb_symbol_value(MRB_SYM(midi_in_ep)),
                 mrb_fixnum_value(info.midi_in_ep));

    mrb_hash_set(mrb, hash,
                 mrb_symbol_value(MRB_SYM(midi_out_ep)),
                 mrb_fixnum_value(info.midi_out_ep));

    return hash;
}

/*
 * USB_MIDI_HOST._send_packet(cable, cin, midi1, midi2, midi3, slot = 0)
 * Send a single USB-MIDI packet
 */
static mrb_value
mrb_usb_midi_send_packet(mrb_state *mrb, mrb_value self)
{
    mrb_int cable, cin, midi1, midi2, midi3, slot = 0;

    mrb_get_args(mrb, "iiiii|i", &cable, &cin, &midi1, &midi2, &midi3, &slot);

    int ret = USB_MIDI_HOST_dev_send_packet(
        (int)slot, (uint8_t)cable, (uint8_t)cin,
        (uint8_t)midi1, (uint8_t)midi2, (uint8_t)midi3
    );

    return mrb_fixnum_value(ret);
}

/*
 * USB_MIDI_HOST._bytes_available(slot = 0)
 * Returns number of bytes available in RX buffer
 */
static mrb_value
mrb_usb_midi_bytes_available(mrb_state *mrb, mrb_value self)
{
    int available = USB_MIDI_HOST_dev_bytes_available(get_slot(mrb));
    return mrb_fixnum_value(available);
}

/*
 * USB_MIDI_HOST._read_available(slot = 0)
 * Read available packets as String (binary)
 */
static mrb_value
mrb_usb_midi_read_available(mrb_state *mrb, mrb_value self)
{
    int slot = get_slot(mrb);
    int available = USB_MIDI_HOST_dev_bytes_available(slot);

    if (available < 4) {
        return mrb_nil_value();
    }

    /* Allocate buffer for reading */
    uint8_t buffer[64];  /* Max 16 packets */
    size_t max_read = (available > 64) ? 64 : available;

    int read_len = USB_MIDI_HOST_dev_read_packet(slot, buffer, max_read);

    if (read_len <= 0) {
        return mrb_nil_value();
    }

    return mrb_str_new(mrb, (const char *)buffer, read_len);
}

/*
 * For the picoruby-midibase transport (mrblib_midibase/, mruby only):
 * MIDIBASE parses a byte stream and encodes whole messages, USB-MIDI
 * carries 4-byte packets.
 */

/* What is left of each slot's packet that _read_byte is handing out */
static midi_packet_reader_t s_readers[USB_MIDI_HOST_MAX_DEVICES];

static int
read_packet(void *arg, uint8_t pkt[4])
{
    return USB_MIDI_HOST_dev_read_packet((int)(intptr_t)arg, pkt, 4);
}

/*
 * USB_MIDI_HOST#_read_byte(slot = 0) -> the next MIDI byte the device sent,
 * or nil
 */
static mrb_value
mrb_usb_midi_read_byte(mrb_state *mrb, mrb_value self)
{
    int slot = get_slot(mrb);
    if (slot < 0 || slot >= USB_MIDI_HOST_MAX_DEVICES) return mrb_nil_value();
    int b = midi_packet_reader_next(&s_readers[slot], read_packet, (void *)(intptr_t)slot);
    return b < 0 ? mrb_nil_value() : mrb_fixnum_value(b);
}

static int
write_packet(void *arg, uint8_t cin, uint8_t b1, uint8_t b2, uint8_t b3)
{
    return USB_MIDI_HOST_dev_send_packet((int)(intptr_t)arg, 0, cin, b1, b2, b3);
}

/*
 * USB_MIDI_HOST#_write_message(bytes, slot = 0) -> bytes sent, or -1
 * `bytes` is one whole message as MIDIBASE.encode makes it.
 */
static mrb_value
mrb_usb_midi_write_message(mrb_state *mrb, mrb_value self)
{
    mrb_value str;
    mrb_int slot = 0;
    mrb_get_args(mrb, "S|i", &str, &slot);
    size_t n = RSTRING_LEN(str);
    int ret = midi_packet_send_message((const uint8_t *)RSTRING_PTR(str), n,
                                       write_packet, (void *)(intptr_t)slot);
    return mrb_fixnum_value(ret == 0 ? (mrb_int)n : -1);
}

/*
 * Gem initialization
 */
void
mrb_picoruby_usb_midi_host_gem_init(mrb_state *mrb)
{
    struct RClass *class_USB_MIDI_HOST;

    class_USB_MIDI_HOST = mrb_define_class_id(mrb, MRB_SYM(USB_MIDI_HOST), mrb->object_class);

    /* Constants */
    mrb_define_const_id(mrb, class_USB_MIDI_HOST, MRB_SYM(DISCONNECTED),
                        mrb_fixnum_value(USB_MIDI_HOST_DISCONNECTED));
    mrb_define_const_id(mrb, class_USB_MIDI_HOST, MRB_SYM(CONNECTED),
                        mrb_fixnum_value(USB_MIDI_HOST_CONNECTED));
    mrb_define_const_id(mrb, class_USB_MIDI_HOST, MRB_SYM(INITIALIZING),
                        mrb_fixnum_value(USB_MIDI_HOST_INITIALIZING));
    mrb_define_const_id(mrb, class_USB_MIDI_HOST, MRB_SYM(ERROR),
                        mrb_fixnum_value(USB_MIDI_HOST_ERROR));

    mrb_define_const_id(mrb, class_USB_MIDI_HOST, MRB_SYM(MAX_DEVICES),
                        mrb_fixnum_value(USB_MIDI_HOST_MAX_DEVICES));

    /* CIN constants */
    mrb_define_const_id(mrb, class_USB_MIDI_HOST, MRB_SYM(CIN_NOTE_OFF),
                        mrb_fixnum_value(USB_MIDI_HOST_CIN_NOTE_OFF));
    mrb_define_const_id(mrb, class_USB_MIDI_HOST, MRB_SYM(CIN_NOTE_ON),
                        mrb_fixnum_value(USB_MIDI_HOST_CIN_NOTE_ON));
    mrb_define_const_id(mrb, class_USB_MIDI_HOST, MRB_SYM(CIN_CONTROL_CHANGE),
                        mrb_fixnum_value(USB_MIDI_HOST_CIN_CONTROL_CHANGE));
    mrb_define_const_id(mrb, class_USB_MIDI_HOST, MRB_SYM(CIN_PROGRAM_CHANGE),
                        mrb_fixnum_value(USB_MIDI_HOST_CIN_PROGRAM_CHANGE));
    mrb_define_const_id(mrb, class_USB_MIDI_HOST, MRB_SYM(CIN_PITCH_BEND),
                        mrb_fixnum_value(USB_MIDI_HOST_CIN_PITCH_BEND));
    mrb_define_const_id(mrb, class_USB_MIDI_HOST, MRB_SYM(CIN_SINGLE_BYTE),
                        mrb_fixnum_value(USB_MIDI_HOST_CIN_SINGLE_BYTE));
    mrb_define_const_id(mrb, class_USB_MIDI_HOST, MRB_SYM(CIN_SYSEX_START),
                        mrb_fixnum_value(USB_MIDI_HOST_CIN_SYSEX_START));
    mrb_define_const_id(mrb, class_USB_MIDI_HOST, MRB_SYM(CIN_SYSEX_END_2),
                        mrb_fixnum_value(USB_MIDI_HOST_CIN_SYSEX_END_2));
    mrb_define_const_id(mrb, class_USB_MIDI_HOST, MRB_SYM(CIN_SYSEX_END_3),
                        mrb_fixnum_value(USB_MIDI_HOST_CIN_SYSEX_END_3));

    /* Methods */
    mrb_define_method_id(mrb, class_USB_MIDI_HOST, MRB_SYM(_init),
                         mrb_usb_midi_init, MRB_ARGS_NONE());
    mrb_define_method_id(mrb, class_USB_MIDI_HOST, MRB_SYM(_get_status),
                         mrb_usb_midi_get_status, MRB_ARGS_OPT(1));
    mrb_define_method_id(mrb, class_USB_MIDI_HOST, MRB_SYM(_bit),
                         mrb_usb_midi_bit, MRB_ARGS_OPT(1));
    mrb_define_method_id(mrb, class_USB_MIDI_HOST, MRB_SYM(_stats),
                         mrb_usb_midi_stats, MRB_ARGS_OPT(1));
    mrb_define_method_id(mrb, class_USB_MIDI_HOST, MRB_SYM(_get_device_info),
                         mrb_usb_midi_get_device_info, MRB_ARGS_OPT(1));
    mrb_define_method_id(mrb, class_USB_MIDI_HOST, MRB_SYM(_send_packet),
                         mrb_usb_midi_send_packet, MRB_ARGS_ARG(5, 1));
    mrb_define_method_id(mrb, class_USB_MIDI_HOST, MRB_SYM(_bytes_available),
                         mrb_usb_midi_bytes_available, MRB_ARGS_OPT(1));
    mrb_define_method_id(mrb, class_USB_MIDI_HOST, MRB_SYM(_read_available),
                         mrb_usb_midi_read_available, MRB_ARGS_OPT(1));
    mrb_define_method_id(mrb, class_USB_MIDI_HOST, MRB_SYM(_read_byte),
                         mrb_usb_midi_read_byte, MRB_ARGS_OPT(1));
    mrb_define_method_id(mrb, class_USB_MIDI_HOST, MRB_SYM(_write_message),
                         mrb_usb_midi_write_message, MRB_ARGS_ARG(1, 1));
}

void
mrb_picoruby_usb_midi_host_gem_final(mrb_state *mrb)
{
    /* Keep the transport up: the USB host driver task outlives the VM and
     * still uses the TX queue, and a connected device stays connected
     * across scripts. */
}
