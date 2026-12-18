# picoruby-usb_midi_host

USB-MIDI Host transport layer for PicoRuby.

Implements a USB MIDI Host: enumerates attached USB MIDI devices, parses
their interface descriptors, claims the MIDI Streaming subclass, and
exposes the bulk IN/OUT endpoints as a `picoruby-midi` Transport, or, without
picoruby-midi, as a [picoruby-midibase](#with-picoruby-midibase) transport. On
ESP32 the ESP-IDF USB Host driver is bundled inside the gem (see
`ports/esp32/usb_host_driver.c`) so the gem alone is sufficient — the
host application only needs to call the public API. On RP2040 / RP2350 the
gem provides a TinyUSB class driver and the application keeps the host
stack (see [RP2040 / RP2350](#rp2040--rp2350)).

## Usage

```ruby
require 'midi'
require 'usb_midi_host'

usb = USB_MIDI_HOST.instance
puts "Waiting for USB MIDI device..."
sleep 0.1 until usb.connected?

device = MIDI::Device.new(usb)
device.note_on(60, 100)
sleep 1
device.note_off(60)
```

Receive USB MIDI events:

```ruby
input = MIDI::Input.new(device)
input.on(:note_on)  { |e| puts "note on  #{e[:note]} vel=#{e[:velocity]}" }
input.on(:note_off) { |e| puts "note off #{e[:note]}" }
input.start
loop do
  input.process
  sleep_ms 5
end
```

## API

### Methods

- `USB_MIDI_HOST.instance(slot = 0)` - The handle of a slot (0: the first
  device). Lazily initializes the USB host stack on first call.
- `USB_MIDI_HOST.find(product = nil, vendor_id: nil, product_id: nil)` - The
  device plugged in by product name and / or IDs, or nil. Slots go by the
  order devices are plugged in, so pick by name when there are several.
- `USB_MIDI_HOST.devices` - Every device plugged in now.
- `#slot`, `#transport_id` (the slot's picoruby-midi transport bit; 0 until a
  device has taken the slot)
- `transport_id` - Returns 1 (`MIDI_TRANSPORT_ID_USB`)
- `connected?` / `status` - `DISCONNECTED`, `INITIALIZING`, `CONNECTED`,
  `ERROR`
- `device_info` - Hash with `:vendor_id`, `:product_id`,
  `:manufacturer`, `:product`, `:midi_in_ep`, `:midi_out_ep`. Returns
  nil when no device is connected.
- `send_packet(cable, cin, midi1, midi2, midi3)` - Send one USB-MIDI
  4-byte packet
- `open_device` - Returns self once a device is connected, otherwise nil
- `_stats(slot)` - `[in_done, in_bytes, read_bytes, last_status]`: the MIDI
  IN transfers completed since the device connected, the bytes they brought,
  the bytes read out, and the last transfer's status (-1: none yet). Tells a
  device that never delivers MIDI IN from input lost further on. mruby only.

## RP2040 / RP2350

`ports/rp2350/usb_midi_host.c` is a USB-MIDI class driver for TinyUSB
(pico-sdk 2.x ships TinyUSB 0.18, which has no MIDI host class), handed
to the host stack through `usbh_app_driver_get_cb()`. The application owns
the host stack: it configures the controller (PIO-USB, say), calls
`tusb_init()` and runs `tuh_task()`; other class drivers (a HID keyboard)
keep working next to it, through a hub. The application must not define
`usbh_app_driver_get_cb()` itself.

```c
#include "usb_midi_host.h"
#include "usb_midi_host_rp2350.h"

/* At boot, before the host stack starts */
USB_MIDI_HOST_set_allocator(my_realloc, my_free);   /* optional */
USB_MIDI_HOST_start_driver();   /* every slot: buffers and transport bit */
tusb_init(...);

/* In task context, as often as the USB stack is served */
USB_MIDI_HOST_service();        /* report connects / disconnects */
```

- `tuh_task()` may run in task context or in an interrupt handler. The
  class driver allocates nothing and does not call into the transport
  registry: `USB_MIDI_HOST_start_driver()` sets up and registers every slot
  beforehand, and `USB_MIDI_HOST_service()` reports what the driver marked.
- The API takes `USB_MIDI_HOST_port_lock()` / `_unlock()` around what the
  driver also touches (the rings, the endpoints). The gem's definitions are
  weak and do nothing, which is right when `tuh_task()` runs in task
  context. An application that runs it in an interrupt handler defines both
  to mask that handler (doing nothing inside it); they must nest.
- `USB_MIDI_HOST_set_allocator()` gives the slot table and the rings
  another heap (PSRAM) when the C library's is small; the transfer buffers
  stay in static memory for the host controller.
- The driver reads the LANGID table before the names, so devices without US
  English still report them. A device whose MIDI IN and OUT sit on two
  MIDIStreaming interfaces keeps one slot.
- A device is enumerated only if its configuration descriptor fits
  `CFG_TUH_ENUMERATION_BUFSIZE`; devices with audio interfaces next to MIDI
  need more than TinyUSB's default (512 is enough for many).
- `USB_MIDI_HOST_RP2350_RX_SIZE` (default `USB_MIDI_HOST_RX_BUFFER_SIZE`)
  sets the receive ring of each slot.

## With picoruby-midibase

Without picoruby-midi, each device (slot) can be a picoruby-midibase
transport (mruby only): `getevent` / `putevent` / `handle`, a source and sink
of `MIDIBASE::Router`, like upstream's `UART::MIDI`. The file is
`mrblib_midibase/usb_midi_host_midibase.rb`, added by a build that has
picoruby-midibase:

```ruby
conf.gem github: 'kirikak2/picoruby-usb_midi_host' do |spec|
  spec.add_dependency 'picoruby-midibase'
  spec.rbfiles << "#{spec.dir}/mrblib_midibase/usb_midi_host_midibase.rb"
end
```

```ruby
kb = USB_MIDI_HOST.find("J-6") || USB_MIDI_HOST.instance
router = MIDIBASE::Router.new
router.connect(:kb, synth)
Task.new { loop { router.emit(:kb, kb.getevent) } }
kb.putevent(:control_change, 0, 74, 64)
```

`getevent` and `read_available` take from the same buffer: use one or the
other. `getevent` waits while the slot is empty and goes on with the device
that comes to it.

## Notes

- Ports: ESP32 (ESP-IDF USB Host, bundled) and RP2040 / RP2350 (a TinyUSB
  class driver; the application keeps the host stack).
- One instance per slot. Slot 0 is the first device. Further devices on a hub (up to
  `USB_MIDI_HOST_MAX_DEVICES`, 4) get a slot and a transport bit of their
  own (`USB_MIDI_HOST_dev_*` / `USB_MIDI_HOST_dev_bit()` in C), routable
  with `MIDI.route`; a device that comes back gets its slot back.
- The gem depends on
  [picoruby-midi_transport](https://github.com/kirikak2/picoruby-midi_transport),
  not on picoruby-midi: the slots register there (as packet sources) and
  report connects and disconnects there, and picoruby-midi, when it is in
  the build, listens. No bit is reserved: each slot gets whichever is free.
  An ESP-IDF component compiling `ports/esp32/` adds that gem's `include/`
  to its include path.
- Hot-plug aware — `connected?` flips back to false on disconnect, and
  the next plug re-enumerates automatically.
