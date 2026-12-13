# USB_MIDI_HOST as a picoruby-midibase transport, like UART::MIDI: getevent /
# putevent / handle, so each device (slot) can be a MIDIBASE::Router source
# and sink.
#
# Not in mrblib/: a build without picoruby-midibase (MIDoRI, which uses
# picoruby-midi) has no MIDIBASE to include. A build that has it adds this
# file in its build config (mruby only, as picoruby-midibase is):
#
#   conf.gem github: 'kirikak2/picoruby-usb_midi_host' do |spec|
#     spec.add_dependency 'picoruby-midibase'
#     spec.rbfiles << "#{spec.dir}/mrblib_midibase/usb_midi_host_midibase.rb"
#   end
#
# getevent and read_available both take from the slot's buffer of what the
# device sent: use one or the other. getevent waits while nothing is
# plugged in, and goes on with the device that comes to the slot.
#
#   kb = USB_MIDI_HOST.find("J-6") || USB_MIDI_HOST.instance
#   router = MIDIBASE::Router.new
#   router.connect(:kb, synth)
#   Task.new { loop { router.emit(:kb, kb.getevent) } }
class USB_MIDI_HOST
  include ::MIDIBASE

  def initialize(slot = 0, time_signature: [4, 4], max_sysex_bytes: ::MIDIBASE::DEFAULT_MAX_SYSEX_BYTES)
    @slot = slot
    _init if slot == 0
    initialize_midibase(time_signature: time_signature, max_sysex_bytes: max_sysex_bytes)
  end

  # One message to the device. USB-MIDI sends whole messages in packets, so
  # this encodes the message and packs it at once, instead of writing it a
  # byte at a time as MIDIBASE#putevent does.
  # @return [Integer, false] bytes sent, or false (not connected / buffer full)
  def putevent(command, *values)
    encoded = ::MIDIBASE.encode(command, *values)
    size = encoded.size
    bytes = "\0" * size
    i = 0
    while i < size
      bytes.setbyte(i, encoded[i])
      i += 1
    end
    _write_message(bytes, @slot) < 0 ? false : size
  end

  private def midi_read_byte
    _read_byte(@slot)
  end

  # A lone byte, as USB-MIDI's single-byte packet (CIN 0xF). putevent does
  # not come here.
  private def midi_write_byte(byte)
    _send_packet(0, 0x0F, byte, 0, 0, @slot)
  end
end
