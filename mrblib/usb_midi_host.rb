# USB-MIDI Host transport layer
#
# Provides low-level USB MIDI communication for PicoRuby.
# Use picoruby-midi for high-level MIDI operations.
#
# Several devices can be plugged in at once (through a hub, up to
# MAX_DEVICES). Each is on a slot of its own, a transport of its own:
#
#   USB_MIDI_HOST.instance              # slot 0: the first device (as before)
#   USB_MIDI_HOST.find("J-6")           # the one plugged in by product name
#   USB_MIDI_HOST.find(vendor_id: 0x0582, product_id: 0x02a0)
#   USB_MIDI_HOST.devices               # every one plugged in now
#   MIDI::Device.new(USB_MIDI_HOST.find("J-6"))
#
# Slots go by the order devices are plugged in (one that comes back gets its
# slot back while no other took it), so pick a device by name rather than by
# slot when there are several.
class USB_MIDI_HOST
  # The transport of a slot (0: the first device)
  def self.instance(slot = 0)
    $__usb_midi_host_instances__ = [] unless $__usb_midi_host_instances__
    $__usb_midi_host_instances__[slot] = new(slot) unless $__usb_midi_host_instances__[slot]
    $__usb_midi_host_instances__[slot]
  end

  # The devices plugged in now, by slot
  def self.devices
    list = []
    i = 0
    while i < MAX_DEVICES
      dev = instance(i)
      list << dev if dev.connected?
      i += 1
    end
    list
  end

  # The device plugged in whose product name is `product` (and / or with
  # these IDs), or nil
  def self.find(product = nil, vendor_id: nil, product_id: nil)
    devices.each do |dev|
      info = dev.device_info
      next unless info
      next if product && info[:product] != product
      next if vendor_id && info[:vendor_id] != vendor_id
      next if product_id && info[:product_id] != product_id
      return dev
    end
    nil
  end

  # Initialize USB MIDI subsystem
  def initialize(slot = 0)
    @slot = slot
    _init if slot == 0
  end

  attr_reader :slot

  # The slot's transport bit (picoruby-midi_transport's registry, what
  # picoruby-midi routes by). No bit is reserved: slot 0 has one once the
  # host started, the others once a device first took them; 0 before
  def transport_id
    _bit(@slot)
  end

  # Get current connection status
  # Returns: DISCONNECTED, CONNECTED, INITIALIZING, or ERROR
  def status
    _get_status(@slot)
  end

  # Check if a MIDI device is connected
  def connected?
    status == CONNECTED
  end

  # Get connected device information
  # Returns Hash with keys:
  #   :vendor_id, :product_id, :manufacturer, :product,
  #   :midi_in_ep, :midi_out_ep
  # Returns nil if not connected
  def device_info
    return nil unless connected?
    _get_device_info(@slot)
  end

  # Open a MIDI device for use with picoruby-midi
  # Returns self as transport handle
  def open_device
    return nil unless connected?
    self
  end

  # Send a USB-MIDI packet
  # @param cable [Integer] Cable number (0-15)
  # @param cin [Integer] Code Index Number (see CIN_* constants)
  # @param midi1 [Integer] First MIDI byte (status)
  # @param midi2 [Integer] Second MIDI byte (data 1)
  # @param midi3 [Integer] Third MIDI byte (data 2)
  # @return [Integer] 0 on success, -1 on error
  def send_packet(cable, cin, midi1, midi2, midi3)
    _send_packet(cable, cin, midi1, midi2, midi3, @slot)
  end

  # Get number of bytes available in receive buffer
  def bytes_available
    _bytes_available(@slot)
  end

  # Read available MIDI packets
  # Returns binary String containing USB-MIDI packets (4 bytes each)
  # Returns nil if no data available
  def read_available
    _read_available(@slot)
  end
end
