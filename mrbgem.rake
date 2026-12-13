MRuby::Gem::Specification.new('picoruby-usb_midi_host') do |spec|
  spec.license = 'MIT'
  spec.author  = 'Toshio Maki'
  spec.summary = 'USB-MIDI Host transport layer'
  spec.require_name = 'usb_midi_host'
  spec.add_dependency 'picoruby-machine'
  # The transport registry the slots register in and report to
  # (midi_transport.h), and the packet helper of the MIDIBASE adapter
  # (midi_packet.h). Not picoruby-midi: it listens there when it is in.
  spec.add_dependency 'picoruby-midi_transport', github: 'kirikak2/picoruby-midi_transport'
end
