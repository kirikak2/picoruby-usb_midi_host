/*
 * PicoRuby USB-MIDI Host - RP2040 / RP2350 port entry points
 */

#ifndef USB_MIDI_HOST_RP2350_DEFINED_H_
#define USB_MIDI_HOST_RP2350_DEFINED_H_

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Where the slot table and each slot's RX ring and TX queue come from.
 * The default is the C library's heap. A board whose SRAM heap is small
 * can hand over another one (external PSRAM, say); the buffers are only
 * touched by the CPU in task context, never by DMA. realloc_fn(NULL, n)
 * must allocate. Call it before USB_MIDI_HOST_start_driver().
 */
void USB_MIDI_HOST_set_allocator(void *(*realloc_fn)(void *, size_t), void (*free_fn)(void *));

/*
 * Report devices that connected or disconnected since the last call to
 * the transport registry (picoruby-midi_transport). Call it from task
 * context, as often as the USB stack is pumped: the class driver itself
 * may run in an interrupt handler and only marks them.
 */
void USB_MIDI_HOST_service(void);

/*
 * The lock the API takes around what the class driver also touches. The
 * gem's own definitions are weak and do nothing, which is right when
 * tuh_task() runs in task context. An application that runs tuh_task() in
 * an interrupt handler defines both to keep that handler out (and makes
 * them do nothing inside it). They must nest.
 */
void USB_MIDI_HOST_port_lock(void);
void USB_MIDI_HOST_port_unlock(void);

#ifdef __cplusplus
}
#endif

#endif /* USB_MIDI_HOST_RP2350_DEFINED_H_ */
