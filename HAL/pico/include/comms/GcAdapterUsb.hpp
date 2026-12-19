#ifndef _COMMS_GC_ADAPTER_USB_HPP
#define _COMMS_GC_ADAPTER_USB_HPP

// WUP-028 "single-port GameCube adapter" + WebUSB metadata USB personality for RP2040.
//
// The controller enumerates as the official adapter (VID 0x057E / PID 0x0337,
// USB 2.10) with two vendor-specific interfaces:
//   - Interface 0: adapter report channel (IN 37-byte controller report: 0x21
//     header + 4 ports x 9 bytes with only port 1 populated; OUT host start
//     0x13 / rumble 0x11 commands) so Dolphin can register it without XInput.
//   - Interface 1: control-transfer-only WebUSB command interface so the
//     browser metadata host can read and write GameCube controller metadata
//     (0xA0 / 0xB0 chunks) over vendor control requests 10 / 11.
//
// The device/configuration descriptors are produced by Adafruit_USBD_Device
// (driven via setID/setVersion/addInterface). The BOS descriptor, app class
// driver, and device-level vendor control requests are provided through
// TinyUSB's weak callbacks. The XInput library also defines those weak
// callbacks, so the *strong* overrides live in the dependency-free C file
// gc_adapter_usb_hooks.c and forward to the helpers below. Those helpers
// dispatch between the adapter+WebUSB and XInput personalities on
// g_gc_adapter_mode.

#include <Adafruit_TinyUSB.h>
#include "core/CommunicationBackend.hpp"

// Set true once the adapter mode has taken over the USB stack. Read by the
// USB descriptor/vendor-control overrides to decide between the adapter+WebUSB
// and XInput personalities. Never set back to false at runtime (the mode is
// chosen once at boot).
extern "C" bool g_gc_adapter_mode;

// Communication backend for the "single-port GameCube adapter" + WebUSB boot
// mode (entered by holding Y at plugin). It reconfigures the composite USB
// device to advertise the adapter personality (interface 0) alongside the
// WebUSB metadata interface (interface 1).
class GcAdapterUsbBackend : public CommunicationBackend {
  public:
    GcAdapterUsbBackend(InputSource **input_sources, size_t input_source_count);
    ~GcAdapterUsbBackend();
    void SendReport();
};

#endif
