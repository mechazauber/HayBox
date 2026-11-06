// "Single-port GameCube adapter" backend for HayBox on RP2040.
//
// Entered by holding Y at plugin (see config setup()). It reconfigures the
// Adafruit TinyUSB composite device to advertise the official adapter
// (VID 0x057E / PID 0x0337, vendor interface class 0xFF) so the controller
// registers directly as a GameCube adapter with Dolphin (no XInput in the
// middle). The adapter interface carries two interrupt endpoints: IN streams
// the 37-byte controller report (0x21 header + 4 ports x 9 bytes; only port 1
// is populated), OUT receives the host's start (0x13) / rumble (0x11)
// commands.
//
// USB integration notes:
//  - The device/configuration descriptors are produced by Adafruit_USBD_Device
//    (we drive it via setID/setVersion/addInterface), so we cannot fully own
//    them like the raw-pico-sdk firmware does.
//  - The app class driver and device-level vendor control requests are
//    provided through TinyUSB's weak callbacks. The XInput library also
//    defines those weak callbacks, so the *strong* overrides live in the
//    dependency-free C file gc_adapter_usb_hooks.c and forward to the helpers
//    below. Those helpers dispatch between the adapter and XInput
//    personalities on g_gc_adapter_mode.

#include "comms/GcAdapterUsb.hpp"

#include <Adafruit_TinyUSB.h>
#include <Arduino.h>

#include "device/usbd_pvt.h"
#include "tusb.h"

#include <string.h>

bool g_gc_adapter_mode = false;

//--------------------------------------------------------------------+
// WUP-028 GameCube adapter report channel (spoken by Dolphin over libusb).
// The device enumerates as the official adapter (VID 0x057E / PID 0x0337), so
// interface 0 carries two interrupt endpoints: IN reports controller state,
// OUT receives the host's start (0x13) / rumble (0x11) commands. Only the
// first of the adapter's four ports is populated (this controller).
//--------------------------------------------------------------------+
#define ADAPTER_EP_IN 0x81
#define ADAPTER_EP_OUT 0x02
#define ADAPTER_EP_IN_SIZE 37
#define ADAPTER_EP_OUT_SIZE 64
#define ADAPTER_REPORT_LEN 37 // 0x21 header + 4 ports * 9 bytes

//--------------------------------------------------------------------+
// XInput BOS (the library's desc_bos has internal linkage, so it is rebuilt
// byte-for-byte here for the non-adapter personality).
//--------------------------------------------------------------------+
#define XINPUT_BOS_TOTAL_LEN (TUD_BOS_DESC_LEN + TUD_BOS_MICROSOFT_OS_DESC_LEN)
#define XINPUT_MS_OS_20_DESC_LEN 0xB2

static const uint8_t xinput_bos_descriptor[] = {
    TUD_BOS_DESCRIPTOR(XINPUT_BOS_TOTAL_LEN, 1),
    TUD_BOS_MS_OS_20_DESCRIPTOR(XINPUT_MS_OS_20_DESC_LEN, 1),
};

// XInput's MS OS 2.0 descriptor (external, unmangled symbol in the XInput lib).
extern "C" uint8_t desc_ms_os_20[];

//--------------------------------------------------------------------+
// XInput class-driver callbacks (external, C++-mangled symbols in the XInput
// lib). Declared here to rebuild the driver struct for the shared app-driver
// list (the library's own xinput_driver has internal linkage).
//--------------------------------------------------------------------+
extern uint16_t xinput_open(
    uint8_t rhport,
    tusb_desc_interface_t const *itf_descriptor,
    uint16_t max_length
);
extern bool xinput_control_xfer_callback(
    uint8_t rhport,
    uint8_t stage,
    tusb_control_request_t const *request
);
extern bool xinput_xfer_callback(
    uint8_t rhport,
    uint8_t ep_addr,
    xfer_result_t result,
    uint32_t xferred_bytes
);

static void xinput_driver_init(void) {}
static void xinput_driver_reset(uint8_t rhport) {
    (void)rhport;
}

static const usbd_class_driver_t reconstructed_xinput_driver = {
#if CFG_TUSB_DEBUG >= 2
    .name = "XINPUT",
#endif
    .init = xinput_driver_init,
    .reset = xinput_driver_reset,
    .open = xinput_open,
    .control_xfer_cb = xinput_control_xfer_callback,
    .xfer_cb = xinput_xfer_callback,
    .sof = NULL
};

//--------------------------------------------------------------------+
// Class driver: owns the adapter interface (vendor-specific with two
// interrupt endpoints for the GameCube report channel).
//--------------------------------------------------------------------+

// Adapter report-channel state (interface 0 endpoints). Written from USB
// callbacks and the main loop; endpoint claim/busy tracking keeps IN submits
// serialised.
static volatile bool s_adapterReady = false; // endpoints open
static uint8_t s_adapterInEp = ADAPTER_EP_IN;
static uint8_t s_adapterOutEp = ADAPTER_EP_OUT;
static uint8_t s_adapterOutBuf[ADAPTER_EP_OUT_SIZE];
static uint8_t s_adapterReport[ADAPTER_REPORT_LEN];

// Map the controller outputs into one 9-byte adapter port block (Dolphin
// layout: status, buttons1, buttons2, stickX, stickY, cX, cY, lAnalog, rAnalog).
static void fill_adapter_report(uint8_t *report, const OutputState &o) {
    memset(report, 0, ADAPTER_REPORT_LEN);
    report[0] = 0x21; // adapter input report id

    uint8_t *b = &report[1]; // port 1 (first controller); ports 2-4 stay zeroed
    b[0] = 0x10;             // connected, wired
    b[1] = (uint8_t)((o.a ? 0x01 : 0) | (o.b ? 0x02 : 0) | (o.x ? 0x04 : 0) |
                     (o.y ? 0x08 : 0) | ((o.dpadLeft || o.select) ? 0x10 : 0) |
                     ((o.dpadRight || o.home) ? 0x20 : 0) | (o.dpadDown ? 0x40 : 0) |
                     (o.dpadUp ? 0x80 : 0));
    b[2] = (uint8_t)((o.start ? 0x01 : 0) | (o.buttonR ? 0x02 : 0) |
                     (o.triggerRDigital ? 0x04 : 0) | (o.triggerLDigital ? 0x08 : 0));
    b[3] = o.leftStickX;
    b[4] = o.leftStickY;
    b[5] = o.rightStickX;
    b[6] = o.rightStickY;
    b[7] = o.triggerLAnalog;
    b[8] = o.triggerRAnalog;
}

static void gc_adapter_driver_init(void) {}
static void gc_adapter_driver_reset(uint8_t rhport) {
    (void)rhport;
    s_adapterReady = false;
}
static bool gc_adapter_driver_xfer_cb(
    uint8_t rhport,
    uint8_t ep_addr,
    xfer_result_t result,
    uint32_t xferred_bytes
) {
    (void)result;
    (void)xferred_bytes;
    if (ep_addr == s_adapterOutEp) {
        // Host command received (0x13 start / 0x11 rumble). Ignored here; just
        // re-arm the OUT endpoint so subsequent host writes keep completing.
        usbd_edpt_xfer(rhport, s_adapterOutEp, s_adapterOutBuf, sizeof(s_adapterOutBuf));
    }
    return true;
}

// Claim the vendor-specific adapter interface (class 0xFF, subclass 0,
// protocol 0). The XInput interface uses subclass 0x5D, so the two drivers
// never contend. The adapter interface additionally opens its two interrupt
// endpoints (the report channel).
static uint16_t gc_adapter_driver_open(
    uint8_t rhport,
    tusb_desc_interface_t const *itf_descriptor,
    uint16_t max_length
) {
    if (itf_descriptor->bInterfaceClass != TUSB_CLASS_VENDOR_SPECIFIC ||
        itf_descriptor->bInterfaceSubClass != 0x00 || itf_descriptor->bInterfaceProtocol != 0x00) {
        return 0;
    }

    uint16_t driver_length = sizeof(tusb_desc_interface_t);

    if (itf_descriptor->bNumEndpoints >= 2) {
        driver_length += 2 * sizeof(tusb_desc_endpoint_t);
        TU_VERIFY(max_length >= driver_length, 0);

        uint8_t const *p_ep = tu_desc_next(itf_descriptor);
        uint8_t ep_out = 0, ep_in = 0;
        TU_VERIFY(
            usbd_open_edpt_pair(rhport, p_ep, 2, TUSB_XFER_INTERRUPT, &ep_out, &ep_in),
            0
        );
        s_adapterOutEp = ep_out;
        s_adapterInEp = ep_in;
        s_adapterReady = true;

        // Arm the OUT endpoint so host start/rumble writes have somewhere to land.
        usbd_edpt_xfer(rhport, s_adapterOutEp, s_adapterOutBuf, sizeof(s_adapterOutBuf));
        return driver_length;
    }

    TU_VERIFY(max_length >= driver_length, 0);
    return driver_length;
}

// This driver owns no class-type control requests (the adapter's host traffic
// is plain interrupt endpoint data).
static bool gc_adapter_driver_control_xfer_cb(
    uint8_t rhport,
    uint8_t stage,
    tusb_control_request_t const *request
) {
    (void)rhport;
    (void)stage;
    (void)request;
    return true;
}

static const usbd_class_driver_t gc_adapter_driver = {
#if CFG_TUSB_DEBUG >= 2
    .name = "GCADAPTER",
#endif
    .init = gc_adapter_driver_init,
    .reset = gc_adapter_driver_reset,
    .open = gc_adapter_driver_open,
    .control_xfer_cb = gc_adapter_driver_control_xfer_cb,
    .xfer_cb = gc_adapter_driver_xfer_cb,
    .sof = NULL
};

//--------------------------------------------------------------------+
// Helpers invoked from the strong C overrides in gc_adapter_usb_hooks.c.
//--------------------------------------------------------------------+
extern "C" const void *gc_adapter_get_app_drivers(unsigned char *driver_count) {
    static usbd_class_driver_t drivers[2];
    drivers[0] = gc_adapter_driver;
    drivers[1] = reconstructed_xinput_driver;
    *driver_count = 2;
    return drivers;
}

extern "C" const unsigned char *gc_adapter_get_bos(void) {
    // The adapter device has no BOS (the official adapter does not advertise
    // one); the XInput personality keeps its own BOS.
    return g_gc_adapter_mode ? nullptr : xinput_bos_descriptor;
}

// Device-level vendor control requests. TinyUSB routes *all* vendor-type
// control transfers here (regardless of recipient). In the adapter
// personality there is nothing to service (the report channel is pure
// endpoint data); in the XInput personality only the MS OS 2.0 request is
// served. Returns 1 to accept, 0 to stall.
extern "C" unsigned char gc_adapter_vendor_control(
    unsigned char rhport,
    unsigned char stage,
    const void *request_
) {
    tusb_control_request_t const *request = (tusb_control_request_t const *)request_;

    if (stage != CONTROL_STAGE_SETUP) {
        return 1;
    }
    if (request->bmRequestType_bit.type != TUSB_REQ_TYPE_VENDOR) {
        return 0;
    }

    if (g_gc_adapter_mode) {
        // No vendor control protocol in adapter mode: stall everything.
        return 0;
    }

    // XInput personality (only reached when the XInput BOS was served).
    if (request->bRequest == 1 && request->wIndex == 7) {
        uint16_t total_len;
        memcpy(&total_len, desc_ms_os_20 + 8, 2);
        return tud_control_xfer(rhport, request, (void *)desc_ms_os_20, total_len) ? 1 : 0;
    }
    return 0;
}

//--------------------------------------------------------------------+
// USB interface: the WUP-028 adapter interface — vendor-specific with two
// interrupt endpoints (IN report channel, OUT command channel).
//--------------------------------------------------------------------+
class GcAdapterUsbInterface : public Adafruit_USBD_Interface {
  public:
    uint16_t getInterfaceDescriptor(uint8_t itfnum, uint8_t *buf, uint16_t bufsize) {
        const uint8_t desc[] = {
            // Interface: vendor-specific, 2 endpoints
            9,
            TUSB_DESC_INTERFACE,
            itfnum,
            0x00,
            0x02,
            (uint8_t)TUSB_CLASS_VENDOR_SPECIFIC,
            0x00,
            0x00,
            0x00,
            // Endpoint OUT (host -> adapter: start / rumble)
            7,
            TUSB_DESC_ENDPOINT,
            ADAPTER_EP_OUT,
            TUSB_XFER_INTERRUPT,
            (uint8_t)(ADAPTER_EP_OUT_SIZE & 0xFF),
            (uint8_t)(ADAPTER_EP_OUT_SIZE >> 8),
            1,
            // Endpoint IN (adapter -> host: input reports)
            7,
            TUSB_DESC_ENDPOINT,
            ADAPTER_EP_IN,
            TUSB_XFER_INTERRUPT,
            (uint8_t)(ADAPTER_EP_IN_SIZE & 0xFF),
            (uint8_t)(ADAPTER_EP_IN_SIZE >> 8),
            1,
        };
        if (buf == NULL) {
            return sizeof(desc);
        }
        if (bufsize < sizeof(desc)) {
            return 0;
        }
        memcpy(buf, desc, sizeof(desc));
        return sizeof(desc);
    }
};

//--------------------------------------------------------------------+
// Backend
//--------------------------------------------------------------------+
GcAdapterUsbBackend::GcAdapterUsbBackend(
    InputSource **input_sources,
    size_t input_source_count
)
    : CommunicationBackend(input_sources, input_source_count) {
    // Take over the USB personality before touching the descriptors so the
    // overrides serve the adapter BOS during (re-)enumeration.
    g_gc_adapter_mode = true;

    // Rebuild the composite as a single-interface device: the adapter
    // interface (vendor-specific, two interrupt endpoints — the GameCube
    // report channel Dolphin reads).
    static GcAdapterUsbInterface itf_adapter;

    TinyUSBDevice.detach();
    Serial.end(); // clearConfiguration(): drops CDC and resets the descriptors
    TinyUSBDevice.setManufacturerDescriptor("HayBox");
    TinyUSBDevice.setProductDescriptor("HayBox");
    TinyUSBDevice.addInterface(itf_adapter);
    TinyUSBDevice.setID(0x057E, 0x0337);
    TinyUSBDevice.setVersion(0x0200);
    delay(10);
    TinyUSBDevice.attach();
}

GcAdapterUsbBackend::~GcAdapterUsbBackend() {}

void GcAdapterUsbBackend::SendReport() {
    // Stream GameCube controller state on the adapter IN endpoint (once the
    // host has configured the device and opened the endpoints).
    if (!s_adapterReady) {
        return;
    }

    ScanInputs(InputScanSpeed::FAST);
    UpdateOutputs();

    // Only build/submit when the endpoint is free; claim fails while a report
    // is still in flight, in which case we simply try again next loop.
    if (usbd_edpt_claim(0, s_adapterInEp)) {
        fill_adapter_report(s_adapterReport, _outputs);
        if (!usbd_edpt_xfer(0, s_adapterInEp, s_adapterReport, ADAPTER_REPORT_LEN)) {
            usbd_edpt_release(0, s_adapterInEp);
        }
    }
}
