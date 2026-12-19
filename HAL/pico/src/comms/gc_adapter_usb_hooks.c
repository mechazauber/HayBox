// Strong overrides of TinyUSB's weak device callbacks for the RP2040 USB
// personalities: the combined WUP-028 GameCube adapter + WebUSB metadata mode,
// and XInput.
//
// The XInput library (Adafruit_TinyUSB_XInput) also defines these three
// callbacks, but as *weak* symbols (TinyUSB declares them weak, and that
// declaration propagates weakness to any definition compiled in a translation
// unit that includes the TinyUSB headers). To reliably override the XInput
// versions we need *strong* definitions, so this file deliberately does NOT
// include any TinyUSB headers — it uses primitive, ABI-compatible parameter
// and return types and forwards to the real implementations in
// GcAdapterUsb.cpp, which dispatch between the adapter+WebUSB and XInput
// personalities on g_gc_adapter_mode.

// Implemented in GcAdapterUsb.cpp.
extern const void *gc_adapter_get_app_drivers(unsigned char *driver_count);
extern const unsigned char *gc_adapter_get_bos(void);
extern unsigned char gc_adapter_vendor_control(
    unsigned char rhport,
    unsigned char stage,
    const void *request
);

// const usbd_class_driver_t *usbd_app_driver_get_cb(uint8_t *driver_count)
const void *usbd_app_driver_get_cb(unsigned char *driver_count) {
    return gc_adapter_get_app_drivers(driver_count);
}

// uint8_t const *tud_descriptor_bos_cb(void)
const unsigned char *tud_descriptor_bos_cb(void) {
    return gc_adapter_get_bos();
}

// bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage,
//                                 tusb_control_request_t const *request)
unsigned char tud_vendor_control_xfer_cb(
    unsigned char rhport,
    unsigned char stage,
    const void *request
) {
    return gc_adapter_vendor_control(rhport, stage, request);
}
