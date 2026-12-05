#pragma once
#include <stdint.h>
#include <stdbool.h>

void usb_hs_init(void);
bool usb_hs_configured(void);

/* Non-blocking 16-byte NKRO Keyboard report on EP1 IN (8000 Hz) */
bool usb_send_keyboard(const uint8_t report[16]);

/* Vendor HID (0xFF60/0x61, 32-byte reports on EP2 IN/OUT) */
bool usb_vendor_rx_available(void);
void usb_vendor_rx_read(uint8_t out[32]);
bool usb_vendor_tx(const uint8_t data[32]);
