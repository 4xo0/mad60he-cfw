#pragma once
#include <stdint.h>
#include <stdbool.h>

void usb_hs_init(void);
bool usb_hs_configured(void);

/* Submit 16-byte NKRO report to EP1 IN (double-buffered in ISR if busy) */
void usb_submit_keyboard(const uint8_t report[16]);

/* Non-blocking vendor HID EP2 interface */
bool usb_vendor_rx_available(void);
bool usb_vendor_tx_ready(void);
void usb_vendor_rx_read(uint8_t out[32]);
bool usb_vendor_tx(const uint8_t data[32]);

extern volatile uint32_t g_usb_sof_cnt;
extern volatile uint32_t g_usb_ep1_tx_cnt;
extern volatile uint32_t g_usb_ep1_chain_cnt;
extern volatile uint16_t g_usb_in_offset_cyc;   /* EP1 IN completion offset after SOF (cycles) */
extern volatile uint8_t  g_usb_in_offset_valid;

/* Called from OTG_HS_IRQHandler on each 125 us SOF */
void usb_on_sof_isr(void);
