#include "usb_hs.h"
#include "stm32f405.h"
#include "board.h"

/* ---- USB Descriptors ---- */
/* True 16-byte NKRO Keyboard Report Descriptor (57 bytes):
 *   Byte 0:     Modifiers (0xE0..0xE7)
 *   Bytes 1..15: 120-key bitmap (HID usages 0x00..0x77)
 */
static const uint8_t kbd_report_desc[57] = {
    0x05, 0x01,       /* Usage Page (Generic Desktop) */
    0x09, 0x06,       /* Usage (Keyboard) */
    0xA1, 0x01,       /* Collection (Application) */
    0x05, 0x07,       /*   Usage Page (Key Codes) */
    0x19, 0xE0,       /*   Usage Minimum (224) */
    0x29, 0xE7,       /*   Usage Maximum (231) */
    0x15, 0x00,       /*   Logical Minimum (0) */
    0x25, 0x01,       /*   Logical Maximum (1) */
    0x75, 0x01,       /*   Report Size (1) */
    0x95, 0x08,       /*   Report Count (8) */
    0x81, 0x02,       /*   Input (Data, Var, Abs) - Modifiers */
    0x05, 0x08,       /*   Usage Page (LEDs) */
    0x19, 0x01,       /*   Usage Minimum (1) */
    0x29, 0x05,       /*   Usage Maximum (5) */
    0x75, 0x01,       /*   Report Size (1) */
    0x95, 0x05,       /*   Report Count (5) */
    0x91, 0x02,       /*   Output (Data, Var, Abs) */
    0x75, 0x03,       /*   Report Size (3) */
    0x95, 0x01,       /*   Report Count (1) */
    0x91, 0x01,       /*   Output (Const) */
    0x05, 0x07,       /*   Usage Page (Key Codes) */
    0x19, 0x00,       /*   Usage Minimum (0) */
    0x29, 0x77,       /*   Usage Maximum (119) */
    0x15, 0x00,       /*   Logical Minimum (0) */
    0x25, 0x01,       /*   Logical Maximum (1) */
    0x75, 0x01,       /*   Report Size (1) */
    0x95, 0x78,       /*   Report Count (120) */
    0x81, 0x02,       /*   Input (Data, Var, Abs) - 120-key NKRO bitmap */
    0xC0              /* End Collection */
};

static const uint8_t vendor_report_desc[34] = {
    0x06, 0x60, 0xFF, /* Usage Page (0xFF60) */
    0x09, 0x61,       /* Usage (0x61) */
    0xA1, 0x01,       /* Collection (Application) */
    0x09, 0x62,       /*   Usage (0x62) */
    0x15, 0x00,       /*   Logical Minimum (0) */
    0x26, 0xFF, 0x00, /*   Logical Maximum (255) */
    0x75, 0x08,       /*   Report Size (8) */
    0x95, 0x20,       /*   Report Count (32) */
    0x81, 0x02,       /*   Input (Data, Var, Abs) */
    0x09, 0x63,       /*   Usage (0x63) */
    0x15, 0x00,       /*   Logical Minimum (0) */
    0x26, 0xFF, 0x00, /*   Logical Maximum (255) */
    0x75, 0x08,       /*   Report Size (8) */
    0x95, 0x20,       /*   Report Count (32) */
    0x91, 0x02,       /*   Output (Data, Var, Abs) */
    0xC0              /* End Collection */
};

static const uint8_t dev_desc[18] = {
    18, 0x01,         /* bLength, DEVICE */
    0x00, 0x02,       /* bcdUSB 2.00 */
    0x00, 0x00, 0x00, /* Class/Sub/Proto per interface */
    64,               /* bMaxPacketSize0 (64 required for HS) */
    0x3B, 0x37,       /* idVendor  = 0x373B */
    0x53, 0x10,       /* idProduct = 0x1053 */
    0x00, 0x05,       /* bcdDevice = 5.00 (Open CFW v5) */
    1, 2, 0,          /* iManufacturer, iProduct, iSerial */
    1                 /* bNumConfigurations */
};

static const uint8_t cfg_desc[66] = {
    /* Configuration Descriptor (9) */
    9, 0x02, 66, 0x00, 2, 1, 0, 0xA0, 250,

    /* Interface 0: 8000 Hz NKRO Keyboard (9) */
    9, 0x04, 0, 0, 1, 0x03, 0x00, 0x00, 0,
    /* HID Descriptor 0 (9) */
    9, 0x21, 0x11, 0x01, 0, 1, 0x22, sizeof(kbd_report_desc), 0x00,
    /* EP1 IN: 16 bytes, bInterval=1 (125 us = 8000 Hz at HS) (7) */
    7, 0x05, 0x81, 0x03, 16, 0x00, 1,

    /* Interface 1: Vendor HID 0xFF60/0x61 (9) */
    9, 0x04, 1, 0, 2, 0x03, 0x00, 0x00, 0,
    /* HID Descriptor 1 (9) */
    9, 0x21, 0x11, 0x01, 0, 1, 0x22, sizeof(vendor_report_desc), 0x00,
    /* EP2 IN: 32 bytes, bInterval=1 (7) */
    7, 0x05, 0x82, 0x03, 32, 0x00, 1,
    /* EP2 OUT: 32 bytes, bInterval=1 (7) */
    7, 0x05, 0x02, 0x03, 32, 0x00, 1,
};

static const uint8_t str_lang[4] = { 4, 0x03, 0x09, 0x04 };
static const uint8_t str_mfg[18] = {
    18, 0x03, 'M',0,'A',0,'D',0,'L',0,'I',0,'O',0,'N',0,'S',0
};
static const uint8_t str_prod[26] = {
    26, 0x03, 'M',0,'A',0,'D',0,'6',0,'0',0,' ',0,'H',0,'E',0,' ',0,'C',0,'F',0,'W',0
};

/* ---- Driver State ---- */
static volatile bool g_configured = false;
static volatile bool g_ep_in_busy[4];
static uint8_t g_setup_pkt[8];

static const uint8_t *g_ep0_tx_ptr = 0;
static uint16_t g_ep0_tx_rem = 0;
static volatile bool g_ep0_wait_out_data = false;

static uint8_t g_vendor_rx_buf[32];
static volatile bool g_vendor_rx_flag = false;

/* Double-buffered ISR-chained EP1 IN queue (16-byte NKRO, 4-byte aligned) */
static uint32_t g_ep1_queued_words[4];
static volatile uint8_t g_ep1_queued = 0;

volatile uint32_t g_usb_sof_cnt         = 0;
volatile uint32_t g_usb_ep1_tx_cnt      = 0;
volatile uint32_t g_usb_ep1_chain_cnt   = 0;
volatile uint16_t g_usb_in_offset_cyc   = 0;
volatile uint8_t  g_usb_in_offset_valid = 0;
static volatile uint32_t g_usb_sof_cyccnt = 0;

__attribute__((weak)) void usb_on_sof_isr(void) {}

static void flush_tx_fifo(uint32_t num) {
    USB_OTG_G->GRSTCTL = (1UL << 5) | (num << 6);
    while (USB_OTG_G->GRSTCTL & (1UL << 5)) {}
}

static void flush_rx_fifo(void) {
    USB_OTG_G->GRSTCTL = (1UL << 4);
    while (USB_OTG_G->GRSTCTL & (1UL << 4)) {}
}

static inline void ep0_arm_out(void) {
    USB_OTG_OUT(0)->TSIZ = (3UL << 29) | (1UL << 19) | 64UL;
    USB_OTG_OUT(0)->CTL |= (1UL << 31) | (1UL << 26); /* EPENA | CNAK */
}

static inline void ep2_arm_out(void) {
    USB_OTG_OUT(2)->TSIZ = (1UL << 19) | 32UL;
    USB_OTG_OUT(2)->CTL |= (1UL << 31) | (1UL << 26); /* EPENA | CNAK */
}

/* 4-word FIFO write for 16-byte NKRO EP1 IN */
static inline void ep1_in_write_words(const uint32_t w[4]) {
    USB_OTG_INEndpoint_TypeDef *in = USB_OTG_IN(1);
    in->TSIZ = (1UL << 19) | 16UL;
    in->CTL |= (1UL << 31) | (1UL << 26); /* EPENA | CNAK */
    __IO uint32_t *fifo = USB_OTG_FIFO(1);
    *fifo = w[0];
    *fifo = w[1];
    *fifo = w[2];
    *fifo = w[3];
}

static void ep_in_write(uint8_t ep, const uint8_t *data, uint16_t len) {
    USB_OTG_INEndpoint_TypeDef *in = USB_OTG_IN(ep);
    in->TSIZ = (1UL << 19) | len;
    in->CTL |= (1UL << 31) | (1UL << 26); /* EPENA | CNAK */
    uint32_t words = (len + 3U) >> 2;
    __IO uint32_t *fifo = USB_OTG_FIFO(ep);
    for (uint32_t i = 0; i < words; i++) {
        uint32_t w = 0;
        uint32_t base = i * 4U;
        if (base + 0 < len) w |= (uint32_t)data[base + 0];
        if (base + 1 < len) w |= (uint32_t)data[base + 1] << 8;
        if (base + 2 < len) w |= (uint32_t)data[base + 2] << 16;
        if (base + 3 < len) w |= (uint32_t)data[base + 3] << 24;
        *fifo = w;
    }
}

static void ep0_send_next(void) {
    uint16_t chunk = g_ep0_tx_rem > 64U ? 64U : g_ep0_tx_rem;
    ep_in_write(0, g_ep0_tx_ptr, chunk);
    g_ep0_tx_ptr += chunk;
    g_ep0_tx_rem -= chunk;
}

static void ep0_send(const uint8_t *data, uint16_t len, uint16_t wLength) {
    if (len > wLength) len = wLength;
    g_ep0_tx_ptr = data;
    g_ep0_tx_rem = len;
    ep0_send_next();
}

static void ep0_status_in(void) {
    g_ep0_tx_ptr = 0;
    g_ep0_tx_rem = 0;
    ep_in_write(0, 0, 0);
}

static void ep0_stall(void) {
    USB_OTG_IN(0)->CTL  |= (1UL << 21); /* STALL */
    USB_OTG_OUT(0)->CTL |= (1UL << 21); /* STALL */
}

static void handle_setup(void) {
    uint8_t bmReq = g_setup_pkt[0];
    uint8_t bReq  = g_setup_pkt[1];
    uint16_t wVal = (uint16_t)(g_setup_pkt[2] | (g_setup_pkt[3] << 8));
    uint16_t wIdx = (uint16_t)(g_setup_pkt[4] | (g_setup_pkt[5] << 8));
    uint16_t wLen = (uint16_t)(g_setup_pkt[6] | (g_setup_pkt[7] << 8));

    if ((bmReq & 0x60U) == 0x00U) {
        /* Standard Requests */
        if (bReq == 0x06U) { /* GET_DESCRIPTOR */
            uint8_t dtype = (uint8_t)(wVal >> 8);
            uint8_t didx  = (uint8_t)(wVal & 0xFFU);
            if (dtype == 0x01U) {
                ep0_send(dev_desc, sizeof(dev_desc), wLen);
                return;
            } else if (dtype == 0x02U) {
                ep0_send(cfg_desc, sizeof(cfg_desc), wLen);
                return;
            } else if (dtype == 0x03U) {
                if (didx == 0) { ep0_send(str_lang, sizeof(str_lang), wLen); return; }
                if (didx == 1) { ep0_send(str_mfg,  sizeof(str_mfg),  wLen); return; }
                if (didx == 2) { ep0_send(str_prod, sizeof(str_prod), wLen); return; }
            } else if (dtype == 0x22U) { /* HID Report Descriptor */
                if (wIdx == 0) { ep0_send(kbd_report_desc, sizeof(kbd_report_desc), wLen); return; }
                if (wIdx == 1) { ep0_send(vendor_report_desc, sizeof(vendor_report_desc), wLen); return; }
            } else if (dtype == 0x21U) { /* HID Descriptor */
                if (wIdx == 0) { ep0_send(&cfg_desc[18], 9, wLen); return; }
                if (wIdx == 1) { ep0_send(&cfg_desc[43], 9, wLen); return; }
            }
            ep0_stall();
            return;
        } else if (bReq == 0x05U) { /* SET_ADDRESS */
            uint32_t addr = wVal & 0x7FUL;
            USB_OTG_D->DCFG = (USB_OTG_D->DCFG & ~(0x7FUL << 4)) | (addr << 4);
            ep0_status_in();
            return;
        } else if (bReq == 0x09U) { /* SET_CONFIGURATION */
            if ((wVal & 0xFFU) == 1U) {
                /* Activate EP1 IN (NKRO 16B, TXFNUM=1), EP2 IN (Vendor 32B, TXFNUM=2), EP2 OUT (Vendor 32B) */
                USB_OTG_IN(1)->CTL  = (1UL<<15)|(3UL<<18)|(1UL<<22)|(1UL<<28)|16UL;
                USB_OTG_IN(2)->CTL  = (1UL<<15)|(3UL<<18)|(2UL<<22)|(1UL<<28)|32UL;
                USB_OTG_OUT(2)->CTL = (1UL<<15)|(3UL<<18)|(1UL<<28)|32UL;
                USB_OTG_D->DAINTMSK = (1UL<<0)|(1UL<<1)|(1UL<<2)|(1UL<<16)|(1UL<<18);
                g_ep_in_busy[1] = false;
                g_ep_in_busy[2] = false;
                g_ep1_queued    = 0;
                ep2_arm_out();
                g_configured = true;
            } else {
                g_configured = false;
                g_ep1_queued = 0;
            }
            ep0_status_in();
            return;
        } else if (bReq == 0x01U && (bmReq & 0x1FU) == 0x02U && wVal == 0U) {
            /* CLEAR_FEATURE(ENDPOINT_HALT) */
            uint8_t ep = (uint8_t)(wIdx & 0x0FU);
            if (wIdx & 0x80U) {
                if (ep == 1U || ep == 2U) {
                    USB_OTG_IN(ep)->CTL &= ~(1UL << 21);
                    USB_OTG_IN(ep)->CTL |= (1UL << 28); /* SD0PID */
                    g_ep_in_busy[ep] = false;
                    if (ep == 1U) g_ep1_queued = 0;
                }
            } else if (ep == 2U) {
                USB_OTG_OUT(2)->CTL &= ~(1UL << 21);
                USB_OTG_OUT(2)->CTL |= (1UL << 28);
                ep2_arm_out();
            }
            ep0_status_in();
            return;
        } else if (bReq == 0x00U) { /* GET_STATUS */
            static const uint8_t z2[2] = {0, 0};
            ep0_send(z2, 2, wLen);
            return;
        } else if (bReq == 0x08U) { /* GET_CONFIGURATION */
            static uint8_t c;
            c = g_configured ? 1 : 0;
            ep0_send(&c, 1, wLen);
            return;
        }
    } else if ((bmReq & 0x60U) == 0x20U) {
        /* HID Class Requests: SET_IDLE (0x0A), SET_PROTOCOL (0x0B), SET_REPORT (0x09) */
        if (bReq == 0x0AU || bReq == 0x0BU) {
            ep0_status_in();
            return;
        } else if (bReq == 0x09U) {
            if (wLen > 0) {
                g_ep0_wait_out_data = true;
                ep0_arm_out();
            } else {
                ep0_status_in();
            }
            return;
        } else if (bReq == 0x03U) { /* GET_PROTOCOL */
            static const uint8_t p1 = 1;
            ep0_send(&p1, 1, wLen);
            return;
        } else if (bReq == 0x01U) { /* GET_REPORT */
            static const uint8_t z16[16] = {0};
            ep0_send(z16, 16, wLen);
            return;
        }
    }
    ep0_stall();
}

void OTG_HS_IRQHandler(void) {
    uint32_t g = USB_OTG_G->GINTSTS & USB_OTG_G->GINTMSK;

    /* Start-of-Microframe (8,000 Hz = every 125.000 us) */
    if (g & (1UL << 3)) {
        USB_OTG_G->GINTSTS = (1UL << 3);
        g_usb_sof_cyccnt = DWT_CYCCNT;
        g_usb_sof_cnt++;
        usb_on_sof_isr();
    }

    /* IN endpoint interrupts */
    if (g & (1UL << 18)) {
        uint32_t daint = (USB_OTG_D->DAINT & USB_OTG_D->DAINTMSK) & 0xFFFFUL;
        if (daint & (1UL << 1)) {
            uint32_t i1 = USB_OTG_IN(1)->INT;
            USB_OTG_IN(1)->INT = i1;
            if (i1 & (1UL << 0)) { /* XFRC */
                /* Track host EP1 IN offset relative to SOF */
                uint32_t dt = DWT_CYCCNT - g_usb_sof_cyccnt;
                if (dt < 21000UL) {
                    if (!g_usb_in_offset_valid) {
                        g_usb_in_offset_cyc   = (uint16_t)dt;
                        g_usb_in_offset_valid = 1U;
                    } else {
                        int32_t cur = (int32_t)g_usb_in_offset_cyc;
                        int32_t err = (int32_t)dt - cur;
                        if (err > 10500)  err -= 21000;
                        if (err < -10500) err += 21000;
                        cur += (err >> 3);
                        if (cur < 0) cur += 21000;
                        else if (cur >= 21000) cur -= 21000;
                        g_usb_in_offset_cyc = (uint16_t)cur;
                    }
                }
                if (g_ep1_queued) {
                    g_ep1_queued = 0;
                    ep1_in_write_words(g_ep1_queued_words);
                    g_usb_ep1_tx_cnt++;
                    g_usb_ep1_chain_cnt++;
                } else {
                    g_ep_in_busy[1] = false;
                }
            }
        }
        if (daint & (1UL << 2)) {
            uint32_t i2 = USB_OTG_IN(2)->INT;
            USB_OTG_IN(2)->INT = i2;
            if (i2 & (1UL << 0)) g_ep_in_busy[2] = false;
        }
        if (daint & (1UL << 0)) {
            uint32_t i0 = USB_OTG_IN(0)->INT;
            USB_OTG_IN(0)->INT = i0;
            if (i0 & (1UL << 0)) {
                if (g_ep0_tx_rem > 0) {
                    ep0_send_next();
                } else {
                    ep0_arm_out();
                }
            }
        }
    }

    /* USB Reset */
    if (g & (1UL << 12)) {
        USB_OTG_G->GINTSTS = (1UL << 12);
        g_configured = false;
        g_usb_in_offset_valid = 0;
        g_usb_in_offset_cyc   = 0;
        g_ep_in_busy[0] = g_ep_in_busy[1] = g_ep_in_busy[2] = false;
        g_ep1_queued = 0;
        g_ep0_tx_ptr = 0;
        g_ep0_tx_rem = 0;
        g_ep0_wait_out_data = false;
        g_vendor_rx_flag = false;
        USB_OTG_D->DCFG &= ~(0x7FUL << 4);
        USB_OTG_G->GRXFSIZ    = 128UL;
        USB_OTG_G->DIEPTXF0   = (64UL << 16) | 128UL;
        USB_OTG_G->DIEPTXF[0] = (64UL << 16) | 192UL;
        USB_OTG_G->DIEPTXF[1] = (64UL << 16) | 256UL;
        flush_tx_fifo(0x10);
        flush_rx_fifo();
        USB_OTG_D->DIEPMSK = (1UL << 0); /* XFRC */
        USB_OTG_D->DOEPMSK = (1UL << 0) | (1UL << 3); /* XFRC | STUP */
        USB_OTG_D->DAINTMSK = (1UL << 0) | (1UL << 16);
        ep0_arm_out();
    }

    /* Enumeration Done */
    if (g & (1UL << 13)) {
        USB_OTG_G->GINTSTS = (1UL << 13);
        (void)USB_OTG_D->DSTS;
        USB_OTG_IN(0)->CTL &= ~3UL; /* MPS = 64 bytes */
        ep0_arm_out();
    }

    /* RX FIFO Non-Empty */
    while (USB_OTG_G->GINTSTS & (1UL << 4)) {
        uint32_t st = USB_OTG_G->GRXSTSP;
        uint32_t ep = st & 0xFUL;
        uint32_t bcnt = (st >> 4) & 0x7FFUL;
        uint32_t pktsts = (st >> 17) & 0xFUL;
        uint32_t words = (bcnt + 3U) >> 2;
        __IO uint32_t *fifo = USB_OTG_FIFO(0);

        if (pktsts == 6U && ep == 0U && bcnt == 8U) {
            uint32_t w0 = *fifo;
            uint32_t w1 = *fifo;
            g_setup_pkt[0] = (uint8_t)(w0);
            g_setup_pkt[1] = (uint8_t)(w0 >> 8);
            g_setup_pkt[2] = (uint8_t)(w0 >> 16);
            g_setup_pkt[3] = (uint8_t)(w0 >> 24);
            g_setup_pkt[4] = (uint8_t)(w1);
            g_setup_pkt[5] = (uint8_t)(w1 >> 8);
            g_setup_pkt[6] = (uint8_t)(w1 >> 16);
            g_setup_pkt[7] = (uint8_t)(w1 >> 24);
        } else if (pktsts == 2U && ep == 2U && bcnt <= 32U) {
            for (uint32_t i = 0; i < words; i++) {
                uint32_t w = *fifo;
                uint32_t b = i * 4U;
                if (b + 0 < 32U) g_vendor_rx_buf[b + 0] = (uint8_t)(w);
                if (b + 1 < 32U) g_vendor_rx_buf[b + 1] = (uint8_t)(w >> 8);
                if (b + 2 < 32U) g_vendor_rx_buf[b + 2] = (uint8_t)(w >> 16);
                if (b + 3 < 32U) g_vendor_rx_buf[b + 3] = (uint8_t)(w >> 24);
            }
            g_vendor_rx_flag = true;
        } else {
            for (uint32_t i = 0; i < words; i++) {
                (void)*fifo;
            }
        }
    }

    /* OUT Endpoint Interrupts */
    if (g & (1UL << 19)) {
        uint32_t daint = (USB_OTG_D->DAINT & USB_OTG_D->DAINTMSK) >> 16;
        if (daint & (1UL << 0)) {
            uint32_t o0 = USB_OTG_OUT(0)->INT;
            USB_OTG_OUT(0)->INT = o0;
            if (o0 & (1UL << 3)) { /* STUP */
                g_ep0_wait_out_data = false;
                handle_setup();
                ep0_arm_out();
            } else if (o0 & (1UL << 0)) { /* XFRC */
                if (g_ep0_wait_out_data) {
                    g_ep0_wait_out_data = false;
                    ep0_status_in();
                }
                ep0_arm_out();
            }
        }
        if (daint & (1UL << 2)) {
            uint32_t o2 = USB_OTG_OUT(2)->INT;
            USB_OTG_OUT(2)->INT = o2;
            if (o2 & (1UL << 0)) { /* XFRC */
                if (!g_vendor_rx_flag) ep2_arm_out();
            }
        }
    }
}

__attribute__((cold)) void usb_hs_init(void) {
    /* Init sequence matching stock FUN_080300d0 */
    RCC->AHB1ENR |= (1UL << 29);   /* OTGHSEN */
    RCC->AHB1LPENR |= (1UL << 29);
    RCC->AHB1RSTR |= (1UL << 29);
    RCC->AHB1RSTR &= ~(1UL << 29);
    delay_us(50);

    /* Enable integrated HS PHY at 0x40040200 */
    __IO uint8_t *phy = (__IO uint8_t *)USB_HS_PHY_BASE;
    phy[0x00] |= 1U;
    phy[0x04] |= 1U;
    phy[0x10] |= 1U;
    phy[0x24] = (uint8_t)((phy[0x24] & 0xF8U) | 5U);

    /* Force Device mode, TRDT=9, internal HS PHY */
    USB_OTG_G->GUSBCFG = 0x40002400UL;
    USB_OTG_D->DCFG    = 0x02200000UL; /* High Speed */
    USB_OTG_PCGCCTL    = 0;
    USB_OTG_G->GCCFG   = 0x00210000UL; /* PWRDWN | NOVBUSSENS */

    /* Core soft reset */
    while (!(USB_OTG_G->GRSTCTL & (1UL << 31))) {}
    USB_OTG_G->GRSTCTL = 1UL;
    delay_us(10);
    while (USB_OTG_G->GRSTCTL & 1UL) {}
    delay_us(20);
    while (!(USB_OTG_G->GRSTCTL & (1UL << 31))) {}

    /* Re-assert device mode & HS config after soft reset */
    USB_OTG_G->GUSBCFG = 0x40002400UL;
    USB_OTG_D->DCFG    = 0x02200000UL;
    USB_OTG_G->GCCFG   = 0x00210000UL;

    /* Configure FIFO sizes (total 320 words = 1280 B << 4096 B HS RAM) */
    USB_OTG_G->GRXFSIZ   = 128UL;
    USB_OTG_G->DIEPTXF0  = (64UL << 16) | 128UL;
    USB_OTG_G->DIEPTXF[0]= (64UL << 16) | 192UL; /* EP1 IN */
    USB_OTG_G->DIEPTXF[1]= (64UL << 16) | 256UL; /* EP2 IN */
    flush_tx_fifo(0x10);
    flush_rx_fifo();

    /* Clear and enable interrupts: SOF(3), RXFLVL(4), USBRST(12), ENUMDNE(13), IEPINT(18), OEPINT(19) */
    USB_OTG_G->GINTSTS = 0xFFFFFFFFUL;
    USB_OTG_G->GINTMSK = (1UL<<3) | (1UL<<4) | (1UL<<12) | (1UL<<13) | (1UL<<18) | (1UL<<19);
    USB_OTG_G->GAHBCFG = 1UL; /* GINTMSK */

    /* Connect pull-up (clear SDIS) */
    USB_OTG_D->DCTL &= ~(1UL << 1);

    nvic_enable_irq(OTG_HS_IRQn, 1);
}

bool usb_hs_configured(void) {
    return g_configured;
}

void usb_submit_keyboard(const uint8_t report[16]) {
    if (!g_configured) return;

    uint32_t w[4];
    w[0] = (uint32_t)report[0]  | ((uint32_t)report[1]  << 8) | ((uint32_t)report[2]  << 16) | ((uint32_t)report[3]  << 24);
    w[1] = (uint32_t)report[4]  | ((uint32_t)report[5]  << 8) | ((uint32_t)report[6]  << 16) | ((uint32_t)report[7]  << 24);
    w[2] = (uint32_t)report[8]  | ((uint32_t)report[9]  << 8) | ((uint32_t)report[10] << 16) | ((uint32_t)report[11] << 24);
    w[3] = (uint32_t)report[12] | ((uint32_t)report[13] << 8) | ((uint32_t)report[14] << 16) | ((uint32_t)report[15] << 24);

    __asm volatile("cpsid i");
    if (!g_configured) {
        __asm volatile("cpsie i");
        return;
    }
    if (!g_ep_in_busy[1]) {
        g_ep_in_busy[1] = true;
        g_ep1_queued    = 0;
        ep1_in_write_words(w);
        g_usb_ep1_tx_cnt++;
    } else {
        /* Overwrite queued latest state; OTG_HS_IRQHandler fires it immediately on XFRC */
        g_ep1_queued_words[0] = w[0];
        g_ep1_queued_words[1] = w[1];
        g_ep1_queued_words[2] = w[2];
        g_ep1_queued_words[3] = w[3];
        g_ep1_queued = 1;
    }
    __asm volatile("cpsie i");
}

bool usb_vendor_rx_available(void) {
    return g_vendor_rx_flag;
}

bool usb_vendor_tx_ready(void) {
    return g_configured && !g_ep_in_busy[2];
}

void usb_vendor_rx_read(uint8_t out[32]) {
    __asm volatile("cpsid i");
    for (int i = 0; i < 32; i++) out[i] = g_vendor_rx_buf[i];
    g_vendor_rx_flag = false;
    if (g_configured) ep2_arm_out();
    __asm volatile("cpsie i");
}

bool usb_vendor_tx(const uint8_t data[32]) {
    if (!g_configured || g_ep_in_busy[2]) return false;
    __asm volatile("cpsid i");
    if (!g_configured || g_ep_in_busy[2]) {
        __asm volatile("cpsie i");
        return false;
    }
    g_ep_in_busy[2] = true;
    ep_in_write(2, data, 32);
    __asm volatile("cpsie i");
    return true;
}
