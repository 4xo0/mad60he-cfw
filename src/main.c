#include "stm32f405.h"
#include "board.h"
#include "usb_hs.h"
#include "scanner.h"
#include "flash_store.h"

#define CFW_VER_MAJ 3
#define CFW_VER_MIN 10

static uint8_t g_flash_loaded = 0;

static void handle_vendor_cmd(const uint8_t req[32]) {
    uint8_t rep[32];
    for (int i = 0; i < 32; i++) rep[i] = 0;

    /* Compatible with tools/flash.py: [0x96, 0x96, *, 0x96] -> jump to bootloader */
    if (req[0] == 0x96U && req[1] == 0x96U && req[3] == 0x96U) {
        scanner_pause();
        bootloader_jump();
    }

    uint8_t cmd = req[0];
    if (cmd == 0x01U) {
        uint16_t flash_kb = STM32_FLASH_SIZE_KB;
        uint16_t hz = (g_scan_hz > 65535UL) ? 65535U : (uint16_t)g_scan_hz;
        rep[0]  = 0x01U;
        rep[1]  = 'M';
        rep[2]  = '6';
        rep[3]  = '0';
        rep[4]  = CFW_VER_MAJ;
        rep[5]  = CFW_VER_MIN;
        rep[6]  = g_cfg.sandbox;
        rep[7]  = g_cfg.rt_enable;
        rep[8]  = (uint8_t)(g_cfg.actuation & 0xFFU);
        rep[9]  = (uint8_t)(g_cfg.actuation >> 8);
        rep[10] = g_cfg.rt_press;
        rep[11] = g_cfg.rt_release;
        rep[12] = g_cfg.rt_continuous;
        rep[13] = g_cfg.socd_ad;
        rep[14] = g_cfg.ema_shift;
        rep[15] = g_cfg.top_dz;
        rep[16] = (uint8_t)(flash_kb & 0xFFU);
        rep[17] = (uint8_t)(flash_kb >> 8);
        rep[18] = (uint8_t)(hz & 0xFFU);
        rep[19] = (uint8_t)(hz >> 8);
        rep[20] = g_cfg.curve_mode;
        rep[21] = g_cfg.settle_us;
        rep[22] = g_cfg.adc_smp;
        rep[23] = g_flash_loaded;
        rep[24] = g_cal_mode;
        rep[25] = g_cfg.chatter_ms;
        rep[26] = (uint8_t)(g_vdda_mv & 0xFFU);
        rep[27] = (uint8_t)(g_vdda_mv >> 8);
        rep[28] = (uint8_t)((uint16_t)g_temp_c10 & 0xFFU);
        rep[29] = (uint8_t)((uint16_t)g_temp_c10 >> 8);
        rep[30] = g_cfg.snap_rt;
        usb_vendor_tx(rep);
    } else if (cmd == 0x02U) {
        uint8_t start = req[1];
        uint8_t cnt   = req[2];
        if (cnt > 6U) cnt = 6U;
        rep[0] = 0x02U;
        rep[1] = start;
        for (uint8_t i = 0; i < cnt; i++) {
            uint8_t idx = (uint8_t)(start + i);
            if (idx >= MATRIX_KEYS) break;
            const key_state_t *k = &g_keys[idx / MATRIX_COLS][idx % MATRIX_COLS];
            uint8_t o = (uint8_t)(2U + i * 5U);
            rep[o + 0] = (uint8_t)(k->raw_adc & 0xFFU);
            rep[o + 1] = (uint8_t)(k->raw_adc >> 8);
            rep[o + 2] = (uint8_t)(k->travel & 0xFFU);
            rep[o + 3] = (uint8_t)(k->travel >> 8);
            rep[o + 4] = k->pressed;
        }
        usb_vendor_tx(rep);
    } else if (cmd == 0x03U) {
        g_cfg.sandbox       = req[1] ? 1U : 0U;
        g_cfg.rt_enable     = req[2] ? 1U : 0U;
        uint16_t act        = (uint16_t)(req[3] | (req[4] << 8));
        if (act >= 5U && act <= 390U) g_cfg.actuation = act;
        if (req[5] >= 1U && req[5] <= 200U) g_cfg.rt_press   = req[5];
        if (req[6] >= 1U && req[6] <= 200U) g_cfg.rt_release = req[6];
        g_cfg.rt_continuous = req[7] ? 1U : 0U;
        g_cfg.socd_ad       = req[8] ? 1U : 0U;
        g_cfg.ema_shift     = req[9] <= 3U ? req[9] : 3U;
        if (req[10] <= 50U) g_cfg.top_dz = req[10];
        g_cfg.curve_mode    = req[11] ? 1U : 0U;
        uint8_t timing_changed = 0;
        if (req[12] <= 10U && req[12] != g_cfg.settle_us) {
            g_cfg.settle_us = req[12];
            timing_changed = 1;
        }
        if (req[13] <= 3U && req[13] != g_cfg.adc_smp) {
            g_cfg.adc_smp = req[13];
            timing_changed = 1;
        }
        if (timing_changed) scanner_apply_adc_timing();
        if (req[14] <= 20U) {
            g_cfg.chatter_ms = req[14];
            scanner_update_timing_cache();
        }
        g_cfg.snap_rt = req[15] ? 1U : 0U;
        g_matrix_dirty = 1;
        rep[0] = 0x03U;
        rep[1] = 0x01U;
        usb_vendor_tx(rep);
    } else if (cmd == 0x04U) {
        scanner_calibrate_top();
        rep[0] = 0x04U;
        rep[1] = 0x01U;
        usb_vendor_tx(rep);
    } else if (cmd == 0x05U) {
        scanner_pause();
        bool ok = flash_store_save();
        scanner_resume();
        if (ok) g_flash_loaded = 1;
        rep[0] = 0x05U;
        rep[1] = ok ? 1U : 0U;
        usb_vendor_tx(rep);
    } else if (cmd == 0x06U) {
        /* Per-key override with bounds clamping (0 = use global) */
        uint8_t idx = req[1];
        if (idx < MATRIX_KEYS) {
            uint16_t act = (uint16_t)(req[2] | (req[3] << 8));
            uint8_t  rtp = req[4];
            uint8_t  rtr = req[5];
            if (act != 0U) {
                if (act < 5U) act = 5U;
                else if (act > 390U) act = 390U;
            }
            if (rtp > 200U) rtp = 200U;
            if (rtr > 200U) rtr = 200U;
            key_state_t *k = &g_keys[idx / MATRIX_COLS][idx % MATRIX_COLS];
            k->act_ovr  = act;
            k->rt_p_ovr = rtp;
            k->rt_r_ovr = rtr;
        }
        rep[0] = 0x06U;
        rep[1] = 0x01U;
        usb_vendor_tx(rep);
    } else if (cmd == 0x07U) {
        g_cal_mode = req[1] ? 1U : 0U;
        if (g_cal_mode) {
            if (req[2]) {
                for (uint8_t i = 0; i < MATRIX_KEYS; i++) {
                    key_state_t *k = &g_keys[i / MATRIX_COLS][i % MATRIX_COLS];
                    k->cal_ok   = 0;
                    k->polarity = 0;
                }
            }
            scanner_calibrate_top();
            for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
                for (uint8_t c = 0; c < MATRIX_COLS; c++) {
                    key_state_t *k = &g_keys[r][c];
                    if (k->cal_ok) continue;
                    k->cal_span = 260U; /* low start threshold so pressing expands span */
                }
            }
            scanner_recompute_inv_spans();
        } else {
            /* Restore uncalibrated keys back to safe default span (fixes 2.6x oversensitivity!) */
            for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
                for (uint8_t c = 0; c < MATRIX_COLS; c++) {
                    key_state_t *k = &g_keys[r][c];
                    if (!k->cal_ok) k->cal_span = DEF_CAL_SPAN;
                }
            }
            scanner_recompute_inv_spans();
        }
        g_matrix_dirty = 1;
        rep[0] = 0x07U;
        rep[1] = g_cal_mode;
        usb_vendor_tx(rep);
    } else if (cmd == 0x08U) {
        uint8_t layer = req[1] ? 1U : 0U;
        uint8_t start = req[2];
        uint8_t cnt   = req[3] > 28U ? 28U : req[3];
        rep[0] = 0x08U;
        rep[1] = layer;
        rep[2] = start;
        for (uint8_t i = 0; i < cnt; i++) {
            uint8_t idx = (uint8_t)(start + i);
            if (idx >= MATRIX_KEYS) break;
            rep[3 + i] = g_keymap[layer][idx / MATRIX_COLS][idx % MATRIX_COLS];
        }
        usb_vendor_tx(rep);
    } else if (cmd == 0x09U) {
        uint8_t layer = req[1] ? 1U : 0U;
        uint8_t idx   = req[2];
        if (idx < MATRIX_KEYS) {
            g_keymap[layer][idx / MATRIX_COLS][idx % MATRIX_COLS] = req[3];
            g_matrix_dirty = 1;
        }
        rep[0] = 0x09U;
        rep[1] = 0x01U;
        usb_vendor_tx(rep);
    } else if (cmd == 0x0AU) {
        scanner_reset_keymap();
        rep[0] = 0x0AU;
        rep[1] = 0x01U;
        usb_vendor_tx(rep);
    } else if (cmd == 0x0BU) {
        uint8_t n = 0;
        rep[0] = 0x0BU;
        for (uint8_t i = 0; i < MATRIX_KEYS; i++) {
            if (g_keys[i / MATRIX_COLS][i % MATRIX_COLS].cal_ok) {
                rep[1 + (i >> 3)] |= (uint8_t)(1U << (i & 7U));
                n++;
            }
        }
        rep[10] = n;
        usb_vendor_tx(rep);
    } else if (cmd == 0x0CU) {
        uint8_t start = req[1];
        rep[0] = 0x0CU;
        rep[1] = start;
        for (uint8_t i = 0; i < 30U; i++) {
            uint8_t idx = (uint8_t)(start + i);
            if (idx >= MATRIX_KEYS) break;
            const key_state_t *k = &g_keys[idx / MATRIX_COLS][idx % MATRIX_COLS];
            uint16_t t = (uint16_t)((k->travel + 2U) >> 2);
            if (t > 127U) t = 127U;
            rep[2 + i] = (uint8_t)(t | (k->pressed ? 0x80U : 0U));
        }
        usb_vendor_tx(rep);
    } else if (cmd == 0x0DU) {
        uint8_t start = req[1];
        rep[0] = 0x0DU;
        rep[1] = start;
        for (uint8_t i = 0; i < 7U; i++) {
            uint8_t idx = (uint8_t)(start + i);
            if (idx >= MATRIX_KEYS) break;
            const key_state_t *k = &g_keys[idx / MATRIX_COLS][idx % MATRIX_COLS];
            uint8_t o = (uint8_t)(2U + i * 4U);
            rep[o + 0] = (uint8_t)(k->act_ovr & 0xFFU);
            rep[o + 1] = (uint8_t)(k->act_ovr >> 8);
            rep[o + 2] = k->rt_p_ovr;
            rep[o + 3] = k->rt_r_ovr;
        }
        usb_vendor_tx(rep);
    }
}

static bool report_changed(const uint8_t a[16], const uint8_t b[16]) {
    for (int i = 0; i < 16; i++)
        if (a[i] != b[i]) return true;
    return false;
}

int main(void) {
    board_init();
    usb_hs_init();
    scanner_init();

    if (flash_store_load()) {
        g_flash_loaded = 1;
        scanner_apply_adc_timing();
    }
    /* Single boot calibration using the final loaded ADC/settle timing */
    scanner_calibrate_top();
    scanner_update_timing_cache();

    uint8_t prev_rep[16] = {0};
    uint8_t cur_rep[16]  = {0};
    bool    tx_pending   = false;
    bool    was_cfg      = false;
    uint32_t scans = 0;
    uint32_t t_sec = DWT_CYCCNT;
    uint8_t  env_sec = 0;

    while (1) {
        bool scan_done = scanner_poll_col();
        if (scan_done) {
            scans++;
            if ((uint32_t)(DWT_CYCCNT - t_sec) >= SYSCLK_HZ) {
                g_scan_hz = scans;
                scans = 0;
                t_sec = DWT_CYCCNT;
                scanner_update_timing_cache();
                /* Sample VREFINT/Temp every 10 s when idle (0 us gameplay jitter, rare TIM1 pause) */
                if (!g_cal_mode && !g_any_pressed && ++env_sec >= 10U) {
                    env_sec = 0;
                    scanner_sample_env(0U);
                }
            }
        }

        if (g_matrix_dirty || tx_pending || scan_done) {
            if (usb_hs_configured()) {
                if (!was_cfg) {
                    was_cfg = true;
                    for (int i = 0; i < 16; i++) prev_rep[i] = 0;
                    tx_pending     = false;
                    g_matrix_dirty = 1;
                }
                if (g_matrix_dirty) {
                    g_matrix_dirty = 0;
                    scanner_build_nkro_report(cur_rep);
                    tx_pending = report_changed(cur_rep, prev_rep);
                }
                if (tx_pending && usb_send_keyboard(cur_rep)) {
                    for (int i = 0; i < 16; i++) prev_rep[i] = cur_rep[i];
                    tx_pending = false;
                }
                if (scan_done && usb_vendor_rx_available()) {
                    uint8_t req[32];
                    usb_vendor_rx_read(req);
                    handle_vendor_cmd(req);
                }
            } else {
                was_cfg = false;
            }
        }
    }
}
