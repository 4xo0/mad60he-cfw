#include "stm32f405.h"
#include "board.h"
#include "usb_hs.h"
#include "scanner.h"
#include "flash_store.h"

#define CFW_VER_MAJ 5
#define CFW_VER_MIN 1

static uint8_t g_flash_loaded = 0;

static inline void put_u16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)(v >> 8);
}

static inline void put_u32(uint8_t *p, uint32_t v) {
    put_u16(p, (uint16_t)v);
    put_u16(p + 2, (uint16_t)(v >> 16));
}

__attribute__((cold, noinline))
static void handle_vendor_cmd_slow(const uint8_t req[32], uint8_t rep[32]) {
    uint8_t cmd = req[0];
    switch (cmd) {
    case 0x01U: {
        uint16_t hz = (g_scan_hz > 65535UL) ? 65535U : (uint16_t)g_scan_hz;
        rep[1]  = 'M';
        rep[2]  = '6';
        rep[3]  = '0';
        rep[4]  = CFW_VER_MAJ;
        rep[5]  = CFW_VER_MIN;
        rep[6]  = g_cfg.sandbox;
        rep[7]  = g_cfg.rt_enable;
        put_u16(&rep[8], g_cfg.actuation);
        rep[10] = g_cfg.rt_press;
        rep[11] = g_cfg.rt_release;
        rep[12] = g_cfg.rt_continuous;
        rep[13] = g_cfg.socd_ad;
        rep[14] = g_cfg.ema_shift;
        rep[15] = g_cfg.top_dz;
        put_u16(&rep[16], STM32_FLASH_SIZE_KB);
        put_u16(&rep[18], hz);
        rep[20] = g_cfg.curve_mode;
        rep[21] = g_cfg.settle_us;
        rep[22] = g_cfg.adc_smp;
        rep[23] = g_flash_loaded;
        rep[24] = g_cal_mode;
        rep[25] = g_cfg.chatter_ms;
        put_u16(&rep[26], g_vdda_mv);
        put_u16(&rep[28], (uint16_t)g_temp_c10);
        rep[30] = g_cfg.snap_rt;
        break;
    }
    case 0x03U: {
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
        g_cfg.snap_rt  = req[15] ? 1U : 0U;
        key_state_t *kf = &g_keys[0][0];
        for (uint8_t i = 0; i < MATRIX_KEYS; i++) kf[i].prev_q4 = 0xFFFFU;
        g_matrix_dirty = 1;
        rep[1] = 0x01U;
        break;
    }
    case 0x04U:
        scanner_calibrate_top();
        rep[1] = 0x01U;
        break;
    case 0x05U: {
        scanner_pause();
        bool ok = flash_store_save();
        scanner_resume();
        if (ok) g_flash_loaded = 1;
        rep[1] = ok ? 1U : 0U;
        break;
    }
    case 0x06U: {
        uint8_t idx = req[1];
        if (idx < MATRIX_KEYS) {
            uint16_t act = (uint16_t)(req[2] | (req[3] << 8));
            uint8_t  rtp = req[4] > 200U ? 200U : req[4];
            uint8_t  rtr = req[5] > 200U ? 200U : req[5];
            if (act != 0U) {
                if (act < 5U) act = 5U;
                else if (act > 390U) act = 390U;
            }
            key_state_t *k = &g_keys[idx / MATRIX_COLS][idx % MATRIX_COLS];
            k->act_ovr  = act;
            k->rt_p_ovr = rtp;
            k->rt_r_ovr = rtr;
            k->prev_q4  = 0xFFFFU;
        }
        rep[1] = 0x01U;
        break;
    }
    case 0x07U: {
        g_cal_mode = req[1] ? 1U : 0U;
        key_state_t *kf = &g_keys[0][0];
        if (g_cal_mode) {
            if (req[2]) {
                for (uint8_t i = 0; i < MATRIX_KEYS; i++) {
                    kf[i].cal_ok   = 0;
                    kf[i].polarity = 0;
                }
            }
            scanner_calibrate_top();
            for (uint8_t i = 0; i < MATRIX_KEYS; i++) {
                if (!kf[i].cal_ok) kf[i].cal_span = 260U;
            }
        } else {
            for (uint8_t i = 0; i < MATRIX_KEYS; i++) {
                if (!kf[i].cal_ok) kf[i].cal_span = DEF_CAL_SPAN;
            }
        }
        scanner_recompute_inv_spans();
        g_matrix_dirty = 1;
        rep[1] = g_cal_mode;
        break;
    }
    case 0x08U: {
        uint8_t  layer = req[1] ? 1U : 0U;
        uint32_t start = req[2];
        uint32_t cnt   = req[3] > 28U ? 28U : req[3];
        rep[1] = layer;
        rep[2] = (uint8_t)start;
        const uint8_t *km = &g_keymap[layer][0][0];
        for (uint32_t i = 0; i < cnt && (start + i) < MATRIX_KEYS; i++) {
            rep[3 + i] = km[start + i];
        }
        break;
    }
    case 0x09U: {
        uint8_t layer = req[1] ? 1U : 0U;
        uint8_t idx   = req[2];
        if (idx < MATRIX_KEYS) {
            g_keymap[layer][idx / MATRIX_COLS][idx % MATRIX_COLS] = req[3];
            scanner_rebuild_pressed_cache();
        }
        rep[1] = 0x01U;
        break;
    }
    case 0x0AU:
        scanner_reset_keymap();
        rep[1] = 0x01U;
        break;
    case 0x0BU: {
        uint8_t n = 0;
        const key_state_t *kf = &g_keys[0][0];
        for (uint8_t i = 0; i < MATRIX_KEYS; i++) {
            if (kf[i].cal_ok) {
                rep[1 + (i >> 3)] |= (uint8_t)(1U << (i & 7U));
                n++;
            }
        }
        rep[10] = n;
        break;
    }
    case 0x0DU: {
        uint32_t start = req[1];
        rep[1] = (uint8_t)start;
        const key_state_t *kf = &g_keys[0][0];
        for (uint32_t i = 0; i < 7U && (start + i) < MATRIX_KEYS; i++) {
            const key_state_t *k = &kf[start + i];
            uint8_t o = (uint8_t)(2U + i * 4U);
            put_u16(&rep[o + 0], k->act_ovr);
            rep[o + 2] = k->rt_p_ovr;
            rep[o + 3] = k->rt_r_ovr;
        }
        break;
    }
    default:
        return;
    }

    usb_vendor_tx(rep);
}

__attribute__((noinline))
static void handle_vendor_cmd(const uint8_t req[32]) {
    uint8_t rep[32];
    for (int i = 0; i < 32; i++) rep[i] = 0;

    if (req[0] == 0x96U && req[1] == 0x96U && req[3] == 0x96U) {
        scanner_pause();
        bootloader_jump();
    }

    uint8_t cmd = req[0];
    rep[0] = cmd;

    if (cmd == 0x0CU) {
        uint32_t start = req[1];
        rep[1] = (uint8_t)start;
        if (start < MATRIX_KEYS) {
            const key_state_t *kf = &g_keys[0][0] + start;
            uint32_t n = MATRIX_KEYS - start;
            if (n > 30U) n = 30U;
            for (uint32_t i = 0; i < n; i++) {
                uint32_t t = ((uint32_t)kf[i].travel + 2U) >> 2;
                rep[2 + i] = (uint8_t)(t | ((uint32_t)kf[i].pressed << 7));
            }
        }
        usb_vendor_tx(rep);
    } else if (cmd == 0x02U) {
        uint32_t start = req[1];
        uint32_t cnt   = req[2] > 6U ? 6U : req[2];
        rep[1] = (uint8_t)start;
        if (start < MATRIX_KEYS) {
            const key_state_t *kf = &g_keys[0][0];
            uint8_t r = (uint8_t)(start / MATRIX_COLS);
            uint8_t c = (uint8_t)(start % MATRIX_COLS);
            for (uint32_t i = 0; i < cnt && (start + i) < MATRIX_KEYS; i++) {
                uint8_t o = (uint8_t)(2U + i * 5U);
                put_u16(&rep[o + 0], scanner_get_raw_adc(r, c));
                put_u16(&rep[o + 2], kf[start + i].travel);
                rep[o + 4] = kf[start + i].pressed;
                if (++c >= MATRIX_COLS) { c = 0; r++; }
            }
        }
        usb_vendor_tx(rep);
    } else if (cmd == 0x0EU) {
        uint16_t hz = (g_scan_hz > 65535UL) ? 65535U : (uint16_t)g_scan_hz;
        rep[1]  = g_sof_locked;
        put_u16(&rep[2],  hz);
        put_u16(&rep[4],  g_sof_hz);
        put_u16(&rep[6],  (uint16_t)g_sof_phase_err);
        put_u16(&rep[8],  g_col_cycles_avg);
        put_u16(&rep[10], g_col_cycles_max);
        put_u16(&rep[12], g_nom_period);
        put_u16(&rep[14], g_rest_max_dev_q4);
        put_u32(&rep[16], g_dma_overruns);
        put_u32(&rep[20], g_usb_ep1_tx_cnt);
        put_u32(&rep[24], g_usb_ep1_chain_cnt);
        put_u16(&rep[28], g_usb_in_offset_cyc);
        rep[30] = g_usb_in_offset_valid;
        rep[31] = g_pipelined_24k;
        usb_vendor_tx(rep);
    } else {
        handle_vendor_cmd_slow(req, rep);
    }
}

static inline bool report_changed(const uint8_t a[16], const uint8_t b[16]) {
    for (int i = 0; i < 16; i++)
        if (a[i] != b[i]) return true;
    return false;
}

static void on_usb_connect(uint8_t prev_rep[16], uint8_t cur_rep[16]) {
    for (int i = 0; i < 16; i++) {
        prev_rep[i] = 0;
        cur_rep[i]  = 0;
    }
    if (!g_cfg.sandbox) usb_submit_keyboard(cur_rep);
}

int main(void) {
    board_init();
    scanner_init();

    uint16_t saved_esc_top = 0;
    if (flash_store_load()) {
        g_flash_loaded = 1;
        saved_esc_top  = (uint16_t)(g_keys[0][0].cal_top_q4 >> 4);
        scanner_apply_adc_timing();
    }
    scanner_calibrate_top();
    if (scanner_esc_held_on_boot(saved_esc_top)) {
        scanner_pause();
        bootloader_jump();
    }
    scanner_pause();
    usb_hs_init();
    scanner_resume();
    scanner_update_timing_cache();

    uint8_t  prev_rep[16] = {0};
    uint8_t  cur_rep[16]  = {0};
    bool     was_cfg      = false;
    uint32_t scans        = 0;
    uint32_t t_sec        = DWT_CYCCNT;
    uint8_t  env_sec      = 0;
    uint8_t  idle_secs    = 0;
    uint8_t  active_in_s  = 0;
    uint16_t ep2_wait_cnt = 0;

    while (1) {
        bool scan_done = scanner_poll_col();

        if (__builtin_expect(g_matrix_dirty && was_cfg, 0)) {
            active_in_s = 1;
            g_matrix_dirty = 0;
            scanner_build_nkro_report(cur_rep);
            if (report_changed(cur_rep, prev_rep)) {
                for (int i = 0; i < 16; i++) prev_rep[i] = cur_rep[i];
                usb_submit_keyboard(cur_rep);
            }
        }

        if (__builtin_expect(scan_done, 0)) {
            if (g_any_pressed) active_in_s = 1;
            scans++;
            if (__builtin_expect((uint32_t)(DWT_CYCCNT - t_sec) >= SYSCLK_HZ, 0)) {
                g_scan_hz = scans;
                scans     = 0;
                t_sec     = DWT_CYCCNT;
                scanner_perf_tick_1s();
                scanner_update_timing_cache();
                if (active_in_s || g_any_pressed) {
                    idle_secs = 0;
                } else if (idle_secs < 60U) {
                    idle_secs++;
                }
                active_in_s = 0;
                if (!g_cal_mode && idle_secs >= 10U && ++env_sec >= 30U) {
                    env_sec = 0;
                    scanner_sample_env(0U);
                }
            }

            if (usb_hs_configured()) {
                if (!was_cfg) {
                    was_cfg = true;
                    g_matrix_dirty = 1;
                    on_usb_connect(prev_rep, cur_rep);
                }
                if (__builtin_expect(usb_vendor_rx_available(), 0)) {
                    if (usb_vendor_tx_ready() || ++ep2_wait_cnt >= 32U) {
                        ep2_wait_cnt = 0;
                        uint8_t req[32];
                        usb_vendor_rx_read(req);
                        handle_vendor_cmd(req);
                    }
                } else {
                    ep2_wait_cnt = 0;
                }
            } else {
                was_cfg = false;
            }
        }
    }
}
