#include "scanner.h"
#include "hall_lut.h"
#include "stm32f405.h"
#include "board.h"

#ifndef SANDBOX_DEFAULT
#define SANDBOX_DEFAULT 1
#endif

/* A key counts as calibrated once it has been pressed this many ADC counts below rest (~3.3 mm) */
#define CAL_OK_SPAN 420U

cfw_config_t g_cfg = {
    .sandbox       = SANDBOX_DEFAULT,
    .rt_enable     = 1,
    .actuation     = 150,   /* 1.50 mm default */
    .rt_press      = 15,    /* 0.15 mm RT press */
    .rt_release    = 15,    /* 0.15 mm RT release */
    .rt_continuous = 1,
    .socd_ad       = 0,
    .ema_shift     = 1,     /* median3 + 0.5 EMA: ~0.25 ms lag, <1 count RMS */
    .top_dz        = 20,    /* 0.20 mm top deadzone: guarantees 100% clean RT reset */
    .curve_mode    = 0,     /* Physical Hall dipole LUT */
    .settle_us     = 2,     /* 2 us zero-crosstalk mux settle (~7.2 kHz pipelined) */
    .adc_smp       = 1,     /* 15 cycles @ 21 MHz */
    .chatter_ms    = 4,     /* 2.0 ms eager chatter guard (0 ms press/release lag!) */
};

key_state_t g_keys[MATRIX_ROWS][MATRIX_COLS];
uint8_t     g_keymap[2][MATRIX_ROWS][MATRIX_COLS];
uint32_t    g_scan_hz = 0;
uint8_t     g_cal_mode = 0;

void scanner_reset_keymap(void) {
    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            g_keymap[0][r][c] = keymap_l0[r][c];
            g_keymap[1][r][c] = keymap_l1[r][c];
        }
    }
}

typedef struct {
    GPIO_TypeDef *port;
    uint8_t       pin;
} col_pin_t;

static const col_pin_t g_cols[MATRIX_COLS] = {
    { GPIOA,  8 }, { GPIOA,  9 }, { GPIOA, 10 }, { GPIOA, 11 },
    { GPIOA, 12 }, { GPIOA, 15 }, { GPIOC, 10 }, { GPIOC, 11 },
    { GPIOC, 12 }, { GPIOD,  2 }, { GPIOB,  3 }, { GPIOB,  4 },
    { GPIOB,  5 }, { GPIOB,  6 },
};

static uint16_t g_dma_buf[2][MATRIX_ROWS];

/* SOCD (A = R2C1, D = R2C3) last-key-pressed tracking */
static uint8_t g_socd_last = 0;
static uint8_t g_prev_a = 0, g_prev_d = 0;

static inline uint16_t median3(uint16_t a, uint16_t b, uint16_t c) {
    if (a > b) { uint16_t t = a; a = b; b = t; }
    if (b > c) { b = c; }
    return (a > b) ? a : b;
}

static inline void key_update_inv_span(key_state_t *k) {
    uint32_t span = (k->cal_top > k->cal_bot + 200U) ? (uint32_t)(k->cal_top - k->cal_bot) : 200UL;
    k->inv_span_q16 = (1023UL << 16) / span;
}

void scanner_recompute_inv_spans(void) {
    for (uint8_t r = 0; r < MATRIX_ROWS; r++)
        for (uint8_t c = 0; c < MATRIX_COLS; c++)
            key_update_inv_span(&g_keys[r][c]);
}

void scanner_apply_adc_timing(void) {
    uint32_t smp = g_cfg.adc_smp <= 3U ? g_cfg.adc_smp : 1U;
    ADC1->SMPR1 = 0;
    ADC1->SMPR2 = (smp << 0) | (smp << 3) | (smp << 6) | (smp << 9) | (smp << 21);
}

static inline void start_col_dma(uint8_t c, uint8_t buf_idx) {
    g_cols[c].port->BSRR = (1UL << (g_cols[c].pin + 16U));
    if (g_cfg.settle_us > 0) delay_us(g_cfg.settle_us);

    DMA2->S[0].CR &= ~1UL;
    while (DMA2->S[0].CR & 1UL) {}
    DMA2->LIFCR = 0x3DUL;
    DMA2->S[0].M0AR = (uint32_t)g_dma_buf[buf_idx];
    DMA2->S[0].NDTR = MATRIX_ROWS;
    DMA2->S[0].CR |= 1UL;

    ADC1->SR = 0;
    ADC1->CR2 |= (1UL << 30);
}

static inline void finish_col_dma(uint8_t c) {
    for (uint32_t t = 0; t < 50000UL; t++) {
        if (DMA2->LISR & (1UL << 5)) break;
    }
    DMA2->S[0].CR &= ~1UL;
    g_cols[c].port->BSRR = (1UL << g_cols[c].pin);
}

void scanner_init(void) {
    RCC->APB2ENR |= (1UL << 8);
    RCC->AHB1ENR |= (1UL << 22);
    (void)RCC->AHB1ENR;

    ADC_COMMON->CCR = (1UL << 16); /* 84 / 4 = 21 MHz */
    ADC1->CR1 = (1UL << 8);        /* SCAN */
    scanner_apply_adc_timing();

    ADC1->SQR1 = ((MATRIX_ROWS - 1UL) << 20);
    ADC1->SQR2 = 0;
    ADC1->SQR3 = (3UL << 0) | (2UL << 5) | (0UL << 10) | (1UL << 15) | (7UL << 20);

    DMA2->S[0].CR = 0;
    while (DMA2->S[0].CR & 1UL) {}
    DMA2->S[0].PAR  = (uint32_t)&ADC1->DR;
    DMA2->S[0].M0AR = (uint32_t)g_dma_buf[0];
    DMA2->S[0].FCR  = 0;
    DMA2->S[0].CR   = (1UL << 13) | (1UL << 11) | (1UL << 10);

    ADC1->CR2 = (1UL << 0) | (1UL << 8) | (1UL << 9);
    delay_ms(20);

    scanner_reset_keymap();
    scanner_calibrate_top();
}

void scanner_calibrate_top(void) {
    uint32_t acc[MATRIX_ROWS][MATRIX_COLS];
    for (uint8_t r = 0; r < MATRIX_ROWS; r++)
        for (uint8_t c = 0; c < MATRIX_COLS; c++)
            acc[r][c] = 0;

    for (int w = 0; w < 16; w++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            start_col_dma(c, 0);
            finish_col_dma(c);
        }
    }

    const uint32_t N = 64;
    for (uint32_t i = 0; i < N; i++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            start_col_dma(c, 0);
            finish_col_dma(c);
            for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
                acc[r][c] += g_dma_buf[0][r];
            }
        }
    }

    uint32_t now = DWT_CYCCNT;
    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            uint16_t base = (uint16_t)((acc[r][c] + (N / 2U)) / N);
            key_state_t *k = &g_keys[r][c];
            /* Keep any learned travel span and just move it with the new rest point */
            uint16_t span = (k->cal_top > k->cal_bot + 150U) ? (uint16_t)(k->cal_top - k->cal_bot) : 800U;
            k->raw_adc       = base;
            k->prev_adc      = base;
            k->m0            = base;
            k->m1            = base;
            k->filt_q4       = (uint16_t)(base << 4);
            k->cal_top       = base;
            k->cal_bot       = (base > span + 100U) ? (uint16_t)(base - span) : 100U;
            k->last_edge_cyc = now;
            k->drift_acc     = 0;
            k->travel        = 0;
            k->rt_ref        = 0;
            k->rt_active     = 0;
            k->pressed       = 0;
            key_update_inv_span(k);
        }
    }
}

static inline void set_key_state(key_state_t *k, uint8_t new_state, uint32_t now_cyc, uint32_t guard_cyc) {
    if (new_state == k->pressed) return;
    /* Eager chatter guard: 0ms latency on real press/release, blocks bounce within guard_cyc */
    if (guard_cyc > 0 && (uint32_t)(now_cyc - k->last_edge_cyc) < guard_cyc) {
        return;
    }
    k->pressed = new_state;
    k->last_edge_cyc = now_cyc;
}

static inline void update_key(key_state_t *k, uint16_t raw, uint32_t now_cyc, uint32_t guard_cyc) {
    /* 1. 3-sample median filter: kills 100% of single-sample ADC spikes with 0.14ms ramp lag */
    uint16_t med = median3(raw, k->m0, k->m1);
    k->m1 = k->m0;
    k->m0 = raw;

    /* 2. Lightweight Q4 EMA (default shift=1 -> 0.5 weight, <1 count RMS, ~0.14ms tau) */
    uint16_t adc;
    if (g_cfg.ema_shift == 0U) {
        adc = med;
        k->filt_q4 = (uint16_t)(med << 4);
    } else {
        uint8_t sh = g_cfg.ema_shift > 3U ? 3U : g_cfg.ema_shift;
        int32_t diff = ((int32_t)med << 4) - (int32_t)k->filt_q4;
        k->filt_q4 = (uint16_t)((int32_t)k->filt_q4 + (diff >> sh));
        adc = (uint16_t)((k->filt_q4 + 8U) >> 4);
    }
    int32_t step = (int32_t)adc - (int32_t)k->prev_adc;
    k->prev_adc = adc;
    k->raw_adc  = adc;

    /* 3. Calibration & symmetric stillness-gated thermal-drift tracking */
    if (g_cal_mode) {
        if (adc < k->cal_bot && (uint32_t)(k->cal_top - adc) < 2200UL) {
            k->cal_bot = adc;
            key_update_inv_span(k);
            if ((uint32_t)(k->cal_top - k->cal_bot) >= CAL_OK_SPAN) k->cal_ok = 1;
        }
    } else {
        if (!k->pressed && !k->rt_active && step >= -2 && step <= 2) {
            int32_t d = (int32_t)adc - (int32_t)k->cal_top;
            if (d >= -40 && d <= 40) {
                k->drift_acc += d;
                if (k->drift_acc >= 4096) {
                    k->cal_top++;
                    k->drift_acc = 0;
                    key_update_inv_span(k);
                } else if (k->drift_acc <= -4096) {
                    k->cal_top--;
                    k->drift_acc = 0;
                    key_update_inv_span(k);
                }
            } else {
                k->drift_acc = 0;
            }
        } else {
            k->drift_acc = 0;
        }
        if (adc < k->cal_bot && (uint32_t)(k->cal_top - adc) < 2200UL) {
            k->cal_bot = adc;
            key_update_inv_span(k);
        }
    }

    /* 4. Zero-division travel mapping with 10-count resting floor */
    uint32_t delta = (adc < k->cal_top) ? (uint32_t)(k->cal_top - adc) : 0UL;
    if (delta <= 10UL) {
        delta = 0UL;
    } else {
        delta -= 10UL;
    }
    uint32_t norm = (delta * k->inv_span_q16) >> 16;
    if (norm > 1023UL) norm = 1023UL;

    uint16_t tr = (g_cfg.curve_mode == 0U) ? g_hall_lut[norm] : (uint16_t)((norm * 400UL) >> 10);
    k->travel = tr;

    /* 5. Top deadzone: always guarantees clean release & RT reset */
    if (tr <= g_cfg.top_dz) {
        set_key_state(k, 0, now_cyc, guard_cyc);
        if (!k->pressed) {
            k->rt_active = 0;
            k->rt_ref    = tr;
        }
        return;
    }

    uint16_t act = k->act_ovr  ? k->act_ovr  : g_cfg.actuation;
    uint8_t  rtp = k->rt_p_ovr ? k->rt_p_ovr : g_cfg.rt_press;
    uint8_t  rtr = k->rt_r_ovr ? k->rt_r_ovr : g_cfg.rt_release;

    if (!g_cfg.rt_enable) {
        if (!k->pressed) {
            if (tr >= act) set_key_state(k, 1, now_cyc, guard_cyc);
        } else {
            uint16_t rel = (act > 5U) ? (uint16_t)(act - 5U) : 0U;
            if (tr < rel) set_key_state(k, 0, now_cyc, guard_cyc);
        }
        return;
    }

    /* 6. Rapid Trigger state machine */
    if (!k->rt_active) {
        if (tr >= act) {
            set_key_state(k, 1, now_cyc, guard_cyc);
            if (k->pressed) {
                k->rt_active = 1;
                k->rt_ref    = tr;
            }
        }
        return;
    }

    if (!g_cfg.rt_continuous && !k->pressed && tr < act) {
        k->rt_active = 0;
        return;
    }

    if (k->pressed) {
        if (tr > k->rt_ref) {
            k->rt_ref = tr;
        } else if ((uint32_t)(k->rt_ref - tr) >= rtr) {
            set_key_state(k, 0, now_cyc, guard_cyc);
            if (!k->pressed) k->rt_ref = tr;
        }
    } else {
        if (tr < k->rt_ref) {
            k->rt_ref = tr;
        } else if ((uint32_t)(tr - k->rt_ref) >= rtp) {
            set_key_state(k, 1, now_cyc, guard_cyc);
            if (k->pressed) k->rt_ref = tr;
        }
    }
}

static inline void process_col(uint8_t c, uint8_t buf_idx, uint32_t now_cyc, uint32_t guard_cyc) {
    const uint16_t *src = g_dma_buf[buf_idx];
    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        if (keymap_l0[r][c] == 0x00U) continue;
        update_key(&g_keys[r][c], src[r], now_cyc, guard_cyc);
    }
}

/* Pipelined full-matrix scan: overlaps CPU key processing of col (c-1) with DMA of col c */
void scanner_poll(void) {
    uint32_t now_cyc   = DWT_CYCCNT;
    uint32_t guard_cyc = (uint32_t)g_cfg.chatter_ms * (500UL * CYCLES_US); /* 0.5 ms units */

    start_col_dma(0, 0);
    for (uint8_t c = 0; c < MATRIX_COLS; c++) {
        if (c > 0) {
            process_col((uint8_t)(c - 1U), (uint8_t)((c - 1U) & 1U), now_cyc, guard_cyc);
        }
        finish_col_dma(c);
        if (c + 1U < MATRIX_COLS) {
            start_col_dma((uint8_t)(c + 1U), (uint8_t)((c + 1U) & 1U));
        }
    }
    process_col(MATRIX_COLS - 1U, (MATRIX_COLS - 1U) & 1U, now_cyc, guard_cyc);

    /* Track SOCD A (R2C1) / D (R2C3) edge order */
    uint8_t a = g_keys[2][1].pressed;
    uint8_t d = g_keys[2][3].pressed;
    if (a && !g_prev_a) g_socd_last = 1;
    if (d && !g_prev_d) g_socd_last = 2;
    g_prev_a = a;
    g_prev_d = d;
}

void scanner_build_nkro_report(uint8_t report[16]) {
    for (int i = 0; i < 16; i++) report[i] = 0;
    if (g_cfg.sandbox || g_cal_mode) return;

    /* Check if any key bound to KC_FN on Layer 0 is pressed */
    uint8_t fn_held = 0;
    for (uint8_t r = 0; r < MATRIX_ROWS && !fn_held; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            if (g_keys[r][c].pressed && g_keymap[0][r][c] == KC_FN) {
                fn_held = 1;
                break;
            }
        }
    }

    uint8_t mods = 0;
    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            if (!g_keys[r][c].pressed) continue;

            if (g_cfg.socd_ad && r == 2 && (c == 1 || c == 3)) {
                if (g_keys[2][1].pressed && g_keys[2][3].pressed) {
                    if (c == 1 && g_socd_last == 2) continue;
                    if (c == 3 && g_socd_last == 1) continue;
                }
            }

            uint8_t kc = g_keymap[0][r][c];
            if (fn_held && g_keymap[1][r][c] != 0x00U) {
                kc = g_keymap[1][r][c];
            }
            if (kc == 0x00U || kc == KC_FN) continue;

            if (kc >= 0xE0U && kc <= 0xE7U) {
                mods |= (uint8_t)(1U << (kc - 0xE0U));
            } else if (kc < 120U) {
                report[1 + (kc >> 3)] |= (uint8_t)(1U << (kc & 7U));
            }
        }
    }
    report[0] = mods;
}
