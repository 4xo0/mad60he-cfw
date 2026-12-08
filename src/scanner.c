#include "scanner.h"
#include "hall_lut.h"
#include "stm32f405.h"
#include "board.h"
#include "usb_hs.h"

#ifndef SANDBOX_DEFAULT
#define SANDBOX_DEFAULT 1
#endif

cfw_config_t g_cfg = {
    .sandbox       = SANDBOX_DEFAULT,
    .rt_enable     = 1,
    .actuation     = 150,   /* 1.50 mm default */
    .rt_press      = 15,    /* 0.15 mm RT press */
    .rt_release    = 15,    /* 0.15 mm RT release */
    .rt_continuous = 1,
    .socd_ad       = 0,
    .ema_shift     = 1,     /* adaptive Q8 filter */
    .top_dz        = 20,    /* 0.20 mm top deadzone */
    .curve_mode    = 0,     /* Hall dipole LUT */
    .settle_us     = 1,     /* 24 kHz pipelined SAR */
    .adc_smp       = 1,     /* 15 cycles @ 21 MHz */
    .chatter_ms    = 4,     /* 2.0 ms eager chatter guard */
    .snap_rt       = 0,
};

/* Hot scanner state in 64 KB CCM RAM (0x10000000, separate from DMA2 SRAM) */
#define CCM_BSS __attribute__((section(".ccm_bss")))

/* Column-major 16-byte hot key state */
#define HK_PRESSED     (1U << 0)
#define HK_RT_ACTIVE   (1U << 1)
#define HK_POLARITY    (1U << 2)
#define HK_HAS_TRAVEL  (1U << 3)
#define HK_GUARD_BLOCK (1U << 4)

typedef struct {
    int32_t  filt_q8;       /* Q8 filter state */
    int32_t  active_th_q8;  /* Q8 rest threshold: cal_top_q8 -/+ rest_floor_q8 */
    uint16_t rest_floor_q8; /* Per-key resting floor in Q8 */
    uint16_t guard_cnt;     /* Chatter guard countdown */
    uint8_t  flags;         /* HK_* bitmask */
    int8_t   dir_streak;    /* Signed trend counter */
    uint8_t  snap_th_q8_hi; /* Fast-snap threshold in LSB */
    uint8_t  _pad;
} hot_key_t;

CCM_BSS static hot_key_t g_hot[MATRIX_COLS][MATRIX_ROWS];
CCM_BSS static uint8_t   g_col_row_mask[MATRIX_COLS];
CCM_BSS key_state_t      g_keys[MATRIX_ROWS][MATRIX_COLS];
CCM_BSS uint8_t          g_keymap[2][MATRIX_ROWS][MATRIX_COLS];
CCM_BSS static uint16_t  g_hall_lut_ccm[1024];

/* O(1) pressed-key bitmask cache (70 bits = 3 words) + Fn counter */
CCM_BSS static uint32_t  g_pressed_mask[3];
static uint8_t           g_fn_pressed_cnt = 0;

uint32_t    g_scan_hz      = 24000;
uint8_t     g_cal_mode     = 0;
uint8_t     g_matrix_dirty = 1;
uint8_t     g_any_pressed  = 0;
uint16_t    g_vdda_mv      = 3300;
int16_t     g_temp_c10     = 250;

/* Live performance, pipelined SAR & xHCI IN-token lock telemetry */
volatile uint8_t  g_sof_locked      = 0;
volatile int16_t  g_sof_phase_err   = 0;
uint8_t           g_pipelined_24k   = 1;
uint16_t          g_sof_hz          = 0;
uint16_t          g_nom_period      = 500;
uint16_t          g_col_cycles_avg  = 0;
uint16_t          g_col_cycles_max  = 0;
uint16_t          g_rest_max_dev_q4 = 0;
uint32_t          g_dma_overruns    = 0;

static uint32_t g_col_cyc_sum  = 0;
static uint32_t g_col_cyc_cnt  = 0;
static uint32_t g_col_cyc_peak = 0;
static uint16_t g_rest_dev_acc = 0;
static uint32_t g_prev_sof_cnt   = 0;
static uint16_t g_guard_col_mask = 0;

static uint16_t g_guard_scans = 48;
static uint8_t  g_snap_half   = 4; /* half-window in scans (capped at 4 inside 8-entry ring) */

static uint16_t g_vdda_boot_mv  = 0;
static uint8_t  g_vdda_unstable = 0;

uint16_t scanner_get_raw_adc(uint8_t r, uint8_t c) {
    return (uint16_t)((g_hot[c][r].filt_q8 + 128) >> 8);
}

void scanner_rebuild_pressed_cache(void) {
    g_pressed_mask[0] = 0;
    g_pressed_mask[1] = 0;
    g_pressed_mask[2] = 0;
    uint8_t fn_cnt = 0;
    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            if (g_keys[r][c].pressed) {
                uint8_t idx = (uint8_t)(r * MATRIX_COLS + c);
                g_pressed_mask[idx >> 5] |= (1UL << (idx & 31U));
                if (g_keymap[0][r][c] == KC_FN) fn_cnt++;
            }
        }
    }
    g_fn_pressed_cnt = fn_cnt;
    g_matrix_dirty   = 1;
}

void scanner_reset_keymap(void) {
    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            g_keymap[0][r][c] = keymap_l0[r][c];
            g_keymap[1][r][c] = keymap_l1[r][c];
        }
    }
    scanner_rebuild_pressed_cache();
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

/* 2-slot triple simultaneous ADC DMA ring (14 cols x 6 halfwords = 84):
   Slot 0: [0]=R4(PA7), [1]=R1(PA2), [2]=R2_a(PA0)
   Slot 1: [3]=R0(PA3), [4]=R3(PA1), [5]=R2_b(PA0) (R2 2x oversampled)
   At settle=1, smp=1: period=500 cyc (24 kHz), CCR3=128 (Slot 1 SAR overlaps next mux settle). */
#define ADC_DMA_LEN   6U
#define ADC_RING_LEN  (MATRIX_COLS * ADC_DMA_LEN) /* 84 */
static volatile uint16_t g_dma_ring[MATRIX_COLS][ADC_DMA_LEN];

/* O(1) NDTR -> active column lookup table in CCM RAM */
CCM_BSS static uint8_t g_ndtr_to_col[ADC_RING_LEN + 1U];

static uint32_t g_bsrr_a[MATRIX_COLS];
static uint32_t g_bsrr_b[MATRIX_COLS];
static uint32_t g_bsrr_c[MATRIX_COLS];
static uint32_t g_bsrr_d[MATRIX_COLS];
static volatile uint8_t g_hw_running = 0;
static uint8_t  g_proc_col   = 0;
static uint8_t  g_drift_r    = 0;
static uint8_t  g_drift_c    = 0;
static uint8_t  g_drift_div  = 0;
static uint8_t  g_col_cnt    = 0;
static uint8_t  g_any_acc    = 0;

#define PA_COLS_MASK ((1UL<<8)|(1UL<<9)|(1UL<<10)|(1UL<<11)|(1UL<<12)|(1UL<<15))
#define PB_COLS_MASK ((1UL<<3)|(1UL<<4)|(1UL<<5)|(1UL<<6))
#define PC_COLS_MASK ((1UL<<10)|(1UL<<11)|(1UL<<12))
#define PD_COLS_MASK (1UL<<2)

static void build_lookup_tables(void) {
    for (uint8_t c = 0; c < MATRIX_COLS; c++) {
        uint32_t a = PA_COLS_MASK;
        uint32_t b = PB_COLS_MASK;
        uint32_t pc = PC_COLS_MASK;
        uint32_t d = PD_COLS_MASK;
        uint32_t pin_bit = (1UL << g_cols[c].pin);
        uint32_t rst_bit = (1UL << (g_cols[c].pin + 16U));
        if (g_cols[c].port == GPIOA)      a  = (a  & ~pin_bit) | rst_bit;
        else if (g_cols[c].port == GPIOB) b  = (b  & ~pin_bit) | rst_bit;
        else if (g_cols[c].port == GPIOC) pc = (pc & ~pin_bit) | rst_bit;
        else if (g_cols[c].port == GPIOD) d  = (d  & ~pin_bit) | rst_bit;
        g_bsrr_a[c] = a;
        g_bsrr_b[c] = b;
        g_bsrr_c[c] = pc;
        g_bsrr_d[c] = d;

        uint8_t mask = 0;
        for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
            if (keymap_l0[r][c] != 0x00U) mask |= (uint8_t)(1U << r);
        }
        g_col_row_mask[c] = mask;
    }

    g_ndtr_to_col[0] = 0U;
    for (uint32_t rem = 1U; rem <= ADC_RING_LEN; rem++) {
        uint32_t done = ADC_RING_LEN - rem;
        uint32_t col  = done / ADC_DMA_LEN;
        if (col >= MATRIX_COLS) col = 0U;
        g_ndtr_to_col[rem] = (uint8_t)col;
    }
}

static inline void deselect_all_cols(void) {
    GPIOA->BSRR = PA_COLS_MASK;
    GPIOB->BSRR = PB_COLS_MASK;
    GPIOC->BSRR = PC_COLS_MASK;
    GPIOD->BSRR = PD_COLS_MASK;
}

static inline void dma2_stop_stream(uint8_t s) {
    DMA2->S[s].CR &= ~1UL;
    while (DMA2->S[s].CR & 1UL) {}
}

static void hw_scan_stop(void) {
    g_hw_running = 0;
    g_sof_locked = 0;
    TIM1->CR1    = 0;
    TIM1->DIER   = 0;
    ADC1->CR2    = (1UL << 0); /* disable HW trigger, keep ADON */
    delay_us(20);
    dma2_stop_stream(0);
    dma2_stop_stream(1);
    dma2_stop_stream(2);
    dma2_stop_stream(4);
    dma2_stop_stream(5);
    deselect_all_cols();
}

static void hw_scan_start(void) {
    /* 2 slots * (smp_cycles + 12) * 8 CPU cycles @ ADCCLK=21 MHz */
    static const uint16_t smp_adc_ticks[4] = { 240U, 432U, 640U, 1088U };
    uint8_t  smp = (g_cfg.adc_smp <= 3U) ? g_cfg.adc_smp : 1U;
    uint32_t settle_ticks;
    uint32_t period_ticks;

    if (g_cfg.settle_us == 1U && smp == 1U) {
        /* 24 kHz pipelined SAR (Slot 1 SAR overlaps next column settle) */
        settle_ticks    = 128U;
        period_ticks    = 500U;
        g_pipelined_24k = 1U;
    } else if (g_cfg.settle_us == 2U && smp == 1U) {
        /* 16 kHz non-pipelined */
        settle_ticks    = 270U;
        period_ticks    = 750U;
        g_pipelined_24k = 0U;
    } else {
        settle_ticks = (uint32_t)g_cfg.settle_us * CYCLES_US;
        if (settle_ticks < 24U) settle_ticks = 24U;
        period_ticks = settle_ticks + (uint32_t)smp_adc_ticks[smp] + 48U;
        if (period_ticks < 750U) period_ticks = 750U;
        g_pipelined_24k = 0U;
    }
    g_nom_period = (uint16_t)period_ticks;
    scanner_update_timing_cache();

    hw_scan_stop();

    /* Configure TIM1 BEFORE arming ADC1 so jumping CNT -> ARR-1 (OC3REF HIGH)
       cannot generate a spurious rising-edge ADC trigger while columns are deselected */
    TIM1->PSC   = 0;
    TIM1->RCR   = 0;
    TIM1->ARR   = period_ticks - 1U;
    TIM1->CCR1  = 1U;
    TIM1->CCR2  = 1U;
    TIM1->CCR3  = settle_ticks;
    TIM1->CCR4  = 1U;
    TIM1->CCMR1 = 0;
    TIM1->CCMR2 = (7UL << 4);  /* OC3M = PWM Mode 2: LOW while CNT < CCR3, rises HIGH at CNT == CCR3 */
    TIM1->CCER  = (1UL << 8);  /* CC3E = 1 */
    TIM1->BDTR  = (1UL << 15); /* MOE = 1 */
    TIM1->EGR   = 1UL;         /* UG: load shadow registers (CNT=0, OC3REF=LOW) */
    TIM1->CNT   = period_ticks - 1U; /* OC3REF goes HIGH now while ADC trigger is disabled */
    TIM1->SR    = 0;
    TIM1->DIER  = (1UL << 8) | (1UL << 9) | (1UL << 10) | (1UL << 12); /* UDE | CC1DE | CC2DE | CC4DE */

    /* Clear all DMA2 flags */
    DMA2->LIFCR = 0x0F7D0F7DUL;
    DMA2->HIFCR = 0x0F7D0F7DUL;

    /* Stream 0 (Ch0, ADC1): 16-bit P->M circular into g_dma_ring[14][6] */
    DMA2->S[0].PAR  = (uint32_t)&ADC_COMMON->CDR;
    DMA2->S[0].M0AR = (uint32_t)g_dma_ring;
    DMA2->S[0].NDTR = ADC_RING_LEN;
    DMA2->S[0].FCR  = 0;
    DMA2->S[0].CR   = (0UL << 25) | (3UL << 16) | (1UL << 13) | (1UL << 11) | (1UL << 10) | (1UL << 8);

    /* Streams 5, 1, 2, 4 (Ch6, TIM1 UP/CH1/CH2/CH4): 32-bit M->P circular to GPIO BSRR */
    const uint32_t bsrr_cr = (6UL << 25) | (2UL << 16) | (2UL << 13) | (2UL << 11) | (1UL << 10) | (1UL << 8) | (1UL << 6);

    DMA2->S[5].PAR  = (uint32_t)&GPIOA->BSRR;
    DMA2->S[5].M0AR = (uint32_t)g_bsrr_a;
    DMA2->S[5].NDTR = MATRIX_COLS;
    DMA2->S[5].FCR  = 0;
    DMA2->S[5].CR   = bsrr_cr;

    DMA2->S[1].PAR  = (uint32_t)&GPIOB->BSRR;
    DMA2->S[1].M0AR = (uint32_t)g_bsrr_b;
    DMA2->S[1].NDTR = MATRIX_COLS;
    DMA2->S[1].FCR  = 0;
    DMA2->S[1].CR   = bsrr_cr;

    DMA2->S[2].PAR  = (uint32_t)&GPIOC->BSRR;
    DMA2->S[2].M0AR = (uint32_t)g_bsrr_c;
    DMA2->S[2].NDTR = MATRIX_COLS;
    DMA2->S[2].FCR  = 0;
    DMA2->S[2].CR   = bsrr_cr;

    DMA2->S[4].PAR  = (uint32_t)&GPIOD->BSRR;
    DMA2->S[4].M0AR = (uint32_t)g_bsrr_d;
    DMA2->S[4].NDTR = MATRIX_COLS;
    DMA2->S[4].FCR  = 0;
    DMA2->S[4].CR   = bsrr_cr;

    /* Atomic DMA + ADC + TIM1 launch so USB IRQ cannot split stream arming and CEN */
    __asm volatile("cpsid i");
    DMA2->S[0].CR |= 1UL;
    DMA2->S[5].CR |= 1UL;
    DMA2->S[1].CR |= 1UL;
    DMA2->S[2].CR |= 1UL;
    DMA2->S[4].CR |= 1UL;

    /* Arm ADC1+2+3 for TIM1_CC3 rising-edge HW trigger (OC3REF is already HIGH -> no spurious edge) */
    ADC1->SR  = 0;
    ADC2->SR  = 0;
    ADC3->SR  = 0;
    ADC1->CR2 = (1UL << 28) | (2UL << 24) | (1UL << 0);

    g_proc_col   = 0;
    g_col_cnt    = 0;
    g_any_acc    = 0;
    g_sof_locked = (period_ticks == 500U || period_ticks == 750U) ? 1U : 0U;
    g_hw_running = 1;
    /* ARPE=1 (shadow-buffered ARR for glitch-free SOF/xHCI phase-locking) | CEN=1 */
    TIM1->CR1    = (1UL << 7) | 1UL;
    __asm volatile("cpsie i");
}

/* SOF phase-lock loop (called from OTG_HS_IRQHandler every 125 us):
   aligns Col 1..3 (W/A/S/D) right ahead of host EP1 IN token via ARPE TIM1->ARR */
void usb_on_sof_isr(void) {
    uint32_t nom = g_nom_period;
    if (!g_hw_running || (nom != 500U && nom != 750U)) {
        g_sof_locked = 0;
        return;
    }

    /* Atomic read of (TIM1->CNT, DMA2_Stream5->NDTR) guarding against wrap mid-read */
    uint32_t cnt1 = TIM1->CNT;
    uint32_t ndtr = DMA2->S[5].NDTR;
    uint32_t cnt2 = TIM1->CNT;
    if (cnt2 < cnt1) {
        ndtr = DMA2->S[5].NDTR;
        cnt1 = cnt2;
    }

    uint32_t col      = (ndtr >= MATRIX_COLS) ? (MATRIX_COLS - 1U) : (MATRIX_COLS - 1U - ndtr);
    uint32_t phase    = col * nom + cnt1;
    uint32_t scan_cyc = MATRIX_COLS * nom; /* 7000 @ 24 kHz, 10500 @ 16 kHz */
    uint32_t half_cyc = scan_cyc >> 1;

    /* Desired scan position when host EP1 IN token arrives (~8 us after Col 3 'D' finishes):
       At 24 kHz: Col 3 ADC finishes at 4*500+84=2084, CPU+FIFO done ~2400 -> want_pos=3400 (~6 us margin).
       At 16 kHz: Col 3 ADC finishes at 3*750+702=2952, CPU+FIFO done ~3400 -> want_pos=4400 (~6 us margin). */
    uint32_t want_pos = (nom == 500U) ? 3400UL : 4400UL;
    uint32_t in_off   = g_usb_in_offset_valid ? (uint32_t)g_usb_in_offset_cyc : 0UL;
    uint32_t in_mod   = in_off % scan_cyc;
    uint32_t target   = want_pos + scan_cyc - in_mod;
    if (target >= scan_cyc) target -= scan_cyc;

    int32_t err = (int32_t)phase - (int32_t)target;
    if (err > (int32_t)half_cyc)  err -= (int32_t)scan_cyc;
    if (err < -(int32_t)half_cyc) err += (int32_t)scan_cyc;
    g_sof_phase_err = (int16_t)err;

    /* P-controller; clamp keeps Slot 1 S&H inside period at 24 kHz */
    int32_t adj = (err >= 0) ? ((err + 64) >> 7) : -((-err + 64) >> 7);
    int32_t lim = (nom == 500U) ? 6 : 10;
    if (adj > lim)  adj = lim;
    if (adj < -lim) adj = -lim;

    TIM1->ARR    = (uint32_t)((int32_t)(nom - 1U) + adj);
    g_sof_locked = 1U;
}

static inline uint8_t dma_current_col(void) {
    uint32_t rem = DMA2->S[0].NDTR;
    if (rem > ADC_RING_LEN) rem = ADC_RING_LEN;
    return g_ndtr_to_col[rem];
}

static inline void wait_col_ready(uint8_t c) {
    uint8_t cur = dma_current_col();
    if (cur == c) {
        for (uint32_t t = 0; t < 200000UL; t++) {
            if (dma_current_col() != c) break;
        }
    } else {
        uint8_t ahead = (cur >= c) ? (uint8_t)(cur - c) : (uint8_t)(cur + MATRIX_COLS - c);
        if (ahead >= 12U) {
            g_dma_overruns++;
        }
    }
    __asm volatile("" ::: "memory");
}

void scanner_pause(void) {
    if (g_hw_running) hw_scan_stop();
}

void scanner_resume(void) {
    if (!g_hw_running) hw_scan_start();
}

static inline void unpack_rows_q4(const volatile uint16_t *src, uint16_t out_q4[MATRIX_ROWS]) {
    out_q4[0] = (uint16_t)(src[3] << 4);
    out_q4[1] = (uint16_t)(src[1] << 4);
    out_q4[2] = (uint16_t)((src[2] + src[5]) << 3); /* R2 (ASDF) 2x hardware oversampled */
    out_q4[3] = (uint16_t)(src[4] << 4);
    out_q4[4] = (uint16_t)(src[0] << 4);
}

/* Keymap-aware A (0x04) / D (0x07) SOCD tracking */
static uint8_t g_socd_last = 0;
static uint8_t g_prev_a = 0, g_prev_d = 0;

static inline void key_update_inv_span(key_state_t *k, const hot_key_t *h) {
    uint32_t floor_adc = (uint32_t)(h->rest_floor_q8 >> 8);
    if (floor_adc < 4U) floor_adc = REST_FLOOR_ADC;
    uint32_t eff = (k->cal_span > (floor_adc + 180U))
                 ? (uint32_t)(k->cal_span - floor_adc)
                 : 180UL;
    k->inv_span_q14 = (1023UL << 14) / eff;
}

static inline void key_update_active_th(hot_key_t *h, const key_state_t *k) {
    int32_t top_q8 = (int32_t)k->cal_top_q4 << 4;
    h->active_th_q8 = (h->flags & HK_POLARITY)
                    ? (top_q8 + (int32_t)h->rest_floor_q8)
                    : (top_q8 - (int32_t)h->rest_floor_q8);
}

void scanner_recompute_inv_spans(void) {
    for (uint8_t r = 0; r < MATRIX_ROWS; r++)
        for (uint8_t c = 0; c < MATRIX_COLS; c++)
            key_update_inv_span(&g_keys[r][c], &g_hot[c][r]);
}

void scanner_update_timing_cache(void) {
    uint32_t hz = (g_nom_period >= 400U)
                ? (SYSCLK_HZ / ((uint32_t)MATRIX_COLS * (uint32_t)g_nom_period))
                : ((g_scan_hz > 1000UL) ? g_scan_hz : 24000UL);
    g_guard_scans = (uint16_t)((g_cfg.chatter_ms * hz) / 2000UL);
    uint32_t half = (hz + 2000UL) / 4000UL;
    if (half < 2UL) half = 2UL;
    if (half > 4UL) half = 4UL;
    g_snap_half = (uint8_t)half;
}

void scanner_perf_tick_1s(void) {
    g_col_cycles_avg  = (g_col_cyc_cnt > 0UL) ? (uint16_t)(g_col_cyc_sum / g_col_cyc_cnt) : 0U;
    g_col_cycles_max  = (g_col_cyc_peak > 65535UL) ? 65535U : (uint16_t)g_col_cyc_peak;
    g_rest_max_dev_q4 = g_rest_dev_acc;
    g_col_cyc_sum     = 0;
    g_col_cyc_cnt     = 0;
    g_col_cyc_peak    = 0;
    g_rest_dev_acc    = 0;

    uint32_t sof_now = g_usb_sof_cnt;
    uint32_t sof_d   = sof_now - g_prev_sof_cnt;
    g_prev_sof_cnt   = sof_now;
    g_sof_hz         = (sof_d > 65535UL) ? 65535U : (uint16_t)sof_d;
}

__attribute__((cold)) void scanner_apply_adc_timing(void) {
    uint8_t was_running = g_hw_running;
    if (was_running) hw_scan_stop();
    uint32_t smp = g_cfg.adc_smp <= 3U ? g_cfg.adc_smp : 1U;
    uint32_t smpr2 = (smp << 0) | (smp << 3) | (smp << 6) | (smp << 9) | (smp << 21);
    ADC1->SMPR1 = 0;
    ADC2->SMPR1 = 0;
    ADC3->SMPR1 = 0;
    ADC1->SMPR2 = smpr2;
    ADC2->SMPR2 = smpr2;
    ADC3->SMPR2 = smpr2;
    if (was_running) hw_scan_start();
}

__attribute__((cold)) void scanner_init(void) {
    /* Enable TIM1, ADC1, ADC2, ADC3 and DMA2 clocks */
    RCC->APB2ENR |= (1UL << 0) | (1UL << 8) | (1UL << 9) | (1UL << 10);
    RCC->AHB1ENR |= (1UL << 22);
    (void)RCC->AHB1ENR;

    build_lookup_tables();

    /* ADCPRE=DIV4 (21 MHz), TSVREFE=1, DMA Mode 1 (16-bit CDR), DDS=1, MULTI=0x16 (Triple Simultaneous) */
    ADC_COMMON->CCR = (1UL << 23) | (1UL << 16) | (1UL << 14) | (1UL << 13) | 0x16UL;

    ADC1->CR1 = (1UL << 8); /* SCAN */
    ADC2->CR1 = (1UL << 8); /* SCAN */
    ADC3->CR1 = (1UL << 8); /* SCAN */
    scanner_apply_adc_timing();

    /* 2 conversions per ADC (L=1) -> R2 (ASDF) 2x hardware oversampled:
       Slot 0: ADC1=CH7(PA7,R4), ADC2=CH2(PA2,R1), ADC3=CH0(PA0,R2)
       Slot 1: ADC1=CH3(PA3,R0), ADC2=CH1(PA1,R3), ADC3=CH0(PA0,R2) */
    ADC1->SQR1 = (1UL << 20);
    ADC1->SQR2 = 0;
    ADC1->SQR3 = (7UL << 0) | (3UL << 5);

    ADC2->SQR1 = (1UL << 20);
    ADC2->SQR2 = 0;
    ADC2->SQR3 = (2UL << 0) | (1UL << 5);

    ADC3->SQR1 = (1UL << 20);
    ADC3->SQR2 = 0;
    ADC3->SQR3 = (0UL << 0) | (0UL << 5);

    ADC1->CR2 = (1UL << 0); /* ADON */
    ADC2->CR2 = (1UL << 0); /* ADON */
    ADC3->CR2 = (1UL << 0); /* ADON */
    delay_ms(20);

    /* Copy Hall dipole LUT to CCM */
    for (uint32_t i = 0; i < 1024U; i++) {
        g_hall_lut_ccm[i] = g_hall_lut[i];
    }

    scanner_sample_env(1U);
    scanner_reset_keymap();
    scanner_update_timing_cache();
}

static uint16_t adc1_read_internal(uint32_t ch) {
    ADC1->SQR3 = ch;
    ADC1->SR   = 0;
    ADC1->CR2 |= (1UL << 30);
    for (uint32_t t = 0; t < 50000UL; t++) {
        if (ADC1->SR & 2UL) break;
    }
    return (uint16_t)ADC1->DR;
}

static uint8_t g_env_phase = 0;

__attribute__((cold)) void scanner_sample_env(uint8_t full) {
    uint8_t was_running = g_hw_running;
    if (was_running) hw_scan_stop();

    uint32_t saved_ccr   = ADC_COMMON->CCR;
    uint32_t saved_cr1   = ADC1->CR1;
    uint32_t saved_sqr1  = ADC1->SQR1;
    uint32_t saved_sqr3  = ADC1->SQR3;
    uint32_t saved_smpr1 = ADC1->SMPR1;

    ADC_COMMON->CCR = (1UL << 23) | (1UL << 16); /* Independent + TSVREFE + 21 MHz */
    ADC1->CR1   = 0;
    ADC1->SQR1  = 0; /* 1 conversion */
    ADC1->SMPR1 = (7UL << 18) | (7UL << 21); /* CH16 & CH17 = 480 cyc (~23 us) */

    uint16_t vref_raw = 0, temp_raw = 0;
    if (full) {
        (void)adc1_read_internal(17UL);
        vref_raw = adc1_read_internal(17UL);
        (void)adc1_read_internal(16UL);
        temp_raw = adc1_read_internal(16UL);
    } else if ((g_env_phase++ & 1U) == 0U) {
        vref_raw = adc1_read_internal(17UL);
    } else {
        temp_raw = adc1_read_internal(16UL);
    }

    ADC1->SMPR1     = saved_smpr1;
    ADC1->SQR3      = saved_sqr3;
    ADC1->SQR1      = saved_sqr1;
    ADC1->CR1       = saved_cr1;
    ADC_COMMON->CCR = saved_ccr;

    if (was_running) hw_scan_start();

    if (vref_raw > 500U && vref_raw < 3500U) {
        uint16_t vref_cal = *(const uint16_t *)0x1FFF7A2AUL;
        uint32_t vdda;
        if (vref_cal > 1000U && vref_cal < 2000U) {
            vdda = (3300UL * (uint32_t)vref_cal + (vref_raw >> 1)) / (uint32_t)vref_raw;
        } else {
            vdda = (1210UL * 4095UL) / (uint32_t)vref_raw;
        }
        g_vdda_mv = (uint16_t)vdda;
        if (g_vdda_boot_mv == 0U) {
            g_vdda_boot_mv = g_vdda_mv;
        }
        int32_t vdiff = (int32_t)g_vdda_mv - (int32_t)g_vdda_boot_mv;
        g_vdda_unstable = (vdiff > 40 || vdiff < -40) ? 1U : 0U;
    }

    if (temp_raw > 100U && temp_raw < 3500U && g_vdda_mv > 1000U) {
        uint32_t vdda = g_vdda_mv;
        uint16_t ts1 = *(const uint16_t *)0x1FFF7A2CUL;
        uint16_t ts2 = *(const uint16_t *)0x1FFF7A2EUL;
        if (ts1 > 500U && ts1 < 2000U && ts2 > ts1 && ts2 < 3000U) {
            int32_t scaled = (int32_t)((uint32_t)temp_raw * vdda / 3300UL);
            g_temp_c10 = (int16_t)(300 + ((scaled - (int32_t)ts1) * 800) / (int32_t)(ts2 - ts1));
        } else {
            int32_t vsense_mv = (int32_t)((uint32_t)temp_raw * vdda / 4095UL);
            g_temp_c10 = (int16_t)(250 + (vsense_mv - 760) * 4);
        }
    }
}

__attribute__((cold)) void scanner_calibrate_top(void) {
    uint32_t acc[MATRIX_ROWS][MATRIX_COLS];
    uint16_t lo_q4[MATRIX_ROWS][MATRIX_COLS];
    uint16_t hi_q4[MATRIX_ROWS][MATRIX_COLS];
    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            acc[r][c]   = 0;
            lo_q4[r][c] = 0xFFFFU;
            hi_q4[r][c] = 0U;
        }
    }

    hw_scan_start();

    for (int w = 0; w < 32; w++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            wait_col_ready(c);
        }
    }

    /* 128-sample resting baseline + per-key raw noise-floor calibration (~5.3 ms @ 24 kHz) */
    const uint32_t N = 128U;
    for (uint32_t i = 0; i < N; i++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            wait_col_ready(c);
            uint16_t rows_q4[MATRIX_ROWS];
            unpack_rows_q4(g_dma_ring[c], rows_q4);
            for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
                uint16_t v = rows_q4[r];
                acc[r][c] += v;
                if (v < lo_q4[r][c]) lo_q4[r][c] = v;
                if (v > hi_q4[r][c]) hi_q4[r][c] = v;
            }
        }
    }

    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            uint16_t base_q4 = (uint16_t)((acc[r][c] + (N / 2U)) / N);
            uint16_t p2p_adc = (uint16_t)((hi_q4[r][c] - lo_q4[r][c]) >> 4);

            /* Per-key resting floor & snap threshold based on measured boot p2p */
            uint8_t floor_adc, snap_lsb;
            if (p2p_adc <= 11U) {
                floor_adc = 4U;
                snap_lsb  = 8U;
            } else if (p2p_adc <= 15U) {
                floor_adc = 5U;
                snap_lsb  = 9U;
            } else {
                floor_adc = 6U;
                snap_lsb  = 10U;
            }

            key_state_t *k = &g_keys[r][c];
            hot_key_t   *h = &g_hot[c][r];
            if (k->cal_span < 200U || k->cal_span > 2200U) {
                k->cal_span = DEF_CAL_SPAN;
            }
            k->prev_q4    = base_q4;
            k->cal_top_q4 = base_q4;
            k->drift_acc  = 0;
            k->travel     = 0;
            k->rt_ref     = 0;
            k->rt_active  = 0;
            k->pressed    = 0;
            k->tr_idx     = 0;
            k->up_streak  = 0;
            for (uint8_t i = 0; i < 8U; i++) k->tr_hist[i] = 0;

            h->filt_q8       = (int32_t)base_q4 << 4;
            h->rest_floor_q8 = (uint16_t)(floor_adc << 8);
            h->guard_cnt     = 0;
            h->flags         = k->polarity ? HK_POLARITY : 0U;
            h->dir_streak    = 0;
            h->snap_th_q8_hi = snap_lsb;
            key_update_active_th(h, k);

            key_update_inv_span(k, h);
        }
    }

    g_pressed_mask[0] = 0;
    g_pressed_mask[1] = 0;
    g_pressed_mask[2] = 0;
    g_fn_pressed_cnt  = 0;
    g_guard_col_mask  = 0;
    g_dma_overruns    = 0;
    g_proc_col        = dma_current_col();
    g_col_cnt         = 0;
    g_any_acc         = 0;
    g_any_pressed     = 0;
    g_matrix_dirty    = 1;
}

__attribute__((cold)) bool scanner_esc_held_on_boot(uint16_t saved_esc_top) {
    const key_state_t *esc = &g_keys[0][0];
    int32_t live_esc = (int32_t)(esc->cal_top_q4 >> 4);

    if (esc->cal_ok && saved_esc_top > 500U && saved_esc_top < 3800U) {
        int32_t d = esc->polarity ? (live_esc - (int32_t)saved_esc_top)
                                  : ((int32_t)saved_esc_top - live_esc);
        int32_t th = ((int32_t)esc->cal_span * 65) / 100;
        if (th < 300) th = 300;
        return d >= th;
    }

    /* Uncalibrated fallback: compare ESC against Row 0 neighbors (cols 1..13) */
    int32_t sum = 0;
    for (uint8_t c = 1U; c < MATRIX_COLS; c++) {
        sum += (int32_t)(g_keys[0][c].cal_top_q4 >> 4);
    }
    int32_t diff = live_esc - (sum / (int32_t)(MATRIX_COLS - 1U));
    if (diff < 0) diff = -diff;
    return diff >= 400;
}

static __attribute__((noinline)) void set_key_state(
    key_state_t *k, hot_key_t *h, uint8_t idx, uint8_t c, uint8_t new_state
) {
    if (new_state == k->pressed) return;
    if (h->guard_cnt > 0U) {
        h->flags |= HK_GUARD_BLOCK;
        return;
    }
    h->flags &= (uint8_t)~HK_GUARD_BLOCK;
    uint16_t guard_scans = g_guard_scans;
    k->pressed   = new_state;
    h->guard_cnt = guard_scans;
    if (guard_scans > 0U) g_guard_col_mask |= (uint16_t)(1U << c);

    const uint8_t *km0 = &g_keymap[0][0][0];
    if (new_state) {
        h->flags |= HK_PRESSED;
        g_pressed_mask[idx >> 5] |= (1UL << (idx & 31U));
        if (km0[idx] == KC_FN) g_fn_pressed_cnt++;
    } else {
        h->flags &= (uint8_t)~HK_PRESSED;
        g_pressed_mask[idx >> 5] &= ~(1UL << (idx & 31U));
        if (km0[idx] == KC_FN && g_fn_pressed_cnt > 0U) g_fn_pressed_cnt--;
    }
    g_matrix_dirty = 1;
}

/* Resting drift tracker: 1 key every 4 scans on col 7 (division-free) */
static __attribute__((noinline)) void scanner_drift_one_key(void) {
    uint8_t r = g_drift_r;
    uint8_t c = g_drift_c;
    if (++g_drift_c >= MATRIX_COLS) {
        g_drift_c = 0U;
        if (++g_drift_r >= MATRIX_ROWS) g_drift_r = 0U;
    }
    if ((g_col_row_mask[c] & (1U << r)) == 0U) return;

    hot_key_t *h = &g_hot[c][r];
    if (h->flags & (HK_PRESSED | HK_RT_ACTIVE)) return;

    key_state_t *k = &g_keys[r][c];
    uint16_t fq4      = (uint16_t)((h->filt_q8 + 8) >> 4);
    uint16_t top_q4   = k->cal_top_q4;
    int32_t  d_q4     = (int32_t)fq4 - (int32_t)top_q4;
    uint32_t abs_d_q4 = (d_q4 < 0) ? (uint32_t)(-d_q4) : (uint32_t)d_q4;
    if (abs_d_q4 > g_rest_dev_acc) g_rest_dev_acc = (uint16_t)abs_d_q4;

    if (g_vdda_unstable) return;

    int32_t step_q4 = (int32_t)fq4 - (int32_t)k->prev_q4;
    k->prev_q4 = fq4;
    if (step_q4 >= -24 && step_q4 <= 24 && abs_d_q4 <= 192UL) {
        k->drift_acc += d_q4;
        if (k->drift_acc >= 2048) {
            k->cal_top_q4++;
            h->active_th_q8 += 16;
            k->prev_q4       = 0xFFFFU;
            k->drift_acc     = 0;
        } else if (k->drift_acc <= -2048) {
            k->cal_top_q4--;
            h->active_th_q8 -= 16;
            k->prev_q4       = 0xFFFFU;
            k->drift_acc     = 0;
        }
    } else {
        k->drift_acc = 0;
    }
}

/* Out-of-line adaptive filter step for raw excursions > 5 LSB (4 register args) */
static __attribute__((noinline)) int32_t filter_excursion(
    hot_key_t *h, int32_t raw_q8, int32_t fq8, uint8_t stat_sh
) {
    int32_t diff_q8 = raw_q8 - fq8;
    int32_t m       = diff_q8 >> 31;
    int32_t abs_q8  = (diff_q8 ^ m) - m;

    int32_t st = h->dir_streak;
    if (diff_q8 > 0) st = (st > 0) ? (st + 1) :  1;
    else             st = (st < 0) ? (st - 1) : -1;
    __asm volatile("ssat %0, #5, %1" : "=r"(st) : "r"(st));
    h->dir_streak = (int8_t)st;

    int32_t abs_st  = (st < 0) ? -st : st;
    int32_t snap_th = (int32_t)h->snap_th_q8_hi << 8;
    if (abs_q8 >= snap_th && abs_st >= 5) {
        return raw_q8;
    }
    if ((abs_q8 >= (snap_th + 1536) && abs_st >= 3) || abs_st >= 6) {
        int32_t s = (abs_q8 + 1) >> 1;
        return fq8 + ((s ^ m) - m);
    }
    int32_t stat_half = 1L << (stat_sh - 1U);
    int32_t s = (abs_q8 + stat_half) >> stat_sh;
    return fq8 + ((s ^ m) - m);
}

/* Cold reset helper when a previously-moving key settles back below its resting floor */
static __attribute__((noinline)) void clear_key_travel(hot_key_t *h, key_state_t *k) {
    k->travel    = 0;
    k->up_streak = 0;
    for (uint8_t i = 0; i < 8U; i++) k->tr_hist[i] = 0;
    h->flags &= (uint8_t)~HK_HAS_TRAVEL;
}

static __attribute__((noinline, cold)) void key_handle_cal(
    key_state_t *k, hot_key_t *h, uint16_t fq4, uint16_t top_q4, int32_t step_q4
) {
    int32_t  d_q4 = (int32_t)fq4 - (int32_t)top_q4;
    uint32_t mag  = ((d_q4 < 0) ? (uint32_t)(-d_q4) : (uint32_t)d_q4) >> 4;
    if (mag > k->cal_span && mag < 2200UL && step_q4 >= -96 && step_q4 <= 96) {
        k->cal_span = (uint16_t)mag;
        if (mag >= CAL_OK_SPAN) {
            k->polarity = (d_q4 > 0) ? 1U : 0U;
            if (k->polarity) h->flags |= HK_POLARITY;
            else             h->flags &= (uint8_t)~HK_POLARITY;
            k->cal_ok = 1U;
            key_update_active_th(h, k);
        }
        key_update_inv_span(k, h);
    }
}

static __attribute__((noinline, cold)) void key_expand_span(
    key_state_t *k, const hot_key_t *h, uint32_t delta_int, int32_t step_q4
) {
    if (delta_int < 2200UL && step_q4 >= -32 && step_q4 <= 32) {
        k->cal_span = (uint16_t)delta_int;
        key_update_inv_span(k, h);
    }
}

static __attribute__((noinline)) uint8_t key_snap_check(
    key_state_t *k, uint16_t tr, uint16_t prev_tr, uint8_t rtr, uint32_t lifted
) {
    uint8_t  half   = g_snap_half;
    uint8_t  h_idx  = k->tr_idx;
    uint16_t tr_mid = k->tr_hist[(uint8_t)((h_idx - half) & 7U)];
    uint16_t tr_old = k->tr_hist[(uint8_t)((h_idx - (uint8_t)(half << 1)) & 7U)];
    k->tr_hist[h_idx] = tr;
    k->tr_idx         = (uint8_t)((h_idx + 1U) & 7U);
    if (tr <= prev_tr) {
        if (k->up_streak < 255U) k->up_streak++;
    } else {
        k->up_streak = 0;
    }
    if (!k->pressed || !k->rt_active) return 0U;
    uint8_t min_streak = (uint8_t)((half << 1) - 1U);
    return (rtr > 6U && lifted >= 6UL && k->up_streak >= min_streak &&
            tr_old >= (uint16_t)(tr_mid + 3U) && tr_mid >= (uint16_t)(tr + 3U)) ? 1U : 0U;
}

static __attribute__((noinline)) void key_update_non_rt(
    key_state_t *k, hot_key_t *h, uint8_t idx, uint8_t c, uint16_t tr
) {
    uint16_t act = k->act_ovr ? k->act_ovr : g_cfg.actuation;
    k->rt_active = 0;
    h->flags    &= (uint8_t)~HK_RT_ACTIVE;
    if (!k->pressed) {
        if (tr >= act) set_key_state(k, h, idx, c, 1);
    } else {
        uint16_t rel = (act > 5U) ? (uint16_t)(act - 5U) : 0U;
        if (tr < rel) set_key_state(k, h, idx, c, 0);
    }
}

/* Recompute travel/RT when fq4 changed, guard expired, cal_mode, or snap_rt (tail-called) */
static __attribute__((noinline)) uint8_t poll_row_recompute(
    hot_key_t *h, key_state_t *k, uint32_t idx_c, int32_t fq8
) {
    uint8_t fl  = h->flags;
    uint8_t idx = (uint8_t)(idx_c & 0xFFU);
    uint8_t c   = (uint8_t)(idx_c >> 8);
    if (__builtin_expect(!g_cal_mode && (fl & (HK_PRESSED | HK_RT_ACTIVE)) == 0U, 0)) {
        bool at_rest = ((fl & HK_POLARITY) == 0U)
                     ? (fq8 >= h->active_th_q8)
                     : (fq8 <= h->active_th_q8);
        if (at_rest) {
            if (fl & HK_HAS_TRAVEL) {
                clear_key_travel(h, k);
            }
            return 0U;
        }
    }

    uint16_t fq4     = (uint16_t)((fq8 + 8) >> 4);
    int32_t  step_q4 = (int32_t)fq4 - (int32_t)k->prev_q4;
    k->prev_q4 = fq4;

    uint16_t top_q4 = k->cal_top_q4;
    if (__builtin_expect(g_cal_mode != 0U, 0)) {
        key_handle_cal(k, h, fq4, top_q4, step_q4);
        fl = h->flags;
    } else if (fl & (HK_PRESSED | HK_RT_ACTIVE)) {
        k->drift_acc = 0;
    }

    uint32_t delta_q4;
    if ((fl & HK_POLARITY) == 0U) {
        delta_q4 = (fq4 < top_q4) ? (uint32_t)(top_q4 - fq4) : 0UL;
    } else {
        delta_q4 = (fq4 > top_q4) ? (uint32_t)(fq4 - top_q4) : 0UL;
    }

    uint32_t delta_int = delta_q4 >> 4;
    if (__builtin_expect(!g_cal_mode && delta_int > k->cal_span, 0)) {
        key_expand_span(k, h, delta_int, step_q4);
    }

    uint32_t floor_q4 = (uint32_t)(h->rest_floor_q8 >> 4);
    delta_q4 = (delta_q4 > floor_q4) ? (delta_q4 - floor_q4) : 0UL;
    uint32_t norm_q4 = (delta_q4 * k->inv_span_q14) >> 14;
    if (norm_q4 > (1023UL << 4)) norm_q4 = (1023UL << 4);

    uint16_t tr;
    if (__builtin_expect(g_cfg.curve_mode == 0U, 1)) {
        uint32_t li   = norm_q4 >> 4;
        uint32_t frac = norm_q4 & 15U;
        if (li >= 1023U) {
            tr = g_hall_lut_ccm[1023];
        } else {
            uint16_t y0 = g_hall_lut_ccm[li];
            uint16_t y1 = g_hall_lut_ccm[li + 1U];
            tr = (uint16_t)(y0 + (((uint32_t)(y1 - y0) * frac + 8U) >> 4));
        }
    } else {
        tr = (uint16_t)((norm_q4 * 400UL + 8192UL) >> 14);
        if (tr > 400U) tr = 400U;
    }

    uint16_t prev_tr = k->travel;
    k->travel = tr;
    if (tr != 0U) fl |= HK_HAS_TRAVEL;
    else          fl &= (uint8_t)~HK_HAS_TRAVEL;
    if (h->guard_cnt == 0U) fl &= (uint8_t)~HK_GUARD_BLOCK;
    h->flags = fl;

    uint8_t snap_up = 0;
    if (__builtin_expect(g_cfg.snap_rt != 0U, 0)) {
        uint8_t  rtr    = k->rt_r_ovr ? k->rt_r_ovr : g_cfg.rt_release;
        uint32_t lifted = (tr < k->rt_ref) ? (uint32_t)(k->rt_ref - tr) : 0UL;
        snap_up = key_snap_check(k, tr, prev_tr, rtr, lifted);
    }

    if (tr <= g_cfg.top_dz) {
        set_key_state(k, h, idx, c, 0);
        if (!k->pressed) {
            k->rt_active = 0;
            h->flags    &= (uint8_t)~HK_RT_ACTIVE;
            k->rt_ref    = tr;
        }
        return (h->flags & HK_PRESSED);
    }

    if (__builtin_expect(!g_cfg.rt_enable, 0)) {
        key_update_non_rt(k, h, idx, c, tr);
        return (h->flags & HK_PRESSED);
    }

    if (!k->rt_active) {
        uint16_t act = k->act_ovr ? k->act_ovr : g_cfg.actuation;
        if (tr >= act) {
            set_key_state(k, h, idx, c, 1);
            if (k->pressed) {
                k->rt_active = 1;
                h->flags    |= HK_RT_ACTIVE;
                k->rt_ref    = tr;
            }
        }
        return (h->flags & HK_PRESSED);
    }

    if (__builtin_expect(!g_cfg.rt_continuous && !k->pressed, 0)) {
        uint16_t act = k->act_ovr ? k->act_ovr : g_cfg.actuation;
        if (tr < act) {
            k->rt_active = 0;
            h->flags    &= (uint8_t)~HK_RT_ACTIVE;
            return (h->flags & HK_PRESSED);
        }
    }

    if (k->pressed) {
        if (tr > k->rt_ref) {
            k->rt_ref = tr;
        } else {
            uint8_t  rtr    = k->rt_r_ovr ? k->rt_r_ovr : g_cfg.rt_release;
            uint32_t lifted = (uint32_t)(k->rt_ref - tr);
            if (lifted >= rtr || snap_up) {
                set_key_state(k, h, idx, c, 0);
                if (!k->pressed) k->rt_ref = tr;
            }
        }
    } else {
        if (tr < k->rt_ref) {
            k->rt_ref = tr;
        } else {
            uint8_t rtp = k->rt_p_ovr ? k->rt_p_ovr : g_cfg.rt_press;
            if ((uint32_t)(tr - k->rt_ref) >= rtp) {
                set_key_state(k, h, idx, c, 1);
                if (k->pressed) k->rt_ref = tr;
            }
        }
    }
    return (h->flags & HK_PRESSED);
}

/* Tiny steady-value fast gate (~80 B, fits inside 1 KB ART ICache alongside scanner_poll_col) */
static __attribute__((noinline)) uint8_t poll_row_active(
    hot_key_t *h, uint8_t r, uint8_t c, int32_t fq8
) {
    uint8_t fl  = h->flags;
    uint8_t idx = (uint8_t)(r * MATRIX_COLS + c);
    key_state_t *k = &g_keys[0][0] + idx;
    uint16_t fq4 = (uint16_t)((fq8 + 8) >> 4);
    if (__builtin_expect(fq4 == k->prev_q4 &&
                         (fl & (HK_HAS_TRAVEL | HK_GUARD_BLOCK)) == HK_HAS_TRAVEL &&
                         !g_cal_mode && !g_cfg.snap_rt, 1)) {
        return (fl & HK_PRESSED);
    }
    return poll_row_recompute(h, k, (uint32_t)idx | ((uint32_t)c << 8), fq8);
}

/* General column processor for non-default ema (0/2/3), cal_mode=1, or 16 kHz mode */
static __attribute__((noinline)) uint8_t poll_col_generic(uint8_t c, uint8_t any) {
    const volatile uint16_t *src = g_dma_ring[c];
    uint32_t raw_q8_arr[MATRIX_ROWS] = {
        (uint32_t)src[3] << 8,
        (uint32_t)src[1] << 8,
        ((uint32_t)src[2] + (uint32_t)src[5]) << 7,
        (uint32_t)src[4] << 8,
        (uint32_t)src[0] << 8,
    };

    const uint8_t cal_mode  = g_cal_mode;
    uint8_t       base      = g_cfg.ema_shift;
    if (base > 3U) base = 3U;
    const uint8_t stat_sh   = (uint8_t)(base + (g_pipelined_24k ? 4U : 3U));
    const int32_t stat_half = 1L << (stat_sh - 1U);
    uint8_t       row_mask  = g_col_row_mask[c];
    hot_key_t    *h         = &g_hot[c][0];
    uint8_t       rem_guard = 0;

    #pragma GCC unroll 1
    for (uint8_t r = 0; r < MATRIX_ROWS; r++, h++) {
        if ((row_mask & (1U << r)) == 0U) continue;
        if (__builtin_expect(h->guard_cnt != 0U, 0)) {
            if (--h->guard_cnt != 0U) rem_guard = 1;
        }

        int32_t raw_q8 = (int32_t)raw_q8_arr[r];
        int32_t fq8;
        if (base != 0U) {
            fq8 = h->filt_q8;
            int32_t diff_q8 = raw_q8 - fq8;
            if (__builtin_expect((uint32_t)(diff_q8 + 1280) <= 2560U, 1)) {
                h->dir_streak = 0;
                fq8 += (diff_q8 + stat_half) >> stat_sh;
            } else {
                fq8 = filter_excursion(h, raw_q8, fq8, stat_sh);
            }
        } else {
            fq8           = raw_q8;
            h->dir_streak = 0;
        }
        h->filt_q8 = fq8;

        if (__builtin_expect((cal_mode | h->flags) != 0U || fq8 < h->active_th_q8, 0)) {
            any |= poll_row_active(h, r, c, fq8);
        }
        if (h->guard_cnt != 0U) rem_guard = 1;
    }
    if (!rem_guard) g_guard_col_mask &= (uint16_t)~(1U << c);
    return any;
}

/* Tick chatter guard timers only for column c when its bit in g_guard_col_mask is set */
static __attribute__((noinline)) void tick_col_guards(uint8_t c) {
    hot_key_t *h = &g_hot[c][0];
    uint8_t rem = 0;
    for (uint8_t r = 0; r < MATRIX_ROWS; r++, h++) {
        if (h->guard_cnt != 0U) {
            if (--h->guard_cnt != 0U) rem = 1;
        }
    }
    if (!rem) g_guard_col_mask &= (uint16_t)~(1U << c);
}

/* Unrolled 24 kHz row fast path (195 cyc/col idle; fits in 1 KB ART ICache with poll_row_active) */
#define POLL_ROW_FAST24(R, RAW_Q8_EXPR) do {                                        \
    if (row_mask & (1U << (R))) {                                                   \
        hot_key_t *h    = &col_hot[(R)];                                            \
        int32_t raw_q8  = (int32_t)(RAW_Q8_EXPR);                                   \
        int32_t fq8     = h->filt_q8;                                               \
        int32_t diff_q8 = raw_q8 - fq8;                                             \
        if (__builtin_expect((uint32_t)(diff_q8 + 1280) <= 2560U, 1)) {             \
            h->dir_streak = 0;                                                      \
            fq8 += (diff_q8 + 16) >> 5;                                             \
        } else {                                                                    \
            fq8 = filter_excursion(h, raw_q8, fq8, 5U);                             \
        }                                                                           \
        h->filt_q8 = fq8;                                                           \
        if (__builtin_expect(h->flags != 0U || fq8 < h->active_th_q8, 0)) {         \
            any |= poll_row_active(h, (R), c, fq8);                                 \
        }                                                                           \
    }                                                                               \
} while (0)

/* Process one completed DMA column; returns true every 14 columns */
__attribute__((noinline)) bool scanner_poll_col(void) {
    uint8_t c = g_proc_col;
    wait_col_ready(c);
    uint32_t t0 = DWT_CYCCNT;

    uint8_t any = g_any_acc;
    if (__builtin_expect(g_pipelined_24k && g_cfg.ema_shift == 1U && g_cal_mode == 0U, 1)) {
        if (__builtin_expect((g_guard_col_mask & (uint16_t)(1U << c)) != 0U, 0)) tick_col_guards(c);

        const volatile uint16_t *src = g_dma_ring[c];
        uint8_t    row_mask = g_col_row_mask[c];
        hot_key_t *col_hot  = &g_hot[c][0];

        POLL_ROW_FAST24(0, (uint32_t)src[3] << 8);
        POLL_ROW_FAST24(1, (uint32_t)src[1] << 8);
        POLL_ROW_FAST24(2, ((uint32_t)src[2] + (uint32_t)src[5]) << 7);
        POLL_ROW_FAST24(3, (uint32_t)src[4] << 8);
        POLL_ROW_FAST24(4, (uint32_t)src[0] << 8);
    } else {
        any = poll_col_generic(c, any);
    }

    g_any_acc  = any;
    g_proc_col = (c + 1U < MATRIX_COLS) ? (uint8_t)(c + 1U) : 0U;

    uint32_t cyc = DWT_CYCCNT - t0;
    g_col_cyc_sum += cyc;
    g_col_cyc_cnt++;
    if (cyc > g_col_cyc_peak) g_col_cyc_peak = cyc;

    uint8_t cnt = (uint8_t)(g_col_cnt + 1U);
    if (__builtin_expect(cnt == 7U, 0)) {
        if (__builtin_expect(g_cal_mode == 0U && ((++g_drift_div) & 3U) == 0U, 0)) {
            scanner_drift_one_key();
        }
    }
    if (__builtin_expect(cnt >= MATRIX_COLS, 0)) {
        g_col_cnt     = 0U;
        g_any_pressed = any;
        g_any_acc     = 0U;
        return true;
    }
    g_col_cnt = cnt;
    return false;
}

/* O(k) bitmask NKRO builder using __builtin_ctz */
void scanner_build_nkro_report(uint8_t report[16]) {
    for (int i = 0; i < 16; i++) report[i] = 0;
    if (g_cfg.sandbox || g_cal_mode) {
        g_prev_a    = 0;
        g_prev_d    = 0;
        g_socd_last = 0;
        return;
    }

    uint8_t fn_held = (g_fn_pressed_cnt != 0U) ? 1U : 0U;
    uint8_t mods = 0;
    const uint8_t *km0 = &g_keymap[0][0][0];
    const uint8_t *km1 = &g_keymap[1][0][0];

    for (uint8_t w = 0; w < 3U; w++) {
        uint32_t m = g_pressed_mask[w];
        while (m) {
            uint32_t bit = (uint32_t)__builtin_ctz(m);
            m &= (m - 1UL);
            uint8_t idx = (uint8_t)((w << 5) + bit);
            if (idx >= MATRIX_KEYS) break;

            uint8_t kc = km0[idx];
            if (fn_held && km1[idx] != 0x00U) {
                kc = km1[idx];
            }
            if (kc == 0x00U || kc == KC_FN) continue;

            if (kc >= 0xE0U && kc <= 0xE7U) {
                mods |= (uint8_t)(1U << (kc - 0xE0U));
            } else if (kc < 120U) {
                report[1 + (kc >> 3)] |= (uint8_t)(1U << (kc & 7U));
            }
        }
    }

    /* Keymap- & layer-aware A/D SOCD edge tracking + suppression */
    if (g_cfg.socd_ad) {
        uint8_t has_a = (report[1 + (0x04U >> 3)] & (1U << (0x04U & 7U))) != 0;
        uint8_t has_d = (report[1 + (0x07U >> 3)] & (1U << (0x07U & 7U))) != 0;
        if (has_a && !g_prev_a) g_socd_last = 1;
        if (has_d && !g_prev_d) g_socd_last = 2;
        if (!has_a && !has_d)   g_socd_last = 0;
        g_prev_a = has_a;
        g_prev_d = has_d;
        if (has_a && has_d) {
            if (g_socd_last == 2U) report[1 + (0x04U >> 3)] &= (uint8_t)~(1U << (0x04U & 7U));
            else if (g_socd_last == 1U) report[1 + (0x07U >> 3)] &= (uint8_t)~(1U << (0x07U & 7U));
        }
    } else {
        g_prev_a    = 0;
        g_prev_d    = 0;
        g_socd_last = 0;
    }
    report[0] = mods;
}
