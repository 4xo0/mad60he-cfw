#include "scanner.h"
#include "hall_lut.h"
#include "stm32f405.h"
#include "board.h"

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
    .ema_shift     = 1,     /* median3 + 0.5 EMA */
    .top_dz        = 20,    /* 0.20 mm top deadzone */
    .curve_mode    = 0,     /* Physical Hall dipole LUT */
    .settle_us     = 2,     /* 2 us zero-crosstalk mux settle (overlapped with CPU!) */
    .adc_smp       = 1,     /* 15 cycles @ 21 MHz */
    .chatter_ms    = 4,     /* 2.0 ms eager chatter guard (0 ms press/release lag) */
    .snap_rt       = 0,     /* Snap-Release inflection-point RT (toggleable) */
};

/* Hot scanner state placed in 64 KB zero-wait-state CCM RAM (0x10000000):
   dedicated CPU D-Bus with zero arbitration against DMA2 writing g_dma_buf in SRAM */
#define CCM_BSS __attribute__((section(".ccm_bss")))

CCM_BSS key_state_t g_keys[MATRIX_ROWS][MATRIX_COLS];
CCM_BSS uint8_t     g_keymap[2][MATRIX_ROWS][MATRIX_COLS];
CCM_BSS static uint16_t g_hall_lut_ccm[1024];

uint32_t    g_scan_hz = 12000;
uint8_t     g_cal_mode = 0;
uint8_t     g_matrix_dirty = 1;
uint8_t     g_any_pressed = 0;
uint16_t    g_vdda_mv = 3300;
int16_t     g_temp_c10 = 250;

static uint16_t g_guard_scans = 24;
static uint8_t  g_snap_half   = 3; /* half-window in scans (~0.25 ms -> full ~0.50 ms) */

static uint16_t g_vdda_boot_mv = 0;
static uint8_t  g_vdda_unstable = 0;

void scanner_reset_keymap(void) {
    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            g_keymap[0][r][c] = keymap_l0[r][c];
            g_keymap[1][r][c] = keymap_l1[r][c];
        }
    }
    g_matrix_dirty = 1;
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

/* Triple Regular Simultaneous ADC DMA ring buffer (14 cols x 4 slots x 3 ADCs = 168 halfwords):
     Slot 0: [0]=R4_a(PA7), [1]=R1_a(PA2), [2]=R2_a(PA0)
     Slot 1: [3]=R0_a(PA3), [4]=R3_a(PA1), [5]=R2_b(PA0)
     Slot 2: [6]=R4_b(PA7), [7]=R1_b(PA2), [8]=R2_c(PA0)
     Slot 3: [9]=R0_b(PA3), [10]=R3_b(PA1), [11]=R2_d(PA0)
   Driven 100% autonomously in hardware by TIM1 + 5 DMA2 streams:
     - DMA2_Stream5 (TIM1_UP)  -> GPIOA->BSRR
     - DMA2_Stream1 (TIM1_CH1) -> GPIOB->BSRR
     - DMA2_Stream2 (TIM1_CH2) -> GPIOC->BSRR
     - DMA2_Stream4 (TIM1_CH4) -> GPIOD->BSRR
     - TIM1_CC3 (PWM2 rising edge @ settle_us) -> ADC1+2+3 HW trigger
     - DMA2_Stream0 (ADC1)     -> g_dma_ring[14][12] circular! */
#define ADC_DMA_LEN   12U
#define ADC_RING_LEN  (MATRIX_COLS * ADC_DMA_LEN)
static volatile uint16_t g_dma_ring[MATRIX_COLS][ADC_DMA_LEN];

static uint32_t g_bsrr_a[MATRIX_COLS];
static uint32_t g_bsrr_b[MATRIX_COLS];
static uint32_t g_bsrr_c[MATRIX_COLS];
static uint32_t g_bsrr_d[MATRIX_COLS];
static uint8_t  g_hw_running = 0;
static uint8_t  g_proc_col   = 0;
static uint8_t  g_drift_div  = 0;
static uint8_t  g_col_cnt    = 0;
static uint8_t  g_any_acc    = 0;
static uint8_t  g_do_drift   = 0;

#define PA_COLS_MASK ((1UL<<8)|(1UL<<9)|(1UL<<10)|(1UL<<11)|(1UL<<12)|(1UL<<15))
#define PB_COLS_MASK ((1UL<<3)|(1UL<<4)|(1UL<<5)|(1UL<<6))
#define PC_COLS_MASK ((1UL<<10)|(1UL<<11)|(1UL<<12))
#define PD_COLS_MASK (1UL<<2)

static void build_bsrr_tables(void) {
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
    TIM1->CR1  = 0;
    TIM1->DIER = 0;
    ADC1->CR2  = (1UL << 0); /* disable HW trigger, keep ADON */
    delay_us(20);
    dma2_stop_stream(0);
    dma2_stop_stream(1);
    dma2_stop_stream(2);
    dma2_stop_stream(4);
    dma2_stop_stream(5);
    deselect_all_cols();
    g_hw_running = 0;
}

static void hw_scan_start(void) {
    static const uint16_t smp_adc_ticks[4] = { 480U, 864U, 1280U, 2176U }; /* 4 slots * (smp+12) * 8 */
    uint8_t  smp          = (g_cfg.adc_smp <= 3U) ? g_cfg.adc_smp : 1U;
    uint32_t settle_ticks = (uint32_t)g_cfg.settle_us * CYCLES_US;
    if (settle_ticks < 24U) settle_ticks = 24U; /* safely after CCR1/2/4 = 1 */
    uint32_t period_ticks = settle_ticks + (uint32_t)smp_adc_ticks[smp] + 80U;
    if (period_ticks < 750U) period_ticks = 750U; /* 16.000 kHz cap so CPU always keeps up */

    hw_scan_stop();

    /* Clear all DMA2 flags */
    DMA2->LIFCR = 0x0F7D0F7DUL;
    DMA2->HIFCR = 0x0F7D0F7DUL;

    /* Stream 0 (Ch0, ADC1): 16-bit P->M circular into g_dma_ring[14][12] */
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

    /* Enable all 5 DMA2 streams */
    DMA2->S[0].CR |= 1UL;
    DMA2->S[5].CR |= 1UL;
    DMA2->S[1].CR |= 1UL;
    DMA2->S[2].CR |= 1UL;
    DMA2->S[4].CR |= 1UL;

    /* Arm ADC1+2+3 for TIM1_CC3 rising-edge hardware trigger (EXTEN=01, EXTSEL=2) */
    ADC1->SR = 0;
    ADC2->SR = 0;
    ADC3->SR = 0;
    ADC1->CR2 = (1UL << 28) | (2UL << 24) | (1UL << 0);

    /* Configure TIM1 @ 168 MHz:
       CNT=0 (UP) -> GPIOA, CNT=1 (CC1/2/4) -> GPIOB/C/D, CNT=settle_ticks (CC3 PWM2 rise) -> ADC1 */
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
    TIM1->EGR   = 1UL;         /* UG: load shadow registers */
    TIM1->CNT   = period_ticks - 1U; /* First tick wraps ARR->0 so UP fires Col 0 first! */
    TIM1->SR    = 0;
    TIM1->DIER  = (1UL << 8) | (1UL << 9) | (1UL << 10) | (1UL << 12); /* UDE | CC1DE | CC2DE | CC4DE */

    g_proc_col   = 0;
    g_col_cnt    = 0;
    g_any_acc    = 0;
    g_hw_running = 1;
    TIM1->CR1    = 1UL; /* CEN = 1 */
}

static inline uint8_t dma_current_col(void) {
    uint32_t rem = DMA2->S[0].NDTR;
    uint32_t done = (rem >= ADC_RING_LEN) ? 0UL : (ADC_RING_LEN - rem);
    return (uint8_t)(done / ADC_DMA_LEN);
}

static inline void wait_col_ready(uint8_t c) {
    uint32_t hi = ADC_RING_LEN - (uint32_t)c * ADC_DMA_LEN;
    uint32_t lo = hi - ADC_DMA_LEN;
    for (uint32_t t = 0; t < 200000UL; t++) {
        uint32_t rem = DMA2->S[0].NDTR;
        if (!(rem > lo && rem <= hi)) break;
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
    out_q4[0] = (uint16_t)((src[3] + src[9]) << 3);
    out_q4[1] = (uint16_t)((src[1] + src[7]) << 3);
    out_q4[2] = (uint16_t)((src[2] + src[5] + src[8] + src[11]) << 2);
    out_q4[3] = (uint16_t)((src[4] + src[10]) << 3);
    out_q4[4] = (uint16_t)((src[0] + src[6]) << 3);
}

/* Keymap-aware A (0x04) / D (0x07) SOCD tracking */
static uint8_t g_socd_last = 0;
static uint8_t g_prev_a = 0, g_prev_d = 0;

static inline uint16_t median3(uint16_t a, uint16_t b, uint16_t c) {
    if (a > b) { uint16_t t = a; a = b; b = t; }
    if (b > c) { b = c; }
    return (a > b) ? a : b;
}

static inline void key_update_inv_span(key_state_t *k) {
    uint32_t eff = (k->cal_span > (REST_FLOOR_ADC + 180U))
                 ? (uint32_t)(k->cal_span - REST_FLOOR_ADC)
                 : 180UL;
    k->inv_span_q14 = (1023UL << 14) / eff;
}

void scanner_recompute_inv_spans(void) {
    for (uint8_t r = 0; r < MATRIX_ROWS; r++)
        for (uint8_t c = 0; c < MATRIX_COLS; c++)
            key_update_inv_span(&g_keys[r][c]);
}

void scanner_update_timing_cache(void) {
    uint32_t hz = (g_scan_hz > 1000UL) ? g_scan_hz : 12000UL;
    g_guard_scans = (uint16_t)((g_cfg.chatter_ms * hz) / 2000UL); /* 0.5 ms units */
    /* Keep Snap-Release velocity window ~0.50 ms regardless of scan rate (half = 2..4 scans) */
    uint32_t half = (hz + 2000UL) / 4000UL;
    if (half < 2UL) half = 2UL;
    if (half > 4UL) half = 4UL;
    g_snap_half = (uint8_t)half;
}

void scanner_apply_adc_timing(void) {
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

void scanner_init(void) {
    /* Enable TIM1, ADC1, ADC2, ADC3 and DMA2 clocks */
    RCC->APB2ENR |= (1UL << 0) | (1UL << 8) | (1UL << 9) | (1UL << 10);
    RCC->AHB1ENR |= (1UL << 22);
    (void)RCC->AHB1ENR;

    build_bsrr_tables();

    /* ADCPRE=DIV4 (21 MHz), TSVREFE=1 (keep internal VREFINT/Temp warm),
       DMA Mode 1 (16-bit CDR), DDS=1, MULTI=0x16 (Triple Regular Simultaneous) */
    ADC_COMMON->CCR = (1UL << 23) | (1UL << 16) | (1UL << 14) | (1UL << 13) | 0x16UL;

    ADC1->CR1 = (1UL << 8); /* SCAN */
    ADC2->CR1 = (1UL << 8); /* SCAN */
    ADC3->CR1 = (1UL << 8); /* SCAN */
    scanner_apply_adc_timing();

    /* 4 conversions per ADC (L=3) -> 2x oversample R0/R1/R3/R4, 4x oversample R2 (ASDF):
       Slot 0 & 2: ADC1=CH7(PA7,R4), ADC2=CH2(PA2,R1), ADC3=CH0(PA0,R2)
       Slot 1 & 3: ADC1=CH3(PA3,R0), ADC2=CH1(PA1,R3), ADC3=CH0(PA0,R2) */
    ADC1->SQR1 = (3UL << 20);
    ADC1->SQR2 = 0;
    ADC1->SQR3 = (7UL << 0) | (3UL << 5) | (7UL << 10) | (3UL << 15);

    ADC2->SQR1 = (3UL << 20);
    ADC2->SQR2 = 0;
    ADC2->SQR3 = (2UL << 0) | (1UL << 5) | (2UL << 10) | (1UL << 15);

    ADC3->SQR1 = (3UL << 20);
    ADC3->SQR2 = 0;
    ADC3->SQR3 = (0UL << 0) | (0UL << 5) | (0UL << 10) | (0UL << 15);

    ADC1->CR2 = (1UL << 0); /* ADON */
    ADC2->CR2 = (1UL << 0); /* ADON */
    ADC3->CR2 = (1UL << 0); /* ADON */
    delay_ms(20);

    /* Copy Hall dipole LUT into zero-wait-state CCM RAM */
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

/* Sample internal VREFINT (CH17) & die temperature (CH16) on ADC1.
   full=1 (boot): samples both. full=0 (idle 1 Hz): alternates 1 single read (~23 us, 0 us during gameplay). */
static uint8_t g_env_phase = 0;

void scanner_sample_env(uint8_t full) {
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

void scanner_calibrate_top(void) {
    uint32_t acc[MATRIX_ROWS][MATRIX_COLS];
    for (uint8_t r = 0; r < MATRIX_ROWS; r++)
        for (uint8_t c = 0; c < MATRIX_COLS; c++)
            acc[r][c] = 0;

    /* Calibrate using the exact autonomous TIM1 + 5x DMA2 hardware scanner! */
    hw_scan_start();

    for (int w = 0; w < 16; w++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            wait_col_ready(c);
        }
    }

    const uint32_t N = 64;
    for (uint32_t i = 0; i < N; i++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            wait_col_ready(c);
            uint16_t rows_q4[MATRIX_ROWS];
            unpack_rows_q4(g_dma_ring[c], rows_q4);
            for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
                acc[r][c] += rows_q4[r];
            }
        }
    }
    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            uint16_t base_q4 = (uint16_t)((acc[r][c] + (N / 2U)) / N);
            uint16_t base    = (uint16_t)((base_q4 + 8U) >> 4);
            key_state_t *k = &g_keys[r][c];
            if (k->cal_span < 200U || k->cal_span > 2200U) {
                k->cal_span = DEF_CAL_SPAN;
            }
            k->raw_adc    = base;
            k->prev_q4    = base_q4;
            k->m0         = base_q4;
            k->m1         = base_q4;
            k->filt_q4    = base_q4;
            k->cal_top_q4 = base_q4;
            k->drift_acc  = 0;
            k->guard_cnt  = 0;
            k->travel     = 0;
            k->rt_ref     = 0;
            k->rt_active  = 0;
            k->pressed    = 0;
            k->tr_idx     = 0;
            k->up_streak  = 0;
            k->dn_streak  = 0;
            for (uint8_t h = 0; h < 8U; h++) k->tr_hist[h] = 0;
            key_update_inv_span(k);
        }
    }
    g_proc_col     = dma_current_col();
    g_col_cnt      = 0;
    g_any_acc      = 0;
    g_any_pressed  = 0;
    g_matrix_dirty = 1;
}

static inline void set_key_state(key_state_t *k, uint8_t new_state, uint16_t guard_scans) {
    if (new_state == k->pressed) return;
    if (k->guard_cnt > 0U) return;
    k->pressed   = new_state;
    k->guard_cnt = guard_scans;
    g_matrix_dirty = 1;
}

static __attribute__((noinline)) void update_key(key_state_t *k, uint16_t raw_q4, uint16_t guard_scans, uint8_t do_drift) {
    if (k->guard_cnt > 0U) k->guard_cnt--;

    /* 1. 3-sample median filter in Q4 (preserves hardware-oversampled sub-LSB bits) */
    uint16_t med_q4 = median3(raw_q4, k->m0, k->m1);
    k->m1 = k->m0;
    k->m0 = raw_q4;

    /* 2. Lightweight Q4 EMA (stays in Q4 all the way into travel LUT!) */
    uint16_t fq4;
    uint8_t sh = g_cfg.ema_shift;
    if (sh == 0U) {
        fq4 = med_q4;
        k->filt_q4 = med_q4;
    } else {
        if (sh > 3U) sh = 3U;
        int32_t diff = (int32_t)med_q4 - (int32_t)k->filt_q4;
        fq4 = (uint16_t)((int32_t)k->filt_q4 + (diff >> sh));
        k->filt_q4 = fq4;
    }
    int32_t step_q4 = (int32_t)fq4 - (int32_t)k->prev_q4;
    k->prev_q4 = fq4;
    k->raw_adc = (uint16_t)((fq4 + 8U) >> 4);

    /* 3. Fast path for resting unpressed key (95%+ of all key updates) */
    if (!g_cal_mode && !k->pressed && !k->rt_active) {
        int32_t d_q4 = (int32_t)fq4 - (int32_t)k->cal_top_q4;
        uint32_t delta_q4 = (k->polarity == 0U)
                          ? ((d_q4 < 0) ? (uint32_t)(-d_q4) : 0UL)
                          : ((d_q4 > 0) ? (uint32_t)d_q4    : 0UL);
        if (do_drift) {
            if (step_q4 >= -32 && step_q4 <= 32 && d_q4 >= -640 && d_q4 <= 640) {
                k->drift_acc += d_q4;
                if (k->drift_acc >= 512) {
                    k->cal_top_q4++;
                    k->drift_acc = 0;
                } else if (k->drift_acc <= -512) {
                    k->cal_top_q4--;
                    k->drift_acc = 0;
                }
            } else {
                k->drift_acc = 0;
            }
        }
        if (delta_q4 <= REST_FLOOR_Q4) {
            if (k->travel != 0U) {
                k->travel    = 0;
                k->up_streak = 0;
                k->dn_streak = 0;
                for (uint8_t h = 0; h < 8U; h++) k->tr_hist[h] = 0;
            }
            return;
        }
    }

    /* 4. Dual-polarity calibration */
    if (g_cal_mode) {
        int32_t d_q4 = (int32_t)fq4 - (int32_t)k->cal_top_q4;
        uint32_t mag = ((d_q4 < 0) ? (uint32_t)(-d_q4) : (uint32_t)d_q4) >> 4;
        if (mag > k->cal_span && mag < 2200UL && step_q4 >= -96 && step_q4 <= 96) {
            k->cal_span = (uint16_t)mag;
            if (mag >= CAL_OK_SPAN) {
                k->polarity = (d_q4 > 0) ? 1U : 0U;
                k->cal_ok   = 1U;
            }
            key_update_inv_span(k);
        }
    } else if (k->pressed || k->rt_active) {
        k->drift_acc = 0;
    }

    /* 5. Full Q4 polarity-aware travel mapping + linear LUT interpolation */
    uint32_t delta_q4;
    if (k->polarity == 0U) {
        delta_q4 = (fq4 < k->cal_top_q4) ? (uint32_t)(k->cal_top_q4 - fq4) : 0UL;
    } else {
        delta_q4 = (fq4 > k->cal_top_q4) ? (uint32_t)(fq4 - k->cal_top_q4) : 0UL;
    }

    /* Gently auto-expand span only if key is steadily held deeper than current span */
    uint32_t delta_int = delta_q4 >> 4;
    if (!g_cal_mode && delta_int > k->cal_span && delta_int < 2200UL && step_q4 >= -32 && step_q4 <= 32) {
        k->cal_span = (uint16_t)delta_int;
        key_update_inv_span(k);
    }

    if (delta_q4 <= REST_FLOOR_Q4) {
        delta_q4 = 0UL;
    } else {
        delta_q4 -= REST_FLOOR_Q4;
    }
    uint32_t norm_q4 = (delta_q4 * k->inv_span_q14) >> 14;
    if (norm_q4 > (1023UL << 4)) norm_q4 = (1023UL << 4);

    uint16_t tr;
    if (g_cfg.curve_mode == 0U) {
        uint32_t idx  = norm_q4 >> 4;
        uint32_t frac = norm_q4 & 15U;
        if (idx >= 1023U) {
            tr = g_hall_lut_ccm[1023];
        } else {
            uint16_t y0 = g_hall_lut_ccm[idx];
            uint16_t y1 = g_hall_lut_ccm[idx + 1U];
            tr = (uint16_t)(y0 + (((uint32_t)(y1 - y0) * frac + 8U) >> 4));
        }
    } else {
        tr = (uint16_t)((norm_q4 * 400UL + 8192UL) >> 14);
        if (tr > 400U) tr = 400U;
    }
    uint16_t prev_tr = k->travel;
    k->travel = tr;

    /* Scan-rate-independent ~0.50 ms two-half-window velocity & monotonicity tracking */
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
    if (tr >= prev_tr) {
        if (k->dn_streak < 255U) k->dn_streak++;
    } else {
        k->dn_streak = 0;
    }

    /* 5. Top deadzone */
    if (tr <= g_cfg.top_dz) {
        set_key_state(k, 0, guard_scans);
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
            if (tr >= act) set_key_state(k, 1, guard_scans);
        } else {
            uint16_t rel = (act > 5U) ? (uint16_t)(act - 5U) : 0U;
            if (tr < rel) set_key_state(k, 0, guard_scans);
        }
        return;
    }

    /* 6. Rapid Trigger state machine */
    if (!k->rt_active) {
        if (tr >= act) {
            set_key_state(k, 1, guard_scans);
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

    /* Inflection-Point Rapid Trigger ("Snap-Release" / "Snap-Press", toggleable via g_cfg.snap_rt):
       Requires BOTH halves of the ~0.50 ms window to move >= 0.02 mm (>= 0.04 mm total,
       2x above measured 0.02 mm flex/rebound) with zero direction reversal. */
    uint8_t min_streak = (uint8_t)((half << 1) - 1U);
    if (k->pressed) {
        if (tr > k->rt_ref) {
            k->rt_ref = tr;
        } else {
            uint32_t lifted = (uint32_t)(k->rt_ref - tr);
            uint8_t  snap_up = (g_cfg.snap_rt && rtr > 5U && lifted >= 4UL && k->up_streak >= min_streak &&
                                tr_old >= (uint16_t)(tr_mid + 2U) && tr_mid >= (uint16_t)(tr + 2U));
            if (lifted >= rtr || snap_up) {
                set_key_state(k, 0, guard_scans);
                if (!k->pressed) k->rt_ref = tr;
            }
        }
    } else {
        if (tr < k->rt_ref) {
            k->rt_ref = tr;
        } else {
            uint32_t pushed = (uint32_t)(tr - k->rt_ref);
            uint8_t  snap_dn = (g_cfg.snap_rt && rtp > 5U && pushed >= 4UL && k->dn_streak >= min_streak &&
                                tr >= (uint16_t)(tr_mid + 2U) && tr_mid >= (uint16_t)(tr_old + 2U));
            if (pushed >= rtp || snap_dn) {
                set_key_state(k, 1, guard_scans);
                if (k->pressed) k->rt_ref = tr;
            }
        }
    }
}

/* 100% hardware-autonomous per-column scan consumer:
   Processes ONE completed column and returns immediately so main() can flush
   USB EP1 IN within ~2 us (shaving 30-75 us off early columns like Z/X/A/S/D).
   Returns true once every 14 columns (one full matrix scan completed). */
bool scanner_poll_col(void) {
    if (g_col_cnt == 0U) {
        g_do_drift = (((++g_drift_div & 7U) == 0U) && !g_vdda_unstable) ? 1U : 0U;
        g_any_acc  = 0U;
    }

    uint8_t c = g_proc_col;
    wait_col_ready(c);
    uint16_t rows_q4[MATRIX_ROWS];
    unpack_rows_q4(g_dma_ring[c], rows_q4);

    uint16_t guard_scans = g_guard_scans;
    uint8_t  do_drift    = g_do_drift;
    uint8_t  any         = g_any_acc;
    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        if (keymap_l0[r][c] == 0x00U) continue;
        key_state_t *k = &g_keys[r][c];
        update_key(k, rows_q4[r], guard_scans, do_drift);
        any |= k->pressed;
    }
    g_any_acc  = any;
    g_proc_col = (c + 1U < MATRIX_COLS) ? (uint8_t)(c + 1U) : 0U;

    if (++g_col_cnt >= MATRIX_COLS) {
        g_col_cnt     = 0U;
        g_any_pressed = any;
        return true;
    }
    return false;
}

void scanner_build_nkro_report(uint8_t report[16]) {
    for (int i = 0; i < 16; i++) report[i] = 0;
    if (g_cfg.sandbox || g_cal_mode) return;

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

    /* Keymap- & layer-aware A/D SOCD edge tracking + suppression (0 cycles when idle) */
    if (g_cfg.socd_ad) {
        uint8_t has_a = (report[1 + (0x04U >> 3)] & (1U << (0x04U & 7U))) != 0;
        uint8_t has_d = (report[1 + (0x07U >> 3)] & (1U << (0x07U & 7U))) != 0;
        if (has_a && !g_prev_a) g_socd_last = 1;
        if (has_d && !g_prev_d) g_socd_last = 2;
        g_prev_a = has_a;
        g_prev_d = has_d;
        if (has_a && has_d) {
            if (g_socd_last == 2U) report[1 + (0x04U >> 3)] &= (uint8_t)~(1U << (0x04U & 7U));
            else if (g_socd_last == 1U) report[1 + (0x07U >> 3)] &= (uint8_t)~(1U << (0x07U & 7U));
        }
    } else {
        g_prev_a = 0;
        g_prev_d = 0;
    }
    report[0] = mods;
}
