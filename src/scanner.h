#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "keymap.h"

#define REST_FLOOR_ADC 5U
#define REST_FLOOR_Q4  (REST_FLOOR_ADC << 4)
#define DEF_CAL_SPAN   800U
#define CAL_OK_SPAN    420U

typedef struct {
    uint8_t  sandbox;       /* 1 = suppress ALL USB keystrokes (telemetry only), 0 = live */
    uint8_t  rt_enable;     /* 1 = Rapid Trigger enabled */
    uint16_t actuation;     /* 0.01 mm units (e.g. 150 = 1.50 mm) */
    uint8_t  rt_press;      /* 0.01 mm units (e.g. 15 = 0.15 mm) */
    uint8_t  rt_release;    /* 0.01 mm units (e.g. 15 = 0.15 mm) */
    uint8_t  rt_continuous; /* 1 = stay in RT until travel <= top_dz */
    uint8_t  socd_ad;       /* 1 = A/D last-input-priority Snap Tap */
    uint8_t  ema_shift;     /* 0 = raw, 1 = adaptive filter (default), 2..3 = heavier */
    uint8_t  top_dz;        /* 0.01 mm top deadzone (default 20 = 0.20 mm) */
    uint8_t  curve_mode;    /* 0 = Hall dipole LUT, 1 = linear */
    uint8_t  settle_us;     /* 1 = 24 kHz pipelined, 2 = 16 kHz, 3..10 = custom us */
    uint8_t  adc_smp;       /* SMPR code: 0=3cyc, 1=15cyc (default), 2=28cyc */
    uint8_t  chatter_ms;    /* Eager chatter guard in 0.5 ms units (default 4 = 2.0 ms) */
    uint8_t  snap_rt;       /* 1 = velocity-assisted Snap-Release RT */
} cfw_config_t;

typedef struct {
    uint16_t prev_q4;
    uint16_t cal_top_q4;    /* Q4 resting baseline */
    uint16_t cal_span;      /* Calibrated positive ADC travel span |cal_top - cal_bot| */
    uint16_t travel;        /* Computed travel in 0.01 mm (0..400) */
    uint32_t inv_span_q14;  /* Precomputed (1023 << 14) / (cal_span - rest_floor) */
    int32_t  drift_acc;     /* Slow resting thermal drift accumulator (Q4 units) */
    uint16_t rt_ref;        /* Rapid Trigger extremum reference (0.01 mm) */
    uint16_t act_ovr;       /* Per-key actuation override (0 = use global) */
    uint8_t  rt_p_ovr;      /* Per-key RT press override (0 = use global) */
    uint8_t  rt_r_ovr;      /* Per-key RT release override (0 = use global) */
    uint8_t  rt_active;     /* 1 = currently in RT tracking mode */
    uint8_t  pressed;       /* Logical pressed state (0/1) */
    uint8_t  cal_ok;        /* 1 = bottom-out calibrated */
    uint8_t  polarity;      /* 0 = normal (press lowers ADC), 1 = inverted (press raises ADC) */
    uint8_t  tr_idx;        /* Ring index into 8-scan travel history for Snap-Release velocity */
    uint8_t  up_streak;     /* Consecutive non-increasing travel scans (monotonic lift) */
    uint16_t tr_hist[8];    /* Last 8 travel samples (0.01 mm, ~0.50 ms window) */
} key_state_t;

extern cfw_config_t g_cfg;
extern key_state_t  g_keys[MATRIX_ROWS][MATRIX_COLS];
extern uint8_t      g_keymap[2][MATRIX_ROWS][MATRIX_COLS];
extern uint32_t     g_scan_hz;
extern uint8_t      g_cal_mode;
extern uint8_t      g_matrix_dirty;
extern uint8_t      g_any_pressed;
extern uint16_t     g_vdda_mv;
extern int16_t      g_temp_c10;

/* Performance telemetry (vendor cmd 0x0E) */
extern volatile uint8_t  g_sof_locked;
extern volatile int16_t  g_sof_phase_err;
extern uint8_t           g_pipelined_24k;
extern uint16_t          g_sof_hz;
extern uint16_t          g_nom_period;
extern uint16_t          g_col_cycles_avg;
extern uint16_t          g_col_cycles_max;
extern uint16_t          g_rest_max_dev_q4;
extern uint32_t          g_dma_overruns;

void     scanner_init(void);
void     scanner_reset_keymap(void);
void     scanner_rebuild_pressed_cache(void);
void     scanner_apply_adc_timing(void);
void     scanner_update_timing_cache(void);
void     scanner_recompute_inv_spans(void);
void     scanner_calibrate_top(void);
bool     scanner_esc_held_on_boot(uint16_t saved_esc_top);
void     scanner_sample_env(uint8_t full);
void     scanner_pause(void);
void     scanner_resume(void);
void     scanner_perf_tick_1s(void);
uint16_t scanner_get_raw_adc(uint8_t r, uint8_t c);
bool     scanner_poll_col(void);
void     scanner_build_nkro_report(uint8_t report[16]);
