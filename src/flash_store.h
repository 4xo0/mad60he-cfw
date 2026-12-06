#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "scanner.h"

#define FLASH_CFG_ADDR   0x08060000UL  /* Sector 7 (last 128 KB of 512 KB flash) */
#define FLASH_CFG_SECTOR 7U
#define FLASH_SLOT_SIZE  1024UL
#define FLASH_SLOT_COUNT 128U          /* 128 KB / 1 KB = 128 append-only saves per erase */
#define FLASH_CFG_MAGIC  0x4D363043UL  /* "M60C" */
#define FLASH_CFG_VER    6U

/* Legacy 14-byte config layout from v3 / v4 / v5 */
typedef struct {
    uint8_t  sandbox;
    uint8_t  rt_enable;
    uint16_t actuation;
    uint8_t  rt_press;
    uint8_t  rt_release;
    uint8_t  rt_continuous;
    uint8_t  socd_ad;
    uint8_t  ema_shift;
    uint8_t  top_dz;
    uint8_t  curve_mode;
    uint8_t  settle_us;
    uint8_t  adc_smp;
    uint8_t  chatter_ms;
} cfw_config_v5_t;

/* Legacy v3 / v4 / v5 layouts for seamless migration on first boot */
typedef struct {
    uint32_t        magic;
    uint32_t        version;
    cfw_config_v5_t cfg;
    uint16_t        cal_top[MATRIX_KEYS];
    uint16_t        cal_bot[MATRIX_KEYS];
    uint16_t        key_act[MATRIX_KEYS];
    uint8_t         key_rt_p[MATRIX_KEYS];
    uint8_t         key_rt_r[MATRIX_KEYS];
    uint8_t         keymap[2][MATRIX_KEYS];
    uint32_t        crc32;
} flash_blob_v3_t;

typedef struct {
    uint32_t        magic;
    uint32_t        version;
    cfw_config_v5_t cfg;
    uint16_t        cal_top[MATRIX_KEYS];
    uint16_t        cal_bot[MATRIX_KEYS];
    uint16_t        key_act[MATRIX_KEYS];
    uint8_t         key_rt_p[MATRIX_KEYS];
    uint8_t         key_rt_r[MATRIX_KEYS];
    uint8_t         keymap[2][MATRIX_KEYS];
    uint8_t         cal_ok[MATRIX_KEYS];
    uint32_t        crc32;
} flash_blob_v4_t;

typedef struct {
    uint32_t        magic;
    uint32_t        version;
    uint32_t        seq;
    cfw_config_v5_t cfg;
    uint16_t        cal_top[MATRIX_KEYS];
    uint16_t        cal_span[MATRIX_KEYS];
    uint16_t        key_act[MATRIX_KEYS];
    uint8_t         key_rt_p[MATRIX_KEYS];
    uint8_t         key_rt_r[MATRIX_KEYS];
    uint8_t         keymap[2][MATRIX_KEYS];
    uint8_t         cal_ok[MATRIX_KEYS];
    uint8_t         polarity[MATRIX_KEYS];
    uint32_t        crc32;
} flash_blob_v5_t;

typedef struct {
    uint32_t     magic;
    uint32_t     version;
    uint32_t     seq;                     /* Monotonic append-log sequence number */
    cfw_config_t cfg;
    uint16_t     cal_top[MATRIX_KEYS];
    uint16_t     cal_span[MATRIX_KEYS];   /* Positive calibrated travel span */
    uint16_t     key_act[MATRIX_KEYS];    /* 0 = use global actuation */
    uint8_t      key_rt_p[MATRIX_KEYS];   /* 0 = use global RT press */
    uint8_t      key_rt_r[MATRIX_KEYS];   /* 0 = use global RT release */
    uint8_t      keymap[2][MATRIX_KEYS];  /* base layer + fn layer */
    uint8_t      cal_ok[MATRIX_KEYS];
    uint8_t      polarity[MATRIX_KEYS];   /* 0 = normal, 1 = inverted magnet */
    uint32_t     crc32;
} flash_blob_t;

_Static_assert(sizeof(flash_blob_t) <= FLASH_SLOT_SIZE, "flash_blob_t exceeds 1 KB slot");

bool flash_store_load(void);
bool flash_store_save(void);
