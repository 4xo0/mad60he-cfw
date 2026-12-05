#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "scanner.h"

#define FLASH_CFG_ADDR   0x08060000UL  /* Sector 7 (last 128 KB of 512 KB flash) */
#define FLASH_CFG_SECTOR 7U
#define FLASH_CFG_MAGIC  0x4D363043UL  /* "M60C" */
#define FLASH_CFG_VER    3U

typedef struct {
    uint32_t     magic;
    uint32_t     version;
    cfw_config_t cfg;
    uint16_t     cal_top[MATRIX_KEYS];
    uint16_t     cal_bot[MATRIX_KEYS];
    uint16_t     key_act[MATRIX_KEYS];    /* 0 = use global g_cfg.actuation */
    uint8_t      key_rt_p[MATRIX_KEYS];   /* 0 = use global g_cfg.rt_press */
    uint8_t      key_rt_r[MATRIX_KEYS];   /* 0 = use global g_cfg.rt_release */
    uint8_t      keymap[2][MATRIX_KEYS];  /* Layer 0 + Layer 1 (FN) HID keycodes */
    uint32_t     crc32;
} flash_blob_t;

bool flash_store_load(void);
bool flash_store_save(void);
