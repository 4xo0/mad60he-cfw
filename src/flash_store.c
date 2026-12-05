#include "flash_store.h"
#include "stm32f405.h"

static uint32_t crc32_calc(const uint8_t *data, uint32_t len) {
    uint32_t crc = 0xFFFFFFFFUL;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc >> 1) ^ (0xEDB88320UL & (-(crc & 1UL)));
        }
    }
    return ~crc;
}

static void flash_wait(void) {
    while (FLASH->SR & (1UL << 16)) {} /* BSY */
}

static void flash_unlock(void) {
    if (FLASH->CR & (1UL << 31)) {
        FLASH->KEYR = 0x45670123UL;
        FLASH->KEYR = 0xCDEF89ABUL;
    }
}

static void flash_lock(void) {
    FLASH->CR |= (1UL << 31);
}

bool flash_store_load(void) {
    const flash_blob_t *blob = (const flash_blob_t *)FLASH_CFG_ADDR;
    if (blob->magic != FLASH_CFG_MAGIC || blob->version != FLASH_CFG_VER) {
        return false;
    }
    uint32_t calc = crc32_calc((const uint8_t *)blob, sizeof(flash_blob_t) - 4U);
    if (calc != blob->crc32) {
        return false;
    }

    /* Restore config (preserve compile-time SANDBOX_DEFAULT if building sandbox!) */
    uint8_t cur_sandbox = g_cfg.sandbox;
    g_cfg = blob->cfg;
#if SANDBOX_DEFAULT
    g_cfg.sandbox = cur_sandbox;
#else
    (void)cur_sandbox;
#endif

    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            uint8_t idx = (uint8_t)(r * MATRIX_COLS + c);
            if (blob->cal_top[idx] > 500U && blob->cal_top[idx] < 4000U &&
                blob->cal_bot[idx] > 100U && blob->cal_bot[idx] + 150U < blob->cal_top[idx]) {
                g_keys[r][c].cal_top = blob->cal_top[idx];
                g_keys[r][c].cal_bot = blob->cal_bot[idx];
            }
            g_keys[r][c].act_ovr  = blob->key_act[idx];
            g_keys[r][c].rt_p_ovr = blob->key_rt_p[idx];
            g_keys[r][c].rt_r_ovr = blob->key_rt_r[idx];
            g_keymap[0][r][c]     = blob->keymap[0][idx];
            g_keymap[1][r][c]     = blob->keymap[1][idx];
        }
    }
    return true;
}

bool flash_store_save(void) {
    flash_blob_t blob;
    uint8_t *raw = (uint8_t *)&blob;
    for (uint32_t i = 0; i < sizeof(blob); i++) raw[i] = 0;

    blob.magic   = FLASH_CFG_MAGIC;
    blob.version = FLASH_CFG_VER;
    blob.cfg     = g_cfg;
    blob.cfg.sandbox = 0; /* Never lock saved flash into sandbox mode */

    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            uint8_t idx = (uint8_t)(r * MATRIX_COLS + c);
            blob.cal_top[idx]  = g_keys[r][c].cal_top;
            blob.cal_bot[idx]  = g_keys[r][c].cal_bot;
            blob.key_act[idx]   = g_keys[r][c].act_ovr;
            blob.key_rt_p[idx]  = g_keys[r][c].rt_p_ovr;
            blob.key_rt_r[idx]  = g_keys[r][c].rt_r_ovr;
            blob.keymap[0][idx] = g_keymap[0][r][c];
            blob.keymap[1][idx] = g_keymap[1][r][c];
        }
    }
    blob.crc32 = crc32_calc((const uint8_t *)&blob, sizeof(flash_blob_t) - 4U);

    __asm volatile("cpsid i");
    flash_unlock();
    flash_wait();
    FLASH->SR = 0x000000F3UL; /* Clear error flags */

    /* Erase Sector 7 (SNB=7, PSIZE=32-bit, SER=1, STRT=1) */
    FLASH->CR = (2UL << 8) | ((uint32_t)FLASH_CFG_SECTOR << 3) | (1UL << 1);
    FLASH->CR |= (1UL << 16);
    flash_wait();
    FLASH->CR = 0;

    /* Program 32-bit words */
    const uint32_t *src = (const uint32_t *)&blob;
    __IO uint32_t  *dst = (__IO uint32_t *)FLASH_CFG_ADDR;
    uint32_t words = (sizeof(flash_blob_t) + 3U) >> 2;
    FLASH->CR = (2UL << 8) | (1UL << 0); /* PSIZE=32b, PG=1 */
    for (uint32_t i = 0; i < words; i++) {
        dst[i] = src[i];
        flash_wait();
    }
    FLASH->CR = 0;
    flash_lock();
    __asm volatile("cpsie i");

    /* Verify write */
    const flash_blob_t *verify = (const flash_blob_t *)FLASH_CFG_ADDR;
    return (verify->magic == FLASH_CFG_MAGIC && verify->crc32 == blob.crc32);
}
