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
    if (blob->magic != FLASH_CFG_MAGIC) return false;

    bool has_cal_ok;
    if (blob->version == FLASH_CFG_VER) {
        if (crc32_calc((const uint8_t *)blob, sizeof(flash_blob_t) - 4U) != blob->crc32) return false;
        has_cal_ok = true;
    } else if (blob->version == 3U) {
        /* v3 is the same layout without cal_ok, so its CRC sits right after the keymap */
        uint32_t len = sizeof(flash_blob_v3_t) - 4U;
        if (crc32_calc((const uint8_t *)blob, len) != *(const uint32_t *)(FLASH_CFG_ADDR + len)) return false;
        has_cal_ok = false;
    } else {
        return false;
    }

    /* Sandbox builds stay muted no matter what was saved */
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
            key_state_t *k = &g_keys[r][c];

            /* Rest point was just measured at boot, so only restore the travel span */
            uint16_t top = blob->cal_top[idx];
            uint16_t bot = blob->cal_bot[idx];
            if (top > 500U && top < 4000U && bot > 100U && bot + 150U < top) {
                uint16_t span = (uint16_t)(top - bot);
                if (k->cal_top > span + 100U) k->cal_bot = (uint16_t)(k->cal_top - span);
            }

            k->cal_ok   = has_cal_ok ? blob->cal_ok[idx] : 0U;
            k->act_ovr  = blob->key_act[idx];
            k->rt_p_ovr = blob->key_rt_p[idx];
            k->rt_r_ovr = blob->key_rt_r[idx];
            g_keymap[0][r][c] = blob->keymap[0][idx];
            g_keymap[1][r][c] = blob->keymap[1][idx];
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
    blob.cfg.sandbox = 0; /* never save sandbox mode */

    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            uint8_t idx = (uint8_t)(r * MATRIX_COLS + c);
            const key_state_t *k = &g_keys[r][c];
            blob.cal_top[idx]   = k->cal_top;
            blob.cal_bot[idx]   = k->cal_bot;
            blob.key_act[idx]   = k->act_ovr;
            blob.key_rt_p[idx]  = k->rt_p_ovr;
            blob.key_rt_r[idx]  = k->rt_r_ovr;
            blob.keymap[0][idx] = g_keymap[0][r][c];
            blob.keymap[1][idx] = g_keymap[1][r][c];
            blob.cal_ok[idx]    = k->cal_ok;
        }
    }
    blob.crc32 = crc32_calc((const uint8_t *)&blob, sizeof(flash_blob_t) - 4U);

    __asm volatile("cpsid i");
    flash_unlock();
    flash_wait();
    FLASH->SR = 0x000000F3UL; /* clear error flags */

    /* Erase sector 7 (PSIZE=32-bit, SER=1, STRT=1) */
    FLASH->CR = (2UL << 8) | ((uint32_t)FLASH_CFG_SECTOR << 3) | (1UL << 1);
    FLASH->CR |= (1UL << 16);
    flash_wait();
    FLASH->CR = 0;

    const uint32_t *src = (const uint32_t *)&blob;
    __IO uint32_t  *dst = (__IO uint32_t *)FLASH_CFG_ADDR;
    uint32_t words = (sizeof(flash_blob_t) + 3U) >> 2;
    FLASH->CR = (2UL << 8) | (1UL << 0); /* PSIZE=32-bit, PG=1 */
    for (uint32_t i = 0; i < words; i++) {
        dst[i] = src[i];
        flash_wait();
    }
    FLASH->CR = 0;
    flash_lock();
    __asm volatile("cpsie i");

    const flash_blob_t *verify = (const flash_blob_t *)FLASH_CFG_ADDR;
    return (verify->magic == FLASH_CFG_MAGIC && verify->crc32 == blob.crc32);
}
