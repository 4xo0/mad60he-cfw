#include "flash_store.h"
#include "stm32f405.h"

static uint32_t g_last_seq = 0;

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

static void flash_flush_dcache(void) {
    FLASH->ACR &= ~(1UL << 10); /* DCEN = 0 */
    FLASH->ACR |=  (1UL << 12); /* DCRST = 1 */
    FLASH->ACR &= ~(1UL << 12); /* DCRST = 0 */
    FLASH->ACR |=  (1UL << 10); /* DCEN = 1 */
    __asm volatile("dsb\n isb");
}

static bool slot_is_erased(uint32_t addr) {
    const uint32_t *p = (const uint32_t *)addr;
    uint32_t words = (sizeof(flash_blob_t) + 3U) >> 2;
    for (uint32_t i = 0; i < words; i++) {
        if (p[i] != 0xFFFFFFFFUL) return false;
    }
    return true;
}

static void apply_cfg(const cfw_config_t *src) {
    uint8_t cur_sandbox = g_cfg.sandbox;
    g_cfg = *src;
#if SANDBOX_DEFAULT
    g_cfg.sandbox = cur_sandbox;
#else
    (void)cur_sandbox;
#endif
}

bool flash_store_load(void) {
    flash_flush_dcache();

    /* 1. Scan all 128 append-log slots for the newest valid v5 record */
    const flash_blob_t *best = 0;
    for (uint32_t s = 0; s < FLASH_SLOT_COUNT; s++) {
        const flash_blob_t *b = (const flash_blob_t *)(FLASH_CFG_ADDR + s * FLASH_SLOT_SIZE);
        if (b->magic != FLASH_CFG_MAGIC || b->version != FLASH_CFG_VER) continue;
        if (crc32_calc((const uint8_t *)b, sizeof(flash_blob_t) - 4U) != b->crc32) continue;
        if (!best || b->seq >= best->seq) best = b;
    }

    if (best) {
        g_last_seq = best->seq;
        apply_cfg(&best->cfg);
        for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
            for (uint8_t c = 0; c < MATRIX_COLS; c++) {
                uint8_t idx = (uint8_t)(r * MATRIX_COLS + c);
                key_state_t *k = &g_keys[r][c];
                if (best->cal_span[idx] >= 200U && best->cal_span[idx] <= 2200U) {
                    k->cal_span = best->cal_span[idx];
                }
                k->cal_ok   = best->cal_ok[idx] ? 1U : 0U;
                k->polarity = best->polarity[idx] ? 1U : 0U;
                k->act_ovr  = best->key_act[idx];
                k->rt_p_ovr = best->key_rt_p[idx];
                k->rt_r_ovr = best->key_rt_r[idx];
                g_keymap[0][r][c] = best->keymap[0][idx];
                g_keymap[1][r][c] = best->keymap[1][idx];
            }
        }
        return true;
    }

    /* 2. Fallback migration from legacy v4 / v3 record at slot 0 */
    const flash_blob_v4_t *v4 = (const flash_blob_v4_t *)FLASH_CFG_ADDR;
    if (v4->magic != FLASH_CFG_MAGIC) return false;
    bool has_cal_ok = false;
    if (v4->version == 4U) {
        if (crc32_calc((const uint8_t *)v4, sizeof(flash_blob_v4_t) - 4U) != v4->crc32) return false;
        has_cal_ok = true;
    } else if (v4->version == 3U) {
        uint32_t len = sizeof(flash_blob_v3_t) - 4U;
        if (crc32_calc((const uint8_t *)v4, len) != *(const uint32_t *)(FLASH_CFG_ADDR + len)) return false;
    } else {
        return false;
    }

    g_last_seq = 0;
    apply_cfg(&v4->cfg);
    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            uint8_t idx = (uint8_t)(r * MATRIX_COLS + c);
            key_state_t *k = &g_keys[r][c];
            uint16_t top = v4->cal_top[idx], bot = v4->cal_bot[idx];
            if (top > 500U && top < 4000U && bot > 100U && bot + 150U < top) {
                k->cal_span = (uint16_t)(top - bot);
            }
            k->cal_ok   = has_cal_ok ? (v4->cal_ok[idx] ? 1U : 0U) : 0U;
            k->polarity = 0U;
            k->act_ovr  = v4->key_act[idx];
            k->rt_p_ovr = v4->key_rt_p[idx];
            k->rt_r_ovr = v4->key_rt_r[idx];
            g_keymap[0][r][c] = v4->keymap[0][idx];
            g_keymap[1][r][c] = v4->keymap[1][idx];
        }
    }
    return true;
}

bool flash_store_save(void) {
    flash_blob_t blob;
    uint8_t *raw = (uint8_t *)&blob;
    for (uint32_t i = 0; i < sizeof(blob); i++) raw[i] = 0;

    blob.magic       = FLASH_CFG_MAGIC;
    blob.version     = FLASH_CFG_VER;
    blob.seq         = ++g_last_seq;
    blob.cfg         = g_cfg;
    blob.cfg.sandbox = 0; /* never save sandbox mode */

    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            uint8_t idx = (uint8_t)(r * MATRIX_COLS + c);
            const key_state_t *k = &g_keys[r][c];
            blob.cal_top[idx]   = k->cal_top;
            blob.cal_span[idx]  = k->cal_span;
            blob.key_act[idx]   = k->act_ovr;
            blob.key_rt_p[idx]  = k->rt_p_ovr;
            blob.key_rt_r[idx]  = k->rt_r_ovr;
            blob.keymap[0][idx] = g_keymap[0][r][c];
            blob.keymap[1][idx] = g_keymap[1][r][c];
            blob.cal_ok[idx]    = k->cal_ok;
            blob.polarity[idx]  = k->polarity;
        }
    }
    blob.crc32 = crc32_calc((const uint8_t *)&blob, sizeof(flash_blob_t) - 4U);

    /* Find next erased 1 KB slot (avoids 128 KB sector erase ~99% of the time -> <2 ms save!) */
    uint32_t target_addr = 0;
    for (uint32_t s = 0; s < FLASH_SLOT_COUNT; s++) {
        uint32_t addr = FLASH_CFG_ADDR + s * FLASH_SLOT_SIZE;
        if (slot_is_erased(addr)) {
            target_addr = addr;
            break;
        }
    }

    __asm volatile("cpsid i");
    flash_unlock();
    flash_wait();
    FLASH->SR = 0x000000F3UL;

    if (target_addr == 0UL) {
        /* Sector full (128 saves used): erase Sector 7 and wrap back to slot 0 */
        FLASH->CR = (2UL << 8) | ((uint32_t)FLASH_CFG_SECTOR << 3) | (1UL << 1);
        FLASH->CR |= (1UL << 16);
        flash_wait();
        FLASH->CR = 0;
        target_addr = FLASH_CFG_ADDR;
    }

    const uint32_t *src = (const uint32_t *)&blob;
    __IO uint32_t  *dst = (__IO uint32_t *)target_addr;
    uint32_t words = (sizeof(flash_blob_t) + 3U) >> 2;
    FLASH->CR = (2UL << 8) | (1UL << 0); /* PSIZE=32-bit, PG=1 */
    for (uint32_t i = 0; i < words; i++) {
        dst[i] = src[i];
        flash_wait();
    }
    FLASH->CR = 0;
    flash_lock();
    flash_flush_dcache();
    __asm volatile("cpsie i");

    const flash_blob_t *verify = (const flash_blob_t *)target_addr;
    return (verify->magic == FLASH_CFG_MAGIC && verify->seq == blob.seq && verify->crc32 == blob.crc32);
}
