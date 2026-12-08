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
    while (FLASH->SR & (1UL << 16)) {}
}

static void flash_unlock(void) {
    if (FLASH->CR & (1UL << 31)) {
        FLASH->KEYR = 0x45670123UL;
        FLASH->KEYR = 0xCDEF89ABUL;
    }
}

static void flash_flush_dcache(void) {
    FLASH->ACR &= ~(1UL << 10);
    FLASH->ACR |=  (1UL << 12);
    FLASH->ACR &= ~(1UL << 12);
    FLASH->ACR |=  (1UL << 10);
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
    g_cfg = *src;
    g_cfg.sandbox       = SANDBOX_DEFAULT;
    g_cfg.rt_enable     = g_cfg.rt_enable ? 1U : 0U;
    if (g_cfg.actuation < 5U) g_cfg.actuation = 5U;
    else if (g_cfg.actuation > 390U) g_cfg.actuation = 390U;
    if (g_cfg.rt_press < 1U) g_cfg.rt_press = 1U;
    else if (g_cfg.rt_press > 200U) g_cfg.rt_press = 200U;
    if (g_cfg.rt_release < 1U) g_cfg.rt_release = 1U;
    else if (g_cfg.rt_release > 200U) g_cfg.rt_release = 200U;
    g_cfg.rt_continuous = g_cfg.rt_continuous ? 1U : 0U;
    g_cfg.socd_ad       = g_cfg.socd_ad ? 1U : 0U;
    if (g_cfg.ema_shift > 3U) g_cfg.ema_shift = 3U;
    if (g_cfg.top_dz > 50U) g_cfg.top_dz = 50U;
    g_cfg.curve_mode    = g_cfg.curve_mode ? 1U : 0U;
    if (g_cfg.settle_us > 10U) g_cfg.settle_us = 2U;
    if (g_cfg.adc_smp > 3U) g_cfg.adc_smp = 1U;
    if (g_cfg.chatter_ms > 20U) g_cfg.chatter_ms = 20U;
    g_cfg.snap_rt       = g_cfg.snap_rt ? 1U : 0U;
}

static void apply_cfg_v5(const cfw_config_v5_t *src) {
    cfw_config_t tmp = {
        .sandbox       = src->sandbox,
        .rt_enable     = src->rt_enable,
        .actuation     = src->actuation,
        .rt_press      = src->rt_press,
        .rt_release    = src->rt_release,
        .rt_continuous = src->rt_continuous,
        .socd_ad       = src->socd_ad,
        .ema_shift     = src->ema_shift,
        .top_dz        = src->top_dz,
        .curve_mode    = src->curve_mode,
        .settle_us     = src->settle_us,
        .adc_smp       = src->adc_smp,
        .chatter_ms    = src->chatter_ms,
        .snap_rt       = 0U,
    };
    apply_cfg(&tmp);
}

static void load_key_arrays(
    const uint16_t *span, const uint16_t *top, const uint16_t *bot,
    const uint16_t *act, const uint8_t *rtp, const uint8_t *rtr,
    const uint8_t km[2][MATRIX_KEYS], const uint8_t *cal_ok, const uint8_t *pol
) {
    for (uint8_t i = 0; i < MATRIX_KEYS; i++) {
        uint8_t r = (uint8_t)(i / MATRIX_COLS);
        uint8_t c = (uint8_t)(i % MATRIX_COLS);
        key_state_t *k = &g_keys[r][c];
        if (top && top[i] > 500U && top[i] < 3800U) {
            k->cal_top_q4 = (uint16_t)(top[i] << 4);
        }
        if (span) {
            if (span[i] >= 200U && span[i] <= 2200U) k->cal_span = span[i];
        } else if (top && bot) {
            if (top[i] > 500U && top[i] < 4000U && bot[i] > 100U && bot[i] + 150U < top[i]) {
                k->cal_span = (uint16_t)(top[i] - bot[i]);
            }
        }
        k->cal_ok         = (cal_ok && cal_ok[i]) ? 1U : 0U;
        k->polarity       = (pol && pol[i]) ? 1U : 0U;
        k->act_ovr        = act[i];
        k->rt_p_ovr       = rtp[i];
        k->rt_r_ovr       = rtr[i];
        g_keymap[0][r][c] = km[0][i];
        g_keymap[1][r][c] = km[1][i];
    }
}

__attribute__((cold)) bool flash_store_load(void) {
    flash_flush_dcache();

    const flash_blob_t *best = 0;
    const flash_blob_v5_t *best5 = 0;
    for (uint32_t s = 0; s < FLASH_SLOT_COUNT; s++) {
        uint32_t addr = FLASH_CFG_ADDR + s * FLASH_SLOT_SIZE;
        const flash_blob_t *b = (const flash_blob_t *)addr;
        if (b->magic != FLASH_CFG_MAGIC) continue;
        if (b->version == FLASH_CFG_VER) {
            if (crc32_calc((const uint8_t *)b, sizeof(flash_blob_t) - 4U) == b->crc32) {
                if (!best || b->seq >= best->seq) best = b;
            }
        } else if (b->version == 5U) {
            const flash_blob_v5_t *b5 = (const flash_blob_v5_t *)addr;
            if (crc32_calc((const uint8_t *)b5, sizeof(flash_blob_v5_t) - 4U) == b5->crc32) {
                if (!best5 || b5->seq >= best5->seq) best5 = b5;
            }
        }
    }

    if (best) {
        g_last_seq = best->seq;
        apply_cfg(&best->cfg);
        load_key_arrays(best->cal_span, best->cal_top, 0, best->key_act, best->key_rt_p, best->key_rt_r,
                        best->keymap, best->cal_ok, best->polarity);
        return true;
    }

    if (best5) {
        g_last_seq = best5->seq;
        apply_cfg_v5(&best5->cfg);
        load_key_arrays(best5->cal_span, best5->cal_top, 0, best5->key_act, best5->key_rt_p, best5->key_rt_r,
                        best5->keymap, best5->cal_ok, best5->polarity);
        return true;
    }

    const flash_blob_v4_t *v4 = (const flash_blob_v4_t *)FLASH_CFG_ADDR;
    if (v4->magic != FLASH_CFG_MAGIC) return false;
    const uint8_t *cal_ok = 0;
    if (v4->version == 4U) {
        if (crc32_calc((const uint8_t *)v4, sizeof(flash_blob_v4_t) - 4U) != v4->crc32) return false;
        cal_ok = v4->cal_ok;
    } else if (v4->version == 3U) {
        uint32_t len = sizeof(flash_blob_v3_t) - 4U;
        if (crc32_calc((const uint8_t *)v4, len) != *(const uint32_t *)(FLASH_CFG_ADDR + len)) return false;
    } else {
        return false;
    }

    g_last_seq = 0;
    apply_cfg_v5(&v4->cfg);
    load_key_arrays(0, v4->cal_top, v4->cal_bot, v4->key_act, v4->key_rt_p, v4->key_rt_r,
                    v4->keymap, cal_ok, 0);
    return true;
}

__attribute__((cold)) bool flash_store_save(void) {
    flash_blob_t blob;
    uint8_t *raw = (uint8_t *)&blob;
    for (uint32_t i = 0; i < sizeof(blob); i++) raw[i] = 0;

    blob.magic       = FLASH_CFG_MAGIC;
    blob.version     = FLASH_CFG_VER;
    blob.seq         = ++g_last_seq;
    blob.cfg         = g_cfg;
    blob.cfg.sandbox = 0;

    for (uint8_t i = 0; i < MATRIX_KEYS; i++) {
        uint8_t r = (uint8_t)(i / MATRIX_COLS);
        uint8_t c = (uint8_t)(i % MATRIX_COLS);
        const key_state_t *k = &g_keys[r][c];
        blob.cal_top[i]   = (uint16_t)((k->cal_top_q4 + 8U) >> 4);
        blob.cal_span[i]  = k->cal_span;
        blob.key_act[i]   = k->act_ovr;
        blob.key_rt_p[i]  = k->rt_p_ovr;
        blob.key_rt_r[i]  = k->rt_r_ovr;
        blob.keymap[0][i] = g_keymap[0][r][c];
        blob.keymap[1][i] = g_keymap[1][r][c];
        blob.cal_ok[i]    = k->cal_ok;
        blob.polarity[i]  = k->polarity;
    }
    blob.crc32 = crc32_calc((const uint8_t *)&blob, sizeof(flash_blob_t) - 4U);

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
        FLASH->CR = (2UL << 8) | ((uint32_t)FLASH_CFG_SECTOR << 3) | (1UL << 1);
        FLASH->CR |= (1UL << 16);
        flash_wait();
        FLASH->CR = 0;
        target_addr = FLASH_CFG_ADDR;
    }

    const uint32_t *src = (const uint32_t *)&blob;
    __IO uint32_t  *dst = (__IO uint32_t *)target_addr;
    uint32_t words = (sizeof(flash_blob_t) + 3U) >> 2;
    FLASH->CR = (2UL << 8) | (1UL << 0);
    for (uint32_t i = 0; i < words; i++) {
        dst[i] = src[i];
        flash_wait();
    }
    FLASH->CR = 0;
    FLASH->CR |= (1UL << 31);
    flash_flush_dcache();
    __asm volatile("cpsie i");

    const flash_blob_t *verify = (const flash_blob_t *)target_addr;
    return (verify->magic == FLASH_CFG_MAGIC &&
            verify->seq == blob.seq &&
            verify->crc32 == blob.crc32 &&
            crc32_calc((const uint8_t *)verify, sizeof(flash_blob_t) - 4U) == blob.crc32);
}
