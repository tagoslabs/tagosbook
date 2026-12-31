/* v39 flash program/erase for OTA slots. Host tests stub a 128 KB image.
 * Never erases below OTA_META_BASE (the bootloader). */
#ifndef OTA_FLASH_H
#define OTA_FLASH_H
#include "ota.h"

#define OTA_FLASH_KEY1 0x45670123u
#define OTA_FLASH_KEY2 0xCDEF89ABu
#define OTA_FLASH_ERR  (FLASH_SR_PROGERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR | FLASH_SR_SIZERR | FLASH_SR_PGSERR)

#ifdef HOST_STM32G0XX_H
static uint8_t ota_sim_mem[128u * 1024u];
static uint8_t ota_sim_ready;
static void ota_sim_init(void)
{
    uint32_t i;
    if (ota_sim_ready) return;
    for (i = 0; i < sizeof ota_sim_mem; i++) ota_sim_mem[i] = 0xFFu;
    ota_sim_ready = 1;
}
static const uint8_t *ota_slot_mem(uint32_t slot)
{
    ota_sim_init();
    return ota_sim_mem + (ota_slot_base(slot) - OTA_FLASH_BASE);
}
static const uint8_t *ota_meta_mem(void)
{
    ota_sim_init();
    return ota_sim_mem + (OTA_META_BASE - OTA_FLASH_BASE);
}
static void ota_flash_kick(void) { IWDG->KR = 0xAAAAu; }
static int ota_flash_erase_range(uint32_t addr, uint32_t len)
{
    uint32_t i;
    ota_sim_init();
    if (ota_addr_protected(addr) || len == 0u) return -1;
    if ((addr - OTA_FLASH_BASE) + len > sizeof ota_sim_mem) return -1;
    ota_flash_kick();
    for (i = 0; i < len; i++) ota_sim_mem[(addr - OTA_FLASH_BASE) + i] = 0xFFu;
    return 0;
}
static int ota_flash_write(uint32_t addr, const uint8_t *p, uint32_t n)
{
    uint32_t i, off;
    ota_sim_init();
    if (ota_addr_protected(addr)) return -1;
    off = addr - OTA_FLASH_BASE;
    if (off + n > sizeof ota_sim_mem) return -1;
    for (i = 0; i < n; i++) {
        uint8_t cur = ota_sim_mem[off + i];
        if ((cur & p[i]) != p[i]) return -1;   /* programming 0 -> 1 is illegal */
        ota_sim_mem[off + i] = (uint8_t)(cur & p[i]);
    }
    return 0;
}
#else
static void ota_flash_kick(void) { IWDG->KR = 0xAAAAu; }
static void ota_flash_wait(void)
{
    uint32_t t = 4000000u;
    while ((FLASH->SR & FLASH_SR_BSY1) && --t) ota_flash_kick();
}
static void ota_flash_unlock(void)
{
    if (FLASH->CR & FLASH_CR_LOCK) {
        FLASH->KEYR = OTA_FLASH_KEY1;
        FLASH->KEYR = OTA_FLASH_KEY2;
    }
}
static void ota_flash_lock(void) { FLASH->CR |= FLASH_CR_LOCK; }
static int ota_flash_erase_range(uint32_t addr, uint32_t len)
{
    uint32_t a, page, cr;
    if (ota_addr_protected(addr) || (addr & (OTA_PAGE - 1u)) || (len & (OTA_PAGE - 1u)) || len == 0u) return -1;
    ota_flash_unlock();
    FLASH->SR = OTA_FLASH_ERR | FLASH_SR_EOP;
    for (a = addr; a < addr + len; a += OTA_PAGE) {
        page = ota_page_of(a);
        ota_flash_kick();
        cr = FLASH_CR_PER | (page << FLASH_CR_PNB_Pos) | FLASH_CR_STRT;
        FLASH->CR = cr;
        ota_flash_wait();
        FLASH->SR = FLASH_SR_EOP;
        if (FLASH->SR & OTA_FLASH_ERR) { FLASH->SR = OTA_FLASH_ERR; ota_flash_lock(); return -1; }
        FLASH->CR = 0;
    }
    ota_flash_lock();
    return 0;
}
static int ota_flash_write(uint32_t addr, const uint8_t *p, uint32_t n)
{
    uint32_t i, lo, hi;
    uint8_t tmp[8];
    if (ota_addr_protected(addr) || (addr & 7u)) return -1;
    ota_flash_unlock();
    FLASH->SR = OTA_FLASH_ERR | FLASH_SR_EOP;
    for (i = 0; i < n; i += 8u) {
        uint32_t k;
        for (k = 0; k < 8u; k++) tmp[k] = (i + k < n) ? p[i + k] : 0xFFu;
        lo = (uint32_t)tmp[0] | ((uint32_t)tmp[1] << 8) | ((uint32_t)tmp[2] << 16) | ((uint32_t)tmp[3] << 24);
        hi = (uint32_t)tmp[4] | ((uint32_t)tmp[5] << 8) | ((uint32_t)tmp[6] << 16) | ((uint32_t)tmp[7] << 24);
        ota_flash_kick();
        FLASH->CR = FLASH_CR_PG;
        *(volatile uint32_t *)(addr + i) = lo;
        *(volatile uint32_t *)(addr + i + 4u) = hi;
        ota_flash_wait();
        FLASH->CR = 0;
        FLASH->SR = FLASH_SR_EOP;
        if (FLASH->SR & OTA_FLASH_ERR) { FLASH->SR = OTA_FLASH_ERR; ota_flash_lock(); return -1; }
        if (*(volatile uint32_t *)(addr + i) != lo || *(volatile uint32_t *)(addr + i + 4u) != hi) {
            ota_flash_lock();
            return -1;
        }
    }
    ota_flash_lock();
    return 0;
}
static const uint8_t *ota_slot_mem(uint32_t slot)
{
    return (const uint8_t *)ota_slot_base(slot);
}
static const uint8_t *ota_meta_mem(void)
{
    return (const uint8_t *)OTA_META_BASE;
}
#endif

static int ota_flash_erase_slot(uint32_t slot)
{
    if (slot > 1u) return -1;
    return ota_flash_erase_range(ota_slot_base(slot), OTA_SLOT_SIZE);
}

static int ota_flash_erase_meta(void)
{
    uint8_t keep[OTA_BLOG_BYTES];
    uint32_t i;
    const uint8_t *src = ota_meta_mem() + (OTA_META_SIZE - OTA_BLOG_BYTES);
    for (i = 0; i < OTA_BLOG_BYTES; i++) keep[i] = src[i];
    if (ota_flash_erase_range(OTA_META_BASE, OTA_META_SIZE)) return -1;
    return ota_flash_write(OTA_META_BASE + OTA_META_SIZE - OTA_BLOG_BYTES, keep, OTA_BLOG_BYTES);
}

static int ota_meta_append(uint32_t slot, uint32_t attempts, uint32_t seq)
{
    ota_meta_rec_t r;
    int idx = ota_meta_next(ota_meta_mem());
    r.magic = OTA_META_MAGIC;
    r.slot = slot;
    r.attempts = attempts;
    r.seq = seq;
    if (idx < 0) {
        if (ota_flash_erase_meta()) return -1;
        idx = 0;
    }
    return ota_flash_write(OTA_META_BASE + (uint32_t)idx * 16u, (const uint8_t *)&r, 16u);
}

static int ota_commit_slot(uint32_t slot, const uint8_t *img, uint32_t size, uint32_t crc, uint32_t ver, uint32_t seq)
{
    ota_trl_t t;
    uint32_t base = ota_slot_base(slot);
    if (slot > 1u) return -1;
    if (ota_crc32(img, size) != crc) return -1;
    if (!ota_vec_ok(img, size, slot)) return -1;
    if (ota_flash_erase_slot(slot)) return -1;
    if (ota_flash_write(base, img, size)) return -1;
    if (ota_crc32(ota_slot_mem(slot), size) != crc) return -1;
    ota_trl_fill(&t, size, crc, ver, seq, slot);
    if (ota_flash_write(base + OTA_SLOT_SIZE - OTA_TRLSZ, (const uint8_t *)&t, 32u)) return -1;
    if (!ota_trl_ok(ota_slot_mem(slot), slot)) return -1;
    return 0;
}

#endif
