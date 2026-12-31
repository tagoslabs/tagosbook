/* v39 OTA slot pick / CRC / rollback / accept rules. No hardware. */
#include <stdio.h>
#include <string.h>
#include "../ota.h"

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint8_t s0[OTA_SLOT_SIZE] __attribute__((aligned(8)));
static uint8_t s1[OTA_SLOT_SIZE] __attribute__((aligned(8)));
static uint8_t meta[OTA_META_SIZE] __attribute__((aligned(8)));

static void fill_slot(uint8_t *slot, uint32_t id, uint32_t seq, uint32_t ver, uint32_t size)
{
    uint32_t i;
    ota_trl_t t;
    uint32_t base = ota_slot_base(id);
    memset(slot, 0xFF, OTA_SLOT_SIZE);
    memset(slot, 0, size);
    *(uint32_t *)(void *)slot = 0x20020000u;
    *(uint32_t *)(void *)(slot + 4) = (base + 9u);   /* thumb Reset in-range */
    for (i = 8; i < size; i++) slot[i] = (uint8_t)(i * 3u + id);
    ota_trl_fill(&t, size, ota_crc32(slot, size), ver, seq, id);
    memcpy(slot + OTA_SLOT_SIZE - OTA_TRLSZ, &t, 32);
}

int main(void)
{
    ota_choice_t c;
    uint32_t att[2] = {0, 0};
    uint32_t max_seq = 0;
    ota_trl_t t;
    static const uint8_t nine[] = "123456789";

    CHECK(ota_crc32(nine, 9) == 0xCBF43926u, "IEEE CRC-32 of 123456789");
    CHECK(ota_slot_base(0) == OTA_SLOT0_BASE && ota_slot_base(1) == OTA_SLOT1_BASE, "bases");
    CHECK(ota_inactive(0) == 1u && ota_inactive(1) == 0u, "inactive");
    CHECK(ota_addr_protected(0x08000000u) && ota_addr_protected(0x080037FFu), "boot protected");
    CHECK(!ota_addr_protected(OTA_META_BASE) && !ota_addr_protected(OTA_SLOT0_BASE), "meta/slots writable");
    CHECK(ota_accept_req(7, 1, 0) == OTA_ERR_SIZE, "tiny");
    CHECK(OTA_APP_MAX == 0xD000u && OTA_APP_MAX + 2u * OTA_PAGE == OTA_SLOT_SIZE, "app max before SOC page");
    CHECK(ota_accept_req(OTA_PAYLOAD_MAX + 1u, 1, 0) == OTA_ERR_SIZE, "huge");
    CHECK(ota_accept_req(100, 0, 0) == OTA_ERR_SEQ, "seq 0");
    CHECK(ota_accept_req(100, 3, 3) == OTA_ERR_SEQ, "seq not increasing");
    CHECK(ota_accept_req(100, 4, 3) == OTA_ERR_OK, "seq ok");

    memset(s0, 0xFF, sizeof s0);
    memset(s1, 0xFF, sizeof s1);
    CHECK(!ota_pick(s0, s1, att, &c) && c.ok == 0, "both empty");

    fill_slot(s0, 0, 1, 39, 256);
    CHECK(ota_trl_ok(s0, 0), "slot0 trailer");
    CHECK(ota_pick(s0, s1, att, &c) && c.slot == 0 && c.seq == 1 && c.version == 39, "only A");

    fill_slot(s1, 1, 2, 39, 256);
    CHECK(ota_pick(s0, s1, att, &c) && c.slot == 1 && c.seq == 2, "higher seq B");

    fill_slot(s0, 0, 5, 40, 128);
    CHECK(ota_pick(s0, s1, att, &c) && c.slot == 0 && c.seq == 5, "higher seq A");

    att[0] = OTA_ATTEMPTS_MAX;
    CHECK(ota_pick(s0, s1, att, &c) && c.slot == 1 && c.seq == 2, "A exhausted -> B");
    att[1] = OTA_ATTEMPTS_MAX;
    CHECK(!ota_pick(s0, s1, att, &c), "both exhausted");

    att[0] = att[1] = 0;
    s0[20] ^= 1u;   /* corrupt payload, trailer CRC stale */
    CHECK(!ota_trl_ok(s0, 0), "payload crc fail");
    CHECK(ota_pick(s0, s1, att, &c) && c.slot == 1, "corrupt A -> B");

    fill_slot(s0, 0, 9, 39, 256);
    memcpy(&t, ota_trl_at(s0), 32);
    t.slot = 1;   /* trailer claims the other slot */
    t.hdr_crc = ota_hdr_crc(&t);
    t.magic2 = OTA_MAGIC2;
    memcpy(s0 + OTA_SLOT_SIZE - OTA_TRLSZ, &t, 32);
    CHECK(!ota_trl_ok(s0, 0), "wrong slot id");

    fill_slot(s0, 0, 9, 39, 256);
    memcpy(&t, ota_trl_at(s0), 32);
    t.hdr_crc ^= 1u;
    memcpy(s0 + OTA_SLOT_SIZE - OTA_TRLSZ, &t, 32);
    CHECK(!ota_trl_ok(s0, 0), "hdr crc fail");

    fill_slot(s0, 0, 9, 39, 256);
    *(uint32_t *)(void *)s0 = 0x08000000u;   /* SP not in SRAM */
    ota_trl_fill(&t, 256, ota_crc32(s0, 256), 39, 9, 0);
    memcpy(s0 + OTA_SLOT_SIZE - OTA_TRLSZ, &t, 32);
    CHECK(!ota_trl_ok(s0, 0), "bad SP");

    fill_slot(s0, 0, 1, 39, 256);
    fill_slot(s1, 1, 1, 39, 256);
    CHECK(ota_pick(s0, s1, att, &c) && c.slot == 0, "tied seq prefers A");

    memset(meta, 0xFF, sizeof meta);
    ota_meta_scan(meta, att, &max_seq);
    CHECK(att[0] == 0 && att[1] == 0 && max_seq == 0, "empty meta");
    {
        ota_meta_rec_t r = { OTA_META_MAGIC, 0, 1, 4 };
        memcpy(meta, &r, 16);
        r.slot = 0; r.attempts = 2; r.seq = 4;
        memcpy(meta + 16, &r, 16);
        r.slot = 1; r.attempts = 1; r.seq = 7;
        memcpy(meta + 32, &r, 16);
    }
    ota_meta_scan(meta, att, &max_seq);
    CHECK(att[0] == 2 && att[1] == 1 && max_seq == 7, "meta last record wins att0=%u att1=%u seq=%u", att[0], att[1], max_seq);
    CHECK(ota_meta_next(meta) == 3, "next free rec");
    CHECK(OTA_META_REC_MAX == 112u && OTA_BLOG_BYTES == 256u, "blog reserved");

    printf("test_ota: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
