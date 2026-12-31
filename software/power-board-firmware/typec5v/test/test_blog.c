/* v44 black-box records at the end of OTA meta page 7. No hardware. */
#include <stdio.h>
#include <string.h>
#include "../ota.h"
#include "../blog.h"

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

int main(void)
{
    uint8_t page[BLOG_BYTES];
    blog_rec_t r, out;
    int i;

    CHECK(BLOG_BYTES == 256u && BLOG_N == 8u && BLOG_REC == 32u, "sizes");
    CHECK(BLOG_BASE == 0x08003F00u, "base 0x%x", BLOG_BASE);
    CHECK(OTA_META_REC_MAX == 112u, "meta recs %u", OTA_META_REC_MAX);

    memset(page, 0xFF, sizeof page);
    CHECK(blog_next(page) == 0, "empty next");
    CHECK(!blog_last(page, &out), "empty last");

    blog_fill(&r, 12u, 2u, 4u, 0x10u, 0x02u, 3u, 9u, 1500, 400, 3400, 800, 4u, 8u, 2u);
    CHECK(r.magic == BLOG_MAGIC && r.fault == 2u && r.sys_stat == 0x10u && r.pack_ma == 1500 && r.soc_pct == 8u, "fill");
    memcpy(page, &r, 32);
    CHECK(blog_next(page) == 1, "next after 1");
    CHECK(blog_last(page, &out) && out.fault == 2u && out.t_s == 12u, "last 1");

    for (i = 1; i < 8; i++) {
        blog_fill(&r, (uint32_t)(100 + i), (uint16_t)(i + 2), 5u, 0x01u, 0x00u, 0u, 0u, -500, 600, 3300, 0, 0u, 7u, 1u);
        memcpy(page + (uint32_t)i * 32u, &r, 32);
    }
    CHECK(blog_next(page) == -1, "full");
    CHECK(blog_last(page, &out) && out.fault == 9u && out.t_s == 107u, "last of 8 fault %u t %u", out.fault, out.t_s);

    {
        uint8_t meta[OTA_META_SIZE];
        uint32_t att[2], max_seq = 0;
        ota_meta_rec_t m = { OTA_META_MAGIC, 0, 1, 10 };
        memset(meta, 0xFF, sizeof meta);
        for (i = 0; i < (int)OTA_META_REC_MAX; i++) memcpy(meta + (uint32_t)i * 16u, &m, 16);
        memcpy(meta + (OTA_META_SIZE - BLOG_BYTES), page, BLOG_BYTES);
        CHECK(ota_meta_next(meta) == -1, "meta full stops before blog");
        ota_meta_scan(meta, att, &max_seq);
        CHECK(att[0] == 1 && max_seq == 10, "scan ignores blog att %u seq %u", att[0], max_seq);
        CHECK(blog_last(meta + (OTA_META_SIZE - BLOG_BYTES), &out) && out.fault == 9u, "blog still last");
    }

    printf("test_blog: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
