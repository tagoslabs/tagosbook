/* v26 / v27 host test: chg.h (BQ25756 U1 configuration / readback sequence, CE gating, and the v27 charge-enable sequence through the BQ76920 CHG FET) against a register model of U1 (TI SLUSEN5A)
 * and a model of the BQ76920 SYS_CTRL2 / PC0 pair.
 * v29: PC0 (CHG_CE_MCU) drives Q26 (2N7002, inverting N-MOSFET) -> U1.7 (/CE, active LOW, R122 pull-up to REGN): PC0 HIGH = charging ENABLED, PC0 LOW = charging DISABLED (the safe default). The model's ce op therefore receives allow = PC0 level.
 * v26: REG0x15 written first, only the five allowed registers written, every write read back, NACK / mismatch = not OK, a watchdog / power-loss reset is detected and rewritten, REG0x17..0x19 never touched,
 * CE is allowed only when every condition holds.
 * v27: SYS_CTRL2 whitelist (0x03 only inside the sequence, 0x01 never); the order PC0 LOW -> 0x03 -> readback -> PC0 HIGH; PC0 LOW (charging disabled) before CHG_ON off on EVERY exit path; the AFE clearing CHG_ON; no automatic re-enable while a
 * fault persists; charge over-current (> 16 A for more than 1 s). */
#include <stdio.h>
#include <string.h>
#include "../chg.h"

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

typedef struct {
    uint8_t reg[256];
    int powered;
    int nack_reg;            /* -1 = none: reads / writes of this register NACK */
    int stuck_reg;           /* -1 = none: writes to this register are ACKed but ignored */
    uint8_t wlog[64]; int wn;      /* register of every write, in order */
    uint8_t wbyte[64][2];
    int rd_n, wr_n;
} u1m_t;

static void u1m_defaults(u1m_t *m)
{
    memset(m->reg, 0, sizeof m->reg);
    m->reg[0x00] = 0x10; m->reg[0x02] = 0x40; m->reg[0x03] = 0x06; m->reg[0x14] = 0x0F; m->reg[0x15] = 0x1D;
    m->reg[0x06] = 0x40; m->reg[0x07] = 0x06;   /* IAC_DPM POR 0x0640 = 20 A */
    m->reg[0x08] = 0x48; m->reg[0x09] = 0x03;   /* VAC_DPM POR 0x0348 = 4200 mV */
    m->reg[0x17] = 0xC9; m->reg[0x18] = 0xC0; m->reg[0x1A] = 0x20; m->reg[0x2B] = 0x60;
}
static int u1m_rd(void *ctx, uint8_t reg, uint8_t *dst, uint32_t n)
{
    u1m_t *m = ctx; m->rd_n++;
    if (!m->powered) return 0;
    for (uint32_t i = 0; i < n; i++) { if (m->nack_reg == (int)(reg + i)) return 0; dst[i] = m->reg[reg + i]; }
    return 1;
}
static int u1m_wr(void *ctx, uint8_t reg, const uint8_t *src, uint32_t n)
{
    u1m_t *m = ctx; m->wr_n++;
    if (!m->powered) return 0;
    for (uint32_t i = 0; i < n; i++) if (m->nack_reg == (int)(reg + i)) return 0;
    if (m->wn < 64) { m->wlog[m->wn] = reg; m->wbyte[m->wn][0] = src[0]; m->wbyte[m->wn][1] = n > 1u ? src[1] : 0; m->wn++; }
    for (uint32_t i = 0; i < n; i++) {
        if (m->stuck_reg == (int)(reg + i)) continue;
        if ((reg + i) == 0x2B && (m->reg[0x1A] & 1u)) continue;   /* EN_MPPT = 1: writes to REG0x2B are ignored */
        m->reg[reg + i] = src[i];
    }
    return 1;
}

static int run_cycle(chg_t *c, const chg_bus_t *b, int *steps)
{
    chg_cfg_begin(c);
    for (int i = 0; i < 100; i++) {
        int r = chg_cfg_step(c, b);
        if (r != CHG_STEP_BUSY) { *steps = i + 1; return r; }
    }
    *steps = 100; return -1;
}

static void new_dev(u1m_t *m, chg_t *c, chg_bus_t *b)
{
    memset(m, 0, sizeof *m); memset(c, 0, sizeof *c);
    u1m_defaults(m); m->powered = 1; m->nack_reg = -1; m->stuck_reg = -1;
    b->rd = u1m_rd; b->wr = u1m_wr; b->ctx = m;
}

static void test_sequence(void)
{
    u1m_t m; chg_t c; chg_bus_t b; int steps;
    new_dev(&m, &c, &b);
    /* ADC / status values the telemetry steps must pick up */
    m.reg[0x2D] = 0x38; m.reg[0x2E] = 0xFF;           /* IAC  -200 (0xFF38) */
    m.reg[0x2F] = 0xD0; m.reg[0x30] = 0x07;           /* IBAT 2000 -> 4.0 A */
    m.reg[0x31] = 0x01; m.reg[0x32] = 0x17;           /* VAC 0x1701 */
    m.reg[0x33] = 0x34; m.reg[0x34] = 0x12;           /* VBAT 0x1234 */
    m.reg[0x37] = 0x71; m.reg[0x38] = 0x03;           /* TS 0x0371 */
    m.reg[0x21] = 0x03; m.reg[0x22] = 0x80; m.reg[0x23] = 0x00; m.reg[0x24] = 0x00;
    m.reg[0x1F] = 0x34; m.reg[0x20] = 0x12;           /* MPP 0x1234 */
    int r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_OK, "factory-default U1 must be configured, got %d err 0x%X", r, c.cfg_err);
    CHECK(m.wn == 5, "5 writes expected, got %d", m.wn);
    CHECK(m.wlog[0] == 0x15 && m.wbyte[0][0] == 0x0D, "REG0x15 = 0x0D must be the FIRST write (reg 0x%02X val 0x%02X)", m.wlog[0], m.wbyte[0][0]);
    CHECK(m.wlog[1] == 0x00 && m.wbyte[1][0] == 0x1A && m.wbyte[1][1] == 0x00, "REG0x00/01 = 0x001A");
    CHECK(m.wlog[2] == 0x02 && m.wbyte[2][0] == 0x60 && m.wbyte[2][1] == 0x04, "REG0x02/03 = 0x0460");
    CHECK(m.wlog[3] == 0x14 && m.wbyte[3][0] == 0x07, "REG0x14 = 0x07");
    CHECK(m.wlog[4] == 0x2B && m.wbyte[4][0] == 0xA0, "REG0x2B = 0xA0");
    for (int i = 0; i < m.wn; i++) CHECK(m.wlog[i] != 0x17 && m.wlog[i] != 0x18 && m.wlog[i] != 0x19 && m.wlog[i] != 0x1A, "forbidden register 0x%02X written", m.wlog[i]);
    CHECK(m.reg[0x17] == 0xC9 && m.reg[0x18] == 0xC0 && m.reg[0x1A] == 0x20, "REG17 / 18 / 1A untouched on the default boot");
    CHECK(c.writes == 1 && c.cfg_err == 0, "writes %u err %u", c.writes, c.cfg_err);
    CHECK(c.rb15 == 0x0D && c.rb00 == 0x001A && c.rb02 == 0x0460 && c.rb14 == 0x07 && c.rb1a == 0x20 && c.rb2b == 0xA0 && c.rb08 == 0x0348 && c.rb06 == 0x0640, "readbacks recorded");
    CHECK(m.reg[0x08] == 0x48 && m.reg[0x09] == 0x03, "POR VAC_DPM left at 0x0348");
    CHECK(c.iac == -200 && c.ibat == 2000 && c.vac == 0x1701 && c.vbat == 0x1234 && c.ts == 0x371, "ADC raw iac %d ibat %d vac 0x%X vbat 0x%X ts 0x%X", c.iac, c.ibat, c.vac, c.vbat, c.ts);
    CHECK(c.st[0] == 0x03 && c.st[1] == 0x80 && c.st[2] == 0 && c.st[3] == 0, "status registers");
    CHECK(c.mpp == 0x1234, "MPP readback 0x%04X", c.mpp);

    /* configured U1: the next check only reads */
    m.wn = 0;
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_OK && m.wn == 0 && c.writes == 1, "second check must not write (writes %d)", m.wn);
    CHECK(steps == 13, "verify (8) + telemetry (5) = 13 transactions, got %d", steps);

    /* watchdog expiry / power loss: ICHG back to 20 A, ADC control back to 0x20 (and REG15 to its default when U1 lost power) */
    m.reg[0x02] = 0x40; m.reg[0x03] = 0x06; m.reg[0x2B] = 0x20; m.wn = 0;
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_OK && m.wn == 5 && c.writes == 2 && m.wlog[0] == 0x15, "watchdog reset must be rewritten (writes %d, first 0x%02X)", m.wn, m.wlog[0]);
    CHECK(m.reg[0x02] == 0x60 && m.reg[0x03] == 0x04 && m.reg[0x2B] == 0xA0, "ICHG 14.0 A restored");
    u1m_defaults(&m); m.wn = 0;
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_OK && m.wn == 5 && m.wlog[0] == 0x15 && c.writes == 3, "power loss (all defaults) must be rewritten");
    /* a single drifted register is enough */
    m.reg[0x14] = 0x0F; m.wn = 0;
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_OK && m.wn == 5 && c.writes == 4, "REG0x14 drift rewritten");
}

static void test_failures(void)
{
    u1m_t m; chg_t c; chg_bus_t b; int steps, r;
    /* U1 unpowered (PC2 low / no J5): NACK on the first read, nothing written */
    new_dev(&m, &c, &b); m.powered = 0;
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_FAIL && (c.cfg_err >> 8) == CHG_E_NACK && (c.cfg_err & 0xFF) == 1u && m.wr_n == 0 && c.nack_cnt == 1, "unpowered: err 0x%X wr %d", c.cfg_err, m.wr_n);
    /* NACK on a write (REG0x02) */
    new_dev(&m, &c, &b); m.nack_reg = 0x02;
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_FAIL && (c.cfg_err >> 8) == CHG_E_NACK, "NACK on REG0x02: err 0x%X", c.cfg_err);
    /* NACK on a telemetry read after a clean configuration */
    new_dev(&m, &c, &b); u1m_defaults(&m);
    r = run_cycle(&c, &b, &steps); CHECK(r == CHG_STEP_OK, "setup");
    m.nack_reg = 0x37; r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_FAIL && (c.cfg_err >> 8) == CHG_E_NACK && (c.cfg_err & 0xFF) == 22u, "TS read NACK: err 0x%X", c.cfg_err);
    /* a register that ignores the write: readback mismatch after the sequence */
    new_dev(&m, &c, &b); m.stuck_reg = 0x02;
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_FAIL && (c.cfg_err >> 8) == CHG_E_VERIFY && m.wn == 5, "stuck REG0x02: err 0x%X writes %d", c.cfg_err, m.wn);
    /* REG0x15 stuck: stop right after the first write, the rest is never written */
    new_dev(&m, &c, &b); m.stuck_reg = 0x15;
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_FAIL && m.wn == 1 && (c.cfg_err & 0xFF) == 11u, "REG0x15 stuck: writes %d err 0x%X", m.wn, c.cfg_err);
    /* v31: unexpected MPPT on with the default target off is rewritten to 0x20, REG0x15 first */
    new_dev(&m, &c, &b); m.reg[0x1A] = 0x21;
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_OK && m.reg[0x1A] == 0x20 && m.wlog[0] == 0x15, "REG0x1A 0x21 rewritten to 0x20: r %d reg 0x%02X first 0x%02X", r, m.reg[0x1A], m.wlog[0]);
    /* status poll */
    new_dev(&m, &c, &b); m.reg[0x22] = 0xB0; m.reg[0x1F] = 0x78; m.reg[0x20] = 0x56;
    CHECK(chg_status_read(&c, &b) == 1 && c.st[1] == 0xB0 && c.mpp == 0x5678, "status read");
    m.powered = 0; CHECK(chg_status_read(&c, &b) == 0, "status read of an unpowered U1");
}

static void test_v31(void)
{
    u1m_t m; chg_t c; chg_bus_t b; int steps, r;
    CHECK(chg_ichg_code(1000) == 0x0050 && chg_ichg_code(400) == 0x0020 && chg_ichg_code(3000) == 0x00F0 && chg_ichg_code(5000) == 0x0190 && chg_ichg_code(14000) == 0x0460, "ICHG codes");
    CHECK(chg_ichg_clamp_ma(0) == 14000 && chg_ichg_clamp_ma(100) == 400 && chg_ichg_clamp_ma(399) == 400 && chg_ichg_clamp_ma(425) == 400 && chg_ichg_clamp_ma(5001) == 5000 && chg_ichg_clamp_ma(9000) == 9000 && chg_ichg_clamp_ma(14001) == 14000 && chg_ichg_clamp_ma(20000) == 14000, "ICHG clamp");
    CHECK(chg_ichg_code_ok(0x0050) && chg_ichg_code_ok(0x0020) && chg_ichg_code_ok(0x0190) && chg_ichg_code_ok(0x0460) && !chg_ichg_code_ok(0x001C) && !chg_ichg_code_ok(0x0464) && !chg_ichg_code_ok(0x0051), "ICHG whitelist codes");

    const uint32_t ma[] = {400, 1000, 3000, 5000, 14000};
    const uint16_t code[] = {0x0020, 0x0050, 0x00F0, 0x0190, 0x0460};
    for (int i = 0; i < 4; i++) {
        new_dev(&m, &c, &b);
        c.ichg_want = code[i];
        r = run_cycle(&c, &b, &steps);
        CHECK(r == CHG_STEP_OK && m.wlog[0] == 0x15 && m.reg[0x02] == (uint8_t)(code[i] & 0xFF) && m.reg[0x03] == (uint8_t)(code[i] >> 8) && c.rb02 == code[i],
              "ICHG %u mA: r %d reg 0x%02X%02X rb 0x%04X", ma[i], r, m.reg[0x03], m.reg[0x02], c.rb02);
        CHECK(m.reg[0x1A] == 0x20, "default MPPT stayed off at %u mA", ma[i]);
    }

    /* already configured at 1 A: a new current rewrites REG0x02/03, REG0x15 first, then readback */
    new_dev(&m, &c, &b);
    r = run_cycle(&c, &b, &steps); CHECK(r == CHG_STEP_OK, "setup 1 A");
    c.ichg_want = chg_ichg_code(3000); m.wn = 0;
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_OK && m.wn >= 1 && m.wlog[0] == 0x15 && m.reg[0x02] == 0xF0 && m.reg[0x03] == 0x00 && c.rb02 == 0x00F0, "ICHG change to 3000 mA");

    /* MPPT on: REG0x2B stays 0xA0, then REG0x1A = 0x21. FORCE_SWEEP bit 7 is ignored on readback. */
    new_dev(&m, &c, &b);
    r = run_cycle(&c, &b, &steps); CHECK(r == CHG_STEP_OK && m.reg[0x1A] == 0x20, "setup MPPT off");
    c.mppt_want = 1; m.wn = 0;
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_OK && m.reg[0x1A] == 0x21 && (c.rb1a & 0x7F) == 0x21 && m.wlog[0] == 0x15, "MPPT on: r %d REG1A 0x%02X", r, m.reg[0x1A]);
    int saw_1a = 0, saw_2b_after = 0;
    for (int i = 0; i < m.wn; i++) {
        if (m.wlog[i] == 0x1A) { saw_1a = 1; CHECK(m.wbyte[i][0] == 0x21, "MPPT on wrote 0x%02X", m.wbyte[i][0]); }
        if (saw_1a && m.wlog[i] == 0x2B) saw_2b_after = 1;
    }
    CHECK(saw_1a && !saw_2b_after, "REG0x1A written, REG0x2B not written after EN_MPPT");
    m.reg[0x1A] = 0xA1; m.wn = 0;                 /* FORCE_SWEEP set by the device */
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_OK && m.wn == 0, "FORCE_SWEEP must not force a rewrite (writes %d)", m.wn);
    m.reg[0x2B] = 0x00; m.wn = 0;                 /* device changed ADC control while MPPT is on */
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_OK && m.wn == 0 && c.cfg_err == 0 && m.reg[0x2B] == 0x00, "REG0x2B change while MPPT on must keep cfg OK (writes %d err 0x%X)", m.wn, c.cfg_err);

    /* MPPT off again: 0x20, then REG0x2B restored to 0xA0 */
    c.mppt_want = 0; m.wn = 0;
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_OK && m.reg[0x1A] == 0x20 && m.reg[0x2B] == 0xA0 && m.wlog[0] == 0x15, "MPPT off: REG1A 0x%02X REG2B 0x%02X", m.reg[0x1A], m.reg[0x2B]);

    /* whitelist: REG0x1A accepts only 0x20 / 0x21; REG0x17 stays forbidden */
    new_dev(&m, &c, &b);
    uint8_t bad = 0x22, okv = 0x21, reg17 = 0x00;
    CHECK(!chg_wr(&b, &c, U1_MPPT, &bad, 1u, 1u) && m.reg[0x1A] == 0x20, "REG0x1A 0x22 rejected");
    CHECK(chg_wr(&b, &c, U1_MPPT, &okv, 1u, 1u) && m.reg[0x1A] == 0x21, "REG0x1A 0x21 accepted");
    CHECK(!chg_wr(&b, &c, 0x17, &reg17, 1u, 1u) && m.reg[0x17] == 0xC9, "REG0x17 still never written");
}

static void test_v32(void)
{
    u1m_t m; chg_t c; chg_bus_t b; int steps, r;
    CHECK(chg_vac_dpm_code(4200) == 0x0348 && chg_vac_dpm_code(12000) == 0x0960 && chg_vac_dpm_code(15000) == 0x0BB8 && chg_vac_dpm_code(30000) == 0x1770, "VAC_DPM codes");
    CHECK(chg_vac_dpm_clamp_mv(0) == 4200 && chg_vac_dpm_clamp_mv(1000) == 4200 && chg_vac_dpm_clamp_mv(4199) == 4200 && chg_vac_dpm_clamp_mv(4219) == 4200 &&
          chg_vac_dpm_clamp_mv(30001) == 30000 && chg_vac_dpm_clamp_mv(40000) == 30000 && chg_vac_dpm_code(0) == 0x0348, "VAC_DPM clamp");
    CHECK(chg_vac_dpm_code_ok(0x0348) && chg_vac_dpm_code_ok(0x0960) && chg_vac_dpm_code_ok(0x0BB8) && !chg_vac_dpm_code_ok(0x0349) && !chg_vac_dpm_code_ok(0x0344) && !chg_vac_dpm_code_ok(0x1774), "VAC_DPM whitelist codes");

    new_dev(&m, &c, &b);
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_OK && m.wn == 5 && c.rb08 == 0x0348 && m.reg[0x08] == 0x48 && m.reg[0x09] == 0x03, "clean start verifies POR VAC_DPM without writing it");
    for (int i = 0; i < m.wn; i++) CHECK(m.wlog[i] != 0x08, "clean start wrote REG0x08");

    c.vac_dpm_want = chg_vac_dpm_code(12000); m.wn = 0;
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_OK && m.wlog[0] == 0x15 && m.reg[0x08] == 0x60 && m.reg[0x09] == 0x09 && c.rb08 == 0x0960, "VAC_DPM 12000 mV: r %d rb 0x%04X first 0x%02X", r, c.rb08, m.wlog[0]);

    c.vac_dpm_want = chg_vac_dpm_code(15000); m.wn = 0;
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_OK && m.reg[0x08] == 0xB8 && m.reg[0x09] == 0x0B && c.rb08 == 0x0BB8, "VAC_DPM 15000 mV: rb 0x%04X", c.rb08);

    /* VAC_DPM stays writable and checked while EN_MPPT = 1 */
    c.mppt_want = 1; m.wn = 0;
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_OK && m.reg[0x1A] == 0x21 && c.rb08 == 0x0BB8, "MPPT on keeps VAC_DPM");
    c.vac_dpm_want = chg_vac_dpm_code(4200); m.wn = 0;
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_OK && m.wlog[0] == 0x15 && m.reg[0x1A] == 0x21 && m.reg[0x08] == 0x48 && m.reg[0x09] == 0x03 && c.rb08 == 0x0348,
          "VAC_DPM rewrite while MPPT on: REG1A 0x%02X rb 0x%04X", m.reg[0x1A], c.rb08);

    new_dev(&m, &c, &b); m.stuck_reg = 0x08;
    c.vac_dpm_want = 0x0960;
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_FAIL && (c.cfg_err >> 8) == CHG_E_VERIFY, "stuck REG0x08: err 0x%X", c.cfg_err);

    new_dev(&m, &c, &b);
    uint8_t bad[2] = {0x49, 0x03}, okv[2] = {0x60, 0x09};
    CHECK(!chg_wr(&b, &c, U1_VAC_DPM, bad, 2u, 1u) && m.reg[0x08] == 0x48, "VAC_DPM code with bit 0 set is rejected");
    CHECK(chg_wr(&b, &c, U1_VAC_DPM, okv, 2u, 1u) && m.reg[0x08] == 0x60 && m.reg[0x09] == 0x09, "VAC_DPM 0x0960 accepted");
}

static void test_v59(void)
{
    u1m_t m; chg_t c; chg_bus_t b; int steps, r;
    CHECK(chg_iac_dpm_code(20000) == 0x0640 && chg_iac_dpm_code(1500) == 0x0078 && chg_iac_dpm_code(15000) == 0x04B0 && chg_iac_dpm_code(500) == 0x0028, "IAC_DPM codes");
    CHECK(chg_iac_dpm_clamp_ma(0) == 20000 && chg_iac_dpm_clamp_ma(400) == 500 && chg_iac_dpm_clamp_ma(1530) == 1500 && chg_iac_dpm_clamp_ma(20001) == 20000, "IAC_DPM clamp");
    CHECK(chg_iac_dpm_code_ok(0x0640) && chg_iac_dpm_code_ok(0x0078) && !chg_iac_dpm_code_ok(0x0079) && !chg_iac_dpm_code_ok(0x0024) && !chg_iac_dpm_code_ok(0x0644), "IAC_DPM whitelist");

    new_dev(&m, &c, &b);
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_OK && m.wn == 5 && c.rb06 == 0x0640, "clean start verifies POR IAC_DPM without writing it");
    for (int i = 0; i < m.wn; i++) CHECK(m.wlog[i] != 0x06, "clean start wrote REG0x06");

    c.iac_dpm_want = chg_iac_dpm_code(1500); m.wn = 0;
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_OK && m.wlog[0] == 0x15 && m.reg[0x06] == 0x78 && m.reg[0x07] == 0x00 && c.rb06 == 0x0078, "IAC_DPM 1500 mA: r %d rb 0x%04X first 0x%02X", r, c.rb06, m.wlog[0]);

    c.iac_dpm_want = chg_iac_dpm_code(15000); m.wn = 0;
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_OK && m.reg[0x06] == 0xB0 && m.reg[0x07] == 0x04 && c.rb06 == 0x04B0, "IAC_DPM 15000 mA");

    new_dev(&m, &c, &b); m.stuck_reg = 0x06;
    c.iac_dpm_want = 0x0078;
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_FAIL && (c.cfg_err >> 8) == CHG_E_VERIFY, "stuck REG0x06: err 0x%X", c.cfg_err);

    new_dev(&m, &c, &b);
    { uint8_t bad[2] = {0x79, 0x00}, okv[2] = {0x78, 0x00};
      CHECK(!chg_wr(&b, &c, U1_IAC_DPM, bad, 2u, 1u) && m.reg[0x06] == 0x40, "IAC_DPM code with bit 0 set is rejected");
      CHECK(chg_wr(&b, &c, U1_IAC_DPM, okv, 2u, 1u) && m.reg[0x06] == 0x78 && m.reg[0x07] == 0x00, "IAC_DPM 0x0078 accepted"); }

    new_dev(&m, &c, &b);
    r = run_cycle(&c, &b, &steps);
    CHECK(r == CHG_STEP_OK, "live IAC_DPM needs a verified cfg");
    m.wn = 0;
    CHECK(chg_iac_dpm_live(&c, &b, chg_iac_dpm_code(2500)) && m.wn == 1 && m.wlog[0] == 0x06 &&
          m.wlog[0] != 0x15 && c.rb06 == chg_iac_dpm_code(2500) && c.iac_dpm_want == chg_iac_dpm_code(2500),
          "live IAC_DPM writes REG06 only wn %d first 0x%02X", m.wn, m.wn ? m.wlog[0] : 0);
}

static chg_in_t good(void)
{
    chg_in_t in; memset(&in, 0, sizeof in);
    in.cfg_ok = 1; in.status_ok = 1; in.reg22 = 0x80; in.reg23 = 0; in.reg24 = 0;
    in.bms_present = 1; in.sys_stat = 0; in.gpio_in = 0x3;
    in.cells_valid = 1; in.min_cell_mv = 3700; in.max_cell_mv = 3900; in.stack_mv = 15000;
    return in;
}

static void test_gating(void)
{
    chg_in_t in = good();
    CHECK(chg_block_mask(&in) == 0, "all conditions hold: CE allowed (mask 0x%X)", chg_block_mask(&in));
    in = good(); in.cfg_ok = 0;                 CHECK(chg_block_mask(&in) == CHG_B_CFG, "cfg");
    in = good(); in.status_ok = 0;              CHECK(chg_block_mask(&in) == CHG_B_STATUS, "status stale");
    in = good(); in.reg22 = 0x00;               CHECK(chg_block_mask(&in) == CHG_B_PG, "PG_STAT = 0");
    in = good(); in.reg22 = 0x80 | (1u << 4);   CHECK(chg_block_mask(&in) == 0, "TS warm is JEITA, not a CE block");
    in = good(); in.reg22 = 0x80 | (2u << 4);   CHECK(chg_block_mask(&in) == 0, "TS cool is JEITA, not a CE block");
    in = good(); in.reg22 = 0x80 | (3u << 4);   CHECK(chg_block_mask(&in) == CHG_B_TS, "TS cold");
    for (uint32_t ts = 3; ts < 8; ts++) { in = good(); in.reg22 = (uint8_t)(0x80u | (ts << 4)); CHECK(chg_block_mask(&in) == CHG_B_TS, "TS_STAT %u", ts); }
    in = good(); in.reg22 = 0x83;               CHECK(chg_block_mask(&in) == 0, "MPPT_STAT bits are not a block");
    in = good(); in.reg23 = 0x04;               CHECK(chg_block_mask(&in) == CHG_B_R23, "REVERSE_STAT");
    in = good(); in.reg23 = 0x20;               CHECK(chg_block_mask(&in) == CHG_B_R23, "FSW_SYNC pin fault");
    in = good(); in.reg23 = 0x10;               CHECK(chg_block_mask(&in) == CHG_B_R23, "FSW_SYNC activity");
    for (uint32_t bit = 1; bit < 8; bit++) {
        in = good(); in.reg24 = (uint8_t)(1u << bit);
        if (bit == 2u) CHECK(chg_block_mask(&in) == 0, "REG0x24 bit 2 CHG_TMR_STAT is not a permanent CE block");
        else CHECK(chg_block_mask(&in) == CHG_B_R24, "REG0x24 bit %u", bit);
    }
    in = good(); in.reg24 = 0x01;               CHECK(chg_block_mask(&in) == 0, "REG0x24 bit 0 is reserved");
    in = good(); in.bms_present = 0;            CHECK(chg_block_mask(&in) == CHG_B_BMS, "BQ76920 absent");
    for (uint32_t bit = 0; bit < 6; bit++) {
        in = good(); in.sys_stat = 1u << bit;
        if (bit == 3u) CHECK(chg_block_mask(&in) == 0, "SYS_STAT UV is not a CE block");
        else CHECK(chg_block_mask(&in) == CHG_B_BMS, "SYS_STAT bit %u", bit);
    }
    in = good(); in.sys_stat = 0x80;            CHECK(chg_block_mask(&in) == 0, "CC_READY is not a fault");
    in = good(); in.sys_stat = 0x10; in.alert_cc = 1;
    CHECK(chg_block_mask(&in) == 0, "OVRD 0x10 during CC_READY is not CHG_B_BMS");
    in = good(); in.sys_stat = 0x90; in.alert_cc = 1;
    CHECK(chg_block_mask(&in) == 0, "CC_READY|OVRD during handshake is not CHG_B_BMS");
    in = good(); in.sys_stat = 0x11; in.alert_cc = 1;
    CHECK(chg_block_mask(&in) == CHG_B_BMS, "OCD still CHG_B_BMS during CC handshake");
    in = good(); in.gpio_in = 0x1;              CHECK(chg_block_mask(&in) == CHG_B_BMS, "ALERT asserted");
    in = good(); in.gpio_in = 0x1; in.alert_cc = 1;
    CHECK(chg_block_mask(&in) == 0, "ALERT during CC_READY debounce is not CHG_B_BMS");
    in = good(); in.gpio_in = 0x2;              CHECK(chg_block_mask(&in) == CHG_B_BMS, "cold trip");
    /* v27: CHG_ON is not a CE condition any more (the sequence sets it); the pack_mv rule (PACK_P is ~0 with DSG off) is replaced by cells valid / every cell >= 2500 mV / stack 10000..16800 mV */
    in = good(); in.stack_mv = 9999;            CHECK(chg_block_mask(&in) == CHG_B_PACK, "stack 9999");
    in = good(); in.stack_mv = 10000;           CHECK(chg_block_mask(&in) == 0, "stack 10000");
    in = good(); in.stack_mv = 16800;           CHECK(chg_block_mask(&in) == 0, "stack 16800");
    in = good(); in.stack_mv = 16801;           CHECK(chg_block_mask(&in) == CHG_B_PACK, "stack 16801");
    in = good(); in.stack_mv = 0;               CHECK(chg_block_mask(&in) == CHG_B_PACK, "stack 0");
    in = good(); in.min_cell_mv = 2499;         CHECK(chg_block_mask(&in) == CHG_B_PACK, "min cell 2499");
    in = good(); in.min_cell_mv = 2500;         CHECK(chg_block_mask(&in) == 0, "min cell 2500");
    in = good(); in.cells_valid = 0;            CHECK(chg_block_mask(&in) == (CHG_B_PACK | CHG_B_CELL), "no cell readings: PACK (cells valid) and CELL");
    in = good(); in.max_cell_mv = 4149;         CHECK(chg_block_mask(&in) == 0, "cell 4149");
    in = good(); in.max_cell_mv = 4150;         CHECK(chg_block_mask(&in) == CHG_B_CELL, "cell 4150");
    in = good(); in.ntc_block = 1;              CHECK(chg_block_mask(&in) == CHG_B_NTC, "NTC");
    in = good(); in.therm_block = 1;            CHECK(chg_block_mask(&in) == CHG_B_THERM, "BQ / MCU thermal");
    in = good(); in.fault = 1;                  CHECK(chg_block_mask(&in) == CHG_B_FAULT, "latched fault");
    in = good(); in.cfg_ok = 0; in.fault = 1; in.stack_mv = 0;
    CHECK(chg_block_mask(&in) == (CHG_B_CFG | CHG_B_FAULT | CHG_B_PACK), "reasons are OR-ed");
    in = good(); in.status_ok = 0; in.reg22 = 0; in.reg23 = 0xFF; in.reg24 = 0xFF;
    CHECK(chg_block_mask(&in) == CHG_B_STATUS, "stale status: only STATUS reported, stale bytes ignored");
}


/* ---------------- v27: charge-enable sequence ---------------- */
enum { EV_PC0_L = 1, EV_PC0_H, EV_WR, EV_RD, EV_WR_REJ };   /* PC0 edges: PC0 LOW = charging disabled, PC0 HIGH = charging enabled (Q26 2N7002 inverts into U1 /CE) */
typedef struct { int ev; uint8_t v; } evt_t;
typedef struct {
    chg_ctl_t *ctl;
    uint8_t sc2;                 /* BQ76920 SYS_CTRL2 */
    int ce_en;                   /* PC0 level: 1 = HIGH = Q26 on = U1 /CE pulled LOW = charging enabled, 0 = LOW = Q26 off = /CE HIGH (R122) = charging disabled */
    evt_t log[64]; int n;
    int wr_fail;                 /* next write NACKs (not applied) */
    int wr_stuck;                /* writes are ACKed but ignored */
    int rd_fail;
    int rd_force;                /* -1 none, else the value a readback returns */
    uint32_t bad;                /* invariant violations seen by the model */
} bm_t;
static void bm_log(bm_t *m, int ev, uint8_t v) { if (m->n < 64) { m->log[m->n].ev = ev; m->log[m->n].v = v; m->n++; } }
static void bm_ce(void *ctx, int allow) { bm_t *m = ctx; m->ce_en = allow; bm_log(m, allow ? EV_PC0_H : EV_PC0_L, 0); if (allow && m->sc2 != 0x03) m->bad |= 1u; }   /* PC0 HIGH (charging enabled) only with CHG_ON really set */
static int bm_wr(void *ctx, uint8_t v)
{
    bm_t *m = ctx;
    if (!chg_sc2_ok(v, m->ctl->seq_open)) { bm_log(m, EV_WR_REJ, v); return 0; }   /* what main.c bq_write() does */
    if (v == 0x01) m->bad |= 2u;
    if (v == 0x03 && !m->ctl->requested) m->bad |= 4u;                                /* chg_on_requested must be set BEFORE the write */
    if (((v ^ m->sc2) & 1u) && m->ce_en) m->bad |= 8u;                               /* CHG_ON never changes while charging is enabled (PC0 HIGH) */
    bm_log(m, EV_WR, v);
    if (m->wr_fail) { m->wr_fail = 0; return 0; }
    if (!m->wr_stuck) m->sc2 = v;
    return 1;
}
static int bm_rd(void *ctx, uint8_t *v)
{
    bm_t *m = ctx;
    bm_log(m, EV_RD, m->sc2);
    if (m->rd_fail) return 0;
    *v = m->rd_force >= 0 ? (uint8_t)m->rd_force : m->sc2;
    return 1;
}
static void bm_init(bm_t *m, chg_ctl_t *c, chg_ops_t *o)
{
    memset(m, 0, sizeof *m); memset(c, 0, sizeof *c);
    m->ctl = c; m->sc2 = 0x02; m->ce_en = 0; m->rd_force = -1;
    o->sc2_wr = bm_wr; o->sc2_rd = bm_rd; o->ce = bm_ce; o->ctx = m;
}
static chg_step_in_t sin_ok(uint32_t now)
{
    chg_step_in_t in; memset(&in, 0, sizeof in);
    in.now = now; in.ready = 1; in.sc2_ok = 1; in.want_dsg = 1; in.sc2 = 0x02;
    return in;
}
/* the event window [from, n) must be exactly the list, in order */
static int ev_is(const bm_t *m, int from, int cnt, const evt_t *want)
{
    if (m->n - from != cnt) return 0;
    for (int i = 0; i < cnt; i++) if (m->log[from + i].ev != want[i].ev || (want[i].ev != EV_RD && m->log[from + i].v != want[i].v)) return 0;
    return 1;
}
static void bm_dump(const bm_t *m, int from)
{
    for (int i = from; i < m->n; i++) printf("    ev %d v 0x%02X\n", m->log[i].ev, m->log[i].v);
}
#define EVS(...) (const evt_t[]){__VA_ARGS__}
#define EVN(...) (int)(sizeof((const evt_t[]){__VA_ARGS__}) / sizeof(evt_t))
#define CHECK_EV(m, from, ...) do { int ok_ = ev_is((m), (from), EVN(__VA_ARGS__), EVS(__VA_ARGS__)); CHECK(ok_, "event order (see dump)"); if (!ok_) bm_dump((m), (from)); } while (0)

/* start charging from a clean state; returns the log position after the sequence */
static int bm_start(bm_t *m, chg_ctl_t *c, const chg_ops_t *o, uint32_t now)
{
    chg_step_in_t in = sin_ok(now);
    int from = m->n;
    chg_ctl_step(c, o, &in);
    return from;
}

static void test_sc2_whitelist(void)
{
    for (uint32_t v = 0; v < 256; v++) {
        int closed = chg_sc2_ok(v, 0), open = chg_sc2_ok(v, 1);
        CHECK(closed == (v == 0x00 || v == 0x02 || v == 0x42), "closed whitelist: 0x%02X -> %d", v, closed);
        CHECK(open == (v == 0x00 || v == 0x02 || v == 0x03 || v == 0x42 || v == 0x43), "sequence whitelist: 0x%02X -> %d", v, open);
    }
    CHECK(!chg_sc2_ok(0x01, 0) && !chg_sc2_ok(0x01, 1), "0x01 (CHG without DSG) is never accepted");
    CHECK(!chg_sc2_ok(0x41, 0) && !chg_sc2_ok(0x41, 1), "0x41 (CHG|CC without DSG) is never accepted");
    CHECK(!chg_sc2_ok(0x40, 0) && !chg_sc2_ok(0x40, 1), "CC_EN without DSG is never accepted");
    /* the 0x03 write happens only with seq_open = 1, and seq_open is closed again right after; every other write sees it closed */
    bm_t m; chg_ctl_t c; chg_ops_t o; bm_init(&m, &c, &o);
    int from = bm_start(&m, &c, &o, 5000);
    CHECK(c.on && !c.seq_open, "started, whitelist closed again");
    CHECK_EV(&m, from, {EV_PC0_L, 0}, {EV_WR, 0x03}, {EV_RD, 0}, {EV_PC0_H, 0});
    CHECK(m.bad == 0u, "model invariants 0x%X", m.bad);
    chg_ctl_stop(&c, &o, CHG_R_BLOCK, 1u, 6000);
    CHECK(m.sc2 == 0x02 && c.seq_open == 0u, "stopped to 0x02");
    /* a 0x03 write outside the sequence (seq_open = 0) is refused by the whitelist */
    CHECK(!bm_wr(&m, 0x03) && m.log[m.n - 1].ev == EV_WR_REJ && m.sc2 == 0x02, "0x03 outside the sequence is rejected");
    CHECK(!bm_wr(&m, 0x01) && m.sc2 == 0x02, "0x01 rejected");
}

static void test_start_sequence(void)
{
    bm_t m; chg_ctl_t c; chg_ops_t o; chg_step_in_t in; int from;

    /* healthy start: PC0 LOW -> 0x03 -> readback -> PC0 HIGH, nothing else */
    bm_init(&m, &c, &o);
    from = bm_start(&m, &c, &o, 5000);
    CHECK_EV(&m, from, {EV_PC0_L, 0}, {EV_WR, 0x03}, {EV_RD, 0}, {EV_PC0_H, 0});
    CHECK(c.on && c.requested && c.starts == 1 && c.reason == 0 && c.sc2_rd == 0x03 && m.sc2 == 0x03 && m.ce_en && m.bad == 0, "charging: on %u req %u starts %u sc2_rd 0x%X", c.on, c.requested, c.starts, c.sc2_rd);
    CHECK(chg_ctl_state(&c) == CHG_S_ON, "state 0x%X", chg_ctl_state(&c));
    /* steady state: more passes change nothing */
    from = m.n;
    for (uint32_t t = 5001; t < 5500; t++) { in = sin_ok(t); in.sc2 = 0x03; in.poll = (t % 100) == 0; chg_ctl_step(&c, &o, &in); }
    CHECK(m.n == from && c.on, "no bus / pin traffic while charging and healthy");

    /* every CE block keeps the sequence from starting: not a single event, PC0 stays LOW (charging disabled) */
    for (uint32_t b = 0; b < 12; b++) {
        bm_init(&m, &c, &o); in = sin_ok(5000); in.mask = 1u << b;
        chg_ctl_step(&c, &o, &in);
        CHECK(m.n == 0 && !c.on && !c.requested && !m.ce_en, "block 0x%X must not start charging", in.mask);
    }
    /* DSG not on / SYS_CTRL2 not 0x02 / pack_ok false (ready = 0): nothing is started, nothing is written */
    bm_init(&m, &c, &o); in = sin_ok(5000); in.ready = 0;
    chg_ctl_step(&c, &o, &in);
    CHECK(m.n == 0 && !c.on && c.wait == 1u && chg_ctl_state(&c) == CHG_S_WAIT, "stage not DSG: waiting, state 0x%X", chg_ctl_state(&c));
    in = sin_ok(5001); in.sc2_ok = 0; chg_ctl_step(&c, &o, &in);
    CHECK(m.n == 0 && !c.on && c.wait == 1u, "SYS_CTRL2 != 0x02: waiting");
    in = sin_ok(5002); chg_ctl_step(&c, &o, &in);
    CHECK(c.on && c.wait == 0u, "as soon as DSG is on: charging");

    /* the 0x03 write is NACKed: PC0 never goes HIGH, CHG_ON is written off (0x02), restart only after the hold-off */
    bm_init(&m, &c, &o); m.wr_fail = 1;
    from = bm_start(&m, &c, &o, 5000);
    CHECK_EV(&m, from, {EV_PC0_L, 0}, {EV_WR, 0x03}, {EV_PC0_L, 0}, {EV_WR, 0x02});
    CHECK(!c.on && !c.requested && c.reason == CHG_R_WR && m.sc2 == 0x02 && !m.ce_en && m.bad == 0, "write fail: on %u reason 0x%X", c.on, c.reason);
    from = bm_start(&m, &c, &o, 5500);
    CHECK(m.n == from && !c.on && c.hold_on, "hold-off: no new sequence 500 ms after a failure");
    from = bm_start(&m, &c, &o, 6000);
    CHECK(c.on && m.sc2 == 0x03 && m.bad == 0, "restart after 1 s hold-off");

    /* readback shows 0x02 (the write did not stick): PC0 stays LOW (charging disabled), back to 0x02 */
    bm_init(&m, &c, &o); m.wr_stuck = 1;
    from = bm_start(&m, &c, &o, 5000);
    CHECK_EV(&m, from, {EV_PC0_L, 0}, {EV_WR, 0x03}, {EV_RD, 0}, {EV_PC0_L, 0}, {EV_WR, 0x02});
    CHECK(!c.on && c.reason == CHG_R_RB && !m.ce_en && m.bad == 0, "stuck 0x02: reason 0x%X", c.reason);
    /* readback differs in any other way / the read NACKs */
    bm_init(&m, &c, &o); m.rd_force = 0x01;
    from = bm_start(&m, &c, &o, 5000);
    CHECK_EV(&m, from, {EV_PC0_L, 0}, {EV_WR, 0x03}, {EV_RD, 0}, {EV_PC0_L, 0}, {EV_WR, 0x02});
    CHECK(!c.on && c.reason == CHG_R_RB && !m.ce_en, "readback 0x01: not charging");
    bm_init(&m, &c, &o); m.rd_fail = 1;
    from = bm_start(&m, &c, &o, 5000);
    CHECK_EV(&m, from, {EV_PC0_L, 0}, {EV_WR, 0x03}, {EV_RD, 0}, {EV_PC0_L, 0}, {EV_WR, 0x02});
    CHECK(!c.on && c.reason == CHG_R_RB && !m.ce_en && m.sc2 == 0x02, "readback NACK: not charging, CHG_ON written off");
    /* the DSG is not wanted any more: a failed start writes 0x00 */
    bm_init(&m, &c, &o); m.rd_force = 0x00; in = sin_ok(5000); in.want_dsg = 0;
    chg_ctl_step(&c, &o, &in);
    CHECK(!c.on && m.sc2 == 0x00 && !m.ce_en, "failed start without DSG wanted: 0x00");
}

/* every way out of charge: PC0 LOW (charging disabled) is the event right before the SYS_CTRL2 write that clears CHG_ON, PC0 is LOW at that moment (the model also checks it) */
static void test_exit_paths(void)
{
    bm_t m; chg_ctl_t c; chg_ops_t o; chg_step_in_t in; int from; uint32_t t;
    const evt_t ex2[] = {{EV_PC0_L, 0}, {EV_WR, 0x02}}, ex0[] = {{EV_PC0_L, 0}, {EV_WR, 0x00}};

    /* 1. a CE block appears (checked every pass, no poll needed): each of the 12 reasons */
    for (uint32_t b = 0; b < 12; b++) {
        bm_init(&m, &c, &o); (void)bm_start(&m, &c, &o, 5000);
        from = m.n; in = sin_ok(5100); in.sc2 = 0x03; in.mask = 1u << b; chg_ctl_step(&c, &o, &in);
        CHECK(ev_is(&m, from, 2, ex2) && !c.on && !c.requested && c.reason == CHG_R_BLOCK && m.sc2 == 0x02 && !m.ce_en && m.bad == 0, "block bit %u: PC0 LOW then 0x02", b);
    }
    /* DSG not wanted: 0x00 */
    bm_init(&m, &c, &o); (void)bm_start(&m, &c, &o, 5000);
    from = m.n; in = sin_ok(5100); in.sc2 = 0x03; in.mask = CHG_B_NTC; in.want_dsg = 0; chg_ctl_step(&c, &o, &in);
    CHECK(ev_is(&m, from, 2, ex0) && m.sc2 == 0x00 && m.bad == 0, "block with DSG not wanted: PC0 LOW then 0x00");

    /* 2. the AFE clears CHG_ON (OV): seen at the next poll; PC0 LOW, then 0x02 */
    bm_init(&m, &c, &o); (void)bm_start(&m, &c, &o, 5000);
    m.sc2 = 0x02;                                                     /* AFE action */
    from = m.n; in = sin_ok(5050); in.sc2 = 0x03; in.poll = 0; chg_ctl_step(&c, &o, &in);    /* between polls the firmware has not seen it yet */
    CHECK(m.n == from && c.on, "between polls nothing happens");
    in = sin_ok(5100); in.sc2 = 0x02; in.poll = 1; chg_ctl_step(&c, &o, &in);
    CHECK(ev_is(&m, from, 2, ex2) && !c.on && c.reason == CHG_R_AFE && c.sc2_rd == 0x02 && m.sc2 == 0x02 && m.bad == 0, "AFE cleared CHG_ON: PC0 LOW then 0x02 (reason 0x%X)", c.reason);
    /* DSG_ON cleared by the AFE (UV / OCD / SCD) as well */
    bm_init(&m, &c, &o); (void)bm_start(&m, &c, &o, 5000);
    from = m.n; in = sin_ok(5100); in.sc2 = 0x01; in.poll = 1; in.sys_stat = 0x01; chg_ctl_step(&c, &o, &in);
    CHECK(ev_is(&m, from, 2, ex0) && !c.on && (c.reason & CHG_R_AFE) && (c.reason & CHG_R_STAT) && m.bad == 0, "DSG_ON cleared + SYS_STAT fault: PC0 LOW then 0x00 (reason 0x%X)", c.reason);

    /* 3. any SYS_STAT fault bit at a poll, the mask not yet showing it (same pass): 0x00 */
    for (uint32_t bit = 0; bit < 6; bit++) {
        bm_init(&m, &c, &o); (void)bm_start(&m, &c, &o, 5000);
        from = m.n; in = sin_ok(5100); in.sc2 = 0x03; in.poll = 1; in.sys_stat = 1u << bit; chg_ctl_step(&c, &o, &in);
        if (bit == 3u) CHECK(m.n == from && c.on, "SYS_STAT UV does not stop the charger by itself");
        else CHECK(ev_is(&m, from, 2, ex0) && !c.on && (c.reason & CHG_R_STAT) && m.bad == 0, "SYS_STAT bit %u while charging: PC0 LOW then 0x00", bit);
    }
    /* CC_READY (0x80) is not a fault */
    bm_init(&m, &c, &o); (void)bm_start(&m, &c, &o, 5000);
    from = m.n; in = sin_ok(5100); in.sc2 = 0x03; in.poll = 1; in.sys_stat = 0x80; chg_ctl_step(&c, &o, &in);
    CHECK(m.n == from && c.on, "CC_READY does not stop charging");
    bm_init(&m, &c, &o); (void)bm_start(&m, &c, &o, 5000);
    from = m.n; in = sin_ok(5100); in.sc2 = 0x43; in.poll = 1; in.sys_stat = 0x10; in.alert_cc = 1; chg_ctl_step(&c, &o, &in);
    CHECK(m.n == from && c.on, "OVRD 0x10 during CC handshake does not stop charging");
    bm_init(&m, &c, &o); (void)bm_start(&m, &c, &o, 5000);
    from = m.n; in = sin_ok(5100); in.sc2 = 0x43; in.poll = 1; in.sys_stat = 0x11; in.alert_cc = 1; chg_ctl_step(&c, &o, &in);
    CHECK(ev_is(&m, from, 2, ex0) && !c.on && (c.reason & CHG_R_STAT) && m.bad == 0, "OCD still stops charging during CC handshake");

    /* 4. stage / DSG / fault / pack_ok lost */
    bm_init(&m, &c, &o); (void)bm_start(&m, &c, &o, 5000);
    from = m.n; in = sin_ok(5100); in.sc2 = 0x03; in.ready = 0; in.want_dsg = 0; chg_ctl_step(&c, &o, &in);
    CHECK(ev_is(&m, from, 2, ex0) && !c.on && c.reason == CHG_R_STAGE && m.bad == 0, "stage left DSG: PC0 LOW then 0x00");

    /* 5. all_off() / enter_fault() / cmd change: chg_ctl_leave() */
    bm_init(&m, &c, &o); (void)bm_start(&m, &c, &o, 5000);
    from = m.n; chg_ctl_leave(&c, &o, 1u, 5200);
    CHECK(ev_is(&m, from, 2, ex2) && !c.on && !c.requested && c.reason == CHG_R_LEAVE && m.sc2 == 0x02 && m.bad == 0, "leave while charging: PC0 LOW, then CHG_ON off (DSG stays for the port shutdown)");
    from = m.n; chg_ctl_leave(&c, &o, 0u, 5300);
    CHECK(m.n == from + 1 && m.log[from].ev == EV_PC0_L, "leave when idle: PC0 LOW only, no SYS_CTRL2 write");
    bm_init(&m, &c, &o); (void)bm_start(&m, &c, &o, 5000);
    from = m.n; chg_ctl_leave(&c, &o, 0u, 5200);
    CHECK(ev_is(&m, from, 2, ex0) && m.sc2 == 0x00, "leave with DSG not wanted: CHG_ON and DSG off (0x00)");
    /* leave while the sequence is half done (requested, not on): still PC0 LOW first, CHG_ON off */
    bm_init(&m, &c, &o); c.requested = 1; m.sc2 = 0x03;
    from = m.n; chg_ctl_leave(&c, &o, 1u, 5200);
    CHECK(ev_is(&m, from, 2, ex2) && !c.requested && m.sc2 == 0x02, "leave with a pending request");

    /* 6. over-current: 16.0 A forever is fine, 16.002 A for more than 1 s trips */
    bm_init(&m, &c, &o); (void)bm_start(&m, &c, &o, 5000);
    for (t = 5100; t < 15000; t += 100) CHECK(chg_ctl_oc(&c, &o, 8000, t) == 0 && c.on, "16000 mA is not an over-current (t %u)", t);
    CHECK(c.ibat_ma == 16000, "ibat_ma %d", c.ibat_ma);
    for (t = 20000; t <= 21000; t += 100) CHECK(chg_ctl_oc(&c, &o, 8001, t) == 0 && c.on, "over-current for %u ms: not yet", t - 20000);
    CHECK(c.oc_ms == 1000u, "oc_ms %u", c.oc_ms);
    from = m.n; CHECK(chg_ctl_oc(&c, &o, 8001, 21100) == 1, "over-current for 1100 ms trips");
    CHECK(ev_is(&m, from, 2, ex2) && !c.on && c.oc_latch && c.reason == CHG_R_OC && m.bad == 0 && (chg_ctl_state(&c) & CHG_S_OC), "over-current: PC0 LOW then 0x02, latched");
    /* a dip below the limit restarts the 1 s window */
    bm_init(&m, &c, &o); (void)bm_start(&m, &c, &o, 5000);
    for (t = 6000; t < 6900; t += 100) (void)chg_ctl_oc(&c, &o, 9000, t);
    (void)chg_ctl_oc(&c, &o, 100, 6900);
    CHECK(c.oc_ms == 0u && c.on, "dip resets the over-current window");
    for (t = 7000; t <= 7900; t += 100) (void)chg_ctl_oc(&c, &o, 9000, t);
    CHECK(c.on, "900 ms over the limit after the dip: still charging");
    /* negative readings (sign convention) count by magnitude */
    bm_init(&m, &c, &o); (void)bm_start(&m, &c, &o, 5000);
    for (t = 6000; t <= 7200; t += 100) (void)chg_ctl_oc(&c, &o, -9000, t);
    CHECK(!c.on && c.oc_latch, "|IBAT| over the limit trips whatever the sign");
    /* latched: no restart although every condition holds, until the latch is cleared (cmd 0 / 8) */
    from = m.n;
    for (t = 8000; t < 20000; t += 10) { in = sin_ok(t); chg_ctl_step(&c, &o, &in); }
    CHECK(m.n == from && !c.on, "over-current latch: no automatic re-enable");
    chg_ctl_clear_latch(&c);
    in = sin_ok(20000); chg_ctl_step(&c, &o, &in);
    CHECK(c.on && m.sc2 == 0x03 && m.bad == 0, "latch cleared: charging again");
    /* IBAT is only judged while charging */
    bm_init(&m, &c, &o);
    CHECK(chg_ctl_oc(&c, &o, 30000, 1000) == 0 && chg_ctl_oc(&c, &o, 30000, 3000) == 0 && !c.oc_latch, "no over-current latch while not charging");
}

static void test_no_auto_reenable(void)
{
    bm_t m; chg_ctl_t c; chg_ops_t o; chg_step_in_t in; uint32_t t, stop_t = 0, w03 = 0; int from;
    chg_in_t ci;

    /* OV: the AFE clears CHG_ON and latches SYS_STAT OV (bit 2): charging stops at the poll and does not come back while the bit persists, however long */
    bm_init(&m, &c, &o); (void)bm_start(&m, &c, &o, 5000);
    ci = good(); ci.sys_stat = 0x04; m.sc2 = 0x02;
    from = m.n;
    for (t = 5100; t < 65100; t += 10) {
        in = sin_ok(t); in.mask = chg_block_mask(&ci); in.sys_stat = ci.sys_stat; in.sc2 = m.sc2; in.poll = (t % 100) == 0;
        chg_ctl_step(&c, &o, &in);
        if (!stop_t && !c.on) stop_t = t;
    }
    for (int i = from; i < m.n; i++) if (m.log[i].ev == EV_WR && m.log[i].v == 0x03) w03++;
    CHECK(!c.on && stop_t == 5100u && w03 == 0u && m.sc2 == 0x00 && !m.ce_en && m.bad == 0, "OV persists for 60 s: stopped at the first poll (t %u), 0x03 writes %u, SYS_CTRL2 0x%02X", stop_t, w03, m.sc2);
    CHECK_EV(&m, from, {EV_PC0_L, 0}, {EV_WR, 0x00});

    /* the condition clears (host cleared SYS_STAT and set DSG again): charging resumes, but not before the 1 s hold-off and only through the full sequence */
    ci = good(); m.sc2 = 0x02; from = m.n; stop_t = c.stops ? 5100u : 0u;
    for (t = 65100; t < 70000; t += 10) {
        in = sin_ok(t); in.mask = chg_block_mask(&ci); in.sc2 = m.sc2; in.poll = (t % 100) == 0;
        chg_ctl_step(&c, &o, &in);
        if (c.on) break;
    }
    CHECK(c.on && m.sc2 == 0x03 && m.bad == 0, "re-enabled once the fault is gone");
    CHECK_EV(&m, from, {EV_PC0_L, 0}, {EV_WR, 0x03}, {EV_RD, 0}, {EV_PC0_H, 0});

    /* a cell reaches 4150 mV: PC0 LOW / CHG_ON off at once; the cell relaxes below the limit within 200 ms: restart only 1 s after the stop */
    bm_init(&m, &c, &o); (void)bm_start(&m, &c, &o, 5000);
    ci = good(); ci.max_cell_mv = 4150;
    in = sin_ok(6000); in.mask = chg_block_mask(&ci); in.sc2 = 0x03; chg_ctl_step(&c, &o, &in);
    CHECK(!c.on && c.reason == CHG_R_BLOCK && m.sc2 == 0x02, "cell 4150 mV: stopped");
    ci.max_cell_mv = 4100; from = m.n;
    for (t = 6010; t < 6990; t += 10) { in = sin_ok(t); in.mask = chg_block_mask(&ci); in.sc2 = 0x02; chg_ctl_step(&c, &o, &in); }
    CHECK(m.n == from && !c.on && (chg_ctl_state(&c) & CHG_S_HOLD), "no restart inside the hold-off");
    in = sin_ok(7000); in.mask = chg_block_mask(&ci); chg_ctl_step(&c, &o, &in);
    CHECK(c.on && m.sc2 == 0x03 && m.bad == 0, "restart 1 s after the stop");
}

static void test_ibat_read(void)
{
    u1m_t m; chg_t c; chg_bus_t b;
    new_dev(&m, &c, &b);
    m.reg[0x2F] = 0xE8; m.reg[0x30] = 0x03;          /* 1000 -> 2.0 A */
    CHECK(chg_ibat_read(&c, &b) == 1 && c.ibat == 1000 && m.wr_n == 0, "IBAT read %d", c.ibat);
    m.reg[0x2F] = 0x18; m.reg[0x30] = 0xFC;          /* -1000 */
    CHECK(chg_ibat_read(&c, &b) == 1 && c.ibat == -1000, "negative IBAT %d", c.ibat);
    m.nack_reg = 0x30;
    CHECK(chg_ibat_read(&c, &b) == 0 && c.nack_cnt == 1, "IBAT read NACK");
}

int main(void)
{
    test_sequence();
    test_failures();
    test_v31();
    test_v32();
    test_v59();
    test_gating();
    test_sc2_whitelist();
    test_start_sequence();
    test_exit_paths();
    test_no_auto_reenable();
    test_ibat_read();
    printf("test_chg: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
