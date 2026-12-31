/* Board-level scenarios: the real main.c (+ pd.c + pd_phy.c for v12) runs against sim.c.
 * Usage: board12 all | board12 fuzz N | board12 one NAME [trace] | board12 diff | board11 diff
 * Each scenario runs in its own forked process (fresh firmware statics); results come back through a pipe. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/wait.h>
#include "sim.h"
#include "prod.h"
#include <math.h>

#define MAGIC 0x12C5CA16u
#define O_CMD 0x08u
#define O_STAGE 0x1Cu
#define O_FAULT 0x20u
#define O_ILIM 0xB8u
#define O_TCCMD 0xB0u
#define PORT(p) (0xE0u + (uint32_t)(p) * 0xA0u)
#define O_PSTATE(p) (PORT(p) + 0x00u)
#define O_PFAULT(p) (PORT(p) + 0x3Cu)
#define O_EXT_PFN(p) (0x2C0u + (uint32_t)(p) * 0x20u)
#define O_EXT2_CONSEC(p) (0x300u + (uint32_t)(p) * 0x20u + 0x04u)
#define O_EXT2_LATCH(p) (0x300u + (uint32_t)(p) * 0x20u + 0x08u)
#define O_EXT2_LAST(p) (0x300u + (uint32_t)(p) * 0x20u + 0x0Cu)
#define O_EXT2_ERECOV(p) (0x300u + (uint32_t)(p) * 0x20u + 0x10u)
#define O_EXT2_HOLD(p) (0x300u + (uint32_t)(p) * 0x20u + 0x14u)
#define O_DETACH_N(p) (PORT(p) + 0x38u)
#define O_PD 0x380u
#define O_PDP(p) (0x3C0u + (uint32_t)(p) * 0x80u)
#define PS_UNATT 1u
#define PS_ON 6u
#define PS_PFAULT 8u
#define PS_ERECOV 9u
#define PS_PDTRANS 10u

static int res_fd = -1;
static const char *cur_name;

/* ---------------- common scenario driver ---------------- */
static struct {
    int ph, pd_off, no_attach, ports, max5, ilim, hr_max;
    uint32_t maxmv;                   /* v14: != 0: written to pd.max_mv (0x388) at boot */
    int act_mv;                       /* v14: contract voltage the t_act actions wait for (0 = 9000) */
    uint64_t t_dsg, t_att, attach_delay_ms;
    uint64_t act_ms; int act_done;   /* generic one-shot action time relative to the 9 V contract (or attach) */
    int act;                          /* scenario-specific action id */
    int detach_ev; int detach_k;      /* detach k ms after an event */
    int stage2;
    uint32_t bw_off[2], bw_val[2];    /* v20: up to two extra RAM words written at boot (offset, value; offset 0 = unused) */
    int keepmask;                     /* the scenario wrote 0x4C0 itself: the legacy default must not overwrite it */
    int v22;                          /* v22 defaults (mask 0, fpwm 1, no start-up limit) instead of the v17..v21 ones the older scenarios assert (mask 2, fpwm 0, ilim_start 40 / 200 ms) */
    int ils0;                         /* v20: 1 = ilim_start (0x500) written 0 at boot: the v16 / v17 IOUT_LIMIT write sequences are checked without the start-up limit */
} S;
static uint64_t T(void) { return sim_us() / 1000ull; }
static int v33_keep_prod;
static void (*tick_inner)(void);
static void tick_gate(void)
{
#ifndef FW11
    if (!v33_keep_prod && ram_r32(4) >= 33u) ram_w32(0x890u, 0);   /* mailbox tests: drop prod_en as soon as version is visible, including boot delays before MAGIC */
#endif
    if (tick_inner) tick_inner();
}
static void common_tick(void)
{
    if (S.ph == 0 && ram_r32(0) == MAGIC) {
#ifndef FW11
        if (S.pd_off) ram_w32(O_PD + 0x00u, 0);
        if (S.max5) ram_w32(O_PD + 0x08u, 5000);
        if (S.maxmv) ram_w32(O_PD + 0x08u, S.maxmv);
        if (S.hr_max) ram_w32(O_PD + 0x14u, (uint32_t)S.hr_max);
#endif
        if (S.ilim) ram_w32(O_ILIM, (uint32_t)S.ilim);
#ifndef FW11
        if (!S.v22 && ram_r32(4) >= 22u) { if (!S.keepmask) ram_w32(0x4C0u, 2u); ram_w32(0x6E0u, 0u); ram_w32(0x500u, 40u); ram_w32(0x504u, 200u); }
#endif
        if (S.ils0) ram_w32(0x500u, 0u);
        for (int i = 0; i < 2; i++) if (S.bw_off[i]) ram_w32(S.bw_off[i], S.bw_val[i]);
        ram_w32(O_CMD, 4); S.ph = 1;
    }
    if (S.ph == 1 && ram_r32(O_STAGE) == 4u) { ram_w32(O_TCCMD, S.ports ? (uint32_t)S.ports : (1u << SP.sink_port)); S.ph = 2; S.t_dsg = T(); }
    if (S.ph == 2 && T() >= S.t_dsg + (S.attach_delay_ms ? S.attach_delay_ms : 300u)) { if (!S.no_attach) sink_attach(); S.ph = 3; S.t_att = T(); }
}
static void send_result(void)
{
    char b[160];
    int n = snprintf(b, sizeof b, "%ld %ld\n", sim_checks, sim_fails);
    if (res_fd >= 0) { ssize_t w = write(res_fd, b, (size_t)n); (void)w; }
}
#define CHECK(c, ...) sim_check((c), __VA_ARGS__)
static int log_find(uint16_t code, int from) { for (uint32_t i = (uint32_t)from; i < SK.log_n && i < 256u; i++) if (SK.log[i] == code) return (int)i; return -1; }
static uint64_t first_hv_ref_us(int p) { for (uint32_t i = 0; i < ref_log_n && i < 512u; i++) if (ref_log[i].port == p && ref_log[i].ref > 0x1A4u) return ref_log[i].t_us; return 0; }

static void expect_safe_common(void)
{
#ifndef FW11
    CHECK(ram_r32(O_PD + 0x38u) == 0u, "HardFault count %u", ram_r32(O_PD + 0x38u));
#endif
    CHECK(ram_r32(O_FAULT) == 0u, "global fault %u", ram_r32(O_FAULT));
}
static void expect_contract(int mv)
{
    int p = SP.sink_port;
    expect_safe_common();
    CHECK(SK.contract_mv == mv, "sink contract %d mV, expected %d", SK.contract_mv, mv);
    CHECK(SK.psrdy_badv == 0, "PS_RDY with VBUS outside vSrcNew");
    CHECK(SK.proto_err == 0, "sink saw %u protocol errors", SK.proto_err);
    CHECK(ram_r32(O_PSTATE(p)) == PS_ON, "port state %u, expected PS_ON", ram_r32(O_PSTATE(p)));
    double v = sim_vbus(p), lo = mv * 0.95 / 1000.0, hi = mv * 1.05 / 1000.0;   /* vSrcNew +-5 % (v14: 5 / 9 / 15 / 20 V) */
    CHECK(v >= lo && v <= hi, "VBUS %.3f V not in [%.2f, %.2f]", v, lo, hi);
    CHECK(SK.gcrc_lat_max_us <= 195u, "GoodCRC turnaround %u us > tTransmit 195 us", SK.gcrc_lat_max_us);
#ifndef FW11
    CHECK(ram_r32(O_PDP(p) + 0x08u) == (uint32_t)mv, "RAM pdp.contract_mv %u", ram_r32(O_PDP(p) + 0x08u));
    CHECK(ram_r32(O_PDP(p)) == 8u, "PE state %u, expected READY(8)", ram_r32(O_PDP(p)));
#endif
    CHECK(sim_tps_ref(p) == (mv == 20000 ? 0x780u : mv == 15000 ? 0x58Bu : mv == 9000 ? 0x334u : 0x1A4u), "TPS REF 0x%x for %d mV", sim_tps_ref(p), mv);
}
static void expect_order_n(int npdo);
static void expect_order_9v(void) { expect_order_n(2); }
static void expect_order_n(int npdo)
{
    int p = SP.sink_port;
    int ic = log_find(0x201, 0), ir = log_find(0x802, ic < 0 ? 0 : ic), ia = log_find(0x103, ir < 0 ? 0 : ir), ip = log_find(0x106, ia < 0 ? 0 : ia);
    CHECK(ic >= 0 && ir > ic && ia > ir && ip > ia, "message order caps %d request %d accept %d ps_rdy %d", ic, ir, ia, ip);
    if (!(ic >= 0 && ir > ic && ia > ir && ip > ia)) return;
    uint64_t th = first_hv_ref_us(p);
    CHECK(th != 0, "no REF write above 0x1A4");
    CHECK(th >= SK.t_accept_gcrc_us + 25000ull, "first 9 V REF write %llu us < Accept GoodCRC %llu us + tSrcTransition 25 ms", (unsigned long long)th, (unsigned long long)SK.t_accept_gcrc_us);
    /* tSrcTransition (25..35 ms, PD 3.x Table 7-22): the 25 ms minimum is the safety rule (never earlier, checked above and by the REF gate). A later start is harmless for the sink
     * (it only waits for PS_RDY, tPSTransition 450 ms); the main loop is blocked for ~11 ms by the 100 ms do_pass() housekeeping (BQ76920 cells + PROTECT), which can land in the window:
     * v17 (2ef2427) with a 310 / 320 / 410 / 420 ms attach delay starts 0.4 ms late, v18 phase 1.4 ms late. Upper bound = 35 ms + one do_pass() stall (12 ms). */
    CHECK(th <= SK.t_accept_gcrc_us + 47000ull, "first 9 V REF write later than 47 ms (35 ms + one 100 ms housekeeping pass) after the Accept GoodCRC (%llu)", (unsigned long long)(th - SK.t_accept_gcrc_us));
    CHECK(SK.t_psrdy_us > th, "PS_RDY before the voltage change");
    CHECK(SK.t_psrdy_us - SK.t_accept_gcrc_us < 450000ull, "Accept -> PS_RDY %llu us >= tPSTransition min 450 ms", (unsigned long long)(SK.t_psrdy_us - SK.t_accept_gcrc_us));
    CHECK(SK.log_t[ia] - SK.log_t[ir] <= 15000ull, "Request -> Accept %llu us > tReceiverResponse 15 ms", (unsigned long long)(SK.log_t[ia] - SK.log_t[ir]));
    CHECK(SK.first_caps_ms_max <= 250u, "vSafe5V -> first Source_Capabilities %u ms > tFirstSourceCap 250 ms", SK.first_caps_ms_max);
    static const uint32_t want[4] = { 0x0001912Cu, 0x0002D12Cu, 0x0004B12Cu, 0x0006412Cu };
    CHECK(SK.ncaps == npdo, "Source_Capabilities %d PDOs, expected %d", SK.ncaps, npdo);
    for (int i = 0; i < npdo && i < SK.ncaps; i++) CHECK(SK.caps[i] == want[i], "PDO %d = %08x, expected %08x", i + 1, SK.caps[i], want[i]);
}

/* ---------------- scenarios ---------------- */
typedef struct { const char *name; void (*setup)(int); void (*tick)(void); void (*end)(void); uint64_t end_ms; int arg; } scen_t;
static int ARG;

static void t_plain(void) { common_tick(); }
static void s_plain(int a) { (void)a; }
static void e_c9(void) { expect_contract(9000); expect_order_9v(); CHECK(SK.hr_rx == 0 && SK.hr_tx == 0 && SK.retries == 0 && SK.sr_rx == 0, "hr %u/%u retries %u sr %u", SK.hr_rx, SK.hr_tx, SK.retries, SK.sr_rx); CHECK(SK.caps_rx == 1, "caps sent %u times", SK.caps_rx); }
static void s_cc2(int a) { (void)a; SP.sink_cc = 2; }
static void s_j2(int a) { (void)a; SP.sink_port = 0; }
static void s_both(int a) { (void)a; S.ports = 3; }
static void s_isr(int a) { (void)a; SP.tim_cost_us = 60; SP.ucpd_cost_us = 8; }
static void s_paysz(int a) { (void)a; SP.rx_paysz_extra = 4; }
static void s_gain(int a) { SP.gain_err[SP.sink_port] = a ? -0.03 : 0.0148; }
static void s_slowsink(int a) { (void)a; SP.sink_gcrc_delay_us = 150; SP.sink_resp_delay_us = 9000; }
static void s_rev2(int a) { (void)a; SP.sink_rev = 2; }
static void e_rev2(void) { expect_contract(9000); CHECK(SK.rev_neg == 2, "rev %d", SK.rev_neg); }

static void s_c5(int a) { (void)a; SP.sink_req_pos = 1; }
static void e_c5(void) { expect_contract(5000); CHECK(first_hv_ref_us(SP.sink_port) == 0, "REF went above 0x1A4 in a 5 V contract"); }
static void s_max5(int a) { (void)a; S.max5 = 1; }
static void e_max5(void) { expect_contract(5000); CHECK(SK.ncaps == 1 && SK.caps[0] == 0x0001912Cu, "max_mv 5000: %d PDOs", SK.ncaps); CHECK(first_hv_ref_us(SP.sink_port) == 0, "REF above 0x1A4"); }

static void s_badrdo(int a)
{
    if (a == 0) SP.sink_rdo_override = (3u << 28) | (300u << 10) | 300u;        /* object position 3 does not exist */
    if (a == 1) SP.sink_rdo_override = (2u << 28) | (350u << 10) | 350u;        /* 3.5 A > 3 A PDO maximum */
    if (a == 2) SP.sink_rdo_override = (0u << 28) | (100u << 10) | 100u;        /* position 0 */
    if (a == 3) SP.sink_rdo_override = (7u << 28) | (100u << 10) | 100u;        /* position 7 */
    if (a == 4) SP.sink_rdo_override = (1u << 28) | (301u << 10) | 301u;        /* 3.01 A on the 5 V PDO */
}
static void e_badrdo(void)
{
    expect_safe_common();
    CHECK(SK.reject_rx >= 1, "no Reject for an invalid Request (rejects %u accepts %u)", SK.reject_rx, SK.accept_rx);
    CHECK(SK.accept_rx == 0, "invalid Request was Accepted");
    CHECK(first_hv_ref_us(SP.sink_port) == 0, "REF above 0x1A4 after an invalid Request");
    CHECK(sim_vbus(SP.sink_port) < 5.6, "VBUS %.2f", sim_vbus(SP.sink_port));
}

static void s_nopd(int a) { (void)a; SP.sink_no_pd = 1; }
static void e_nopd(void)
{
    int p = SP.sink_port;
    expect_safe_common();
    CHECK(ram_r32(O_PSTATE(p)) == PS_ON, "non-PD sink: port state %u", ram_r32(O_PSTATE(p)));
    CHECK(sim_vbus(p) > 4.75 && sim_vbus(p) < 5.25, "non-PD sink VBUS %.2f", sim_vbus(p));
    CHECK(first_hv_ref_us(p) == 0, "REF above 0x1A4");
#ifndef FW11
    uint32_t c = ram_r32(O_PDP(p) + 0x14u) & 0xFFu;
    CHECK(c >= 50u, "caps counter %u < nCapsCount 50", c);
    CHECK(ram_r32(O_PDP(p)) == 17u || ram_r32(O_PDP(p)) == 1u || ram_r32(O_PDP(p)) == 2u, "PE state %u after nCapsCount", ram_r32(O_PDP(p)));
#endif
}

static void s_drop(int a)
{
    if (a == 0) { SP.sink_drop_gcrc = 3; SP.sink_drop_type = 0x101; }   /* three Source_Capabilities attempts */
    if (a == 1) { SP.sink_drop_gcrc = 1; SP.sink_drop_type = 3; }       /* one Accept */
    if (a == 2) { SP.sink_drop_gcrc = 3; SP.sink_drop_type = 3; }       /* the Accept and both retries: Soft_Reset */
    if (a == 3) { SP.sink_drop_gcrc = 3; SP.sink_drop_type = 6; }       /* PS_RDY + retries: Hard Reset */
    if (a == 4) { SP.sink_drop_gcrc = 2; SP.sink_drop_type = 6; }       /* PS_RDY + one retry */
}
static void e_drop(void)
{
    expect_contract(S.act_mv ? S.act_mv : 9000);
    CHECK(SP.sink_drop_gcrc == 0, "drops left %d", SP.sink_drop_gcrc);
    if (ARG == 2) CHECK(SK.sr_rx >= 1, "no Soft_Reset after the Accept failed (sr %u)", SK.sr_rx);
    if (ARG == 3) { CHECK(SK.hr_rx >= 1, "no Hard Reset after PS_RDY failed"); CHECK(SK.hr_off_ms_min >= 660u, "VBUS off %u ms < tSrcRecover 660 ms", SK.hr_off_ms_min); }
    uint64_t th = first_hv_ref_us(SP.sink_port);
    CHECK(th != 0, "never raised");
}

/* actions in READY at 9 V */
static uint64_t t_c9;
static void t_act(void)
{
    common_tick();
    if (!t_c9 && SK.contract_mv == (S.act_mv ? S.act_mv : 9000)) t_c9 = T();
    if (t_c9 && !S.act_done && T() >= t_c9 + 300u) {
        S.act_done = 1;
        switch (S.act) {
        case 1: sink_send_ctrl(13); break;              /* Soft_Reset */
        case 2: sink_send_hard_reset(); break;          /* Hard Reset */
        case 3: sink_send_ctrl(17); break;              /* Get_Source_Cap_Extended: Not_Supported */
        case 4: sink_send_ctrl(18); break;              /* Get_Status */
        case 5: sink_send_ctrl(7); break;               /* Get_Source_Cap */
        case 6: SP.sink_req_pos = 1; sink_send_ctrl(7); break;   /* -> 5 V */
        case 7: { uint32_t o = 0x12345678u; sink_send_data(6, &o, 1); break; }   /* Alert */
        case 8: { uint32_t o[2] = {0x00000004u, 0}; sink_send_raw((uint16_t)(0x8000u | (1u << 12) | (2u << 6) | 0x01u), o, 1); break; }   /* extended Source_Capabilities_Extended chunk */
        case 9: sink_send_ctrl(9); break;               /* DR_Swap */
        case 10: sink_send_ctrl(10); break;             /* PR_Swap */
        case 11: sink_send_ctrl(11); break;             /* VCONN_Swap */
        case 12: sink_send_ctrl(3); break;              /* unexpected Accept */
        case 13: { SP.i_extra_ma = 1500; break; }       /* 4 A: TPS 3 A limit */
        case 14: { SP.i_extra_ma = 2600; break; }       /* 5.1 A with ilim 5 A: TCPP02 OCP */
        case 15: { uint32_t rdo = (2u << 28) | (300u << 10) | 300u; sink_send_data(2, &rdo, 1); break; }   /* unsolicited Request in READY */
        case 16: sink_send_ctrl(8); break;              /* Get_Sink_Cap (source must answer Not_Supported in PD3) */
        case 17: { SP.i_extra_ma = 2000; break; }       /* v14: 4.5 A at 20 V with ilim 80 (4.0 A) */
        default: break;
        }
    }
}
static void s_act(int a) { S.act = a; }
static void e_sr(void) { expect_contract(S.act_mv ? S.act_mv : 9000); CHECK(SK.sr_tx == 1, "soft reset tx %u", SK.sr_tx); CHECK(SK.hr_rx == 0 && SK.hr_tx == 0, "hard reset after soft reset"); CHECK(SK.caps_rx >= 2, "no new caps after soft reset"); }
#define EXPMV (S.act_mv ? S.act_mv : 9000)
static void e_hr(void)
{
    expect_contract(EXPMV);
    CHECK(SK.hr_tx == 1, "hr tx %u", SK.hr_tx);
    CHECK(SK.hr_off_ms_min >= 660u && SK.hr_off_ms_min <= 1100u, "VBUS off %u ms not in tSrcRecover 660..1000 (+100)", SK.hr_off_ms_min);
    CHECK(SK.hr_turnon_ms_max <= 275u, "tSrcTurnOn %u ms > 275 ms", SK.hr_turnon_ms_max);
}
static void e_ns(void) { expect_contract(9000); CHECK(SK.ns_rx >= 1, "no Not_Supported (ns %u reject %u)", SK.ns_rx, SK.reject_rx); CHECK(SK.hr_rx == 0 && SK.sr_rx == 0, "reset after unsupported message"); }
static void s_rev2_act(int a) { SP.sink_rev = 2; S.act = a; }
static void e_rev2_ns(void) { expect_contract(9000); CHECK(SK.reject_rx >= 1, "PD2: no Reject for an unsupported message"); }
static void e_gsc(void) { expect_contract(9000); CHECK(SK.caps_rx == 2 && SK.psrdy_ok == 2, "caps %u ps_rdy %u", SK.caps_rx, SK.psrdy_ok); CHECK(SK.hr_rx == 0, "hard reset"); }
static void e_9to5(void) { expect_contract(5000); CHECK(SK.psrdy_ok == 2, "ps_rdy %u", SK.psrdy_ok); }
static void e_unexp(void) { expect_safe_common(); CHECK(SK.contract_mv == 9000 || SK.hr_rx >= 1 || SK.sr_rx >= 1, "unexpected message not handled"); CHECK(SK.contract_mv == 9000 ? sim_vbus(SP.sink_port) > 8.5 : 1, "VBUS"); }
static void e_drswap(void) { expect_contract(9000); CHECK(SK.reject_rx + SK.ns_rx >= 1, "DR/PR/VCONN swap not refused"); }
static void s_ocp(int a) { S.act = a; if (a == 14) S.ilim = 100; if (a == 13) S.ilim = 60; }   /* v14: 13 keeps the v13 meaning (3 A TPS limit) */
static void e_ocp(void)
{
    int p = SP.sink_port;
    CHECK(ram_r32(O_FAULT) == 0u, "global fault %u (port fault expected)", ram_r32(O_FAULT));
    CHECK(ram_r32(O_EXT_PFN(p)) >= 1u, "no port fault after overload");
    uint32_t lc = ram_r32(O_EXT2_LAST(p));
    if (S.act == 14) { CHECK(sim_tcpp_trips(p) >= 1u, "TCPP02 OCP never tripped"); CHECK(lc == 26u || lc == 31u || lc == 32u, "TCPP02 OCP: last port fault %u", lc); }
    else if (S.act == 17) CHECK(lc == 20u || lc == 32u || lc == 16u || lc == 37u || lc == 26u || lc == 31u, "20 V overload: last port fault %u", lc);
    else CHECK(lc == 20u || lc == 32u || lc == 16u || lc == 37u || lc == 31u, "TPS limit: last port fault %u", lc);   /* v20: 31 = F_TC_VBUS_RISE: the restart into the overload is held to the 2 A start-up limit, VBUS never reaches 4.5 V */
    uint32_t st = ram_r32(O_PSTATE(p));
    CHECK(st != PS_PFAULT && ram_r32(O_EXT2_LATCH(p)) == 0u, "overload persists: port state %u latched %u, v22: recoverable faults never latch PS_PFAULT", st, ram_r32(O_EXT2_LATCH(p)));
    CHECK(ram_r32(O_EXT_PFN(p)) >= 2u, "only %u port faults: the retries did not continue", ram_r32(O_EXT_PFN(p)));
    if (st == PS_ERECOV) CHECK(sim_vbus(p) < 0.8 && !sim_tps_en(p) && !sim_gate(p), "port not off in ErrorRecovery: VBUS %.2f EN %d gate %d", sim_vbus(p), sim_tps_en(p), sim_gate(p));
#ifndef FW11
    CHECK(ram_r32(O_PD + 0x38u) == 0u, "HardFault");
#endif
}
static void s_hrflood(int a) { (void)a; S.hr_max = 5; }
static int hr_sent;
static void t_hrflood(void)
{
    common_tick();
    if (S.ph == 3 && SK.contract_mv == 9000 && hr_sent < 8 && T() > S.act_ms + 200u) { sink_send_hard_reset(); hr_sent++; S.act_ms = T(); }
}
static void e_hrflood(void)
{
    int p = SP.sink_port;
    expect_safe_common();
    CHECK(hr_sent >= 5, "only %d hard resets were sent", hr_sent);
#ifndef FW11
    uint32_t pe = ram_r32(O_PDP(p));
    CHECK(pe == 17u || SK.contract_mv == 9000 || ram_r32(O_PSTATE(p)) == PS_ERECOV || ram_r32(O_PSTATE(p)) == PS_UNATT, "after the hard-reset flood: PE %u port %u", pe, ram_r32(O_PSTATE(p)));
#endif
}
static void s_pdoff(int a) { (void)a; S.pd_off = 1; }
static void e_pdoff(void)
{
    int p = SP.sink_port;
    expect_safe_common();
    CHECK(SK.caps_rx == 0 && SK.gcrc_rx == 0, "pd.enable = 0 but the source sent PD traffic");
    CHECK(ram_r32(O_PSTATE(p)) == PS_ON && sim_vbus(p) > 4.75 && sim_vbus(p) < 5.25, "pd off: port %u VBUS %.2f", ram_r32(O_PSTATE(p)), sim_vbus(p));
#ifndef FW11
    CHECK(ram_r32(O_PD + 0x1Cu) == 0u && ram_r32(O_PD + 0x20u) == 0u, "ISRs ran with pd.enable = 0");
#endif
}

/* detach sweep: detach k ms after attach (time sweep) or k ms after an event */
static void t_detach(void)
{
    common_tick();
    if (S.ph != 3 || S.act_done) return;
    int fire = 0;
    if (S.detach_ev == 0) fire = T() >= S.t_att + (uint64_t)S.detach_k;
    else if (S.detach_ev == 1 && SK.accept_rx >= 1) { if (!S.act_ms) S.act_ms = T(); fire = T() >= S.act_ms + (uint64_t)S.detach_k; }
    else if (S.detach_ev == 2 && SK.caps_rx >= 1) { if (!S.act_ms) S.act_ms = T(); fire = T() >= S.act_ms + (uint64_t)S.detach_k; }
    if (fire) { sink_detach(); S.act_done = 1; S.act_ms = T(); }
    S.stage2 = 0;
}
static void e_detach(void)
{
    int p = SP.sink_port;
    expect_safe_common();
    CHECK(S.act_done, "detach never fired");
    CHECK(sim_vbus(p) < 0.8, "VBUS %.2f V after detach", sim_vbus(p));
    CHECK(!sim_tps_en(p) && !sim_gate(p), "TPS EN %d gate %d after detach", sim_tps_en(p), sim_gate(p));
    CHECK(ram_r32(O_PSTATE(p)) == PS_UNATT, "port state %u after detach", ram_r32(O_PSTATE(p)));
}

/* ---------------- fuzz ---------------- */
static uint32_t fz;
static uint32_t rnd(void) { fz ^= fz << 13; fz ^= fz >> 17; fz ^= fz << 5; return fz; }
static uint64_t fz_next;
static void s_fuzz(int a)
{
    fz = 0x9E3779B9u ^ (uint32_t)a * 2654435761u; if (!fz) fz = 1;
    SP.seed = (uint32_t)a + 1u;
    SP.sink_cc = 1 + (int)(rnd() & 1u); SP.sink_rev = (rnd() & 3u) == 0 ? 2 : 3;
    SP.tim_cost_us = 10 + (int)(rnd() % 60u); SP.ucpd_cost_us = 2 + (int)(rnd() % 8u);
    SP.sink_gcrc_delay_us = 20 + (int)(rnd() % 150u); SP.sink_resp_delay_us = 500 + (int)(rnd() % 20000u);
    SP.gain_err[1] = ((int)(rnd() % 61u) - 30) / 1000.0;
    SP.adc_noise_lsb = (int)(rnd() % 4u);
    if ((rnd() & 3u) == 0) S.pd_off = 0;
    { static const uint32_t mm[4] = { 0u, 15000u, 20000u, 5000u }; S.maxmv = mm[rnd() & 3u]; SP.sink_max_mv = (rnd() & 1u) ? 20000 : 9000; }   /* v14 */
    if ((rnd() & 7u) == 0) SP.rx_paysz_extra = 4;
    S.attach_delay_ms = 100 + rnd() % 400u;
    fz_next = 0;
}
static void t_fuzz(void)
{
    common_tick();
    if (S.ph != 3) return;
    if (!fz_next) fz_next = T() + 200u + rnd() % 400u;
    if (T() < fz_next) return;
    fz_next = T() + 5u + rnd() % 300u;
    uint32_t r = rnd() % 100u;
    if (r < 3) { if (SK.att) sink_detach(); else sink_attach(); return; }
    if (!SK.att) { if (r < 30) sink_attach(); return; }
    if (r < 6) { sink_send_hard_reset(); return; }
    if (r < 14) { sink_send_ctrl(13); return; }
    if (r < 24) { sink_send_ctrl((int)(rnd() % 32u)); return; }
    if (r < 34) { uint32_t o[7]; int n = 1 + (int)(rnd() % 7u); for (int i = 0; i < n; i++) o[i] = rnd(); sink_send_data((int)(rnd() % 32u), o, n); return; }
    if (r < 50) { uint32_t pos = rnd() % 6u, ma = rnd() % 400u; uint32_t rdo = (pos << 28) | (ma << 10) | ma | (rnd() & 0x0F000000u); sink_send_data(2, &rdo, 1); return; }
    if (r < 58) { SP.sink_drop_gcrc = (int)(rnd() % 4u); SP.sink_drop_type = (rnd() & 1u) ? 0 : (int)(rnd() % 8u); return; }
    if (r < 66) { SP.sink_req_pos = (int)(rnd() % 6u); SP.sink_req_ma = (rnd() & 1u) ? 0u : rnd() % 3500u; return; }
    if (r < 72) { SP.i_extra_ma = (rnd() & 1u) ? 0u : rnd() % 400u; return; }
    if (r < 80) { sink_send_ctrl(7); return; }
    if (r < 85) { uint16_t h = (uint16_t)rnd(); uint32_t o[7]; for (int i = 0; i < 7; i++) o[i] = rnd(); sink_send_raw_id(h, o, (h >> 12) & 7); return; }
    if (r < 90) { SP.sink_gcrc_delay_us = 20 + (int)(rnd() % 1500u); return; }
}
static void e_fuzz(void)
{
#ifndef FW11
    CHECK(ram_r32(O_PD + 0x38u) == 0u, "HardFault");
#endif
    CHECK(ram_r32(O_FAULT) == 0u || ram_r32(O_FAULT) == 7u || ram_r32(O_FAULT) == 19u, "global fault %u", ram_r32(O_FAULT));
}

/* ---------------- differential (v11 vs v12 with pd.enable = 0): same scenario, hashes compared by run_tests.sh ---------------- */
static void t_diff(void)
{
    common_tick();
    if (S.ph != 3) return;
    if (ARG == 2 && !S.act_done && T() >= S.t_att + 2000u) { sink_detach(); S.act_done = 1; }
    if (ARG == 2 && S.act_done == 1 && T() >= S.t_att + 3000u) { sink_attach(); S.act_done = 2; }
    if (ARG == 3 && !S.act_done && T() >= S.t_att + 2000u) { SP.i_extra_ma = 2000; S.act_done = 1; }
}
static void s_diff(int a)
{
    S.pd_off = 1;
    if (a == 1) SP.sink_port = 0;
    if (a == 2) S.ports = 3;
    if (a == 4) S.no_attach = 1;
    if (a == 5) SP.sink_cc = 2;
}
static void e_diff(void)
{
    uint64_t h = 1469598103934665603ull;
    for (uint32_t o = 0; o < 0x380u; o++) { if (o >= 4 && o < 8) continue; if (o >= 0xB8u && o < 0xBCu) continue; if (o >= 0x56u && o < 0x58u) continue;   /* v15: raw_a[6..7] = BQ PROTECT1/PROTECT2 readback (0x0A / 0x54) */ if (o >= 0x110u && o < 0x114u) continue; if (o >= 0x1B0u && o < 0x1B4u) continue; if (o >= 0x17Cu && o < 0x180u) continue; if (o >= 0x21Cu && o < 0x220u) continue;   /* v15: port t_state_ms and sr_n: boot is ~ms later after the BQ PROTECT writes, both 1 lower */   /* v23: timing-derived diagnostics (pass_count, SYSCFG_CFGR1 snapshot of the arm record 20 ms after the Rp: the other port's UCPD strobe is already set because both ports now arm side by side, UCPD_SR read history vs_seen / sr_and / sr_or of both ports, ext3.pass_ms) and the MODER words of the new NTC pins (PA4..PA6 analog, PD5 output) */ if ((o >= 0x18u && o < 0x1Cu) || (o >= 0x290u && o < 0x294u) || (o >= 0x170u && o < 0x17Cu) || (o >= 0x210u && o < 0x21Cu) || (o >= 0x350u && o < 0x354u) || (o >= 0x370u && o < 0x374u) || (o >= 0x25Cu && o < 0x260u) || (o >= 0x264u && o < 0x268u)) continue;   /* v33: timeout_s boot 0, RCC TIM3/USART1, GPIOB MODER/PUPDR of PB4 PWM and PB5 button */ if ((o >= 0x10u && o < 0x14u) || (o >= 0x224u && o < 0x22Cu) || (o >= 0x260u && o < 0x264u) || (o >= 0x26Cu && o < 0x270u)) continue;   /* v14: version word and g.ilim (boot 80, clamped to 60 with pd.enable = 0: the IOUT_LIMIT I2C byte is in the event hash) */ uint8_t b = (uint8_t)(ram_r32(o & ~3u) >> (8 * (o & 3u))); h ^= b; h *= 1099511628211ull; }
    { const char *dd = getenv("SIM_RAMDIFF"); if (dd) { char fn[200]; snprintf(fn, sizeof fn, "%s.%s", dd, cur_name); FILE *f = fopen(fn, "w"); if (f) { for (uint32_t o = 0; o < 0x380u; o += 4u) fprintf(f, "%03x %08x\n", o, ram_r32(o)); fclose(f); } } }
    if (getenv("SIM_STREAMS")) sim_trace_streams_dump();
    printf("DIFF %s trace %016llx n %llu ram %016llx notime %016llx streams %016llx vbus %.2f\n", cur_name, (unsigned long long)sim_trace_hash(), (unsigned long long)sim_trace_n(), (unsigned long long)h, (unsigned long long)sim_trace_hash_notime(), (unsigned long long)sim_trace_hash_streams(), sim_vbus(SP.sink_port));
}

#define SEC(x) ((uint64_t)(x) * 1000u)

/* ---------------- v13 ---------------- */
/* main loop stalled 350 / 600 ms (> PD_T_PWR_LIMIT 280 ms) from the moment a port enters PS_PDTRANS: the PE times out and hard-resets.
 * Afterwards: no late PS_RDY for the aborted transition, VBUS back through the Hard Reset cycle, a new clean contract. */
static void s_stall(int a) { SP.main_stall_us = a ? (uint32_t)a : 350000u; SP.tim_cost_us = 60; }
static void e_stall(void)
{
    int p = SP.sink_port;
    expect_safe_common();
    CHECK(sim_stall_len_us >= 350000u, "stall %llu us", (unsigned long long)sim_stall_len_us);
    CHECK(SK.hr_rx >= 1, "no Hard Reset after the main loop stalled through the power stage timeout (hr_rx %u)", SK.hr_rx);
    CHECK(SK.psrdy_badv == 0, "PS_RDY with VBUS outside vSrcNew");
    CHECK(SK.proto_err == 0, "sink saw %u protocol errors", SK.proto_err);
    CHECK(SK.contract_mv == 9000, "sink contract %d mV after recovery", SK.contract_mv);
    CHECK(ram_r32(O_PSTATE(p)) == PS_ON, "port state %u after recovery", ram_r32(O_PSTATE(p)));
    CHECK(ram_r32(O_PDP(p)) == 8u, "PE state %u after recovery", ram_r32(O_PDP(p)));
    double v = sim_vbus(p);
    CHECK(v >= 8.55 && v <= 9.45, "VBUS %.3f after recovery", v);
    CHECK(SK.hr_off_ms_min >= 660u, "VBUS off %u ms < tSrcRecover", SK.hr_off_ms_min);
    /* no late PS_RDY / stale accounting: every PS_RDY the sink accepted belongs to one transition the main loop completed */
    CHECK(SK.psrdy_ok == ram_r32(O_PDP(p) + 0x24u), "PS_RDY received %u, transitions completed by main loop %u", SK.psrdy_ok, ram_r32(O_PDP(p) + 0x24u));
    printf("  stall: at %.3f ms for %llu us, hr_rx %u hr_tx %u, psrdy_ok %u, trans_n %u, caps %u\n", sim_stall_at_us / 1000.0, (unsigned long long)sim_stall_len_us,
           SK.hr_rx, SK.hr_tx, SK.psrdy_ok, ram_r32(O_PDP(p) + 0x24u), SK.caps_rx);
}
/* ADC: the realistic model must produce no overrun with the single-channel read, also with long ISRs */
static void s_adcchk(int a) { SP.tim_cost_us = a ? 60 : 25; SP.ucpd_cost_us = a ? 8 : 3; }
static void e_adcchk(void)
{
    expect_contract(9000);
    CHECK(adc_stat_conv > 1000, "ADC conversions %ld", adc_stat_conv);
    CHECK(adc_stat_ovr == 0, "ADC overruns %ld", adc_stat_ovr);
    CHECK(adc_stat_start_ignored == 0 && adc_stat_chselr_ignored == 0, "ADC ignored: ADSTART %ld CHSELR %ld", adc_stat_start_ignored, adc_stat_chselr_ignored);
    printf("  adc: conversions %ld overruns %ld stops %ld\n", adc_stat_conv, adc_stat_ovr, adc_stat_stops);
}

/* ---------------- v14: 15 V / 20 V ---------------- */
static int mv_of_pos(int pos) { return pos == 4 ? 20000 : pos == 3 ? 15000 : pos == 2 ? 9000 : 5000; }
static void print_accept_psrdy(const char *what)
{   /* every Accept -> PS_RDY pair in the sink log (sink receive times) */
    uint64_t ta = 0, mx = 0; int n = 0;
    printf("  %s Accept->PS_RDY ms:", what);
    for (uint32_t i = 0; i < SK.log_n && i < 256u; i++) {
        if (SK.log[i] == 0x103) ta = SK.log_t[i];
        if (SK.log[i] == 0x106 && ta) { uint64_t d = SK.log_t[i] - ta; printf(" %.1f", d / 1000.0); if (d > mx) mx = d; CHECK(d < 450000ull, "Accept -> PS_RDY %llu us >= tPSTransition min 450 ms", (unsigned long long)d); ta = 0; n++; }
    }
    printf("  (max %.1f ms, %d transitions)\n", mx / 1000.0, n);
}
/* contract at 15 / 20 V straight from attach (sink takes the highest PDO <= sink_max_mv) */
static void s_chv(int a)
{
    int mv = a % 100000, mode = a / 100000;   /* mode: 0 J3, 1 J2, 2 ISR 60 us, 3 gain -3 %, 4 slow sink, 5 PD 2.0 sink, 6 both ports armed */
    S.maxmv = (uint32_t)mv; SP.sink_max_mv = 20000;
    if (mode == 1) SP.sink_port = 0;
    if (mode == 2) { SP.tim_cost_us = 60; SP.ucpd_cost_us = 8; }
    if (mode == 3) SP.gain_err[SP.sink_port] = -0.03;
    if (mode == 4) { SP.sink_gcrc_delay_us = 150; SP.sink_resp_delay_us = 9000; }
    if (mode == 5) SP.sink_rev = 2;
    if (mode == 6) S.ports = 3;
}
static void e_chv(void)
{
    int mv = ARG % 100000;
    expect_contract(mv);
    expect_order_n(mv == 20000 ? 4 : mv == 15000 ? 3 : 2);
    CHECK(SK.hr_rx == 0 && SK.hr_tx == 0 && SK.sr_rx == 0, "hr %u/%u sr %u", SK.hr_rx, SK.hr_tx, SK.sr_rx);
    uint32_t tms = ram_r32(O_PDP(SP.sink_port) + 0x1Cu);
    printf("  %d mV: Accept GoodCRC -> first HV REF %.1f ms, Accept GoodCRC -> PS_RDY %.1f ms, main-loop transition %u ms, VBUS at done %u mV, REF 0x%03x\n", mv,
           (first_hv_ref_us(SP.sink_port) - SK.t_accept_gcrc_us) / 1000.0, (SK.t_psrdy_us - SK.t_accept_gcrc_us) / 1000.0, tms, ram_r32(O_PDP(SP.sink_port) + 0x20u), sim_tps_ref(SP.sink_port));
    CHECK(tms < 280u, "main-loop transition %u ms >= PD_T_PWR_LIMIT 280 ms", tms);
}
/* max_mv values: 9000 default with an Anker-like sink, invalid values -> 9000 */
static void s_mxv(int a) { S.maxmv = (uint32_t)a; SP.sink_max_mv = 20000; }
static void e_mxv(void) { expect_contract(9000); expect_order_n(2); CHECK(ram_r32(O_PD + 0x08u) == (uint32_t)ARG || ARG == 0, "pd.max_mv changed by the firmware"); }
/* Requests above max_mv: Reject */
static void s_rejhv(int a) { S.maxmv = a ? 15000u : 0u; SP.sink_rdo_override = a ? ((4u << 28) | (300u << 10) | 300u) : ((3u << 28) | (300u << 10) | 300u); }
/* stepping 9000 -> 15000 -> 20000 -> 9000 with RAM pokes + re-plug (the bench procedure) */
static int stp_k, stp_det, stp_got[4], stp_caps[4]; static uint64_t stp_t;
static void s_step(int a) { (void)a; SP.sink_max_mv = 20000; stp_k = 0; stp_det = 0; stp_t = 0; memset(stp_got, 0, sizeof stp_got); memset(stp_caps, 0, sizeof stp_caps); }
static void t_step(void)
{
    static const uint32_t seq[4] = { 9000u, 15000u, 20000u, 9000u };
    common_tick();
    if (S.ph != 3 || stp_k >= 4) return;
    if (!stp_det) {
        if (SK.contract_mv == (int)seq[stp_k] && !stp_t) stp_t = T();
        if (stp_t && T() >= stp_t + 300u) {
            stp_got[stp_k] = SK.contract_mv; stp_caps[stp_k] = SK.ncaps;
            stp_k++; stp_t = 0;
            if (stp_k < 4) { ram_w32(O_PD + 0x08u, seq[stp_k]); sink_detach(); stp_det = 1; S.act_ms = T(); }
        }
    } else if (T() >= S.act_ms + 1200u) { sink_attach(); stp_det = 0; }
}
static void e_step(void)
{
    static const int want[4] = { 9000, 15000, 20000, 9000 }, wn[4] = { 2, 3, 4, 2 };
    for (int i = 0; i < 4; i++) CHECK(stp_got[i] == want[i] && stp_caps[i] == wn[i], "step %d: contract %d mV with %d PDOs, expected %d mV / %d", i, stp_got[i], stp_caps[i], want[i], wn[i]);
    expect_contract(9000);
    CHECK(SK.hr_rx == 0 && SK.hr_tx == 0, "hard reset during stepping");
    printf("  stepping 9000 -> 15000 -> 20000 -> 9000: contracts %d %d %d %d mV, PDOs %d %d %d %d\n", stp_got[0], stp_got[1], stp_got[2], stp_got[3], stp_caps[0], stp_caps[1], stp_caps[2], stp_caps[3]);
}
/* renegotiation chain in READY: 5 -> 20 -> 5 -> 20 -> 9 -> 15 -> 20 -> 5 (Get_Source_Cap, then the sink requests the next position) */
static const int rn_seq[7] = { 4, 1, 4, 2, 3, 4, 1 };
static int rn_i, rn_tms[8]; static uint64_t rn_t;
static void s_reneg(int a) { S.maxmv = 20000u; SP.sink_max_mv = 20000; SP.sink_req_pos = 1; rn_i = 0; rn_t = 0; memset(rn_tms, 0, sizeof rn_tms); if (a) SP.sink_port = 0; }
static void t_reneg(void)
{
    common_tick();
    if (S.ph != 3 || rn_i >= 7) return;
    int cur = rn_i == 0 ? 1 : rn_seq[rn_i - 1];
    if ((int)SK.psrdy_ok == rn_i + 1 && SK.contract_mv == mv_of_pos(cur) && SK.st == 5 /* SK_READY */) {
        if (!rn_t) { rn_t = T(); rn_tms[rn_i] = (int)ram_r32(O_PDP(SP.sink_port) + 0x1Cu); }
        if (T() >= rn_t + 300u) { SP.sink_req_pos = rn_seq[rn_i]; sink_send_ctrl(7); rn_i++; rn_t = 0; }
    }
}
static void e_reneg(void)
{
    expect_contract(5000);
    CHECK(rn_i == 7 && SK.psrdy_ok == 8u, "chain stopped at step %d (PS_RDY %u)", rn_i, SK.psrdy_ok);
    CHECK(SK.hr_rx == 0 && SK.hr_tx == 0 && SK.sr_rx == 0, "hr %u/%u sr %u", SK.hr_rx, SK.hr_tx, SK.sr_rx);
    rn_tms[7] = (int)ram_r32(O_PDP(SP.sink_port) + 0x1Cu);
    printf("  chain 5>20>5>20>9>15>20>5 main-loop transition ms: %d %d %d %d %d %d %d\n", rn_tms[1], rn_tms[2], rn_tms[3], rn_tms[4], rn_tms[5], rn_tms[6], rn_tms[7]);
    for (int i = 1; i < 8; i++) CHECK(rn_tms[i] > 0 && rn_tms[i] < 280, "transition %d: %d ms", i, rn_tms[i]);
    print_accept_psrdy("chain");
}
/* 20 V -> 5 V with a light / no sink load during the transition (PFM: the TPS cannot pull VBUS down) */
static int dl_done; static uint64_t dl_t;
static void s_downlight(int a) { S.maxmv = 20000u; SP.sink_max_mv = 20000; SP.trans_load_set = 1; SP.i_trans_ma = (uint32_t)a; dl_done = 0; dl_t = 0; }
static void t_downlight(void)
{
    common_tick();
    if (S.ph != 3 || dl_done) return;
    if (SK.contract_mv == 20000 && !dl_t) dl_t = T();
    if (dl_t && T() >= dl_t + 300u) { SP.sink_req_pos = 1; sink_send_ctrl(7); dl_done = 1; }
}
static void e_downlight(void)
{
    expect_contract(5000);
    CHECK(SK.psrdy_badv == 0, "PS_RDY outside vSrcNew");
    printf("  20 -> 5 V, sink load %u mA in the transition: hr_tx %u hr_rx %u psrdy_ok %u last transition %u ms, port faults %u (last %u)\n", SP.i_trans_ma, SK.hr_tx, SK.hr_rx, SK.psrdy_ok,
           ram_r32(O_PDP(SP.sink_port) + 0x1Cu), ram_r32(O_EXT_PFN(SP.sink_port)), ram_r32(O_EXT2_LAST(SP.sink_port)));
    if (ARG == 0) CHECK(ram_r32(O_EXT_PFN(SP.sink_port)) == 0u || ram_r32(O_EXT2_LAST(SP.sink_port)) == 37u, "no-load 20 -> 5 V: unexpected port fault %u", ram_r32(O_EXT2_LAST(SP.sink_port)));
    if (ARG >= 30) CHECK(SK.hr_rx == 0 && SK.hr_tx == 0 && SK.psrdy_ok == 2u, "light load: hr %u/%u psrdy %u", SK.hr_rx, SK.hr_tx, SK.psrdy_ok);
}
/* OVP / UVP thresholds: the ADC is made to read limit +-250 mV for 2 s while the contract is in force */
static int vi_c, vi_kind, vi_on; static uint64_t vi_t, vi_t0; static uint32_t vi_pfn0;
static void s_vinj(int a)
{   /* a = contract mV + kind (0 high-0.25, 1 high+0.25, 2 low+0.25, 3 low-0.25) */
    vi_kind = a % 10; vi_c = a - vi_kind; S.maxmv = 20000u; SP.sink_max_mv = 20000;
    SP.sink_req_pos = vi_c == 20000 ? 4 : vi_c == 15000 ? 3 : 2; vi_on = 0; vi_t = 0; vi_t0 = 0;
}
static void t_vinj(void)
{
    common_tick();
    int p = SP.sink_port;
    if (S.ph != 3) return;
    if (!vi_t0 && SK.contract_mv == vi_c) { vi_t0 = T(); vi_pfn0 = ram_r32(O_EXT_PFN(p)); }
    if (vi_t0 && !vi_on && !vi_t && T() >= vi_t0 + 300u) { vi_on = 1; vi_t = T(); }
    if (vi_on && (SK.contract_mv != vi_c || T() >= vi_t + 2000u)) vi_on = 0;
    if (vi_on) {
        int hi = vi_c == 20000 ? 21600 : vi_c == 15000 ? 17000 : 10200, lo = vi_c == 20000 ? 16700 : vi_c == 15000 ? 12500 : 7500;
        int tgt = vi_kind == 0 ? hi - 250 : vi_kind == 1 ? hi + 250 : vi_kind == 2 ? lo + 250 : lo - 250;
        SP.vbus_adc_off_mv[p] = tgt - (int)(sim_vbus(p) * 1000.0);
    } else SP.vbus_adc_off_mv[p] = 0;
}
static void e_vinj(void)
{
    int p = SP.sink_port;
    expect_safe_common();
    CHECK(vi_t != 0, "injection never started");
    uint32_t pfn = ram_r32(O_EXT_PFN(p)) - vi_pfn0, lc = ram_r32(O_EXT2_LAST(p));
    if (vi_kind == 0 || vi_kind == 2) {
        CHECK(pfn == 0u, "%d mV, reading %s limit: %u port faults (last %u)", vi_c, vi_kind == 0 ? "0.25 V under the high" : "0.25 V over the low", pfn, lc);
        expect_contract(vi_c);
    } else {
        CHECK(pfn >= 1u && lc == (vi_kind == 1 ? 33u : 32u), "%d mV, reading %s limit: port faults %u last %u", vi_c, vi_kind == 1 ? "0.25 V over the high" : "0.25 V under the low", pfn, lc);
        CHECK(SK.psrdy_badv == 0, "PS_RDY outside vSrcNew");
        expect_contract(vi_c);                                     /* the port recovers (ErrorRecovery -> attach -> new contract) once the reading is normal */
    }
    printf("  %d mV kind %d: port faults %u last %u, final contract %d\n", vi_c, vi_kind, pfn, lc, SK.contract_mv);
}
static void s_act20(int a) { S.act = a; S.act_mv = 20000; S.maxmv = 20000u; SP.sink_max_mv = 20000; }
static void s_act15(int a) { S.act = a; S.act_mv = 15000; S.maxmv = 15000u; SP.sink_max_mv = 20000; }
static void s_drop20(int a) { s_drop(a); S.act_mv = 20000; S.maxmv = 20000u; SP.sink_max_mv = 20000; }

/* ---------------- v15 ---------------- */
/* (a) BQ76920 PROTECT1/PROTECT2: written at boot (first do_pass) and read back; mirrored in g.raw_a[6]/[7] (0x56/0x57). */
static void e_bqprot(void)
{
    expect_contract(9000);
    CHECK(sim_bq_reg(6) == 0x0Au, "BQ PROTECT1 0x%02x, expected 0x0A", sim_bq_reg(6));
    CHECK(sim_bq_reg(7) == 0x54u, "BQ PROTECT2 0x%02x, expected 0x54", sim_bq_reg(7));
    CHECK((ram_r32(0x54) >> 16 & 0xFFu) == 0x0Au && (ram_r32(0x54) >> 24 & 0xFFu) == 0x54u, "raw_a[6..7] 0x%08x", ram_r32(0x54));
    printf("  bqprot: PROTECT1 0x%02x PROTECT2 0x%02x raw_a 0x%08x\n", sim_bq_reg(6), sim_bq_reg(7), ram_r32(0x54));
}
/* PROTECT registers do not take the write: readback fails -> pass fails -> F_I2C (7), nothing turns on */
static void s_bqstuck(int a) { (void)a; bq_prot_stuck = 1; S.no_attach = 1; }
static void e_bqstuck(void)
{
    CHECK(ram_r32(O_FAULT) == 7u, "global fault %u, expected F_I2C 7", ram_r32(O_FAULT));
    CHECK(ram_r32(O_STAGE) == 0x80u, "stage 0x%x, expected FAULT", ram_r32(O_STAGE));
    CHECK(sim_vbus(0) < 0.8 && sim_vbus(1) < 0.8, "VBUS live");
}
/* (b) TCPP02 OCP_VBUS on the active port (J3) while both ports are armed: reg2 OCP_VBUS, reg1 GDP ack cleared (bench: reg2 0x82, reg1 0x18 vs 0x1C).
 * Expected: port-level F_TC_OCP_VBUS (26) / ErrorRecovery of J3, NO global fault, J2 stays armed, DSG stays on. */
static void s_v15ocp(int a) { S.ports = 3; S.act = a; if (a == 14) S.ilim = 100; }
static void t_v15(void)
{
    common_tick();
    if (!t_c9 && SK.contract_mv == 9000) t_c9 = T();
    if (t_c9 && !S.act_done && T() >= t_c9 + 300u) {
        S.act_done = 1;
        if (S.act == 14) { SP.i_extra_ma = 2600; }       /* 5.1 A: hardware TCPP02 OCP */
        if (S.act == 31) { tc_r1_xor[SP.sink_port] = 0x04u; tc_r2_xor[SP.sink_port] = 0x02u; }   /* bench picture: reg1 GDP ack 0, reg2 = 0x82 (OCP_VBUS) */
        if (S.act == 30) tc_r1_xor[SP.sink_port] = 0x10u; /* genuine reg 1 mismatch (PM1 ack), no reg 2 flag */
    }
}
static void e_v15ocp(void)
{
    int p = SP.sink_port, o = 1 - p;
    if (S.act == 14) CHECK(sim_tcpp_trips(p) >= 1u, "TCPP02 OCP never tripped");
    CHECK(ram_r32(O_FAULT) == 0u, "global fault %u (TC_ACK = 24): port fault expected", ram_r32(O_FAULT));
    CHECK(ram_r32(O_STAGE) == 4u, "stage %u, expected DSG", ram_r32(O_STAGE));
    uint32_t lc = ram_r32(O_EXT2_LAST(p));
    if (S.act == 31) CHECK(lc == 26u, "last port fault %u, expected F_TC_OCP_VBUS 26", lc);
    else CHECK(lc == 26u || lc == 31u || lc == 32u, "last port fault %u, expected a port-level fault 26/31/32", lc);
    CHECK(ram_r32(O_EXT_PFN(p)) >= 1u, "no port fault");
    CHECK(ram_r32(O_PSTATE(o)) != 0u, "other port switched off (state %u)", ram_r32(O_PSTATE(o)));
    CHECK(ram_r32(O_PFAULT(o)) == 0u, "other port fault %u", ram_r32(O_PFAULT(o)));
    printf("  v15 ocp: global fault %u stage %u, port%d last fault %u state %u, port%d state %u fault %u\n", ram_r32(O_FAULT), ram_r32(O_STAGE),
           p + 1, lc, ram_r32(O_PSTATE(p)), o + 1, ram_r32(O_PSTATE(o)), ram_r32(O_PFAULT(o)));
}
/* (c) genuine reg 1 mismatch without a reg 2 flag: still global F_TC_ACK (24) */
static void e_v15ack(void)
{
    CHECK(ram_r32(O_FAULT) == 24u, "global fault %u, expected F_TC_ACK 24", ram_r32(O_FAULT));
    CHECK(ram_r32(O_STAGE) == 0x80u, "stage 0x%x, expected FAULT", ram_r32(O_STAGE));
    printf("  v15 ack: global fault %u stage 0x%x\n", ram_r32(O_FAULT), ram_r32(O_STAGE));
}

/* ---------------- v16 ---------------- */
#define O_V16 0x4C0u
#define O_V16_MASK O_V16
#define O_V16_MA (O_V16 + 0x04u)
#define O_V16_MS (O_V16 + 0x08u)
#define O_V16_THR(p) (O_V16 + 0x10u + (uint32_t)(p) * 4u)
#define O_V16_TRIPN(p) (O_V16 + 0x20u + (uint32_t)(p) * 4u)
#define F_SW_OCP_T 39u
#define IO(p) ((int32_t)ram_r32(PORT(p) + 0x24u))
static uint8_t lim_rd(int p) { return (uint8_t)(ram_r32(PORT(p) + 0x4Cu + 0u) >> 16); }   /* tps_regs[2] = IOUT_LIMIT last read (0x4C + 2) */
static struct { int ilim_set; uint32_t ilim_v, mask, swma, swms; int mask_set, sw_set; int both; uint64_t t_on; int ph2; uint64_t t_ev, t_trip;
                int saw_er, saw_er_other_ok, max_run, spike_done; int other_bad; uint32_t st_at_spike_end; } V;
static void s_v16(int a)
{
    S.ils0 = 1;
    memset(&V, 0, sizeof V);
    ARG = a;
    switch (a) {
    case 1: S.ilim = 127; break;
    case 2: S.ilim = 200; break;
    case 3: V.mask_set = 1; V.mask = 3; break;
    case 4: V.mask_set = 1; V.mask = 2; SP.sink_port = 0; break;       /* J2 / U4: bit 0 = 0 -> disabled */
    case 5: V.mask_set = 1; V.mask = 2; break;                          /* J3 / U5: bit 1 = 1 -> enabled */
    case 6: V.mask_set = 1; V.mask = 1; break;                          /* J3: disabled */
    case 7: V.mask_set = 1; V.mask = 2; SP.sink_port = 0; S.ports = 3; break;   /* J2 disabled, SCP injected */
    case 8: V.mask_set = 1; V.mask = 2; SP.sink_port = 0; S.ports = 3; break;   /* J2 disabled, OVP injected */
    case 10: S.ports = 3; S.ilim = 127; break;                          /* sustained overload, auto threshold */
    case 11: S.ports = 3; S.ilim = 127; break;                          /* 30 ms spike */
    case 12: S.ports = 3; S.ilim = 127; V.sw_set = 1; V.swma = 2800; break;   /* custom 2800 mA, load 2500 stays */
    case 13: S.ports = 3; S.ilim = 127; V.sw_set = 1; V.swma = 2800; break;   /* custom 2800 mA, load 3200 trips */
    case 14: S.ports = 3; S.ilim = 127; V.sw_set = 1; V.swms = 200; break;    /* spike 120 ms < 200 ms */
    case 15: S.ports = 3; S.no_attach = 1; V.sw_set = 1; V.swma = 1; break;   /* armed, no sink: OFF/UNATT, never trips */
    case 16: S.ports = 3; S.ilim = 127; break;                          /* trip, then load removed: recovery + clean reset */
    case 17: S.ports = 3; S.ilim = 127; break;                          /* 5 -> 15 V transition load spike, no trip */
    default: break;
    }
}
static void t_v16(void)
{
    if (S.ph == 0 && ram_r32(0) == MAGIC) {
        CHECK(ram_r32(4) == 71u, "version %u", ram_r32(4));
        CHECK(ram_r32(O_V16_MASK) == 0u && ram_r32(O_V16_MA) == 0u && ram_r32(O_V16_MS) == 50u, "v22 boot defaults mask %u ma %u ms %u (expected 0 0 50)",
              ram_r32(O_V16_MASK), ram_r32(O_V16_MA), ram_r32(O_V16_MS));
        if (V.mask_set) { ram_w32(O_V16_MASK, V.mask); S.keepmask = 1; }
        if (V.sw_set && V.swma) ram_w32(O_V16_MA, V.swma);
        if (V.sw_set && V.swms) ram_w32(O_V16_MS, V.swms);
        if (ARG == 4 || ARG == 6 || ARG == 7 || ARG == 8 || ARG == 17) { S.maxmv = 15000u; SP.sink_max_mv = 15000; }
    }
    common_tick();
    int p = SP.sink_port;
    if (S.ph != 3) return;
    if (!V.t_on && ram_r32(O_PSTATE(p)) == PS_ON && (ARG == 7 || ARG == 8 ? SK.contract_mv == 15000 : (ARG >= 10 ? SK.contract_mv == (ARG == 17 ? 15000 : 9000) : 1))) V.t_on = T();
    if (!V.t_on) return;
    uint64_t t = T() - V.t_on;
    if ((ARG == 7 || ARG == 8) && !V.ph2 && t >= 300u) { V.ph2 = 1; tps_st_force[p] = (ARG == 7) ? 0x80u : 0x20u; }
    if (ARG == 10 || ARG == 13 || ARG == 16) {
        if (!V.ph2 && t >= 300u) { V.ph2 = 1; SP.i_extra_ma = (ARG == 13) ? 700u : 1300u; V.t_ev = T(); }   /* 3.8 A / 3.2 A */
        if (ARG == 16 && V.ph2 == 1 && ram_r32(O_V16_TRIPN(p)) >= 1u) { V.ph2 = 2; SP.i_extra_ma = 0; }
    }
    if (ARG == 11 || ARG == 14) {
        uint64_t len = (ARG == 11) ? 30u : 120u;
        if (!V.ph2 && t >= 300u) { V.ph2 = 1; SP.i_extra_ma = 1300u; V.t_ev = T(); }
        if (V.ph2 == 1 && T() >= V.t_ev + len) { V.ph2 = 2; SP.i_extra_ma = 0; }
    }
    if (ram_r32(O_PSTATE(p)) == PS_ERECOV) { V.saw_er = 1; if (ram_r32(O_PSTATE(1 - p)) == PS_UNATT || ram_r32(O_PSTATE(1 - p)) == PS_ON) V.saw_er_other_ok = 1; else V.other_bad = 1; }
    if ((int)ram_r32(O_V16 + 0x18u + (uint32_t)p * 4u) > V.max_run) V.max_run = (int)ram_r32(O_V16 + 0x18u + (uint32_t)p * 4u);
    if (!V.t_trip && ram_r32(O_V16_TRIPN(p)) >= 1u) V.t_trip = T();
}
static void e_v16(void)
{
    int p = SP.sink_port, o = 1 - p;
    uint8_t rd = lim_rd(p);
    printf("  v16[%d]: port%d IOUT_LIMIT reads:", ARG, p + 1);
    for (uint32_t i = 0; i < tps_lim_n[p]; i++) printf(" 0x%02X", tps_lim_log[p][i]);
    printf("  last 0x%02X  ilim %u mask %u  trips %u/%u  last fault %u/%u  state %u/%u  iout %d mA\n", rd, ram_r32(O_ILIM), ram_r32(O_V16_MASK),
           ram_r32(O_V16_TRIPN(0)), ram_r32(O_V16_TRIPN(1)), ram_r32(O_EXT2_LAST(0)), ram_r32(O_EXT2_LAST(1)), ram_r32(O_PSTATE(0)), ram_r32(O_PSTATE(1)), IO(p));
    CHECK(ram_r32(O_PD + 0x38u) == 0u, "HardFault");
    if (ARG == 1 || ARG == 2) {
        CHECK(tps_lim_n[p] >= 1u && tps_lim_log[p][0] == 0xFFu, "ilim %d: IOUT_LIMIT written 0x%02X, expected 0xFF (0x80 | 127)", ARG == 1 ? 127 : 200, tps_lim_n[p] ? tps_lim_log[p][0] : 0);
        CHECK(rd == 0xFFu, "ilim readback 0x%02X", rd);
        expect_contract(9000);
    } else if (ARG == 3 || ARG == 5) {
        CHECK(tps_lim_n[p] >= 1u, "no IOUT_LIMIT write");
        for (uint32_t i = 0; i < tps_lim_n[p]; i++) CHECK(tps_lim_log[p][i] == 0xD0u, "IOUT_LIMIT write %u = 0x%02X, expected 0xD0", i, tps_lim_log[p][i]);
        CHECK(rd == 0xD0u, "IOUT_LIMIT readback 0x%02X, expected 0xD0", rd);
        expect_contract(9000);
    } else if (ARG == 4 || ARG == 6) {
        CHECK(tps_lim_n[p] == 1u && tps_lim_log[p][0] == 0x50u, "v22 mask bit = 0: writes n=%u [0]=0x%02X, expected only 0x50 (Current_Limit_EN = 0 from tps_start, at 5 / 9 / 15 V alike)",
              tps_lim_n[p], tps_lim_n[p] > 0 ? tps_lim_log[p][0] : 0);
        CHECK(rd == 0x50u, "IOUT_LIMIT readback 0x%02X, expected 0x50", rd);
        expect_contract(15000);
    } else if (ARG == 7 || ARG == 8) {
        CHECK(tps_lim_n[p] >= 1u && tps_lim_log[p][0] == 0x50u, "J2 IOUT_LIMIT [0]=0x%02X, expected 0x50 (v22: EN = 0 from tps_start)",
              tps_lim_n[p] > 0 ? tps_lim_log[p][0] : 0);
        CHECK(ram_r32(O_EXT2_LAST(p)) == 15u, "last port fault %u, expected F_TPS_STATUS 15", ram_r32(O_EXT2_LAST(p)));
        CHECK(ram_r32(O_EXT_PFN(p)) >= 1u, "no port fault");
        CHECK(V.saw_er, "no ErrorRecovery seen");
        CHECK(ram_r32(O_FAULT) == 0u, "global fault %u", ram_r32(O_FAULT));
        CHECK(ram_r32(O_PSTATE(o)) == PS_UNATT, "other port state %u", ram_r32(O_PSTATE(o)));
        CHECK(ram_r32(O_EXT_PFN(o)) == 0u, "other port fault count %u", ram_r32(O_EXT_PFN(o)));
    } else if (ARG == 10 || ARG == 13) {
        CHECK(ram_r32(O_V16_TRIPN(p)) >= 1u, "SW_OCP did not trip");
        CHECK(ram_r32(O_EXT2_LAST(p)) == F_SW_OCP_T, "last port fault %u, expected SW_OCP 39", ram_r32(O_EXT2_LAST(p)));
        CHECK(V.saw_er, "no ErrorRecovery after SW_OCP");
        CHECK(ram_r32(O_FAULT) == 0u, "global fault %u", ram_r32(O_FAULT));
        CHECK(ram_r32(O_PSTATE(o)) == PS_UNATT && ram_r32(O_EXT_PFN(o)) == 0u && ram_r32(O_V16_TRIPN(o)) == 0u, "other port affected: state %u faults %u trips %u",
              ram_r32(O_PSTATE(o)), ram_r32(O_EXT_PFN(o)), ram_r32(O_V16_TRIPN(o)));
        CHECK(ram_r32(O_PSTATE(p)) != PS_PFAULT && ram_r32(O_EXT2_LATCH(p)) == 0u && ram_r32(O_EXT_PFN(p)) >= 2u, "overload persists: state %u latched %u faults %u, v22: SW_OCP never latches, the retries continue", ram_r32(O_PSTATE(p)), ram_r32(O_EXT2_LATCH(p)), ram_r32(O_EXT_PFN(p)));
        if (ram_r32(O_PSTATE(p)) == PS_ERECOV) CHECK(sim_vbus(p) < 0.8 && !sim_tps_en(p) && !sim_gate(p), "port not off in ErrorRecovery: VBUS %.2f EN %d gate %d", sim_vbus(p), sim_tps_en(p), sim_gate(p));
        uint32_t dt = (uint32_t)(V.t_trip - V.t_ev);
        CHECK(dt >= 50u && dt <= 60u, "trip %u ms after the overload started, expected ~50..58", dt);
        CHECK(ram_r32(O_V16 + 0x30u + (uint32_t)p * 4u) == (ARG == 13 ? 2800u : 3500u), "trip threshold %u", ram_r32(O_V16 + 0x30u + (uint32_t)p * 4u));
        printf("  v16[%d]: trip %u ms after overload, trip iout %u mA threshold %u mA\n", ARG, dt, ram_r32(O_V16 + 0x28u + (uint32_t)p * 4u), ram_r32(O_V16 + 0x30u + (uint32_t)p * 4u));
    } else if (ARG == 11 || ARG == 12 || ARG == 14 || ARG == 17) {
        CHECK(ram_r32(O_V16_TRIPN(p)) == 0u, "SW_OCP tripped (%u)", ram_r32(O_V16_TRIPN(p)));
        CHECK(ram_r32(O_EXT_PFN(p)) == 0u, "port fault %u", ram_r32(O_EXT2_LAST(p)));
        expect_contract(ARG == 17 ? 15000 : 9000);
        if (ARG == 12) CHECK(ram_r32(O_V16_THR(p)) == 2800u, "threshold %u", ram_r32(O_V16_THR(p)));
        printf("  v16[%d]: max above-threshold run %d ms\n", ARG, V.max_run);
        if (ARG == 11 || ARG == 14) CHECK(V.max_run > 0, "spike never exceeded the threshold");
    } else if (ARG == 15) {
        CHECK(ram_r32(O_V16_TRIPN(0)) == 0u && ram_r32(O_V16_TRIPN(1)) == 0u, "SW_OCP tripped without a sink");
        CHECK(ram_r32(O_PSTATE(0)) == PS_UNATT && ram_r32(O_PSTATE(1)) == PS_UNATT, "states %u %u", ram_r32(O_PSTATE(0)), ram_r32(O_PSTATE(1)));
        CHECK(ram_r32(O_FAULT) == 0u, "global fault %u", ram_r32(O_FAULT));
    } else if (ARG == 16) {
        CHECK(ram_r32(O_V16_TRIPN(p)) == 1u, "trips %u, expected 1", ram_r32(O_V16_TRIPN(p)));
        CHECK(V.saw_er, "no ErrorRecovery");
        expect_contract(9000);
        CHECK(ram_r32(O_V16 + 0x18u + (uint32_t)p * 4u) == 0u, "run_ms not reset");
        CHECK(ram_r32(O_EXT2_LAST(p)) == F_SW_OCP_T, "last fault %u", ram_r32(O_EXT2_LAST(p)));
    }
}


/* ---------------- v17 ---------------- */
static struct {
    int step; uint64_t t_step; int det_active; uint64_t t_det;
    uint32_t holds[8]; int hold_n; uint32_t prev_st; int saw_rise_en1; int saw_consec0_unatt;
    int faults_done; int unplug_done;
} V17;
static void s_v17(int a)
{
    S.ils0 = 1;
    memset(&V17, 0, sizeof V17);
    ARG = a;
    S.ports = 3;
    if (a == 1) { SP.sink_port = 0; S.maxmv = 9000u; SP.sink_max_mv = 9000; }                                              /* J2 default mask=2 at 5 V / 9 V: EN=1 (0xFF) */
    if (a == 2) { SP.sink_port = 0; S.maxmv = 20000u; SP.sink_max_mv = 20000; SP.sink_req_pos = 1; }                      /* J2 default mask=2: 5->9->15->20->9->20->5 V */
    if (a == 3) { SP.sink_port = 1; S.maxmv = 20000u; SP.sink_max_mv = 20000; }                                           /* J3 default mask=2 at 20 V: EN=1 (0xD0) */
    if (a == 4) { SP.sink_port = 0; S.maxmv = 15000u; SP.sink_max_mv = 15000; }                                           /* J2 at 15 V -> SW_OCP -> ErrorRecovery -> restores EN=1 */
    if (a == 5) { SP.sink_port = 0; S.maxmv = 9000u; SP.sink_max_mv = 9000; }                                             /* brief detach between faults: escalates 100->1000->3000->latch */
    if (a == 6) { SP.sink_port = 0; S.maxmv = 9000u; SP.sink_max_mv = 9000; }                                             /* 2 faults -> sustained unplug (>= 1 s) -> consec_n resets to 0 */
}
static void t_v17(void)
{
    if (S.ph == 0 && ram_r32(0) == MAGIC) {
        CHECK(ram_r32(4) == 71u, "version %u", ram_r32(4));
        CHECK(ram_r32(O_V16_MASK) == 0u && ram_r32(0x500u) == 0u && ram_r32(0x504u) == 0u && ram_r32(0x6E0u) == 1u, "v22 boot defaults mask %u ilim_start %u/%u fpwm %u (expected 0 0/0 1)", ram_r32(O_V16_MASK), ram_r32(0x500u), ram_r32(0x504u), ram_r32(0x6E0u));
        if (ARG == 4 || ARG == 5 || ARG == 6) ram_w32(O_V16_MA, 1200u);
    }
    common_tick();
    int p = SP.sink_port;
    if (S.ph != 3) return;
    uint32_t st = ram_r32(O_PSTATE(p));
    if (st == 5u && tps_lim_n[p] >= 1u && !(tps_lim_log[p][0] & 0x80u)) V17.saw_rise_en1 = 1;                             /* v22: PS_RISE with Current_Limit_EN = 0 (J2) */
    uint32_t ern = ram_r32(O_EXT2_ERECOV(p));
    if (ern > V17.prev_st && V17.hold_n < 8) { V17.holds[V17.hold_n++] = ram_r32(O_EXT2_HOLD(p)); V17.prev_st = ern; }

    if (ARG == 2) {
        static const int seq_pos[] = {2, 3, 4, 2, 4, 1};
        static const int seq_mv[]  = {5000, 9000, 15000, 20000, 9000, 20000, 5000};
        if (V17.step < 6 && st == PS_ON && SK.contract_mv == seq_mv[V17.step]) {
            if (!V17.t_step) V17.t_step = T();
            if (T() >= V17.t_step + 250u) {
                uint8_t expect = 0x50u;                                                                                      /* v22: J2 mask bit 0 = 0: Current_Limit_EN = 0 at 5 / 9 / 15 / 20 V alike */
                CHECK(lim_rd(p) == expect, "step %d (%d mV): lim_rd 0x%02X, expected 0x%02X", V17.step, seq_mv[V17.step], lim_rd(p), expect);
                SP.sink_req_pos = seq_pos[V17.step];
                sink_send_ctrl(7);
                V17.step++; V17.t_step = 0;
            }
        }
    }
    if (ARG == 4) {
        if (V17.step == 0 && ram_r32(O_V16_TRIPN(p)) >= 1u) {
            V17.step = 1;
            ram_w32(O_V16_MA, 0u);                                                                                        /* restore auto threshold so recovery succeeds */
        }
    }
    if (ARG == 5) {
        /* After each ErrorRecovery finishes and port re-enters PS_ON (or PS_CHECK) before next SW_OCP, inject a brief 150 ms detach (< NOCC_RESET_MS = 1000 ms) */
        uint32_t fn = ram_r32(O_EXT_PFN(p));
        if (!V17.det_active && fn > (uint32_t)V17.faults_done && st == PS_ON) {
            V17.faults_done = (int)fn;
            sink_detach(); V17.det_active = 1; V17.t_det = T();
        }
        if (V17.det_active && T() >= V17.t_det + 150u) {
            V17.det_active = 0; sink_attach();
        }
    }
    if (ARG == 6) {
        uint32_t fn = ram_r32(O_EXT_PFN(p));
        if (!V17.unplug_done && fn == 2u && st == PS_ON) {
            V17.unplug_done = 1; V17.det_active = 1; V17.t_det = T();
            sink_detach();
        }
        if (V17.det_active) {
            if (st == PS_UNATT && ram_r32(O_EXT2_CONSEC(p)) == 0u) V17.saw_consec0_unatt = 1;
            if (T() >= V17.t_det + 1500u) {
                V17.det_active = 0;
                sink_attach();
            }
        }
        if (V17.unplug_done == 1 && !V17.det_active && fn == 3u) {
            V17.unplug_done = 2;
            ram_w32(O_V16_MA, 0u);                                                                                        /* stop faulting after verifying 3rd fault got hold_ms=100 */
        }
    }
}
static void e_v17(void)
{
    int p = SP.sink_port;
    printf("  v17[%d]: port%d IOUT_LIMIT writes(%u):", ARG, p + 1, tps_lim_n[p]);
    for (uint32_t i = 0; i < tps_lim_n[p]; i++) printf(" 0x%02X", tps_lim_log[p][i]);
    printf("  last 0x%02X  holds(%d):", lim_rd(p), V17.hold_n);
    for (int i = 0; i < V17.hold_n; i++) printf(" %u", V17.holds[i]);
    printf("  consec %u latched %u detach_n %u state %u\n", ram_r32(O_EXT2_CONSEC(p)), ram_r32(O_EXT2_LATCH(p)), ram_r32(O_DETACH_N(p)), ram_r32(O_PSTATE(p)));
    CHECK(ram_r32(O_PD + 0x38u) == 0u, "HardFault");
    CHECK(ram_r32(O_FAULT) == 0u, "global fault %u", ram_r32(O_FAULT));
    if (ARG == 1) {
        CHECK(V17.saw_rise_en1, "PS_RISE did not have Current_Limit_EN = 0 (J2, mask 2)");
        CHECK(tps_lim_n[p] == 1u && tps_lim_log[p][0] == 0x50u, "J2 5/9 V writes n=%u [0]=0x%02X, expected 0x50", tps_lim_n[p], tps_lim_n[p] ? tps_lim_log[p][0] : 0);
        CHECK(lim_rd(p) == 0x50u, "J2 9 V lim_rd 0x%02X, expected 0x50", lim_rd(p));
        expect_contract(9000);
    } else if (ARG == 2) {
        CHECK(V17.step == 6, "only completed %d/6 voltage steps", V17.step);
        CHECK(tps_lim_n[p] == 1u && tps_lim_log[p][0] == 0x50u, "J2 writes %u [0]=0x%02X, expected exactly one (0x50) for the whole 5/9/15/20 V sweep", tps_lim_n[p], tps_lim_log[p][0]);
        CHECK(lim_rd(p) == 0x50u, "final 5 V lim_rd 0x%02X, expected 0x50", lim_rd(p));
        expect_contract(5000);
    } else if (ARG == 3) {
        CHECK(tps_lim_n[p] == 1u && tps_lim_log[p][0] == 0xD0u, "J3 20 V writes n=%u [0]=0x%02X, expected 0xD0", tps_lim_n[p], tps_lim_n[p] ? tps_lim_log[p][0] : 0);
        CHECK(lim_rd(p) == 0xD0u, "J3 20 V lim_rd 0x%02X, expected 0xD0", lim_rd(p));
        expect_contract(20000);
    } else if (ARG == 4) {
        CHECK(ram_r32(O_V16_TRIPN(p)) == 1u, "SW_OCP trips %u, expected 1", ram_r32(O_V16_TRIPN(p)));
        CHECK(tps_lim_n[p] == 2u && tps_lim_log[p][0] == 0x50u && tps_lim_log[p][1] == 0x50u,
              "recovery writes n=%u: expected 0x50 at the first start and 0x50 again at the restart", tps_lim_n[p]);
        expect_contract(15000);
    } else if (ARG == 5) {
        CHECK(ram_r32(O_DETACH_N(p)) >= 3u, "expected >= 3 brief detaches, got %u", ram_r32(O_DETACH_N(p)));
        CHECK(V17.hold_n >= 4 && V17.holds[0] == 100u && V17.holds[1] == 1000u && V17.holds[2] == 3000u && V17.holds[3] == 5000u,
              "hold escalation failed (n=%d: %u, %u, %u, %u), expected 100, 1000, 3000, 5000", V17.hold_n, V17.holds[0], V17.holds[1], V17.holds[2], V17.holds[3]);
        CHECK(ram_r32(O_PSTATE(p)) != PS_PFAULT && ram_r32(O_EXT2_LATCH(p)) == 0u && ram_r32(O_EXT2_CONSEC(p)) >= 4u && ram_r32(0x6E8u + (uint32_t)p * 4u) >= 1u,
              "v22: SW_OCP must not latch: state=%u latched=%u consec=%u long_retry_n=%u", ram_r32(O_PSTATE(p)), ram_r32(O_EXT2_LATCH(p)), ram_r32(O_EXT2_CONSEC(p)), ram_r32(0x6E8u + (uint32_t)p * 4u));
    } else if (ARG == 6) {
        CHECK(V17.saw_consec0_unatt, "consec_n did not reset to 0 after >= NOCC_RESET_MS unplug");
        CHECK(V17.hold_n == 3 && V17.holds[0] == 100u && V17.holds[1] == 1000u && V17.holds[2] == 100u,
              "holds after sustained unplug (n=%d: %u, %u, %u), expected 100, 1000, 100", V17.hold_n, V17.holds[0], V17.holds[1], V17.holds[2]);
        CHECK(ram_r32(O_EXT2_LATCH(p)) == 0u, "port latched unexpectedly");
        expect_contract(9000);
    }
}

/* ---------------- v18: soft gate close (ramp through the switch), inrush model, CC-detect diagnostics ----------------
 * The inrush model (SP.inrush) is lumped: TCPP02 VGS ramps over TON, channel conductance ~ (VGS - 2.5 V), 2 mOhm Rds(on), loop resistance r_loop, ISN caps 100 uF on the TPS side,
 * 10 uF + sink_cap_uf on the connector side, OCP = current above 4.2 A for 5 us. Its parameters are ASSUMPTIONS (the real gate drive / loop / sink capacitance are not measured):
 * "marginal" = TON 3 ms (DS max), 0.6 ohm loop: a 5 V step into 10 uF stays below 4.2 A (first attach passes), into 230 uF it does not (the bench pattern: first attach OK, restart
 * trips). What is asserted is the SCALING with the step across the switch (0.8 V instead of 5 V), not the absolute current. */
#define O_V16_GATEREF (O_V16 + 0x0Cu)
#define O_V16_CCSTAT(p) (O_V16 + 0x38u + (uint32_t)(p) * 4u)
#define F_TC_OCP_VBUS_T 26u
static struct {
    int step; uint64_t t0, t_gate; int gate_prev; uint32_t ref_at_gate; double v_at_gate, hist[10]; int hn; double max_dv_ms;
    int ramp_seen; uint32_t trips_seen; int detach_done, toggles, on_seen, p_j2_latched, moved; uint64_t t_tog; int sink_in;
    double max_peak; uint32_t ccs_j3_at_move;
} V18;
static void marginal(void) { SP.inrush = 1; SP.tcpp_ton_us = 3000.0; SP.r_loop = 0.6; }
static void physical(void) { SP.inrush = 1; }
static void s_v18(int a)
{
    memset(&V18, 0, sizeof V18);
    ARG = a;
    SP.sink_port = 0; S.maxmv = 9000u; SP.sink_max_mv = 9000;
    switch (a) {
    case 1: marginal(); break;                                             /* v17 order, no extra sink capacitance: first attach passes */
    case 2: marginal(); SP.sink_cap_uf = 220; break;                       /* v17 order into a sink with 230 uF: TC_OCP_VBUS loop + latch */
    case 3: marginal(); SP.sink_cap_uf = 220; break;                       /* v18 default, same sink: passes */
    case 4: marginal(); break;                                             /* v18: 1 s restart, sink capacitance appears at the restart */
    case 5: marginal(); break;                                             /* v17 order: the same restart */
    case 6: marginal(); S.maxmv = 15000u; SP.sink_max_mv = 15000; break;   /* v18: re-attach after SW_OCP at 15 V, sink capacitance appears */
    case 7: marginal(); S.maxmv = 15000u; SP.sink_max_mv = 15000; break;   /* v17 order: the same */
    case 8: marginal(); SP.sink_cap_uf = 220; break;                       /* gate_ref 0x0A0 (~2.4 V) */
    case 10: marginal(); SP.sink_cap_uf = 220; break;                      /* Hard Reset at 9 V behind the soft gate */
    case 11: marginal(); SP.sink_cap_uf = 220; break;                      /* detach 30 ms after the gate closed (during the ramp), re-attach */
    case 12: S.ports = 3; marginal(); SP.sink_cap_uf = 220; break;                               /* J2 latched by the OCP loop, then the sink moves to J3 */
    case 13: S.ports = 3; S.no_attach = 1; break;                          /* both armed, nothing connected: cc_stat 0 */
    case 14: S.ports = 3; S.no_attach = 1; SP.sink_port = 1; break;        /* Rd present only 40 of every 80 ms */
    case 15: S.ports = 3; SP.sink_port = 1; break;                         /* steady Rd on J3: one long run */
    case 16: S.ports = 3; SP.sink_port = 1; break;                         /* v19: attach, ON, 30 ms CC dropout (detach with the Rd back at once), run accounting */
    case 20: physical(); SP.sink_cap_uf = 0; break;
    case 21: physical(); SP.sink_cap_uf = 47; break;
    case 22: physical(); SP.sink_cap_uf = 220; break;
    case 23: physical(); SP.sink_cap_uf = 1000; break;
    default: break;
    }
    if (a == 1 || a == 2 || a == 5 || a == 7) S.act = 0;
}
static void t_v18(void)
{
    int p = SP.sink_port;
    if (S.ph == 0 && ram_r32(0) == MAGIC) {
        CHECK(ram_r32(4) == 71u, "version %u, expected 27", ram_r32(4));
        CHECK(ram_r32(O_V16_GATEREF) == 0u, "v18 default gate_ref %u, expected 0", ram_r32(O_V16_GATEREF));
        if (ARG == 1 || ARG == 2 || ARG == 5 || ARG == 7) ram_w32(O_V16_GATEREF, 0x1A4u);                     /* v17 order */
        if (ARG == 8) ram_w32(O_V16_GATEREF, 0xA0u);
        if (ARG == 6 || ARG == 7 || ARG == 12) ram_w32(O_V16_MA, ARG == 12 ? 0u : 1200u);
        if (ARG == 12) ram_w32(O_V16_GATEREF, 0x1A4u);
    }
    if (ARG == 14 && S.ph >= 1) {                                                                              /* sink Rd 40 ms on / 40 ms off from 0.5 s after the TCPP02 command */
        if (S.ph == 2 || S.ph == 3) S.ph = 4;
        if (S.ph == 4 && !V18.t_tog) { V18.t_tog = T() + 500u; }
        if (S.ph == 4 && T() >= V18.t_tog) { V18.t_tog = T() + 40u; if (V18.sink_in) { sink_detach(); V18.sink_in = 0; } else { sink_attach(); V18.sink_in = 1; V18.toggles++; } }
    }
    common_tick();
    if (S.ph != 3 && !(ARG == 14 && S.ph == 4)) return;
    int g = sim_gate(p);
    double v = sim_vbus(p);
    if (g && !V18.gate_prev) { V18.ref_at_gate = sim_tps_ref(p); V18.v_at_gate = v; V18.t_gate = T(); V18.hn = 0; }
    V18.gate_prev = g;
    if (g) {
        if (V18.hn == 10) { double dv = v - V18.hist[0]; if (dv > V18.max_dv_ms && T() > V18.t_gate + 10u && T() < V18.t_gate + 400u && V18.ref_at_gate < 0x1A4u) V18.max_dv_ms = dv;   /* after the 0.8 V gate-close step */ }
        if (V18.hn < 10) V18.hist[V18.hn++] = v; else { memmove(V18.hist, V18.hist + 1, 9 * sizeof V18.hist[0]); V18.hist[9] = v; }
    }
    if (sim_inrush_peak_a[p] > V18.max_peak) V18.max_peak = sim_inrush_peak_a[p];
    uint32_t st = ram_r32(O_PSTATE(p));
    if (st == PS_ON && !V18.on_seen) { V18.on_seen = 1; V18.t0 = T(); }
    if (ARG == 4 || ARG == 5) {                                                                                /* restart: tc_cmd 0, 1 s later 1 again, sink capacitance connected */
        if (V18.step == 0 && V18.on_seen && SK.contract_mv == 9000 && T() >= V18.t0 + 500u) { ram_w32(O_TCCMD, 0u); V18.step = 1; V18.t0 = T(); }
        if (V18.step == 1 && T() >= V18.t0 + 1000u) { SP.sink_cap_uf = 220; ram_w32(O_TCCMD, 1u << p); V18.step = 2; }
    }
    if (ARG == 6 || ARG == 7) {                                                                                /* SW_OCP trip, then the load goes away and the sink capacitance appears */
        if (V18.step == 0 && ram_r32(O_V16_TRIPN(p)) >= 1u) { V18.step = 1; ram_w32(O_V16_MA, 0u); SP.sink_cap_uf = 220; }
    }
    if (ARG == 10 && V18.on_seen && !V18.step && SK.contract_mv == 9000 && T() >= V18.t0 + 300u) { sink_send_hard_reset(); V18.step = 1; }
    if (ARG == 16) {
        if (V18.step == 0 && V18.on_seen && T() >= V18.t0 + 300u) { sink_detach(); V18.step = 1; V18.t0 = T(); }
        if (V18.step == 1 && T() >= V18.t0 + 30u) { sink_attach(); V18.step = 2; }
    }
    if (ARG == 11) {
        if (V18.step == 0 && V18.gate_prev && T() >= V18.t_gate + 30u) { sink_detach(); V18.step = 1; V18.t0 = T(); }
        if (V18.step == 1 && T() >= V18.t0 + 1500u) { sink_attach(); V18.step = 2; }
    }
    if (ARG == 12) {                                                                                           /* J2 loop -> latch, then the sink moves to J3 (UCPD2 / U7 / U5) */
        if (V18.step == 0 && ram_r32(0x6E8u) >= 1u) { V18.step = 1; V18.t0 = T(); V18.p_j2_latched = 1; }
        if (V18.step == 1 && T() >= V18.t0 + 500u) { sink_detach(); SP.sink_port = 1; SP.sink_cap_uf = 0; ram_w32(O_V16_GATEREF, 0u); V18.step = 2; V18.t0 = T(); }
        if (V18.step == 2 && T() >= V18.t0 + 300u) { V18.ccs_j3_at_move = ram_r32(O_V16_CCSTAT(1)); sink_attach(); V18.step = 3; }
    }
}
static void e_v18(void)
{
    int p = SP.sink_port;
    uint32_t trips = sim_tcpp_trips(p);
    printf("  v18[%d]: port%d gate closed at REF 0x%03x / %.2f V, max VBUS rise %.2f V per ms after the gate, inrush peak %.2f A, TCPP02 trips %u, state %u, last fault %u, consec %u latched %u, cc_stat %08x/%08x\n",
           ARG, p + 1, V18.ref_at_gate, V18.v_at_gate, V18.max_dv_ms, V18.max_peak, trips, ram_r32(O_PSTATE(p)), ram_r32(O_EXT2_LAST(p)), ram_r32(O_EXT2_CONSEC(p)), ram_r32(O_EXT2_LATCH(p)),
           ram_r32(O_V16_CCSTAT(0)), ram_r32(O_V16_CCSTAT(1)));
    CHECK(ram_r32(O_PD + 0x38u) == 0u, "HardFault");
    CHECK(ram_r32(O_FAULT) == 0u, "global fault %u", ram_r32(O_FAULT));
    switch (ARG) {
    case 1:
        CHECK(trips == 0u, "marginal sink, v17 order, 10 uF: %u TCPP02 trips (the model must pass the first attach)", trips);
        CHECK(V18.ref_at_gate == 0x1A4u, "v17 order: gate closed at REF 0x%x, expected 0x1A4", V18.ref_at_gate);
        expect_contract(9000);
        break;
    case 2:
        CHECK(trips >= 4u, "v17 order into 230 uF: only %u TCPP02 trips (expected the loop: 4 attempts)", trips);
        CHECK(ram_r32(O_EXT2_LAST(p)) == F_TC_OCP_VBUS_T, "last port fault %u, expected TC_OCP_VBUS 26", ram_r32(O_EXT2_LAST(p)));
        CHECK(ram_r32(O_EXT2_LATCH(p)) == 0u && ram_r32(O_PSTATE(p)) != PS_PFAULT && ram_r32(0x6E8u + (uint32_t)p * 4u) >= 1u, "v22: expected the 5 s retries instead of the latch (state %u latched %u long_retry_n %u)", ram_r32(O_PSTATE(p)), ram_r32(O_EXT2_LATCH(p)), ram_r32(0x6E8u + (uint32_t)p * 4u));
        CHECK(V18.max_peak > 4.2, "inrush peak %.2f A not above the 4.2 A threshold", V18.max_peak);
        break;
    case 3: case 8:
        CHECK(trips == 0u, "soft gate close into 230 uF: %u TCPP02 trips", trips);
        CHECK(V18.ref_at_gate == (ARG == 8 ? 0xA0u : 0u), "gate closed at REF 0x%x", V18.ref_at_gate);
        CHECK(V18.max_peak < 0.55 * 4.2 + (ARG == 8 ? 1.0 : 0.0), "inrush peak %.2f A", V18.max_peak);
        CHECK(V18.max_dv_ms > 0.0 && V18.max_dv_ms < 0.35, "VBUS slew after the gate %.3f V/ms (nominal 0.1)", V18.max_dv_ms);
        CHECK(ram_r32(O_EXT2_ERECOV(p)) == 0u && ram_r32(O_EXT_PFN(p)) == 0u, "port faults %u", ram_r32(O_EXT_PFN(p)));
        expect_contract(9000);
        break;
    case 4:
        CHECK(V18.step == 2, "restart not done (step %d)", V18.step);
        CHECK(trips == 0u, "v18 restart: %u TCPP02 trips", trips);
        CHECK(ram_r32(O_EXT_PFN(p)) == 0u, "v18 restart: %u port faults", ram_r32(O_EXT_PFN(p)));
        CHECK(V18.max_peak < 2.0, "inrush peak %.2f A", V18.max_peak);
        expect_contract(9000);
        break;
    case 5:
        CHECK(V18.step == 2, "restart not done (step %d)", V18.step);
        CHECK(trips >= 1u, "v17 order restart: no TCPP02 trip (the bench pattern)");
        CHECK(ram_r32(O_EXT2_LAST(p)) == F_TC_OCP_VBUS_T, "last port fault %u, expected 26", ram_r32(O_EXT2_LAST(p)));
        CHECK(ram_r32(O_EXT2_LATCH(p)) == 0u && ram_r32(0x6E8u + (uint32_t)p * 4u) >= 1u, "v22: expected the 5 s retries instead of the latch (long_retry_n %u)", ram_r32(0x6E8u + (uint32_t)p * 4u));
        break;
    case 6:
        CHECK(ram_r32(O_V16_TRIPN(p)) == 1u, "SW_OCP trips %u", ram_r32(O_V16_TRIPN(p)));
        CHECK(trips == 0u && ram_r32(O_EXT_PFN(p)) == 1u, "v18 re-attach after SW_OCP: %u TCPP02 trips, %u port faults (only the SW_OCP)", trips, ram_r32(O_EXT_PFN(p)));
        expect_contract(15000);
        break;
    case 7:
        CHECK(ram_r32(O_V16_TRIPN(p)) >= 1u && trips >= 1u, "v17 order re-attach after SW_OCP: trips %u (expected TC_OCP_VBUS)", trips);
        CHECK(ram_r32(O_EXT2_LATCH(p)) == 0u && ram_r32(0x6E8u + (uint32_t)p * 4u) >= 1u, "v22: expected the 5 s retries instead of the latch (long_retry_n %u)", ram_r32(0x6E8u + (uint32_t)p * 4u));
        break;
    case 10:
        CHECK(V18.step == 1 && SK.hr_tx == 1u, "no hard reset (step %d hr %u)", V18.step, SK.hr_tx);
        CHECK(trips == 0u, "hard reset recovery: %u TCPP02 trips", trips);
        CHECK(SK.hr_off_ms_min >= 660u && SK.hr_off_ms_min <= 1100u, "VBUS off %u ms not in tSrcRecover 660..1000 (+100)", SK.hr_off_ms_min);
        CHECK(SK.hr_turnon_ms_max <= 275u, "tSrcTurnOn %u ms > 275 ms", SK.hr_turnon_ms_max);
        expect_contract(9000);
        break;
    case 11:
        CHECK(V18.step == 2, "detach/re-attach not done (step %d)", V18.step);
        CHECK(trips == 0u && ram_r32(O_EXT_PFN(p)) == 0u, "detach during the ramp: %u trips, %u port faults", trips, ram_r32(O_EXT_PFN(p)));
        CHECK(ram_r32(O_DETACH_N(p)) >= 1u, "detach not counted");
        expect_contract(9000);
        break;
    case 12:
        CHECK(V18.p_j2_latched && V18.step == 3, "J2 never latched / sink not moved (step %d)", V18.step);
        CHECK(sim_tcpp_trips(0) >= 4u && ram_r32(O_PSTATE(0)) == PS_UNATT, "J2: trips %u, state %u (v22: the 5 s retries stop when the sink is gone)", sim_tcpp_trips(0), ram_r32(O_PSTATE(0)));
        CHECK(sim_tcpp_trips(1) == 0u && ram_r32(O_EXT_PFN(1)) == 0u, "J3 after the J2 latch: trips %u faults %u", sim_tcpp_trips(1), ram_r32(O_EXT_PFN(1)));
        CHECK(V18.ccs_j3_at_move == 0u, "J3 cc_stat %08x before the sink arrived", V18.ccs_j3_at_move);
        CHECK((ram_r32(O_V16_CCSTAT(1)) >> 16) == 1u && (ram_r32(O_V16_CCSTAT(1)) & 0xFFFFu) >= 150u, "J3 cc_stat %08x: one run of >= 150 ms expected", ram_r32(O_V16_CCSTAT(1)));
        expect_contract(9000);
        break;
    case 13:
        CHECK(ram_r32(O_V16_CCSTAT(0)) == 0u && ram_r32(O_V16_CCSTAT(1)) == 0u, "cc_stat %08x/%08x with nothing connected", ram_r32(O_V16_CCSTAT(0)), ram_r32(O_V16_CCSTAT(1)));
        CHECK(ram_r32(O_PSTATE(0)) == PS_UNATT && ram_r32(O_PSTATE(1)) == PS_UNATT, "ports not in UNATT");
        break;
    case 14: {
        uint32_t cs = ram_r32(O_V16_CCSTAT(1)), runs = cs >> 16, mx = cs & 0xFFFFu;
        CHECK(V18.toggles >= 20, "only %d toggles", V18.toggles);
        CHECK(runs >= 15u && runs <= (uint32_t)V18.toggles + 1u, "cc_stat runs %u for %d Rd windows", runs, V18.toggles);
        CHECK(mx >= 30u && mx <= 60u, "cc_stat longest run %u ms for 40 ms Rd windows", mx);
        CHECK(ram_r32(O_PSTATE(1)) == PS_UNATT && ram_r32(O_EXT2_LATCH(1)) == 0u, "40 ms Rd windows must not attach (state %u): ATTACH_MS 150", ram_r32(O_PSTATE(1)));
        break; }
    case 15: {
        uint32_t cs = ram_r32(O_V16_CCSTAT(1));
        CHECK((cs >> 16) == 1u && (cs & 0xFFFFu) >= 150u && (cs & 0xFFFFu) < 400u, "cc_stat %08x: one run of ~150..400 ms expected", cs);
        CHECK(ram_r32(O_V16_CCSTAT(0)) == 0u, "J2 cc_stat %08x", ram_r32(O_V16_CCSTAT(0)));
        expect_contract(9000);
        break; }
    case 16: {
        uint32_t cs = ram_r32(O_V16_CCSTAT(1)), runs = cs >> 16, mx = cs & 0xFFFFu;
        CHECK(V18.step == 2 && ram_r32(O_DETACH_N(1)) >= 1u, "dropout not applied (step %d detach_n %u)", V18.step, ram_r32(O_DETACH_N(1)));
        CHECK(runs == 2u, "cc_stat runs %u, expected 2 (attach, then the re-attach after the dropout)", runs);
        CHECK(mx >= 150u && mx < 400u, "cc_stat longest run %u ms: a run must not span CHECK / ON / DETACH (v18 reported ~1000 ms here)", mx);
        expect_contract(9000);
        break; }
    case 20: case 21: case 22: case 23:
        CHECK(trips == 0u, "physical-default model, new order, %.0f uF: %u TCPP02 trips", SP.sink_cap_uf + 10.0, trips);
        /* the TPS regulator in the model is stiffer than the real one (it refills the ISN caps every 10 us up to IOUT_LIMIT 6.35 A), so the peak into 1 mF reaches ~4.8 A for < 5 us (OCP response 3 typ / 8 max us) */
        CHECK(V18.max_peak < 6.4, "inrush peak %.2f A", V18.max_peak);
        expect_contract(9000);
        break;
    default: break;
    }
}


/* ---------------- v20: live pd.max_mv re-advertisement, start-up IOUT_LIMIT ---------------- */
#define O_V20 0x500u
static struct { int step, n; uint64_t t_ok, t_set, t_on, t_rel; uint32_t want_psrdy, caps0, pcnt0, lim_n_on; int bad_vbus; double vmin, vmax; uint32_t pf0; int prev; uint64_t t_inj, t_det; int inj, det; uint32_t res_det; } L;
#define O_V21 0x510u
#define O_XF(p) (0x520u + (uint32_t)(p) * 0xE0u)
static int ref_for(int mv) { return mv == 20000 ? 0x780 : mv == 15000 ? 0x58B : mv == 9000 ? 0x334 : 0x1A4; }
static const int LSEQ[] = { 9000, 15000, 20000, 15000, 9000, 5000 };
static void s_v20(int a)
{
    memset(&L, 0, sizeof L);
    ARG = a;
    sim_ref_lenient = (a == 10); sim_inject_hv_limit = 0.0;
    SP.sink_port = (a == 4 || a >= 8) ? 1 : 0; S.maxmv = 5000u; SP.sink_max_mv = 20000; L.prev = 5000;
    switch (a) {
    case 1: S.maxmv = 20000u; break;                                                    /* sink asks for 20 V at once: start limit is replaced by the 20 V policy */
    case 2: S.bw_off[0] = O_V20 + 4u; S.bw_val[0] = 1000u; break;                       /* ilim_start_ms 1000: clamped to 400 */
    case 3: S.bw_off[0] = O_V20; S.bw_val[0] = 0u; break;                               /* ilim_start 0 = off */
    case 5: SP.sink_no_pd = 1; break;                                                   /* non-PD sink: pd.max_mv change must leave the 5 V output alone */
    case 6: S.bw_off[0] = O_V20; S.bw_val[0] = 127u; break;                             /* start code not below the normal limit: unused */
    case 7: S.maxmv = 20000u; SP.sink_max_mv = 5000; break;
    case 10: S.bw_off[0] = O_V21; S.bw_val[0] = 0u; break;                              /* trip injected mid-ramp, 1 ms FLGn poll off */                             /* 20 V offered, sink stays at 5 V (PS_ON at 5 V for the whole window) */
    default: break;
    }
}
static void t_v20(void)
{
    common_tick();
    int p = SP.sink_port;
    uint64_t t = T();
    uint32_t ps = ram_r32(O_PSTATE(p));
    if (!L.t_on && ps == PS_ON) { L.t_on = t; L.lim_n_on = tps_lim_n[p]; }
    if (L.t_on && !L.t_rel && tps_lim_n[p] > L.lim_n_on) L.t_rel = t;
    if (ARG == 9 || ARG == 10) {                                                        /* v21: sustained overload injected in the middle of the 5 -> 9 V ramp */
        if (L.n == 0 && L.t_on && SK.contract_mv == 5000 && t >= L.t_on + 600u) { ram_w32(O_PD + 0x08u, 9000u); L.n = 1; }
        if (L.n == 1 && !L.inj && ps == PS_PDTRANS && ram_r32(O_XF(p) + 0x0Cu) >= 8u) { SP.i_extra_ma = 3500; L.inj = 1; L.t_inj = t; }
        if (L.inj && !L.det && ram_r32(O_EXT_PFN(p)) >= 1u) { L.det = 1; L.t_det = t; L.res_det = ram_r32(O_XF(p) + 0x20u); SP.i_extra_ma = 0; }
        return;
    }
    if (ARG == 0 || ARG == 8) {
        if (L.step >= 6 || !L.t_on) return;
        if (L.step == 0 && L.n == 0) { if (SK.contract_mv != 5000 || t < L.t_on + 600u) return; L.n = 1; }
        if (L.n == 1) {                                                                 /* write the new ceiling */
            ram_w32(O_PD + 0x08u, (uint32_t)LSEQ[L.step]); L.n = 2; L.t_set = t; L.want_psrdy = SK.psrdy_ok + 1u; L.caps0 = SK.caps_rx; L.vmin = 99.0; L.vmax = 0.0;
            L.pf0 = ram_r32(O_EXT_PFN(p));
            return;
        }
        double v = sim_vbus(p); if (v < L.vmin) L.vmin = v; if (v > L.vmax) L.vmax = v;
        if (L.n == 2 && SK.contract_mv == LSEQ[L.step] && SK.psrdy_ok == L.want_psrdy && ps == PS_ON && ram_r32(O_PDP(p)) == 8u) { L.n = 3; L.t_ok = t; }
        if (L.n == 2 && t > L.t_set + 3000u) { CHECK(0, "step %d (%d mV): no contract after 3 s (contract %d, state %u)", L.step, LSEQ[L.step], SK.contract_mv, ps); L.step = 99; return; }
        if (L.n == 3 && t >= L.t_ok + 300u) {
            int mv = LSEQ[L.step];
            CHECK(SK.caps_rx == L.caps0 + 1u, "step %d: %u Source_Capabilities for one ceiling change (expected 1)", L.step, SK.caps_rx - L.caps0);
            CHECK(sim_vbus(p) > mv * 0.95 / 1000.0 && sim_vbus(p) < mv * 1.05 / 1000.0, "step %d: VBUS %.3f V for %d mV", L.step, sim_vbus(p), mv);
            CHECK(ram_r32(O_EXT_PFN(p)) == L.pf0 && ram_r32(O_PSTATE(p)) == PS_ON, "step %d: port fault / state %u", L.step, ram_r32(O_PSTATE(p)));
            if (ARG == 8) {                                                             /* v21 metrics of the transition just finished */
                uint32_t b = O_XF(p), d = (uint32_t)(ref_for(mv) > ref_for(L.prev) ? ref_for(mv) - ref_for(L.prev) : ref_for(L.prev) - ref_for(mv)), steps = (d + 19u) / 20u;
                uint32_t wait = ram_r32(b + 0x08u), ramp = ram_r32(b + 0x10u), pk = ram_r32(b + 0x14u), vlo = ram_r32(b + 0x18u), vhi = ram_r32(b + 0x1Cu);
                int lo = mv < L.prev ? mv : L.prev, hi = mv > L.prev ? mv : L.prev;
                CHECK(ram_r32(b + 0x20u) == 2u && ram_r32(b) == (uint32_t)L.prev && ram_r32(b + 4u) == (uint32_t)mv, "step %d: xf result %u from %u to %u", L.step, ram_r32(b + 0x20u), ram_r32(b), ram_r32(b + 4u));
                CHECK(wait >= 25u && wait <= 47u, "step %d: request -> first REF write %u ms (tSrcTransition 25..35 ms + one 100 ms housekeeping pass)", L.step, wait);
                CHECK(ram_r32(b + 0x0Cu) == steps, "step %d: %u REF writes, expected %u (20 LSB per step)", L.step, ram_r32(b + 0x0Cu), steps);
                CHECK(ramp >= (steps - 1u) * 2u && ramp <= (steps - 1u) * 2u + 25u, "step %d: ramp %u ms for %u steps at step_ms 2", L.step, ramp, steps);
                CHECK(vlo >= (uint32_t)(lo * 0.93) && vhi <= (uint32_t)(hi * 1.07), "step %d: VBUS %u..%u mV outside the %d..%d mV window", L.step, vlo, vhi, lo, hi);
                CHECK(pk < 3600u, "step %d: peak IANA %u mA", L.step, pk);
            }
            L.prev = mv;
            CHECK(SK.hr_rx == 0 && SK.hr_tx == 0 && SK.sr_rx == 0 && SK.retries == 0, "step %d: reset (hr %u/%u sr %u retries %u)", L.step, SK.hr_rx, SK.hr_tx, SK.sr_rx, SK.retries);
            L.step++; L.n = 1;
        }
    } else if (ARG == 5) {
        if (L.t_on && L.n == 0 && t >= L.t_on + 10000u) { L.n = 1; L.pcnt0 = ram_r32(O_PDP(p) + 0x14u) & 0xFFu; ram_w32(O_PD + 0x08u, 20000u); L.t_set = t; }
    }
}
static void e_v20(void)
{
    int p = SP.sink_port;
    uint32_t n = tps_lim_n[p];
    printf("  v20[%d]: port%d IOUT_LIMIT writes:", ARG, p + 1);
    for (uint32_t i = 0; i < n && i < 16u; i++) printf(" 0x%02X", tps_lim_log[p][i]);
    printf("  PS_ON at %llu ms, restore at %llu ms, recap_n %u\n", (unsigned long long)L.t_on, (unsigned long long)L.t_rel, ram_r32(O_V20 + 0x0Cu));
    CHECK(ram_r32(4) == 71u, "version %u, expected 27", ram_r32(4));
    expect_safe_common();
    const uint8_t full = p == 0 ? 0x50u : 0xD0u;   /* v22: mask 2 = J2 Current_Limit_EN 0 at every voltage, J3 EN 1 */
    switch (ARG) {
    case 0:
        CHECK(L.step == 6, "only %d of 6 ceiling changes completed", L.step);
        CHECK(ram_r32(O_V20 + 0x0Cu) == 6u, "recap_n %u, expected 6", ram_r32(O_V20 + 0x0Cu));
        CHECK(SK.caps_rx == 7u && SK.psrdy_ok == 7u, "caps %u psrdy %u, expected 7 / 7 (1 attach + 6 live)", SK.caps_rx, SK.psrdy_ok);
        CHECK(SK.hr_rx == 0 && SK.hr_tx == 0 && SK.sr_rx == 0 && SK.psrdy_badv == 0 && SK.proto_err == 0, "reset or protocol error");
        CHECK(n == 2 && tps_lim_log[p][0] == 0xA8u && tps_lim_log[p][1] == full,
              "IOUT_LIMIT writes n=%u [0]=0x%02X: expected start 0xA8, 0x%02X and no write in any of the 6 live transitions", n, n ? tps_lim_log[p][0] : 0, full);
        CHECK(ram_r32(O_EXT_PFN(p)) == 0u, "port faults %u", ram_r32(O_EXT_PFN(p)));
        expect_contract(5000);
        break;
    case 8: {
        CHECK(L.step == 6, "only %d of 6 ceiling changes completed", L.step);
        CHECK(n == 2 && tps_lim_log[p][0] == 0xA8u && tps_lim_log[p][1] == 0xD0u, "J3 IOUT_LIMIT writes n=%u [0]=0x%02X [1]=0x%02X: must be start 0xA8 -> 0xD0 and no write during any transition", n, tps_lim_log[p][0], tps_lim_log[p][1]);
        CHECK(SK.caps_rx == 7u && SK.psrdy_ok == 7u && SK.hr_rx == 0 && SK.hr_tx == 0 && SK.sr_rx == 0 && SK.psrdy_badv == 0 && SK.proto_err == 0, "caps %u psrdy %u hr %u/%u", SK.caps_rx, SK.psrdy_ok, SK.hr_rx, SK.hr_tx);
        CHECK(ram_r32(O_EXT_PFN(p)) == 0u && sim_tcpp_trips(p) == 0u && ram_r32(O_XF(p) + 0x24u) == 0u, "port faults %u / TCPP02 trips %u", ram_r32(O_EXT_PFN(p)), sim_tcpp_trips(p));
        uint32_t nw = 0, nbig = 0; double worst = 0.0; uint64_t last_t = 0; uint32_t last_ref = 0; int have = 0;
        for (uint32_t i = 0; i < ref_log_n && i < 512u; i++) {
            if (ref_log[i].port != p || ref_log[i].t_us < L.t_on * 1000ull) continue;
            if (have && ref_log[i].t_us - last_t < 100000ull) {
                int dl = (int)ref_log[i].ref - (int)last_ref; if (dl < 0) dl = -dl;
                double dt_ms = (double)(ref_log[i].t_us - last_t) / 1000.0, dv = dl * 0.01;
                nw++; if (dl > 20) nbig++;
                if (dt_ms < 1.9) CHECK(0, "REF writes %.2f ms apart (step_ms 2)", dt_ms);
                if (dv / dt_ms > worst) worst = dv / dt_ms;
            }
            have = 1; last_t = ref_log[i].t_us; last_ref = ref_log[i].ref;
        }
        printf("  v21 slew: %u REF steps inside ramps, worst average slew %.3f V/ms, steps above 20 LSB %u\n", nw, worst, nbig);
        CHECK(nw >= 120u && nbig == 0u, "REF steps %u, steps above 20 LSB %u", nw, nbig);
        CHECK(worst <= 0.11, "average VBUS slew %.3f V/ms above 0.1 V/ms", worst);
        expect_contract(5000);
        break; }
    case 9: case 10: {
        uint32_t b = O_XF(p);
        uint32_t ring_n = ram_r32(b + 0x4Cu), fast = ram_r32(b + 0x48u), tref = ram_r32(b + 0x30u);
        printf("  v21 trip: injected at %llu ms, port fault seen at %llu ms (%llu ms), fast_n %u, trip_ref 0x%03X, since_req %u since_step %u, ring_n %u frozen %u first_code %u\n",
               (unsigned long long)L.t_inj, (unsigned long long)L.t_det, (unsigned long long)(L.t_det - L.t_inj), fast, tref, ram_r32(b + 0x3Cu), ram_r32(b + 0x44u), ring_n, ram_r32(b + 0x50u), ram_r32(b + 0x54u));
        CHECK(L.inj && L.det, "overload not injected / no port fault (inj %d det %d)", L.inj, L.det);
        CHECK(ram_r32(b + 0x28u) == 26u && ram_r32(b + 0x24u) >= 1u && L.res_det == 3u, "trip code %u n_ocp %u result %u: expected TC_OCP_VBUS (26) during a running transition", ram_r32(b + 0x28u), ram_r32(b + 0x24u), L.res_det);
        CHECK(ARG == 10 ? (tref > 0x1A4u && tref <= 0x334u) : (tref > 0x1A4u && tref < 0x334u && ram_r32(b + 0x3Cu) > 0u), "trip REF 0x%03X / since_req %u: not inside the 5 -> 9 V ramp", tref, ram_r32(b + 0x3Cu));
        CHECK(ram_r32(b + 0x50u) == 1u && ram_r32(b + 0x54u) == 26u && ring_n >= 16u, "ring not frozen on the first fault (frozen %u first %u n %u)", ram_r32(b + 0x50u), ram_r32(b + 0x54u), ring_n);
        if (ARG == 9) {
            CHECK(fast >= 1u && L.t_det - L.t_inj <= 8u, "1 ms FLGn poll: fault seen %llu ms after the overload, fast_n %u", (unsigned long long)(L.t_det - L.t_inj), fast);
            CHECK(ram_r32(b + 0x44u) <= 8u, "trip %u ms after the last REF write", ram_r32(b + 0x44u));
        } else CHECK(fast == 0u, "fast_n %u with fast_flg = 0", fast);
        uint32_t prev_ms = 0; int have = 0, bad = 0, collapsed = 0;
        for (uint32_t k = 0; k < 16u; k++) {                                            /* oldest -> newest */
            uint32_t i = (ring_n + k) & 15u, w0 = ram_r32(b + 0x60u + i * 8u), w1 = ram_r32(b + 0x64u + i * 8u);
            uint32_t ms = w0 >> 16, ref = w1 >> 16, vb = w1 & 0xFFFFu;
            if (have && (((ms - prev_ms) & 0xFFFFu) < 1u || ((ms - prev_ms) & 0xFFFFu) > 15u)) bad++;
            if (ref < 0x1A4u || ref > 0x334u) bad++;
            if (vb < 1000u) collapsed++; else if (vb < 4000u || vb > 9800u) bad++;
            prev_ms = ms; have = 1;
        }
        if (ARG == 9) CHECK(collapsed >= 1 && collapsed <= 2, "fast poll: %d collapsed samples in the ring (expect the trip sample, at most 2)", collapsed);
        else CHECK(collapsed >= 8, "100 ms poll: only %d collapsed samples (the ramp keeps writing REF into the open switch)", collapsed);
        CHECK(bad == 0, "ring: %d implausible samples", bad);
        break; }
    case 1:                                                                             /* 20 V at once: HV path writes the 20 V limit before the REF ramp, no 0xFF afterwards */
        CHECK(n == 2 && tps_lim_log[p][0] == 0xA8u && tps_lim_log[p][1] == full, "writes n=%u [0]=0x%02X [1]=0x%02X, expected 0xA8 -> 0x%02X", n, tps_lim_log[p][0], tps_lim_log[p][1], full);
        CHECK((ram_r32(O_V20 + 0x08u) & 3u) == 0u, "ilim_start_run 0x%x still set", ram_r32(O_V20 + 0x08u));
        expect_contract(20000);
        break;
    case 2:
        CHECK(n == 2 && tps_lim_log[p][0] == 0xA8u && tps_lim_log[p][1] == full, "writes n=%u [0]=0x%02X", n, tps_lim_log[p][0]);
        CHECK(L.t_rel >= L.t_on + 400u && L.t_rel <= L.t_on + 540u, "restore %llu ms after PS_ON, expected 400..540 (1000 clamped to 400)", (unsigned long long)(L.t_rel - L.t_on));
        expect_contract(5000);
        break;
    case 3: case 6:
        CHECK(n == 1 && tps_lim_log[p][0] == full, "writes n=%u [0]=0x%02X, expected only 0x%02X (start limit off)", n, tps_lim_log[p][0], full);
        CHECK(ram_r32(O_V20 + 0x08u) == 0u, "ilim_start_run %u", ram_r32(O_V20 + 0x08u));
        expect_contract(5000);
        break;
    case 5:
        CHECK(L.n == 1, "ceiling change not made");
        CHECK(ram_r32(O_PDP(p)) == 17u, "PE state %u, expected DISABLED(17) for a non-PD sink", ram_r32(O_PDP(p)));
        CHECK((ram_r32(O_PDP(p) + 0x14u) & 0xFFu) == L.pcnt0, "caps counter %u -> %u: Source_Capabilities sent into a non-PD sink", L.pcnt0, ram_r32(O_PDP(p) + 0x14u) & 0xFFu);
        CHECK(ram_r32(O_PSTATE(p)) == PS_ON && sim_vbus(p) > 4.75 && sim_vbus(p) < 5.25 && sim_tps_ref(p) == 0x1A4u, "5 V output disturbed: state %u VBUS %.2f REF 0x%x", ram_r32(O_PSTATE(p)), sim_vbus(p), sim_tps_ref(p));
        CHECK(first_hv_ref_us(p) == 0 && ram_r32(O_EXT_PFN(p)) == 0u, "REF above 5 V or port fault");
        break;
    default:                                                                            /* 4: J3 startup, 7: 20 V offered but the sink stays at 5 V */
        CHECK(n == 2 && tps_lim_log[p][0] == 0xA8u && tps_lim_log[p][1] == full, "writes n=%u [0]=0x%02X [1]=0x%02X, expected 0xA8 -> 0x%02X", n, tps_lim_log[p][0], tps_lim_log[p][1], full);
        CHECK(L.t_rel >= L.t_on + 200u && L.t_rel <= L.t_on + 330u, "restore %llu ms after PS_ON, expected 200..330", (unsigned long long)(L.t_rel - L.t_on));
        CHECK((ram_r32(O_V20 + 0x08u) & 3u) == 0u, "ilim_start_run 0x%x", ram_r32(O_V20 + 0x08u));
        expect_contract(5000);
        break;
    }
}

static int ps_ok_on(int p) { return ram_r32(O_PSTATE(p)) == PS_ON && SK.contract_mv == 9000 && ram_r32(O_PDP(p)) == 8u; }

/* ---------------- v22: Current_Limit_EN = 0 at every voltage, FPWM, bounded ErrorRecovery ---------------- */
#define O_V22 0x6E0u
#define O_LONGRETRY(p) (O_V22 + 0x08u + (uint32_t)(p) * 4u)
static struct { int step, n; uint64_t t_on, t_set, t_ok; uint32_t want_psrdy, caps0, pf0, prev_er, hold_n, holds[10]; int saw_pfault, inj, rec, ph; double vmin, vmax; } W;
static const int WSEQ[] = { 9000, 15000, 20000, 15000, 9000, 5000, 9000 };
static void s_v22(int a)
{
    memset(&W, 0, sizeof W);
    ARG = a;
    S.v22 = 1; sim_inject_hv_limit = (a == 14) ? 8.0 : 0.0;
    S.maxmv = 5000u; SP.sink_max_mv = 20000;
    SP.sink_port = (a == 2 || a == 3 || a == 6) ? 0 : 1;
    switch (a) {
    case 3: S.maxmv = 20000u; break;                                                    /* J2 cold start at 20 V */
    case 4: S.maxmv = 15000u; SP.sink_max_mv = 15000; break;                            /* J3 cold start at 15 V */
    case 5: S.maxmv = 9000u; SP.sink_max_mv = 9000; break;                              /* J3 cold start at 9 V */
    case 6: S.maxmv = 9000u; SP.sink_max_mv = 9000; break;                              /* J2 cold start at 9 V */
    case 7: SP.sink_port = 0; S.maxmv = 20000u; S.keepmask = 1; S.bw_off[0] = 0x4C0u; S.bw_val[0] = 1u; break;   /* J2 mask bit 0 = 1: Current_Limit_EN = 1 at 5 / 9 / 15 / 20 V */
    case 8: S.maxmv = 9000u; SP.sink_max_mv = 9000; S.bw_off[0] = O_V22; S.bw_val[0] = 0u; break;                  /* fpwm = 0: MODE 0xA0 (PFM) */
    case 20: case 21: S.maxmv = 20000u; SP.trans_load_set = 1; SP.i_trans_ma = 0u; if (a == 21) { S.bw_off[0] = O_V22; S.bw_val[0] = 0u; } break;   /* 20 -> 5 V with no sink load: FPWM / PFM */
    case 10: case 11: S.ports = 3; S.ilim = 127; S.maxmv = 9000u; SP.sink_max_mv = 9000; break;   /* persistent SW_OCP / TCPP02 OCP */
    case 12: case 13: case 14: S.ports = 3; S.maxmv = 5000u; break;                     /* SCP / OVP / VBUS_HIGH: latch class */
    default: break;
    }
}
static uint8_t w_mode(int p) { return (uint8_t)(ram_r32(PORT(p) + 0x50u) >> 16); }
static void t_v22(void)
{
    if (S.ph == 0 && ram_r32(0) == MAGIC) {
        CHECK(ram_r32(4) == 71u, "version %u", ram_r32(4));
        CHECK(ram_r32(O_V16_MASK) == 0u && ram_r32(0x500u) == 0u && ram_r32(0x504u) == 0u && ram_r32(O_V22) == 1u, "v22 defaults mask %u ilim_start %u/%u fpwm %u", ram_r32(O_V16_MASK), ram_r32(0x500u), ram_r32(0x504u), ram_r32(O_V22));
    }
    common_tick();
    int p = SP.sink_port;
    uint64_t t = T();
    uint32_t ps = ram_r32(O_PSTATE(p));
    if (ps == PS_PFAULT) W.saw_pfault = 1;
    if (!W.t_on && ps == PS_ON) W.t_on = t;
    if (ARG == 20 || ARG == 21) {
        if (S.ph != 3 || W.ph) return;
        if (SK.contract_mv == 20000 && !W.t_set) W.t_set = t;
        if (W.t_set && t >= W.t_set + 300u) { SP.sink_req_pos = 1; sink_send_ctrl(7); W.ph = 1; }
        return;
    }
    if (ARG >= 10) {
        uint32_t ern = ram_r32(O_EXT2_ERECOV(p));
        if (ern > W.prev_er && W.hold_n < 10u) { W.holds[W.hold_n++] = ram_r32(O_EXT2_HOLD(p)); W.prev_er = ern; }
        if (!W.t_on) return;
        uint64_t d = t - W.t_on;
        if (ARG == 10 && !W.inj && d >= 300u) { SP.i_extra_ma = 1300u; W.inj = 1; }                /* 3.8 A on a 9 V contract: SW_OCP 3.5 A for 50 ms */
        if (ARG == 11 && !W.inj && d >= 300u) { SP.i_extra_ma = 4200u; W.inj = 1; }                /* above the 4.2 A TCPP02 threshold */
        if (ARG == 12 && !W.inj && d >= 300u) { tps_st_force[p] = 0x80u; W.inj = 1; }              /* SCP */
        if (ARG == 13 && !W.inj && d >= 300u) { tps_st_force[p] = 0x20u; W.inj = 1; }              /* OVP */
        if (ARG == 14 && !W.inj && d >= 300u) { SP.gain_err[p] = 0.3; W.inj = 1; }                 /* VBUS 6.5 V on a 5 V contract: > 5.8 V */
        if (ARG == 10 || ARG == 11) {
            if (!W.rec && W.hold_n >= 6u) { SP.i_extra_ma = 0; W.rec = 1; W.t_ok = t; }            /* the sink calms down: the next retry must succeed */
        }
        return;
    }
    if (ARG == 1 || ARG == 2) {
        const int nst = 7;
        if (W.step >= nst || !W.t_on) return;
        if (W.step == 0 && W.n == 0) { if (SK.contract_mv != 5000 || t < W.t_on + 600u) return; W.n = 1; }
        if (W.n == 1) {
            ram_w32(O_PD + 0x08u, (uint32_t)WSEQ[W.step]); W.n = 2; W.t_set = t; W.want_psrdy = SK.psrdy_ok + 1u; W.caps0 = SK.caps_rx; W.vmin = 99.0; W.vmax = 0.0;
            W.pf0 = ram_r32(O_EXT_PFN(p));
            return;
        }
        double v = sim_vbus(p); if (v < W.vmin) W.vmin = v; if (v > W.vmax) W.vmax = v;
        if (W.n == 2 && SK.contract_mv == WSEQ[W.step] && SK.psrdy_ok == W.want_psrdy && ps == PS_ON && ram_r32(O_PDP(p)) == 8u) { W.n = 3; W.t_ok = t; }
        if (W.n == 2 && t > W.t_set + 3000u) { CHECK(0, "step %d (%d mV): no contract after 3 s (contract %d, state %u)", W.step, WSEQ[W.step], SK.contract_mv, ps); W.step = 99; return; }
        if (W.n == 3 && t >= W.t_ok + 300u) {
            int mv = WSEQ[W.step];
            CHECK(SK.caps_rx == W.caps0 + 1u, "step %d: %u Source_Capabilities for one ceiling change", W.step, SK.caps_rx - W.caps0);
            CHECK(sim_vbus(p) > mv * 0.95 / 1000.0 && sim_vbus(p) < mv * 1.05 / 1000.0, "step %d: VBUS %.3f V for %d mV", W.step, sim_vbus(p), mv);
            CHECK(ram_r32(O_EXT_PFN(p)) == W.pf0 && ps == PS_ON, "step %d: port fault / state %u", W.step, ps);
            CHECK(w_mode(p) == 0xA2u && (ram_r32(PORT(p) + 0x4Cu) >> 16 & 0xFFu) == 0x50u, "step %d: TPS MODE 0x%02X IOUT_LIMIT 0x%02X, expected 0xA2 / 0x50", W.step, w_mode(p), (unsigned)(ram_r32(PORT(p) + 0x4Cu) >> 16 & 0xFFu));
            CHECK(W.vmin > ((mv < (W.step ? WSEQ[W.step - 1] : 5000) ? mv : (W.step ? WSEQ[W.step - 1] : 5000)) * 0.9 / 1000.0) && W.vmax < ((mv > (W.step ? WSEQ[W.step - 1] : 5000) ? mv : (W.step ? WSEQ[W.step - 1] : 5000)) * 1.07 / 1000.0),
                  "step %d: VBUS %.2f..%.2f V left the window between the two voltages (FPWM undershoot / overshoot)", W.step, W.vmin, W.vmax);
            W.step++; W.n = 1;
        }
    }
}
static void e_v22(void)
{
    int p = SP.sink_port, o = 1 - p;
    uint32_t n = tps_lim_n[p];
    printf("  v22[%d]: port%d IOUT_LIMIT writes(%u):", ARG, p + 1, n);
    for (uint32_t i = 0; i < n && i < 8u; i++) printf(" 0x%02X", tps_lim_log[p][i]);
    printf("  MODE 0x%02X  holds(%u):", w_mode(p), W.hold_n);
    for (uint32_t i = 0; i < W.hold_n; i++) printf(" %u", W.holds[i]);
    printf("  faults %u consec %u latched %u long_retry_n %u last %u state %u pack_max %u mV\n", ram_r32(O_EXT_PFN(p)), ram_r32(O_EXT2_CONSEC(p)), ram_r32(O_EXT2_LATCH(p)), ram_r32(O_LONGRETRY(p)), ram_r32(O_EXT2_LAST(p)), ram_r32(O_PSTATE(p)), ram_r32(O_V22 + 4u));
    CHECK(ram_r32(O_PD + 0x38u) == 0u, "HardFault");
    CHECK(ram_r32(4) == 71u, "version %u", ram_r32(4));
    if (ARG == 1 || ARG == 2) {
        expect_safe_common();
        CHECK(W.step == 7, "only %d of 7 live transitions completed (5 -> 9 -> 15 -> 20 -> 15 -> 9 -> 5 -> 9 V)", W.step);
        CHECK(n == 1u && tps_lim_log[p][0] == 0x50u, "IOUT_LIMIT writes n=%u [0]=0x%02X: expected exactly one write, 0x50 (Current_Limit_EN = 0), for the whole sweep", n, n ? tps_lim_log[p][0] : 0);
        CHECK(ram_r32(0x500u + 0x08u) == 0u, "start-up limit active (0x%x)", ram_r32(0x500u + 0x08u));
        CHECK(SK.caps_rx == 8u && SK.psrdy_ok == 8u && SK.hr_rx == 0 && SK.hr_tx == 0 && SK.sr_rx == 0 && SK.psrdy_badv == 0 && SK.proto_err == 0, "caps %u psrdy %u hr %u/%u", SK.caps_rx, SK.psrdy_ok, SK.hr_rx, SK.hr_tx);
        CHECK(ram_r32(O_EXT_PFN(p)) == 0u && sim_tcpp_trips(p) == 0u && ram_r32(O_EXT_PFN(o)) == 0u, "port faults %u / TCPP02 trips %u", ram_r32(O_EXT_PFN(p)), sim_tcpp_trips(p));
        CHECK(ram_r32(O_V22 + 4u) > 10500u && ram_r32(O_V22 + 4u) < 16000u, "PACK_P maximum %u mV", ram_r32(O_V22 + 4u));
        expect_contract(9000);
    } else if (ARG == 7) {
        expect_contract(20000);
        CHECK(n == 1u && tps_lim_log[p][0] == 0xD0u, "IOUT_LIMIT writes n=%u [0]=0x%02X, expected only 0xD0 (mask bit set: Current_Limit_EN = 1 at 5 / 9 / 15 / 20 V)", n, n ? tps_lim_log[p][0] : 0);
        CHECK(ram_r32(O_EXT_PFN(p)) == 0u, "port faults %u", ram_r32(O_EXT_PFN(p)));
    } else if (ARG == 8) {
        expect_contract(9000);
        CHECK(w_mode(p) == 0xA0u, "fpwm = 0: TPS MODE 0x%02X, expected 0xA0", w_mode(p));
        CHECK(ram_r32(O_EXT_PFN(p)) == 0u, "port faults %u", ram_r32(O_EXT_PFN(p)));
    } else if (ARG == 20 || ARG == 21) {
        expect_contract(5000);
        CHECK(SK.psrdy_badv == 0, "PS_RDY outside vSrcNew");
        printf("  v22 20 -> 5 V, no sink load, MODE 0x%02X: hr %u/%u psrdy_ok %u transition %u ms, port faults %u (last %u), PACK_P max %u mV\n", w_mode(p), SK.hr_tx, SK.hr_rx, SK.psrdy_ok,
               ram_r32(O_PDP(p) + 0x1Cu), ram_r32(O_EXT_PFN(p)), ram_r32(O_EXT2_LAST(p)), ram_r32(O_V22 + 4u));
        if (ARG == 20) {
            CHECK(w_mode(p) == 0xA2u, "MODE 0x%02X", w_mode(p));
            CHECK(ram_r32(O_EXT_PFN(p)) == 0u && SK.hr_rx == 0 && SK.hr_tx == 0 && SK.psrdy_ok == 2u, "FPWM must pull a no-load 20 -> 5 V down: faults %u hr %u/%u psrdy %u", ram_r32(O_EXT_PFN(p)), SK.hr_tx, SK.hr_rx, SK.psrdy_ok);
            CHECK(ram_r32(O_V22 + 4u) < 16000u, "PACK_P rose to %u mV while the output energy returned", ram_r32(O_V22 + 4u));
        } else CHECK(w_mode(p) == 0xA0u, "MODE 0x%02X", w_mode(p));
    } else if (ARG >= 3 && ARG <= 6) {
        int mv = ARG == 3 ? 20000 : ARG == 4 ? 15000 : 9000;
        expect_contract(mv);
        CHECK(n == 1u && tps_lim_log[p][0] == 0x50u, "IOUT_LIMIT writes n=%u [0]=0x%02X, expected only 0x50", n, n ? tps_lim_log[p][0] : 0);
        CHECK(w_mode(p) == 0xA2u, "TPS MODE 0x%02X, expected 0xA2 (OE + HICCUP + FPWM)", w_mode(p));
        CHECK(ram_r32(O_EXT_PFN(p)) == 0u && sim_tcpp_trips(p) == 0u, "port faults %u, TCPP02 trips %u", ram_r32(O_EXT_PFN(p)), sim_tcpp_trips(p));
    } else if (ARG == 10 || ARG == 11) {
        CHECK(!W.saw_pfault, "the port latched PS_PFAULT on a recoverable fault");
        CHECK(ram_r32(O_FAULT) == 0u, "global fault %u", ram_r32(O_FAULT));
        CHECK(ram_r32(O_EXT2_LATCH(p)) == 0u && ram_r32(O_EXT2_LATCH(o)) == 0u, "latched flag set");
        CHECK(W.hold_n >= 6u && W.holds[0] == 100u && W.holds[1] == 1000u && W.holds[2] == 3000u && W.holds[3] == 5000u && W.holds[4] == 5000u && W.holds[5] == 5000u,
              "hold sequence (%u: %u %u %u %u %u %u), expected 100 1000 3000 5000 5000 5000", W.hold_n, W.holds[0], W.holds[1], W.holds[2], W.holds[3], W.holds[4], W.holds[5]);
        CHECK(ram_r32(O_LONGRETRY(p)) >= 3u, "long_retry_n %u, expected >= 3", ram_r32(O_LONGRETRY(p)));
        CHECK(W.rec, "the overload was never released");
        CHECK(ps_ok_on(p), "port did not recover after the sink calmed down (state %u contract %d)", ram_r32(O_PSTATE(p)), SK.contract_mv);
        CHECK(ram_r32(O_EXT2_LAST(p)) == (ARG == 10 ? 39u : 26u) || ram_r32(O_EXT2_LAST(p)) == 31u || ram_r32(O_EXT2_LAST(p)) == 37u, "last port fault %u", ram_r32(O_EXT2_LAST(p)));
        CHECK(ram_r32(O_EXT_PFN(o)) == 0u && ram_r32(O_PSTATE(o)) == PS_UNATT, "the other port was affected: faults %u state %u", ram_r32(O_EXT_PFN(o)), ram_r32(O_PSTATE(o)));
    } else if (ARG >= 12 && ARG <= 14) {
        uint32_t want = ARG == 14 ? 33u : 15u;
        CHECK(ram_r32(O_FAULT) == 0u, "global fault %u (port-level fault expected)", ram_r32(O_FAULT));
        CHECK(ram_r32(O_EXT2_LAST(p)) == want, "last port fault %u, expected %u", ram_r32(O_EXT2_LAST(p)), want);
        CHECK(ram_r32(O_PSTATE(p)) == PS_PFAULT && ram_r32(O_EXT2_LATCH(p)) == 1u && ram_r32(O_EXT2_CONSEC(p)) == 4u, "hardware-safety fault must latch after 3 retries: state %u latched %u consec %u", ram_r32(O_PSTATE(p)), ram_r32(O_EXT2_LATCH(p)), ram_r32(O_EXT2_CONSEC(p)));
        CHECK(W.hold_n == 3u && W.holds[0] == 100u && W.holds[1] == 1000u && W.holds[2] == 3000u, "holds %u: %u %u %u", W.hold_n, W.holds[0], W.holds[1], W.holds[2]);
        CHECK(ram_r32(O_LONGRETRY(p)) == 0u, "long_retry_n %u on a latch-class fault", ram_r32(O_LONGRETRY(p)));
        CHECK(sim_vbus(p) < 0.8 && !sim_tps_en(p) && !sim_gate(p), "latched port not off: VBUS %.2f EN %d gate %d", sim_vbus(p), sim_tps_en(p), sim_gate(p));
    }
}

/* ---------------- v23: no stall across ports ---------------- */
/* J3 (port 2) is the PD sink and negotiates 9 V; J2 (port 1) carries an Rd-only auxiliary sink (no PD, like the Anker 30 W of the bench dump) that is disturbed while J3 is in
 * PE_TRANS_WAIT / PE_TRANS_PWR. v22 blocked the one main loop in J2's shutdown (vbus_off 300 / 150 ms) and J3 missed PD_T_PWR_LIMIT (280 ms): err 0x4, Hard Reset, five times, PE_DISABLED.
 * Required: J3 completes the contract with err 0, 0 Hard Resets, and its port_task keeps running every few ms (gap meter on UCPD_SR reads, port_t.sr_n).
 * kind 0: J2 detaches d ms after the Accept   kind 1: J2 overloaded (TCPP02 OCP -> ErrorRecovery) d ms after the Accept
 * kind 3: J2 and J3 attach together, J2 detaches d ms after the attach (the brief CC detach of the bench; d walks through J2's CHECK, TPS, GATE, RISE, ON and J3's whole negotiation)
 * kind 2: J3 holds a 5 V contract, asks for 9 V, and the J2 partner sends a PD Hard Reset d ms after the Accept (J2 runs the Hard Reset cycle: vbus_off 150 ms, vSafe0V, tSrcRecover, CHECK, TPS, ...) */
#define O_SRN(p) (PORT(p) + 0x9Cu)
#define O_PDERR(p) (O_PDP(p) + 0x7Cu)
#define O_PDHRN(p) (O_PDP(p) + 0x14u)
static struct { int kind, d; uint32_t last_sr; uint64_t last_us, max_gap_us, t_ev, aux_at; int aux_done, ev; } PV;
static void s_peer(int a)
{
    memset(&PV, 0, sizeof PV);
    PV.kind = a / 1000; PV.d = a % 1000 - 500;
    SP.sink_port = 1; S.ports = 3; S.v22 = 1;
    PV.aux_at = 50u;
    if (PV.kind == 0 || PV.kind == 1) S.attach_delay_ms = 700u;
    if (PV.kind == 2) { S.attach_delay_ms = 700u; SP.sink_req_pos = 1; }
}
static void t_peer(void)
{
    common_tick();
    uint64_t us = sim_us();
    if (S.ph >= 3) {
        uint32_t n = ram_r32(O_SRN(1));
        if (n != PV.last_sr) {
            if (n > PV.last_sr && PV.last_sr != 0u && us - PV.last_us > PV.max_gap_us) PV.max_gap_us = us - PV.last_us;
            PV.last_sr = n; PV.last_us = us;
        }
    }
    if (S.ph >= 2 && !PV.aux_done && PV.kind != 3 && T() >= S.t_dsg + PV.aux_at) { aux_attach(); PV.aux_done = 1; }
    switch (PV.kind) {
    case 0: case 1:
        if (!PV.ev && SK.accept_rx >= 1) { PV.ev = 1; PV.t_ev = T(); }
        if (PV.ev == 1 && T() >= PV.t_ev + (uint64_t)PV.d) {
            if (PV.kind == 0) aux_detach(); else SP.aux_load_ma = 5500;
            PV.ev = 2;
        }
        break;
    case 3:
        if (!PV.ev && S.ph >= 3) { aux_attach(); PV.ev = 1; PV.t_ev = T(); }
        if (PV.ev == 1 && T() >= PV.t_ev + (uint64_t)PV.d) { aux_detach(); PV.ev = 2; }
        break;
    case 2:
        if (PV.ev == 0 && SK.contract_mv == 5000 && S.ph >= 3 && T() >= S.t_att + 800u) { uint32_t rdo = (2u << 28) | (300u << 10) | 300u; sink_send_data(2, &rdo, 1); PV.ev = 1; }   /* J3 holds 5 V; now it asks for 9 V */
        if (PV.ev == 1 && SK.accept_rx >= 2) { PV.ev = 2; PV.t_ev = T(); }
        if (PV.ev == 2 && T() >= PV.t_ev + (uint64_t)PV.d) { aux_send_hard_reset(); PV.ev = 3; }
        break;
    }
}
static void e_peer(void)
{
    int p = 1;
    expect_contract(9000);
    CHECK(SK.hr_rx == 0 && SK.hr_tx == 0 && SK.sr_rx == 0 && SK.retries == 0, "J3 PD session disturbed: hr %u/%u soft resets %u retries %u", SK.hr_rx, SK.hr_tx, SK.sr_rx, SK.retries);
    CHECK(((ram_r32(O_PDHRN(p)) >> 16) & 0xFFu) == 0u, "J3 PE hard resets this attach %u", (ram_r32(O_PDHRN(p)) >> 16) & 0xFFu);
    CHECK(ram_r32(O_PDERR(p)) == 0u, "J3 PE err 0x%x (0x4 = PD_T_PWR_LIMIT missed)", ram_r32(O_PDERR(p)));
    CHECK(ram_r32(O_PDERR(p)) == 0u || !(ram_r32(O_PDERR(p)) & 4u), "PD_ERR_PWR_TIMEOUT");
    CHECK(PV.max_gap_us <= 30000ull, "J3 port_task stalled %.1f ms by the other port (v22: 300 ms and more)", PV.max_gap_us / 1000.0);
    if (PV.kind == 0) { CHECK(!sim_aux_att && sim_vbus(0) < 0.8 && !sim_tps_en(0) && !sim_gate(0), "J2 not shut down: VBUS %.2f EN %d gate %d", sim_vbus(0), sim_tps_en(0), sim_gate(0)); CHECK(ram_r32(O_PSTATE(0)) == PS_UNATT, "J2 state %u", ram_r32(O_PSTATE(0))); }
    if (PV.kind == 1) CHECK(ram_r32(O_EXT_PFN(0)) >= 1u, "J2 overload did not raise a port fault");
    if (PV.kind == 3) { CHECK(ram_r32(O_PSTATE(0)) == PS_UNATT && sim_vbus(0) < 0.8 && !sim_tps_en(0), "J2 after the brief detach: state %u VBUS %.2f", ram_r32(O_PSTATE(0)), sim_vbus(0)); }
    if (PV.kind == 2) { CHECK(ram_r32(O_PDP(0) + 0x70u) >= 1u, "J2 PE received no Hard Reset (hr_rx %u)", ram_r32(O_PDP(0) + 0x70u)); CHECK(ram_r32(O_PSTATE(0)) == PS_ON && ram_r32(O_EXT_PFN(0)) == 0u, "J2 after its Hard Reset: state %u faults %u", ram_r32(O_PSTATE(0)), ram_r32(O_EXT_PFN(0))); }
    printf("  peer kind %d d %d: J3 port_task max gap %.1f ms, J3 err 0x%x hr %u, J2 state %u faults %u\n", PV.kind, PV.d, PV.max_gap_us / 1000.0, ram_r32(O_PDERR(p)), SK.hr_rx, ram_r32(O_PSTATE(0)), ram_r32(O_EXT_PFN(0)));
}
#define PEER_ARG(kind, d) ((kind) * 1000 + (d) + 500)


/* ---------------- v23: temperature telemetry (v23_t at 0x700) ---------------- */
#define O_V23 0x700u
#define V23_NTC_RAW(i) (O_V23 + 0x00u + 4u * (uint32_t)(i))
#define V23_NTC_C10(i) (O_V23 + 0x0Cu + 4u * (uint32_t)(i))
#define V23_NTC_OHM(i) (O_V23 + 0x18u + 4u * (uint32_t)(i))
#define V23_MCU_TS 0x724u
#define V23_VREFINT 0x728u
#define V23_VDDA 0x72Cu
#define V23_MCU_C10 0x730u
#define V23_BQ_RAW 0x734u
#define V23_BQ_SYS 0x738u
#define V23_BQ_OHM 0x73Cu
#define V23_BQ_C10 0x740u
#define V23_FLAGS 0x744u
static struct { int var; int bq_sel_done; } TV;
static double beta_ohm(double c) { return 10000.0 * exp(3950.0 * (1.0 / (c + 273.15) - 1.0 / 298.15)); }
static int32_t i32_at(uint32_t o) { return (int32_t)ram_r32(o); }
static void s_temp(int a)
{
    memset(&TV, 0, sizeof TV); TV.var = a;
    S.no_attach = 1; S.ports = 3;
    switch (a) {
    case 1: SP.ntc_r[0] = beta_ohm(-20.0); SP.ntc_r[1] = beta_ohm(60.0); SP.ntc_r[2] = beta_ohm(125.0); break;
    case 2: SP.ntc_r[0] = -1.0; SP.ntc_r[1] = 5.0; SP.ntc_r[2] = beta_ohm(25.0); break;
    case 3: SP.mcu_set = 1; SP.mcu_c10 = 850; SP.vdda_mv = 3000; break;
    case 4: SP.mcu_set = 1; SP.mcu_c10 = -200; SP.vdda_mv = 3600; break;
    case 5: SP.bq_ts1_set = 1; SP.bq_ts1_raw = 2867; break;
    case 6: case 7: case 8: SP.bq_ts1_set = 1; SP.bq_ts1_raw = a == 6 ? 4319 : a == 7 ? 8600 : 2; break;
    case 9: SP.ntc_r[0] = beta_ohm(-40.0); SP.ntc_r[1] = beta_ohm(148.0); SP.ntc_r[2] = beta_ohm(-45.0); break;
    }
}
static void t_temp(void)
{
    common_tick();
    if (TV.var >= 6 && TV.var <= 8 && !TV.bq_sel_done) { sim_bq_set(4, 0x18); TV.bq_sel_done = 1; }   /* TEMP_SEL = 1 as a board with the pack thermistors fitted would have it */
}
static void expect_c10(const char *n, int32_t got, double want_c, double tol_c)
{
    CHECK(got != -32768 && fabs(got / 10.0 - want_c) <= tol_c, "%s = %.1f C, expected %.1f +-%.2f", n, got / 10.0, want_c, tol_c);
}
static void e_temp(void)
{
    uint32_t fl = ram_r32(V23_FLAGS);
    CHECK(ram_r32(4) == 71u, "version %u", ram_r32(4));
    expect_safe_common();
    CHECK(sim_ntc_reads >= 3u * 6u && sim_ntc_nobias == 0u, "NTC channel read %u times, %u without NTC_BIAS high", sim_ntc_reads, sim_ntc_nobias);
    CHECK(sim_ntc_bias_age_min_us >= 1000ull, "NTC read %llu us after NTC_BIAS rose (< 1 ms)", (unsigned long long)sim_ntc_bias_age_min_us);
    CHECK(sim_ts_reads_off == 0u, "TS / VREFINT channel read with TSEN / VREFEN clear: %u", sim_ts_reads_off);
    for (int i = 0; i < sim_chg_n; i++) CHECK(sim_chg_ev[i].ev != CHGEV_CHG_EN, "PC0 rose (charging enabled) at event %d without a BQ25756 / charge sequence", i);
    CHECK(sim_i2c_6b > 0u, "v26 never probed the BQ25756 (0x6B)");   /* no BQ25756 in the simulator: every transfer NACKs, so the charger stays unconfigured and PC0 (CHG_CE_MCU) stays LOW = charging disabled */
    CHECK((sim_gpio_odr(2) & 1u) == 0u && ((sim_gpio_moder(2) >> 0) & 3u) == 1u, "PC0 (CHG_CE_MCU) must stay LOW (charging disabled) without a verified BQ25756: ODR 0x%x", sim_gpio_odr(2));
    CHECK((sim_gpio_odr(2) & 4u) == 4u && ((sim_gpio_moder(2) >> 4) & 3u) == 1u, "PC2 (U11 EN) must be a push-pull output driven HIGH: ODR 0x%x MODER 0x%x", sim_gpio_odr(2), sim_gpio_moder(2));
    CHECK(ram_r32(0x800) == 0u && ram_r32(0x818) == 0u && (ram_r32(0x81C) & 1u), "v26 block: cfg_ok %u ce_allowed %u block 0x%x", ram_r32(0x800), ram_r32(0x818), ram_r32(0x81C));
    CHECK(((sim_gpio_moder(2) >> 22) & 3u) == 0u, "PC11 (AFE_BOOT) not Hi-Z after the boot pulse: MODER 0x%x", (sim_gpio_moder(2) >> 22) & 3u);
    uint32_t sel = TV.var >= 6 && TV.var <= 8;
    CHECK(((fl >> 7) & 1u) == sel && (ram_r32(V23_BQ_SYS) & 0x18u) == (sel ? 0x18u : 0x10u), "BQ76920 SYS_CTRL1 0x%02x flags 0x%x (TEMP_SEL stays 0 in die mode)", ram_r32(V23_BQ_SYS), fl);
    CHECK(((fl >> 13) & 1u) == 1u, "BQ76920 TS1 not read (flags 0x%x)", fl);
    /* defaults of the other groups when a scenario does not touch them */
    if (TV.var != 3 && TV.var != 4) { expect_c10("STM32 die", i32_at(V23_MCU_C10), 30.0, 0.6); CHECK(ram_r32(V23_VDDA) >= 3290u && ram_r32(V23_VDDA) <= 3310u, "VDDA %u mV", ram_r32(V23_VDDA)); }
    if (TV.var != 1 && TV.var != 2 && TV.var != 9) for (int i = 0; i < 3; i++) {
        expect_c10("NTC 25 C", i32_at(V23_NTC_C10(i)), 25.0, 0.3);
        CHECK(ram_r32(V23_NTC_OHM(i)) >= 9900u && ram_r32(V23_NTC_OHM(i)) <= 10100u, "NTC%d %u ohm", i + 1, ram_r32(V23_NTC_OHM(i)));
        CHECK(((fl >> (1 + i)) & 1u) == 0u && ((fl >> (4 + i)) & 1u) == 0u && ((fl >> (8 + i)) & 1u) == 1u, "NTC%d flags 0x%x", i + 1, fl);
    }
    if (TV.var != 5 && TV.var != 6 && TV.var != 7 && TV.var != 8) { expect_c10("BQ76920 die", i32_at(V23_BQ_C10), 25.0, 0.3); CHECK(ram_r32(V23_BQ_OHM) == 0u, "BQ TS1 ohm in die mode %u", ram_r32(V23_BQ_OHM)); }
    switch (TV.var) {
    case 1: {
        static const double tc[3] = { -20.0, 60.0, 125.0 };
        for (int i = 0; i < 3; i++) {
            expect_c10("NTC", i32_at(V23_NTC_C10(i)), tc[i], 0.2);
            double r = beta_ohm(tc[i]); CHECK(fabs((double)ram_r32(V23_NTC_OHM(i)) - r) <= r * 0.004 + 4.0, "NTC%d %u ohm, expected %.0f", i + 1, ram_r32(V23_NTC_OHM(i)), r);
        }
        break; }
    case 2:
        CHECK(((fl >> 1) & 1u) == 1u && ((fl >> 4) & 1u) == 0u && i32_at(V23_NTC_C10(0)) == -32768 && ram_r32(V23_NTC_OHM(0)) == 0xFFFFFFFFu, "NTC1 open: flags 0x%x c10 %d ohm 0x%x", fl, i32_at(V23_NTC_C10(0)), ram_r32(V23_NTC_OHM(0)));
        CHECK(((fl >> 5) & 1u) == 1u && ((fl >> 2) & 1u) == 0u && i32_at(V23_NTC_C10(1)) == -32768 && ram_r32(V23_NTC_OHM(1)) < 100u, "NTC2 short: flags 0x%x c10 %d ohm %u", fl, i32_at(V23_NTC_C10(1)), ram_r32(V23_NTC_OHM(1)));
        expect_c10("NTC3", i32_at(V23_NTC_C10(2)), 25.0, 0.3);
        CHECK(((fl >> 3) & 1u) == 0u && ((fl >> 6) & 1u) == 0u && ((fl >> 10) & 1u) == 1u, "NTC3 flags 0x%x", fl);
        break;
    case 3: expect_c10("STM32 die", i32_at(V23_MCU_C10), 85.0, 0.5); CHECK(ram_r32(V23_VDDA) >= 2990u && ram_r32(V23_VDDA) <= 3010u, "VDDA %u mV (3000 expected)", ram_r32(V23_VDDA)); CHECK(((fl >> 11) & 3u) == 3u, "MCU flags 0x%x", fl); break;
    case 4: expect_c10("STM32 die", i32_at(V23_MCU_C10), -20.0, 0.5); CHECK(ram_r32(V23_VDDA) >= 3590u && ram_r32(V23_VDDA) <= 3610u, "VDDA %u mV (3600 expected)", ram_r32(V23_VDDA)); break;
    case 5: expect_c10("BQ76920 die", i32_at(V23_BQ_C10), 50.0, 0.5); CHECK(i32_at(V23_BQ_RAW) == 2867, "bq_ts1_raw %d", i32_at(V23_BQ_RAW)); break;
    case 6: expect_c10("BQ76920 thermistor", i32_at(V23_BQ_C10), 25.0, 0.3); CHECK(ram_r32(V23_BQ_OHM) >= 9950u && ram_r32(V23_BQ_OHM) <= 10050u, "BQ thermistor %u ohm", ram_r32(V23_BQ_OHM)); CHECK(((fl >> 14) & 3u) == 0u, "BQ open/short flags 0x%x", fl); break;
    case 7: CHECK(((fl >> 14) & 1u) == 1u && ((fl >> 15) & 1u) == 0u && i32_at(V23_BQ_C10) == -32768 && ram_r32(V23_BQ_OHM) == 0xFFFFFFFFu, "BQ thermistor open: flags 0x%x c10 %d ohm 0x%x", fl, i32_at(V23_BQ_C10), ram_r32(V23_BQ_OHM)); break;
    case 8: CHECK(((fl >> 15) & 1u) == 1u && ((fl >> 14) & 1u) == 0u && i32_at(V23_BQ_C10) == -32768, "BQ thermistor short: flags 0x%x c10 %d", fl, i32_at(V23_BQ_C10)); break;
    case 9:   /* the LUT ends: -40 / +148 C are still valid, -45 C is "out of range" (not open) */
        expect_c10("NTC -40 C", i32_at(V23_NTC_C10(0)), -40.0, 0.5); expect_c10("NTC +148 C", i32_at(V23_NTC_C10(1)), 148.0, 1.0);
        CHECK(i32_at(V23_NTC_C10(2)) == -32768 && ((fl >> 3) & 1u) == 0u, "NTC3 -45 C: c10 %d flags 0x%x", i32_at(V23_NTC_C10(2)), fl);
        break;
    }
}


/* ---------------- v24: thermal protection (v24_t at 0x760) ---------------- */
/* Two PD sinks: J3 (port 2, SP.sink_port = 1) and J2 (port 1, the second sink SP.sink2_en), both 20 V Fixed. Temperatures are injected through the simulated NTC dividers (NTC1..3), the STM32 die sensor
 * and the BQ76920 TS1 ADC value, and are changed ONLY right after the firmware finished a thermal evaluation (OT.fresh), so "k samples" means exactly k evaluations with the new value.
 * The thresholds are poked through RAM exactly as `mww` does on the bench. */
#define V24 0x760u
#define V24_EN (V24 + 0x00u)
#define V24_DEB (V24 + 0x04u)
#define V24_MODE (V24 + 0x08u)
#define V24_DERATE (V24 + 0x0Cu)
#define V24_DERATE_CLR (V24 + 0x10u)
#define V24_PCUT (V24 + 0x14u)
#define V24_PCLR (V24 + 0x18u)
#define V24_BOARD_CUT (V24 + 0x1Cu)
#define V24_BOARD_CLR (V24 + 0x20u)
#define V24_BQ_CUT (V24 + 0x24u)
#define V24_MCU_CUT (V24 + 0x2Cu)
#define V24_ACTIVE (V24 + 0x34u)
#define V24_DMASK (V24 + 0x38u)
#define V24_CMASK (V24 + 0x3Cu)
#define V24_SFMASK (V24 + 0x40u)
#define V24_LAST_SRC (V24 + 0x44u)
#define V24_TRIP(p) (V24 + 0x4Cu + 4u * (uint32_t)(p))
#define V24_SYS_TRIP (V24 + 0x54u)
#define V24_DER_CNT(p) (V24 + 0x58u + 4u * (uint32_t)(p))
#define V24_MAX_NTC(i) (V24 + 0x60u + 4u * (uint32_t)(i))
#define V24_MAX_MCU (V24 + 0x6Cu)
#define V24_MAX_BQ (V24 + 0x70u)
#define V24_TICKS (V24 + 0x74u)
#define O_RECAP (O_V20 + 0x0Cu)
static struct {
    int kind, par, p, st, mode, sh, k, k2, done, att2, peer, fresh, rdy_set;
    uint32_t tk, last_tk, rec0, caps0[2], rmv[2], sr_last;
    uint64_t t, t_tk, rdy_t, gap_last_us, gap_max_us;
} OT;
static sink_obs_t *obs(int p) { return SP.sink_port == p ? &SK : &SK2; }
static void ot_ntc(int i, double c) { SP.ntc_r[i] = beta_ohm(c); }
static void ot_mcu(double c) { SP.mcu_set = 1; SP.mcu_c10 = (int)(c * 10.0 + (c < 0 ? -0.5 : 0.5)); }
static void ot_bq(double c) { SP.bq_ts1_set = 1; SP.bq_ts1_raw = (int)((1.2 + (25.0 - c) * 0.0042) / 382e-6 + 0.5); }
static int ot_ready(void)
{
    for (int p = 0; p < 2; p++)
        if (obs(p)->contract_mv != (int)OT.rmv[p] || ram_r32(O_PSTATE(p)) != PS_ON || ram_r32(O_PDP(p)) != 8u) return 0;
    return 1;
}
static int ot_at(int k, int cond)
{
    if (OT.st != k || !cond) return 0;
    OT.st = k + 1; OT.t = T(); OT.tk = ram_r32(V24_TICKS);
    return 1;
}
#define AFTER_TK(n) (ram_r32(V24_TICKS) >= OT.tk + (uint32_t)(n))
#define AFTER_MS(ms) (T() >= OT.t + (uint64_t)(ms))
static int ot_pre(void)
{
    common_tick();
    uint64_t us = sim_us();
    if (S.ph >= 3 && !OT.att2 && SP.sink2_en) { sink2_attach(); OT.att2 = 1; }
    uint32_t tk = ram_r32(V24_TICKS);
    if (tk != OT.last_tk) { OT.last_tk = tk; OT.t_tk = T(); }
    OT.fresh = tk != 0u && T() <= OT.t_tk + 3u;
    if (OT.st >= 1 && OT.peer >= 0) {      /* the peer's port_task must keep running every few ms while the other port is shut down / re-armed */
        uint32_t n = ram_r32(O_SRN(OT.peer));
        if (n != OT.sr_last) {
            if (n > OT.sr_last && OT.sr_last != 0u && us - OT.gap_last_us > OT.gap_max_us) OT.gap_max_us = us - OT.gap_last_us;
            OT.sr_last = n; OT.gap_last_us = us;
        }
    }
    if (OT.st == 0) {
        if (ot_ready()) {
            if (!OT.rdy_set) { OT.rdy_set = 1; OT.rdy_t = T(); }
            if (T() >= OT.rdy_t + 400u) {
                /* v25 defaults (decidegrees C) and PC0 LOW (charging disabled) at boot; the scenarios below were written against the v24 thresholds, so they are restored here */
                CHECK(ram_r32(V24_DERATE) == 1100u && ram_r32(V24_DERATE_CLR) == 1050u && ram_r32(V24_PCUT) == 1200u && ram_r32(V24_PCLR) == 1050u && ram_r32(V24_BOARD_CUT) == 1200u && ram_r32(V24_BOARD_CLR) == 1050u && ram_r32(V24_BQ_CUT) == 850u && ram_r32(V24_MCU_CUT) == 900u,
                      "v25 thermal defaults: derate %u/%u port cut %u/%u board cut %u/%u bq cut %u mcu cut %u", ram_r32(V24_DERATE), ram_r32(V24_DERATE_CLR), ram_r32(V24_PCUT), ram_r32(V24_PCLR), ram_r32(V24_BOARD_CUT), ram_r32(V24_BOARD_CLR), ram_r32(V24_BQ_CUT), ram_r32(V24_MCU_CUT));
                CHECK((ram_r32(0x30u) & 0x40u) == 0u, "v29: gpio_out bit6 CHG_CE_MCU (PC0 ODR) must read 0 (PC0 LOW = charging disabled): gpio_out 0x%x", ram_r32(0x30u));
                ram_w32(V24_DERATE, 750); ram_w32(V24_DERATE_CLR, 650); ram_w32(V24_PCUT, 850); ram_w32(V24_PCLR, 700); ram_w32(V24_BOARD_CUT, 850); ram_w32(V24_BOARD_CLR, 700);
                OT.st = 1; OT.t = T(); OT.tk = tk; OT.rec0 = ram_r32(O_RECAP); OT.caps0[0] = obs(0)->caps_rx; OT.caps0[1] = obs(1)->caps_rx; }
        } else OT.rdy_set = 0;
    }
    return OT.st >= 1;
}
/* the port that is not the subject of the test keeps its 20 V PD contract: no new Source_Capabilities, no Hard Reset, no error, no detach, no fault */
static void ot_chk_peer(int q, const char *w)
{
    CHECK(obs(q)->contract_mv == 20000 && ram_r32(O_PSTATE(q)) == PS_ON && ram_r32(O_PDP(q)) == 8u, "%s: peer port %d contract %d state %u PE %u (READY = 8)", w, q + 1, obs(q)->contract_mv, ram_r32(O_PSTATE(q)), ram_r32(O_PDP(q)));
    CHECK(obs(q)->hr_rx == 0 && obs(q)->hr_tx == 0 && obs(q)->sr_rx == 0 && obs(q)->proto_err == 0 && obs(q)->unexpected_vbus_loss == 0, "%s: peer session disturbed: hr %u/%u sr %u proto_err %u vbus_loss %u", w, obs(q)->hr_rx, obs(q)->hr_tx, obs(q)->sr_rx, obs(q)->proto_err, obs(q)->unexpected_vbus_loss);
    CHECK(ram_r32(O_PDERR(q)) == 0u && ((ram_r32(O_PDHRN(q)) >> 16) & 0xFFu) == 0u, "%s: peer PE err 0x%x (0x4 = PD_T_PWR_LIMIT) hard resets %u", w, ram_r32(O_PDERR(q)), (ram_r32(O_PDHRN(q)) >> 16) & 0xFFu);
    CHECK(obs(q)->caps_rx == OT.caps0[q] && ram_r32(O_DETACH_N(q)) == 0u && ram_r32(O_EXT_PFN(q)) == 0u, "%s: peer caps %u (was %u) detaches %u faults %u", w, obs(q)->caps_rx, OT.caps0[q], ram_r32(O_DETACH_N(q)), ram_r32(O_EXT_PFN(q)));
    CHECK(sim_tps_ref(q) == 0x780u && fabs(sim_vbus(q) - 20.0) < 1.0, "%s: peer REF 0x%x VBUS %.2f V", w, sim_tps_ref(q), sim_vbus(q));
}
static void ot_chk_5v(int p, const char *w)
{
    CHECK(obs(p)->contract_mv == 5000 && ram_r32(O_PSTATE(p)) == PS_ON && ram_r32(O_PDP(p)) == 8u, "%s: port %d contract %d state %u PE %u", w, p + 1, obs(p)->contract_mv, ram_r32(O_PSTATE(p)), ram_r32(O_PDP(p)));
    CHECK(sim_tps_ref(p) == 0x1A4u && sim_vbus(p) > 4.75 && sim_vbus(p) < 5.3, "%s: port %d REF 0x%x VBUS %.2f V", w, p + 1, sim_tps_ref(p), sim_vbus(p));
    CHECK(obs(p)->ncaps == 1 && obs(p)->caps[0] == 0x0001912Cu, "%s: port %d last Source_Capabilities has %d PDOs (first %08x)", w, p + 1, obs(p)->ncaps, obs(p)->caps[0]);
    CHECK(obs(p)->psrdy_badv == 0, "%s: PS_RDY with VBUS outside vSrcNew", w);
}
static void ot_chk_20v(int p, const char *w)
{
    CHECK(obs(p)->contract_mv == 20000 && ram_r32(O_PSTATE(p)) == PS_ON && ram_r32(O_PDP(p)) == 8u && obs(p)->ncaps == 4, "%s: port %d contract %d state %u PE %u PDOs %d", w, p + 1, obs(p)->contract_mv, ram_r32(O_PSTATE(p)), ram_r32(O_PDP(p)), obs(p)->ncaps);
    CHECK(sim_tps_ref(p) == 0x780u && fabs(sim_vbus(p) - 20.0) < 1.0, "%s: port %d REF 0x%x VBUS %.2f V", w, p + 1, sim_tps_ref(p), sim_vbus(p));
}
static void ot_chk_off(int p, const char *w)
{
    CHECK(ram_r32(O_PSTATE(p)) == 0u && sim_vbus(p) < 0.8 && !sim_tps_en(p) && !sim_gate(p) && !((ram_r32(0xC8u) >> p) & 1u), "%s: port %d not off: state %u VBUS %.2f EN %d gate %d tc_applied 0x%x", w, p + 1, ram_r32(O_PSTATE(p)), sim_vbus(p), sim_tps_en(p), sim_gate(p), ram_r32(0xC8u));
}
static void ot_chk_masks(uint32_t d, uint32_t c, const char *w)
{
    CHECK(ram_r32(V24_DMASK) == d && ram_r32(V24_CMASK) == c && ram_r32(V24_ACTIVE) == ((d | c) & 3u) + (c & 4u), "%s: derate 0x%x cut 0x%x active 0x%x, expected derate 0x%x cut 0x%x", w, ram_r32(V24_DMASK), ram_r32(V24_CMASK), ram_r32(V24_ACTIVE), d, c);
}
static void ot_chk_quiet(const char *w)   /* nothing happened at all: no mask, no counter, no re-advertisement, both 20 V contracts untouched */
{
    ot_chk_masks(0, 0, w);
    CHECK(ram_r32(V24_TRIP(0)) == 0u && ram_r32(V24_TRIP(1)) == 0u && ram_r32(V24_SYS_TRIP) == 0u && ram_r32(V24_DER_CNT(0)) == 0u && ram_r32(V24_DER_CNT(1)) == 0u, "%s: counters trip %u/%u sys %u derate %u/%u", w, ram_r32(V24_TRIP(0)), ram_r32(V24_TRIP(1)), ram_r32(V24_SYS_TRIP), ram_r32(V24_DER_CNT(0)), ram_r32(V24_DER_CNT(1)));
    CHECK(ram_r32(O_RECAP) == OT.rec0 && obs(0)->caps_rx == OT.caps0[0] && obs(1)->caps_rx == OT.caps0[1], "%s: re-advertisements %u (was %u)", w, ram_r32(O_RECAP), OT.rec0);
    for (int p = 0; p < 2; p++) ot_chk_20v(p, w);
}
static void ot_chk_hr0(const char *w)
{
    for (int p = 0; p < 2; p++) CHECK(obs(p)->hr_rx == 0 && obs(p)->hr_tx == 0 && ram_r32(O_PDERR(p)) == 0u, "%s: port %d hr %u/%u err 0x%x", w, p + 1, obs(p)->hr_rx, obs(p)->hr_tx, ram_r32(O_PDERR(p)));
}

/* 1: derate of one port, hysteresis, recovery; the other port is not touched */
static void t_ot_derate(void)
{
    if (!ot_pre()) return;
    int p = OT.p, q = 1 - p;
    if (ot_at(1, OT.fresh)) ot_ntc(1 + p, 76.0);
    if (ot_at(2, AFTER_TK(4))) { ot_chk_masks(0, 0, "4 samples at 76 C"); ot_chk_quiet("4 samples at 76 C"); }
    if (ot_at(3, AFTER_TK(1))) { ot_chk_masks(1u << p, 0, "5th sample at 76 C"); CHECK(ram_r32(V24_DER_CNT(p)) == 1u && ram_r32(V24_DER_CNT(q)) == 0u, "derate counters %u/%u", ram_r32(V24_DER_CNT(0)), ram_r32(V24_DER_CNT(1))); }
    if (ot_at(4, AFTER_MS(1500))) {
        ot_chk_5v(p, "derated"); ot_chk_peer(q, "derated");
        CHECK(ram_r32(O_RECAP) == OT.rec0 + 1u && obs(p)->caps_rx == OT.caps0[p] + 1u, "one live re-advertisement expected: recap_n %u (was %u) caps %u (was %u)", ram_r32(O_RECAP), OT.rec0, obs(p)->caps_rx, OT.caps0[p]);
        ot_chk_masks(1u << p, 0, "derated");
    }
    if (ot_at(5, OT.fresh && OT.st == 5)) ot_ntc(1 + p, 70.0);               /* between 65 and 75 C: hysteresis, stays derated */
    if (ot_at(6, AFTER_TK(8))) { ot_chk_masks(1u << p, 0, "70 C hysteresis"); ot_chk_5v(p, "70 C hysteresis"); CHECK(ram_r32(O_RECAP) == OT.rec0 + 1u, "re-advertised again at 70 C"); ot_ntc(1 + p, 64.0); }
    if (ot_at(7, AFTER_TK(4))) { ot_chk_masks(1u << p, 0, "4 samples at 64 C"); }
    if (ot_at(8, AFTER_TK(1))) { ot_chk_masks(0, 0, "5th sample at 64 C"); }
    if (ot_at(9, AFTER_MS(2000))) {
        ot_chk_20v(p, "recovered"); ot_chk_peer(q, "recovered");
        CHECK(ram_r32(O_RECAP) == OT.rec0 + 2u && obs(p)->caps_rx == OT.caps0[p] + 2u, "two re-advertisements in total: recap_n %u (was %u) caps %u (was %u)", ram_r32(O_RECAP), OT.rec0, obs(p)->caps_rx, OT.caps0[p]);
        CHECK(ram_r32(V24_TRIP(0)) == 0u && ram_r32(V24_TRIP(1)) == 0u && ram_r32(V24_SYS_TRIP) == 0u && ram_r32(V24_DER_CNT(p)) == 1u, "counters after the recovery");
        ot_chk_hr0("derate cycle"); OT.done = 1;
    }
}
/* 2: hard cutoff of one port, non-blocking, hysteresis, automatic re-arm (still derated at 69 C: comes back at 5 V, then 20 V below 65 C) */
static void t_ot_cut(void)
{
    if (!ot_pre()) return;
    int p = OT.p, q = 1 - p;
    if (ot_at(1, OT.fresh)) ot_ntc(1 + p, 86.0);
    if (ot_at(2, AFTER_TK(4))) { ot_chk_quiet("4 samples at 86 C"); }
    if (ot_at(3, AFTER_TK(1))) {
        ot_chk_masks(1u << p, 1u << p, "5th sample at 86 C");
        CHECK(ram_r32(V24_TRIP(p)) == 1u && ram_r32(V24_TRIP(q)) == 0u && ram_r32(V24_SYS_TRIP) == 0u && ram_r32(V24_LAST_SRC) == 2u + (uint32_t)p, "trip counters %u/%u sys %u last_src %u (expected %d)", ram_r32(V24_TRIP(0)), ram_r32(V24_TRIP(1)), ram_r32(V24_SYS_TRIP), ram_r32(V24_LAST_SRC), 2 + p);
    }
    if (ot_at(4, AFTER_MS(1500))) {
        ot_chk_off(p, "cut"); ot_chk_peer(q, "cut");
        CHECK(ram_r32(O_TCCMD) == 3u && ram_r32(O_STAGE) == 4u && ram_r32(O_FAULT) == 0u, "tc_cmd %u stage %u fault %u: the cut must not touch the command / DSG", ram_r32(O_TCCMD), ram_r32(O_STAGE), ram_r32(O_FAULT));
    }
    if (ot_at(5, OT.fresh && OT.st == 5)) ot_ntc(1 + p, 75.0);               /* between 70 and 85 C: still cut */
    if (ot_at(6, AFTER_TK(8))) { ot_chk_masks(1u << p, 1u << p, "75 C hysteresis"); ot_chk_off(p, "75 C hysteresis"); ot_chk_peer(q, "75 C hysteresis"); ot_ntc(1 + p, 69.0); }
    if (ot_at(7, AFTER_TK(4))) { ot_chk_masks(1u << p, 1u << p, "4 samples at 69 C"); ot_chk_off(p, "4 samples at 69 C"); }
    if (ot_at(8, AFTER_TK(1))) { ot_chk_masks(1u << p, 0, "5th sample at 69 C"); }
    if (ot_at(9, obs(p)->contract_mv == 5000 && ram_r32(O_PSTATE(p)) == PS_ON && ram_r32(O_PDP(p)) == 8u)) { ot_chk_5v(p, "re-armed at 69 C (still derated)"); ot_chk_peer(q, "re-armed"); ot_ntc(1 + p, 60.0); }
    if (ot_at(10, AFTER_TK(5))) { ot_chk_masks(0, 0, "60 C"); }
    if (ot_at(11, ot_ready() && AFTER_MS(200))) {
        ot_chk_20v(p, "back at 20 V"); ot_chk_peer(q, "back at 20 V");
        CHECK(ram_r32(V24_TRIP(p)) == 1u && ram_r32(V24_TRIP(q)) == 0u, "trip counters %u/%u", ram_r32(V24_TRIP(0)), ram_r32(V24_TRIP(1)));
        CHECK(((ram_r32(O_PDP(p) + 0x14u) >> 16) & 0xFFu) == 0u && ram_r32(O_PDERR(p)) == 0u, "re-armed port PE err 0x%x", ram_r32(O_PDERR(p)));
        OT.done = 1;
    }
}
/* 3: system cutoff: NTC1 / BQ76920 die / STM32 die; both ports off, DSG and tc_cmd untouched, clear only when every channel is below its clear threshold */
static void ot_sys_hot(int v) { if (v == 0 || v == 3) ot_ntc(0, 86.0); if (v == 1) ot_bq(86.0); if (v == 2) ot_mcu(91.0); }
static void t_ot_sys(void)
{
    if (!ot_pre()) return;
    int v = OT.p;
    static const uint32_t src[4] = {1u, 4u, 5u, 1u};
    if (ot_at(1, OT.fresh)) ot_sys_hot(v);
    if (ot_at(2, AFTER_TK(4))) ot_chk_quiet("4 samples hot");
    if (ot_at(3, AFTER_TK(1))) {
        ot_chk_masks(0, 4u, "5th sample hot");
        CHECK(ram_r32(V24_SYS_TRIP) == 1u && ram_r32(V24_TRIP(0)) == 0u && ram_r32(V24_TRIP(1)) == 0u && ram_r32(V24_LAST_SRC) == src[v], "sys trips %u port trips %u/%u last_src %u (expected %u)", ram_r32(V24_SYS_TRIP), ram_r32(V24_TRIP(0)), ram_r32(V24_TRIP(1)), ram_r32(V24_LAST_SRC), src[v]);
    }
    if (ot_at(4, AFTER_MS(1500))) {
        ot_chk_off(0, "system cut"); ot_chk_off(1, "system cut");
        CHECK(ram_r32(O_TCCMD) == 3u && ram_r32(O_STAGE) == 4u && ram_r32(O_FAULT) == 0u && (ram_r32(0x30u) & 4u) && (ram_r32(0x30u) & 0x80u), "system cut touched the DSG path / tc_cmd / fan: tc_cmd %u stage %u fault %u gpio_out 0x%x", ram_r32(O_TCCMD), ram_r32(O_STAGE), ram_r32(O_FAULT), ram_r32(0x30u));
        if (v == 3) { ot_bq(86.0); ot_mcu(91.0); }
        else if (v == 0) ot_ntc(0, 75.0);
        else if (v == 1) ot_bq(75.0);
        else ot_mcu(80.0);
    }
    if (v != 3) {
        if (ot_at(5, AFTER_TK(8) && OT.fresh)) { ot_chk_masks(0, 4u, "between clear and trip"); ot_chk_off(0, "hysteresis"); ot_chk_off(1, "hysteresis"); if (v == 0) ot_ntc(0, 69.0); else if (v == 1) ot_bq(69.0); else ot_mcu(74.0); }
        if (ot_at(6, AFTER_TK(4))) ot_chk_masks(0, 4u, "4 samples cool");
        if (ot_at(7, AFTER_TK(1))) ot_chk_masks(0, 0, "5th sample cool");
        if (ot_at(8, ot_ready() && AFTER_MS(200))) { CHECK(ram_r32(V24_SYS_TRIP) == 1u && ram_r32(O_TCCMD) == 3u, "sys trips %u", ram_r32(V24_SYS_TRIP)); ot_chk_hr0("system cut cycle"); OT.done = 1; }
    } else {
        if (ot_at(5, AFTER_TK(6) && OT.fresh)) { ot_chk_masks(0, 4u, "all three hot"); CHECK(ram_r32(V24_SYS_TRIP) == 1u, "second channel hot counted as a new trip (%u)", ram_r32(V24_SYS_TRIP)); ot_ntc(0, 60.0); }
        if (ot_at(6, AFTER_TK(8))) { ot_chk_masks(0, 4u, "NTC1 cool, BQ + STM32 hot"); ot_bq(60.0); }
        if (ot_at(7, AFTER_TK(8))) { ot_chk_masks(0, 4u, "NTC1 + BQ cool, STM32 hot"); ot_chk_off(0, "one channel still hot"); ot_chk_off(1, "one channel still hot"); ot_mcu(70.0); }
        if (ot_at(8, AFTER_TK(4))) ot_chk_masks(0, 4u, "4 samples all cool");
        if (ot_at(9, AFTER_TK(1))) ot_chk_masks(0, 0, "all three cool");
        if (ot_at(10, ot_ready() && AFTER_MS(200))) { CHECK(ram_r32(V24_SYS_TRIP) == 1u, "sys trips %u", ram_r32(V24_SYS_TRIP)); ot_chk_hr0("system cut cycle"); OT.done = 1; }
    }
}
/* 4: debounce: k = 1..4 samples never act, 5 consecutive trip */
static void ot_deb_hot(int on)
{
    switch (OT.k2) {
    case 0: ot_ntc(2, on ? 90.0 : 25.0); break;
    case 1: ot_ntc(1, on ? 76.0 : 25.0); break;
    case 2: ot_mcu(on ? 91.0 : 30.0); SP.mcu_set = on; break;
    default: ot_ntc(2, on ? 90.0 : 25.0); break;
    }
}
static void t_ot_deb(void)
{
    if (!ot_pre()) return;
    if (OT.k2 == 3) {   /* four hot samples, one cool, four hot, one cool, four hot, then cool for good: no run reaches 5 */
        if (ot_at(1, OT.fresh)) ot_deb_hot(1);
        if (ot_at(2, AFTER_TK(4))) ot_deb_hot(0);
        if (ot_at(3, AFTER_TK(1))) ot_deb_hot(1);
        if (ot_at(4, AFTER_TK(4))) ot_deb_hot(0);
        if (ot_at(5, AFTER_TK(1))) ot_deb_hot(1);
        if (ot_at(6, AFTER_TK(4))) ot_deb_hot(0);
        if (ot_at(7, AFTER_MS(1500))) { ot_chk_quiet("interrupted runs"); CHECK(i32_at(V24_MAX_NTC(2)) >= 880 && i32_at(V24_MAX_NTC(2)) <= 920, "peak NTC3 %d", i32_at(V24_MAX_NTC(2))); ot_chk_hr0("interrupted runs"); OT.done = 1; }
        return;
    }
    if (ot_at(1, OT.fresh)) ot_deb_hot(1);
    if (OT.k < 5) {
        if (ot_at(2, AFTER_TK(OT.k))) ot_deb_hot(0);
        if (ot_at(3, AFTER_MS(1500))) {
            ot_chk_quiet("short spike");
            CHECK(i32_at(V24_MAX_NTC(2)) >= (OT.k2 == 0 ? 880 : 240) && i32_at(V24_MAX_NTC(1)) >= (OT.k2 == 1 ? 750 : 240) && i32_at(V24_MAX_MCU) >= (OT.k2 == 2 ? 890 : 250), "monitoring did not see the spike: peaks NTC2 %d NTC3 %d MCU %d", i32_at(V24_MAX_NTC(1)), i32_at(V24_MAX_NTC(2)), i32_at(V24_MAX_MCU));
            ot_chk_hr0("short spike"); OT.done = 1;
        }
    } else {
        if (ot_at(2, AFTER_TK(5))) {
            if (OT.k2 == 0) { ot_chk_masks(2, 2, "5 samples at 90 C"); CHECK(ram_r32(V24_TRIP(1)) == 1u, "trip %u", ram_r32(V24_TRIP(1))); }
            if (OT.k2 == 1) { ot_chk_masks(1, 0, "5 samples at 76 C"); CHECK(ram_r32(V24_TRIP(0)) == 0u, "trip %u", ram_r32(V24_TRIP(0))); }
            if (OT.k2 == 2) { ot_chk_masks(0, 4u, "5 samples at 91 C"); CHECK(ram_r32(V24_SYS_TRIP) == 1u, "sys trip %u", ram_r32(V24_SYS_TRIP)); }
            ot_deb_hot(0);
        }
        if (ot_at(3, AFTER_TK(5))) ot_chk_masks(0, 0, "5 cool samples");
        if (ot_at(4, ot_ready() && AFTER_MS(200))) { ot_chk_hr0("5-sample trip"); OT.done = 1; }
    }
}
/* 5: sensor fault of a port NTC (open / short) for ot_sensor_mode 0, 1, 2 */
static void t_ot_sf(void)
{
    if (!ot_pre()) return;
    int p = OT.p, q = 1 - p, m = OT.mode;
    if (ot_at(1, OT.fresh)) { ram_w32(V24_MODE, (uint32_t)m); SP.ntc_r[1 + p] = OT.sh ? 5.0 : -1.0; }
    if (ot_at(2, AFTER_TK(4))) ot_chk_quiet("4 invalid samples");
    if (ot_at(3, AFTER_TK(1))) {
        CHECK(ram_r32(V24_SFMASK) == (1u << p), "sensor fault mask 0x%x", ram_r32(V24_SFMASK));
        ot_chk_masks(m == 1 ? 1u << p : 0u, m == 2 ? 1u << p : 0u, "5th invalid sample");
        if (m == 2) CHECK(ram_r32(V24_TRIP(p)) == 1u && ram_r32(V24_LAST_SRC) == (0x10u | (2u + (uint32_t)p)), "trip %u last_src 0x%x", ram_r32(V24_TRIP(p)), ram_r32(V24_LAST_SRC));
        if (m != 2) CHECK(ram_r32(V24_TRIP(p)) == 0u, "trip counter %u", ram_r32(V24_TRIP(p)));
        CHECK(ram_r32(V24_SYS_TRIP) == 0u && ram_r32(V24_TRIP(q)) == 0u, "sys %u peer trip %u", ram_r32(V24_SYS_TRIP), ram_r32(V24_TRIP(q)));
    }
    if (ot_at(4, AFTER_MS(1500))) {
        if (m == 0) { ot_chk_20v(p, "mode 0 keeps 20 V"); CHECK(ram_r32(O_RECAP) == OT.rec0, "mode 0 re-advertised"); }
        if (m == 1) ot_chk_5v(p, "mode 1 derates to 5 V");
        if (m == 2) ot_chk_off(p, "mode 2 cuts the port");
        ot_chk_peer(q, "sensor fault");
        ot_ntc(1 + p, 25.0);
    }
    if (ot_at(5, AFTER_TK(4))) { CHECK(ram_r32(V24_SFMASK) == (1u << p), "sensor fault cleared after 4 valid samples"); ot_chk_masks(m == 1 ? 1u << p : 0u, m == 2 ? 1u << p : 0u, "4 valid samples"); }
    if (ot_at(6, AFTER_TK(1))) { CHECK(ram_r32(V24_SFMASK) == 0u, "sensor fault mask 0x%x after 5 valid samples", ram_r32(V24_SFMASK)); ot_chk_masks(0, 0, "5 valid samples"); }
    if (ot_at(7, ot_ready() && AFTER_MS(200))) { ot_chk_peer(q, "sensor recovered"); ot_chk_hr0("sensor fault cycle"); OT.done = 1; }
}
/* 6: invalid sentinel values never trip anything */
static void t_ot_nofalse(void)
{
    if (!ot_pre()) return;
    if (ot_at(1, OT.fresh)) SP.ntc_r[0] = -1.0;                                              /* NTC1 open */
    if (ot_at(2, AFTER_TK(12))) { ot_chk_quiet("NTC1 open"); CHECK(ram_r32(V24_SFMASK) == 0u, "NTC1 is not a port sensor: mask 0x%x", ram_r32(V24_SFMASK)); SP.ntc_r[0] = 5.0; }   /* NTC1 short */
    if (ot_at(3, AFTER_TK(12))) { ot_chk_quiet("NTC1 short"); ot_ntc(0, 25.0); SP.vdda_mv = 1000; }          /* VREFINT implausible: STM32 die invalid */
    if (ot_at(4, AFTER_TK(12))) { ot_chk_quiet("STM32 die invalid"); CHECK(i32_at(0x730u) == -32768, "STM32 die %d", i32_at(0x730u)); SP.vdda_mv = 0; SP.bq_ts1_set = 1; SP.bq_ts1_raw = 0; }   /* BQ TS1 = 0 V: 310 C if believed */
    if (ot_at(5, AFTER_TK(12))) { ot_chk_quiet("BQ TS1 0"); SP.bq_ts1_raw = 16383; }
    if (ot_at(6, AFTER_TK(12))) {
        ot_chk_quiet("BQ TS1 full scale");
        double r = beta_ohm(95.0), v = 3.3 * r / (10000.0 + r);
        sim_bq_set(4, 0x18); SP.bq_ts1_raw = (int)(v / 382e-6 + 0.5);                          /* TEMP_SEL = 1: TS1 is a 95 C pack thermistor, not the die */
    }
    if (ot_at(7, AFTER_TK(12))) { ot_chk_quiet("BQ thermistor mode, hot thermistor"); CHECK(i32_at(V24_MAX_BQ) < 400, "BQ peak %d", i32_at(V24_MAX_BQ)); ot_chk_hr0("sentinels"); OT.done = 1; }
}
/* 7: live RAM threshold changes at room temperature (what `mww` does on the bench) and the ot_en bypass */
static void t_ot_live(void)
{
    if (!ot_pre()) return;
    int v = OT.p;
    if (v == 0) {          /* derate threshold below ambient: both ports (both NTC at 25 C) cap at 5 V, no flapping, raised back = both 20 V again */
        if (ot_at(1, OT.fresh)) ram_w32(V24_DERATE, 200);
        if (ot_at(2, AFTER_TK(4))) ot_chk_quiet("4 samples above the poked threshold");
        if (ot_at(3, AFTER_TK(1))) { ot_chk_masks(3, 0, "poked derate_dc 20.0 C"); }
        if (ot_at(4, AFTER_MS(1500))) { ot_chk_5v(0, "poked derate"); ot_chk_5v(1, "poked derate"); CHECK(ram_r32(O_RECAP) == OT.rec0 + 2u, "recap_n %u", ram_r32(O_RECAP)); }
        if (ot_at(5, AFTER_MS(2500))) { ot_chk_masks(3, 0, "held"); CHECK(ram_r32(V24_DER_CNT(0)) == 1u && ram_r32(V24_DER_CNT(1)) == 1u && ram_r32(O_RECAP) == OT.rec0 + 2u, "flapping: derate events %u/%u recap_n %u", ram_r32(V24_DER_CNT(0)), ram_r32(V24_DER_CNT(1)), ram_r32(O_RECAP)); }
        if (ot_at(6, OT.fresh && OT.st == 6)) ram_w32(V24_DERATE, 750);
        if (ot_at(7, AFTER_TK(4))) ot_chk_masks(3, 0, "4 samples after raising the threshold");
        if (ot_at(8, AFTER_TK(1))) ot_chk_masks(0, 0, "threshold raised back");
        if (ot_at(9, ot_ready() && AFTER_MS(200))) { CHECK(ram_r32(O_RECAP) == OT.rec0 + 4u, "recap_n %u", ram_r32(O_RECAP)); ot_chk_hr0("poked derate"); OT.done = 1; }
    }
    if (v == 1) {          /* port cut threshold poked below NTC2 (27 C) only: J2 off, J3 (25 C) untouched; raised back: J2 re-arms */
        if (ot_at(1, OT.fresh)) { ot_ntc(1, 27.0); ram_w32(V24_PCUT, 260); }
        if (ot_at(2, AFTER_TK(4))) ot_chk_quiet("4 samples above the poked cut threshold");
        if (ot_at(3, AFTER_TK(1))) { ot_chk_masks(0, 1, "poked port_cut_dc 26.0 C"); CHECK(ram_r32(V24_TRIP(0)) == 1u && ram_r32(V24_TRIP(1)) == 0u, "trips %u/%u", ram_r32(V24_TRIP(0)), ram_r32(V24_TRIP(1))); }
        if (ot_at(4, AFTER_MS(1500))) { ot_chk_off(0, "poked cut"); ot_chk_peer(1, "poked cut"); }
        if (ot_at(5, AFTER_MS(2500))) { ot_chk_masks(0, 1, "held"); CHECK(ram_r32(V24_TRIP(0)) == 1u, "flapping: trips %u", ram_r32(V24_TRIP(0))); ram_w32(V24_PCUT, 850); }
        if (ot_at(6, AFTER_TK(4))) ot_chk_masks(0, 1, "4 samples after raising the threshold");
        if (ot_at(7, AFTER_TK(1))) ot_chk_masks(0, 0, "threshold raised back");
        if (ot_at(8, ot_ready() && AFTER_MS(200))) { ot_chk_peer(1, "re-armed"); ot_chk_hr0("poked cut"); OT.done = 1; }
    }
    if (v >= 2 && v <= 4) { /* system thresholds poked below the room-temperature readings: NTC1 25 C / BQ die 25 C / STM32 die 30 C */
        static const uint32_t off[3] = {V24_MCU_CUT, V24_BOARD_CUT, V24_BQ_CUT}, dflt[3] = {900, 850, 850}, src[3] = {5, 1, 4};
        uint32_t o = off[v - 2];
        if (ot_at(1, OT.fresh)) ram_w32(o, 200);
        if (ot_at(2, AFTER_TK(4))) ot_chk_quiet("4 samples above the poked system threshold");
        if (ot_at(3, AFTER_TK(1))) { ot_chk_masks(0, 4u, "poked system threshold"); CHECK(ram_r32(V24_SYS_TRIP) == 1u && ram_r32(V24_LAST_SRC) == src[v - 2], "sys trips %u last_src %u", ram_r32(V24_SYS_TRIP), ram_r32(V24_LAST_SRC)); }
        if (ot_at(4, AFTER_MS(1500))) { ot_chk_off(0, "poked system cut"); ot_chk_off(1, "poked system cut"); }
        if (ot_at(5, AFTER_MS(2500))) { ot_chk_masks(0, 4u, "held"); CHECK(ram_r32(V24_SYS_TRIP) == 1u, "flapping: sys trips %u", ram_r32(V24_SYS_TRIP)); ram_w32(o, dflt[v - 2]); }
        if (ot_at(6, AFTER_TK(4))) ot_chk_masks(0, 4u, "4 samples after raising the threshold");
        if (ot_at(7, AFTER_TK(1))) ot_chk_masks(0, 0, "threshold raised back");
        if (ot_at(8, ot_ready() && AFTER_MS(200))) { ot_chk_hr0("poked system cut"); OT.done = 1; }
    }
    if (v == 5) {          /* ot_en = 0: an active cut + derate is cleared at once, the hot NTC no longer acts, peaks keep updating; ot_en = 1 acts again after the debounce */
        if (ot_at(1, OT.fresh)) ot_ntc(2, 86.0);
        if (ot_at(2, AFTER_TK(5))) ot_chk_masks(2, 2, "5 samples at 86 C");
        if (ot_at(3, AFTER_MS(1500) && OT.fresh)) { ot_chk_off(1, "cut"); ram_w32(V24_EN, 0); }
        if (ot_at(4, AFTER_TK(1))) { ot_chk_masks(0, 0, "ot_en = 0 clears the cut"); CHECK(ram_r32(V24_TRIP(1)) == 1u, "trip counter %u", ram_r32(V24_TRIP(1))); }
        if (ot_at(5, ot_ready())) ot_chk_hr0("bypassed, re-armed at 20 V while NTC3 is 86 C");
        if (ot_at(6, AFTER_TK(10) && OT.fresh)) { ot_chk_masks(0, 0, "bypass"); ot_chk_20v(0, "bypass"); ot_chk_20v(1, "bypass"); CHECK(ram_r32(V24_TRIP(1)) == 1u && i32_at(V24_MAX_NTC(2)) >= 850, "bypass: trips %u NTC3 peak %d", ram_r32(V24_TRIP(1)), i32_at(V24_MAX_NTC(2))); ram_w32(V24_EN, 1); }
        if (ot_at(7, AFTER_TK(4))) ot_chk_masks(0, 0, "4 samples after ot_en = 1");
        if (ot_at(8, AFTER_TK(1))) { ot_chk_masks(2, 2, "5th sample after ot_en = 1"); CHECK(ram_r32(V24_TRIP(1)) == 2u, "trip counter %u", ram_r32(V24_TRIP(1))); OT.done = 1; }
    }
    if (v == 6) {          /* ot_debounce_n read live: 2 trips after 2 samples; 0 is clamped to 1 */
        if (ot_at(1, OT.fresh)) { ram_w32(V24_DEB, 2); ot_ntc(2, 90.0); }
        if (ot_at(2, AFTER_TK(1))) ot_chk_masks(0, 0, "1 sample, ot_debounce_n = 2");
        if (ot_at(3, AFTER_TK(1))) { ot_chk_masks(2, 2, "2 samples, ot_debounce_n = 2"); }
        if (ot_at(4, AFTER_MS(1000) && OT.fresh)) { ram_w32(V24_DEB, 0); ot_ntc(2, 25.0); }
        if (ot_at(5, AFTER_TK(1))) ot_chk_masks(0, 0, "ot_debounce_n = 0 (clamped to 1): one cool sample clears");
        if (ot_at(6, ot_ready() && OT.fresh)) ot_ntc(2, 90.0);
        if (ot_at(7, AFTER_TK(1))) { ot_chk_masks(2, 2, "ot_debounce_n = 0 (clamped to 1): one hot sample trips"); OT.done = 1; }
    }
}
/* 8: a port that attaches while it is derated is offered 5 V only; recovery re-advertises the full list */
static void t_ot_attach(void)
{
    if (!ot_pre()) return;
    if (ot_at(1, OT.fresh)) {
        ot_chk_masks(2, 0, "derated before the attach");
        ot_chk_5v(1, "attach while derated"); ot_chk_20v(0, "peer");
        CHECK(ram_r32(O_RECAP) == OT.rec0 && obs(1)->caps_rx == 1u && obs(0)->caps_rx == 1u, "attach while derated: recap_n %u caps %u / %u", ram_r32(O_RECAP), obs(0)->caps_rx, obs(1)->caps_rx);
        ot_ntc(2, 25.0);
    }
    if (ot_at(2, AFTER_TK(5))) { ot_chk_masks(0, 0, "recovered"); OT.rmv[1] = 20000u; }
    if (ot_at(3, ot_ready() && AFTER_MS(200))) { CHECK(ram_r32(O_RECAP) == OT.rec0 + 1u, "recap_n %u", ram_r32(O_RECAP)); ot_chk_peer(0, "recovered"); ot_chk_hr0("attach derated"); OT.done = 1; }
}
/* 9: state kept for the decoder test: J2 derated (76 C), J3 cut (86 C), STM32 die 80 C, BQ76920 die 60 C */
static void t_ot_dump(void)
{
    common_tick();
    if (S.ph >= 3 && !OT.att2) { sink2_attach(); OT.att2 = 1; }
}
static void t_ot(void)
{
    switch (OT.kind) {
    case 1: t_ot_derate(); break;
    case 2: t_ot_cut(); break;
    case 3: t_ot_sys(); break;
    case 4: t_ot_deb(); break;
    case 5: t_ot_sf(); break;
    case 6: t_ot_nofalse(); break;
    case 7: t_ot_live(); break;
    case 8: t_ot_attach(); break;
    default: t_ot_dump(); break;
    }
}
static void s_ot(int a)
{
    memset(&OT, 0, sizeof OT);
    OT.kind = a / 1000; OT.par = a % 1000; OT.p = OT.par; OT.peer = -1; OT.rmv[0] = OT.rmv[1] = 20000u;
    SP.sink_port = 1; SP.sink_max_mv = 20000; SP.sink2_en = 1; SP.sink2_max_mv = 20000;
    S.ports = 3; S.v22 = 1; S.maxmv = 20000u;
    switch (OT.kind) {
    case 1: case 2: OT.peer = 1 - OT.p; break;
    case 4: OT.k2 = OT.par / 10; OT.k = OT.par % 10; break;
    case 5: OT.mode = OT.par / 100; OT.p = (OT.par / 10) % 10; OT.sh = OT.par % 10; OT.peer = 1 - OT.p; break;
    case 8: ot_ntc(2, 111.0); OT.rmv[1] = 5000u; break;
    case 9: ot_ntc(1, 111.0); ot_ntc(2, 121.0); ot_mcu(80.0); ot_bq(60.0); break;
    }
}
static void e_ot(void)
{
    int k = OT.kind;
    expect_safe_common();
    CHECK(ram_r32(4) == 71u && ram_r32(V24_EN) != 99u, "version %u", ram_r32(4));
    CHECK(OT.done || k == 9, "scenario did not finish: stuck in step %d (tick %u)", OT.st, ram_r32(V24_TICKS));
    CHECK(ram_r32(O_TCCMD) == 3u && ram_r32(O_STAGE) == 4u && (ram_r32(0x30u) & 4u) && ram_r32(0x6E0u) == 1u && ram_r32(0x4C0u) == 0u, "tc_cmd %u stage %u gpio_out 0x%x fpwm %u ilim mask %u (v22 / v23 defaults and the fan must be untouched)", ram_r32(O_TCCMD), ram_r32(O_STAGE), ram_r32(0x30u), ram_r32(0x6E0u), ram_r32(0x4C0u));
    CHECK(OT.peer < 0 || OT.gap_max_us <= 30000ull, "peer port_task stalled %.1f ms by the shutdown / re-arm of the other port", OT.gap_max_us / 1000.0);
    if (k == 9) {
        ot_chk_masks(3, 2, "dump state");
        CHECK(ram_r32(V24_TRIP(1)) == 1u && ram_r32(V24_LAST_SRC) == 3u && ram_r32(V24_SYS_TRIP) == 0u, "trip %u last_src %u", ram_r32(V24_TRIP(1)), ram_r32(V24_LAST_SRC));
        CHECK(i32_at(V24_MAX_NTC(1)) >= 1100 && i32_at(V24_MAX_NTC(2)) >= 1200 && i32_at(V24_MAX_MCU) >= 790 && i32_at(V24_MAX_BQ) >= 590, "peaks NTC2 %d NTC3 %d MCU %d BQ %d", i32_at(V24_MAX_NTC(1)), i32_at(V24_MAX_NTC(2)), i32_at(V24_MAX_MCU), i32_at(V24_MAX_BQ));
        ot_chk_5v(0, "J2 derated"); ot_chk_off(1, "J3 cut");
    }
    printf("  v24 kind %d par %d: ticks %u derate 0x%x cut 0x%x trips %u/%u sys %u recap %u peer gap %.1f ms\n", k, OT.par, ram_r32(V24_TICKS), ram_r32(V24_DMASK), ram_r32(V24_CMASK), ram_r32(V24_TRIP(0)), ram_r32(V24_TRIP(1)), ram_r32(V24_SYS_TRIP), ram_r32(O_RECAP), OT.gap_max_us / 1000.0);
}


/* ---------------- v26 / v27: BQ25756 U1 configuration, PC0 (CHG_CE_MCU) gating and the CHG_ON charge-enable sequence, end to end through main.c ----------------
 * The scenarios run with DSG on (common_tick: cmd 4) and a healthy U1, so v27 starts charging by itself: PC0 LOW -> SYS_CTRL2 0x03 -> readback -> PC0 HIGH. */
#define CG_CHG_EN() ((sim_gpio_odr(2) & 1u) == 1u)
#define V26_CHG_ON_REQ 0x840u
#define V26_SC2_RD 0x844u
#define V26_CHG_STATE 0x848u
#define V26_CHG_REASON 0x84Cu
#define V26_CHG_STARTS 0x850u
#define V26_CHG_STOPS 0x854u
#define V26_CHG_IBAT 0x858u
#define V26_CHG_OCMS 0x85Cu
static struct { int var, ph; uint64_t t_hi, t_lo; int hi_seen, lo2_seen; uint32_t wr_after; uint64_t t_inj; } CG;
static void s_chg(int a)
{
    memset(&CG, 0, sizeof CG); CG.var = a;
    S.no_attach = 1; S.ports = 1; SP.u1_en = 1;
    if (a == 16) SP.bq_sc2_init = 0x03;                   /* the AFE kept CHG_ON | DSG_ON across an MCU reset */
}
static void u1_ibat_set(int raw) { sim_u1_set(0x2F, (uint8_t)(raw & 0xFF)); sim_u1_set(0x30, (uint8_t)((raw >> 8) & 0xFF)); }
static void t_chg(void)
{
    common_tick();
    uint64_t t = T();
    if (CG.ph == 0) {
        CG.ph = 1;
        if (CG.var == 2) sim_u1_set(0x22, 0xB0);              /* TS_STAT = cold, PG = 1 (J13 NTC-CHG not fitted) */
        if (CG.var == 7) sim_u1_set(0x1A, 0x21);              /* v31: unexpected MPPT on, default target off: rewritten to 0x20 */
        if (CG.var == 12) sim_u1_set(0x22, 0xB0);              /* TS cold from the start: charging never begins, CHG_ON is not requested */
        if (CG.var == 13 || CG.var == 14) u1_ibat_set(2000);  /* 4 A charge current */
    }
    uint64_t ta = 3000, tb = CG.var == 4 ? 4500 : (CG.var == 5 || CG.var == 8 ? 4500 : 4000);
    if (CG.var >= 3 && CG.var != 7 && CG.var <= 9) {
        if (CG.ph == 1 && t >= ta) {
            CG.ph = 2; CG.t_hi = t;
            switch (CG.var) {
            case 3: sim_u1_defaults(); break;                                   /* watchdog expiry / U1 reset: ICHG 20 A, ADC control 0x20, REG15 0x1D */
            case 4: sim_u1_power(0); break;                                     /* J5 lost: U1 unpowered, NACK */
            case 5: ot_ntc(0, 115.0); break;                                    /* NTC1 above ot_derate_dc (110 C) */
            case 6: sim_bq_set(0, 0x08); break;                                 /* BQ76920 SYS_STAT UV */
            case 8: sim_u1_set(0x22, 0x00); break;                              /* PG_STAT = 0 */
            case 9: sim_u1_set(0x24, 0x10); break;                              /* VBAT_OV_STAT */
            }
        }
        if (CG.var == 6 && CG.ph == 2) sim_bq_set(0, 0x08);                      /* W1C: keep UV asserted so uv_hold stays */
        if (CG.ph == 2 && !CG_CHG_EN() && !CG.hi_seen) { CG.hi_seen = 1; CG.t_hi = t - CG.t_hi; }
        if (CG.ph == 2 && t >= tb && CG.var != 6) {
            CG.ph = 3; CG.t_lo = t;
            switch (CG.var) {
            case 4: sim_u1_defaults(); sim_u1_power(1); break;
            case 5: ot_ntc(0, 25.0); break;
            case 8: sim_u1_set(0x22, 0x80); break;
            case 9: sim_u1_set(0x24, 0x00); break;
            }
        }
        if (CG.ph == 3 && CG_CHG_EN() && !CG.lo2_seen) { CG.lo2_seen = 1; CG.t_lo = t - CG.t_lo; }
    }
    if (CG.var >= 10 && CG.ph == 1 && t >= 3000) {      /* v27 injections, once charging is running */
        CG.ph = 2; CG.t_inj = t;
        switch (CG.var) {
        case 10: sim_bq_set(5, 0x02); break;                                    /* the AFE clears CHG_ON (no SYS_STAT bit: a plain clear) */
        case 11: sim_bq_set(5, 0x02); sim_bq_set(0, 0x04); break;               /* OV: the AFE clears CHG_ON and latches SYS_STAT OV (bit 2) */
        case 12: sim_bq_set(5, 0x03); break;                                    /* somebody else sets CHG_ON while the firmware has not requested charge: unexpected */
        case 13: u1_ibat_set(8100); break;                                      /* 16.2 A */
        case 14: u1_ibat_set(7999); break;                                      /* 15.998 A: below the limit */
        case 15: ram_w32(O_CMD, 0); break;                                      /* cmd 0 while charging */
        }
    }
    if (CG.var == 13 && CG.ph == 2 && !CG.hi_seen && !CG_CHG_EN()) { CG.hi_seen = 1; CG.t_lo = t - CG.t_inj; }
}
/* the order every charge start / stop must keep, taken from the simulator's event log */
static void chg_order_checks(uint32_t *n_ce_l)
{
    uint32_t nl = 0;
    for (int i = 0; i < sim_chg_n; i++) {
        if (sim_chg_ev[i].ev == CHGEV_CHG_EN) {
            nl++;
            CHECK(i >= 2 && sim_chg_ev[i - 1].ev == CHGEV_RD && sim_chg_ev[i - 1].v == 0x03 && sim_chg_ev[i - 2].ev == CHGEV_WR && sim_chg_ev[i - 2].v == 0x03,
                  "PC0 went HIGH (charging enabled) at event %d without 'write 0x03, read back 0x03' right before it", i);
            for (int j = i + 1; j < sim_chg_n; j++) {            /* after PC0 HIGH the next thing is PC0 LOW, and only then SYS_CTRL2 may change */
                if (sim_chg_ev[j].ev == CHGEV_CHG_DIS) break;
                CHECK(sim_chg_ev[j].ev != CHGEV_WR, "SYS_CTRL2 write 0x%02x at event %d while charging was enabled (PC0 LOW must come first)", sim_chg_ev[j].v, j);
                if (sim_chg_ev[j].ev == CHGEV_WR) break;
            }
        }
        if (sim_chg_ev[i].ev == CHGEV_WR) CHECK(sim_chg_ev[i].v != 0x01, "SYS_CTRL2 0x01 written");
    }
    *n_ce_l = nl;
}
static int chg_ev_count(int ev, int v) { int n = 0; for (int i = 0; i < sim_chg_n; i++) if (sim_chg_ev[i].ev == ev && (v < 0 || sim_chg_ev[i].v == v)) n++; return n; }
static void e_chg(void)
{
    uint32_t ok = ram_r32(0x800), ce = ram_r32(0x818), mask = ram_r32(0x81C), ncl = 0;
    CHECK(ram_r32(4) == 71u, "version %u", ram_r32(4));
    CHECK((sim_gpio_odr(2) & 4u) == 4u && ((sim_gpio_moder(2) >> 4) & 3u) == 1u, "PC2 (U11 EN) not a push-pull output driven HIGH");
    CHECK(sim_u1_bad_writes == 0u, "firmware wrote %u byte(s) to a BQ25756 register other than 0x00/0x02/0x06/0x08/0x14/0x15/0x1A/0x2B", sim_u1_bad_writes);
    CHECK(sim_u1_reg(0x17) == 0xC9 && sim_u1_reg(0x18) == 0xC0 && sim_u1_reg(0x19) == 0x00, "REG17 / 18 / 19 changed");
    CHECK(CG_CHG_EN() == (ce == 1u), "PC0 ODR %u disagrees with ce_allowed %u", sim_gpio_odr(2) & 1u, ce);
    chg_order_checks(&ncl);
    CHECK(ncl == ram_r32(V26_CHG_STARTS), "PC0 HIGH edges %u, chg_starts %u", ncl, ram_r32(V26_CHG_STARTS));
    CHECK(ce == (ram_r32(V26_CHG_STATE) & 1u), "ce_allowed %u, chg_state 0x%x", ce, ram_r32(V26_CHG_STATE));
    CHECK(!ce || ((sim_bq_reg(5) & 0x03u) == 0x03u && ram_r32(V26_CHG_ON_REQ) == 1u), "PC0 HIGH but SYS_CTRL2 0x%02x requested %u", sim_bq_reg(5), ram_r32(V26_CHG_ON_REQ));
    CHECK(ce || ram_r32(V26_CHG_ON_REQ) == 0u, "not charging but chg_on_requested %u", ram_r32(V26_CHG_ON_REQ));
    switch (CG.var) {
    case 1: case 3: case 4: case 5: case 8: case 9: case 14: case 16:
        CHECK(ok == 1u && ce == 1u && mask == 0u && CG_CHG_EN(), "healthy: cfg_ok %u ce_allowed %u mask 0x%x PC0 high %d", ok, ce, mask, CG_CHG_EN());
        CHECK((sim_bq_reg(5) & 0x03u) == 0x03u && (ram_r32(V26_SC2_RD) & 0x03u) == 0x03u && ram_r32(V26_CHG_STATE) == 1u && ram_r32(V26_CHG_REASON) == 0u, "charging: SYS_CTRL2 0x%02x sc2_rd 0x%x state 0x%x reason 0x%x", sim_bq_reg(5), ram_r32(V26_SC2_RD), ram_r32(V26_CHG_STATE), ram_r32(V26_CHG_REASON));
        CHECK(sim_u1_reg(0x15) == 0x0D && sim_u1_reg(0x00) == 0x1A && sim_u1_reg(0x01) == 0x00 && sim_u1_reg(0x02) == 0x60 && sim_u1_reg(0x03) == 0x04 && sim_u1_reg(0x14) == 0x07 && sim_u1_reg(0x2B) == 0xA0, "U1 registers not configured");
        CHECK(ram_r32(0x834) == (0x0Du | (0x07u << 8) | (0x20u << 16) | (0xA0u << 24)) && ram_r32(0x838) == (0x1Au | (0x0460u << 16)), "readbacks in RAM 0x%08x 0x%08x", ram_r32(0x834), ram_r32(0x838));
        CHECK(ram_r32(0x804) == 0x00008000u && ram_r32(0x808) == 0x1701u, "status / VAC in RAM: 0x%08x 0x%x", ram_r32(0x804), ram_r32(0x808));
        CHECK(ram_r32(0x828) == 0u && ram_r32(0x830) >= 3u, "cfg_err %u cycles %u", ram_r32(0x828), ram_r32(0x830));
        if (CG.var == 1 || CG.var == 14 || CG.var == 16) CHECK(sim_u1_first_reg == 0x15u && sim_u1_writes == 7u && ram_r32(0x824) == 1u, "REG0x15 must be written first and only once: first 0x%02x, %u byte writes, %u sequences", sim_u1_first_reg, sim_u1_writes, ram_r32(0x824));
        else if (CG.var != 3 && CG.var != 4) CHECK(sim_u1_first_reg == 0x15u && sim_u1_writes == 7u, "REG0x15 first: 0x%02x, %u byte writes", sim_u1_first_reg, sim_u1_writes);
        else CHECK(ram_r32(0x824) >= 2u && sim_u1_writes >= 14u, "U1 reset must be rewritten: %u sequences", ram_r32(0x824));
        if (CG.var == 1) CHECK(ram_r32(V26_CHG_STARTS) == 1u && ram_r32(V26_CHG_STOPS) == 0u && chg_ev_count(CHGEV_WR, 0x03) == 1, "one start, no stop: starts %u stops %u 0x03 writes %d", ram_r32(V26_CHG_STARTS), ram_r32(V26_CHG_STOPS), chg_ev_count(CHGEV_WR, 0x03));
        break;
    case 2: CHECK(ok == 1u && ce == 0u && (mask & 8u) && !CG_CHG_EN(), "TS cold: cfg_ok %u ce_allowed %u mask 0x%x", ok, ce, mask);
        CHECK(chg_ev_count(CHGEV_WR, 0x03) == 0 && (sim_bq_reg(5) & 0x03u) == 0x02u && ram_r32(V26_CHG_STARTS) == 0u, "TS cold: CHG_ON must never be set (0x03 writes %d, SYS_CTRL2 0x%02x)", chg_ev_count(CHGEV_WR, 0x03), sim_bq_reg(5)); break;
    case 6: CHECK(ce == 0u && !CG_CHG_EN(), "BQ76920 UV: ce_allowed %u mask 0x%x", ce, mask);
        CHECK((sim_bq_reg(5) & 0x03u) == 0x00u && ram_r32(O_FAULT) == 0u && ram_r32(0x8B4u) == 1u && ram_r32(V26_CHG_ON_REQ) == 0u, "SYS_STAT UV while charging: SYS_CTRL2 0x%02x fault %u uv_hold %u", sim_bq_reg(5), ram_r32(O_FAULT), ram_r32(0x8B4u));
        CHECK(ram_r32(V26_CHG_STARTS) == 1u, "one start, stopped by UV: starts %u", ram_r32(V26_CHG_STARTS)); break;
    case 7: CHECK(ok == 1u && sim_u1_reg(0x1A) == 0x20u && sim_u1_reg(0x2B) == 0xA0u && sim_u1_first_reg == 0x15u, "unexpected MPPT on: cfg_ok %u REG1A 0x%02x REG2B 0x%02x first 0x%02x", ok, sim_u1_reg(0x1A), sim_u1_reg(0x2B), sim_u1_first_reg);
        CHECK(ram_r32(0x878) == 0u && ram_r32(0x87C) == 14000u && ram_r32(0x880) == 0x0460u, "v31 defaults after MPPT rewrite: mppt %u ichg %u reg 0x%x", ram_r32(0x878), ram_r32(0x87C), ram_r32(0x880));
        break;
    case 10:   /* the AFE cleared CHG_ON: PC0 LOW, 0x02 (no fault), later restarted through the full sequence */
        CHECK(ram_r32(O_FAULT) == 0u && ram_r32(V26_CHG_STOPS) == 1u && ram_r32(V26_CHG_STARTS) == 2u && (ram_r32(V26_CHG_REASON) == 0u), "AFE clear: fault %u starts %u stops %u", ram_r32(O_FAULT), ram_r32(V26_CHG_STARTS), ram_r32(V26_CHG_STOPS));
        CHECK(chg_ev_count(CHGEV_WR, 0x03) == 2 && chg_ev_count(CHGEV_WR, 0x02) >= 2 && ce == 1u, "0x03 writes %d, 0x02 writes %d, ce %u", chg_ev_count(CHGEV_WR, 0x03), chg_ev_count(CHGEV_WR, 0x02), ce);
        break;
    case 11:   /* OV: SYS_STAT bit persists */
        CHECK(ram_r32(O_FAULT) == 2u && ce == 0u && !CG_CHG_EN() && (sim_bq_reg(5) & 0x03u) == 0x00u && ram_r32(V26_CHG_ON_REQ) == 0u, "OV: fault %u ce %u SYS_CTRL2 0x%02x", ram_r32(O_FAULT), ce, sim_bq_reg(5));
        CHECK(chg_ev_count(CHGEV_WR, 0x03) == 1 && ram_r32(V26_CHG_STARTS) == 1u && (ram_r32(V26_CHG_REASON) & 6u) == 6u, "OV: no automatic re-enable (0x03 writes %d, starts %u, reason 0x%x)", chg_ev_count(CHGEV_WR, 0x03), ram_r32(V26_CHG_STARTS), ram_r32(V26_CHG_REASON));
        break;
    case 12:   /* leftover CHG_ON while DSG wanted: drop CHG keep DSG, not F_CHG_ON */
        CHECK(ram_r32(O_FAULT) == 0u && (sim_bq_reg(5) & 0x03u) == 0x02u && !CG_CHG_EN() && ram_r32(V26_CHG_STARTS) == 0u && chg_ev_count(CHGEV_WR, 0x03) == 0,
              "leftover CHG: fault %u SYS_CTRL2 0x%02x starts %u", ram_r32(O_FAULT), sim_bq_reg(5), ram_r32(V26_CHG_STARTS));
        break;
    case 13:   /* 16.2 A for > 1 s: PC0 LOW + CHG_ON off, latched, DSG stays, no fault */
        CHECK(ram_r32(O_FAULT) == 0u && ce == 0u && !CG_CHG_EN() && (sim_bq_reg(5) & 0x03u) == 0x02u && ram_r32(O_STAGE) == 4u, "over-current: fault %u ce %u SYS_CTRL2 0x%02x stage %u", ram_r32(O_FAULT), ce, sim_bq_reg(5), ram_r32(O_STAGE));
        CHECK(ram_r32(V26_CHG_STARTS) == 1u && ram_r32(V26_CHG_STOPS) == 1u && (ram_r32(V26_CHG_REASON) & 16u) && (ram_r32(V26_CHG_STATE) & 4u) && chg_ev_count(CHGEV_WR, 0x03) == 1, "over-current latch: starts %u stops %u reason 0x%x state 0x%x", ram_r32(V26_CHG_STARTS), ram_r32(V26_CHG_STOPS), ram_r32(V26_CHG_REASON), ram_r32(V26_CHG_STATE));
        CHECK(CG.t_lo >= 1000u && CG.t_lo <= 1400u, "over-current PC0 LOW %llu ms after the current went above 16 A (want > 1000, <= 1400)", (unsigned long long)CG.t_lo);
        break;
    case 15:   /* cmd 0 while charging */
        CHECK(ram_r32(O_FAULT) == 0u && ce == 0u && !CG_CHG_EN() && (sim_bq_reg(5) & 0x03u) == 0x00u && ram_r32(O_STAGE) == 0u && ram_r32(V26_CHG_STARTS) == 1u, "cmd 0: fault %u ce %u SYS_CTRL2 0x%02x stage %u", ram_r32(O_FAULT), ce, sim_bq_reg(5), ram_r32(O_STAGE));
        break;
    }
    if (CG.var == 16) CHECK(sim_chg_n > 0 && ram_r32(V26_CHG_STARTS) == 1u && ram_r32(O_FAULT) == 0u, "boot with CHG_ON left set by the AFE: fault %u", ram_r32(O_FAULT));
    if (CG.var >= 3 && CG.var <= 9 && CG.var != 7) {
        CHECK(CG.hi_seen, "PC0 never went LOW after the fault");
        uint64_t lim = CG.var == 3 ? 1400 : (CG.var == 6 ? 200 : 350);
        CHECK(!CG.hi_seen || CG.t_hi <= lim, "PC0 went LOW %llu ms after the fault (limit %llu)", (unsigned long long)CG.t_hi, (unsigned long long)lim);
        if (CG.var != 6) {
            CHECK(CG.lo2_seen, "PC0 never went HIGH again after recovery");
            uint64_t lim2 = CG.var == 4 ? 3500 : (CG.var == 3 ? 3000 : 1500);
            CHECK(!CG.lo2_seen || CG.t_lo <= lim2, "PC0 high again only %llu ms after recovery (limit %llu)", (unsigned long long)CG.t_lo, (unsigned long long)lim2);
            CHECK(ram_r32(V26_CHG_STARTS) == 2u && ram_r32(V26_CHG_STOPS) == 1u, "one stop, one restart: starts %u stops %u", ram_r32(V26_CHG_STARTS), ram_r32(V26_CHG_STOPS));
        }
    }
    if (CG.var != 6 && CG.var != 11) CHECK(ram_r32(O_FAULT) == 0u, "global fault %u", ram_r32(O_FAULT));
    CHECK(ram_r32(O_PD + 0x38u) == 0u, "HardFault count %u", ram_r32(O_PD + 0x38u));
    printf("  v27 chg var %d: starts %u stops %u reason 0x%x state 0x%x CE-edge events %d 0x03 writes %d\n", CG.var, ram_r32(V26_CHG_STARTS), ram_r32(V26_CHG_STOPS), ram_r32(V26_CHG_REASON), ram_r32(V26_CHG_STATE), chg_ev_count(CHGEV_CHG_EN, -1), chg_ev_count(CHGEV_WR, 0x03));
}


/* ---------------- v28: make-before-break precharge -> DSG handover (cmd 3), PCHG_EN (PC9) limits ----------------
 * PACK_P model (SP.pk_model): starts at 0 V, PCHG_EN on = BAT - 0.7 V (tau 150 ms), DSG_ON = BAT, both off = floating, decays at SP.pk_decay_vps.
 * 1 PACK_P decays 10 V/s after PCHG off (bench with the J13 NTC: 4.7 V/s, a loaded pack worse): v27 fails with F_PACK_LOW, v28 reaches DSG with PCHG still on
 * 2 the pack never comes up: F_PACK_LOW, PCHG_EN off after <= 1000 ms in total, no DSG write     3 DSG write NACKed at the handover: PCHG off, never a DSG
 * 4 DSG write accepted but DSG_ON does not read back: PCHG off      5 cmd 2: 600 ms pulse, PCHG off, no DSG, no fault      6 pack comes up late (during the extra 400 ms): DSG with PCHG still on
 * 7 cmd 0 during the pulse: PCHG off at once      8 BQ76920 stops answering during the pulse: F_I2C, PCHG off */
#define V26_PCHG_TOTAL 0x860u
static struct { int var, ph, cmd_sent; uint64_t t_rise_seen; } PK;
static void s_pchg(int a)
{
    memset(&PK, 0, sizeof PK); PK.var = a;
    S.no_attach = 1; S.ports = 0;
    SP.pk_model = 1; SP.pk_decay_vps = (a == 4) ? 0.0 : 10.0; SP.pchg_slack_ms = 2.0;
    if (a == 2 || a == 6) SP.pk_never_up = 1;
    if (a == 3) SP.bq_wr_nack_pchg = 1;
    if (a == 8) SP.bq_wr_nack_pchg = 2;
    if (a == 4) SP.bq_dsg_ignored = 1;
}
static void t_pchg(void)
{
    uint64_t t = T();
    if (PK.ph == 0 && ram_r32(0) == MAGIC) { ram_w32(O_CMD, PK.var == 5 ? 2u : 3u); PK.ph = 1; PK.t_rise_seen = t; }
    if (PK.ph == 1 && sim_pchg_on) {
        uint64_t el = (sim_us() - sim_pchg_rise_ns / 1000ull) / 1000ull;
        if (PK.var == 6 && el >= 500u) SP.pk_never_up = 0;
        if (PK.var == 7 && el >= 300u) { ram_w32(O_CMD, 0); PK.ph = 2; }
    }
}
static int pchg_ev_index(int ev) { for (int i = 0; i < sim_chg_n; i++) if (sim_chg_ev[i].ev == ev) return i; return -1; }
static int pchg_rd_dsg_before(int idx) { for (int i = 0; i < idx; i++) if (sim_chg_ev[i].ev == CHGEV_RD && (sim_chg_ev[i].v & 2u)) return 1; return 0; }
static void e_pchg(void)
{
    int v = PK.var, fl = pchg_ev_index(CHGEV_PCHG_L), fh = pchg_ev_index(CHGEV_PCHG_H);
    uint32_t fault = ram_r32(O_FAULT), stage = ram_r32(O_STAGE), tot = ram_r32(V26_PCHG_TOTAL);
    int d = (int)tot - (int)sim_pchg_last_ms;
    CHECK(ram_r32(4) == 71u, "version %u", ram_r32(4));
    CHECK(ram_r32(O_PD + 0x38u) == 0u, "HardFault count %u", ram_r32(O_PD + 0x38u));
    CHECK(sim_pchg_rises == 1u && fh >= 0 && fl > fh && !sim_pchg_on && !(sim_gpio_odr(2) & (1u << 9)), "PCHG_EN: %u rising edges, still on %d, ODR 0x%x (must be one pulse, off at the end)", sim_pchg_rises, sim_pchg_on, sim_gpio_odr(2));
    CHECK(d >= -3 && d <= 3, "pchg_total_ms (0x860) %u vs the simulator's %u ms", tot, sim_pchg_last_ms);
    CHECK(sim_pchg_max_ms <= 1000u + 2u, "PCHG_EN high %u ms (limit 1000 ms)", sim_pchg_max_ms);
    CHECK(sim_u1_bad_writes == 0u, "BQ25756 bad writes %u", sim_u1_bad_writes);
    int handover_ok = fl >= 2 && sim_chg_ev[fl - 1].ev == CHGEV_RD && sim_chg_ev[fl - 1].v == 0x02 && sim_chg_ev[fl - 2].ev == CHGEV_WR && sim_chg_ev[fl - 2].v == 0x02;
    switch (v) {
    case 1: case 6:
        CHECK(fault == 0u && stage == 4u && (sim_bq_reg(5) & 0x03u) == 0x02u, "handover: fault %u stage %u SYS_CTRL2 0x%02x", fault, stage, sim_bq_reg(5));
        CHECK(handover_ok, "PCHG_EN fell without 'write 0x02, read back 0x02' right before it (make-before-break)");
        CHECK(ram_r32(0x24u) == 2u && (ram_r32(0x30u) & 4u), "pchg_phase %u gpio_out 0x%x (FAN5V_EN as before)", ram_r32(0x24u), ram_r32(0x30u));
        if (v == 1) CHECK(sim_pchg_last_ms >= 595u && sim_pchg_last_ms <= 800u, "pulse %u ms, want 600..800 (pass granularity)", sim_pchg_last_ms);
        else CHECK(sim_pchg_last_ms >= 800u && sim_pchg_last_ms <= 1000u, "late pack: pulse %u ms, want 800..1000 (pack_ok() re-checked every pass during the extra 400 ms)", sim_pchg_last_ms);
        CHECK(sim_chg_ev[fl].t_ns > sim_chg_ev[fl - 1].t_ns, "event order");
        break;
    case 2:
        CHECK(fault == 8u && stage == 0x80u && (sim_bq_reg(5) & 0x03u) == 0x00u, "pack never up: fault %u stage 0x%x SYS_CTRL2 0x%02x (want F_PACK_LOW 8, FAULT, DSG never written)", fault, stage, sim_bq_reg(5));
        CHECK(sim_pchg_last_ms >= 990u && sim_pchg_last_ms <= 1002u, "pulse %u ms, want the full 1000 ms limit (600 + 400)", sim_pchg_last_ms);
        CHECK(!pchg_rd_dsg_before(fl + 1) && sim_chg_ev[fl].ev == CHGEV_PCHG_L, "DSG_ON seen / written");
        break;
    case 3:
        CHECK(sim_bq_wr_nacks > 0u && !handover_ok, "DSG write NACKs %u, handover_ok %d", sim_bq_wr_nacks, handover_ok);
        CHECK(sim_pchg_last_ms >= 595u && sim_pchg_last_ms <= 800u, "PCHG off at the failed handover: pulse %u ms", sim_pchg_last_ms);
        CHECK((sim_bq_reg(5) & 0x03u) == 0x00u && fault == 8u, "after a failed DSG write: SYS_CTRL2 0x%02x fault %u (v27 retry path: F_PACK_LOW 2.5 s after the end, PACK_P floating)", sim_bq_reg(5), fault);
        break;
    case 4:
        CHECK(!handover_ok && !pchg_rd_dsg_before(fl), "DSG_ON must not read back as set");
        CHECK(sim_pchg_last_ms >= 595u && sim_pchg_last_ms <= 800u, "PCHG off at the failed handover: pulse %u ms", sim_pchg_last_ms);
        CHECK(fault == 9u && (sim_bq_reg(5) & 0x03u) == 0x00u, "DSG never set: fault %u (want F_DSG_DROPPED 9) SYS_CTRL2 0x%02x", fault, sim_bq_reg(5));
        break;
    case 5:
        CHECK(fault == 0u && stage == 2u && (sim_bq_reg(5) & 0x03u) == 0x00u && ram_r32(0x24u) == 2u, "cmd 2: fault %u stage %u SYS_CTRL2 0x%02x phase %u", fault, stage, sim_bq_reg(5), ram_r32(0x24u));
        CHECK(sim_pchg_last_ms >= 595u && sim_pchg_last_ms <= 800u, "cmd 2 pulse %u ms", sim_pchg_last_ms);
        CHECK(!handover_ok, "cmd 2 must never switch DSG on");
        break;
    case 7:
        CHECK(fault == 0u && stage == 0u && ram_r32(O_CMD) == 0u && (sim_bq_reg(5) & 0x03u) == 0x00u, "cmd 0: fault %u stage %u", fault, stage);
        CHECK(sim_pchg_last_ms >= 300u && sim_pchg_last_ms <= 340u, "cmd 0 at 300 ms: PCHG_EN high %u ms", sim_pchg_last_ms);
        break;
    case 8:
        CHECK(fault == 7u && !handover_ok, "I2C lost: fault %u (want F_I2C 7)", fault);
        CHECK(sim_pchg_last_ms < 700u, "F_I2C: PCHG_EN high %u ms", sim_pchg_last_ms);
        break;
    }
    printf("  v28 pchg var %d: PCHG high %u ms (RAM %u) fault %u stage %u SYS_CTRL2 0x%02x DSG handover %s, BQ write NACKs %u\n", v, sim_pchg_last_ms, tot, fault, stage, sim_bq_reg(5), handover_ok ? "ok" : "no", sim_bq_wr_nacks);
}

/* ---------------- v29: cmd 8 with a stuck SYS_STAT OVRD_ALERT (0x10): SHIP + AFE_BOOT (PC11) recovery ----------------
 * The AFE model (sim.c) re-latches 0x10 on every SYS_STAT clear until it has been through SHIP (SYS_CTRL1 0x00 -> 0x01 -> 0x02) and a PC11 boot pulse.
 * 1 stuck 0x10, everything idle, cmd 8: SHIP once, 300 ms, PC11 pulse ~50 ms then Hi-Z, AFE re-initialised, SYS_STAT clean, no fault
 * 2 plain latched 0x10 (cleared by one write): cmd 8 clears it, no SHIP, no PC11 pulse beyond the boot one    3 stuck 0x10 while DSG is on (cmd 4): cmd 8 switches everything off first, then the same recovery
 * 4 cmd 8 with a clean SYS_STAT: nothing to recover, no SHIP */
static struct { int var, ph; uint64_t t_inj, t_cmd8; } AF;
static void s_afe(int a) { memset(&AF, 0, sizeof AF); AF.var = a; S.no_attach = 1; S.ports = 0; }
static void t_afe(void)
{
    uint64_t t = T();
    if (AF.ph == 0 && ram_r32(0) == MAGIC) { if (AF.var == 3) ram_w32(O_CMD, 4u); AF.ph = 1; }
    if (AF.ph == 1 && t >= 1500u) {
        if (AF.var == 1 || AF.var == 3) sim_bq_ovrd_stick();
        if (AF.var == 2) sim_bq_set(0, 0x10);
        AF.ph = 2; AF.t_inj = t;
    }
    if (AF.ph == 2 && t >= 2500u) { ram_w32(O_CMD, 8u); AF.ph = 3; AF.t_cmd8 = t; }
}
static void e_afe(void)
{
    int v = AF.var, stuck = (v == 1 || v == 3);
    CHECK(ram_r32(4) == 71u, "version %u", ram_r32(4));
    CHECK(ram_r32(O_PD + 0x38u) == 0u, "HardFault count %u", ram_r32(O_PD + 0x38u));
    CHECK(ram_r32(O_CMD) == 0u && ram_r32(O_FAULT) == 0u && ram_r32(O_STAGE) == 0u, "after cmd 8: cmd %u fault %u stage %u", ram_r32(O_CMD), ram_r32(O_FAULT), ram_r32(O_STAGE));
    CHECK((sim_bq_reg(0) & 0x3Fu) == 0u && (sim_bq_reg(5) & 0x03u) == 0x00u && !(sim_gpio_odr(2) & ((1u << 0) | (1u << 9))), "SYS_STAT 0x%02x SYS_CTRL2 0x%02x PC0 / PCHG_EN ODR 0x%04x: all must be clean / off", sim_bq_reg(0), sim_bq_reg(5), sim_gpio_odr(2));
    CHECK(sim_ship_bad == 0u, "SHIP writes out of sequence: %u", sim_ship_bad);
    CHECK(((sim_gpio_moder(2) >> 22) & 3u) == 0u, "PC11 (AFE_BOOT) not Hi-Z at the end: MODER 0x%x", (sim_gpio_moder(2) >> 22) & 3u);
    CHECK(sim_bq_reg(6) == 0x0Au && sim_bq_reg(7) == 0x54u && (sim_bq_reg(4) & 0x13u) == 0x10u, "AFE not re-initialised: PROTECT1 0x%02x PROTECT2 0x%02x SYS_CTRL1 0x%02x", sim_bq_reg(6), sim_bq_reg(7), sim_bq_reg(4));
    CHECK(chg_ev_count(CHGEV_CHG_EN, -1) == 0, "PC0 rose (charging enabled) %d time(s)", chg_ev_count(CHGEV_CHG_EN, -1));
    if (stuck) {
        CHECK(sim_bq_ship_n == 1u && sim_bq_boot_n == 1u, "SHIP %u times, AFE booted %u times (want 1 / 1)", sim_bq_ship_n, sim_bq_boot_n);
        CHECK(sim_afe_pulses == 2u && sim_afe_pulse_us >= 45000ull && sim_afe_pulse_us <= 60000ull, "PC11 pulses %u, last %llu us (want the boot pulse + one ~50 ms pulse)", sim_afe_pulses, (unsigned long long)sim_afe_pulse_us);
        CHECK(sim_ship_gap_us >= 280000ull && sim_ship_gap_us <= 350000ull, "SHIP -> AFE_BOOT pulse %llu us (want ~300 ms)", (unsigned long long)sim_ship_gap_us);
        if (v == 3) CHECK(chg_ev_count(CHGEV_WR, 0x00) >= 1, "DSG was not switched off before SHIP");
    } else {
        CHECK(sim_bq_ship_n == 0u && sim_bq_boot_n == 0u && sim_afe_pulses == 1u, "no SHIP expected: SHIP %u boots %u PC11 pulses %u (the boot pulse only)", sim_bq_ship_n, sim_bq_boot_n, sim_afe_pulses);
    }
    printf("  v29 afe var %d: SHIP %u boot %u PC11 pulses %u (last %llu us, SHIP->pulse %llu us) SYS_STAT 0x%02x\n", v, sim_bq_ship_n, sim_bq_boot_n, sim_afe_pulses, (unsigned long long)sim_afe_pulse_us, (unsigned long long)sim_ship_gap_us, sim_bq_reg(0));
}

/* ---------------- v30: J1 / J5 charge-input select, CH224_PG, raw input voltages ----------------
 * 1 boot default J5     2 switch J5 -> J1 while charging: stop charge, both enables LOW >= 50 ms, then PC1
 * 3 both off            4 sel > 2 ignored     5 CH224_PG and vusb_mv / vsol_mv     6 J1 -> J5, dead time again */
#define V30_SEL 0x864u
#define V30_ACT 0x868u
#define V30_PG 0x86Cu
#define V30_VUSB 0x870u
#define V30_VSOL 0x874u
static struct {
    int var, ph, both_seen, on_seen, ce_low_seen, dead_ok, overlap, pg_seen;
    uint64_t t_req, t_both, t_on, t_ce;
    uint32_t stops0;
} IN;
static uint32_t pc_odr(void) { return sim_gpio_odr(2); }
static int pc1_hi(void) { return (pc_odr() & 2u) != 0u; }
static int pc2_hi(void) { return (pc_odr() & 4u) != 0u; }
static void s_in(int a)
{
    memset(&IN, 0, sizeof IN); IN.var = a;
    S.no_attach = 1; S.ports = 1;
    if (a == 2 || a == 3 || a == 6) SP.u1_en = 1;
    if (a == 5) { SP.vusb_mv = 20000; SP.vsol_mv = 12000; SP.ch224_low = 1; }
}
static void t_in(void)
{
    uint64_t t = T();
    common_tick();
    if (pc1_hi() && pc2_hi()) IN.overlap = 1;
    if (IN.var == 5 && ram_r32(V30_PG) == 1u) IN.pg_seen = 1;
    if (IN.var == 5 && IN.ph == 0 && t >= 400u) { SP.ch224_low = 0; SP.vusb_mv = 5000; IN.ph = 1; IN.t_req = t; }
    if ((IN.var == 2 || IN.var == 3 || IN.var == 6) && IN.ph == 0 && t >= 3000u && CG_CHG_EN()) {
        IN.ph = 1; IN.t_req = t; IN.stops0 = ram_r32(V26_CHG_STOPS);
        ram_w32(V30_SEL, IN.var == 3 ? 2u : 1u);
    }
    if (IN.var == 4 && IN.ph == 0 && t >= 1500u) { IN.ph = 1; ram_w32(V30_SEL, 7u); }
    if (IN.var == 6 && IN.ph == 2 && t >= IN.t_on + 200u) { IN.ph = 3; IN.both_seen = 0; IN.on_seen = 0; IN.dead_ok = 0; IN.ce_low_seen = 0; IN.t_req = t; ram_w32(V30_SEL, 0u); }
    if (IN.ph >= 1 && (IN.var == 2 || IN.var == 3 || IN.var == 6)) {
        if (!CG_CHG_EN() && !IN.ce_low_seen) { IN.ce_low_seen = 1; IN.t_ce = t; }
        if (!pc1_hi() && !pc2_hi() && !IN.both_seen) { IN.both_seen = 1; IN.t_both = t; }
        if (IN.both_seen && !IN.on_seen) {
            int want = (IN.var == 3) ? 0 : (IN.ph >= 3 ? pc2_hi() : pc1_hi());
            if (IN.var == 3) { if (ram_r32(V30_ACT) == 0u && t >= IN.t_both + 50u) { IN.on_seen = 1; IN.t_on = t; } }
            else if (want) { IN.on_seen = 1; IN.t_on = t; if (IN.t_on - IN.t_both >= 50u) IN.dead_ok = 1; }
        }
        if (IN.var == 6 && IN.ph == 1 && IN.on_seen) IN.ph = 2;
    }
}
static void e_in(void)
{
    uint32_t sel = ram_r32(V30_SEL), act = ram_r32(V30_ACT);
    CHECK(ram_r32(4) == 71u, "version %u", ram_r32(4));
    CHECK(ram_r32(O_PD + 0x38u) == 0u, "HardFault count %u", ram_r32(O_PD + 0x38u));
    CHECK(!IN.overlap && !(pc1_hi() && pc2_hi()), "PC1 and PC2 were HIGH together");
    CHECK(((sim_gpio_moder(2) >> 2) & 3u) == 1u && ((sim_gpio_moder(2) >> 4) & 3u) == 1u, "PC1 / PC2 not push-pull outputs: MODER 0x%x", sim_gpio_moder(2));
    CHECK(((sim_gpio_moder(1) >> 6) & 3u) == 0u && ((sim_gpio_pupdr(1) >> 6) & 3u) == 0u, "PB3 not an input without pull: MODER 0x%x PUPDR 0x%x", sim_gpio_moder(1), sim_gpio_pupdr(1));
    CHECK(((sim_gpio_moder(2) >> 8) & 3u) == 3u && ((sim_gpio_moder(2) >> 10) & 3u) == 3u, "PC4 / PC5 not analog: MODER 0x%x", sim_gpio_moder(2));
    switch (IN.var) {
    case 1:
        CHECK(sel == 0u && act == 1u && !pc1_hi() && pc2_hi(), "boot default: sel %u active %u PC1 %d PC2 %d", sel, act, pc1_hi(), pc2_hi());
        CHECK(ram_r32(V30_PG) == 0u, "boot PG %u, PB3 should read HIGH (no contract)", ram_r32(V30_PG));
        break;
    case 2: case 6:
        CHECK(IN.ph >= 1 && IN.ce_low_seen && IN.both_seen && IN.on_seen && IN.dead_ok, "switch: ce_low %d both_low %d selected %d dead_ok %d", IN.ce_low_seen, IN.both_seen, IN.on_seen, IN.dead_ok);
        CHECK(!IN.ce_low_seen || IN.t_ce <= IN.t_both + 2u, "PC0 went LOW at %llu ms, both enables LOW at %llu ms (charge must stop first)", (unsigned long long)IN.t_ce, (unsigned long long)IN.t_both);
        CHECK(!IN.both_seen || !IN.on_seen || IN.t_on - IN.t_both >= 50u, "dead time %llu ms, want >= 50", (unsigned long long)(IN.t_on - IN.t_both));
        CHECK(ram_r32(V26_CHG_STOPS) > IN.stops0, "charge was not stopped on the input switch: stops %u", ram_r32(V26_CHG_STOPS));
        if (IN.var == 2) CHECK(sel == 1u && act == 2u && pc1_hi() && !pc2_hi(), "J1: sel %u active %u PC1 %d PC2 %d", sel, act, pc1_hi(), pc2_hi());
        else CHECK(sel == 0u && act == 1u && !pc1_hi() && pc2_hi(), "back to J5: sel %u active %u PC1 %d PC2 %d", sel, act, pc1_hi(), pc2_hi());
        CHECK((sim_bq_reg(5) & 0x03u) != 0x03u || CG_CHG_EN(), "SYS_CTRL2 0x03 while PC0 is LOW");
        break;
    case 3:
        CHECK(IN.ce_low_seen && IN.both_seen && IN.on_seen, "both off: ce_low %d both_low %d settled %d", IN.ce_low_seen, IN.both_seen, IN.on_seen);
        CHECK(sel == 2u && act == 0u && !pc1_hi() && !pc2_hi() && !CG_CHG_EN(), "both off: sel %u active %u PC1 %d PC2 %d PC0 %d", sel, act, pc1_hi(), pc2_hi(), CG_CHG_EN());
        CHECK(ram_r32(V26_CHG_STOPS) > IN.stops0 && ram_r32(V26_CHG_ON_REQ) == 0u, "both off: charge still requested, stops %u", ram_r32(V26_CHG_STOPS));
        break;
    case 4:
        CHECK(sel == 7u && act == 1u && !pc1_hi() && pc2_hi(), "sel 7 must be ignored: sel %u active %u PC1 %d PC2 %d", sel, act, pc1_hi(), pc2_hi());
        break;
    case 5: {
        int32_t vu = (int32_t)ram_r32(V30_VUSB), vs = (int32_t)ram_r32(V30_VSOL);
        CHECK(IN.pg_seen, "CH224_PG never read 1 while PB3 was LOW");
        CHECK(IN.ph == 1 && ram_r32(V30_PG) == 0u, "PG after release %u (want 0)", ram_r32(V30_PG));
        CHECK(vu >= 4900 && vu <= 5100, "vusb_mv %d, want 5000 after the step (was 20000)", vu);
        CHECK(vs >= 11900 && vs <= 12100, "vsol_mv %d, want 12000", vs);
        break;
    }
    }
    printf("  v30 in var %d: sel %u active %u PC1 %d PC2 %d PG %u vusb %d vsol %d dead %llu ms\n", IN.var, sel, act, pc1_hi(), pc2_hi(), ram_r32(V30_PG), (int)ram_r32(V30_VUSB), (int)ram_r32(V30_VSOL),
           (unsigned long long)(IN.on_seen && IN.both_seen ? IN.t_on - IN.t_both : 0u));
}

/* ---------------- v31: ICHG and solar MPPT. Boot defaults stay v30. ----------------
 * 1 defaults     2..5 ICHG 400 / 1000 / 3000 / 5000     6 clamp <400     7 clamp >14000     8 ichg 0 -> 14000
 * 9 MPPT on then off     10 REG0x2B change while MPPT on keeps cfg_ok     11 switch to J1 turns MPPT off
 * 12 MPPT request on J1 never sets EN_MPPT     13 chg_mppt_en > 1 ignored */
#define V31_MPPT 0x878u
#define V31_ICHG 0x87Cu
#define V31_ICHG_REG 0x880u
#define V31_MPP 0x884u
static struct { int var, ph; uint64_t t_cmd; } MP;
static void s_mppt(int a)
{
    memset(&MP, 0, sizeof MP); MP.var = a;
    S.no_attach = 1; S.ports = 1; SP.u1_en = 1;
}
static void t_mppt(void)
{
    common_tick();
    uint64_t t = T();
    if (MP.ph == 0 && t >= 50u) {
        sim_u1_set(0x1F, 0x34); sim_u1_set(0x20, 0x12);   /* MPP 0x1234, after sim_reset */
        MP.ph = 1;
    }
    if (MP.ph == 1 && t >= 2000u && ram_r32(0x800) == 1u) {
        MP.ph = 2; MP.t_cmd = t;
        switch (MP.var) {
        case 2: ram_w32(V31_ICHG, 400u); break;
        case 3: ram_w32(V31_ICHG, 1000u); break;
        case 4: ram_w32(V31_ICHG, 3000u); break;
        case 5: ram_w32(V31_ICHG, 5000u); break;
        case 6: ram_w32(V31_ICHG, 100u); break;
        case 7: ram_w32(V31_ICHG, 20000u); break;
        case 8: ram_w32(V31_ICHG, 0u); break;
        case 9: case 10: case 11: ram_w32(V31_MPPT, 1u); break;
        case 12: ram_w32(V30_SEL, 1u); break;
        case 13: ram_w32(V31_MPPT, 7u); break;
        }
    }
    if (MP.var == 9 && MP.ph == 2 && sim_u1_reg(0x1A) == 0x21u) { MP.ph = 3; ram_w32(V31_MPPT, 0u); }
    if (MP.var == 10 && MP.ph == 2 && sim_u1_reg(0x1A) == 0x21u && ram_r32(0x800) == 1u) {
        MP.ph = 3; MP.t_cmd = t; sim_u1_set(0x2B, 0x11);
    }
    if (MP.var == 11 && MP.ph == 2 && sim_u1_reg(0x1A) == 0x21u) { MP.ph = 3; ram_w32(V30_SEL, 1u); }
    if (MP.var == 12 && MP.ph == 2 && ram_r32(V30_ACT) == 2u) { MP.ph = 3; ram_w32(V31_MPPT, 1u); }
}
static void e_mppt(void)
{
    uint32_t ichg = ram_r32(V31_ICHG), reg = ram_r32(V31_ICHG_REG);
    uint16_t hw = (uint16_t)(sim_u1_reg(0x02) | (sim_u1_reg(0x03) << 8));
    CHECK(ram_r32(4) == 71u, "version %u", ram_r32(4));
    CHECK(ram_r32(O_PD + 0x38u) == 0u, "HardFault count %u", ram_r32(O_PD + 0x38u));
    CHECK(sim_u1_bad_writes == 0u, "BQ25756 bad writes %u", sim_u1_bad_writes);
    CHECK(sim_u1_reg(0x17) == 0xC9 && sim_u1_reg(0x18) == 0xC0 && sim_u1_reg(0x19) == 0x00, "REG17 / 18 / 19 changed");
    CHECK(sim_u1_first_reg == 0x15u, "REG0x15 must be the first write, got 0x%02x", sim_u1_first_reg);
    CHECK(ram_r32(V31_MPP) == 0x1234u, "chg_mpp_reg 0x%x, want 0x1234", ram_r32(V31_MPP));
    CHECK(reg == hw, "chg_ichg_reg 0x%x, chip 0x%x", reg, hw);
    switch (MP.var) {
    case 1:
        CHECK(ram_r32(V30_SEL) == 0u && ram_r32(V30_ACT) == 1u && ram_r32(V31_MPPT) == 0u && ichg == 14000u && reg == 0x0460u, "boot defaults sel %u act %u mppt %u ichg %u reg 0x%x",
              ram_r32(V30_SEL), ram_r32(V30_ACT), ram_r32(V31_MPPT), ichg, reg);
        CHECK(sim_u1_reg(0x1A) == 0x20u && sim_u1_reg(0x02) == 0x60u && sim_u1_reg(0x03) == 0x04u && sim_u1_writes == 7u && ram_r32(0x800) == 1u,
              "boot U1: REG1A 0x%02x ICHG 0x%02x%02x writes %u cfg_ok %u", sim_u1_reg(0x1A), sim_u1_reg(0x03), sim_u1_reg(0x02), sim_u1_writes, ram_r32(0x800));
        break;
    case 2: CHECK(ichg == 400u && reg == 0x0020u && ram_r32(0x800) == 1u, "400 mA: ichg %u reg 0x%x cfg %u", ichg, reg, ram_r32(0x800)); break;
    case 3: CHECK(ichg == 1000u && reg == 0x0050u && ram_r32(0x800) == 1u, "1000 mA: ichg %u reg 0x%x", ichg, reg); break;
    case 4: CHECK(ichg == 3000u && reg == 0x00F0u && ram_r32(0x800) == 1u, "3000 mA: ichg %u reg 0x%x", ichg, reg); break;
    case 5: CHECK(ichg == 5000u && reg == 0x0190u && ram_r32(0x800) == 1u, "5000 mA: ichg %u reg 0x%x", ichg, reg); break;
    case 6: CHECK(ichg == 400u && reg == 0x0020u && ram_r32(0x800) == 1u, "clamp <400: ichg %u reg 0x%x", ichg, reg); break;
    case 7: CHECK(ichg == 14000u && reg == 0x0460u && ram_r32(0x800) == 1u, "clamp >14000: ichg %u reg 0x%x", ichg, reg); break;
    case 8: CHECK(ichg == 14000u && reg == 0x0460u && ram_r32(0x800) == 1u, "ichg 0 -> 14000: ichg %u reg 0x%x", ichg, reg); break;
    case 9:
        CHECK(MP.ph == 3 && ram_r32(V31_MPPT) == 0u && sim_u1_reg(0x1A) == 0x20u && sim_u1_reg(0x2B) == 0xA0u && ram_r32(0x800) == 1u,
              "MPPT off: ph %d en %u REG1A 0x%02x REG2B 0x%02x cfg %u", MP.ph, ram_r32(V31_MPPT), sim_u1_reg(0x1A), sim_u1_reg(0x2B), ram_r32(0x800));
        break;
    case 10:
        CHECK(MP.ph == 3 && T() >= MP.t_cmd + 1500u && sim_u1_reg(0x1A) == 0x21u && sim_u1_reg(0x2B) == 0x11u && ram_r32(0x800) == 1u,
              "REG2B change while MPPT: ph %d REG1A 0x%02x REG2B 0x%02x cfg_ok %u", MP.ph, sim_u1_reg(0x1A), sim_u1_reg(0x2B), ram_r32(0x800));
        break;
    case 11:
        CHECK(MP.ph == 3 && ram_r32(V30_SEL) == 1u && ram_r32(V30_ACT) == 2u && sim_u1_reg(0x1A) == 0x20u && ram_r32(0x800) == 1u,
              "J1 must drop MPPT: sel %u act %u REG1A 0x%02x cfg %u", ram_r32(V30_SEL), ram_r32(V30_ACT), sim_u1_reg(0x1A), ram_r32(0x800));
        CHECK(pc1_hi() && !pc2_hi(), "J1 pins PC1 %d PC2 %d", pc1_hi(), pc2_hi());
        break;
    case 12:
        CHECK(MP.ph == 3 && ram_r32(V31_MPPT) == 1u && ram_r32(V30_ACT) == 2u && sim_u1_reg(0x1A) == 0x20u && ram_r32(0x800) == 1u,
              "MPPT on J1 refused: en %u act %u REG1A 0x%02x", ram_r32(V31_MPPT), ram_r32(V30_ACT), sim_u1_reg(0x1A));
        break;
    case 13:
        CHECK(ram_r32(V31_MPPT) == 7u && sim_u1_reg(0x1A) == 0x20u && ram_r32(0x800) == 1u, "mppt_en 7 ignored: en %u REG1A 0x%02x", ram_r32(V31_MPPT), sim_u1_reg(0x1A));
        break;
    }
    printf("  v31 var %d: mppt %u ichg %u reg 0x%x mpp 0x%x REG1A 0x%02x REG2B 0x%02x cfg %u writes %u\n", MP.var, ram_r32(V31_MPPT), ichg, reg, ram_r32(V31_MPP),
           sim_u1_reg(0x1A), sim_u1_reg(0x2B), ram_r32(0x800), sim_u1_writes);
}

/* ---------------- v32: VAC_DPM. Boot defaults stay v31. ----------------
 * 1 defaults     2 12000     3 15000     4 zero -> 4200     5 clamp <4200     6 clamp >30000
 * 7 floor 4219 -> 4200     8 MPPT on then VAC_DPM 12000 while EN_MPPT = 1 */
#define V32_DPM 0x888u
#define V32_DPM_REG 0x88Cu
static struct { int var, ph; uint64_t t_cmd; } DP;
static void s_dpm(int a)
{
    memset(&DP, 0, sizeof DP); DP.var = a;
    S.no_attach = 1; S.ports = 1; SP.u1_en = 1;
}
static void t_dpm(void)
{
    common_tick();
    uint64_t t = T();
    if (DP.ph == 0 && t >= 2000u && ram_r32(0x800) == 1u) {
        DP.ph = 1; DP.t_cmd = t;
        switch (DP.var) {
        case 2: ram_w32(V32_DPM, 12000u); break;
        case 3: ram_w32(V32_DPM, 15000u); break;
        case 4: ram_w32(V32_DPM, 0u); break;
        case 5: ram_w32(V32_DPM, 1000u); break;
        case 6: ram_w32(V32_DPM, 40000u); break;
        case 7: ram_w32(V32_DPM, 4219u); break;
        case 8: ram_w32(V31_MPPT, 1u); break;
        }
    }
    if (DP.var == 8 && DP.ph == 1 && sim_u1_reg(0x1A) == 0x21u && ram_r32(0x800) == 1u) {
        DP.ph = 2; DP.t_cmd = t; ram_w32(V32_DPM, 12000u);
    }
}
static void e_dpm(void)
{
    uint32_t mv = ram_r32(V32_DPM), reg = ram_r32(V32_DPM_REG);
    uint16_t hw = (uint16_t)(sim_u1_reg(0x08) | (sim_u1_reg(0x09) << 8));
    CHECK(ram_r32(4) == 71u, "version %u", ram_r32(4));
    CHECK(ram_r32(O_PD + 0x38u) == 0u, "HardFault count %u", ram_r32(O_PD + 0x38u));
    CHECK(sim_u1_bad_writes == 0u, "BQ25756 bad writes %u", sim_u1_bad_writes);
    CHECK(sim_u1_reg(0x17) == 0xC9 && sim_u1_reg(0x18) == 0xC0 && sim_u1_reg(0x19) == 0x00, "REG17 / 18 / 19 changed");
    CHECK(sim_u1_first_reg == 0x15u, "REG0x15 must be the first write, got 0x%02x", sim_u1_first_reg);
    CHECK(reg == hw, "chg_vac_dpm_reg 0x%x, chip 0x%x", reg, hw);
    CHECK(ram_r32(0x800) == 1u, "cfg_ok %u", ram_r32(0x800));
    switch (DP.var) {
    case 1:
        CHECK(ram_r32(V30_SEL) == 0u && ram_r32(V30_ACT) == 1u && ram_r32(V31_MPPT) == 0u && ram_r32(V31_ICHG) == 14000u && ram_r32(V31_ICHG_REG) == 0x0460u,
              "v31 defaults sel %u act %u mppt %u ichg %u", ram_r32(V30_SEL), ram_r32(V30_ACT), ram_r32(V31_MPPT), ram_r32(V31_ICHG));
        CHECK(mv == 4200u && reg == 0x0348u && sim_u1_reg(0x08) == 0x48u && sim_u1_reg(0x09) == 0x03u && sim_u1_writes == 7u,
              "boot VAC_DPM mv %u reg 0x%x writes %u", mv, reg, sim_u1_writes);
        break;
    case 2: CHECK(mv == 12000u && reg == 0x0960u, "12000 mV: mv %u reg 0x%x", mv, reg); break;
    case 3: CHECK(mv == 15000u && reg == 0x0BB8u, "15000 mV: mv %u reg 0x%x", mv, reg); break;
    case 4: CHECK(mv == 4200u && reg == 0x0348u, "0 -> 4200: mv %u reg 0x%x", mv, reg); break;
    case 5: CHECK(mv == 4200u && reg == 0x0348u, "clamp <4200: mv %u reg 0x%x", mv, reg); break;
    case 6: CHECK(mv == 30000u && reg == 0x1770u, "clamp >30000: mv %u reg 0x%x", mv, reg); break;
    case 7: CHECK(mv == 4200u && reg == 0x0348u, "floor 4219: mv %u reg 0x%x", mv, reg); break;
    case 8:
        CHECK(DP.ph == 2 && ram_r32(V31_MPPT) == 1u && sim_u1_reg(0x1A) == 0x21u && mv == 12000u && reg == 0x0960u,
              "VAC_DPM while MPPT: ph %d mppt %u REG1A 0x%02x mv %u reg 0x%x", DP.ph, ram_r32(V31_MPPT), sim_u1_reg(0x1A), mv, reg);
        break;
    }
    printf("  v32 var %d: mv %u reg 0x%x chip 0x%04x REG1A 0x%02x cfg %u writes %u\n", DP.var, mv, reg, hw, sim_u1_reg(0x1A), ram_r32(0x800), sim_u1_writes);
}

/* ---------------- v33: autonomous production ----------------
 * 1 boot stays OFF     2 button start DSG then SYS/AUD/FAN     3 ON short press btn_event
 * 4 long press force off     5 local F_VBUS_LIVE on PS_OFF     6 J5 then J1 auto select
 * 7 UV then auto charge     8 LOOPBACK J2-J1     9 JSON + PING     10 POWEROFF / FAN / PORTS */
#define V33_SYS 0x894u
#define V33_BTN 0x898u
#define V33_LOOP 0x89Cu
#define V33_VLIVE 0x8A0u
#define V33_FANPWM 0x8A4u
#define V33_FMODE 0x8A8u
#define V33_PORTS 0x8ACu
#define V33_UV 0x8B4u
#define V33_IWDG 0x8C4u
static struct {
    int var, ph, sys_before_dsg, saw_dsg, saw_sys, saw_aud, saw_fan, live_seen, live_cleared, loop_seen, json_seen, pong_seen;
    uint64_t t0, t_dsg, t_sys;
} P3;
static int pd1_hi(void) { return (sim_gpio_odr(3) & 2u) != 0u; }
static int pd3_hi(void) { return (sim_gpio_odr(3) & 8u) != 0u; }
static int pd8_hi(void) { return (sim_gpio_odr(3) & 0x100u) != 0u; }
static int pc7_hi(void) { return (sim_gpio_odr(2) & 0x80u) != 0u; }
static void s_v33(int a)
{
    memset(&P3, 0, sizeof P3); P3.var = a;
    v33_keep_prod = 1;
    S.no_attach = 1; S.ports = 0;
    if (a == 6 || a == 7) SP.u1_en = 1;
    if (a == 8) { S.no_attach = 0; SP.sink_port = 0; SP.u1_en = 1; SP.sink_max_mv = 5000; SP.sink_req_pos = 1; }   /* 5 V contract: LOOPBACK probe must not look like an HV ramp */
}
static void t_v33(void)
{
    uint64_t t = T();
    if (ram_r32(0) != MAGIC) return;
    if (P3.ph == 0) { P3.ph = 1; P3.t0 = t; }
    if (pd1_hi() && ram_r32(O_STAGE) != 4u) P3.sys_before_dsg = 1;
    if (ram_r32(O_STAGE) == 4u && !P3.saw_dsg) { P3.saw_dsg = 1; P3.t_dsg = t; }
    if (pd1_hi() && !P3.saw_sys) { P3.saw_sys = 1; P3.t_sys = t; }
    if (pd3_hi()) P3.saw_aud = 1;
    if (pc7_hi()) P3.saw_fan = 1;
    if (P3.var == 2 || P3.var == 3 || P3.var == 4 || P3.var == 7 || P3.var == 8 || P3.var == 10) {
        if (P3.ph == 1 && t >= P3.t0 + 80u) { sim_btn_set(1); P3.ph = 2; P3.t0 = t; }
        if (P3.ph == 2 && t >= P3.t0 + 160u) { sim_btn_set(0); P3.ph = 3; P3.t0 = t; }
    }
    if (P3.var == 3 && P3.ph == 3 && ram_r32(V33_SYS) == 1u && t >= P3.t0 + 200u) { sim_btn_set(1); P3.ph = 4; P3.t0 = t; }
    if (P3.var == 3 && P3.ph == 4 && t >= P3.t0 + 250u) { sim_btn_set(0); P3.ph = 5; }
    if (P3.var == 4 && P3.ph == 3 && ram_r32(V33_SYS) == 1u && t >= P3.t0 + 200u) { sim_btn_set(1); P3.ph = 4; P3.t0 = t; }
    if (P3.var == 4 && P3.ph == 4 && t >= P3.t0 + 4200u) { sim_btn_set(0); P3.ph = 5; }
    if (P3.var == 5 && P3.ph == 1 && t >= 600u) { SP.vbus_adc_off_mv[0] = 2000; P3.ph = 2; P3.t0 = t; }
    if (P3.var == 5 && P3.ph == 2 && (ram_r32(V33_VLIVE) & 1u)) { P3.live_seen = 1; SP.vbus_adc_off_mv[0] = 0; P3.ph = 3; P3.t0 = t; }
    if (P3.var == 5 && P3.ph == 3 && P3.live_seen && !(ram_r32(V33_VLIVE) & 1u) && t >= P3.t0 + 150u) P3.live_cleared = 1;
    if (P3.var == 6 && P3.ph == 1 && t >= 800u) { SP.vsol_mv = 12000; P3.ph = 2; P3.t0 = t; }
    if (P3.var == 6 && P3.ph == 2 && ram_r32(V30_SEL) == 0u && ram_r32(V30_ACT) == 1u && t >= P3.t0 + 400u) {
        SP.vusb_mv = 20000; SP.ch224_low = 1; sim_ch224_spr_20v(1500u); P3.ph = 3;
    }
    if (P3.var == 7 && P3.ph == 3 && ram_r32(V33_SYS) == 1u) { sim_bq_set(0, 0x08); P3.ph = 4; P3.t0 = t; }
    if (P3.var == 7 && P3.ph >= 4 && P3.ph < 6) sim_bq_set(0, 0x08);   /* SYS_STAT is W1C: keep UV asserted until cells recover */
    if (P3.var == 7 && P3.ph == 4 && ram_r32(V33_UV) == 1u && !pd1_hi() && t >= P3.t0 + 300u) { SP.vsol_mv = 12000; P3.ph = 5; P3.t0 = t; }
    if (P3.var == 7 && P3.ph == 5 && t >= P3.t0 + 2500u) { sim_bq_set(0, 0); P3.ph = 6; }
    if (P3.var == 8 && P3.ph == 3 && ram_r32(V33_SYS) == 1u && ram_r32(O_PSTATE(0)) == 1u && t >= P3.t0 + 300u) { sink_attach(); P3.ph = 4; P3.t0 = t; }
    if (P3.var == 8 && P3.ph == 4 && ram_r32(V33_SYS) == 1u && ram_r32(O_PSTATE(0)) == PS_ON) {
        SP.loop_couple = 0; SP.ch224_low = 1; SP.vusb_mv = 5000; P3.ph = 5; P3.t0 = t;
    }
    if (P3.var == 8 && (ram_r32(V33_LOOP) & 1u)) P3.loop_seen = 1;
    if (P3.var == 9 && P3.ph == 1 && t >= 1200u) {
        if (strstr(sim_uart_tx_buf(), "\"stage\"")) P3.json_seen = 1;
        sim_uart_rx_str("PING\n"); P3.ph = 2; P3.t0 = t;
    }
    if (P3.var == 9 && P3.ph == 2 && strstr(sim_uart_tx_buf(), "\"pong\":1")) {
        P3.pong_seen = 1;
        sim_uart_rx_str("DUMP\n");
        P3.ph = 3;
    }
    if (P3.var == 10 && P3.ph == 3 && ram_r32(V33_SYS) == 1u) { sim_uart_rx_str("FAN 40\nPORTS 1\nPOWEROFF 1\n"); P3.ph = 4; P3.t0 = t; }
}
static void e_v33(void)
{
    CHECK(ram_r32(4) == 71u, "version %u", ram_r32(4));
    CHECK(ram_r32(0x890u) == 1u, "prod_en %u", ram_r32(0x890u));
    CHECK(ram_r32(0x10u) == 0u, "timeout_s %u", ram_r32(0x10u));
    CHECK(ram_r32(V33_IWDG) == 1u, "iwdg_on %u", ram_r32(V33_IWDG));
    CHECK(ram_r32(O_PD + 0x38u) == 0u, "HardFault count %u", ram_r32(O_PD + 0x38u));
    switch (P3.var) {
    case 1:
        CHECK(ram_r32(O_CMD) == 0u && ram_r32(O_STAGE) == 0u && !pd1_hi() && !pd3_hi() && !pc7_hi() && !pd8_hi(), "boot stayed OFF: cmd %u stage %u PD1 %d PD3 %d PC7 %d PD8 %d", ram_r32(O_CMD), ram_r32(O_STAGE), pd1_hi(), pd3_hi(), pc7_hi(), pd8_hi());
        break;
    case 2:
        CHECK(P3.saw_dsg && P3.saw_sys && !P3.sys_before_dsg, "start order: dsg %d sys %d sys_before_dsg %d t_dsg %llu t_sys %llu", P3.saw_dsg, P3.saw_sys, P3.sys_before_dsg, (unsigned long long)P3.t_dsg, (unsigned long long)P3.t_sys);
        CHECK(pd1_hi() && pd3_hi() && pc7_hi() && pd8_hi() && ram_r32(V33_SYS) == 1u, "rails after start: PD1 %d PD3 %d PC7 %d PD8 %d sys_on %u", pd1_hi(), pd3_hi(), pc7_hi(), pd8_hi(), ram_r32(V33_SYS));
        CHECK(ram_r32(O_FAULT) == 0u && ram_r32(O_STAGE) == 4u, "fault %u stage %u", ram_r32(O_FAULT), ram_r32(O_STAGE));
        break;
    case 3:
        CHECK(ram_r32(V33_SYS) == 1u && pd1_hi() && ram_r32(O_STAGE) == 4u, "short press cut power: sys %u PD1 %d stage %u", ram_r32(V33_SYS), pd1_hi(), ram_r32(O_STAGE));
        CHECK(ram_r32(V33_BTN) == 1u || P3.ph >= 5, "btn_event %u", ram_r32(V33_BTN));
        break;
    case 4:
        CHECK(!pd1_hi() && !pd3_hi() && ram_r32(V33_SYS) == 0u, "long press: PD1 %d PD3 %d sys %u", pd1_hi(), pd3_hi(), ram_r32(V33_SYS));
        break;
    case 5:
        CHECK(P3.live_seen && P3.live_cleared && ram_r32(O_FAULT) == 0u, "VBUS_LIVE local: seen %d cleared %d fault %u live 0x%x", P3.live_seen, P3.live_cleared, ram_r32(O_FAULT), ram_r32(V33_VLIVE));
        CHECK(ram_r32(O_STAGE) == 0u, "VBUS_LIVE dropped DSG: stage %u", ram_r32(O_STAGE));
        break;
    case 6:
        CHECK(ram_r32(V30_SEL) == 1u && ram_r32(V30_ACT) == 2u, "J1 priority: sel %u act %u", ram_r32(V30_SEL), ram_r32(V30_ACT));
        break;
    case 7:
        CHECK(ram_r32(O_FAULT) == 0u && ram_r32(V33_UV) == 0u, "UV recovery: fault %u uv_hold %u", ram_r32(O_FAULT), ram_r32(V33_UV));
        CHECK(ram_r32(O_STAGE) == 4u, "UV charge did not raise DSG: stage %u", ram_r32(O_STAGE));
        break;
    case 8:
        CHECK(P3.loop_seen && ram_r32(O_FAULT) == 0u, "LOOPBACK: seen %d fault %u loop 0x%x sel %u", P3.loop_seen, ram_r32(O_FAULT), ram_r32(V33_LOOP), ram_r32(V30_SEL));
        CHECK(ram_r32(V30_SEL) != 1u, "LOOPBACK still selected J1: sel %u", ram_r32(V30_SEL));
        break;
    case 9:
        CHECK(P3.json_seen && P3.pong_seen && strstr(sim_uart_tx_buf(), "\"sys_ma\"") && strstr(sim_uart_tx_buf(), "\"pack_ma\""), "UART json %d pong %d tx '%s'", P3.json_seen, P3.pong_seen, sim_uart_tx_buf());
        CHECK(strstr(sim_uart_tx_buf(), "\"sys_stat\"") && strstr(sim_uart_tx_buf(), "\"last_fault\""), "UART black-box fields missing");
        CHECK(strstr(sim_uart_tx_buf(), "0x20000000:") && strstr(sim_uart_tx_buf(), "12c5ca16") && strstr(sim_uart_tx_buf(), "\"dump\":2336"), "DUMP mdw missing in %u B tx", sim_uart_tx_len());
        CHECK(sim_uart_tx_len() >= 6000u, "DUMP short %u", sim_uart_tx_len());
        break;
    case 10:
        CHECK(ram_r32(V33_FMODE) == 40u && ram_r32(V33_PORTS) == 1u, "FAN/PORTS: mode %u mask %u", ram_r32(V33_FMODE), ram_r32(V33_PORTS));
        CHECK(!pd1_hi() && !pd8_hi() && ram_r32(V33_SYS) == 0u, "POWEROFF: PD1 %d PD8 %d sys %u", pd1_hi(), pd8_hi(), ram_r32(V33_SYS));
        break;
    }
    printf("  v33 var %d: stage %u sys %u fault %u dsg %d sys %d live %d/%d loop %d json %d pong %d\n",
           P3.var, ram_r32(O_STAGE), ram_r32(V33_SYS), ram_r32(O_FAULT), P3.saw_dsg, P3.saw_sys, P3.live_seen, P3.live_cleared, P3.loop_seen, P3.json_seen, P3.pong_seen);
}

/* ---------------- v35/v52/v53: J1 ICHG from CH224Q PDO, wait for PG, no 1 A yank lock ----------------
 * 1 30 W PD     2 65 W PD     3 100 W PD     4 non-PD 12 V after 2 s
 * 5 PD yank+replug restores PDO     6 U12 off until pick+PG     7 J5 solar 5000
 * 8 15 V 3 A beats 20 V 1.5 A (write 0x0A=3)
 * 9 20 V then sag 11.6 V: DPM stays, no 12 V re-pick     10 80 ms VBUS blip keeps PDO */
static struct {
    int var, ph, saw_2000, saw_hold, saw_on;
    uint64_t t0;
    uint32_t ichg_trip, ichg_back, dpm0;
} P5;
static void s_v35(int a)
{
    memset(&P5, 0, sizeof P5); P5.var = a;
    v33_keep_prod = 1;
    S.no_attach = 1; S.ports = 0; SP.u1_en = 1;
    if (a == 7) SP.vsol_mv = 12000;
    else if (a == 4) SP.vusb_mv = 12000;
    else if (a == 6) { SP.vusb_mv = 20000; SP.ch224_low = 0; sim_ch224_spr_20v(1500u); }
    else if (a == 8) {
        uint32_t mv[4] = {5000u, 9000u, 15000u, 20000u};
        uint32_t ma[4] = {3000u, 3000u, 3000u, 1500u};
        SP.vusb_mv = 20000; SP.ch224_low = 1; SP.ch224_cur = 30;
        sim_ch224_spr(4u, mv, ma);
    }
    else if (a == 9 || a == 10) {
        SP.vusb_mv = 20000; SP.ch224_low = 1; sim_ch224_spr_20v(1500u);
    }
    else {
        uint32_t ma20 = (a == 2) ? 3250u : (a == 3) ? 5000u : 1500u;
        SP.vusb_mv = 20000; SP.ch224_low = 1; sim_ch224_spr_20v(ma20);
    }
}
static void t_v35(void)
{
    uint64_t t = T();
    uint32_t ichg, act;
    if (ram_r32(0) != MAGIC) return;
    if (P5.ph == 0) { P5.ph = 1; P5.t0 = t; }
    ichg = ram_r32(V31_ICHG);
    act = ram_r32(V30_ACT);
    if (P5.var == 5 && P5.ph == 1 && act == 2u && ichg >= 1800u) {
        P5.saw_2000 = 1; P5.ichg_trip = ichg; P5.ph = 2; P5.t0 = t;
        SP.vusb_mv = 0; SP.ch224_low = 0;
    }
    if (P5.var == 5 && P5.ph == 2 && t >= P5.t0 + 400u) {
        SP.vusb_mv = 20000; SP.ch224_low = 1; P5.ph = 3; P5.t0 = t;
    }
    if (P5.var == 5 && P5.ph == 3 && act == 2u && t >= P5.t0 + 300u) {
        P5.ichg_back = ichg; P5.saw_on = 1; P5.ph = 4;
    }
    if (P5.var == 6 && P5.ph == 1) {
        if (act == 2u) P5.saw_on = 1;
        else P5.saw_hold = 1;
        if (t >= P5.t0 + 500u) { SP.ch224_low = 1; P5.ph = 2; P5.t0 = t; }
    }
    if (P5.var == 6 && P5.ph == 2 && act == 2u && ram_r32(V30_PG) == 1u) P5.saw_2000 = 1;
    if ((P5.var == 9 || P5.var == 10) && P5.ph == 1 && act == 2u && ichg >= 1800u) {
        P5.saw_2000 = 1; P5.ichg_trip = ichg; P5.dpm0 = ram_r32(V32_DPM); P5.ph = 2; P5.t0 = t;
        if (P5.var == 9) {
            uint32_t mv[2] = {12000u, 20000u};
            uint32_t ma[2] = {3000u, 1500u};
            sim_ch224_spr(2u, mv, ma);
            SP.vusb_mv = 11600;
        } else {
            SP.vusb_mv = 0; SP.ch224_low = 0;
        }
    }
    if (P5.var == 10 && P5.ph == 2 && t >= P5.t0 + 80u) {
        SP.vusb_mv = 20000; SP.ch224_low = 1; P5.ph = 3; P5.t0 = t;
    }
    if (P5.var == 10 && P5.ph == 3 && act == 2u && ichg >= 1800u) {
        P5.ichg_back = ichg; P5.saw_on = 1; P5.ph = 4;
    }
}
static void e_v35(void)
{
    uint32_t ichg = ram_r32(V31_ICHG);
    int32_t bat = (int32_t)ram_r32(0x8Cu);
    CHECK(ram_r32(4) == 71u, "version %u", ram_r32(4));
    CHECK(ram_r32(0x890u) == 1u, "prod_en %u", ram_r32(0x890u));
    CHECK(ram_r32(O_PD + 0x38u) == 0u, "HardFault count %u", ram_r32(O_PD + 0x38u));
    CHECK((ram_r32(0x34u) & 0x8u) == 0u, "sticky ERR_NACK 0x%x", ram_r32(0x34u));
    switch (P5.var) {
    case 1: case 2: case 3:
        CHECK(ram_r32(V30_SEL) == 1u && ram_r32(V30_ACT) == 2u, "J1 active sel %u act %u", ram_r32(V30_SEL), ram_r32(V30_ACT));
        CHECK(ichg == 14000u, "PD ichg %u (pack max, IAC_DPM limits input)", ichg);
        break;
    case 4:
        CHECK(ram_r32(V30_ACT) == 2u && ram_r32(V30_PG) == 0u, "non-PD J1 act %u pg %u", ram_r32(V30_ACT), ram_r32(V30_PG));
        CHECK(ichg == 14000u, "non-PD ichg %u", ichg);
        break;
    case 5:
        CHECK(P5.saw_2000 && P5.saw_on, "yank seq 2000 %d back %d trip %u", P5.saw_2000, P5.saw_on, P5.ichg_trip);
        CHECK(P5.ichg_back >= 1800u, "replug restores PDO ichg %u not 1 A", P5.ichg_back);
        CHECK(ichg >= 1800u, "held PDO after yank ichg %u", ichg);
        break;
    case 6:
        CHECK(P5.saw_hold && !P5.saw_on, "U12 before PG: hold %d early_on %d", P5.saw_hold, P5.saw_on);
        CHECK(P5.saw_2000 && ram_r32(V30_ACT) == 2u && ram_r32(V30_PG) == 1u, "after PG act %u pg %u", ram_r32(V30_ACT), ram_r32(V30_PG));
        break;
    case 7:
        CHECK(ram_r32(V30_SEL) == 0u && ichg == 14000u, "J5 sel %u ichg %u", ram_r32(V30_SEL), ichg);
        break;
    case 8:
        CHECK(SP.ch224_vwr == 3, "0x0A wrote %d want 3 (15 V)", SP.ch224_vwr);
        CHECK(ram_r32(V30_VUSB) >= 14000u && ram_r32(V30_VUSB) <= 16000u, "vusb after 15 V %u", ram_r32(V30_VUSB));
        CHECK(ram_r32(V30_SEL) == 1u && ram_r32(V30_ACT) == 2u && ram_r32(V30_PG) == 1u,
              "15 V J1 sel %u act %u pg %u", ram_r32(V30_SEL), ram_r32(V30_ACT), ram_r32(V30_PG));
        CHECK(ichg == 14000u, "15 V ichg %u", ichg);
        break;
    case 9:
        CHECK(P5.saw_2000 && P5.dpm0 >= 15000u, "20 V before sag dpm %u", P5.dpm0);
        CHECK(ram_r32(V32_DPM) >= 15000u, "DPM followed sag: %u", ram_r32(V32_DPM));
        CHECK(SP.ch224_vwr != 2, "re-picked 12 V: 0x0A=%d", SP.ch224_vwr);
        CHECK(ram_r32(V30_SEL) == 1u && ram_r32(V30_ACT) == 2u, "U12 dropped on sag sel %u act %u", ram_r32(V30_SEL), ram_r32(V30_ACT));
        CHECK(ichg >= 1800u, "ICHG fell to non-PD 12 V: %u", ichg);
        CHECK(ram_r32(V30_VUSB) >= 11000u && ram_r32(V30_VUSB) <= 13000u, "vusb after sag %u", ram_r32(V30_VUSB));
        break;
    case 10:
        CHECK(P5.saw_2000 && P5.saw_on, "80 ms blip seq trip %u back %u", P5.ichg_trip, P5.ichg_back);
        CHECK(P5.ichg_back >= 1800u && ichg >= 1800u, "blip cleared PDO ichg %u back %u", ichg, P5.ichg_back);
        CHECK(ram_r32(V30_ACT) == 2u, "U12 after blip act %u", ram_r32(V30_ACT));
        break;
    }
    printf("  v35 var %d: sel %u act %u pg %u ichg %u bat %d trip %u back %u\n",
           P5.var, ram_r32(V30_SEL), ram_r32(V30_ACT), ram_r32(V30_PG), ichg, bat, P5.ichg_trip, P5.ichg_back);
}

/* ---------------- v38: autonomous J4 insert, cold-boot / idle-OFF OVRD_ALERT recovery ----------------
 * 1 boot SYS_STAT 0x30 (DEVICE_XREADY|OVRD_ALERT): XREADY cleared, 0x10 recovered, stays OFF, button starts
 * 2 boot stuck OVRD_ALERT: SHIP + AFE_BOOT, clean, button starts
 * 3 boot OCD 0x01: no recovery, no SHIP, button start faults, SYS stays off
 * 4 late OVRD_ALERT while OFF: idle recovery, button starts
 * 5 late stuck OVRD_ALERT while OFF: idle SHIP, button starts
 * 6 OVRD_ALERT while SYS is on: no auto SHIP, F_SYS_STAT, rails drop */
static struct { int var, ph; uint64_t t0; } P8;
static void s_v38(int a)
{
    memset(&P8, 0, sizeof P8); P8.var = a;
    v33_keep_prod = 1;
    S.no_attach = 1; S.ports = 0;
    if (a == 1) SP.bq_stat_init = 0x30;
    if (a == 2) SP.bq_ovrd_stick_boot = 1;
    if (a == 3) SP.bq_stat_init = 0x01;
}
static void t_v38(void)
{
    uint64_t t = T();
    if (ram_r32(0) != MAGIC) return;
    if (P8.ph == 0) { P8.ph = 1; P8.t0 = t; }
    if ((P8.var == 4 || P8.var == 5) && P8.ph == 1 && t >= P8.t0 + 400u) {
        if (P8.var == 4) sim_bq_set(0, 0x10);
        else sim_bq_ovrd_stick();
        P8.ph = 2; P8.t0 = t;
    }
    if ((P8.var == 1 || P8.var == 2) && P8.ph == 1 &&
        ram_r32(O_FAULT) == 0u && (sim_bq_reg(0) & 0x3Fu) == 0u && t >= P8.t0 + 300u) {
        sim_btn_set(1); P8.ph = 3; P8.t0 = t;
    }
    if ((P8.var == 4 || P8.var == 5) && P8.ph == 2 &&
        ram_r32(O_FAULT) == 0u && ram_r32(V33_SYS) == 0u && (sim_bq_reg(0) & 0x3Fu) == 0u && t >= P8.t0 + 400u) {
        sim_btn_set(1); P8.ph = 3; P8.t0 = t;
    }
    if (P8.ph == 3 && t >= P8.t0 + 160u) { sim_btn_set(0); P8.ph = 4; P8.t0 = t; }
    if (P8.var == 3 && P8.ph == 1 && t >= P8.t0 + 200u) { sim_btn_set(1); P8.ph = 3; P8.t0 = t; }
    if (P8.var == 6 && P8.ph == 1 && t >= P8.t0 + 200u) { sim_btn_set(1); P8.ph = 3; P8.t0 = t; }
    if (P8.var == 6 && P8.ph == 4 && ram_r32(V33_SYS) == 1u && t >= P8.t0 + 300u) {
        sim_bq_ovrd_stick(); P8.ph = 5; P8.t0 = t;
    }
}
static void e_v38(void)
{
    CHECK(ram_r32(4) == 71u, "version %u", ram_r32(4));
    CHECK(ram_r32(0x890u) == 1u, "prod_en %u", ram_r32(0x890u));
    CHECK(ram_r32(O_PD + 0x38u) == 0u, "HardFault count %u", ram_r32(O_PD + 0x38u));
    CHECK(sim_ship_bad == 0u, "SHIP writes out of sequence: %u", sim_ship_bad);
    CHECK(chg_ev_count(CHGEV_CHG_EN, -1) == 0, "PC0 rose (charging enabled) %d time(s)", chg_ev_count(CHGEV_CHG_EN, -1));
    switch (P8.var) {
    case 1: case 4:
        CHECK(sim_bq_ship_n == 0u, "plain OVRD_ALERT shipped %u times", sim_bq_ship_n);
        CHECK((sim_bq_reg(0) & 0x27u) == 0u && ram_r32(O_FAULT) == 0u, "SYS_STAT 0x%02x fault %u", sim_bq_reg(0), ram_r32(O_FAULT));
        CHECK(ram_r32(V33_SYS) == 1u && pd1_hi() && ram_r32(O_STAGE) == 4u, "button start after recover: sys %u PD1 %d stage %u", ram_r32(V33_SYS), pd1_hi(), ram_r32(O_STAGE));
        break;
    case 2: case 5:
        CHECK(sim_bq_ship_n == 1u && sim_bq_boot_n == 1u, "stuck OVRD: SHIP %u boot %u", sim_bq_ship_n, sim_bq_boot_n);
        CHECK((sim_bq_reg(0) & 0x27u) == 0u && ram_r32(O_FAULT) == 0u, "SYS_STAT 0x%02x fault %u", sim_bq_reg(0), ram_r32(O_FAULT));
        CHECK(ram_r32(V33_SYS) == 1u && pd1_hi() && ram_r32(O_STAGE) == 4u, "button start after SHIP: sys %u PD1 %d stage %u", ram_r32(V33_SYS), pd1_hi(), ram_r32(O_STAGE));
        CHECK(!(sim_gpio_odr(2) & ((1u << 0) | (1u << 9))), "PC0 / PCHG_EN not off after SHIP: ODR 0x%04x", sim_gpio_odr(2));
        break;
    case 3:
        CHECK(sim_bq_ship_n == 0u, "OCD shipped %u times", sim_bq_ship_n);
        CHECK((sim_bq_reg(0) & 0x01u) != 0u, "OCD bit cleared: SYS_STAT 0x%02x", sim_bq_reg(0));
        CHECK(ram_r32(O_FAULT) == 2u && ram_r32(V33_SYS) == 0u && !pd1_hi(), "OCD start: fault %u sys %u PD1 %d", ram_r32(O_FAULT), ram_r32(V33_SYS), pd1_hi());
        break;
    case 6:
        CHECK(sim_bq_ship_n == 0u, "ON OVRD_ALERT shipped %u times", sim_bq_ship_n);
        CHECK(ram_r32(O_FAULT) == 2u && ram_r32(V33_SYS) == 0u && !pd1_hi(), "ON OVRD: fault %u sys %u PD1 %d", ram_r32(O_FAULT), ram_r32(V33_SYS), pd1_hi());
        CHECK(strstr(sim_uart_tx_buf(), "\"last_fault\":2") != 0, "blog last_fault missing in JSON: %s", sim_uart_tx_buf());
        break;
    }
    printf("  v38 var %d: SYS_STAT 0x%02x fault %u stage %u sys %u SHIP %u boot %u PD1 %d\n",
           P8.var, sim_bq_reg(0), ram_r32(O_FAULT), ram_r32(O_STAGE), ram_r32(V33_SYS), sim_bq_ship_n, sim_bq_boot_n, pd1_hi());
}

/* v42: C159 charged, PD1 analog at reset. Firmware must sample as input and never drive SYS_EN low. */
static void s_v42(int a)
{
    (void)a;
    v33_keep_prod = 1;
    S.no_attach = 1; S.ports = 0;
    SP.c159 = 1;
    SP.bq_sc2_init = 0x02;
}
static void t_v42(void)
{
    (void)T();
}
static void e_v42(void)
{
    CHECK(ram_r32(4) == 71u, "version %u", ram_r32(4));
    CHECK(ram_r32(0x890u) == 1u, "prod_en %u", ram_r32(0x890u));
    CHECK(sim_pd1_saw_out_low == 0u, "PD1 was driven low with C159 charged");
    CHECK(pd1_hi() && pd3_hi() && pc7_hi(), "rails: PD1 %d PD3 %d PC7 %d", pd1_hi(), pd3_hi(), pc7_hi());
    CHECK(ram_r32(V33_SYS) == 1u && ram_r32(0x8BCu) == 2u, "sys_on %u pwr_state %u", ram_r32(V33_SYS), ram_r32(0x8BCu));
    CHECK(ram_r32(O_CMD) == 3u && ram_r32(O_STAGE) == 4u, "cmd %u stage %u", ram_r32(O_CMD), ram_r32(O_STAGE));
    CHECK(ram_r32(O_FAULT) == 0u, "CC_READY must not FAULT: fault %u", ram_r32(O_FAULT));
    CHECK(((sim_gpio_moder(3) >> 2) & 3u) == 1u, "PD1 not output: MODER 0x%x", sim_gpio_moder(3));
    printf("  v42 C159 warm: sys %u PD1 %d PD3 %d PC7 %d stage %u out_low %u cc_en %u ready %u\n",
           ram_r32(V33_SYS), pd1_hi(), pd3_hi(), pc7_hi(), ram_r32(O_STAGE), sim_pd1_saw_out_low,
           ram_r32(0x8ECu), sim_cc_ready_n);
}

#define V43_SOC 0x8E0u
#define V43_CAP 0x8E4u
#define V43_CCEN 0x8ECu
#define V43_FAULT 0x900u
static struct { int var, ph, cap_set; uint64_t t0; int32_t cap0; } P43;
static void s_v43(int a)
{
    memset(&P43, 0, sizeof P43); P43.var = a;
    v33_keep_prod = 1;
    S.no_attach = 1; S.ports = 0;
    if (a == 0) { SP.c159 = 1; SP.bq_sc2_init = 0x02; }
    if (a == 1) { SP.u1_en = 1; SP.vsol_mv = 12000; SP.cc_raw = -118; }
    if (a == 2) SP.cc_raw = -118;
    if (a == 3) SP.cc_w1c_ignore = 1;
}
static void t_v43(void)
{
    uint64_t t = T();
    if (ram_r32(0) != MAGIC) return;
    if (P43.ph == 0) { P43.ph = 1; P43.t0 = t; }
    if (P43.var != 0) {
        if (P43.ph == 1 && t >= P43.t0 + 80u) { sim_btn_set(1); P43.ph = 2; P43.t0 = t; }
        if (P43.ph == 2 && t >= P43.t0 + 160u) { sim_btn_set(0); P43.ph = 3; P43.t0 = t; }
    }
    if (P43.var == 2 && ram_r32(V33_SYS) == 1u && t >= P43.t0 + 1500u) sim_cc_pd9_hold(1);
    if ((P43.var == 4 || P43.var == 5) && P43.ph == 3 && ram_r32(V33_SYS) == 1u) { P43.ph = 4; P43.t0 = t; }
    if (P43.var == 4 && P43.ph == 4 && t >= P43.t0 + 200u) { sim_bq_ovrd_stick(); P43.ph = 5; }
    if (P43.var == 5 && P43.ph == 4 && t >= P43.t0 + 200u) { sim_bq_set(0, (uint8_t)(sim_bq_reg(0) | 0x01u)); P43.ph = 5; }
    if (ram_r32(V43_CCEN) == 1u && !P43.cap_set) { P43.cap_set = 1; P43.cap0 = (int32_t)ram_r32(V43_CAP); }
}
static void e_v43(void)
{
    CHECK(ram_r32(4) == 71u, "version %u", ram_r32(4));
    switch (P43.var) {
    case 0:
        CHECK(ram_r32(O_FAULT) == 0u && pd1_hi() && ram_r32(V33_SYS) == 1u, "INA SOC: fault %u PD1 %d sys %u", ram_r32(O_FAULT), pd1_hi(), ram_r32(V33_SYS));
        CHECK(ram_r32(V43_CCEN) == 0u && ram_r32(V43_FAULT) == 0u, "CC_EN must stay off: cc_en %u cc_fault %u", ram_r32(V43_CCEN), ram_r32(V43_FAULT));
        CHECK(sim_cc_ready_n == 0u, "CC_READY %u", sim_cc_ready_n);
        CHECK((sim_bq_reg(5) & 0x40u) == 0u, "SYS_CTRL2 CC_EN 0x%02x", sim_bq_reg(5));
        CHECK((sim_bq_reg(0) & 0x27u) == 0u, "hard SYS_STAT 0x%02x", sim_bq_reg(0));
        break;
    case 1:
        CHECK(ram_r32(O_FAULT) == 0u && pd1_hi() && ram_r32(V33_SYS) == 1u, "charge INA SOC: fault %u PD1 %d sys %u", ram_r32(O_FAULT), pd1_hi(), ram_r32(V33_SYS));
        CHECK(ram_r32(V43_CCEN) == 0u && ram_r32(V43_FAULT) == 0u, "cc_en %u cc_fault %u", ram_r32(V43_CCEN), ram_r32(V43_FAULT));
        CHECK((sim_bq_reg(5) & 0x40u) == 0u, "SYS_CTRL2 CC_EN 0x%02x", sim_bq_reg(5));
        CHECK(sim_cc_ready_n == 0u, "CC_READY %u", sim_cc_ready_n);
        break;
    case 2:
        CHECK(ram_r32(V43_CCEN) == 0u, "CC_EN off: cc_en %u", ram_r32(V43_CCEN));
        CHECK(ram_r32(O_FAULT) == 6u && ram_r32(V33_SYS) == 0u && !pd1_hi(), "stuck PD9 without CC is F_ALERT: fault %u sys %u PD1 %d", ram_r32(O_FAULT), ram_r32(V33_SYS), pd1_hi());
        break;
    case 3:
        CHECK(ram_r32(V43_CCEN) == 0u && ram_r32(V43_FAULT) == 0u, "no CC: cc_en %u cc_fault %u", ram_r32(V43_CCEN), ram_r32(V43_FAULT));
        CHECK(pd1_hi() && ram_r32(O_FAULT) == 0u && ram_r32(V33_SYS) == 1u, "no CC_EN kept SYS_EN: PD1 %d fault %u sys %u", pd1_hi(), ram_r32(O_FAULT), ram_r32(V33_SYS));
        break;
    case 4:
        CHECK((ram_r32(O_FAULT) == 2u || ram_r32(O_FAULT) == 6u) && ram_r32(V33_SYS) == 0u && !pd1_hi(), "J4 OVRD without CC_EN: fault %u sys %u PD1 %d", ram_r32(O_FAULT), ram_r32(V33_SYS), pd1_hi());
        CHECK(sim_bq_ship_n == 0u, "ON OVRD shipped %u times", sim_bq_ship_n);
        break;
    case 5:
        CHECK(ram_r32(O_FAULT) == 2u && ram_r32(V33_SYS) == 0u && !pd1_hi(), "OCD: fault %u sys %u PD1 %d", ram_r32(O_FAULT), ram_r32(V33_SYS), pd1_hi());
        CHECK((sim_bq_reg(0) & 0x01u) != 0u, "OCD bit cleared: SYS_STAT 0x%02x", sim_bq_reg(0));
        CHECK(sim_bq_ship_n == 0u, "OCD shipped %u times", sim_bq_ship_n);
        break;
    case 6:
        CHECK(ram_r32(V43_CCEN) == 0u && (sim_bq_reg(5) & 0x40u) == 0u, "CC_EN off: cc_en %u sc2 0x%02x", ram_r32(V43_CCEN), sim_bq_reg(5));
        CHECK(ram_r32(O_FAULT) == 0u && ram_r32(V33_SYS) == 1u && pd1_hi(), "no CC_EN: fault %u sys %u PD1 %d", ram_r32(O_FAULT), ram_r32(V33_SYS), pd1_hi());
        CHECK((sim_bq_reg(5) & 0x02u) != 0u, "DSG 0x%02x", sim_bq_reg(5));
        break;
    }
    printf("  v43 var %d: cc_en %u cc_fault %u ready %u cap %d sys %u sc2 0x%02x stat 0x%02x fault %u\n",
           P43.var, ram_r32(V43_CCEN), ram_r32(V43_FAULT), sim_cc_ready_n, (int32_t)ram_r32(V43_CAP),
           ram_r32(V33_SYS), sim_bq_reg(5), sim_bq_reg(0), ram_r32(O_FAULT));
}

#define V45_MASK 0x904u
#define V45_CELL 0x908u
static struct { int var, ph, saw; uint64_t t0; } P45;
static void s_v45(int a)
{
    memset(&P45, 0, sizeof P45); P45.var = a;
    v33_keep_prod = 1;
    S.no_attach = 1; S.ports = 0;
    if (a != 0) { SP.u1_en = 1; SP.vsol_mv = 12000; }
}
static void t_v45(void)
{
    uint64_t t = T();
    if (ram_r32(0) != MAGIC) return;
    if (P45.ph == 0) { P45.ph = 1; P45.t0 = t; }
    if (P45.ph == 1 && t >= P45.t0 + 80u) { sim_btn_set(1); P45.ph = 2; P45.t0 = t; }
    if (P45.ph == 2 && t >= P45.t0 + 160u) { sim_btn_set(0); P45.ph = 3; P45.t0 = t; }
    if (P45.var != 0 && ram_r32(V33_SYS) == 1u) {
        sim_bq_cell_mv(0, 4050); sim_bq_cell_mv(1, 3900); sim_bq_cell_mv(2, 3900); sim_bq_cell_mv(4, 3900);
    }
    if (sim_bq_reg(1) == 0x01u) P45.saw = 1;
    if (P45.var == 2 && P45.ph == 3 && ram_r32(V33_SYS) == 1u && P45.saw && t >= P45.t0 + 400u) {
        sim_bq_ovrd_stick(); P45.ph = 4;
    }
}
static void e_v45(void)
{
    CHECK(ram_r32(4) == 71u, "version %u", ram_r32(4));
    CHECK(ram_r32(V43_CCEN) == 0u, "CC_EN %u", ram_r32(V43_CCEN));
    switch (P45.var) {
    case 0:
        CHECK(ram_r32(O_FAULT) == 0u && ram_r32(V33_SYS) == 1u, "low V: fault %u sys %u", ram_r32(O_FAULT), ram_r32(V33_SYS));
        CHECK(sim_bq_reg(1) == 0u && ram_r32(V45_MASK) == 0u && !P45.saw, "no bal at ~3.7 V: hw 0x%02x ram %u saw %d", sim_bq_reg(1), ram_r32(V45_MASK), P45.saw);
        break;
    case 1:
        CHECK(ram_r32(O_FAULT) == 0u && ram_r32(V33_SYS) == 1u, "bal on: fault %u sys %u", ram_r32(O_FAULT), ram_r32(V33_SYS));
        CHECK(P45.saw && ram_r32(0x90Cu) == 150u, "saw CB1 (duty may be off at t=end) saw %d dv %d hw 0x%02x",
              P45.saw, (int)ram_r32(0x90Cu), sim_bq_reg(1));
        CHECK(strstr(sim_uart_tx_buf(), "\"bal_cell\":1") != 0, "JSON bal_cell");
        break;
    case 2:
        CHECK(P45.saw, "balanced before fault");
        CHECK(ram_r32(O_FAULT) != 0u && ram_r32(V33_SYS) == 0u, "fault %u sys %u", ram_r32(O_FAULT), ram_r32(V33_SYS));
        CHECK(sim_bq_reg(1) == 0u && ram_r32(V45_MASK) == 0u && ram_r32(V45_CELL) == 0u,
              "cleared: hw 0x%02x ram %u cell %u", sim_bq_reg(1), ram_r32(V45_MASK), ram_r32(V45_CELL));
        break;
    }
    printf("  v45 var %d: CELLBAL 0x%02x ram %u cell %u sc2 0x%02x fault %u sys %u saw %d\n",
           P45.var, sim_bq_reg(1), ram_r32(V45_MASK), ram_r32(V45_CELL), sim_bq_reg(5), ram_r32(O_FAULT), ram_r32(V33_SYS), P45.saw);
}

/* v46: C159 warm + AFE leftover CHG_ON (OTA while charging). Must keep SYS_EN, not F_CHG_ON. */
static void s_v46(int a)
{
    (void)a;
    v33_keep_prod = 1;
    S.no_attach = 1; S.ports = 0;
    SP.c159 = 1;
    SP.bq_sc2_init = 0x03;
}

/* v51: ON + charging J1, then unplug. CE block clears requested; leftover AFE CHG_ON must not F_CHG_ON / drop SYS_EN. */
static struct { int ph; uint64_t t0; int saw_chg; int saw_stop; } P51;
static void s_v51(int a)
{
    (void)a;
    memset(&P51, 0, sizeof P51);
    v33_keep_prod = 1;
    S.no_attach = 1; S.ports = 0;
    SP.u1_en = 1;
    SP.vusb_mv = 20000;
    SP.ch224_low = 1;
    sim_ch224_spr_20v(1500u);
}
static void t_v51(void)
{
    uint64_t t = T();
    if (ram_r32(0) != MAGIC) return;
    if (P51.ph == 0) { P51.ph = 1; P51.t0 = t; }
    if (P51.ph == 1 && t >= P51.t0 + 80u) { sim_btn_set(1); P51.ph = 2; P51.t0 = t; }
    if (P51.ph == 2 && t >= P51.t0 + 160u) { sim_btn_set(0); P51.ph = 3; P51.t0 = t; }
    if (P51.ph == 3 && ram_r32(V33_SYS) == 1u && ram_r32(V26_CHG_ON_REQ) == 1u && (sim_bq_reg(5) & 0x03u) == 0x03u) {
        P51.saw_chg = 1;
        SP.vusb_mv = 0;
        SP.ch224_low = 0;
        sim_u1_set(0x22, 0x00);   /* PG_STAT = 0: brick gone */
        P51.ph = 4;
        P51.t0 = t;
    }
    if (P51.ph == 4 && ram_r32(V26_CHG_ON_REQ) == 0u) {
        P51.saw_stop = 1;
        sim_bq_set(5, 0x03);      /* AFE still CHG+DSG after CE block wrote 0x02 */
        P51.ph = 5;
        P51.t0 = t;
    }
    if (P51.ph == 5) sim_bq_set(5, 0x03);   /* leftover for a few 100 ms polls */
    if (P51.ph == 5 && t >= P51.t0 + 350u) P51.ph = 6;
}
static void e_v51(void)
{
    CHECK(ram_r32(4) == 71u, "version %u", ram_r32(4));
    CHECK(P51.saw_chg, "never reached CHG_ON before unplug");
    CHECK(P51.saw_stop, "CE block never cleared requested");
    CHECK(ram_r32(O_FAULT) == 0u && ram_r32(V33_SYS) == 1u && pd1_hi(),
          "J1 unplug leftover CHG: fault %u sys %u PD1 %d sc2 0x%02x", ram_r32(O_FAULT), ram_r32(V33_SYS), pd1_hi(), sim_bq_reg(5));
    CHECK((sim_bq_reg(5) & 0x03u) == 0x02u && ram_r32(V26_CHG_ON_REQ) == 0u,
          "leftover not dropped: sc2 0x%02x req %u", sim_bq_reg(5), ram_r32(V26_CHG_ON_REQ));
    printf("  v51 J1 unplug leftover CHG: fault %u sys %u sc2 0x%02x req %u PD1 %d\n",
           ram_r32(O_FAULT), ram_r32(V33_SYS), sim_bq_reg(5), ram_r32(V26_CHG_ON_REQ), pd1_hi());
}
static void t_v46(void) { (void)T(); }
static void e_v46(void)
{
    CHECK(ram_r32(4) == 71u, "version %u", ram_r32(4));
    CHECK(ram_r32(O_FAULT) == 0u && ram_r32(V33_SYS) == 1u && pd1_hi(),
          "warm leftover CHG_ON: fault %u sys %u PD1 %d sc2 0x%02x", ram_r32(O_FAULT), ram_r32(V33_SYS), pd1_hi(), sim_bq_reg(5));
    CHECK(sim_pd1_saw_out_low == 0u, "PD1 driven low");
    CHECK((sim_bq_reg(5) & 0x02u) != 0u, "DSG dropped: sc2 0x%02x", sim_bq_reg(5));
    CHECK((sim_bq_reg(5) & 0x01u) == 0u || ram_r32(V26_CHG_ON_REQ) == 1u, "CHG_ON without request: sc2 0x%02x req %u", sim_bq_reg(5), ram_r32(V26_CHG_ON_REQ));
    printf("  v46 warm CHG leftover: fault %u sys %u sc2 0x%02x PD1 %d\n", ram_r32(O_FAULT), ram_r32(V33_SYS), sim_bq_reg(5), pd1_hi());
}

static const scen_t SC[] = {
    {"contract9_j3_cc1", s_plain, t_plain, e_c9, SEC(4), 0},
    {"contract9_j3_cc2", s_cc2, t_plain, e_c9, SEC(4), 0},
    {"contract9_j2", s_j2, t_plain, e_c9, SEC(4), 0},
    {"contract9_both_ports_armed", s_both, t_plain, e_c9, SEC(4), 0},
    {"contract9_isr_cost_60us", s_isr, t_plain, e_c9, SEC(4), 0},
    {"contract9_rx_paysz_with_crc", s_paysz, t_plain, e_c9, SEC(4), 0},
    {"contract9_gain_bench_9v14", s_gain, t_plain, e_c9, SEC(4), 0},
    {"contract9_gain_minus3pct", s_gain, t_plain, e_c9, SEC(4), 1},
    {"contract9_slow_sink", s_slowsink, t_plain, e_c9, SEC(4), 0},
    {"contract9_sink_pd2", s_rev2, t_plain, e_rev2, SEC(4), 0},
    {"contract5_request_pos1", s_c5, t_plain, e_c5, SEC(4), 0},
    {"max_mv_5000_one_pdo", s_max5, t_plain, e_max5, SEC(4), 0},
    {"reject_pos3", s_badrdo, t_plain, e_badrdo, SEC(3), 0},
    {"reject_current_3a5", s_badrdo, t_plain, e_badrdo, SEC(3), 1},
    {"reject_pos0", s_badrdo, t_plain, e_badrdo, SEC(3), 2},
    {"reject_pos7", s_badrdo, t_plain, e_badrdo, SEC(3), 3},
    {"reject_5v_3a01", s_badrdo, t_plain, e_badrdo, SEC(3), 4},
    {"non_pd_sink_ncaps", s_nopd, t_plain, e_nopd, SEC(12), 0},
    {"drop_goodcrc_caps_x3", s_drop, t_plain, e_drop, SEC(5), 0},
    {"drop_goodcrc_accept_x1", s_drop, t_plain, e_drop, SEC(5), 1},
    {"drop_goodcrc_accept_x3_softreset", s_drop, t_plain, e_drop, SEC(6), 2},
    {"drop_goodcrc_psrdy_x3_hardreset", s_drop, t_plain, e_drop, SEC(9), 3},
    {"drop_goodcrc_psrdy_x2", s_drop, t_plain, e_drop, SEC(5), 4},
    {"sink_soft_reset_in_ready", s_act, t_act, e_sr, SEC(5), 1},
    {"sink_hard_reset_in_ready", s_act, t_act, e_hr, SEC(8), 2},
    {"not_supported_get_src_cap_ext", s_act, t_act, e_ns, SEC(5), 3},
    {"not_supported_get_status", s_act, t_act, e_ns, SEC(5), 4},
    {"not_supported_alert", s_act, t_act, e_ns, SEC(5), 7},
    {"not_supported_extended_chunk", s_act, t_act, e_ns, SEC(5), 8},
    {"not_supported_get_sink_cap", s_act, t_act, e_ns, SEC(5), 16},
    {"pd2_get_status_rejected", s_rev2_act, t_act, e_rev2_ns, SEC(5), 4},
    {"refuse_dr_swap", s_act, t_act, e_drswap, SEC(5), 9},
    {"refuse_pr_swap", s_act, t_act, e_drswap, SEC(5), 10},
    {"refuse_vconn_swap", s_act, t_act, e_drswap, SEC(5), 11},
    {"unexpected_accept_in_ready", s_act, t_act, e_unexp, SEC(6), 12},
    {"unsolicited_request_in_ready", s_act, t_act, e_unexp, SEC(6), 15},
    {"get_source_cap_renegotiate_9v", s_act, t_act, e_gsc, SEC(5), 5},
    {"renegotiate_9v_to_5v", s_act, t_act, e_9to5, SEC(5), 6},
    {"overload_4a_tps_limit", s_ocp, t_act, e_ocp, SEC(14), 13},
    {"overload_5a1_tcpp02_ocp", s_ocp, t_act, e_ocp, SEC(14), 14},
    {"hard_reset_flood_hr_max", s_hrflood, t_hrflood, e_hrflood, SEC(25), 0},
    {"pd_enable_0_no_pd_traffic", s_pdoff, t_plain, e_pdoff, SEC(4), 0},
    {"v13_main_stall_350ms_in_pdtrans", s_stall, t_plain, e_stall, SEC(9), 350000},
    {"v13_main_stall_600ms_in_pdtrans", s_stall, t_plain, e_stall, SEC(9), 600000},
    {"v13_adc_no_overrun_isr25", s_adcchk, t_plain, e_adcchk, SEC(4), 0},
    {"v13_adc_no_overrun_isr60", s_adcchk, t_plain, e_adcchk, SEC(4), 1},
    /* v14 */
    {"v14_contract15_j3", s_chv, t_plain, e_chv, SEC(4), 15000},
    {"v14_contract20_j3", s_chv, t_plain, e_chv, SEC(4), 20000},
    {"v14_contract20_j2", s_chv, t_plain, e_chv, SEC(4), 120000},
    {"v14_contract15_j2", s_chv, t_plain, e_chv, SEC(4), 115000},
    {"v14_contract20_isr_cost_60us", s_chv, t_plain, e_chv, SEC(4), 220000},
    {"v14_contract20_gain_minus3pct", s_chv, t_plain, e_chv, SEC(4), 320000},
    {"v14_contract20_slow_sink", s_chv, t_plain, e_chv, SEC(4), 420000},
    {"v14_contract20_sink_pd2", s_chv, t_plain, e_chv, SEC(4), 520000},
    {"v14_contract20_both_ports_armed", s_chv, t_plain, e_chv, SEC(4), 620000},
    {"v14_max_mv_default_sink20", s_mxv, t_plain, e_mxv, SEC(4), 0},
    {"v14_max_mv_invalid_12000", s_mxv, t_plain, e_mxv, SEC(4), 12000},
    {"v14_max_mv_invalid_25000", s_mxv, t_plain, e_mxv, SEC(4), 25000},
    {"v14_max_mv_invalid_ffffffff", s_mxv, t_plain, e_mxv, SEC(4), -1},
    {"v14_reject_pos3_at_max9000", s_rejhv, t_plain, e_badrdo, SEC(3), 0},
    {"v14_reject_pos4_at_max15000", s_rejhv, t_plain, e_badrdo, SEC(3), 1},
    {"v14_max_mv_stepping_9_15_20_9", s_step, t_step, e_step, SEC(14), 0},
    {"v14_reneg_chain_j3", s_reneg, t_reneg, e_reneg, SEC(8), 0},
    {"v14_reneg_chain_j2", s_reneg, t_reneg, e_reneg, SEC(8), 1},
    {"v14_20v_to_5v_load_30ma", s_downlight, t_downlight, e_downlight, SEC(6), 30},
    {"v14_20v_to_5v_load_0ma", s_downlight, t_downlight, e_downlight, SEC(8), 0},
    {"v14_ovp20_below", s_vinj, t_vinj, e_vinj, SEC(5), 20000},
    {"v14_ovp20_above", s_vinj, t_vinj, e_vinj, SEC(8), 20001},
    {"v14_uvp20_above", s_vinj, t_vinj, e_vinj, SEC(5), 20002},
    {"v14_uvp20_below", s_vinj, t_vinj, e_vinj, SEC(8), 20003},
    {"v14_ovp15_below", s_vinj, t_vinj, e_vinj, SEC(5), 15000},
    {"v14_ovp15_above", s_vinj, t_vinj, e_vinj, SEC(8), 15001},
    {"v14_uvp15_above", s_vinj, t_vinj, e_vinj, SEC(5), 15002},
    {"v14_uvp15_below", s_vinj, t_vinj, e_vinj, SEC(8), 15003},
    {"v14_ovp9_above", s_vinj, t_vinj, e_vinj, SEC(8), 9001},
    {"v14_uvp9_below", s_vinj, t_vinj, e_vinj, SEC(8), 9003},
    {"v14_sink_hard_reset_at_20v", s_act20, t_act, e_hr, SEC(8), 2},
    {"v14_sink_hard_reset_at_15v", s_act15, t_act, e_hr, SEC(8), 2},
    {"v14_sink_soft_reset_at_20v", s_act20, t_act, e_sr, SEC(5), 1},
    {"v14_drop_psrdy_x3_hardreset_20v", s_drop20, t_plain, e_drop, SEC(9), 3},
    {"v14_overload_4a5_at_20v", s_act20, t_act, e_ocp, SEC(14), 17},
    /* v15 */
    {"v15_bq_protect_written_readback", s_plain, t_plain, e_bqprot, SEC(4), 0},
    {"v15_bq_protect_readback_fails", s_bqstuck, t_plain, e_bqstuck, SEC(4), 0},
    {"v15_tcpp02_ocp_j3_both_armed_port_fault", s_v15ocp, t_v15, e_v15ocp, SEC(8), 31},
    {"v15_tcpp02_ocp_5a1_j3_both_armed", s_v15ocp, t_v15, e_v15ocp, SEC(8), 14},
    {"v15_reg1_mismatch_no_flag_tc_ack", s_v15ocp, t_v15, e_v15ack, SEC(8), 30},
    /* v16 */
    {"v16_ilim_127", s_v16, t_v16, e_v16, SEC(6), 1},
    {"v16_ilim_200_clamped_127", s_v16, t_v16, e_v16, SEC(6), 2},
    {"v16_mask_03_default", s_v16, t_v16, e_v16, SEC(6), 3},
    {"v16_mask_02_j2_disabled", s_v16, t_v16, e_v16, SEC(6), 4},
    {"v16_mask_02_j3_enabled", s_v16, t_v16, e_v16, SEC(6), 5},
    {"v16_mask_01_j3_disabled", s_v16, t_v16, e_v16, SEC(6), 6},
    {"v16_mask_j2_disabled_scp_trips", s_v16, t_v16, e_v16, SEC(6), 7},
    {"v16_mask_j2_disabled_ovp_trips", s_v16, t_v16, e_v16, SEC(6), 8},
    {"v16_swocp_auto_sustained_trip", s_v16, t_v16, e_v16, SEC(12), 10},
    {"v16_swocp_spike_30ms_no_trip", s_v16, t_v16, e_v16, SEC(6), 11},
    {"v16_swocp_custom_2800_load_2500", s_v16, t_v16, e_v16, SEC(6), 12},
    {"v16_swocp_custom_2800_load_3200_trip", s_v16, t_v16, e_v16, SEC(12), 13},
    {"v16_swocp_spike_120ms_debounce_200_no_trip", s_v16, t_v16, e_v16, SEC(6), 14},
    {"v16_swocp_no_sink_unatt_no_trip", s_v16, t_v16, e_v16, SEC(6), 15},
    {"v16_swocp_trip_then_recover", s_v16, t_v16, e_v16, SEC(12), 16},
    {"v16_swocp_transition_15v_no_trip", s_v16, t_v16, e_v16, SEC(6), 17},
    /* v17 */
    {"v17_j2_default_5v_9v_en1", s_v17, t_v17, e_v17, SEC(6), 1},
    {"v17_j2_boost_15v_20v_and_down", s_v17, t_v17, e_v17, SEC(10), 2},
    {"v17_j3_boost_20v_stays_en1", s_v17, t_v17, e_v17, SEC(6), 3},
    {"v17_j2_swocp_recovery_restores_en1", s_v17, t_v17, e_v17, SEC(10), 4},
    {"v17_brief_detach_escalates_without_latch", s_v17, t_v17, e_v17, SEC(14), 5},
    {"v17_sustained_unplug_resets_consec", s_v17, t_v17, e_v17, SEC(12), 6},
    /* v18 */
    {"v18_marginal_v17_order_10uf_first_attach_ok", s_v18, t_v18, e_v18, SEC(5), 1},
    {"v18_marginal_v17_order_230uf_ocp_loop_retries", s_v18, t_v18, e_v18, SEC(16), 2},
    {"v18_marginal_soft_gate_230uf_ok", s_v18, t_v18, e_v18, SEC(5), 3},
    {"v18_marginal_soft_gate_restart_1s", s_v18, t_v18, e_v18, SEC(9), 4},
    {"v18_marginal_v17_order_restart_1s_ocp", s_v18, t_v18, e_v18, SEC(18), 5},
    {"v18_marginal_soft_gate_reattach_after_swocp", s_v18, t_v18, e_v18, SEC(10), 6},
    {"v18_marginal_v17_order_reattach_after_swocp", s_v18, t_v18, e_v18, SEC(18), 7},
    {"v18_marginal_gate_ref_0a0", s_v18, t_v18, e_v18, SEC(5), 8},
    {"v18_marginal_soft_gate_hard_reset", s_v18, t_v18, e_v18, SEC(8), 10},
    {"v18_marginal_detach_during_ramp_reattach", s_v18, t_v18, e_v18, SEC(8), 11},
    {"v18_j2_ocp_loop_then_j3_attach", s_v18, t_v18, e_v18, SEC(24), 12},
    {"v18_cc_stat_nothing_connected", s_v18, t_v18, e_v18, SEC(4), 13},
    {"v18_cc_stat_40ms_rd_windows_never_attach", s_v18, t_v18, e_v18, SEC(6), 14},
    {"v19_cc_stat_run_closed_on_detach_with_rd_back", s_v18, t_v18, e_v18, SEC(8), 16},
    {"v20_live_max_mv_5_9_15_20_15_9_5", s_v20, t_v20, e_v20, SEC(20), 0},
    {"v20_ilim_start_20v_at_once", s_v20, t_v20, e_v20, SEC(4), 1},
    {"v20_ilim_start_ms_1000_clamped_400", s_v20, t_v20, e_v20, SEC(4), 2},
    {"v20_ilim_start_off", s_v20, t_v20, e_v20, SEC(4), 3},
    {"v20_ilim_start_j3_restore_200ms", s_v20, t_v20, e_v20, SEC(4), 4},
    {"v20_live_max_mv_non_pd_sink_untouched", s_v20, t_v20, e_v20, SEC(14), 5},
    {"v20_ilim_start_not_below_normal_limit", s_v20, t_v20, e_v20, SEC(4), 6},
    {"v20_ilim_start_20v_offered_sink_5v", s_v20, t_v20, e_v20, SEC(4), 7},
    {"v21_live_sweep_j3_tsrctransition_slew_ilim", s_v20, t_v20, e_v20, SEC(20), 8},
    {"v21_trip_mid_ramp_fast_flgn_forensics", s_v20, t_v20, e_v20, SEC(6), 9},
    {"v21_trip_mid_ramp_fast_flgn_off", s_v20, t_v20, e_v20, SEC(6), 10},
    {"v22_live_sweep_j3_en0_fpwm_5_9_15_20_15_9_5_9", s_v22, t_v22, e_v22, SEC(24), 1},
    {"v22_live_sweep_j2_en0_fpwm_5_9_15_20_15_9_5_9", s_v22, t_v22, e_v22, SEC(24), 2},
    {"v22_cold_start_j2_20v", s_v22, t_v22, e_v22, SEC(4), 3},
    {"v22_cold_start_j3_15v", s_v22, t_v22, e_v22, SEC(4), 4},
    {"v22_cold_start_j3_9v", s_v22, t_v22, e_v22, SEC(4), 5},
    {"v22_cold_start_j2_9v", s_v22, t_v22, e_v22, SEC(4), 6},
    {"v22_sw_ocp_backoff_100_1000_3000_5000_never_latches", s_v22, t_v22, e_v22, SEC(34), 10},
    {"v22_tcpp02_ocp_backoff_100_1000_3000_5000_never_latches", s_v22, t_v22, e_v22, SEC(34), 11},
    {"v22_mask_bit_set_j2_en1_at_every_voltage", s_v22, t_v22, e_v22, SEC(4), 7},
    {"v22_fpwm_off_toggle_mode_a0", s_v22, t_v22, e_v22, SEC(4), 8},
    {"v22_fpwm_20v_to_5v_no_load", s_v22, t_v22, e_v22, SEC(8), 20},
    {"v22_pfm_20v_to_5v_no_load", s_v22, t_v22, e_v22, SEC(8), 21},
    {"v22_tps_scp_still_latches", s_v22, t_v22, e_v22, SEC(14), 12},
    {"v22_tps_ovp_still_latches", s_v22, t_v22, e_v22, SEC(14), 13},
    {"v22_vbus_high_still_latches", s_v22, t_v22, e_v22, SEC(14), 14},
    {"v18_cc_stat_steady_rd", s_v18, t_v18, e_v18, SEC(4), 15},
    {"v18_physical_soft_gate_10uf", s_v18, t_v18, e_v18, SEC(5), 20},
    {"v18_physical_soft_gate_57uf", s_v18, t_v18, e_v18, SEC(5), 21},
    {"v18_physical_soft_gate_230uf", s_v18, t_v18, e_v18, SEC(5), 22},
    {"v18_physical_soft_gate_1010uf", s_v18, t_v18, e_v18, SEC(5), 23},
    {"v23_temp_nominal_25c_30c_bq_die_25c", s_temp, t_temp, e_temp, SEC(2), 0},
    {"v23_temp_ntc_minus20_60_125c", s_temp, t_temp, e_temp, SEC(2), 1},
    {"v23_temp_ntc_open_short_ok", s_temp, t_temp, e_temp, SEC(2), 2},
    {"v23_temp_stm32_85c_vdda_3000", s_temp, t_temp, e_temp, SEC(2), 3},
    {"v23_temp_stm32_minus20c_vdda_3600", s_temp, t_temp, e_temp, SEC(2), 4},
    {"v23_temp_bq_die_50c", s_temp, t_temp, e_temp, SEC(2), 5},
    {"v23_temp_bq_thermistor_mode_25c", s_temp, t_temp, e_temp, SEC(2), 6},
    {"v23_temp_bq_thermistor_open", s_temp, t_temp, e_temp, SEC(2), 7},
    {"v23_temp_bq_thermistor_short", s_temp, t_temp, e_temp, SEC(2), 8},
    {"v23_temp_ntc_lut_ends", s_temp, t_temp, e_temp, SEC(2), 9},
    {"v23_peer_j2_detach_at_accept_j3_trans", s_peer, t_peer, e_peer, SEC(3), PEER_ARG(0, 0)},
    {"v23_peer_j2_overload_erecov_at_accept_j3_trans", s_peer, t_peer, e_peer, SEC(3), PEER_ARG(1, 0)},
    {"v23_peer_j2_brief_detach_anker_j3_negotiating", s_peer, t_peer, e_peer, SEC(3), PEER_ARG(3, 300)},
    {"v23_peer_j2_hard_reset_at_accept_j3_trans", s_peer, t_peer, e_peer, SEC(4), PEER_ARG(2, 0)},
    {"v24_derate_j2_75c_5v_readv_peer_j3_20v", s_ot, t_ot, e_ot, SEC(9), 1000},
    {"v24_derate_j3_75c_5v_readv_peer_j2_20v", s_ot, t_ot, e_ot, SEC(9), 1001},
    {"v24_cut_j2_85c_nonblocking_peer_j3_ready_rearm", s_ot, t_ot, e_ot, SEC(13), 2000},
    {"v24_cut_j3_85c_nonblocking_peer_j2_ready_rearm", s_ot, t_ot, e_ot, SEC(13), 2001},
    {"v24_sys_cut_ntc1_85c_both_off", s_ot, t_ot, e_ot, SEC(10), 3000},
    {"v24_sys_cut_bq76920_85c_both_off", s_ot, t_ot, e_ot, SEC(10), 3001},
    {"v24_sys_cut_stm32_90c_both_off", s_ot, t_ot, e_ot, SEC(10), 3002},
    {"v24_sys_cut_all_three_clear_only_when_all_clear", s_ot, t_ot, e_ot, SEC(14), 3003},
    {"v24_debounce_j3_cut_1_samples", s_ot, t_ot, e_ot, SEC(9), 4001},
    {"v24_debounce_j3_cut_2_samples", s_ot, t_ot, e_ot, SEC(9), 4002},
    {"v24_debounce_j3_cut_3_samples", s_ot, t_ot, e_ot, SEC(9), 4003},
    {"v24_debounce_j3_cut_4_samples", s_ot, t_ot, e_ot, SEC(9), 4004},
    {"v24_debounce_j3_cut_5_samples", s_ot, t_ot, e_ot, SEC(9), 4005},
    {"v24_debounce_j2_derate_1_samples", s_ot, t_ot, e_ot, SEC(9), 4011},
    {"v24_debounce_j2_derate_2_samples", s_ot, t_ot, e_ot, SEC(9), 4012},
    {"v24_debounce_j2_derate_3_samples", s_ot, t_ot, e_ot, SEC(9), 4013},
    {"v24_debounce_j2_derate_4_samples", s_ot, t_ot, e_ot, SEC(9), 4014},
    {"v24_debounce_j2_derate_5_samples", s_ot, t_ot, e_ot, SEC(9), 4015},
    {"v24_debounce_stm32_sys_1_samples", s_ot, t_ot, e_ot, SEC(9), 4021},
    {"v24_debounce_stm32_sys_2_samples", s_ot, t_ot, e_ot, SEC(9), 4022},
    {"v24_debounce_stm32_sys_3_samples", s_ot, t_ot, e_ot, SEC(9), 4023},
    {"v24_debounce_stm32_sys_4_samples", s_ot, t_ot, e_ot, SEC(9), 4024},
    {"v24_debounce_stm32_sys_5_samples", s_ot, t_ot, e_ot, SEC(9), 4025},
    {"v24_debounce_interrupted_runs_of_4", s_ot, t_ot, e_ot, SEC(9), 4034},
    {"v24_sensor_mode0_j2_ntc_open", s_ot, t_ot, e_ot, SEC(9), 5000},
    {"v24_sensor_mode0_j2_ntc_short", s_ot, t_ot, e_ot, SEC(9), 5001},
    {"v24_sensor_mode0_j3_ntc_open", s_ot, t_ot, e_ot, SEC(9), 5010},
    {"v24_sensor_mode0_j3_ntc_short", s_ot, t_ot, e_ot, SEC(9), 5011},
    {"v24_sensor_mode1_j2_ntc_open", s_ot, t_ot, e_ot, SEC(9), 5100},
    {"v24_sensor_mode1_j2_ntc_short", s_ot, t_ot, e_ot, SEC(9), 5101},
    {"v24_sensor_mode1_j3_ntc_open", s_ot, t_ot, e_ot, SEC(9), 5110},
    {"v24_sensor_mode1_j3_ntc_short", s_ot, t_ot, e_ot, SEC(9), 5111},
    {"v24_sensor_mode2_j2_ntc_open", s_ot, t_ot, e_ot, SEC(9), 5200},
    {"v24_sensor_mode2_j2_ntc_short", s_ot, t_ot, e_ot, SEC(9), 5201},
    {"v24_sensor_mode2_j3_ntc_open", s_ot, t_ot, e_ot, SEC(9), 5210},
    {"v24_sensor_mode2_j3_ntc_short", s_ot, t_ot, e_ot, SEC(9), 5211},
    {"v24_no_false_trip_from_invalid_sentinels", s_ot, t_ot, e_ot, SEC(13), 6000},
    {"v24_live_ram_derate_threshold_below_ambient", s_ot, t_ot, e_ot, SEC(13), 7000},
    {"v24_live_ram_port_cut_threshold_below_ambient", s_ot, t_ot, e_ot, SEC(13), 7001},
    {"v24_live_ram_mcu_cut_threshold_below_ambient", s_ot, t_ot, e_ot, SEC(12), 7002},
    {"v24_live_ram_board_cut_threshold_below_ambient", s_ot, t_ot, e_ot, SEC(12), 7003},
    {"v24_live_ram_bq_cut_threshold_below_ambient", s_ot, t_ot, e_ot, SEC(12), 7004},
    {"v24_ot_en_0_bypass_and_clears", s_ot, t_ot, e_ot, SEC(13), 7005},
    {"v24_live_ot_debounce_n_2_and_0", s_ot, t_ot, e_ot, SEC(10), 7006},
    {"v24_attach_while_derated_5v_only", s_ot, t_ot, e_ot, SEC(10), 8000},
    {"v24_state_for_decoder_j2_derated_j3_cut", s_ot, t_ot, e_ot, SEC(8), 9000},
    {"v26_chg_config_ce_low_healthy", s_chg, t_chg, e_chg, SEC(6), 1},
    {"v26_chg_ts_cold_ce_high", s_chg, t_chg, e_chg, SEC(6), 2},
    {"v26_chg_watchdog_reset_rewritten", s_chg, t_chg, e_chg, SEC(10), 3},
    {"v26_chg_power_loss_nack_ce_high_then_reconfig", s_chg, t_chg, e_chg, SEC(12), 4},
    {"v26_chg_ntc1_hot_pc0_low_then_high", s_chg, t_chg, e_chg, SEC(8), 5},
    {"v26_chg_bq_fault_ce_high", s_chg, t_chg, e_chg, SEC(6), 6},
    {"v26_chg_mppt_on_never_written", s_chg, t_chg, e_chg, SEC(6), 7},
    {"v26_chg_pg_low_pc0_low_then_high", s_chg, t_chg, e_chg, SEC(8), 8},
    {"v26_chg_fault_status_pc0_low_then_high", s_chg, t_chg, e_chg, SEC(8), 9},
    {"v26_chg_chgon_afe_clears_pc0_low_then_02_restart", s_chg, t_chg, e_chg, SEC(8), 10},
    {"v26_chg_chgon_ov_latched_no_reenable", s_chg, t_chg, e_chg, SEC(8), 11},
    {"v26_chg_chgon_leftover_drops_chg_keeps_dsg", s_chg, t_chg, e_chg, SEC(6), 12},
    {"v26_chg_chgon_overcurrent_16a_1s_latched", s_chg, t_chg, e_chg, SEC(8), 13},
    {"v26_chg_chgon_15_998a_never_trips", s_chg, t_chg, e_chg, SEC(8), 14},
    {"v26_chg_chgon_cmd0_while_charging_pc0_low_first", s_chg, t_chg, e_chg, SEC(6), 15},
    {"v26_chg_chgon_boot_with_chg_on_left_set", s_chg, t_chg, e_chg, SEC(6), 16},
    {"v28_pchg_pack_decays_fast_dsg_before_pchg_off", s_pchg, t_pchg, e_pchg, SEC(5), 1},
    {"v28_pchg_pack_never_up_fault_within_1000ms", s_pchg, t_pchg, e_pchg, SEC(6), 2},
    {"v28_pchg_dsg_write_fails_pchg_off", s_pchg, t_pchg, e_pchg, SEC(8), 3},
    {"v28_pchg_dsg_on_not_read_back_pchg_off", s_pchg, t_pchg, e_pchg, SEC(6), 4},
    {"v28_pchg_cmd2_pulse_600ms_unchanged", s_pchg, t_pchg, e_pchg, SEC(4), 5},
    {"v28_pchg_pack_up_late_extra_400ms_dsg", s_pchg, t_pchg, e_pchg, SEC(5), 6},
    {"v28_pchg_cmd0_during_pulse_pchg_off", s_pchg, t_pchg, e_pchg, SEC(4), 7},
    {"v28_pchg_i2c_lost_during_pulse_pchg_off", s_pchg, t_pchg, e_pchg, SEC(5), 8},
    {"v29_cmd8_stuck_ovrd_alert_ship_afe_boot_recovery", s_afe, t_afe, e_afe, SEC(5), 1},
    {"v29_cmd8_plain_ovrd_alert_cleared_without_ship", s_afe, t_afe, e_afe, SEC(5), 2},
    {"v29_cmd8_stuck_ovrd_alert_while_dsg_on", s_afe, t_afe, e_afe, SEC(6), 3},
    {"v29_cmd8_clean_sys_stat_no_ship", s_afe, t_afe, e_afe, SEC(5), 4},
    {"v30_default_j5_boot", s_in, t_in, e_in, SEC(2), 1},
    {"v30_switch_j5_to_j1_bbm_stops_charge", s_in, t_in, e_in, SEC(6), 2},
    {"v30_both_inputs_off_stops_charge", s_in, t_in, e_in, SEC(6), 3},
    {"v30_invalid_sel_ignored", s_in, t_in, e_in, SEC(3), 4},
    {"v30_ch224_pg_and_raw_input_mv", s_in, t_in, e_in, SEC(2), 5},
    {"v30_switch_j1_back_to_j5_bbm", s_in, t_in, e_in, SEC(7), 6},
    {"v31_boot_defaults_j5_mppt_off_ichg_1000", s_mppt, t_mppt, e_mppt, SEC(4), 1},
    {"v31_ichg_400", s_mppt, t_mppt, e_mppt, SEC(5), 2},
    {"v31_ichg_1000", s_mppt, t_mppt, e_mppt, SEC(5), 3},
    {"v31_ichg_3000", s_mppt, t_mppt, e_mppt, SEC(5), 4},
    {"v31_ichg_5000", s_mppt, t_mppt, e_mppt, SEC(5), 5},
    {"v31_ichg_clamp_below_400", s_mppt, t_mppt, e_mppt, SEC(5), 6},
    {"v31_ichg_clamp_above_5000", s_mppt, t_mppt, e_mppt, SEC(5), 7},
    {"v31_ichg_zero_is_1000", s_mppt, t_mppt, e_mppt, SEC(5), 8},
    {"v31_mppt_on_then_off", s_mppt, t_mppt, e_mppt, SEC(6), 9},
    {"v31_mppt_reg2b_change_keeps_cfg_ok", s_mppt, t_mppt, e_mppt, SEC(6), 10},
    {"v31_mppt_off_when_switch_to_j1", s_mppt, t_mppt, e_mppt, SEC(7), 11},
    {"v31_mppt_never_on_j1", s_mppt, t_mppt, e_mppt, SEC(7), 12},
    {"v31_mppt_en_above_1_ignored", s_mppt, t_mppt, e_mppt, SEC(5), 13},
    {"v32_boot_defaults_vac_dpm_4200", s_dpm, t_dpm, e_dpm, SEC(4), 1},
    {"v32_vac_dpm_12000", s_dpm, t_dpm, e_dpm, SEC(5), 2},
    {"v32_vac_dpm_15000", s_dpm, t_dpm, e_dpm, SEC(5), 3},
    {"v32_vac_dpm_zero_is_4200", s_dpm, t_dpm, e_dpm, SEC(5), 4},
    {"v32_vac_dpm_clamp_below_4200", s_dpm, t_dpm, e_dpm, SEC(5), 5},
    {"v32_vac_dpm_clamp_above_30000", s_dpm, t_dpm, e_dpm, SEC(5), 6},
    {"v32_vac_dpm_floor_20mv", s_dpm, t_dpm, e_dpm, SEC(5), 7},
    {"v32_vac_dpm_write_while_mppt_on", s_dpm, t_dpm, e_dpm, SEC(7), 8},
    {"v33_boot_stays_off", s_v33, t_v33, e_v33, SEC(2), 1},
    {"v33_button_start_dsg_then_sys", s_v33, t_v33, e_v33, SEC(4), 2},
    {"v33_button_short_on_event", s_v33, t_v33, e_v33, SEC(5), 3},
    {"v33_button_long_force_off", s_v33, t_v33, e_v33, SEC(8), 4},
    {"v33_vbus_live_local_ps_off", s_v33, t_v33, e_v33, SEC(3), 5},
    {"v33_auto_j5_then_j1", s_v33, t_v33, e_v33, SEC(5), 6},
    {"v33_uv_then_auto_charge", s_v33, t_v33, e_v33, SEC(8), 7},
    {"v33_loopback_j2_j1", s_v33, t_v33, e_v33, SEC(8), 8},
    {"v33_uart_json_ping", s_v33, t_v33, e_v33, SEC(3), 9},
    {"v33_uart_fan_ports_poweroff", s_v33, t_v33, e_v33, SEC(6), 10},
    {"v35_pd_30w_ichg_2000", s_v35, t_v35, e_v35, SEC(6), 1},
    {"v35_pd_65w_ichg_4400", s_v35, t_v35, e_v35, SEC(6), 2},
    {"v35_pd_100w_ichg_5000", s_v35, t_v35, e_v35, SEC(6), 3},
    {"v52_nonpd_12v_after_wait", s_v35, t_v35, e_v35, SEC(6), 4},
    {"v52_pd_yank_replug_restores", s_v35, t_v35, e_v35, SEC(8), 5},
    {"v52_j1_hold_until_pg", s_v35, t_v35, e_v35, SEC(6), 6},
    {"v35_j5_solar_ichg_5000", s_v35, t_v35, e_v35, SEC(4), 7},
    {"v52_pd_15v_beats_20v_15a", s_v35, t_v35, e_v35, SEC(6), 8},
    {"v53_pd_20v_sag_keeps_dpm", s_v35, t_v35, e_v35, SEC(8), 9},
    {"v53_pd_80ms_blip_keeps_pdo", s_v35, t_v35, e_v35, SEC(8), 10},
    {"v38_boot_xready_ovrd_then_button", s_v38, t_v38, e_v38, SEC(8), 1},
    {"v38_boot_stuck_ovrd_ship_then_button", s_v38, t_v38, e_v38, SEC(8), 2},
    {"v38_boot_ocd_blocks_start", s_v38, t_v38, e_v38, SEC(5), 3},
    {"v38_idle_ovrd_then_button", s_v38, t_v38, e_v38, SEC(8), 4},
    {"v38_idle_stuck_ovrd_ship_then_button", s_v38, t_v38, e_v38, SEC(10), 5},
    {"v38_on_ovrd_faults_without_ship", s_v38, t_v38, e_v38, SEC(8), 6},
    {"v42_c159_warm_sys_en", s_v42, t_v42, e_v42, SEC(2), 0},
    {"v43_c159_cc_no_fault", s_v43, t_v43, e_v43, SEC(3), 0},
    {"v43_cc_ready_100_charge", s_v43, t_v43, e_v43, SEC(32), 1},
    {"v43_pd9_stick_kills_cc", s_v43, t_v43, e_v43, SEC(6), 2},
    {"v43_w1c_ignored_kills_cc", s_v43, t_v43, e_v43, SEC(6), 3},
    {"v43_on_ovrd_with_cc_en_faults", s_v43, t_v43, e_v43, SEC(6), 4},
    {"v43_ocd_with_cc_en_faults", s_v43, t_v43, e_v43, SEC(6), 5},
    {"v43_dsg_drop_from_cc_ovrd_restores", s_v43, t_v43, e_v43, SEC(6), 6},
    {"v45_no_bal_at_3700", s_v45, t_v45, e_v45, SEC(4), 0},
    {"v45_bal_cell1_while_charging", s_v45, t_v45, e_v45, SEC(10), 1},
    {"v45_fault_clears_cellbal", s_v45, t_v45, e_v45, SEC(10), 2},
    {"v46_warm_leftover_chgon_keeps_sys_en", s_v46, t_v46, e_v46, SEC(3), 0},
    {"v51_j1_unplug_leftover_chgon_keeps_sys_en", s_v51, t_v51, e_v51, SEC(12), 0},
};
#define NSC ((int)(sizeof SC / sizeof SC[0]))
static const scen_t DF[] = {
    {"diff_j3", s_diff, t_diff, e_diff, SEC(5), 0},
    {"diff_j2", s_diff, t_diff, e_diff, SEC(5), 1},
    {"diff_both_detach_reattach", s_diff, t_diff, e_diff, SEC(7), 2},
    {"diff_overload", s_diff, t_diff, e_diff, SEC(10), 3},
    {"diff_no_sink", s_diff, t_diff, e_diff, SEC(4), 4},
    {"diff_cc2", s_diff, t_diff, e_diff, SEC(5), 5},
};
#define NDF ((int)(sizeof DF / sizeof DF[0]))

static void defaults(void)
{
    sim_ref_lenient = 0; sim_inject_hv_limit = 0.0; memset(&SP, 0, sizeof SP); memset(&S, 0, sizeof S); t_c9 = 0; hr_sent = 0; v33_keep_prod = 0;
    SP.tim_cost_us = 25; SP.ucpd_cost_us = 3; SP.gain_err[0] = 0.0; SP.gain_err[1] = 0.0148;
    SP.pchg_slack_ms = 2.0; SP.sink_port = 1; SP.sink_cc = 1; SP.sink_rev = 3; SP.i_def_ma = 500; SP.i_5v_ma = 2000; SP.i_9v_ma = 2500; SP.tcpp_ocp_a = 4.2;
    SP.loop_couple = -1;
    SP.ch224_vwr = -1;
}

/* run one scenario in a child; returns 0 pass */
static int run_child(const scen_t *s, int arg, const char *name, int trace, long *checks)
{
    int pf[2]; if (pipe(pf)) return -1;
    pid_t pid = fork();
    if (pid == 0) {
        close(pf[0]); res_fd = pf[1];
        defaults(); ARG = arg; cur_name = name; s->setup(arg); SP.trace = trace;
        tick_inner = s->tick; sim_tick_cb = tick_gate; sim_end_us = s->end_ms * 1000ull;
        sim_end_cb = s->end;
        static void (*endf)(void); endf = s->end;
        (void)endf;
        sim_reset();
        alarm(600);
        fw_main();
        _exit(4);
    }
    close(pf[1]);
    char buf[128] = {0}; ssize_t n = 0, k;
    while ((k = read(pf[0], buf + n, sizeof buf - 1 - (size_t)n)) > 0) n += k;
    close(pf[0]);
    int st = 0; waitpid(pid, &st, 0);
    long c = 0, f = 0; if (sscanf(buf, "%ld %ld", &c, &f) != 2) { c = 0; f = 1; }
    *checks = c;
    if (!WIFEXITED(st) || WEXITSTATUS(st) != 0 || f) return 1;
    return 0;
}

/* sim_end_cb wrapper: scenario end checks, then the result line */
static void (*scen_end)(void);
static void end_wrap(void)
{
    if (scen_end) scen_end();
    const char *dp = getenv("SIM_DUMP");   /* RAM image (v32: 2192 B, as mdw 0x20000000 548) for the decode_typec12.py test */
    if (dp) {
        FILE *df = fopen(dp, "wb");
        if (df) { for (uint32_t o = 0; o < 2336u; o += 4u) { uint32_t w = ram_r32(o); fwrite(&w, 4, 1, df); } fclose(df); }
    }
    if (sim_fails) {
        fprintf(stderr, "    dump: fault %u stage %u errors 0x%x pack_raw %d pack %d bat5 %d cells %d..%d gpio_in 0x%x tc_stage %u p0 %u p1 %u pf %u/%u last %u/%u sink st %d caps %u hr %u/%u sr %u/%u\n",
            ram_r32(O_FAULT), ram_r32(O_STAGE), ram_r32(0x34), (int)ram_r32(0x9C), (int)ram_r32(0xA0), (int)ram_r32(0x88), (int)ram_r32(0x94), (int)ram_r32(0x98), ram_r32(0x2C),
            ram_r32(0xCC), ram_r32(O_PSTATE(0)), ram_r32(O_PSTATE(1)), ram_r32(O_PFAULT(0)), ram_r32(O_PFAULT(1)), ram_r32(O_EXT2_LAST(0)), ram_r32(O_EXT2_LAST(1)), SK.st, SK.caps_rx, SK.hr_rx, SK.hr_tx, SK.sr_rx, SK.sr_tx);
    }
    if (getenv("SIM_ADCSTAT"))
        fprintf(stderr, "ADCSTAT conversions %ld overruns %ld stops %ld chselr_ignored %ld start_ignored %ld fault %u pack_raw %d\n", adc_stat_conv, adc_stat_ovr,
                adc_stat_stops, adc_stat_chselr_ignored, adc_stat_start_ignored, ram_r32(O_FAULT), (int)ram_r32(0x9C));
    send_result();
}

int main(int argc, char **argv)
{
    setvbuf(stdout, 0, _IONBF, 0);
    const char *mode = argc > 1 ? argv[1] : "all";
    int fuzz_n = 120;
    if (!strncmp(mode, "all_fuzz_", 9)) { fuzz_n = atoi(mode + 9); mode = "all"; }
    long total = 0; int fails = 0, runs = 0;
    if (!strcmp(mode, "diff")) {
        for (int i = 0; i < NDF; i++) {
            scen_t s = DF[i]; scen_end = s.end; s.end = end_wrap;
            long c; int r = run_child(&s, s.arg, s.name, 0, &c);
            runs++; total += c; if (r) { fails++; printf("  FAIL %s\n", s.name); }
        }
        printf("diff runs %d failures %d\n", runs, fails);
        return fails ? 1 : 0;
    }
#ifdef FW11
    fprintf(stderr, "board11 only supports 'diff'\n"); return 2;
#else
    if (!strcmp(mode, "one") && argc > 2) {
        for (int i = 0; i < NSC; i++) if (!strcmp(SC[i].name, argv[2])) {
            scen_t s = SC[i]; scen_end = s.end; s.end = end_wrap;
            long c; int r = run_child(&s, s.arg, s.name, argc > 3, &c);
            printf("%s %s checks %ld\n", r ? "FAIL" : "PASS", s.name, c);
            return r;
        }
        fprintf(stderr, "no such scenario\n"); return 2;
    }
    if (!strcmp(mode, "peer") && argc > 3) {   /* peer KIND D: one cross-port stall scenario (sweep driver) */
        int kind = atoi(argv[2]), d = atoi(argv[3]);
        scen_t s = {"v23_peer", s_peer, t_peer, end_wrap, kind == 2 ? SEC(4) : SEC(3), PEER_ARG(kind, d)}; scen_end = e_peer;
        long c; int r = run_child(&s, s.arg, s.name, argc > 4, &c);
        printf("%s peer %d %d checks %ld\n", r ? "FAIL" : "PASS", kind, d, c);
        return r;
    }
    if (!strcmp(mode, "fuzzone") && argc > 2) {
        int i = atoi(argv[2]);
        scen_t s = {"fuzz", s_fuzz, t_fuzz, end_wrap, SEC(8), i}; scen_end = e_fuzz;
        long c; int r = run_child(&s, i, "fuzz", argc > 3, &c);
        printf("%s fuzz seed %d checks %ld\n", r ? "FAIL" : "PASS", i, c);
        return r;
    }
    if (!strcmp(mode, "all") || !strcmp(mode, "scen")) {
        for (int i = 0; i < NSC; i++) {
            scen_t s = SC[i]; scen_end = s.end; s.end = end_wrap;
            long c; int r = run_child(&s, s.arg, s.name, 0, &c);
            runs++; total += c; if (r) fails++;
            printf("  %s %-38s checks %ld\n", r ? "FAIL" : "ok  ", s.name, c);
        }
        /* detach sweeps */
        int dn = 0, df = 0; long dc = 0;
        for (int k = 0; k <= 1500; k += 25) {
            scen_t s = {"detach_t", s_plain, t_detach, end_wrap, 0, 0}; scen_end = e_detach;
            defaults(); S.detach_ev = 0; S.detach_k = k;
            s.end_ms = 0;
            int pf_k = k; (void)pf_k;
            /* the child inherits S via fork; setup must not reset it */
            s.setup = s_plain;
            uint64_t end = 0; (void)end;
            s.end_ms = 0;
            long c;
            /* end time: detach time + 1.5 s, upper bound attach ~0.8 s + k */
            s.end_ms = 2500u + (uint64_t)k;
            {
                int pf[2]; if (pipe(pf)) return 1;
                pid_t pid = fork();
                if (pid == 0) {
                    close(pf[0]); res_fd = pf[1]; ARG = 0; cur_name = "detach_t";
                    tick_inner = t_detach; sim_tick_cb = tick_gate; sim_end_us = s.end_ms * 1000ull; sim_end_cb = end_wrap; sim_reset(); alarm(600); fw_main(); _exit(4);
                }
                close(pf[1]); char buf[128] = {0}; ssize_t n = 0, kk; while ((kk = read(pf[0], buf + n, sizeof buf - 1 - (size_t)n)) > 0) n += kk; close(pf[0]);
                int st = 0; waitpid(pid, &st, 0); long f = 1; c = 0; if (sscanf(buf, "%ld %ld", &c, &f) != 2) f = 1;
                int r = (!WIFEXITED(st) || WEXITSTATUS(st) != 0 || f);
                dn++; dc += c; if (r) { df++; printf("  FAIL detach after attach + %d ms\n", k); }
            }
        }
        for (int ev = 1; ev <= 2; ev++) for (int k = 0; k <= 60; k += 2) {
            defaults(); S.detach_ev = ev; S.detach_k = k; scen_end = e_detach;
            int pf[2]; if (pipe(pf)) return 1;
            pid_t pid = fork();
            if (pid == 0) {
                close(pf[0]); res_fd = pf[1]; ARG = 0; cur_name = "detach_ev";
                tick_inner = t_detach; sim_tick_cb = tick_gate; sim_end_us = 3500000ull; sim_end_cb = end_wrap; sim_reset(); alarm(600); fw_main(); _exit(4);
            }
            close(pf[1]); char buf[128] = {0}; ssize_t n = 0, kk; while ((kk = read(pf[0], buf + n, sizeof buf - 1 - (size_t)n)) > 0) n += kk; close(pf[0]);
            int st = 0; waitpid(pid, &st, 0); long c = 0, f = 1; if (sscanf(buf, "%ld %ld", &c, &f) != 2) f = 1;
            int r = (!WIFEXITED(st) || WEXITSTATUS(st) != 0 || f);
            dn++; dc += c; if (r) { df++; printf("  FAIL detach %d ms after %s\n", k, ev == 1 ? "Accept" : "first Source_Capabilities"); }
        }
        for (int k = 0; k <= 400; k += 8) {   /* v14: 20 V contract (max_mv 20000, Anker-like sink): detach 0..400 ms after the Accept (ramp, PS_RDY, READY) */
            defaults(); S.detach_ev = 1; S.detach_k = k; S.maxmv = 20000u; SP.sink_max_mv = 20000; SP.sink_port = (k / 8) & 1; scen_end = e_detach;
            int pf[2]; if (pipe(pf)) return 1;
            pid_t pid = fork();
            if (pid == 0) {
                close(pf[0]); res_fd = pf[1]; ARG = 0; cur_name = "detach_20v";
                tick_inner = t_detach; sim_tick_cb = tick_gate; sim_end_us = 3500000ull; sim_end_cb = end_wrap; sim_reset(); alarm(600); fw_main(); _exit(4);
            }
            close(pf[1]); char buf[128] = {0}; ssize_t n = 0, kk; while ((kk = read(pf[0], buf + n, sizeof buf - 1 - (size_t)n)) > 0) n += kk; close(pf[0]);
            int st = 0; waitpid(pid, &st, 0); long c = 0, f = 1; if (sscanf(buf, "%ld %ld", &c, &f) != 2) f = 1;
            int r = (!WIFEXITED(st) || WEXITSTATUS(st) != 0 || f);
            dn++; dc += c; if (r) { df++; printf("  FAIL detach %d ms after the 20 V Accept\n", k); }
        }
        {   /* v23: cross-port peer sweeps (J3 negotiating while J2 is shut down / Hard Reset / overloaded) */
            static const int pk[4][3] = {{0, 60, 4}, {1, 60, 6}, {2, 60, 6}, {3, 400, 20}};
            int pn = 0, pfl = 0; long pc = 0;
            for (int q = 0; q < 4; q++) for (int d = (pk[q][0] == 3 ? 100 : 0); d <= pk[q][1]; d += pk[q][2]) {
                scen_t s = {"v23_peer", s_peer, t_peer, end_wrap, pk[q][0] == 2 ? SEC(4) : SEC(3), PEER_ARG(pk[q][0], d)}; scen_end = e_peer;
                long c; int r = run_child(&s, s.arg, s.name, 0, &c);
                pn++; pc += c; if (r) { pfl++; printf("  FAIL peer kind %d d %d\n", pk[q][0], d); }
            }
            printf("  %s peer sweeps: %d runs (J2 detach / overload / Hard Reset / brief detach while J3 negotiates) checks %ld\n", pfl ? "FAIL" : "ok  ", pn, pc);
            runs += pn; total += pc; fails += pfl;
        }
        printf("  %s detach sweep: %d runs (attach+0..1500 ms, Accept+0..60 ms, caps+0..60 ms, 20 V Accept+0..400 ms) checks %ld\n", df ? "FAIL" : "ok  ", dn, dc);
        runs += dn; total += dc; fails += df;
        printf("board scenarios: runs %d checks %ld failures %d\n", runs, total, fails);
        if (!strcmp(mode, "scen")) return fails ? 1 : 0;
    }
    if (!strcmp(mode, "fuzz") || !strcmp(mode, "all")) {
        int n = (argc > 2 && !strcmp(mode, "fuzz")) ? atoi(argv[2]) : fuzz_n;
        int ff = 0; long fc = 0;
        for (int i = 0; i < n; i++) {
            scen_t s = {"fuzz", s_fuzz, t_fuzz, end_wrap, SEC(8), i}; scen_end = e_fuzz;
            long c; int r = run_child(&s, i, "fuzz", 0, &c);
            fc += c; if (r) { ff++; printf("  FAIL fuzz seed %d\n", i); }
        }
        printf("  %s fuzz: %d runs x 8 s, checks %ld\n", ff ? "FAIL" : "ok  ", n, fc);
        runs += n; total += fc; fails += ff;
    }
    printf("BOARD TOTAL: runs %d checks %ld failures %d\n", runs, total, fails);
    return fails ? 1 : 0;
#endif
}
