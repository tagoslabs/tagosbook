/* Host unit tests for pd.c: codec + full source policy against a simulated sink and a simulated power stage.
 * Build/run:  sh test/run_tests.sh */
#include "../pd.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

static long fails, checks;
static uint32_t T;                              /* ticks of 100 us */
static pd_port_t P;
#define CHECK(c) do { checks++; if (!(c)) { fails++; if (fails < 60) printf("  FAIL %s:%d  %s  (t=%u ticks, state=%u)\n", __FILE__, __LINE__, #c, (unsigned)T, (unsigned)P.state); } } while (0)

/* ---------------- HAL stubs ---------------- */
static uint8_t hal_buf[32], hal_len, hal_pending, hal_hr_req, hal_resp;
static uint32_t hal_cancels, hal_txn, hal_q_t, phy_delay, n_gate_block;
void pd_hal_tx(uint8_t port, const uint8_t *b, uint8_t len) { (void)port; if (len > 30u) abort(); memcpy(hal_buf, b, len); hal_len = len; hal_pending = 1u; hal_txn++; hal_q_t = T; }
void pd_hal_tx_cancel(uint8_t port) { (void)port; hal_pending = 0u; hal_cancels++; }
void pd_hal_hard_reset(uint8_t port) { (void)port; hal_pending = 0u; hal_hr_req = 1u; hal_q_t = T; }
void pd_hal_responsive(uint8_t port, uint8_t on) { (void)port; hal_resp = on; }

/* ---------------- simulated sink ---------------- */
typedef struct {
    int ack, drop_acks, drop_ack_type, request, resp_delay, accept_sr, phy_disc;
    uint32_t rdo; uint8_t rev;
    uint8_t id; int last_rx_id;
    int await, req_pos_pending;
    int n_caps, n_accept, n_reject, n_psrdy, n_notsup, n_sr, n_hr, n_other, n_tx_seen, n_gcrc_sent;
    uint32_t caps_pdo[7]; int caps_n; uint16_t last_hdr; uint8_t last_type;
    uint32_t t_accept_ack, t_psrdy, t_caps;
    int accepted_hv, contract_mv;
    uint8_t ids_seen[64]; int ids_n;
} sink_t;
static sink_t S;
typedef struct { uint32_t at; uint8_t buf[32]; uint8_t len; } sched_t;
static sched_t Q[16]; static int qn;

static uint32_t pw_seen, pw_due, pw_target, hr_seen, hr_due, vbus_mv;
static int pw_ok, pw_delay, hr_delay, n_pwr_req9;
static uint32_t hv_max_seen;

static void sink_sched(uint8_t type, uint8_t ndo, const uint32_t *o, int ext, uint32_t delay)
{
    if (qn >= 16) return;
    uint16_t h = (uint16_t)(((uint32_t)(ndo & 7u) << 12) | ((uint32_t)(S.rev & 3u) << 6) | (type & 0x1Fu) | (ext ? 0x8000u : 0u));
    sched_t *q = &Q[qn++];
    q->at = T + delay; q->buf[0] = (uint8_t)h; q->buf[1] = (uint8_t)(h >> 8);
    for (int i = 0; i < ndo; i++) { uint32_t v = o ? o[i] : 0u; q->buf[2 + 4 * i] = (uint8_t)v; q->buf[3 + 4 * i] = (uint8_t)(v >> 8); q->buf[4 + 4 * i] = (uint8_t)(v >> 16); q->buf[5 + 4 * i] = (uint8_t)(v >> 24); }
    q->len = (uint8_t)(2 + 4 * ndo);
}
static void sink_raw(uint16_t h, const uint32_t *o, uint32_t delay)
{
    sink_sched(PD_HDR_TYPE(h), PD_HDR_NDO(h), o, PD_HDR_EXT(h), delay);
    if (qn) { Q[qn - 1].buf[0] = (uint8_t)h; Q[qn - 1].buf[1] = (uint8_t)(h >> 8); }
}
static void sink_reset_ids(void) { S.id = 0u; S.last_rx_id = -1; }

static void sink_rx(const uint8_t *b, uint8_t len)
{
    uint16_t h = (uint16_t)(b[0] | (b[1] << 8));
    uint8_t t = PD_HDR_TYPE(h), ndo = PD_HDR_NDO(h), id = PD_HDR_ID(h);
    S.n_tx_seen++;
    CHECK(PD_HDR_PROLE(h) == 1u && PD_HDR_DROLE(h) == 1u && PD_HDR_EXT(h) == 0u);
    CHECK(len == 2u + 4u * ndo);
    int is_sr = (ndo == 0u && t == PD_C_SOFT_RESET);
    if (is_sr) S.last_rx_id = -1;
    int dup = ((int)id == S.last_rx_id);
    int ack = S.ack;
    if (ack && S.drop_acks > 0 && (S.drop_ack_type == 0 || S.drop_ack_type == (ndo ? 100 + t : t))) { S.drop_acks--; ack = 0; }
    if (!ack) return;
    uint8_t g[2]; uint16_t gh = (uint16_t)((id << 9) | ((uint32_t)(PD_HDR_REV(h)) << 6) | PD_C_GOODCRC);
    g[0] = (uint8_t)gh; g[1] = (uint8_t)(gh >> 8);
    S.n_gcrc_sent++;
    pd_ev(&P, PD_EV_RX, g, 2u);
    if (dup) return;
    S.last_rx_id = id;
    if (S.ids_n < 64) S.ids_seen[S.ids_n++] = id;
    S.last_hdr = h; S.last_type = ndo ? (uint8_t)(100u + t) : t;
    if (ndo && t == PD_D_SOURCE_CAP) {
        S.n_caps++; S.caps_n = ndo; S.t_caps = T;
        for (int i = 0; i < ndo; i++) S.caps_pdo[i] = (uint32_t)b[2 + 4 * i] | ((uint32_t)b[3 + 4 * i] << 8) | ((uint32_t)b[4 + 4 * i] << 16) | ((uint32_t)b[5 + 4 * i] << 24);
        if (S.request) { uint32_t r = S.rdo; sink_sched(PD_D_REQUEST, 1u, &r, 0, (uint32_t)S.resp_delay); }
    } else if (!ndo && t == PD_C_ACCEPT) {
        S.n_accept++;
        if (S.await == 1) { S.await = 0; S.t_accept_ack = T; if (S.req_pos_pending >= 2 && S.req_pos_pending <= S.caps_n) S.accepted_hv = (int)pd_pdo_mv(S.caps_pdo[S.req_pos_pending - 1]); }   /* v14: 9 / 15 / 20 V */
    } else if (!ndo && t == PD_C_REJECT) { S.n_reject++; S.await = 0; }
    else if (!ndo && t == PD_C_NOT_SUPPORTED) { S.n_notsup++; }
    else if (!ndo && t == PD_C_PS_RDY) { S.n_psrdy++; S.t_psrdy = T; S.contract_mv = (int)pw_target; }
    else if (is_sr) { S.n_sr++; S.accepted_hv = 0; S.id = 0u; if (S.accept_sr) sink_sched(PD_C_ACCEPT, 0u, 0, 0, 5u); }
    else S.n_other++;
}

static void deliver_tx(void)
{
    for (int guard = 0; hal_pending && guard < 10 && T >= hal_q_t + phy_delay; guard++) {
        uint8_t b[32]; uint8_t len = hal_len; memcpy(b, hal_buf, len); hal_pending = 0u;
        if (S.phy_disc > 0) { S.phy_disc--; pd_ev(&P, PD_EV_TX_DISC, 0, 0u); continue; }
        pd_ev(&P, PD_EV_TX_SENT, 0, 0u);
        sink_rx(b, len);
    }
}

static void deliver_sink(void)
{
    for (int i = 0; i < qn; i++) {
        if (Q[i].at > T) continue;
        sched_t m = Q[i]; memmove(&Q[i], &Q[i + 1], sizeof(sched_t) * (size_t)(qn - i - 1)); qn--; i--;
        uint16_t h = (uint16_t)(m.buf[0] | (m.buf[1] << 8));
        if (!(h & 0x0E00u)) { h = (uint16_t)(h | ((uint32_t)S.id << 9)); }
        if (PD_HDR_NDO(h) == 0u && PD_HDR_TYPE(h) == PD_C_SOFT_RESET && !PD_HDR_EXT(h)) { S.accepted_hv = 0; sink_reset_ids(); h = (uint16_t)(h & ~0x0E00u); }
        m.buf[0] = (uint8_t)h; m.buf[1] = (uint8_t)(h >> 8);
        if (PD_HDR_NDO(h) == 1u && PD_HDR_TYPE(h) == PD_D_REQUEST && !PD_HDR_EXT(h)) {
            uint32_t r = (uint32_t)m.buf[2] | ((uint32_t)m.buf[3] << 8) | ((uint32_t)m.buf[4] << 16) | ((uint32_t)m.buf[5] << 24);
            S.req_pos_pending = (int)(r >> 28); S.await = 1; S.accepted_hv = 0;
        }
        if (hal_resp) {
            pd_ev(&P, PD_EV_RX, m.buf, m.len);
            S.id = (uint8_t)((PD_HDR_ID(h) + 1u) & 7u);
        }
        deliver_tx();
    }
}

static void step(void)
{
    pd_tick(&P);
    deliver_tx();
    if (hal_hr_req && T >= hal_q_t + phy_delay) { hal_hr_req = 0u; S.n_hr++; S.accepted_hv = 0; S.await = 0; sink_reset_ids(); qn = 0; pd_ev(&P, PD_EV_HR_SENT, 0, 0u); }
    deliver_sink();
    if (P.pwr_req_seq != pw_seen) {
        pw_seen = P.pwr_req_seq; pw_target = P.pwr_req_mv;
        pw_due = T + (uint32_t)pw_delay;
        if (pw_target > 5000u) {   /* the main loop starts raising only while the gate is open (checked before every REF step) */
            if (pd_hv_allowed(&P)) {
                n_pwr_req9++;
                CHECK(S.accepted_hv == (int)pw_target && pd_hv_mv(&P) == pw_target);
                CHECK(P.pdo_n >= 2u && P.pdo_n <= PD_PDO_MAX && pw_target <= pd_pdo_mv(P.pdo[P.pdo_n - 1u]));
            }
            else { n_gate_block++; pw_due = 0u; }
        }
    }
    if (pw_due && T >= pw_due) { pw_due = 0u; if (pw_ok && (pw_target <= 5000u || pd_hv_allowed(&P))) { vbus_mv = pw_target; pd_cmd_power_done(&P, pw_seen); } }
    if (P.hr_req_seq != hr_seen) { hr_seen = P.hr_req_seq; vbus_mv = 0u; pw_due = 0u; hr_due = T + (uint32_t)hr_delay; }
    if (hr_due && T >= hr_due) { hr_due = 0u; vbus_mv = 5000u; pd_cmd_hr_done(&P, hr_seen); }
    {   /* v14: the gate voltage is always the one the sink saw Accepted, one of 9 / 15 / 20 V, and never above the highest PDO offered */
        uint32_t hv = pd_hv_mv(&P);
        CHECK((hv != 0u) == (pd_hv_allowed(&P) != 0u));
        if (hv) { CHECK(S.accepted_hv == (int)hv); CHECK(hv == 9000u || hv == 15000u || hv == 20000u); CHECK(P.pdo_n >= 2u && hv <= pd_pdo_mv(P.pdo[P.pdo_n - 1u])); hv_max_seen = hv > hv_max_seen ? hv : hv_max_seen; }
    }
    if (vbus_mv > 5000u) CHECK(P.state != PE_OFF && P.pdo_n >= 2u && P.pdo_n <= PD_PDO_MAX && vbus_mv <= pd_pdo_mv(P.pdo[P.pdo_n - 1u]));
    CHECK(P.state < PE_N_STATES);
    CHECK(hal_resp == pd_responsive(P.state));
    T++;
    if (T > 20000000u) { printf("  ABORT: runaway loop\n"); exit(2); }
}
static void run(uint32_t n) { while (n--) step(); }
static int run_until_state(uint8_t s, uint32_t max) { while (max--) { if (P.state == s) return 1; step(); } return P.state == s; }

static void attach_cfg(uint8_t rev, uint16_t max_mv, uint8_t hr_max)
{
    memset(&S, 0, sizeof S); qn = 0; S.ack = 1; S.request = 1; S.rev = PD_REV30; S.resp_delay = 30; S.accept_sr = 1; S.last_rx_id = -1;
    S.rdo = (2u << 28) | (300u << 10) | 300u;               /* Tab S10+-like sink: 9 V 3 A */
    pw_ok = 1; pw_delay = 1200; hr_delay = 15000; vbus_mv = 5000u;
    pd_cfg_t c = { rev, hr_max, max_mv };
    pd_cmd_start(&P, &c);
}
static void fresh(void)
{
    pd_init(&P, 1u);
    T = 0u; phy_delay = 0u; hal_q_t = 0u; pw_seen = 0u; pw_due = 0u; hr_seen = 0u; hr_due = 0u; n_pwr_req9 = 0; hal_pending = 0u; hal_hr_req = 0u; hal_resp = 0u; hal_txn = 0u; hal_cancels = 0u;
}
static void detach(void) { pd_cmd_stop(&P); vbus_mv = 0u; pw_due = 0u; hr_due = 0u; S.accepted_hv = 0; }
static void attach(void) { fresh(); attach_cfg(3u, 9000u, 5u); }
static uint32_t rdo(uint32_t pos, uint32_t op, uint32_t mx) { return (pos << 28) | (op << 10) | mx; }

/* ================= tests ================= */
static void t_codec(void)
{
    CHECK(pd_hdr(PD_D_SOURCE_CAP, 2, 0, PD_REV30) == 0x21A1u);
    CHECK(pd_hdr(PD_C_GOODCRC, 0, 7, PD_REV20) == 0x0F61u);
    CHECK(pd_hdr(PD_C_ACCEPT, 0, 5, PD_REV30) == 0x0BA3u);
    uint16_t h = pd_hdr(PD_C_PS_RDY, 0, 3, PD_REV30);
    CHECK(PD_HDR_TYPE(h) == 6 && PD_HDR_ID(h) == 3 && PD_HDR_REV(h) == 2 && PD_HDR_NDO(h) == 0 && PD_HDR_PROLE(h) == 1 && PD_HDR_DROLE(h) == 1 && !PD_HDR_EXT(h));
    CHECK(PD_PDO_5V3A == 0x0001912Cu && PD_PDO_9V3A == 0x0002D12Cu);
    CHECK(pd_pdo_mv(PD_PDO_5V3A) == 5000u && pd_pdo_ma(PD_PDO_5V3A) == 3000u);
    CHECK(pd_pdo_mv(PD_PDO_9V3A) == 9000u && pd_pdo_ma(PD_PDO_9V3A) == 3000u);
    CHECK(((PD_PDO_5V3A | PD_PDO_9V3A) & 0xFFF00000u) == 0u);
    /* v14: Fixed 15 V / 20 V, 3 A, all flag bits 0 (Table 6.9: b31..30 = 00 Fixed, b19..10 voltage x 50 mV, b9..0 current x 10 mA) */
    CHECK(PD_PDO_15V3A == ((300u << 10) | 300u) && PD_PDO_20V3A == ((400u << 10) | 300u));
    CHECK(PD_PDO_15V3A == 0x0004B12Cu && PD_PDO_20V3A == 0x0006412Cu);
    CHECK(pd_pdo_mv(PD_PDO_15V3A) == 15000u && pd_pdo_ma(PD_PDO_15V3A) == 3000u);
    CHECK(pd_pdo_mv(PD_PDO_20V3A) == 20000u && pd_pdo_ma(PD_PDO_20V3A) == 3000u);
    CHECK(((PD_PDO_15V3A | PD_PDO_20V3A) & 0xFFF00000u) == 0u);
    {
        uint32_t p4[4] = { PD_PDO_5V3A, PD_PDO_9V3A, PD_PDO_15V3A, PD_PDO_20V3A };
        CHECK(pd_rdo_check(rdo(3, 300, 300), p4, 4) == 3); CHECK(pd_rdo_check(rdo(4, 300, 300), p4, 4) == 4);
        CHECK(pd_rdo_check(rdo(4, 300, 300), p4, 3) == 0); CHECK(pd_rdo_check(rdo(3, 300, 300), p4, 2) == 0);
        CHECK(pd_rdo_check(rdo(4, 301, 301), p4, 4) == 0); CHECK(pd_rdo_check(rdo(5, 100, 100), p4, 4) == 0);
        CHECK(pd_rdo_check(rdo(3, 150, 150), p4, 4) == 3);
    }
    uint32_t pdo[2] = { PD_PDO_5V3A, PD_PDO_9V3A };
    CHECK(pd_rdo_check(rdo(1, 300, 300), pdo, 2) == 1); CHECK(pd_rdo_check(rdo(2, 300, 300), pdo, 2) == 2);
    CHECK(pd_rdo_check(rdo(2, 100, 900), pdo, 2) == 2);
    CHECK(pd_rdo_check(rdo(2, 301, 301), pdo, 2) == 0); CHECK(pd_rdo_check(rdo(0, 100, 100), pdo, 2) == 0);
    CHECK(pd_rdo_check(rdo(3, 100, 100), pdo, 2) == 0); CHECK(pd_rdo_check(rdo(2, 100, 100), pdo, 1) == 0);
    CHECK(pd_rdo_check(rdo(15, 0, 0), pdo, 2) == 0);
    CHECK(pd_rdo_check(rdo(2, 300, 300) | (1u << 26), pdo, 2) == 2);
    uint8_t m[34] = { 0x42, 0x10 };
    CHECK(pd_msg_len(m, 6) == 6); CHECK(pd_msg_len(m, 10) == 6); CHECK(pd_msg_len(m, 2) == -1); CHECK(pd_msg_len(m, 7) == -1); CHECK(pd_msg_len(m, 1) == -1);
    uint8_t c[2] = { 0x41, 0x00 }; CHECK(pd_msg_len(c, 2) == 2); CHECK(pd_msg_len(c, 6) == 2);
    uint8_t e[2] = { 0x41, 0x80 }; CHECK(pd_msg_len(e, 2) == -1);
    CHECK(pd_goodcrc_hdr(0x1442u) == pd_hdr(PD_C_GOODCRC, 0, 2, PD_REV20));
    CHECK(pd_goodcrc_hdr(0x1E82u) == pd_hdr(PD_C_GOODCRC, 0, 7, PD_REV30));
}

static void t_contract9(void)
{
    attach(); run(5);
    CHECK(S.n_caps == 1 && S.caps_n == 2 && S.caps_pdo[0] == PD_PDO_5V3A && S.caps_pdo[1] == PD_PDO_9V3A);
    CHECK(PD_HDR_REV(S.last_hdr) == PD_REV30);
    CHECK(run_until_state(PE_TRANS_WAIT, 1000));
    uint32_t ta = S.t_accept_ack;
    CHECK(P.accept_ok == 1 && !pd_hv_allowed(&P));
    CHECK(run_until_state(PE_TRANS_PWR, 1000));
    CHECK(T - ta >= 250u && T - ta <= 350u);
    CHECK(P.pwr_req_mv == 9000u && pd_hv_allowed(&P));
    CHECK(run_until_state(PE_READY, 5000));
    CHECK(S.n_psrdy == 1 && S.contract_mv == 9000 && P.contract_mv == 9000u && P.explicit_contract && P.contract_pos == 2u);
    CHECK(S.t_psrdy - ta <= 3250u);
    CHECK(!pd_hv_allowed(&P) && P.accept_ok == 0u && vbus_mv == 9000u);
    CHECK(n_pwr_req9 == 1);
    run(200000);
    CHECK(P.state == PE_READY && S.n_caps == 1 && S.n_hr == 0 && P.st.tx_fail == 0u);
    sink_sched(PD_D_REQUEST, 1, (uint32_t[]){ rdo(1, 200, 200) }, 0, 10);
    CHECK(run_until_state(PE_TRANS_PWR, 2000)); CHECK(P.pwr_req_mv == 5000u && !pd_hv_allowed(&P));
    CHECK(run_until_state(PE_READY, 5000)); CHECK(P.contract_mv == 5000u && vbus_mv == 5000u && S.n_psrdy == 2);
}

static void t_contract5(void)
{
    attach(); S.rdo = rdo(1, 300, 300);
    for (uint32_t i = 0; i < 20000u; i++) { step(); CHECK(!pd_hv_allowed(&P)); }
    CHECK(P.state == PE_READY && P.contract_mv == 5000u && n_pwr_req9 == 0 && vbus_mv == 5000u);
    fresh(); attach_cfg(3u, 5000u, 5u); S.rdo = rdo(2, 300, 300);
    run(3000);
    CHECK(S.caps_n == 1 && S.n_reject == 1 && S.n_accept == 0 && P.state == PE_WAIT_NEW_CAPS && n_pwr_req9 == 0);
}

static void t_invalid(void)
{
    uint32_t bad[] = { rdo(0, 100, 100), rdo(3, 100, 100), rdo(7, 100, 100), rdo(2, 301, 301), rdo(1, 400, 400), rdo(2, 1023, 1023) };
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        attach(); S.rdo = bad[i]; run(3000);
        CHECK(S.n_reject == 1 && S.n_accept == 0 && P.state == PE_WAIT_NEW_CAPS && n_pwr_req9 == 0 && P.pwr_req_seq == 0u);
    }
    attach(); S.request = 0; run(40);
    sink_sched(PD_D_REQUEST, 2, (uint32_t[]){ rdo(2, 100, 100), 0 }, 0, 1); run(200);
    CHECK(S.n_sr == 1 && S.n_accept == 0); if (!(S.n_sr == 1 && S.n_accept == 0)) printf("  dbg n_sr=%d n_accept=%d n_hr=%d caps=%d\n", S.n_sr, S.n_accept, S.n_hr, S.n_caps);           /* malformed Request (2 objects): Soft_Reset, never Accept */
    attach(); run(10000); CHECK(P.contract_mv == 9000u);
    sink_sched(PD_D_REQUEST, 1, (uint32_t[]){ rdo(2, 500, 500) }, 0, 1); run(500);
    CHECK(S.n_reject == 1 && P.state == PE_READY && P.contract_mv == 9000u && vbus_mv == 9000u);
}

static void t_no_sink(void)
{
    attach(); S.ack = 0;
    run(90000);
    CHECK(P.state == PE_DISABLED && (P.st.err & PD_ERR_CAPS_DONE));
    CHECK(P.st.caps == 51u);
    CHECK(S.n_tx_seen == 51 * 3);
    CHECK(S.n_hr == 0 && P.pwr_req_seq == 0u && vbus_mv == 5000u && P.st.retry == 102u);
    uint32_t n = (uint32_t)S.n_tx_seen; run(100000); CHECK((uint32_t)S.n_tx_seen == n);
    attach(); S.ack = 0; run(1); CHECK(S.n_tx_seen == 1); run(1534); CHECK(S.n_tx_seen == 4);   /* 3 attempts, then the next Source_Capabilities 149.9 ms after the failure */
}

static void t_retries(void)
{
    for (int k = 0; k <= 3; k++) {
        attach(); S.drop_acks = k; S.drop_ack_type = 101;
        run(40);
        if (k <= 2) { CHECK(P.state == PE_WAIT_REQ || P.state == PE_TX_ACCEPT || P.state == PE_TRANS_WAIT); CHECK(P.st.retry == (uint32_t)k); CHECK(S.n_caps == 1); }
        else { CHECK(P.state == PE_DISCOVERY); CHECK(P.st.tx_fail == 1u); }
        run(15000); CHECK(P.state == PE_READY && P.contract_mv == 9000u);
    }
    attach(); S.drop_acks = 3; S.drop_ack_type = 101; run(40);
    CHECK(P.tx_id == 1u);
    run(2000); CHECK(S.ids_seen[0] == 1u);
    attach(); S.phy_disc = 2; run(20); CHECK(P.st.retry == 2u && S.n_caps == 1);
    attach(); S.drop_acks = 3; S.drop_ack_type = PD_C_PS_RDY; run(5000);
    CHECK(S.n_hr == 1 && (P.st.err & PD_ERR_PSRDY_FAIL));
    run(30000); CHECK(P.state == PE_READY && vbus_mv == 9000u);
    attach(); S.drop_acks = 3; S.drop_ack_type = PD_C_ACCEPT;
    while (S.n_sr == 0 && T < 2000u) { step(); CHECK(P.state != PE_TRANS_WAIT && P.state != PE_TRANS_PWR); }
    CHECK(S.n_sr == 1 && n_pwr_req9 == 0 && P.pwr_req_seq == 0u && P.accept_ok == 0u);
    run(10000); CHECK(P.state == PE_READY && P.contract_mv == 9000u);
    attach(); S.rev = PD_REV20; run(3000); CHECK(P.rev == PD_REV20);
    uint32_t r0 = P.st.retry;
    S.drop_acks = 4; S.drop_ack_type = PD_C_REJECT; sink_sched(PD_C_GET_SINK_CAP, 0, 0, 0, 1); run(100);
    CHECK(P.st.retry - r0 == 3u);
}

static void t_msgid(void)
{
    attach(); run(10000); CHECK(P.state == PE_READY);
    for (int i = 0; i < 20; i++) { sink_sched(PD_C_GET_SOURCE_CAP, 0, 0, 0, 1); run(2500); }
    CHECK(S.n_caps == 21 && P.state == PE_READY);
    int ok = 1; for (int i = 1; i < S.ids_n; i++) if (S.ids_seen[i] != ((S.ids_seen[i - 1] + 1u) & 7u)) ok = 0;
    CHECK(ok && S.ids_n > 20);
    uint32_t acc = (uint32_t)S.n_accept, req = P.st.req;
    uint8_t nid = (uint8_t)((P.rx_id + 1) & 7);
    uint16_t h = (uint16_t)((1u << 12) | ((uint32_t)nid << 9) | (PD_REV30 << 6) | PD_D_REQUEST);
    uint8_t b[6] = { (uint8_t)h, (uint8_t)(h >> 8), 0, 0, 0, 0 }; uint32_t r = rdo(1, 100, 100); memcpy(b + 2, &r, 4);
    S.await = 1; S.req_pos_pending = 1;
    pd_ev(&P, PD_EV_RX, b, 6); deliver_tx(); run(3000);
    pd_ev(&P, PD_EV_RX, b, 6); deliver_tx(); run(3000);
    CHECK(P.st.req == req + 1u && P.st.dup >= 1u && (uint32_t)S.n_accept == acc + 1u);
    attach(); run(10000);
    sink_sched(PD_C_SOFT_RESET, 0, 0, 0, 1); run(10000);
    CHECK(P.st.sr_rx == 1u && P.state == PE_READY && S.n_caps == 2 && P.contract_mv == 9000u);
}

static void t_soft_reset(void)
{
    attach(); run(10000); CHECK(vbus_mv == 9000u);
    S.request = 0; sink_sched(PD_C_SOFT_RESET, 0, 0, 0, 1); run(200);
    CHECK(P.state == PE_WAIT_REQ || S.n_hr == 1);
    CHECK(vbus_mv == 9000u);
    attach(); CHECK(run_until_state(PE_TRANS_PWR, 2000));
    sink_sched(PD_C_SOFT_RESET, 0, 0, 0, 0); run(5);
    CHECK(P.state == PE_HARD_RESET_TX || P.state == PE_HARD_RESET_WAIT); CHECK(S.n_hr == 1 && !pd_hv_allowed(&P));
    run(40000); CHECK(P.state == PE_READY && vbus_mv == 9000u && P.hr_total == 1u);
    attach(); S.request = 0; run(50); CHECK(P.state == PE_WAIT_REQ);
    sink_sched(PD_C_PS_RDY, 0, 0, 0, 0); run(100);
    CHECK(S.n_sr == 1 && S.n_caps == 2 && P.state == PE_WAIT_REQ);
    attach(); S.request = 0; S.accept_sr = 0; run(50);
    sink_sched(PD_C_PS_RDY, 0, 0, 0, 0); run(500);
    CHECK(S.n_sr == 1 && S.n_hr == 1 && (P.st.err & PD_ERR_SR_FAIL));
}

static void t_hard_reset(void)
{
    attach(); run(10000); CHECK(vbus_mv == 9000u);
    uint32_t t0 = T; pd_ev(&P, PD_EV_HR_RX, 0, 0u); S.accepted_hv = 0; sink_reset_ids();
    CHECK(P.state == PE_HARD_RESET_WAIT && !hal_resp && P.accept_ok == 0u);
    CHECK(P.hr_req_seq == 1u);                                       /* v13: the main loop is told at once, not at TRANSITION_TO_DEFAULT */
    { uint32_t n = 0; while (P.state != PE_TRANS_DEFAULT && n++ < 1000u) step(); }
    CHECK(T - t0 >= 250u && T - t0 <= 350u);
    CHECK(P.hr_req_seq == 1u);                                       /* v13: raised once per Hard Reset */
    CHECK(P.state == PE_TRANS_DEFAULT && P.pwr_req_mv == 5000u && !P.explicit_contract);
    CHECK(vbus_mv == 0u);
    run(20000); CHECK(P.state == PE_READY && vbus_mv == 9000u && P.st.hr_rx == 1u);
    attach(); S.request = 0; run(200000);
    CHECK(P.state == PE_DISABLED && (P.st.err & PD_ERR_HR_GUARD) && P.hr_total == 5u && S.n_hr == 5 && vbus_mv == 5000u);
    attach(); run(10000); S.ack = 0; pd_ev(&P, PD_EV_HR_RX, 0, 0u); sink_reset_ids();
    run(300000);
    CHECK(P.state == PE_ERECOV && P.erecov_req == 1u && S.n_hr == 3);
    attach(); S.ack = 0; run(10); pd_ev(&P, PD_EV_HR_RX, 0, 0u); run(400000);
    CHECK(P.state == PE_DISABLED);
    attach(); pw_ok = 0; CHECK(run_until_state(PE_TRANS_PWR, 2000)); uint32_t t1 = T;
    while (S.n_hr == 0 && T - t1 < 5000u) step();
    CHECK(S.n_hr == 1 && (P.st.err & PD_ERR_PWR_TIMEOUT) && T - t1 >= 2790u && T - t1 <= 2810u);
    attach(); run(10000); pd_ev(&P, PD_EV_HR_DISC, 0, 0u); CHECK(P.state == PE_READY);
}

static void t_misc(void)
{
    attach(); CHECK(run_until_state(PE_TRANS_WAIT, 2000));
    sink_sched(PD_D_REQUEST, 1, (uint32_t[]){ rdo(1, 100, 100) }, 0, 0); run(3);
    CHECK(S.n_hr == 1 && (P.st.err & PD_ERR_TRANS_MSG) && S.n_psrdy == 0 && n_pwr_req9 == 0);
    attach(); run(10000);
    sink_sched(PD_C_GET_SINK_CAP, 0, 0, 0, 1); run(100); CHECK(S.n_notsup == 1 && P.state == PE_READY);
    sink_sched(9, 0, 0, 0, 1); run(100); CHECK(S.n_notsup == 2);
    sink_sched(0x14, 0, 0, 0, 1); run(100); CHECK(S.n_notsup == 3);
    sink_sched(PD_D_VDM, 1, (uint32_t[]){ 0xFF008001u }, 0, 1); run(100); CHECK(S.n_notsup == 4);
    sink_sched(PD_D_SINK_CAP, 1, (uint32_t[]){ PD_PDO_5V3A }, 0, 1); run(100); CHECK(S.n_notsup == 5);
    uint32_t t2 = T; sink_sched(0x0C, 1, (uint32_t[]){ 0x00008002u }, 1, 0);
    while (S.n_notsup == 5 && T - t2 < 2000u) step();
    CHECK(S.n_notsup == 6 && T - t2 >= 440u && T - t2 <= 460u && P.state == PE_READY && vbus_mv == 9000u);
    sink_sched(PD_C_PING, 0, 0, 0, 1); run(50); CHECK(S.n_notsup == 6 && S.n_sr == 0);
    attach(); S.rev = PD_REV20; run(10000);
    CHECK(P.rev == PD_REV20 && P.state == PE_READY && P.contract_mv == 9000u && PD_HDR_REV(S.last_hdr) == PD_REV20);
    sink_sched(PD_C_GET_SINK_CAP, 0, 0, 0, 1); run(100); CHECK(S.n_reject == 1 && S.n_notsup == 0);
    sink_sched(PD_D_VDM, 1, (uint32_t[]){ 0xFF008001u }, 0, 1); run(100); CHECK(S.n_reject == 1 && P.st.ignored >= 1u);
    fresh(); attach_cfg(2u, 9000u, 5u); run(5); CHECK(PD_HDR_REV(S.last_hdr) == PD_REV20);
    attach(); run(10000);
    sink_raw((uint16_t)((PD_REV30 << 6) | (1u << 5) | PD_C_GET_SOURCE_CAP), 0, 1); run(10);
    CHECK(P.state == PE_ERECOV && P.erecov_req && (P.st.err & PD_ERR_DROLE));
    attach(); run(10000); { uint8_t b[5] = { 0x42, 0x12, 1, 2, 3 }; uint32_t bad = P.st.rx_bad; pd_ev(&P, PD_EV_RX, b, 5); CHECK(P.st.rx_bad == bad + 1u); }
    attach(); run(10000); sink_sched(PD_C_GET_SOURCE_CAP, 0, 0, 0, 1); run(10000);
    CHECK(S.n_caps == 2 && S.n_psrdy == 2 && P.state == PE_READY);
    attach(); S.rdo = rdo(2, 400, 400); run(3000); CHECK(P.state == PE_WAIT_NEW_CAPS);
    sink_sched(PD_D_REQUEST, 1, (uint32_t[]){ rdo(2, 300, 300) }, 0, 1); run(10000);
    CHECK(P.state == PE_READY && P.contract_mv == 9000u);
}

/* ---------------- v14: 15 V / 20 V ---------------- */
static uint32_t hv_req(uint32_t pos, uint32_t want_mv)
{   /* one Request in READY, runs to READY again; returns the gate voltage seen in TRANS_PWR */
    sink_sched(PD_D_REQUEST, 1, (uint32_t[]){ rdo(pos, 300, 300) }, 0, 10);
    uint32_t hv = 0xFFFFFFFFu;
    if (!run_until_state(PE_TRANS_PWR, 3000)) return 0xFFFFFFFEu;
    CHECK(P.pwr_req_mv == want_mv && P.req_pos == pos);
    hv = pd_hv_mv(&P);
    CHECK(run_until_state(PE_READY, 5000));
    CHECK(P.contract_mv == want_mv && P.contract_pos == pos && vbus_mv == want_mv && S.contract_mv == (int)want_mv && pd_hv_mv(&P) == 0u);
    return hv;
}
static void t_contract_hv(void)
{
    static const uint16_t mx[4] = { 5000u, 9000u, 15000u, 20000u };
    static const uint32_t want[4] = { PD_PDO_5V3A, PD_PDO_9V3A, PD_PDO_15V3A, PD_PDO_20V3A };
    for (int m = 0; m < 4; m++) {                                   /* Source_Capabilities per max_mv */
        fresh(); attach_cfg(3u, mx[m], 5u); S.request = 0; run(5);
        CHECK(S.n_caps == 1 && S.caps_n == m + 1 && P.pdo_n == (uint8_t)(m + 1));
        for (int i = 0; i <= m; i++) CHECK(S.caps_pdo[i] == want[i]);
    }
    { static const uint16_t odd[6] = { 0u, 8999u, 14999u, 19999u, 20001u, 65535u }; static const int n[6] = { 1, 1, 2, 3, 4, 4 };
      for (int i = 0; i < 6; i++) { fresh(); attach_cfg(3u, odd[i], 5u); S.request = 0; run(5); CHECK(S.caps_n == n[i] && P.pdo_n == (uint8_t)n[i]); } }
    for (uint32_t pos = 3u; pos <= 4u; pos++) {
        uint32_t mv = pos == 3u ? 15000u : 20000u;
        fresh(); attach_cfg(3u, 20000u, 5u); S.rdo = rdo(pos, 300, 300);
        CHECK(run_until_state(PE_TRANS_WAIT, 1000));
        uint32_t ta = S.t_accept_ack;
        CHECK(P.accept_ok == 1u && pd_hv_mv(&P) == 0u);             /* tSrcTransition not over yet */
        CHECK(run_until_state(PE_TRANS_PWR, 1000));
        CHECK(T - ta >= 250u && T - ta <= 350u);
        CHECK(P.pwr_req_mv == mv && pd_hv_mv(&P) == mv && P.req_pos == pos);
        {   /* every gate field matters: a copy with one field changed must give 0 */
            pd_port_t Q;
            Q = P; Q.pdo_n = (uint8_t)(pos - 1u); CHECK(pd_hv_mv(&Q) == 0u);
            Q = P; Q.pwr_req_mv = (pos == 3u) ? 20000u : 15000u; CHECK(pd_hv_mv(&Q) == 0u);
            Q = P; Q.req_pos = (uint8_t)(pos == 3u ? 4u : 3u); CHECK(pd_hv_mv(&Q) == 0u);
            Q = P; Q.accept_ok = 0u; CHECK(pd_hv_mv(&Q) == 0u);
            Q = P; Q.state = PE_TRANS_WAIT; CHECK(pd_hv_mv(&Q) == 0u);
            Q = P; Q.state = PE_TX_PSRDY; CHECK(pd_hv_mv(&Q) == 0u);
            Q = P; Q.req_mv = 9000u; CHECK(pd_hv_mv(&Q) == 0u);
            Q = P; Q.pdo[pos - 1u] = PD_PDO_9V3A; CHECK(pd_hv_mv(&Q) == 0u);
            Q = P; Q.req_pos = 5u; Q.pdo_n = 5u; CHECK(pd_hv_mv(&Q) == 0u);
        }
        CHECK(run_until_state(PE_READY, 5000));
        CHECK(S.n_psrdy == 1 && P.contract_mv == mv && P.contract_pos == pos && vbus_mv == mv && S.contract_mv == (int)mv && pd_hv_mv(&P) == 0u);
        CHECK(S.t_psrdy - ta <= 3250u);
        run(20000); CHECK(P.state == PE_READY && S.n_hr == 0 && S.n_caps == 1);
        CHECK(hv_req(1u, 5000u) == 0u);                             /* 15/20 -> 5 V: the gate stays shut (lowering only) */
        CHECK(hv_req(4u, 20000u) == 20000u);                        /* 5 -> 20 V */
        CHECK(hv_req(2u, 9000u) == 9000u);                          /* 20 -> 9 V */
        CHECK(hv_req(3u, 15000u) == 15000u);                        /* 9 -> 15 V */
        CHECK(hv_req(4u, 20000u) == 20000u);                        /* 15 -> 20 V */
        CHECK(hv_req(4u, 20000u) == 20000u);                        /* 20 -> 20 V (same PDO again) */
        /* Hard Reset from 20 V (sink side): gate shut at once, VBUS 0 then 5 V, then the sink's Request again */
        pd_ev(&P, PD_EV_HR_RX, 0, 0u); S.accepted_hv = 0; sink_reset_ids();
        CHECK(pd_hv_mv(&P) == 0u && P.contract_mv == 0u && P.explicit_contract == 0u);
        step(); CHECK(vbus_mv == 0u);
        CHECK(run_until_state(PE_TRANS_DEFAULT, 1000)); CHECK(P.pwr_req_mv == 5000u && pd_hv_mv(&P) == 0u);
        CHECK(run_until_state(PE_READY, 40000)); CHECK(P.contract_mv == mv && vbus_mv == mv && P.st.hr_rx == 1u);
        /* Hard Reset sent by the source while at 15/20 V (PS_RDY lost 3 times in a renegotiation) */
        S.drop_acks = 3; S.drop_ack_type = PD_C_PS_RDY;
        sink_sched(PD_D_REQUEST, 1, (uint32_t[]){ rdo(pos, 300, 300) }, 0, 10);
        for (uint32_t i = 0; i < 10000u && S.n_hr == 0; i++) { step(); CHECK(P.state != PE_TX_PSRDY || pd_hv_mv(&P) == 0u); }
        CHECK(S.n_hr == 1 && pd_hv_mv(&P) == 0u && (P.st.err & PD_ERR_PSRDY_FAIL));
        CHECK(run_until_state(PE_READY, 60000)); CHECK(P.contract_mv == mv && S.n_hr == 1);
        /* detach while the 20 V gate is open */
        sink_sched(PD_D_REQUEST, 1, (uint32_t[]){ rdo(4, 300, 300) }, 0, 10);
        pw_delay = 20000;                                           /* power stage slow: stays in TRANS_PWR */
        CHECK(run_until_state(PE_TRANS_PWR, 3000)); CHECK(pd_hv_mv(&P) == 20000u);
        detach(); step();
        CHECK(P.state == PE_OFF && pd_hv_mv(&P) == 0u && P.accept_ok == 0u);
    }
    /* a position above max_mv or above 3 A is Rejected and never reaches the power stage */
    { static const uint16_t m[4] = { 15000u, 9000u, 9000u, 20000u }; static const uint32_t r[4][3] = { {4, 300, 300}, {3, 300, 300}, {4, 100, 100}, {4, 301, 301} };
      for (int i = 0; i < 4; i++) { fresh(); attach_cfg(3u, m[i], 5u); S.rdo = rdo(r[i][0], r[i][1], r[i][2]); run(3000);
          CHECK(S.n_reject == 1 && S.n_accept == 0 && P.state == PE_WAIT_NEW_CAPS && n_pwr_req9 == 0 && P.pwr_req_seq == 0u && pd_hv_mv(&P) == 0u); } }
    /* 9 V config: the 15 V Request in READY is Rejected, contract stays 9 V */
    fresh(); attach_cfg(3u, 9000u, 5u); run(10000); CHECK(P.contract_mv == 9000u);
    sink_sched(PD_D_REQUEST, 1, (uint32_t[]){ rdo(3, 300, 300) }, 0, 1); run(500);
    CHECK(S.n_reject == 1 && P.state == PE_READY && P.contract_mv == 9000u && vbus_mv == 9000u);
}

typedef void (*scen_t)(void);
static void sc_happy(void) { attach(); phy_delay = 3u; }
static void sc_soft(void) { attach(); S.request = 0; phy_delay = 3u; }
static void sc_drop(void) { attach(); S.drop_acks = 5; }
static void sc_rej(void) { attach(); S.rdo = rdo(3, 1, 1); phy_delay = 3u; }
static void sc_pwrfail(void) { attach(); pw_ok = 0; }
static void sc_psrdy(void) { attach(); S.drop_acks = 3; S.drop_ack_type = PD_C_PS_RDY; }
static uint32_t visited;
static void inject(int which)
{
    if (which == 1 && T == 60u) sink_sched(PD_C_PS_RDY, 0, 0, 0, 0);
    if (which == 1 && T == 3000u) { S.accept_sr = 0; sink_sched(PD_C_PS_RDY, 0, 0, 0, 0); }
    if (which == 0 && T == 9000u) sink_sched(PD_C_SOFT_RESET, 0, 0, 0, 0);
    if (which == 0 && T == 12000u) sink_sched(0x0C, 1, (uint32_t[]){ 0x00008002u }, 1, 0);
    if (which == 0 && T == 14000u) sink_sched(PD_C_GET_SINK_CAP, 0, 0, 0, 0);
    if (which == 0 && T == 16000u) { pd_ev(&P, PD_EV_HR_RX, 0, 0u); sink_reset_ids(); }
    if (which == 3 && T == 4000u) sink_raw((uint16_t)((PD_REV30 << 6) | (1u << 5) | PD_C_GET_SOURCE_CAP), 0, 0);
    if (which == 2 && T == 100u) S.ack = 0;
}
static void t_detach_everywhere(void)
{
    scen_t sc[] = { sc_happy, sc_soft, sc_drop, sc_rej, sc_pwrfail, sc_psrdy };
    uint32_t len[] = { 40000u, 8000u, 80000u, 6000u, 40000u, 40000u };
    uint32_t stops = 0;
    for (unsigned s = 0; s < 6; s++) {
        for (uint32_t k = 0; k < len[s]; k++) {
            if (!(k < 3000u || (k % 37u) == 0u || (k % 1000u) < 60u)) continue;   /* every tick for 300 ms, every tick for 6 ms after each injection, else every 3.7 ms */
            fresh(); sc[s]();
            for (uint32_t i = 0; i < k; i++) { inject((int)s); step(); }
            visited |= 1u << P.state;
            detach();
            step();
            CHECK(P.state == PE_OFF && P.accept_ok == 0u && !pd_hv_allowed(&P) && hal_resp == 0u && P.tx_state == PRL_IDLE && P.erecov_req == 0u);
            uint32_t n = hal_txn, seq = P.pwr_req_seq, hseq = P.hr_req_seq;
            run(1500);
            CHECK(hal_txn == n && P.pwr_req_seq == seq && P.hr_req_seq == hseq && !hal_hr_req);
            if ((k % 997u) == 0u) { attach_cfg(3u, 9000u, 5u); run(15000); CHECK(P.state == PE_READY && P.contract_mv == 9000u); }
            stops++;
        }
    }
    uint32_t need = 0; for (int s = 1; s < PE_N_STATES; s++) need |= 1u << s;
    printf("  detach tested at %u points, states covered 0x%06X (all = 0x%06X)\n", (unsigned)stops, (unsigned)visited, (unsigned)need);
    CHECK((visited & need) == need);
}

static uint32_t rng = 12345u;
static uint32_t rnd(uint32_t n) { rng = rng * 1103515245u + 12345u; return (rng >> 8) % n; }
static void t_fuzz(void)
{
    uint32_t hv_ticks = 0, contracts9 = 0, msgs = 0, cmv[3] = {0, 0, 0};
    static const uint16_t mxs[4] = { 5000u, 9000u, 15000u, 20000u };
    for (int run_i = 0; run_i < 300; run_i++) {
        uint32_t mi = rnd(4);
        fresh(); attach_cfg((uint8_t)(rnd(2) ? 3u : 2u), mxs[mi], (uint8_t)(1u + rnd(6)));
        phy_delay = rnd(3) ? 0u : rnd(4); S.rev = rnd(3) ? PD_REV30 : PD_REV20; S.resp_delay = (int)(1 + rnd(200)); pw_delay = (int)(1 + rnd(3000)); hr_delay = (int)(1 + rnd(20000));
        S.rdo = rnd(2) ? rdo(mi + 1u, 1u + rnd(300), 300u) : rdo(rnd(6), rnd(400), rnd(400));   /* v14: half the runs start with the highest offered position */
        for (uint32_t i = 0; i < 60000u; i++) {
            uint32_t r = rnd(4000);
            if (r == 0) S.drop_acks = (int)rnd(5);
            else if (r == 1) S.phy_disc = (int)rnd(3);
            else if (r == 2) { sink_sched(PD_D_REQUEST, 1, (uint32_t[]){ rdo(rnd(6), rnd(400), rnd(400)) }, 0, rnd(50)); msgs++; }
            else if (r == 3) { sink_sched((uint8_t)rnd(32), 0, 0, 0, rnd(50)); msgs++; }
            else if (r == 4) { sink_sched((uint8_t)rnd(32), (uint8_t)(1u + rnd(7)), (uint32_t[]){ rnd(0xFFFFFFFFu), 1, 2, 3, 4, 5, 6 }, (int)rnd(2), rnd(50)); msgs++; }
            else if (r == 5) { pd_ev(&P, PD_EV_HR_RX, 0, 0u); S.accepted_hv = 0; sink_reset_ids(); }
            else if (r == 6) S.ack = !S.ack;
            else if (r == 7) pw_ok = !pw_ok;
            else if (r == 8 && rnd(4) == 0) { detach(); step(); CHECK(P.state == PE_OFF); mi = rnd(4); attach_cfg(3u, mxs[mi], 5u); S.rdo = rdo(1u + rnd(mi + 1u), 1u + rnd(300), 300u); }
            else if (r == 9) S.rdo = rdo(1 + rnd(4), rnd(301), rnd(301));
            else if (r == 10) pd_ev(&P, PD_EV_TX_DISC, 0, 0u);
            else if (r == 11) pd_ev(&P, PD_EV_TX_SENT, 0, 0u);
            else if (r == 12) { uint8_t junk[34]; uint32_t l = rnd(35); for (uint32_t j = 0; j < l; j++) junk[j] = (uint8_t)rnd(256); junk[1] &= 0xDFu; pd_ev(&P, PD_EV_RX, junk, l); msgs++; }
            if (P.state == PE_ERECOV) { detach(); step(); attach_cfg(3u, mxs[mi], 5u); S.rdo = rdo(1u + rnd(mi + 1u), 1u + rnd(300), 300u); }   /* v14: same max_mv, any offered position */
            if (pd_hv_allowed(&P)) hv_ticks++;
            uint32_t before = P.st.psrdy;
            step();
            if (P.st.psrdy != before && P.contract_mv == 9000u) contracts9++;
            if (P.st.psrdy != before && P.contract_mv == 15000u) cmv[1]++;
            if (P.st.psrdy != before && P.contract_mv == 20000u) cmv[2]++;
        }
    }
    printf("  fuzz: 300 runs x 6 s, %u injected messages, hv-gate open %u ticks, 9 V contracts %u, stale 9 V requests blocked by the gate %u\n", (unsigned)msgs, (unsigned)hv_ticks, (unsigned)contracts9, (unsigned)n_gate_block);
    printf("  fuzz v14: 15 V contracts %u, 20 V contracts %u, highest gate voltage seen %u mV\n", (unsigned)cmv[1], (unsigned)cmv[2], (unsigned)hv_max_seen);
    CHECK(contracts9 > 25u && cmv[1] > 10u && cmv[2] > 10u && hv_max_seen == 20000u);   /* coverage floor (v14 mix of 4 max_mv values) */
}

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    struct { const char *n; void (*f)(void); } tests[] = {
        { "codec (header/PDO/RDO/length/GoodCRC)", t_codec }, { "9 V contract + 5 V request", t_contract9 }, { "5 V contract, 5 V-only config", t_contract5 },
        { "v14: 15 V / 20 V contracts, transitions, gate, resets", t_contract_hv },
        { "invalid requests -> Reject", t_invalid }, { "no PD sink -> nCapsCount -> Disabled at 5 V", t_no_sink }, { "missing GoodCRC / retries / PHY discard", t_retries },
        { "MessageID rollover + duplicates", t_msgid }, { "Soft_Reset (both directions)", t_soft_reset }, { "Hard_Reset / NoResponse / guards", t_hard_reset },
        { "misc protocol (Not_Supported, PD2, DataRole, ...)", t_misc }, { "detach in every state", t_detach_everywhere }, { "randomized fuzz with invariants", t_fuzz } };
    for (unsigned i = 0; i < sizeof tests / sizeof tests[0]; i++) {
        long f0 = fails, c0 = checks;
        tests[i].f();
        printf("%-52s %s  (%ld checks)\n", tests[i].n, fails == f0 ? "PASS" : "FAIL", checks - c0);
    }
    printf("TOTAL pd core: %ld checks, %ld failures\n", checks, fails);
    return fails ? 1 : 0;
}
