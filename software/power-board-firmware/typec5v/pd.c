/* USB PD source: protocol layer + source policy engine.  See pd.h for the execution model and references. */
#include "pd.h"

#define PD_BARRIER() __asm__ volatile("" ::: "memory")

/* ================= pure helpers ================= */
uint16_t pd_hdr(uint8_t type, uint8_t ndo, uint8_t id, uint8_t rev)
{   /* Table 6.2: b14..12 NDO, b11..9 MessageID, b8 Port Power Role = 1 (Source), b7..6 Spec Revision,
       b5 Port Data Role = 1 (DFP), b4..0 type.  b15 Extended = 0 (we never send extended messages). */
    return (uint16_t)(((uint32_t)(ndo & 7u) << 12) | ((uint32_t)(id & 7u) << 9) | (1u << 8) |
                      ((uint32_t)(rev & 3u) << 6) | (1u << 5) | (uint32_t)(type & 0x1Fu));
}

int pd_msg_len(const uint8_t *b, uint32_t len)
{
    if (len < 2u) return -1;
    uint16_t h = (uint16_t)(b[0] | ((uint16_t)b[1] << 8));
    uint32_t exp = 2u + 4u * PD_HDR_NDO(h);
    if (PD_HDR_EXT(h) && PD_HDR_NDO(h) == 0u) return -1;          /* an extended message always carries the extended header */
    if (len == exp || len == exp + 4u) return (int)exp;           /* RM0444 38.8.11: RXPAYSZ excludes the CRC; +4 accepted in case the bytes include it */
    return -1;
}

uint16_t pd_goodcrc_hdr(uint16_t rx_hdr)
{   /* GoodCRC carries the MessageID of the message it acknowledges; Spec Revision 01b when answering a 2.0 message, else 10b */
    return pd_hdr(PD_C_GOODCRC, 0u, PD_HDR_ID(rx_hdr), PD_HDR_REV(rx_hdr) == PD_REV20 ? PD_REV20 : PD_REV30);
}

uint32_t pd_pdo_mv(uint32_t pdo) { return ((pdo >> 10) & 0x3FFu) * 50u; }
uint32_t pd_pdo_ma(uint32_t pdo) { return (pdo & 0x3FFu) * 10u; }

uint8_t pd_rdo_check(uint32_t rdo, const uint32_t *pdo, uint8_t pdo_n)
{   /* Table 6.19 Fixed RDO: b31..28 Object Position, b19..10 Operating Current (10 mA), b9..0 Max Operating Current
       (deprecated in R3.3: "receiver should ignore").  Operating Current Shall Not exceed the PDO Maximum Current. */
    uint32_t pos = rdo >> 28;
    if (pos < 1u || pos > pdo_n) return 0u;
    uint32_t op = (rdo >> 10) & 0x3FFu;
    if (op > (pdo[pos - 1u] & 0x3FFu)) return 0u;
    return (uint8_t)pos;
}

uint8_t pd_responsive(uint8_t s)
{   /* states in which received messages are acknowledged with GoodCRC */
    return (uint8_t)!(s == PE_OFF || s == PE_DISABLED || s == PE_HARD_RESET_TX || s == PE_HARD_RESET_WAIT ||
                      s == PE_TRANS_DEFAULT || s == PE_ERECOV);
}

/* ================= main-loop side ================= */
void pd_cmd_start(pd_port_t *pe, const pd_cfg_t *cfg)
{
    pe->m_cfg.rev = cfg->rev; pe->m_cfg.hr_max = cfg->hr_max; pe->m_cfg.max_mv = cfg->max_mv;   /* field by field: no memcpy in a freestanding build */
    PD_BARRIER();
    pe->m_run = 1u;
    pe->m_run_gen = pe->m_run_gen + 1u;
}
void pd_cmd_stop(pd_port_t *pe) { pe->m_run = 0u; }
void pd_cmd_recap(pd_port_t *pe, uint32_t max_mv)
{
    pe->m_cfg.max_mv = (uint16_t)max_mv;
    PD_BARRIER();
    pe->m_caps_gen = pe->m_caps_gen + 1u;
}
void pd_cmd_power_done(pd_port_t *pe, uint32_t seq) { pe->m_pwr_done_seq = seq; }
void pd_cmd_hr_done(pd_port_t *pe, uint32_t seq) { pe->m_hr_done_seq = seq; }
uint32_t pd_hv_mv(const pd_port_t *pe)
{   /* v14: the voltage above vSafe5V the power stage may drive now, 0 = none.  Every field must agree:
       PE in TRANS_PWR (tSrcTransition after the Accept GoodCRC is over), the Accept was GoodCRC'd, the object position was offered in
       this attach (pos <= pdo_n), the offered PDO at that position has exactly the requested voltage, and position / voltage are one
       of the three fixed pairs 2 = 9 V, 3 = 15 V, 4 = 20 V. */
    if (pe->state != PE_TRANS_PWR || !pe->accept_ok) return 0u;
    uint32_t pos = pe->req_pos, mv = pe->pwr_req_mv;
    if (pos < 2u || pos > pe->pdo_n || pos > PD_PDO_MAX) return 0u;
    if (pd_pdo_mv(pe->pdo[pos - 1u]) != mv || pe->req_mv != mv) return 0u;
    if (!((pos == 2u && mv == 9000u) || (pos == 3u && mv == 15000u) || (pos == 4u && mv == 20000u))) return 0u;
    return mv;
}
uint8_t pd_hv_allowed(const pd_port_t *pe) { return (uint8_t)(pd_hv_mv(pe) != 0u); }

/* ================= state machine ================= */
static void set_state(pd_port_t *pe, uint8_t s)
{
    uint8_t was = pd_responsive(pe->state), now = pd_responsive(s);
    pe->state = s;
    pe->timer = 0u;
    if (was != now) pd_hal_responsive(pe->port, now);
}

static void prl_reset(pd_port_t *pe)
{   /* §6.12.2.3 / Soft Reset: MessageIDCounter = 0, stored MessageID cleared, pending transmission dropped */
    pe->tx_state = PRL_IDLE; pe->tx_id = 0u; pe->rx_id = -1; pe->crc_timer = 0u; pe->tx_retry = 0u;
    pd_hal_tx_cancel(pe->port);
}

static uint8_t n_retry(const pd_port_t *pe) { return pe->rev == PD_REV20 ? (uint8_t)PD_N_RETRY_REV20 : (uint8_t)PD_N_RETRY_REV30; }

static void prl_tx(pd_port_t *pe, uint8_t type, uint8_t ndo, const uint32_t *obj)
{
    if (pe->tx_state != PRL_IDLE) {               /* never expected: the PE starts a new message only after the last one finished */
        pd_hal_tx_cancel(pe->port);
        pe->tx_id = (uint8_t)((pe->tx_id + 1u) & 7u);
        pe->st.tx_fail++;
    }
    uint16_t h = pd_hdr(type, ndo, pe->tx_id, pe->rev);
    pe->tx_buf[0] = (uint8_t)h; pe->tx_buf[1] = (uint8_t)(h >> 8);
    for (uint8_t i = 0u; i < ndo; i++) {
        uint32_t o = obj[i];
        pe->tx_buf[2u + 4u * i] = (uint8_t)o;          pe->tx_buf[3u + 4u * i] = (uint8_t)(o >> 8);
        pe->tx_buf[4u + 4u * i] = (uint8_t)(o >> 16);  pe->tx_buf[5u + 4u * i] = (uint8_t)(o >> 24);
    }
    pe->tx_len = (uint8_t)(2u + 4u * ndo);
    pe->tx_retry = 0u; pe->tx_state = PRL_WAIT_PHY; pe->crc_timer = PD_T_PHY_GUARD;
    pe->last_tx_hdr = h; pe->st.tx++;
    pd_hal_tx(pe->port, pe->tx_buf, pe->tx_len);
}
static void prl_ctrl(pd_port_t *pe, uint8_t type) { prl_tx(pe, type, 0u, 0); }

static void pe_tx_done(pd_port_t *pe, uint8_t ok);

static void prl_attempt_failed(pd_port_t *pe)
{
    if (pe->tx_retry < n_retry(pe)) {
        pe->tx_retry++; pe->st.retry++;
        pe->tx_state = PRL_WAIT_PHY; pe->crc_timer = PD_T_PHY_GUARD;
        pd_hal_tx(pe->port, pe->tx_buf, pe->tx_len);   /* same MessageID */
    } else {
        pe->tx_state = PRL_IDLE; pe->tx_id = (uint8_t)((pe->tx_id + 1u) & 7u); pe->st.tx_fail++;
        pe_tx_done(pe, 0u);
    }
}

/* ---- PE helpers ---- */
static void pe_send_caps(pd_port_t *pe)
{
    pe->caps_cnt++; pe->st.caps++;
    set_state(pe, PE_SEND_CAPS);
    prl_tx(pe, PD_D_SOURCE_CAP, pe->pdo_n, pe->pdo);
}
static void pe_hard_reset(pd_port_t *pe, uint32_t why)
{
    pe->st.err |= why;
    pe->hr_cnt++; pe->hr_total++; pe->st.hr_tx++;
    pe->accept_ok = 0u; pe->explicit_contract = 0u; pe->contract_mv = 0u; pe->contract_pos = 0u;
    prl_reset(pe);
    set_state(pe, PE_HARD_RESET_TX);
    pe->timer = PD_T_HARD_RESET_COMPLETE;
    pe->no_resp = PD_T_NO_RESPONSE; pe->no_resp_fired = 0u;
    pd_hal_hard_reset(pe->port);
    PD_BARRIER();
    pe->hr_req_seq = pe->hr_req_seq + 1u;                            /* v13: tell the main loop now (v12: only at TRANSITION_TO_DEFAULT, 34.5 ms later) */
}
static void pe_send_soft_reset(pd_port_t *pe)
{
    pe->st.err |= PD_ERR_PROTO; pe->st.sr_tx++;
    pe->accept_ok = 0u;
    prl_reset(pe);
    set_state(pe, PE_SEND_SOFT_RESET);
    prl_ctrl(pe, PD_C_SOFT_RESET);
}
static void pe_erecov(pd_port_t *pe)
{
    pe->st.erecov++; pe->accept_ok = 0u;
    prl_reset(pe);
    set_state(pe, PE_ERECOV);
    pe->erecov_req = 1u;
}
static void pe_disabled(pd_port_t *pe, uint32_t why)
{
    pe->st.err |= why; pe->accept_ok = 0u;
    prl_reset(pe);
    set_state(pe, PE_DISABLED);
}
static void pe_reply(pd_port_t *pe, uint8_t type, uint8_t state, uint8_t ret)
{
    pe->ret_state = ret;
    set_state(pe, state);
    prl_ctrl(pe, type);
}
static uint8_t idle_state(const pd_port_t *pe) { return pe->explicit_contract ? (uint8_t)PE_READY : (uint8_t)PE_WAIT_NEW_CAPS; }

static void pe_negotiate(pd_port_t *pe, uint32_t rdo)
{
    pe->st.req++; pe->rdo_last = rdo; pe->accept_ok = 0u;
    uint8_t pos = pd_rdo_check(rdo, pe->pdo, pe->pdo_n);
    if (pos == 0u) {
        pe->st.reject++;
        pe_reply(pe, PD_C_REJECT, PE_TX_REJECT, idle_state(pe));
        return;
    }
    pe->req_pos = pos; pe->req_rdo = rdo; pe->req_mv = (uint16_t)pd_pdo_mv(pe->pdo[pos - 1u]);
    pe_reply(pe, PD_C_ACCEPT, PE_TX_ACCEPT, 0u);
}

/* message received in Ready / Wait-for-new-capabilities (no AMS in progress) */
static void pe_idle_rx(pd_port_t *pe, uint16_t h, uint32_t obj0)
{
    uint8_t t = PD_HDR_TYPE(h), ndo = PD_HDR_NDO(h), ext = PD_HDR_EXT(h);
    uint8_t ctrl = (uint8_t)(!ext && ndo == 0u), data = (uint8_t)(!ext && ndo > 0u);
    uint8_t here = pe->state;
    if (data && t == PD_D_REQUEST) {
        if (ndo == 1u) pe_negotiate(pe, obj0); else pe_send_soft_reset(pe);
    } else if (ctrl && t == PD_C_GET_SOURCE_CAP) {
        pe_send_caps(pe);
    } else if (ctrl && t == PD_C_PING) {
        pe->st.ignored++;
    } else if (ctrl && (t == PD_C_ACCEPT || t == PD_C_REJECT || t == PD_C_PS_RDY || t == PD_C_WAIT)) {
        pe_send_soft_reset(pe);                                    /* known message, unexpected here: protocol error */
    } else if (data && (t == PD_D_BIST || (t == PD_D_VDM && pe->rev == PD_REV20))) {
        pe->st.ignored++;                                          /* BIST not implemented; PD 2.0: VDMs not supported are ignored */
    } else if (pe->rev == PD_REV20) {
        pe->st.notsup++;
        pe_reply(pe, PD_C_REJECT, PE_TX_NOTSUP, here);             /* PD 2.0 has no Not_Supported */
    } else if (ext) {
        pe->st.notsup++;
        pe->ret_state = here;
        set_state(pe, PE_NOTSUP_WAIT); pe->timer = PD_T_CHUNKING_NOT_SUPPORTED;
    } else {
        pe->st.notsup++;
        pe_reply(pe, PD_C_NOT_SUPPORTED, PE_TX_NOTSUP, here);
    }
}

static void pe_rx(pd_port_t *pe, uint16_t h, uint32_t obj0)
{
    uint8_t t = PD_HDR_TYPE(h), ndo = PD_HDR_NDO(h), ext = PD_HDR_EXT(h);
    uint8_t ctrl = (uint8_t)(!ext && ndo == 0u);
    if (PD_HDR_DROLE(h)) { pe->st.err |= PD_ERR_DROLE; pe_erecov(pe); return; }
    if (!pe->rev_locked) {                                          /* §6.2.1.1.5: use the lower of both revisions until detach / hard reset */
        uint8_t r = PD_HDR_REV(h) == PD_REV20 ? PD_REV20 : PD_REV30;
        if (r < pe->rev) pe->rev = r;
        pe->rev_locked = 1u;
    }
    if (ctrl && t == PD_C_SOFT_RESET) {
        pe->st.sr_rx++; pe->accept_ok = 0u;
        if (pe->state == PE_TRANS_WAIT || pe->state == PE_TRANS_PWR || pe->state == PE_TX_PSRDY) {
            pe_hard_reset(pe, PD_ERR_TRANS_MSG);                    /* own rule: never soft reset while VBUS may be moving */
            return;
        }
        set_state(pe, PE_SOFT_RESET_RX);
        prl_ctrl(pe, PD_C_ACCEPT);
        return;
    }
    switch (pe->state) {
    case PE_SEND_CAPS:                                              /* our Source_Capabilities was discarded by this message */
        if (pe->explicit_contract) { set_state(pe, PE_READY); pe_idle_rx(pe, h, obj0); }
        else pe_send_soft_reset(pe);
        break;
    case PE_WAIT_REQ:
        if (!ext && ndo == 1u && t == PD_D_REQUEST) pe_negotiate(pe, obj0);
        else pe_send_soft_reset(pe);
        break;
    case PE_READY: case PE_WAIT_NEW_CAPS:
        pe_idle_rx(pe, h, obj0);
        break;
    case PE_NOTSUP_WAIT:
        set_state(pe, pe->ret_state); pe_idle_rx(pe, h, obj0);
        break;
    case PE_TRANS_WAIT: case PE_TRANS_PWR: case PE_TX_PSRDY:
        pe_hard_reset(pe, PD_ERR_TRANS_MSG);
        break;
    case PE_TX_ACCEPT: case PE_TX_REJECT: case PE_TX_NOTSUP:
        pe_send_soft_reset(pe);
        break;
    case PE_SR_WAIT_ACCEPT:
        if (ctrl && t == PD_C_ACCEPT) pe_send_caps(pe);
        else pe_hard_reset(pe, PD_ERR_SR_FAIL);
        break;
    case PE_SEND_SOFT_RESET: case PE_SOFT_RESET_RX:
        pe_hard_reset(pe, PD_ERR_SR_FAIL);
        break;
    default:                                                        /* Discovery etc. */
        pe->st.ignored++;
        break;
    }
}

static void pe_tx_done(pd_port_t *pe, uint8_t ok)
{
    switch (pe->state) {
    case PE_SEND_CAPS:
        if (ok) {
            pe->caps_cnt = 0u; pe->hr_cnt = 0u; pe->no_resp = 0u; pe->no_resp_fired = 0u;
            pe->pd_connected = 1u; pe->ever_connected = 1u;
            set_state(pe, PE_WAIT_REQ); pe->timer = PD_T_SENDER_RESPONSE;
        } else if (pe->pd_connected) {
            pe_send_soft_reset(pe);
        } else {
            set_state(pe, PE_DISCOVERY); pe->timer = PD_T_TYPEC_SEND_SOURCE_CAP;
        }
        break;
    case PE_TX_ACCEPT:
        if (ok) { pe->st.accept++; pe->accept_ok = 1u; set_state(pe, PE_TRANS_WAIT); pe->timer = PD_T_SRC_TRANSITION; }
        else pe_send_soft_reset(pe);
        break;
    case PE_TX_PSRDY:
        if (ok) {
            pe->st.psrdy++; pe->explicit_contract = 1u;
            pe->contract_mv = pe->req_mv; pe->contract_pos = pe->req_pos; pe->contract_rdo = pe->req_rdo;
            set_state(pe, PE_READY);
        } else pe_hard_reset(pe, PD_ERR_PSRDY_FAIL);
        break;
    case PE_TX_REJECT: case PE_TX_NOTSUP:
        if (ok) set_state(pe, pe->ret_state); else pe_send_soft_reset(pe);
        break;
    case PE_SEND_SOFT_RESET:
        if (ok) { set_state(pe, PE_SR_WAIT_ACCEPT); pe->timer = PD_T_SENDER_RESPONSE; }
        else pe_hard_reset(pe, PD_ERR_SR_FAIL);
        break;
    case PE_SOFT_RESET_RX:
        if (ok) pe_send_caps(pe); else pe_hard_reset(pe, PD_ERR_SR_FAIL);
        break;
    default:
        break;
    }
}

static void pe_start(pd_port_t *pe, const pd_cfg_t *c)
{
    pe->rev_cfg = c->rev == 2u ? PD_REV20 : PD_REV30;
    pe->rev = pe->rev_cfg; pe->rev_locked = 0u;
    pe->pdo[0] = PD_PDO_5V3A; pe->pdo[1] = PD_PDO_9V3A; pe->pdo[2] = PD_PDO_15V3A; pe->pdo[3] = PD_PDO_20V3A;
    pe->pdo_n = c->max_mv >= 20000u ? 4u : (c->max_mv >= 15000u ? 3u : (c->max_mv >= 9000u ? 2u : 1u));   /* v14 */
    pe->hr_max = (c->hr_max >= 1u && c->hr_max <= 20u) ? c->hr_max : 5u;
    pe->caps_cnt = 0u; pe->hr_cnt = 0u; pe->hr_total = 0u; pe->pd_connected = 0u; pe->ever_connected = 0u;
    pe->explicit_contract = 0u; pe->contract_mv = 0u; pe->contract_pos = 0u; pe->contract_rdo = 0u;
    pe->req_pos = 0u; pe->req_mv = 5000u; pe->req_rdo = 0u; pe->rdo_last = 0u;
    pe->no_resp = 0u; pe->no_resp_fired = 0u; pe->accept_ok = 0u; pe->erecov_req = 0u;
    pe->pwr_req_mv = 5000u; pe->st.err = 0u;
    prl_reset(pe);
    pe_send_caps(pe);                                               /* VBUS is at vSafe5V when started: first caps well inside tFirstSourceCap */
}
static void pe_stop(pd_port_t *pe)
{
    pe->accept_ok = 0u; pe->explicit_contract = 0u; pe->erecov_req = 0u;
    prl_reset(pe);
    set_state(pe, PE_OFF);
}

void pd_init(pd_port_t *pe, uint8_t port)
{
    uint8_t *b = (uint8_t *)pe;
    for (uint32_t i = 0u; i < sizeof(*pe); i++) b[i] = 0u;
    pe->port = port; pe->rx_id = -1; pe->pwr_req_mv = 5000u;
}

void pd_ev(pd_port_t *pe, uint8_t ev, const uint8_t *b, uint32_t len)
{
    if (pe->state == PE_OFF) return;
    switch (ev) {
    case PD_EV_TX_SENT:
        if (pe->tx_state == PRL_WAIT_PHY) { pe->tx_state = PRL_WAIT_CRC; pe->crc_timer = PD_T_RECEIVE; }
        break;
    case PD_EV_TX_DISC: case PD_EV_TX_ABORT:
        if (pe->tx_state == PRL_WAIT_PHY) pe->tx_state = PRL_RETRY_DUE;   /* retried at the next tick, unless a received message discards it first */
        break;
    case PD_EV_HR_RX:
        if (pe->state == PE_ERECOV) break;
        pe->st.hr_rx++; pe->hr_total++;
        pe->accept_ok = 0u; pe->explicit_contract = 0u; pe->contract_mv = 0u; pe->contract_pos = 0u;
        prl_reset(pe);
        set_state(pe, PE_HARD_RESET_WAIT); pe->timer = PD_T_PS_HARD_RESET;
        pe->no_resp = PD_T_NO_RESPONSE; pe->no_resp_fired = 0u;
        PD_BARRIER();
        pe->hr_req_seq = pe->hr_req_seq + 1u;                        /* v13: as pe_hard_reset(): the main loop starts the vSafe0V cycle at once */
        break;
    case PD_EV_HR_SENT: case PD_EV_HR_DISC:
        if (ev == PD_EV_HR_DISC) pe->st.err |= PD_ERR_HR_DISC;
        if (pe->state == PE_HARD_RESET_TX) { set_state(pe, PE_HARD_RESET_WAIT); pe->timer = PD_T_PS_HARD_RESET; }
        break;
    case PD_EV_RX: {
        if (!pd_responsive(pe->state)) break;
        int n = pd_msg_len(b, len);
        if (n < 0) { pe->st.rx_bad++; break; }
        uint16_t h = (uint16_t)(b[0] | ((uint16_t)b[1] << 8));
        pe->last_rx_hdr = h; pe->st.rx++;
        if (!PD_HDR_EXT(h) && PD_HDR_NDO(h) == 0u && PD_HDR_TYPE(h) == PD_C_GOODCRC) {
            if ((pe->tx_state == PRL_WAIT_CRC || pe->tx_state == PRL_WAIT_PHY) && PD_HDR_ID(h) == pe->tx_id) {
                pe->tx_state = PRL_IDLE; pe->tx_id = (uint8_t)((pe->tx_id + 1u) & 7u); pe->st.tx_ok++;
                pe_tx_done(pe, 1u);
            } else pe->st.gcrc_stray++;
            break;
        }
        uint8_t sr = (uint8_t)(!PD_HDR_EXT(h) && PD_HDR_NDO(h) == 0u && PD_HDR_TYPE(h) == PD_C_SOFT_RESET);
        if (sr) prl_reset(pe);
        else if ((int8_t)PD_HDR_ID(h) == pe->rx_id) { pe->st.dup++; break; }   /* retransmission: GoodCRC already sent by the PHY */
        else if (pe->tx_state != PRL_IDLE) {                        /* incoming message discards our pending transmission */
            pe->tx_state = PRL_IDLE; pe->tx_id = (uint8_t)((pe->tx_id + 1u) & 7u); pe->st.tx_disc++;
            pd_hal_tx_cancel(pe->port);
        }
        pe->rx_id = (int8_t)PD_HDR_ID(h);
        uint32_t o0 = 0u;
        if (n >= 6) o0 = (uint32_t)b[2] | ((uint32_t)b[3] << 8) | ((uint32_t)b[4] << 16) | ((uint32_t)b[5] << 24);
        pe_rx(pe, h, o0);
        break; }
    default: break;
    }
}

void pd_tick(pd_port_t *pe)
{
    /* mailbox from the main loop */
    if (!pe->m_run) { if (pe->state != PE_OFF) pe_stop(pe); }
    else if (pe->m_run_gen != pe->run_gen_seen) {
        pe->run_gen_seen = pe->m_run_gen;
        PD_BARRIER();
        pd_cfg_t c;
        c.rev = pe->m_cfg.rev; c.hr_max = pe->m_cfg.hr_max; c.max_mv = pe->m_cfg.max_mv;
        if (pe->state != PE_OFF) pe_stop(pe);
        pe->caps_gen_seen = pe->m_caps_gen;                        /* pe_start() offers m_cfg.max_mv already */
        pe_start(pe, &c);
    }
    if (pe->state == PE_OFF) return;
    if (pe->m_caps_gen != pe->caps_gen_seen) {                      /* v20: live change of the PDO ceiling (pd.max_mv) */
        uint8_t s = pe->state;
        uint16_t mv = pe->m_cfg.max_mv;
        uint8_t n = mv >= 20000u ? 4u : (mv >= 15000u ? 3u : (mv >= 9000u ? 2u : 1u));
        if (s == PE_DISABLED || s == PE_ERECOV) pe->caps_gen_seen = pe->m_caps_gen;                      /* non-PD sink / recovery: leave the 5 V output alone */
        else if (s == PE_DISCOVERY || s == PE_WAIT_NEW_CAPS) { pe->caps_gen_seen = pe->m_caps_gen; pe->pdo_n = n; }   /* no contract yet: the next periodic Source_Capabilities carries it */
        else if (s == PE_READY && pe->tx_state == PRL_IDLE) {       /* PE_SRC_Ready: Source_Capabilities may be sent at any time (R3.x 8.3.3.2); the sink answers with a Request */
            pe->caps_gen_seen = pe->m_caps_gen; pe->pdo_n = n; pe->caps_cnt = 0u;
            pe_send_caps(pe);
        }                                                           /* any other state: stays pending until PE_READY */
    }
    if (pe->state == PE_TRANS_PWR && pe->m_pwr_done_seq == pe->pwr_req_seq) {
        pe->accept_ok = 0u;                                         /* the HV REF gate (9 / 15 / 20 V) closes before PS_RDY goes out */
        set_state(pe, PE_TX_PSRDY);
        prl_ctrl(pe, PD_C_PS_RDY);
    }
    if (pe->state == PE_TRANS_DEFAULT && pe->m_hr_done_seq == pe->hr_req_seq) {
        if (pe->hr_total >= pe->hr_max) pe_disabled(pe, PD_ERR_HR_GUARD);
        else { pe->caps_cnt = 0u; pe_send_caps(pe); }
    }
    /* protocol layer timers */
    if (pe->tx_state == PRL_RETRY_DUE) prl_attempt_failed(pe);
    else if ((pe->tx_state == PRL_WAIT_CRC || pe->tx_state == PRL_WAIT_PHY) && pe->crc_timer && --pe->crc_timer == 0u) {
        if (pe->tx_state == PRL_WAIT_PHY) pe->st.err |= PD_ERR_PHY_GUARD;
        prl_attempt_failed(pe);
    }
    /* NoResponseTimer */
    if (pe->no_resp && --pe->no_resp == 0u) { pe->no_resp_fired = 1u; pe->st.err |= PD_ERR_NO_RESPONSE; }
    if (pe->state == PE_DISCOVERY && pe->no_resp_fired) {
        pe->no_resp_fired = 0u;
        if (pe->hr_cnt <= PD_N_HARD_RESET_COUNT) pe_hard_reset(pe, PD_ERR_NO_RESPONSE);
        else if (pe->ever_connected) pe_erecov(pe);
        else pe_disabled(pe, PD_ERR_NO_RESPONSE);
        return;
    }
    /* policy engine timer */
    if (pe->timer == 0u) return;
    if (--pe->timer != 0u) return;
    switch (pe->state) {
    case PE_DISCOVERY:
        if (pe->caps_cnt > PD_N_CAPS_COUNT) pe_disabled(pe, PD_ERR_CAPS_DONE);
        else pe_send_caps(pe);
        break;
    case PE_WAIT_REQ:       pe_hard_reset(pe, PD_ERR_SENDER_RESP); break;
    case PE_SR_WAIT_ACCEPT: pe_hard_reset(pe, PD_ERR_SR_FAIL); break;
    case PE_TRANS_WAIT:
        pe->pwr_req_mv = pe->req_mv;
        PD_BARRIER();
        pe->pwr_req_seq = pe->pwr_req_seq + 1u;
        set_state(pe, PE_TRANS_PWR); pe->timer = PD_T_PWR_LIMIT;
        break;
    case PE_TRANS_PWR:      pe_hard_reset(pe, PD_ERR_PWR_TIMEOUT); break;
    case PE_HARD_RESET_TX:  set_state(pe, PE_HARD_RESET_WAIT); pe->timer = PD_T_PS_HARD_RESET; break;   /* tHardResetComplete: continue as if sent */
    case PE_HARD_RESET_WAIT:
        pe->pd_connected = 0u; pe->rev = pe->rev_cfg; pe->rev_locked = 0u;
        pe->pwr_req_mv = 5000u;
        set_state(pe, PE_TRANS_DEFAULT);                             /* v13: hr_req_seq was already raised when the Hard Reset started */
        break;
    case PE_NOTSUP_WAIT:    pe_reply(pe, PD_C_NOT_SUPPORTED, PE_TX_NOTSUP, pe->ret_state); break;
    default: break;
    }
}
