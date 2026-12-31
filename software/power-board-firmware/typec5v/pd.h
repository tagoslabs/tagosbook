/* USB PD source core for the TagosBook power board (firmware typec5v v12; v14: Fixed 15 V / 20 V PDOs).
 * Protocol layer (MessageID, duplicate detection, GoodCRC wait, retries) and Source Policy Engine.
 * Pure C, no hardware access: compiled unchanged for the STM32G0B1 target and for the host unit tests
 * (test/test_pd.c).  The hardware side is behind four pd_hal_* functions (pd_phy.c on the target).
 *
 * Execution model (target):  everything in this file runs at ONE interrupt level (TIM7 10 kHz tick,
 * priority 1), so it is never reentrant.  The UCPD interrupt (priority 0) only moves bytes, answers
 * GoodCRC and queues events (pd_phy.c).  The main loop never calls into the state machine: it writes
 * the mailbox fields (m_*) and reads pwr_req_* / hr_req_seq / erecov_req.
 *
 * References: USB PD R3.3 V1.0 (2026-10): Table 6.1/6.2 header, Table 6.5 control types, Table 6.6 data types,
 * Table 6.8/6.10 Fixed Supply PDO (source), Table 6.19 Fixed RDO, Table 7.10 timers, Table 7.12 counters, §8.3.3.2 Source PE.
 */
#ifndef PD_H
#define PD_H
#include <stdint.h>

/* ---- time base: one tick = 100 us ---- */
#define PD_TICK_US                    100u
#define PD_T_RECEIVE                  10u     /* tReceive 0.9..1.1 ms (CRCReceiveTimer)                     */
#define PD_T_PHY_GUARD                50u     /* own guard: PHY never reported the end of a TX (5 ms)        */
#define PD_T_SENDER_RESPONSE          300u    /* tSenderResponse 27..50 ms (R3.3; R3.0/3.1: 24..30)          */
#define PD_T_TYPEC_SEND_SOURCE_CAP    1500u   /* tTypeCSendSourceCap 100..200 ms                             */
#define PD_T_SRC_TRANSITION           300u    /* tSrcTransition: >= 25 ms after Accept GoodCRC (R3.0: 25..35)  */
#define PD_T_PWR_LIMIT                2800u   /* own: power stage must report within 280 ms; tSrcTransition
                                                 30 + 280 = 310 ms < tSrcTransReq 325 ms (Accept -> PS_RDY)   */
#define PD_T_PS_HARD_RESET            300u    /* tPSHardReset 25..35 ms                                      */
#define PD_T_HARD_RESET_COMPLETE      45u     /* tHardResetComplete 4..5 ms                                  */
#define PD_T_NO_RESPONSE              50000u  /* tNoResponse 4.5..5.5 s                                      */
#define PD_T_CHUNKING_NOT_SUPPORTED   450u    /* tChunkingNotSupported 40..50 ms                             */
#define PD_N_CAPS_COUNT               50u     /* nCapsCount                                                  */
#define PD_N_HARD_RESET_COUNT         2u      /* nHardResetCount                                             */
#define PD_N_RETRY_REV30              2u      /* nRetryCount (PD 3.x)                                        */
#define PD_N_RETRY_REV20              3u      /* nRetryCount (PD 2.0)                                        */

/* ---- header (Table 6.1/6.2) ---- */
#define PD_REV20 1u                           /* Specification Revision field 01b */
#define PD_REV30 2u                           /* 10b */
#define PD_HDR_TYPE(h)  ((uint8_t)((h) & 0x1Fu))
#define PD_HDR_DROLE(h) ((uint8_t)(((h) >> 5) & 1u))
#define PD_HDR_REV(h)   ((uint8_t)(((h) >> 6) & 3u))
#define PD_HDR_PROLE(h) ((uint8_t)(((h) >> 8) & 1u))
#define PD_HDR_ID(h)    ((uint8_t)(((h) >> 9) & 7u))
#define PD_HDR_NDO(h)   ((uint8_t)(((h) >> 12) & 7u))
#define PD_HDR_EXT(h)   ((uint8_t)(((h) >> 15) & 1u))

enum { PD_C_GOODCRC = 1, PD_C_GOTOMIN = 2, PD_C_ACCEPT = 3, PD_C_REJECT = 4, PD_C_PING = 5, PD_C_PS_RDY = 6,
       PD_C_GET_SOURCE_CAP = 7, PD_C_GET_SINK_CAP = 8, PD_C_WAIT = 12, PD_C_SOFT_RESET = 13, PD_C_NOT_SUPPORTED = 16 };
enum { PD_D_SOURCE_CAP = 1, PD_D_REQUEST = 2, PD_D_BIST = 3, PD_D_SINK_CAP = 4, PD_D_VDM = 15 };

/* ---- PDOs (Table 6.8/6.10): Fixed, all flag bits 29..20 = 0, peak current 00b ---- */
#define PD_PDO_5V3A  0x0001912Cu              /* 100 x 50 mV = 5.00 V, 300 x 10 mA = 3.00 A */
#define PD_PDO_9V3A  0x0002D12Cu              /* 180 x 50 mV = 9.00 V, 300 x 10 mA = 3.00 A */
#define PD_PDO_15V3A 0x0004B12Cu              /* v14: 300 x 50 mV = 15.00 V, 300 x 10 mA = 3.00 A (object position 3) */
#define PD_PDO_20V3A 0x0006412Cu              /* v14: 400 x 50 mV = 20.00 V, 300 x 10 mA = 3.00 A (object position 4) */
#define PD_PDO_MAX   4u                       /* v14: at most 4 PDOs (5 / 9 / 15 / 20 V); PD R3.x 10.2.3 source power rules:
                                                 27 W = 5 V + 9 V, 45 W = + 15 V, 60 W = + 20 V, every one at 3 A */

/* ---- policy engine states (numbers are what the RAM dump shows) ---- */
enum { PE_OFF = 0, PE_SEND_CAPS = 1, PE_DISCOVERY = 2, PE_WAIT_REQ = 3, PE_TX_ACCEPT = 4, PE_TRANS_WAIT = 5,
       PE_TRANS_PWR = 6, PE_TX_PSRDY = 7, PE_READY = 8, PE_TX_REJECT = 9, PE_WAIT_NEW_CAPS = 10,
       PE_SEND_SOFT_RESET = 11, PE_SR_WAIT_ACCEPT = 12, PE_SOFT_RESET_RX = 13, PE_HARD_RESET_TX = 14,
       PE_HARD_RESET_WAIT = 15, PE_TRANS_DEFAULT = 16, PE_DISABLED = 17, PE_TX_NOTSUP = 18, PE_ERECOV = 19,
       PE_NOTSUP_WAIT = 20, PE_N_STATES = 21 };

/* ---- events from the PHY ---- */
enum { PD_EV_RX = 1, PD_EV_TX_SENT = 2, PD_EV_TX_DISC = 3, PD_EV_TX_ABORT = 4, PD_EV_HR_RX = 5, PD_EV_HR_SENT = 6, PD_EV_HR_DISC = 7 };

/* protocol layer TX state */
enum { PRL_IDLE = 0, PRL_WAIT_PHY = 1, PRL_WAIT_CRC = 2, PRL_RETRY_DUE = 3 };

/* err bits (sticky per attach) */
#define PD_ERR_DROLE        0x0001u  /* message with DataRole = DFP from the partner -> ErrorRecovery (§6.2.1.1.6) */
#define PD_ERR_SENDER_RESP  0x0002u  /* no Request within tSenderResponse -> Hard Reset */
#define PD_ERR_PWR_TIMEOUT  0x0004u  /* power stage did not report in PD_T_PWR_LIMIT -> Hard Reset */
#define PD_ERR_PSRDY_FAIL   0x0008u  /* PS_RDY not GoodCRC'd -> Hard Reset */
#define PD_ERR_TRANS_MSG    0x0010u  /* message received during the power transition -> Hard Reset */
#define PD_ERR_SR_FAIL      0x0020u  /* soft reset failed -> Hard Reset */
#define PD_ERR_HR_GUARD     0x0040u  /* hard resets this attach >= hr_max -> Disabled (stays 5 V) */
#define PD_ERR_CAPS_DONE    0x0080u  /* nCapsCount exhausted, no PD sink -> Disabled (stays 5 V) */
#define PD_ERR_NO_RESPONSE  0x0100u  /* NoResponseTimer expired */
#define PD_ERR_PROTO        0x0200u  /* protocol error -> Soft_Reset sent */
#define PD_ERR_PHY_GUARD    0x0400u  /* PHY did not report the end of a TX within 5 ms */
#define PD_ERR_HR_DISC      0x0800u  /* UCPD reported Hard Reset discarded */

typedef struct {
    uint32_t rx, rx_bad, dup, tx, tx_ok, tx_fail, retry, tx_disc, gcrc_stray, caps, req, accept, reject,
             psrdy, notsup, sr_tx, sr_rx, hr_tx, hr_rx, erecov, ignored, err;
} pd_stats_t;                                   /* 22 words, cumulative since boot (err: since attach) */

typedef struct {
    uint8_t  rev;                               /* 2 or 3 */
    uint8_t  hr_max;                            /* hard resets per attach before Disabled, 1..20 */
    uint16_t max_mv;                            /* PDOs offered: >= 20000: 5/9/15/20 V; >= 15000: 5/9/15 V; >= 9000: 5/9 V; else only 5 V */
} pd_cfg_t;

typedef struct {
    uint8_t  port;
    /* policy engine */
    volatile uint8_t state;
    uint8_t  ret_state, rev, rev_cfg, rev_locked, pdo_n, hr_max;
    uint8_t  caps_cnt, hr_cnt, hr_total, pd_connected, ever_connected, explicit_contract, no_resp_fired, _pad0;
    uint32_t timer, no_resp;
    uint32_t pdo[PD_PDO_MAX];
    uint32_t req_rdo, rdo_last, contract_rdo;
    uint16_t req_mv, contract_mv;
    uint8_t  req_pos, contract_pos, _pad1[2];
    /* power interface: written by the PE, read by the main loop */
    volatile uint8_t  accept_ok;                /* Accept for req_mv was GoodCRC'd; cleared at PS_RDY, resets, stop */
    volatile uint8_t  erecov_req;
    uint8_t  _pad2[2];
    volatile uint32_t pwr_req_mv, pwr_req_seq;  /* new target voltage, bumped tSrcTransition after the Accept */
    volatile uint32_t hr_req_seq;               /* bumped when VBUS must go vSafe0V -> vSafe5V */
    /* mailbox: written by the main loop, consumed in pd_tick */
    volatile uint32_t m_run, m_run_gen, m_pwr_done_seq, m_hr_done_seq;
    pd_cfg_t m_cfg;
    uint32_t run_gen_seen;
    volatile uint32_t m_caps_gen;               /* v20: main loop asks for a new Source_Capabilities with m_cfg.max_mv (pd_cmd_recap) */
    uint32_t caps_gen_seen;
    /* protocol layer */
    uint8_t  tx_state, tx_id, tx_retry, tx_len;
    int8_t   rx_id; uint8_t _pad3[3];
    uint32_t crc_timer;
    uint8_t  tx_buf[32];
    uint16_t last_rx_hdr, last_tx_hdr;
    pd_stats_t st;
} pd_port_t;

/* pure helpers */
uint16_t pd_hdr(uint8_t type, uint8_t ndo, uint8_t id, uint8_t rev);
int      pd_msg_len(const uint8_t *b, uint32_t len);      /* bytes of header+objects, or -1 if malformed (len may include the 4 CRC bytes) */
uint16_t pd_goodcrc_hdr(uint16_t rx_hdr);
uint8_t  pd_rdo_check(uint32_t rdo, const uint32_t *pdo, uint8_t pdo_n);   /* object position 1..pdo_n if valid, 0 = Reject */
uint32_t pd_pdo_mv(uint32_t pdo);
uint32_t pd_pdo_ma(uint32_t pdo);

/* state machine (call only from the single PD interrupt level / host test thread) */
void pd_init(pd_port_t *pe, uint8_t port);
void pd_ev(pd_port_t *pe, uint8_t ev, const uint8_t *buf, uint32_t len);
void pd_tick(pd_port_t *pe);
uint8_t pd_responsive(uint8_t state);

/* main-loop side (mailbox writes / reads, no state machine code) */
void pd_cmd_start(pd_port_t *pe, const pd_cfg_t *cfg);
void pd_cmd_stop(pd_port_t *pe);
void pd_cmd_recap(pd_port_t *pe, uint32_t max_mv);       /* v20: new PDO ceiling while running: sent as a fresh Source_Capabilities from PE_READY, ignored in DISABLED / ERECOV */
void pd_cmd_power_done(pd_port_t *pe, uint32_t seq);
void pd_cmd_hr_done(pd_port_t *pe, uint32_t seq);
uint32_t pd_hv_mv(const pd_port_t *pe);                  /* v14: 9000 / 15000 / 20000 only while an Accepted Request for that PDO is being
                                                            executed (TRANS_PWR, Accept GoodCRC'd, tSrcTransition elapsed), else 0 */
uint8_t pd_hv_allowed(const pd_port_t *pe);              /* pd_hv_mv(pe) != 0 */

/* HAL, implemented by pd_phy.c (target) or the test harness */
void pd_hal_tx(uint8_t port, const uint8_t *buf, uint8_t len);
void pd_hal_tx_cancel(uint8_t port);
void pd_hal_hard_reset(uint8_t port);
void pd_hal_responsive(uint8_t port, uint8_t on);
#endif
