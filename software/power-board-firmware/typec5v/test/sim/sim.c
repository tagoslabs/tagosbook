/* See sim.h.  Time base: ns, advanced 1 us per SysTick read (a main-loop busy wait iteration is ~1.25 us at 16 MHz) and by the
 * modelled ISR cost.  Every access to a peripheral through its instance macro first lets the hardware catch up (sync), then
 * dispatches pending interrupts that the current priority / PRIMASK allow (Cortex-M0+ NVIC semantics, preemption by priority). */
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <unistd.h>
#include <math.h>
#include "stm32g0xx.h"
#include "sim.h"

sim_params_t SP;
sink_obs_t SKA, SKB;   /* v24: SKA = the primary sink (SP.sink_port), SKB = the optional second PD sink (SP.sink2_en) on the other port; SK is the pointer-selected one (sim.h) */
sink_obs_t *sim_sk_cur = &SKA;
int sim_sink2;
refw_t ref_log[512]; uint32_t ref_log_n;
void (*sim_tick_cb)(void);
void (*sim_end_cb)(void);
uint64_t sim_end_us;
long sim_checks, sim_fails;
double sim_inject_hv_limit;                           /* v22: > 0: VBUS up to this many volts is the injected stimulus (gain error), not a failure of the 5.6 V rule */
int sim_ref_lenient;                                   /* v21: tolerate REF raises after the sink lost VBUS (firmware did not know yet: fast_flg 0) */

extern volatile uint8_t g[];   /* main.c's RAM block (pd_state_t), accessed by offset like openocd mdw/mww */

static uint64_t now_ns;
#define BIT_NS 3333ull         /* 300 kbit/s BMC */
uint64_t sim_us(void) { return now_ns / 1000ull; }

void sim_fail(const char *fmt, ...)
{
    sim_fails++;
    if (sim_fails <= 8) {
        va_list ap; va_start(ap, fmt);
        fprintf(stderr, "    FAIL t=%.3f ms: ", now_ns / 1e6);
        vfprintf(stderr, fmt, ap); fputc('\n', stderr);
        va_end(ap);
    }
}
void sim_check(int ok, const char *fmt, ...)
{
    sim_checks++;
    if (ok) return;
    sim_fails++;
    if (sim_fails <= 8) {
        va_list ap; va_start(ap, fmt);
        fprintf(stderr, "    FAIL t=%.3f ms: ", now_ns / 1e6);
        vfprintf(stderr, fmt, ap); fputc('\n', stderr);
        va_end(ap);
    }
}
#define TR(...) do { if (SP.trace) { fprintf(stderr, "[%10.3f] ", now_ns / 1e6); fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); } } while (0)

uint32_t ram_r32(uint32_t off) { uint32_t v; memcpy(&v, (const void *)(g + off), 4); return v; }
void ram_w32(uint32_t off, uint32_t v) { memcpy((void *)(g + off), &v, 4); }

/* ---------------- trace hash (v11 vs v12 differential) ---------------- */
static uint64_t th = 1469598103934665603ull, tn;
static uint64_t th_nt = 1469598103934665603ull;
static void th_add(uint64_t v) { for (int i = 0; i < 8; i++) { th ^= (v >> (8 * i)) & 0xFFu; th *= 1099511628211ull; } }
static void thn_add(uint64_t v) { for (int i = 0; i < 8; i++) { th_nt ^= (v >> (8 * i)) & 0xFFu; th_nt *= 1099511628211ull; } }
/* v23: per-device event streams. The main loop is no longer one blocking sequence (non-blocking port jobs, TS1 / NTC / die-temperature sampling take bus and CPU time), so the global order of events of different devices
 * (and the number of 100 ms polls inside a fixed window) legitimately differs from v11. What must stay identical is, for every device, the sequence of commands it receives: I2C writes per slave address, TCPP02 / TPS55289
 * register writes, GPIO output / mode changes per bank, gate events. I2C reads (polls) are left out of the streams. */
#define NSTRM 64
static uint64_t st_key[NSTRM], st_h[NSTRM], st_cnt[NSTRM]; static int st_n;
static void strm_add(uint64_t key, uint64_t a, uint64_t b)
{
    int i = 0;
    while (i < st_n && st_key[i] != key) i++;
    if (i == st_n) { if (st_n == NSTRM) return; st_key[st_n] = key; st_h[st_n] = 1469598103934665603ull; st_cnt[st_n] = 0; st_n++; }
    uint64_t v[2] = { a, b };
    for (int k = 0; k < 2; k++) for (int j = 0; j < 8; j++) { st_h[i] ^= (v[k] >> (8 * j)) & 0xFFu; st_h[i] *= 1099511628211ull; }
    st_cnt[i]++;
}
uint64_t sim_trace_hash_streams(void)
{
    uint64_t r = 0;
    for (int i = 0; i < st_n; i++) { uint64_t x = st_h[i] ^ (st_key[i] * 0x9E3779B97F4A7C15ull); x ^= x >> 29; x *= 0xBF58476D1CE4E5B9ull; x ^= x >> 32; r += x; }
    return r;
}
void sim_trace_streams_dump(void) { for (int i = 0; i < st_n; i++) fprintf(stderr, "STREAM key %llx n %llu hash %016llx\n", (unsigned long long)st_key[i], (unsigned long long)st_cnt[i], (unsigned long long)st_h[i]); }
static void trace_ev(uint32_t kind, uint64_t a, uint64_t b) {
    /* I2C reads left out of streams. v15+: BQ76920 0x08 SYS_CTRL2/CELLBAL not in the v11 stream. v26: BQ25756 0x6B. v34: INA226 0x40. v35: CH224Q 0x22 / 0x23. */
    int skip_strm = ((kind == 0x40u || kind == 0x41u) && (a & 1u))
        || (kind == 0x41u && ((a >> 8) == 0x08u || (a >> 8) == 0x6Bu || (a >> 8) == 0x40u || (a >> 8) == 0x22u || (a >> 8) == 0x23u))
        || (kind == 0x49u && (a == 0x08u || a == 0x6Bu || a == 0x40u || a == 0x22u || a == 0x23u));
    if (!skip_strm) strm_add((kind >= 0x40u && kind < 0x50u) ? ((uint64_t)kind << 16) | (a >> 8) : kind, a, b);
    if (getenv("SIM_EVLOG")) fprintf(stderr, "EV %u %llx %llx t=%llu\n", kind, (unsigned long long)a, (unsigned long long)b, (unsigned long long)(now_ns / 1000ull));
    th_add(kind); thn_add(kind); thn_add(a); thn_add(b); th_add(now_ns / 1000ull); th_add(a); th_add(b); tn++;
}
uint64_t sim_trace_hash(void) { return th; }
/* v13: same trace without the timestamps (single-channel ADC reads take the real conversion time, so events move by a few us) */
uint64_t sim_trace_hash_notime(void) { return th_nt; }
uint64_t sim_trace_n(void) { return tn; }

/* ---------------- peripherals in host RAM ---------------- */
static GPIO_TypeDef gpio[6]; static uint32_t odr_last[6], moder_last[6];
uint32_t sim_pd1_saw_out_low;
/* v27: ordered log of PC0 (CHG_CE_MCU) edges and BQ76920 SYS_CTRL2 traffic (see sim.h sim_chg_ev) */
sim_chgev_t sim_chg_ev[SIM_CHGEV_MAX]; int sim_chg_n; static uint32_t pc0_prev = 0xFFFFFFFFu;
static void chgev(int ev, uint8_t v) { if (sim_chg_n < SIM_CHGEV_MAX) { sim_chg_ev[sim_chg_n].ev = ev; sim_chg_ev[sim_chg_n].v = v; sim_chg_ev[sim_chg_n].t_ns = now_ns; sim_chg_n++; } }
static ADC_Common_TypeDef adc_common;
uint16_t sim_otp_ts_cal1 = 1038, sim_otp_ts_cal2 = 1381, sim_otp_vrefint_cal = 1655;
int sim_aux_att;
static uint64_t ntc_bias_t0; static int ntc_bias_prev;
uint32_t sim_ntc_nobias, sim_ntc_reads, sim_ts_reads_off;
uint64_t sim_ntc_bias_age_min_us = ~0ull;
static RCC_TypeDef rcc; static I2C_TypeDef i2c[2]; static ADC_TypeDef adc; static UCPD_TypeDef ucpd[2];
static SYSCFG_TypeDef syscfg; static TIM_TypeDef tim7; static TIM_TypeDef tim3; static USART_TypeDef usart1; static IWDG_TypeDef iwdg; static SysTick_Type systick;
static int sim_btn_pressed;
static char sim_uart_rx[128]; static uint32_t sim_uart_rx_n, sim_uart_rx_i;
static char sim_uart_tx[12288]; static uint32_t sim_uart_tx_n;
void sim_btn_set(int pressed) { sim_btn_pressed = pressed ? 1 : 0; }
void sim_uart_rx_str(const char *s) { sim_uart_rx_n = 0; sim_uart_rx_i = 0; while (s && *s && sim_uart_rx_n + 1u < sizeof sim_uart_rx) sim_uart_rx[sim_uart_rx_n++] = *s++; }
const char *sim_uart_tx_buf(void) { sim_uart_tx[sim_uart_tx_n < sizeof sim_uart_tx ? sim_uart_tx_n : sizeof sim_uart_tx - 1u] = 0; return sim_uart_tx; }
uint32_t sim_uart_tx_len(void) { return sim_uart_tx_n; }

/* ---------------- NVIC ---------------- */
static int nvic_en[32], irq_act[32]; static uint32_t nvic_pr[32]; static uint32_t primask; static uint32_t cur_prio = 256;
void sim_nvic_enable(int irq) { nvic_en[irq & 31] = 1; }
void sim_nvic_disable(int irq) { nvic_en[irq & 31] = 0; }
void sim_nvic_prio(int irq, uint32_t p) { nvic_pr[irq & 31] = p & 3u; }
uint32_t sim_get_primask(void) { return primask; }
void sim_set_primask(uint32_t v) { primask = v & 1u; }
__attribute__((weak)) void USB_UCPD1_2_IRQHandler(void) { sim_fail("UCPD IRQ without handler"); }
__attribute__((weak)) void TIM7_LPTIM2_IRQHandler(void) { sim_fail("TIM7 IRQ without handler"); }

/* ---------------- board model state ---------------- */
typedef struct {
    /* TPS55289 */
    int en; uint64_t en_ns; uint8_t r[8]; int oe_prev;
    double vr, vt;            /* internal soft-start/slew reference, output node (V) */
    int ocp_now; uint8_t st_latch;
    uint32_t ref_committed;
    /* TCPP02 */
    uint8_t tc0; int ocp_latched; uint64_t over_ns; int over; int gate;
    int turn_on; uint64_t g_t0; double ig_over_us, ipk;   /* v18 inrush model: gate turn-on window (SP.inrush), time above the OCP threshold, peak current of the last close */
    double vb, i_path;        /* connector VBUS node, current through the TCPP02 switch */
} pm_t;
static pm_t pm[2];
static uint32_t ocp_trips[2];
double sim_inrush_peak_a[2];
static double vpack = 14.8, ipack;
static double pk_node;   /* v28: PACK_P node voltage of the SP.pk_model precharge / floating model (V) */
static uint64_t pchg_rise_ns; static int pchg_prev;
uint32_t sim_pchg_rises, sim_pchg_last_ms, sim_pchg_max_ms;   /* v28: PCHG_EN (PC9) rising edges, length of the last pulse, longest pulse (ms) */
uint64_t sim_pchg_rise_ns, sim_pchg_fall_ns; int sim_pchg_on;
static uint8_t bq[0x60];
uint8_t tc_r1_xor[2], tc_r2_xor[2];   /* v15 test injection: reg 1 / reg 2 bits flipped / set on read */
uint8_t bq_prot_stuck;               /* v15 test injection: PROTECT writes ignored */
uint8_t tps_st_force[2];             /* v16 test injection: STATUS bits 7..5 (SCP/OCP/OVP) forced into the TPS55289 STATUS read */
uint8_t tps_lim_log[2][16]; uint32_t tps_lim_n[2];   /* v16: every IOUT_LIMIT (reg 0x02) byte written, per TPS */
static uint64_t tim_next; static int tim_run; static uint32_t tim_missed;
static uint64_t hook_no;

/* ---------------- sink ---------------- */
enum { SK_OFF, SK_WAIT_VBUS, SK_WAIT_CAPS, SK_WAIT_ACCEPT, SK_TRANS, SK_READY, SK_SR_WAIT, SK_HR_WAIT, SK_DEAD };
typedef struct {
    int st, cc, rev_neg, tx_id, rx_id;
    int tx_busy, waiting_gcrc, retries, tx_type; uint8_t txb[32]; int txn; uint64_t gcrc_deadline;
    int q_has; uint8_t qb[32]; int qn; uint64_t q_at; int q_type;
    int g_has; uint8_t gb[2]; uint64_t g_at; int g_is_accept;
    int hr_pending; uint64_t hr_at;
    uint64_t timer; int req_mv, req_pos; uint32_t req_ma;
    int vbus_present; int hr_cnt; uint64_t hr_off_ns, hr_on_ns; int hr_phase;
    uint64_t hv_clear_ns; double v_at_clear; int hv_grace;
    uint64_t last_gsc_ns; uint64_t eop_ns, low_ns; int expect_id, raw;
} sink_t;
static sink_t ska, skb;
static sink_t *sk_p = &ska;
#define sk (*sk_p)
static int s2_port, s2_cc, s2_max;
/* v24: run code of the OTHER sink: swaps the active sink context (state, observations, port / CC / max voltage); every sim entry point that knows a port selects the owner of that port through sink_ctx() */
static void sink_swap(void)
{
    sk_p = (sk_p == &ska) ? &skb : &ska;
    sim_sk_cur = (sim_sk_cur == &SKA) ? &SKB : &SKA;
    int x;
    x = SP.sink_port; SP.sink_port = s2_port; s2_port = x;
    x = SP.sink_cc; SP.sink_cc = s2_cc; s2_cc = x;
    x = SP.sink_max_mv; SP.sink_max_mv = s2_max; s2_max = x;
}
/* make the sink that owns port p the active one; returns 1 when a swap was done (call sink_swap() again to restore) */
static int sink_ctx(int p)
{
    if (!sim_sink2) return 0;
    int owns = (SP.sink_port == p);
    if (owns) return 0;
    sink_swap();
    return 1;
}

/* ---------------- UCPD model ---------------- */
#define SENT 0xDEAD0000u
typedef struct {
    int tx_on, tx_hr, tx_n, tx_i, hold_v, tx_bad; uint8_t hold, tx_buf[64]; uint64_t tx_t0, tx_end;
    int rx_on, rx_hr, rx_n, rx_i, rx_acc, rx_ord, rx_bad; uint8_t rx_buf[64]; uint64_t rx_t0, rx_end; int rx_from_sink;
    uint32_t last_cr, last_cfg1, last_imr;
    int rxne_entry;
} um_t;
static um_t um[2];

static int aux_hr_ok[2];
static int line_busy(int p) { return um[p].tx_on || um[p].rx_on; }
static int ucpd_en(int p) { return (ucpd[p].CFG1 >> 31) & 1u; }
static int cc_closed(int p) { return (pm[p].tc0 & 0x30u) != 0u; }   /* TCPP02 Hibernate (PM = 00) opens the CC switches */
static int path_ok_cur(int p)
{
    if (!SK.att || SP.sink_port != p || !ucpd_en(p) || !cc_closed(p)) return 0;
    int sel = (ucpd[p].CR & (1u << 6)) ? 2 : 1;
    return sel == sk.cc;
}
static int path_ok(int p)
{
    if (path_ok_cur(p)) return 1;
    if (!sim_sink2) return 0;
    sink_swap(); int r = path_ok_cur(p); sink_swap();
    return r;
}

/* ---------------- PD helpers for the sink ---------------- */
static uint16_t hdr_sink(int type, int ndo, int id) { return (uint16_t)((type & 0x1F) | (((sk.rev_neg ? sk.rev_neg : SP.sink_rev) - 1) << 6) | ((id & 7) << 9) | ((ndo & 7) << 12)); }
static void sk_log(uint16_t code) { if (SK.log_n < 256) { SK.log[SK.log_n] = code; SK.log_t[SK.log_n] = now_ns / 1000ull; } SK.log_n++; }

static void ucpd_rx_start(int p, const uint8_t *b, int n, int hr)
{
    um_t *m = &um[p];
    m->rx_on = 1; m->rx_hr = hr; m->rx_n = n; m->rx_i = 0; m->rx_ord = 0; m->rx_acc = 0; m->rx_bad = 0; m->rx_t0 = now_ns;
    for (int i = 0; i < n && i < 64; i++) m->rx_buf[i] = b[i];
    m->rx_end = now_ns + (hr ? 89ull : (84ull + 10ull * (uint64_t)n + 45ull)) * BIT_NS;
}

static void sink_reset_pd(int st)
{
    sk.st = st; sk.tx_id = 0; sk.rx_id = -1; sk.tx_busy = 0; sk.waiting_gcrc = 0; sk.q_has = 0; sk.g_has = 0; sk.hr_pending = 0;
    sk.rev_neg = 0; SK.rev_neg = 0;
}
static void hv_clear(void)
{
    if (SK.hv_ok) TR("sink: %d mV permission cleared (state %d)", SK.hv_mv, sk.st);
    if (sk.st != SK_OFF && SK.hv_ok) { sk.hv_grace = 1; sk.hv_clear_ns = now_ns; sk.v_at_clear = pm[SP.sink_port].vb; }
    SK.hv_ok = 0; SK.hv_mv = 0;
}
static void sink_queue(const uint8_t *b, int n, int type, uint64_t at)
{
    if (sk.q_has || sk.tx_busy) { SK.proto_err++; TR("sink: queue busy, msg type %x dropped", type); return; }
    memcpy(sk.qb, b, (size_t)n); sk.qn = n; sk.q_has = 1; sk.q_at = at; sk.q_type = type;
}
static void sink_msg(int type, int data, const uint32_t *obj, int n, uint64_t at)
{
    uint8_t b[32]; uint16_t h = hdr_sink(type, n, 0);   /* MessageID patched at transmission */
    b[0] = (uint8_t)h; b[1] = (uint8_t)(h >> 8);
    for (int i = 0; i < n; i++) { b[2 + 4 * i] = (uint8_t)obj[i]; b[3 + 4 * i] = (uint8_t)(obj[i] >> 8); b[4 + 4 * i] = (uint8_t)(obj[i] >> 16); b[5 + 4 * i] = (uint8_t)(obj[i] >> 24); }
    sink_queue(b, 2 + 4 * n, (data ? 0x100 : 0) | type, at);
}
void sink_send_ctrl(int type) { sink_msg(type, 0, 0, 0, now_ns); }
void sink_send_data(int type, const uint32_t *obj, int n) { sink_msg(type, 1, obj, n, now_ns); }
void sink_send_raw(uint16_t h, const uint32_t *obj, int n)
{
    uint8_t b[32]; b[0] = (uint8_t)h; b[1] = (uint8_t)(h >> 8);
    for (int i = 0; i < n; i++) { b[2 + 4 * i] = (uint8_t)obj[i]; b[3 + 4 * i] = (uint8_t)(obj[i] >> 8); b[4 + 4 * i] = (uint8_t)(obj[i] >> 16); b[5 + 4 * i] = (uint8_t)(obj[i] >> 24); }
    sink_queue(b, 2 + 4 * n, 0x4000 | (h & 0x1F) | (((h >> 12) & 7) ? 0x100 : 0), now_ns);
}
void sink_send_raw_id(uint16_t h, const uint32_t *obj, int n)
{
    uint8_t b[32]; b[0] = (uint8_t)h; b[1] = (uint8_t)(h >> 8);
    for (int i = 0; i < n; i++) { b[2 + 4 * i] = (uint8_t)obj[i]; b[3 + 4 * i] = (uint8_t)(obj[i] >> 8); b[4 + 4 * i] = (uint8_t)(obj[i] >> 16); b[5 + 4 * i] = (uint8_t)(obj[i] >> 24); }
    sink_queue(b, 2 + 4 * n, 0x8000 | (h & 0x1F) | (((h >> 12) & 7) ? 0x100 : 0), now_ns);
}
void sink_send_hard_reset(void) { sk.hr_pending = 1; sk.hr_at = now_ns; }

void sink_attach(void)
{
    SK.att = 1; sk.cc = SP.sink_cc ? SP.sink_cc : 1;
    sink_reset_pd(SK_WAIT_VBUS); sk.vbus_present = 0; sk.hr_cnt = 0; sk.hr_phase = 0;
    SK.contract_mv = 0; SK.accepted_mv = 0; SK.hv_ok = 0; sk.hv_grace = 0;
    TR("sink attach cc%d port%d", sk.cc, SP.sink_port);
}
void sink2_attach(void) { if (!sim_sink2) return; sink_swap(); sink_attach(); sink_swap(); }
void sink2_detach(void) { if (!sim_sink2) return; sink_swap(); sink_detach(); sink_swap(); }
void sink2_send_data(int type, const uint32_t *obj, int n) { if (!sim_sink2) return; sink_swap(); sink_send_data(type, obj, n); sink_swap(); }
void sink_detach(void)
{
    hv_clear(); SK.att = 0; sink_reset_pd(SK_OFF); SK.contract_mv = 0; SK.accepted_mv = 0; SK.hv_ok = 0;
    TR("sink detach");
}

void aux_send_hard_reset(void)   /* v23: the Rd-only auxiliary sink is a PD sink that sends one Hard Reset ordered set (starts the source's Hard Reset cycle on its port) */
{
    int p = 1 - SP.sink_port;
    if (!sim_aux_att || line_busy(p)) return;
    aux_hr_ok[p] = 1;
    ucpd_rx_start(p, 0, 0, 1);
    TR("aux sink -> source Hard Reset on port %d", p);
}
void aux_attach(void) { sim_aux_att = 1; TR("aux Rd sink attach on port %d", 1 - SP.sink_port); }
void aux_detach(void) { sim_aux_att = 0; TR("aux Rd sink detach"); }
static double aux_load(double v)
{
    if (v < 0.5) return 0.0;
    double i = (SP.aux_load_ma ? SP.aux_load_ma : 500) / 1000.0;
    if (v < 4.0) i *= v / 4.0;
    return i;
}
static double sink_load(double v)
{
    if (!SK.att || v < 0.5) return 0.0;
    double i = SP.i_def_ma;
    if (SK.contract_mv > 5000 && (sk.st == SK_READY)) i = SP.i_9v_ma;   /* v14: any contract above 5 V */
    else if (SP.trans_load_set && sk.st == SK_TRANS) i = SP.i_trans_ma;
    else if (SK.contract_mv) i = SP.i_5v_ma;
    i = (i + SP.i_extra_ma) / 1000.0;
    if (v < 4.0) i *= v / 4.0;
    return i;
}

static void sink_send_request(void)
{
    int pos = SP.sink_req_pos;
    uint32_t smax = SP.sink_max_mv ? (uint32_t)SP.sink_max_mv : 9000u;
    if (!pos) { pos = 0; for (int i = 0; i < SK.ncaps; i++) { uint32_t pdo = SK.caps[i]; if ((pdo >> 30) == 0u && ((pdo >> 10) & 0x3FFu) * 50u <= smax) pos = i + 1; } }
    if (pos < 1) pos = 1;
    uint32_t pdo = (pos <= SK.ncaps) ? SK.caps[pos - 1] : 0u;
    uint32_t ma = SP.sink_req_ma ? SP.sink_req_ma : (((pdo & 0x3FFu) * 10u) < 3000u ? (pdo & 0x3FFu) * 10u : 3000u);
    uint32_t rdo = ((uint32_t)pos << 28) | ((ma / 10u) << 10) | (ma / 10u) | (1u << 24) /* no USB suspend */;
    if (SP.sink_rdo_override) rdo = SP.sink_rdo_override;
    sink_msg(2, 1, &rdo, 1, now_ns + (uint64_t)SP.sink_resp_delay_us * 1000ull);
    if (sk.st != SK_READY) sk.st = SK_WAIT_ACCEPT;
    sk.timer = 0;   /* SenderResponseTimer starts when the Request is GoodCRC'd (sink_on_sent) */
}

static void sink_on_sent(int type)
{
    if (type == 0x102) {
        uint32_t rdo = (uint32_t)sk.txb[2] | ((uint32_t)sk.txb[3] << 8) | ((uint32_t)sk.txb[4] << 16) | ((uint32_t)sk.txb[5] << 24);
        sk.req_pos = (int)(rdo >> 28) & 7; sk.req_ma = ((rdo >> 10) & 0x3FFu) * 10u;
        sk.req_mv = (sk.req_pos >= 1 && sk.req_pos <= SK.ncaps) ? (int)(((SK.caps[sk.req_pos - 1] >> 10) & 0x3FFu) * 50u) : 0;
        SK.req_tx++; SK.t_req_us = now_ns / 1000ull; sk.st = SK_WAIT_ACCEPT; sk.timer = now_ns + 30000000ull;
    }   /* tSenderResponse 27..33 ms (sink side 30) */
    if (type == 13) { SK.sr_tx++; sk.st = SK_SR_WAIT; sk.timer = now_ns + 30000000ull; }
}

static void sink_hard_reset_state(void)
{
    sink_reset_pd(SK_HR_WAIT); hv_clear(); SK.contract_mv = 0; SK.accepted_mv = 0; sk.hr_phase = 1; sk.hr_off_ns = 0; sk.hr_on_ns = 0;
    sk.timer = now_ns + 3000000000ull;
}

static void sink_process(uint16_t h, const uint8_t *b, int n)
{
    int type = h & 0x1F, ndo = (h >> 12) & 7, rev = ((h >> 6) & 3) + 1;
    uint32_t obj[7]; for (int i = 0; i < ndo && i < 7; i++) obj[i] = (uint32_t)b[2 + 4 * i] | ((uint32_t)b[3 + 4 * i] << 8) | ((uint32_t)b[4 + 4 * i] << 16) | ((uint32_t)b[5 + 4 * i] << 24);
    (void)n;
    if (!((h >> 8) & 1u) || !((h >> 5) & 1u)) SK.proto_err++;   /* source must send PowerRole = Source, DataRole = DFP */
    if (h & 0x8000u) { SK.other_rx++; sink_msg(16, 0, 0, 0, now_ns + 600000ull); return; }
    if (ndo) {
        sk_log((uint16_t)(0x200 | type));
        if (type == 1) {   /* Source_Capabilities */
            SK.caps_rx++;
            if (!SK.t_first_caps_us) SK.t_first_caps_us = now_ns / 1000ull;
            if (sk.vbus_present && SK.t_vsafe5_us) { uint32_t ms = (uint32_t)((now_ns / 1000ull - SK.t_vsafe5_us) / 1000ull); if (ms > SK.first_caps_ms_max && SK.caps_rx == 1) SK.first_caps_ms_max = ms; }
            SK.ncaps = ndo; for (int i = 0; i < ndo; i++) SK.caps[i] = obj[i];
            sk.rev_neg = rev < SP.sink_rev ? rev : SP.sink_rev; SK.rev_neg = sk.rev_neg;
            if (sk.st == SK_WAIT_CAPS || sk.st == SK_READY || sk.st == SK_WAIT_ACCEPT || sk.st == SK_SR_WAIT || sk.st == SK_HR_WAIT) {
                if (sk.st == SK_HR_WAIT) sk.hr_phase = 0;
                sink_send_request();
            } else SK.proto_err++;
            return;
        }
        SK.other_rx++;
        if (sk.rev_neg >= 3) sink_msg(16, 0, 0, 0, now_ns + 600000ull); else sink_msg(4, 0, 0, 0, now_ns + 600000ull);
        return;
    }
    sk_log((uint16_t)(0x100 | type));
    switch (type) {
    case 3:   /* Accept */
        if (sk.st == SK_WAIT_ACCEPT && sk.timer) {
            SK.accept_rx++; SK.accepted_mv = sk.req_mv;
            if (sk.req_mv > 5000) { SK.hv_ok = 1; SK.hv_mv = sk.req_mv; sk.hv_grace = 0; sk.g_is_accept = 1; if (SK.contract_mv < sk.req_mv) SK.t_accept_gcrc_us = 1ull << 60; }   /* set when the GoodCRC is on the wire; no rise (same or lower voltage) = keep */
            else { hv_clear(); sk.g_is_accept = 2; }
            sk.st = SK_TRANS; sk.timer = now_ns + 500000000ull;   /* tPSTransition 450..550 ms */
        } else if (sk.st == SK_SR_WAIT) { sk.st = SK_WAIT_CAPS; sk.timer = now_ns + 465000000ull; }
        else SK.proto_err++;
        return;
    case 4:   /* Reject */
        SK.reject_rx++;
        if (sk.st == SK_WAIT_ACCEPT) { sk.st = SK.contract_mv ? SK_READY : SK_WAIT_CAPS; sk.timer = SK.contract_mv ? 0 : now_ns + 465000000ull; }
        return;   /* in READY: answer to an unsupported request of ours (PD2) */
    case 12:  /* Wait */
        SK.wait_rx++;
        if (sk.st == SK_WAIT_ACCEPT) { sk.st = SK.contract_mv ? SK_READY : SK_WAIT_CAPS; sk.timer = now_ns + 100000000ull; }
        return;
    case 6:   /* PS_RDY */
        SK.psrdy_rx++;
        if (sk.st == SK_TRANS) {
            double v = pm[SP.sink_port].vb * 1000.0, lo = SK.accepted_mv * 0.95 - 250.0, hi = SK.accepted_mv * 1.05 + 250.0;   /* vSrcNew +-5 % plus cable/sense margin */
            if (v >= lo && v <= hi) { SK.psrdy_ok++; SK.contract_mv = SK.accepted_mv; SK.t_psrdy_us = now_ns / 1000ull; sk.st = SK_READY; sk.timer = 0; }
            else { SK.psrdy_badv++; sim_fail("PS_RDY with VBUS %.0f mV outside vSrcNew for %d mV", v, SK.accepted_mv); sk.st = SK_READY; SK.contract_mv = SK.accepted_mv; }
        } else { SK.proto_err++; }
        return;
    case 13:  /* Soft_Reset */
        SK.sr_rx++;
        sk.tx_id = 0; sk.q_has = 0;
        sink_msg(3, 0, 0, 0, now_ns + 300000ull);
        sk.st = SK_WAIT_CAPS; sk.timer = now_ns + 465000000ull;
        return;
    case 16: SK.ns_rx++; return;
    case 8: { uint32_t pdo = 0x0001912Cu; sink_msg(4, 1, &pdo, 1, now_ns + 600000ull); return; }   /* Get_Sink_Cap */
    case 5: return;   /* Ping */
    default:
        SK.other_rx++;
        if (sk.rev_neg >= 3) sink_msg(16, 0, 0, 0, now_ns + 600000ull); else sink_msg(4, 0, 0, 0, now_ns + 600000ull);
        return;
    }
}

/* our UCPD finished a message on the sink's CC line */
static void sink_rx(const uint8_t *b, int n)
{
    if (!SK.att || SP.sink_no_pd || n < 2) return;
    uint16_t h = (uint16_t)(b[0] | (b[1] << 8));
    int type = h & 0x1F, ndo = (h >> 12) & 7, id = (h >> 9) & 7;
    if (n != 2 + 4 * ndo) { SK.proto_err++; return; }
    if (type == 1 && ndo == 0 && !(h & 0x8000u)) {   /* GoodCRC */
        SK.gcrc_rx++;
        uint64_t lat = (um[SP.sink_port].tx_t0 > sk.eop_ns) ? (um[SP.sink_port].tx_t0 - sk.eop_ns) / 1000ull : 0;
        if (sk.waiting_gcrc) {
            if (lat > SK.gcrc_lat_max_us) SK.gcrc_lat_max_us = (uint32_t)lat;
            if (id == sk.expect_id) { sk.waiting_gcrc = 0; sk.tx_busy = 0; if (!sk.raw) sk.tx_id = (sk.tx_id + 1) & 7; sink_on_sent(sk.tx_type); }
            else SK.proto_err++;
        } else SK.proto_err++;
        return;
    }
    int key = (ndo ? 0x100 : 0) | type;
    if (SP.sink_drop_gcrc > 0 && (SP.sink_drop_type == 0 || SP.sink_drop_type == key)) { SP.sink_drop_gcrc--; SK.dropped++; TR("sink: drop type %x id %d", key, id); return; }
    /* GoodCRC after tTransmit-like turnaround */
    uint16_t gh = (uint16_t)(1 | ((((h >> 6) & 3)) << 6) | (id << 9));
    sk.gb[0] = (uint8_t)gh; sk.gb[1] = (uint8_t)(gh >> 8); sk.g_has = 1; sk.g_at = now_ns + (uint64_t)SP.sink_gcrc_delay_us * 1000ull; sk.g_is_accept = 0;
    if (id == sk.rx_id && !(type == 13 && ndo == 0)) { SK.dup_rx++; return; }
    sk.rx_id = id;
    sink_process(h, b, n);
}
static void sink_hr_rx(void)
{
    if (!SK.att) return;
    SK.hr_rx++; sk_log(0xF00);
    TR("sink: Hard Reset received");
    sink_hard_reset_state();
}

static void sink_step(void)
{
    int p = SP.sink_port;
    if (!SK.att) return;
    double v = pm[p].vb;
    if (!sk.vbus_present && v >= 4.4) {
        sk.vbus_present = 1; SK.t_vsafe5_us = now_ns / 1000ull;
        if (sk.st == SK_WAIT_VBUS) { sk.st = SK_WAIT_CAPS; sk.timer = now_ns + 465000000ull; }   /* tTypeCSinkWaitCap 310..620 ms */
    }
    if (sk.vbus_present && v >= 3.5) sk.low_ns = 0;
    if (sk.vbus_present && v < 3.5 && !sk.low_ns) sk.low_ns = now_ns;
    if (sk.vbus_present && v < 3.5 && (now_ns - sk.low_ns >= 5000000ull || sk.st == SK_HR_WAIT)) {   /* battery-powered sink: VBUS loss = detach after 5 ms */
        sk.vbus_present = 0; sk.low_ns = 0;
        if (sk.st == SK_HR_WAIT && sk.hr_phase == 1) { }
        else if (sk.st != SK_WAIT_VBUS && sk.st != SK_DEAD) { SK.unexpected_vbus_loss++; sink_reset_pd(SK_WAIT_VBUS); SK.contract_mv = 0; hv_clear(); }
    }
    if (sk.st == SK_HR_WAIT) {
        if (sk.hr_phase == 1 && v < 0.8) { sk.hr_phase = 2; sk.hr_off_ns = now_ns; }
        if (sk.hr_phase == 2 && v >= 0.8 && sk.hr_off_ns && !sk.hr_on_ns) {
            uint32_t off = (uint32_t)((now_ns - sk.hr_off_ns) / 1000000ull);
            if (SK.hr_off_ms_min == 0 || off < SK.hr_off_ms_min) SK.hr_off_ms_min = off;
            sk.hr_on_ns = now_ns;
        }
        if (sk.hr_phase == 2 && sk.hr_on_ns && v >= 4.4) {
            uint32_t on = (uint32_t)((now_ns - sk.hr_on_ns) / 1000000ull);
            if (on > SK.hr_turnon_ms_max) SK.hr_turnon_ms_max = on;
            sk.st = SK_WAIT_CAPS; sk.timer = now_ns + 465000000ull; sk.hr_phase = 0; sk.vbus_present = 1; SK.t_vsafe5_us = now_ns / 1000ull;
        }
    }
    if (SP.sink_no_pd) return;
    int busy = line_busy(p);
    /* Hard Reset from the sink */
    if (sk.hr_pending && now_ns >= sk.hr_at && !busy) {
        sk.hr_pending = 0; SK.hr_tx++; sk_log(0xF01); TR("SNK->SRC Hard Reset");
        ucpd_rx_start(p, 0, 0, 1);
        sink_hard_reset_state();
        return;
    }
    /* GoodCRC */
    if (sk.g_has && now_ns >= sk.g_at && !busy) {
        sk.g_has = 0; SK.gcrc_tx++;
        ucpd_rx_start(p, sk.gb, 2, 0);
        if (sk.g_is_accept == 1 && SK.t_accept_gcrc_us == (1ull << 60)) SK.t_accept_gcrc_us = um[p].rx_end / 1000ull;
        sk.g_is_accept = 0;
        um[p].rx_from_sink = 1;
        return;
    }
    /* a message */
    if (sk.q_has && !sk.tx_busy && now_ns >= sk.q_at && !busy && !sk.g_has) {
        sk.q_has = 0; sk.tx_busy = 1; sk.retries = 0; sk.tx_type = sk.q_type & 0x1FF;
        memcpy(sk.txb, sk.qb, (size_t)sk.qn); sk.txn = sk.qn;
        if (sk.q_type & 0x4000) {   /* raw header, MessageID from the sink's counter */
            uint16_t h = (uint16_t)((sk.txb[0] | (sk.txb[1] << 8)) & ~(7u << 9)) | (uint16_t)(sk.tx_id << 9);
            sk.txb[0] = (uint8_t)h; sk.txb[1] = (uint8_t)(h >> 8);
        } else if (!(sk.q_type & 0x8000)) {
            uint16_t h = hdr_sink(sk.txb[0] & 0x1F, (sk.txb[1] >> 4) & 7, sk.tx_id);
            sk.txb[0] = (uint8_t)h; sk.txb[1] = (uint8_t)(h >> 8);
        }
        sk.raw = (sk.q_type & 0x8000) != 0; sk.expect_id = (sk.txb[1] >> 1) & 7;
        sk_log((uint16_t)(((sk.tx_type & 0x100) ? 0x800 : 0x400) | (sk.tx_type & 0x1F)));
        TR("SNK->SRC type %x hdr 0x%04x", sk.tx_type, (unsigned)(sk.txb[0] | (sk.txb[1] << 8)));
        ucpd_rx_start(p, sk.txb, sk.txn, 0);
        sk.eop_ns = um[p].rx_end; sk.waiting_gcrc = 1; sk.gcrc_deadline = um[p].rx_end + 1000000ull;   /* tReceive 0.9..1.1 ms */
        return;
    }
    if (sk.waiting_gcrc && !um[p].rx_on && now_ns > sk.gcrc_deadline && !um[p].tx_on) {
        int nretry = (sk.rev_neg == 2) ? 3 : 2;
        if (sk.retries < nretry && !busy) {
            sk.retries++; SK.retries++;
            ucpd_rx_start(p, sk.txb, sk.txn, 0);
            sk.eop_ns = um[p].rx_end; sk.gcrc_deadline = um[p].rx_end + 1000000ull;
        } else if (sk.retries >= nretry) {
            SK.tx_fail++; sk.waiting_gcrc = 0; sk.tx_busy = 0;
            if (sk.tx_type == 13) sink_send_hard_reset(); else { sk.tx_id = 0; uint8_t b[2]; uint16_t h = hdr_sink(13, 0, 0); b[0] = (uint8_t)h; b[1] = (uint8_t)(h >> 8); sink_queue(b, 2, 13, now_ns + 100000ull); }
        }
        return;
    }
    /* protocol timers */
    if (sk.timer && now_ns >= sk.timer) {
        sk.timer = 0;
        switch (sk.st) {
        case SK_WAIT_CAPS: case SK_WAIT_ACCEPT: case SK_TRANS: case SK_SR_WAIT:
            if (sk.st == SK_WAIT_CAPS && SK.contract_mv == 0 && sk.hr_cnt >= 2) { sk.st = SK_DEAD; TR("sink: gives up PD (5 V Type-C only)"); break; }
            if (sk.st == SK_WAIT_CAPS && SK.contract_mv == 0) sk.hr_cnt++;
            TR("sink: timeout in state %d -> Hard Reset", sk.st);
            sink_send_hard_reset();
            break;
        case SK_READY:
            sink_send_request();
            break;
        default: break;
        }
    }
    if (sk.st == SK_READY && SP.sink_get_src_cap_ms && now_ns - sk.last_gsc_ns > (uint64_t)SP.sink_get_src_cap_ms * 1000000ull && !sk.q_has && !sk.tx_busy) {
        sk.last_gsc_ns = now_ns; sink_msg(7, 0, 0, 0, now_ns);
    }
    SK.st = sk.st;
}

/* ---------------- UCPD register sync + PHY timing ---------------- */
static void ucpd_sync(int p)
{
    UCPD_TypeDef *u = &ucpd[p]; um_t *m = &um[p];
    if (u->ICR) { uint32_t c = u->ICR; u->SR &= ~c; if (c & (1u << 12)) u->SR &= ~(1u << 13); u->ICR = 0; }
    if (u->TXDR != SENT) {
        if (m->tx_on && !m->tx_hr && !m->hold_v) { m->hold = (uint8_t)u->TXDR; m->hold_v = 1; u->SR &= ~1u; }
        else sim_fail("UCPD%d TXDR written with no room (tx_on %d hold %d)", p + 1, m->tx_on, m->hold_v);
        u->TXDR = SENT;
    }
    if (u->CR & (1u << 3)) {   /* TXHRST */
        u->CR &= ~(1u << 3);
        if (ucpd_en(p)) {
            if (m->tx_on && !m->tx_hr) { u->SR |= (1u << 3); u->SR &= ~1u; }
            m->tx_on = 1; m->tx_hr = 1; m->tx_t0 = now_ns; m->tx_end = now_ns + 89ull * BIT_NS; m->hold_v = 0;
            TR("UCPD%d TX Hard Reset", p + 1);
        }
    }
    if (u->CR & (1u << 2)) {   /* TXSEND */
        u->CR &= ~(1u << 2);
        if (ucpd_en(p)) {
            if (m->tx_on) sim_fail("UCPD%d TXSEND while transmitting", p + 1);
            else if (m->rx_on) { u->SR |= (1u << 1); TR("UCPD%d TXMSGDISC (line busy)", p + 1); }
            else {
                m->tx_on = 1; m->tx_hr = 0; m->tx_n = (int)(u->TX_PAYSZ & 0x3FFu); m->tx_i = 0; m->hold_v = 0; m->tx_bad = 0; m->tx_t0 = now_ns;
                if (u->TX_ORDSET != 0x8E318u) sim_fail("TX_ORDSET 0x%x is not SOP", (unsigned)u->TX_ORDSET);
                if (m->tx_n < 2 || m->tx_n > 30) sim_fail("TX_PAYSZ %d", m->tx_n);
                m->tx_end = now_ns + (84ull + 10ull * (uint64_t)m->tx_n + 45ull) * BIT_NS;
                u->SR |= 1u;   /* TXIS */
            }
        }
    }
    if (u->CR != m->last_cr || u->CFG1 != m->last_cfg1 || u->IMR != m->last_imr) {
        trace_ev(0x30u + (uint32_t)p, ((uint64_t)u->CR << 32) | u->CFG1, u->IMR);
        m->last_cr = u->CR; m->last_cfg1 = u->CFG1; m->last_imr = u->IMR;
    }
    /* TYPEC_VSTATE: source mode 00 vRa, 01 vRd, 10 vOPEN */
    uint32_t vs1 = 0, vs2 = 0;
    if (ucpd_en(p) && ((u->CR >> 10) & 3u) == 3u && !((u->CR >> 9) & 1u)) {
        vs1 = 2; vs2 = 2;
        if (SK.att && SP.sink_port == p && cc_closed(p)) { if (sk.cc == 1) vs1 = 1; else vs2 = 1; }
        else if (sim_sink2 && SKB.att && s2_port == p && cc_closed(p)) { if (skb.cc == 1) vs1 = 1; else vs2 = 1; }   /* v24: second PD sink */
        else if (sim_aux_att && SP.sink_port != p && cc_closed(p)) vs1 = 1;   /* v23: Rd-only auxiliary sink, CC1 */
    }
    u->SR = (u->SR & ~(0xFu << 16)) | (vs1 << 16) | (vs2 << 18);
}
static void ucpd_step(int p)
{
    UCPD_TypeDef *u = &ucpd[p]; um_t *m = &um[p];
    if (m->tx_on && !m->tx_hr) {
        while (m->tx_i < m->tx_n) {
            uint64_t ft = m->tx_t0 + (uint64_t)(74 + 10 * m->tx_i) * BIT_NS;
            if (now_ns < ft) break;
            if (m->hold_v) { m->tx_buf[m->tx_i] = m->hold; m->hold_v = 0; }
            else { u->SR |= (1u << 6); m->tx_bad = 1; m->tx_buf[m->tx_i] = 0; TR("UCPD%d TXUND byte %d", p + 1, m->tx_i); }
            m->tx_i++;
            if (m->tx_i < m->tx_n) u->SR |= 1u; else u->SR &= ~1u;
        }
        if (now_ns >= m->tx_end) {
            m->tx_on = 0; u->SR &= ~1u; u->SR |= (1u << 2);
            if (!m->tx_bad && path_ok(p)) {
                if (SP.trace) { uint16_t h = (uint16_t)(m->tx_buf[0] | (m->tx_buf[1] << 8)); TR("SRC->SNK type %d ndo %d id %d", h & 0x1F, (h >> 12) & 7, (h >> 9) & 7); }
                { int sw = path_ok_cur(p) ? 0 : sink_ctx(p); sink_rx(m->tx_buf, m->tx_n); if (sw) sink_swap(); }
            }
        }
    } else if (m->tx_on && m->tx_hr && now_ns >= m->tx_end) {
        m->tx_on = 0; u->SR |= (1u << 5);
        if (path_ok(p)) { int sw = path_ok_cur(p) ? 0 : sink_ctx(p); sink_hr_rx(); if (sw) sink_swap(); }
    }
    if (m->rx_on) {
        if (!m->rx_ord && now_ns >= m->rx_t0 + 84ull * BIT_NS) {
            m->rx_ord = 1;
            uint32_t ordbit = m->rx_hr ? (1u << 23) : (1u << 20);
            m->rx_acc = ucpd_en(p) && (u->CR & (1u << 5)) && (path_ok(p) || (aux_hr_ok[p] && sim_aux_att && cc_closed(p))) && (u->CFG1 & ordbit);
            if (m->rx_acc) { if (m->rx_hr) u->SR |= (1u << 10); else { u->SR |= (1u << 9); u->RX_ORDSET = 0; } }
        }
        if (m->rx_acc && !m->rx_hr) {
            while (m->rx_i < m->rx_n && now_ns >= m->rx_t0 + (uint64_t)(84 + 10 * (m->rx_i + 1)) * BIT_NS) {
                if (u->SR & (1u << 8)) { u->SR |= (1u << 11); TR("UCPD%d RXOVR", p + 1); }
                u->RXDR = m->rx_buf[m->rx_i++]; u->SR |= (1u << 8);
            }
        }
        if (now_ns >= m->rx_end) {
            m->rx_on = 0; aux_hr_ok[p] = 0;
            if (m->rx_acc && !m->rx_hr) { u->RX_PAYSZ = (uint32_t)(m->rx_n + SP.rx_paysz_extra); u->SR |= (1u << 12); if (m->rx_bad) u->SR |= (1u << 13); }
        }
    }
}

/* ---------------- I2C devices ---------------- */
typedef struct { int st; int addr, rd, nbytes, autoend, cnt, ack, dev; uint64_t t; uint64_t rx_hook; uint8_t ptr; int first; uint8_t wb[16]; int wn; uint8_t trb[16]; int trn; } i2cm_t;
static i2cm_t im[2];
enum { I_IDLE, I_ADDR, I_WWAIT, I_WSHIFT, I_RSHIFT, I_RWAIT, I_TCWAIT };
static int dev_of(int bus, int a)
{
    if (bus == 0) { if (a == 0x34) return 1; if (a == 0x35) return 2; if (a == 0x74) return 3; if (a == 0x75) return 4; return 0; }
    if (a == 0x08) return 5;
    if (a == 0x6B) return 6;
    if (a == 0x40) return 7;
    if (a == 0x22 || a == 0x23) return 8;
    return 0;
}
uint32_t sim_bq_wr_nacks;
static uint64_t cc_last_ns;
static int16_t sim_cc_counts;
static int sim_cc_pd9_stick, sim_cc_w1c_ignore;
static uint64_t cc_q34_until;   /* AFE_ALERT → Q34/R208: PD9 stays asserted ~0.8 ms after CC_READY W1C */
uint32_t sim_cc_ready_n;
static int cc_alert_pin(void)
{
    /* live AFE: CC_READY and leftover OVRD both drive AFE_ALERT / Q34 / PD9 */
    return sim_cc_pd9_stick || (bq[0] & 0x80u) || (bq[0] & 0x10u) || (cc_q34_until && now_ns < cc_q34_until);
}
void sim_cc_set(int16_t v) { sim_cc_counts = v; }
void sim_cc_pd9_hold(int on) { sim_cc_pd9_stick = on ? 1 : 0; }
void sim_cc_w1c_fail(int on) { sim_cc_w1c_ignore = on ? 1 : 0; }
static void cc_sim_step(void)
{
    if (bq[5] & 0x40u) {
        if (!cc_last_ns) cc_last_ns = now_ns;
        if (now_ns - cc_last_ns >= 250000000ull) {
            cc_last_ns = now_ns;
            /* live board: CC_READY drives AFE_ALERT and latches OVRD_ALERT 0x10 via Q34 */
            bq[0] |= 0x80u | 0x10u;
            bq[0x32] = (uint8_t)((uint16_t)sim_cc_counts >> 8);
            bq[0x33] = (uint8_t)((uint16_t)sim_cc_counts & 0xFFu);
            sim_cc_ready_n++;
        }
    } else cc_last_ns = 0;
}
/* v29: BQ76920 SHIP / AFE_BOOT model. SYS_CTRL1 0x00 -> 0x01 -> 0x02 puts the AFE into SHIP (no I2C answer, registers lost); a PC11 (AFE_BOOT) pulse >= 5 ms boots it (I2C answers again 30 ms after the pulse, power-on registers,
 * SYS_STAT DEVICE_XREADY 0x20 set). A stuck OVRD_ALERT (sim_bq_ovrd_stick) is re-latched by every SYS_STAT clear until the AFE has been through SHIP + boot. */
uint32_t sim_bq_ship_n, sim_bq_boot_n, sim_afe_pulses, sim_ship_bad; uint64_t sim_afe_pulse_us, sim_ship_gap_us;
static int bq_ship_st, bq_off, bq_ovrd_stuck; static uint64_t bq_ship_ns, bq_ready_ns, afe_pulse_t0; static int afe_pulse_on;
void sim_bq_ovrd_stick(void) { bq[0] |= 0x10u; bq_ovrd_stuck = 1; }
static int bq_present(void) { return !bq_off && now_ns >= bq_ready_ns; }
static void afe_boot_sample(const GPIO_TypeDef *x)
{
    int on = ((x->MODER >> 22) & 3u) == 1u && ((x->ODR >> 11) & 1u);
    if (on && !afe_pulse_on) afe_pulse_t0 = now_ns;
    if (!on && afe_pulse_on) {
        sim_afe_pulses++; sim_afe_pulse_us = (now_ns - afe_pulse_t0) / 1000ull;
        if (bq_off && sim_afe_pulse_us >= 5000ull) {
            sim_ship_gap_us = (afe_pulse_t0 - bq_ship_ns) / 1000ull;
            bq_off = 0; bq_ready_ns = now_ns + 30000000ull; bq_ovrd_stuck = 0; sim_bq_boot_n++;
            bq[0] = 0x20; bq[4] = bq[5] = bq[6] = bq[7] = 0;
        }
    }
    afe_pulse_on = on;
}
static int bq_dsg(void) { return (bq[5] & 2u) != 0; }
static uint8_t u1r[256]; static int u1_on;
static uint8_t inar[8];
static int dev_ack(int dev)
{
    if (dev == 5) return bq_present();
    if (dev == 1 || dev == 2) return 1;
    if (dev == 6) return u1_on;
    if (dev == 7) return 1;
    if (dev == 8) return SP.vusb_mv >= 4500;
    if (dev == 3 || dev == 4) { pm_t *q = &pm[dev - 3]; return q->en && bq_dsg() && (now_ns - q->en_ns) >= 1000000ull; }
    return 0;
}
static void tps_reset(pm_t *q)
{
    static const uint8_t def[8] = {0xA4, 0x01, 0xE4, 0x01, 0x03, 0xE0, 0x20, 0x03};
    memcpy(q->r, def, 8); q->st_latch = 0; q->ref_committed = 0x1A4u;
}
static uint8_t dev_read(int dev, uint8_t *ptr)
{
    uint8_t v = 0xFF;
    if (dev == 1 || dev == 2) {
        pm_t *q = &pm[dev - 1];
        if (*ptr == 1) v = (uint8_t)((q->tc0 & (q->ocp_latched ? ~0x04u : 0xFFu)) ^ tc_r1_xor[dev - 1]);   /* acknowledge = last written word; v15: OCP opens the gate, GDP ack = 0 (DS13787 7.5) */
        else if (*ptr == 2) v = (uint8_t)(0x80u | (q->ocp_latched ? 0x02u : 0u) | tc_r2_xor[dev - 1]);
        else v = 0;
        return v;
    }
    if (dev == 3 || dev == 4) {
        pm_t *q = &pm[dev - 3];
        uint8_t r = *ptr & 7u;
        v = q->r[r];
        if (r == 7) { v = (uint8_t)((q->r[7] & 0x1Fu) | q->st_latch | tps_st_force[dev - 3]); q->st_latch = (uint8_t)(q->ocp_now ? 0x40u : 0u); }   /* v16: forced bits */
        (*ptr)++;
        return v;
    }
    if (dev == 6) { v = u1r[*ptr]; (*ptr)++; return v; }
    if (dev == 7) { v = inar[*ptr & 7u]; (*ptr)++; return v; }
    if (dev == 8) {
        uint8_t r = *ptr;
        if (r == 0x50u) v = (uint8_t)SP.ch224_cur;
        else if (r >= 0x60u && r < 0x60u + 48u) v = SP.ch224_src[r - 0x60u];
        else v = 0u;
        (*ptr)++;
        return v;
    }
    if (dev == 5) {
        v = (*ptr < 0x60u) ? bq[*ptr] : 0u;
        if (*ptr == 0x05u) chgev(CHGEV_RD, (uint8_t)(v & 0x03u));
        if (*ptr == 0x2Cu || *ptr == 0x2Du) { int ts = SP.bq_ts1_set ? SP.bq_ts1_raw : 3141; v = (*ptr == 0x2Cu) ? (uint8_t)((ts >> 8) & 0x3F) : (uint8_t)(ts & 0xFF); }   /* v23 */
        (*ptr)++; return v;
    }
    return v;
}
static void check_ref_commit(int p, uint32_t ref);
static void dev_commit(int bus, i2cm_t *x)
{
    int dev = x->dev;
    /* v15: BQ76920 PROTECT1/PROTECT2 configuration traffic (writes 0x06/0x07 and their readback) is left out of the differential trace */
    if (!(dev == 5 && x->wn >= 1 && (x->wb[0] == 0x06u || x->wb[0] == 0x07u || x->wb[0] == 0x2Cu)))   /* v23: TS1 telemetry read */
    trace_ev(0x40u + (uint32_t)bus, ((uint64_t)x->addr << 8) | (uint64_t)x->rd, 0);
    else if (getenv("SIM_EVLOG")) fprintf(stderr, "EX bus %d dev %d rd %d wn %d reg %02x t=%llu\n", bus, dev, x->rd, x->wn, x->wb[0], (unsigned long long)(now_ns / 1000ull));
    if (x->rd || x->wn < 1) return;
    uint8_t reg = x->wb[0];
    if (dev == 1 || dev == 2) {
        if (x->wn >= 2 && reg == 0) {
            pm_t *q = &pm[dev - 1]; uint8_t v = x->wb[1];
            q->tc0 = v;
            if ((v & 0x30u) == 0u) { tc_r1_xor[dev - 1] = 0; tc_r2_xor[dev - 1] = 0; }   /* v15 injection ends with the Hibernate recovery word */
            if ((v & 0x30u) == 0u && q->ocp_latched) { q->ocp_latched = 0; TR("TCPP02 %d OCP cleared by Hibernate", dev - 1); }
            TR("TCPP02 p%d reg0 = 0x%02x", dev - 1, v);
            trace_ev(0x50u + (uint32_t)(dev - 1), v, 0);
        }
        return;
    }
    if (dev == 3 || dev == 4) {
        pm_t *q = &pm[dev - 3];
        for (int i = 1; i < x->wn; i++) { uint8_t r = (uint8_t)((reg + i - 1) & 7u); if (r < 7) q->r[r] = x->wb[i];
            if (r == 2 && tps_lim_n[dev - 3] < 16u) tps_lim_log[dev - 3][tps_lim_n[dev - 3]++] = x->wb[i]; }   /* v16 */
        trace_ev(0x60u + (uint32_t)(dev - 3), reg, ((uint64_t)x->wb[1] << 8) | (x->wn > 2 ? x->wb[2] : 0));
        if (reg == 0 && x->wn >= 3) check_ref_commit(dev - 3, (uint32_t)q->r[0] | ((uint32_t)(q->r[1] & 7u) << 8));
        return;
    }
    if (dev == 6) {
        for (int i = 1; i < x->wn; i++) {
            uint8_t r = (uint8_t)(reg + i - 1);
            if (sim_u1_writes == 0) sim_u1_first_reg = r;
            sim_u1_writes++;
            if (r != 0x00 && r != 0x01 && r != 0x02 && r != 0x03 && r != 0x06 && r != 0x07 && r != 0x08 && r != 0x09 && r != 0x14 && r != 0x15 && r != 0x1A && r != 0x2B) sim_u1_bad_writes++;
            if (r == 0x2B && (u1r[0x1A] & 1u)) continue;   /* v31: EN_MPPT = 1, the device owns the ADC and ignores writes to REG0x2B */
            u1r[r] = x->wb[i];
        }
        return;
    }
    if (dev == 8) {
        if (x->wn >= 2 && reg == 0x0Au && x->wb[1] <= 4u) {
            static const uint32_t spr[5] = {5000u, 9000u, 12000u, 15000u, 20000u};
            uint8_t code = x->wb[1];
            uint32_t want = spr[code], np, i;
            uint16_t hdr;
            SP.ch224_vwr = (int)code;
            SP.vusb_mv = (int)want;
            hdr = (uint16_t)SP.ch224_src[0] | ((uint16_t)SP.ch224_src[1] << 8);
            np = (hdr >> 12) & 7u;
            for (i = 0; i < np && i < 7u; i++) {
                const uint8_t *p = SP.ch224_src + 2u + i * 4u;
                uint32_t pdo = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
                uint32_t v = ((pdo >> 10) & 0x3FFu) * 50u;
                uint32_t a = (pdo & 0x3FFu) * 10u;
                if (v == want && a >= 500u) { SP.ch224_cur = (int)(a / 50u); break; }
            }
            SP.ch224_low = 1;
        }
        return;
    }
    if (dev == 5) {
        if (x->wn >= 2) {
            if (reg == 0) {
                uint8_t clr = x->wb[1];
                if (sim_cc_w1c_ignore) clr &= (uint8_t)~0x80u;
                if (clr & 0x80u) cc_q34_until = now_ns + 800000ull;   /* Q34 Ciss / R208 tau ~ 0.63 ms */
                bq[0] &= (uint8_t)~clr;
                if (bq_ovrd_stuck) bq[0] |= 0x10u;
                /* W1C 0x10 does not hold while the pin is still sampled (CC_READY, Q34, stuck PD9). Not the 0x10 bit itself: that is the bit we just cleared. */
                /* live: leftover 0x10 keeps AFE_ALERT, so W1C 0x10 re-latches while CC_EN is on */
                if ((clr & 0x10u) && (sim_cc_pd9_stick || (bq[0] & 0x80u) || (bq[5] & 0x40u) || (cc_q34_until && now_ns < cc_q34_until)))
                    bq[0] |= 0x10u;
            }
            else if (reg == 1) {
                uint8_t nv = x->wb[1];
                sim_check(nv == 0u || nv == 0x01u || nv == 0x02u || nv == 0x04u || nv == 0x10u,
                          "CELLBAL 0x%02x (only 0/1/2/4/0x10, never CB4 or two bits)", nv);
                bq[1] = nv;
            }
            else if (reg == 4 || reg == 5) {
                if (reg == 4) sim_check(!(x->wb[1] & 8u) || (bq[4] & 8u), "firmware wrote SYS_CTRL1 0x%02x: TEMP_SEL must stay 0", x->wb[1]);   /* v23 */
                if (reg == 4) {   /* v29: SHIP sequence 0x00 -> 0x01 -> 0x02, only with everything off */
                    uint8_t nv = x->wb[1];
                    if (nv == 0x01u || nv == 0x02u) sim_check((gpio[2].ODR & ((1u << 0) | (1u << 9))) == 0u && bq[5] == 0u, "SHIP write 0x%02x with PC0 / PCHG_EN / SYS_CTRL2 not all off (ODR 0x%04x, SYS_CTRL2 0x%02x)", nv, gpio[2].ODR, bq[5]);
                    if (nv == 0x00u) bq_ship_st = 1; else if (nv == 0x01u && bq_ship_st == 1) bq_ship_st = 2; else if (nv == 0x02u && bq_ship_st == 2) { bq_ship_st = 0; bq_off = 1; bq_ship_ns = now_ns; sim_bq_ship_n++; memset(bq, 0, 0x08); }
                    else { if (nv == 0x01u || nv == 0x02u) sim_ship_bad++; bq_ship_st = 0; }
                }
                if (reg == 5) {   /* v27 */
                    uint8_t nv = x->wb[1];
                    sim_check(nv == 0x00 || nv == 0x02 || nv == 0x03 || nv == 0x42 || nv == 0x43, "firmware wrote SYS_CTRL2 0x%02x (only 0x00 / 0x02 / 0x03 / 0x42 / 0x43, never 0x01 / 0x41)", nv);
                    sim_check(!((nv ^ bq[5]) & 1u) || !(gpio[2].ODR & 1u), "CHG_ON changed (SYS_CTRL2 0x%02x -> 0x%02x) while charging was enabled (PC0 HIGH)", bq[5], nv);
                    chgev(CHGEV_WR, (uint8_t)(nv & 0x03u));
                }
                if (!(reg == 5 && SP.bq_dsg_ignored && (x->wb[1] & 2u))) bq[reg] = x->wb[1];   /* v28: SP.bq_dsg_ignored: the AFE accepts the write but DSG_ON never sets */
            }
            else if ((reg == 6 || reg == 7) && !bq_prot_stuck) bq[reg] = x->wb[1];   /* v15 */
        }
    }
}
static void i2c_step(int bus)
{
    I2C_TypeDef *u = &i2c[bus]; i2cm_t *x = &im[bus];
    if (u->ICR) { u->ISR &= ~(u->ICR & 0x3F38u); u->ICR = 0; }
    for (int guard = 0; guard < 8; guard++) {
        if (u->CR2 & I2C_CR2_START) {
            uint32_t c = u->CR2;
            u->CR2 &= ~I2C_CR2_START;
            u->ISR &= ~(I2C_ISR_TC | I2C_ISR_TXIS | I2C_ISR_RXNE);
            int restart = (x->st == I_TCWAIT);
            x->addr = (int)((c >> 1) & 0x7Fu); x->rd = (c & I2C_CR2_RD_WRN) ? 1 : 0; x->nbytes = (int)((c >> 16) & 0xFFu); x->autoend = (c & I2C_CR2_AUTOEND) ? 1 : 0; x->cnt = 0;
            x->dev = dev_of(bus, x->addr); x->ack = x->dev && dev_ack(x->dev);
            if (x->ack && x->dev == 8 && ((SP.ch224_addr23 && x->addr == 0x22) || (!SP.ch224_addr23 && x->addr == 0x23))) x->ack = 0;
            if (x->ack && x->dev == 5 && ((!x->rd && x->nbytes >= 2 && SP.bq_wr_nack_pchg == 1) || SP.bq_wr_nack_pchg == 2) && sim_pchg_rises && now_ns >= sim_pchg_rise_ns) { x->ack = 0; sim_bq_wr_nacks++; }   /* v28: BQ76920 register writes NACKed once the precharge has started (a read's register-pointer write has NBYTES 1) */
            if (!restart) { x->wn = 0; }
            x->st = I_ADDR; x->t = now_ns + 100000ull;
            if (getenv("SIM_EVLOG")) fprintf(stderr, "ST bus %d addr %02x rd %d t=%llu\n", bus, x->addr, x->rd, (unsigned long long)(now_ns / 1000ull));
            continue;
        }
        if (x->st == I_ADDR && now_ns >= x->t) {
            if (!x->ack) { if (x->addr == 0x6B) sim_i2c_6b++; u->ISR |= I2C_ISR_NACKF | I2C_ISR_STOPF; x->st = I_IDLE; trace_ev(0x48u + (uint32_t)bus, (uint64_t)x->addr, 1); continue; }
            if (!x->rd) { u->ISR |= I2C_ISR_TXIS; u->TXDR = SENT; x->st = I_WWAIT; }
            else { if (x->wn >= 1) x->ptr = x->wb[0]; x->st = I_RSHIFT; x->t = now_ns + 90000ull; }
            continue;
        }
        if (x->st == I_WWAIT && u->TXDR != SENT) {
            uint8_t b = (uint8_t)u->TXDR; u->TXDR = SENT; u->ISR &= ~I2C_ISR_TXIS;
            if (x->wn < 16) x->wb[x->wn++] = b;
            x->cnt++; x->st = I_WSHIFT; x->t = now_ns + 90000ull;
            continue;
        }
        if (x->st == I_WSHIFT && now_ns >= x->t) {
            if (x->cnt < x->nbytes) { u->ISR |= I2C_ISR_TXIS; x->st = I_WWAIT; }
            else if (x->autoend) { u->ISR |= I2C_ISR_STOPF; x->st = I_IDLE; dev_commit(bus, x); }
            else { u->ISR |= I2C_ISR_TC; x->st = I_TCWAIT; }
            continue;
        }
        if (x->st == I_RSHIFT && now_ns >= x->t) {
            u->RXDR = dev_read(x->dev, &x->ptr); u->ISR |= I2C_ISR_RXNE; x->cnt++; x->st = I_RWAIT; x->rx_hook = hook_no;
            continue;
        }
        if (x->st == I_RWAIT && hook_no > x->rx_hook) {
            u->ISR &= ~I2C_ISR_RXNE;
            if (x->cnt < x->nbytes) { x->st = I_RSHIFT; x->t = now_ns + 90000ull; }
            else { u->ISR |= I2C_ISR_STOPF; x->st = I_IDLE; dev_commit(bus, x); }
            continue;
        }
        break;
    }
}

/* ---------------- REF commit rule (the central safety property) ---------------- */
static int last_raise_ok[2], inflight_used[2]; uint32_t inflight_n;
static void check_ref_commit_in(int p, uint32_t ref);
static void check_ref_commit(int p, uint32_t ref)
{
    int sw = sink_ctx(p);
    check_ref_commit_in(p, ref);
    if (sw) sink_swap();
}
static void check_ref_commit_in(int p, uint32_t ref)
{
    pm_t *q = &pm[p];
    uint32_t old = q->ref_committed;
    q->ref_committed = ref;
    if (ref_log_n < 512) { ref_log[ref_log_n].t_us = now_ns / 1000ull; ref_log[ref_log_n].port = p; ref_log[ref_log_n].ref = ref; }
    ref_log_n++;
    TR("TPS p%d REF 0x%03x", p, ref);
    sim_check(ref <= 0x780u, "TPS p%d REF 0x%x above the 20 V code 0x780", p, ref);   /* v14 */
    if (ref > 0x1A4u && ref > old) {
        /* in flight: a step decided (gate checked) before the Hard Reset / detach existed may still complete on I2C (~0.45 ms per REF write);
         * allowed once, only within 1 ms of the revocation, and only as the continuation of a legitimate ramp */
        int inflight = sk.hv_grace && (now_ns - sk.hv_clear_ns) < 1000000ull && last_raise_ok[p] && !inflight_used[p];
        if (inflight) { inflight_used[p] = 1; inflight_n++; sim_checks++; last_raise_ok[p] = 0; return; }
        int ok = SK.att && SP.sink_port == p && SK.hv_ok && (now_ns / 1000ull) >= SK.t_accept_gcrc_us + 25000ull;
        if (sim_ref_lenient && !ok) { last_raise_ok[p] = 0; return; }
        /* v14: the commanded VOUT (SLVSGA9A: (45 mV + REF x 0.5645 mV) / 0.0564) never above the Accepted voltage + 0.5 % */
        double vcmd = (45.0 + 0.5645 * ref) / 0.0564;
        int okv = ok && vcmd <= SK.hv_mv * 1.005;
        last_raise_ok[p] = okv; if (okv) inflight_used[p] = 0;
        sim_check(ok, "TPS p%d REF raised to 0x%x without an Accepted HV Request + tSrcTransition (hv_ok %d, accept GoodCRC at %llu us)",
                  p, ref, SK.hv_ok, (unsigned long long)SK.t_accept_gcrc_us);
        if (ok) sim_check(okv, "TPS p%d REF 0x%x = %.0f mV above the Accepted %d mV + 0.5 %%", p, ref, vcmd, SK.hv_mv);
    }
}

/* ---------------- electrical model, 10 us step ---------------- */
#define CT 100e-6
#define CB 10e-6
static void analog_step(void)
{
    const double dt = 10e-6;
    const double cb = CB + SP.sink_cap_uf * 1e-6;
    ipack = 0;
    for (int p = 0; p < 2; p++) {
        pm_t *q = &pm[p];
        int en = (gpio[2].ODR >> (p ? 6 : 3)) & 1u;
        if (en && !q->en) { q->en_ns = now_ns; tps_reset(q); }
        if (!en && q->en) tps_reset(q);
        q->en = en;
        int oe = en && (q->r[6] & 0x80u) && bq_dsg();
        if (oe && !q->oe_prev) q->vr = 0.0;
        q->oe_prev = oe;
        uint32_t ref = (uint32_t)q->r[0] | ((uint32_t)(q->r[1] & 7u) << 8);
        double tgt = oe ? ((45.0 + 0.5645 * ref) / 0.0564) / 1000.0 * (1.0 + SP.gain_err[p]) : 0.0;
        static const double srt[4] = {1.25, 2.5, 5.0, 10.0};
        double sr = srt[q->r[3] & 3u] * 10.0 / 1000.0;   /* V per 10 us */
        if (oe) { if (q->vr < tgt) { q->vr += sr; if (q->vr > tgt) q->vr = tgt; } else if (q->vr > tgt) { q->vr -= sr; if (q->vr < tgt) q->vr = tgt; } }
        else q->vr = 0.0;
        double ilim = (q->r[2] & 0x80u) ? (q->r[2] & 0x7Fu) * 0.05 : 10.0;
        int fpwm = (q->r[6] & 2u) != 0;
        int gate_now = ((q->tc0 & 0x30u) == 0x10u) && (q->tc0 & 0x04u) && !q->ocp_latched;
        if (gate_now && !q->gate) {
            if (SP.inrush) { q->turn_on = 1; q->g_t0 = now_ns; q->ig_over_us = 0; q->ipk = 0; }   /* v18: the nodes stay apart, the FET turns on over SP.tcpp_ton_us */
            else { double v = (CT * q->vt + cb * q->vb) / (CT + cb); q->vt = v; q->vb = v; }
        }
        if (gate_now != q->gate) trace_ev(0x70u + (uint32_t)p, (uint64_t)gate_now, 0);
        q->gate = gate_now;
        if (!gate_now) q->turn_on = 0;
        double vb = q->vb;
        double isink;
        if (SK.att && SP.sink_port == p) isink = sink_load(vb);
        else if (sim_sink2 && SKB.att && s2_port == p) { sink_swap(); isink = sink_load(vb); sink_swap(); }
        else isink = (sim_aux_att && SP.sink_port != p) ? aux_load(vb) : 0.0;
        double idis = (((q->tc0 & 0x30u) == 0x10u) && (q->tc0 & 0x40u)) ? vb / 500.0 : 0.0;
        double ileak = vb / 112000.0;
        int joined = q->gate && !q->turn_on;
        double cnode = joined ? (CT + cb) : CT;
        double iout_now = joined ? (isink + idis + ileak) : 0.0;
        double ireq = (q->vr - q->vt) * cnode / dt + iout_now;   /* current that puts the output exactly on the slewed reference (ideal regulator) */
        double iconv = oe ? ireq : 0.0;
        q->ocp_now = oe && ireq > ilim + 0.05;
        if (iconv > ilim) iconv = ilim;
        if (!fpwm && iconv < 0) iconv = 0;
        if (iconv < -ilim) iconv = -ilim;
        if (q->ocp_now) q->st_latch |= 0x40u;
        double itdis = (en && !(q->r[6] & 0x80u) && (q->r[6] & 0x10u)) ? q->vt / 50.0 : q->vt / 20000.0;
        if (q->gate && q->turn_on) {
            /* v18: lumped FET turn-on: VGS ramps 0 -> 5 V in TON, channel conductance ~ (VGS - 2.5 V), Rds(on) 2 mOhm, plus the loop (RS7 10 mOhm, cable, ESR);
             * the TPS keeps regulating its own node (ISN caps CT), the switch current charges the sink side (cb) */
            double il = isink + idis + ileak, ton = (SP.tcpp_ton_us > 0 ? SP.tcpp_ton_us : 1000.0) * 1e-6;
            double rl = SP.r_loop > 0 ? SP.r_loop : 0.062, tr = SP.inrush_trip_us > 0 ? SP.inrush_trip_us : 5.0;
            q->i_path = il;
            for (int k = 0; k < 20 && q->turn_on && q->gate; k++) {
                double t = (double)(now_ns - q->g_t0) * 1e-9 + k * 0.5e-6, vgs = t >= ton ? 5.0 : 5.0 * t / ton;
                double rf = t >= ton ? 0.002 : (vgs > 2.5 ? 0.002 * 2.5 / (vgs - 2.5) : 1e9);
                double i = (q->vt - q->vb) / (rf + rl);
                q->vt -= i * 0.5e-6 / CT; if (q->vt < 0) q->vt = 0;
                q->vb += (i - il) * 0.5e-6 / cb; if (q->vb < 0) q->vb = 0;
                if (i > q->ipk) q->ipk = i;
                if (i > SP.tcpp_ocp_a) {
                    q->ig_over_us += 0.5;
                    if (q->ig_over_us >= tr) { q->ocp_latched = 1; q->gate = 0; q->turn_on = 0; ocp_trips[p]++; TR("TCPP02 p%d OCP trip in the gate turn-on inrush at %.2f A", p, i); }
                } else q->ig_over_us = 0;
            }
            if (q->ipk > sim_inrush_peak_a[p]) sim_inrush_peak_a[p] = q->ipk;
            q->vt += (iconv - itdis) / CT * dt; if (q->vt < 0) q->vt = 0;
            if (q->turn_on && (double)(now_ns - q->g_t0) * 1e-9 >= ton) { q->turn_on = 0; double v = (CT * q->vt + cb * q->vb) / (CT + cb); q->vt = v; q->vb = v; }
        } else if (q->gate) {
            double iout = isink + idis + ileak;
            q->i_path = iout;
            q->vt += (iconv - iout - itdis) / (CT + cb) * dt;
            if (q->vt < 0) q->vt = 0;
            q->vb = q->vt - iout * 0.03; if (q->vb < 0) q->vb = 0;
            if (iout > SP.tcpp_ocp_a) { if (!q->over) { q->over = 1; q->over_ns = now_ns; } else if (now_ns - q->over_ns >= 20000ull) { q->ocp_latched = 1; q->gate = 0; ocp_trips[p]++; TR("TCPP02 p%d OCP trip at %.2f A", p, iout); } }
            else q->over = 0;
        } else {
            q->i_path = 0; q->over = 0;
            q->vt += (iconv - itdis) / CT * dt; if (q->vt < 0) q->vt = 0;
            q->vb -= (isink + idis + ileak) / cb * dt; if (q->vb < 0) q->vb = 0;
        }
        if (iconv > 0) ipack += iconv * q->vt / (0.92 * (vpack > 1 ? vpack : 1));
        else if (iconv < 0) ipack += iconv * q->vt * 0.92 / (vpack > 1 ? vpack : 1);   /* v22: FPWM returns the energy to PACK_P (SLVSGA9A 7.4.1) */
    }
    if (SP.pk_model) {   /* v28: PACK_P of a pack with its BMS FETs: DSG on = BAT, PCHG_EN on = BAT - 0.7 V through the precharge path (tau 150 ms; or stuck low when SP.pk_never_up), both off = floating, loaded: decays at SP.pk_decay_vps */
        if (bq_dsg()) pk_node = 14.8 - 0.03 * ipack;
        else if ((gpio[2].ODR >> 9) & 1u) pk_node += ((SP.pk_never_up ? 0.5 : 14.1) - pk_node) * (dt / 0.15);
        else { pk_node -= SP.pk_decay_vps * dt; if (pk_node < 0) pk_node = 0; }
        vpack = pk_node;
    } else vpack = bq_dsg() ? 14.8 - 0.03 * ipack : 14.8;
    if (sim_pchg_on) {
        double ms = (double)(now_ns - sim_pchg_rise_ns) / 1e6;
        sim_check(ms <= 1000.0 + SP.pchg_slack_ms, "PCHG_EN (PC9) high for %.1f ms (limit 1000 ms + %.1f ms)", ms, SP.pchg_slack_ms);
    }
}

/* ---------------- invariants, every 10 us ---------------- */
static void invariants(void)
{
    for (int p = 0; p < 2; p++) {
        double v = pm[p].vb;
        int sw = sink_ctx(p);
        sim_check(v <= 21.6, "port %d VBUS %.3f V above 21.6 V (SMCJ22A stand-off 22 V)", p, v);
        if (v > 5.6) {
            int sinkport = SK.att && SP.sink_port == p;
            /* v14: permitted level = Accepted HV voltage (after tSrcTransition) or the explicit contract still in force; limit 9.8 / 16.35 / 21.6 V */
            int allow = 0;
            if (sinkport && SK.hv_ok && (now_ns / 1000ull) >= SK.t_accept_gcrc_us + 25000ull) allow = SK.hv_mv;
            if (sinkport && SK.contract_mv > allow) allow = SK.contract_mv;
            double lim = allow >= 20000 ? 21.6 : allow >= 15000 ? 16.35 : allow >= 9000 ? 9.8 : 5.6;
            int ok = allow > 5000 && v <= lim;
            if (!ok && sk.hv_grace && (now_ns - sk.hv_clear_ns) < 700000000ull && v <= sk.v_at_clear + 0.25) ok = 1;   /* falling after the contract ended */
            if (!ok && !SK.att && sk.hv_grace && (now_ns - sk.hv_clear_ns) < 700000000ull && v <= sk.v_at_clear + 0.25) ok = 1;
            if (!ok && sim_inject_hv_limit > 0.0 && v <= sim_inject_hv_limit) ok = 1;
            sim_check(ok, "port %d VBUS %.3f V above the permitted level (hv_ok %d hv_mv %d contract %d)", p, v, SK.hv_ok, SK.hv_mv, SK.contract_mv);
        } else sim_checks++;
        if (sw) sink_swap();
    }
}

/* ---------------- time ---------------- */
static uint64_t next_analog, next_tick_cb;
static void advance_us(uint64_t us)
{
    for (uint64_t k = 0; k < us; k++) {
        now_ns += 1000ull;
        if (tim_run && now_ns >= tim_next) { if (tim7.SR & 1u) tim_missed++; tim7.SR |= 1u; tim_next += 100000ull; }
        ucpd_step(0); ucpd_step(1);
        sink_step();
        if (sim_sink2) { sink_swap(); sink_step(); sink_swap(); }
        if (now_ns >= next_analog) { next_analog += 10000ull; analog_step(); invariants(); }
        if (now_ns >= next_tick_cb) {
            next_tick_cb += 100000ull;
            if (SK.att == 0) sk.hv_grace = sk.hv_grace && (now_ns - sk.hv_clear_ns) < 700000000ull;
            if (sim_sink2 && SKB.att == 0) skb.hv_grace = skb.hv_grace && (now_ns - skb.hv_clear_ns) < 700000000ull;
            if (sim_tick_cb) sim_tick_cb();
            if (now_ns / 1000ull >= sim_end_us) {
                if (sim_end_cb) sim_end_cb();
                fflush(stdout); fflush(stderr);
                _exit(sim_fails ? 1 : 0);
            }
        }
    }
}

/* ---------------- sync + dispatch ---------------- */
static void gpio_sync(void)
{
    cc_sim_step();
    for (int i = 0; i < 6; i++) {
        GPIO_TypeDef *x = &gpio[i];
        if (x->BSRR) { x->ODR |= x->BSRR & 0xFFFFu; x->ODR &= ~(x->BSRR >> 16); x->BSRR = 0; }
        if (x->BRR) { x->ODR &= ~(x->BRR & 0xFFFFu); x->BRR = 0; }
        /* v23: NTC_BIAS (PD5) is new telemetry hardware use: left out of the differential trace; its timing is tracked for the ADC model */
        uint32_t od = x->ODR, mo = x->MODER;
        if (i == 3) {
            od &= ~(1u << 5); mo &= ~(3u << 10);
            int on = ((x->ODR >> 5) & 1u) && (((x->MODER >> 10) & 3u) == 1u);
            if (on && !ntc_bias_prev) ntc_bias_t0 = now_ns;
            ntc_bias_prev = on;
        }
        if (i == 0) {   /* v23 PA4..PA6 NTC; v33 PA9/PA10 USART1, PA12 AMP_SD */
            od &= ~((1u << 9) | (1u << 10) | (1u << 12));
            mo &= ~(0x3F00u | (3u << 18) | (3u << 20) | (3u << 24));
        }
        if (i == 2) {   /* v26 PC2 LM_EN_SOL; v30 PC1 LM_EN_USB, PC4 ADC_VUSB, PC5 ADC_SOL; v33 PC8 TIM3 fan PWM; v42 PC7 FAN5V hold */
            od &= ~((1u << 1) | (1u << 2) | (1u << 4) | (1u << 5) | (1u << 7) | (1u << 8));
            mo &= ~((3u << 2) | (3u << 4) | (3u << 8) | (3u << 10) | (3u << 14) | (3u << 16));
        }
        if (i == 1) {   /* v30 PB3 CH224_PG; v33 PB4 TIM3 fan PWM, PB5 PWR_BTN */
            od &= ~((1u << 4) | (1u << 5));
            mo &= ~((3u << 6) | (3u << 8) | (3u << 10));
        }
        if (i == 3) {   /* v33: PD3 AUD_EN; v42: PD1 SYS_EN sample-as-input before output */
            od &= ~((1u << 1) | (1u << 3));
            mo &= ~((3u << 2) | (3u << 6));
        }
        if (i == 2 && (x->ODR & 6u) == 6u) sim_fail("PC1 and PC2 both HIGH (LM74800 enables must never overlap)");
        if (i == 2 && ((x->ODR >> 9) & 1u) != (uint32_t)pchg_prev) {   /* v28: PCHG_EN edges, ordered with the SYS_CTRL2 traffic */
            pchg_prev = (int)((x->ODR >> 9) & 1u);
            if (pchg_prev) { pchg_rise_ns = now_ns; sim_pchg_rise_ns = now_ns; sim_pchg_on = 1; sim_pchg_rises++; chgev(CHGEV_PCHG_H, 0); }
            else { sim_pchg_fall_ns = now_ns; sim_pchg_on = 0; sim_pchg_last_ms = (uint32_t)((now_ns - pchg_rise_ns) / 1000000ull); if (sim_pchg_last_ms > sim_pchg_max_ms) sim_pchg_max_ms = sim_pchg_last_ms; chgev(CHGEV_PCHG_L, 0); }
        }
        if (i == 2) afe_boot_sample(x);
        if (i == 2 && (x->ODR & 1u) != pc0_prev) { int first = pc0_prev == 0xFFFFFFFFu; pc0_prev = x->ODR & 1u; if (!first) chgev(pc0_prev ? CHGEV_CHG_EN : CHGEV_CHG_DIS, 0); }   /* the first sample is the reset value of ODR, not a pin level (the firmware writes ODR LOW before MODER) */
        if (od != odr_last[i]) { trace_ev(0x10u + (uint32_t)i, od, 0); odr_last[i] = od; TR("GPIO%c ODR 0x%04x", 'A' + i, (unsigned)x->ODR); }
        if (mo != moder_last[i]) { trace_ev(0x20u + (uint32_t)i, mo, 0); moder_last[i] = mo; }
    }
    int intl = pm[0].ocp_now || pm[1].ocp_now;
    gpio[1].IDR = 0xFFFFu & ~((intl ? 1u : 0u) << 7) & ~((pm[0].ocp_latched ? 1u : 0u) << 14) & ~((SP.ch224_low ? 1u : 0u) << 3) & ~((sim_btn_pressed ? 1u : 0u) << 5);   /* v30: PB3 CH224_PG; v33 PB5 released = 1 */
    {   /* v42: analog IDR=0 even if C159 is high; input sees C159; output follows ODR */
        uint32_t pd1_mode = (gpio[3].MODER >> 2) & 3u;
        uint32_t pd1;
        if (pd1_mode == 3u) pd1 = 0u;
        else if (pd1_mode == 1u) {
            pd1 = (gpio[3].ODR >> 1) & 1u;
            if (!pd1) { sim_pd1_saw_out_low = 1u; SP.c159 = 0; }
        } else pd1 = SP.c159 ? 1u : 0u;
        uint32_t pd9 = cc_alert_pin() ? 0u : 1u;
        gpio[3].IDR = (0xFFFFu & ~((pm[1].ocp_latched ? 1u : 0u) << 4) & ~(1u << 1) & ~(1u << 9)) | (pd1 << 1) | (pd9 << 9);
    }
    gpio[0].IDR = 0xFFFFu; gpio[5].IDR = 0xFFFFu; gpio[2].IDR = gpio[2].ODR;
}
static void sync_all(void)
{
    gpio_sync();
    if (rcc.CR & RCC_CR_HSION) rcc.CR |= RCC_CR_HSIRDY;
    if (rcc.CSR & RCC_CSR_LSION) rcc.CSR |= RCC_CSR_LSIRDY;
    rcc.CFGR &= ~RCC_CFGR_SWS;
    ucpd_sync(0); ucpd_sync(1);
    int run = (tim7.CR1 & 1u) && (tim7.DIER & 1u);
    if (run && !tim_run) tim_next = now_ns + 100000ull;
    tim_run = run;
}
static int irq_pending(int irq)
{
    if (irq == 8) return ((ucpd[0].SR & ucpd[0].IMR) & 0x3F7Fu) || ((ucpd[1].SR & ucpd[1].IMR) & 0x3F7Fu);
    if (irq == 18) return tim_run && (tim7.SR & 1u);
    return 0;
}
static uint64_t storm_ns; static uint32_t storm_n;
static void dispatch(void)
{
    for (int guard = 0; guard < 16; guard++) {
        if (primask) return;
        int best = -1; uint32_t bp = 99;
        static const int irqs[2] = {8, 18};
        for (int k = 0; k < 2; k++) { int i = irqs[k]; if (nvic_en[i] && !irq_act[i] && nvic_pr[i] < cur_prio && nvic_pr[i] < bp && irq_pending(i)) { best = i; bp = nvic_pr[i]; } }
        if (best < 0) return;
        if (storm_ns == now_ns) { if (++storm_n > 2000u) { sim_fail("interrupt storm (IRQ %d)", best); fflush(stderr); _exit(3); } } else { storm_ns = now_ns; storm_n = 0; }
        uint32_t save = cur_prio; cur_prio = bp; irq_act[best] = 1;
        if (best == 8) for (int p = 0; p < 2; p++) um[p].rxne_entry = (ucpd[p].SR & ucpd[p].IMR & (1u << 8)) != 0;
        if (best == 8) USB_UCPD1_2_IRQHandler(); else TIM7_LPTIM2_IRQHandler();
        if (best == 8) for (int p = 0; p < 2; p++) if (um[p].rxne_entry) { ucpd[p].SR &= ~(1u << 8); um[p].rxne_entry = 0; }
        sync_all();
        /* modelled execution time of this handler: time passes at the handler's priority, so a higher-priority IRQ still preempts */
        int cost = best == 8 ? SP.ucpd_cost_us : SP.tim_cost_us;
        for (int c = 0; c < cost; c++) { advance_us(1); sync_all(); if (best == 18) dispatch(); }
        irq_act[best] = 0; cur_prio = save;
    }
}
/* v13: modelled main-loop stall (e.g. the v12 ADC timeout of ~600 ms): time passes and the interrupts run, the main loop does not */
static int stall_done; uint64_t sim_stall_at_us, sim_stall_len_us;
static void main_stall_check(void)
{
    if (!SP.main_stall_us || stall_done || cur_prio != 256 || primask) return;
    if (ram_r32(0xE0u) != 10u && ram_r32(0xE0u + 0xA0u) != 10u) return;          /* PS_PDTRANS */
    stall_done = 1; sim_stall_at_us = now_ns / 1000ull;
    uint64_t end = now_ns + (uint64_t)SP.main_stall_us * 1000ull;
    while (now_ns < end) { advance_us(1); sync_all(); dispatch(); }
    sim_stall_len_us = now_ns / 1000ull - sim_stall_at_us;
}
static void hook(void) { hook_no++; sync_all(); dispatch(); main_stall_check(); }

GPIO_TypeDef *sim_gpio(int n) { hook(); return &gpio[n]; }
RCC_TypeDef *sim_rcc(void) { hook(); return &rcc; }
I2C_TypeDef *sim_i2c(int n) { hook(); return &i2c[n]; }
UCPD_TypeDef *sim_ucpd(int n) { hook(); return &ucpd[n]; }
SYSCFG_TypeDef *sim_syscfg(void) { hook(); return &syscfg; }
TIM_TypeDef *sim_tim7(void) { hook(); return &tim7; }
TIM_TypeDef *sim_tim3(void) { hook(); return &tim3; }
IWDG_TypeDef *sim_iwdg(void) { hook(); iwdg.SR = 0; return &iwdg; }
USART_TypeDef *sim_usart1(void)
{
    hook();
    if (usart1.TDR <= 0xFFu) {
        if (sim_uart_tx_n + 1u < sizeof sim_uart_tx) sim_uart_tx[sim_uart_tx_n++] = (char)usart1.TDR;
        usart1.TDR = 0x100u;
    }
    usart1.ISR |= USART_ISR_TXE_TXFNF | USART_ISR_TC;
    if (sim_uart_rx_i < sim_uart_rx_n) {
        usart1.RDR = (uint8_t)sim_uart_rx[sim_uart_rx_i];
        usart1.ISR |= USART_ISR_RXNE_RXFNE;
    } else usart1.ISR &= ~USART_ISR_RXNE_RXFNE;
    return &usart1;
}
uint32_t sim_usart1_rdr(void)
{
    uint32_t v;
    (void)sim_usart1();
    v = usart1.RDR;
    if (sim_uart_rx_i < sim_uart_rx_n) sim_uart_rx_i++;
    if (sim_uart_rx_i < sim_uart_rx_n) {
        usart1.RDR = (uint8_t)sim_uart_rx[sim_uart_rx_i];
        usart1.ISR |= USART_ISR_RXNE_RXFNE;
    } else usart1.ISR &= ~USART_ISR_RXNE_RXFNE;
    return v;
}
SysTick_Type *sim_systick(void)
{
    hook_no++;
    sync_all();
    if (cur_prio == 256) { advance_us(1); i2c_step(0); i2c_step(1); }
    dispatch();
    main_stall_check();
    systick.VAL = (uint32_t)(0xFFFFFFull - ((now_ns * 16ull / 1000ull) & 0xFFFFFFull));
    return &systick;
}

/* ADC: STM32G0B1 model (RM0444 Rev 6 ch. 15), v13.
 *  - register writes are detected on the next access (shadow registers), time between accesses is applied by adc_advance()
 *  - CHSELR / CCRDY (15.3.8, 15.8.3): CHSELR is taken only while ADSTART = 0; a write while CCRDY = 1 is ignored; CCRDY rises
 *    ADC_CCRDY_NS later; ADSTART written before CCRDY is ignored; ISR bits are rc_w1
 *  - regular sequence: the channels set in CHSELR, ascending, software trigger, CONT = 0; one conversion = sampling 160.5 + 12.5 cycles
 *    (SMP = 7) = 173 ADC cycles; CKMODE = 0 -> asynchronous clock = HSI16 / 1 -> 10.8 us
 *  - EOC at each end of conversion, EOS at the end of the sequence, ADSTART cleared by hardware at EOS (15.8.4)
 *  - overrun (15.5.2): a conversion ends while EOC is still 1 -> OVR = 1; OVRMOD = 0: DR keeps the old data, the new one is discarded;
 *    OVRMOD = 1: DR overwritten. Reading DR clears EOC.
 *  - ADSTP aborts the sequence; ADSTP and ADSTART cleared after ADC_STOP_NS
 */
#define ADC_CONV_NS   10812ull
#define ADC_CCRDY_NS   1000ull
#define ADC_STOP_NS    1000ull
static uint64_t adc_t_ns;                 /* model time already applied */
static uint32_t sh_isr, sh_cr, sh_chselr, sh_cfgr1;
static int adc_run, adc_pos, adc_nseq, adc_seq[19];
static uint64_t adc_end_ns, adc_ccrdy_ns, adc_stop_ns;
static int adc_ccrdy_pend, adc_stop_pend, adc_eoc_read;
long adc_stat_conv, adc_stat_ovr, adc_stat_chselr_ignored, adc_stat_start_ignored, adc_stat_stops;
static int32_t adc_sample_idx(int i)
{
    double mv = 0;
    if (i < 2) { pm_t *q = &pm[i]; mv = ((q->tc0 & 0x30u) == 0x10u) ? q->i_path * 420.0 : 0.0; return (int32_t)(mv * 4095.0 / 3316.0); }
    if (i < 4) { mv = pm[i - 2].vb * 1000.0 + SP.vbus_adc_off_mv[i - 2]; if (mv < 0) mv = 0; return (int32_t)(mv * 49140.0 / 371392.0); }
    mv = vpack * 1000.0; return (int32_t)(mv * 159705.0 / 779260.0);
}
static int32_t adc_sample_v23(int ch)
{
    double vdda = SP.vdda_mv ? (double)SP.vdda_mv : 3300.0;
    if (ch >= 4 && ch <= 6) {   /* NTC divider: 10 k pull-up to NTC_BIAS (PD5, push-pull high), NTC to GND, 100 nF across the NTC: first order settling */
        sim_ntc_reads++;
        if (!ntc_bias_prev) { sim_ntc_nobias++; return 0; }
        double r = SP.ntc_r[ch - 4], rp = 10000.0;
        if (r == 0.0) r = 10000.0;
        if (r < 0.0) r = 1e12;
        double age = (double)(now_ns - ntc_bias_t0) * 1e-9, tau = (rp * r / (rp + r)) * 100e-9;
        uint64_t age_us = (now_ns - ntc_bias_t0) / 1000ull;
        if (age_us < sim_ntc_bias_age_min_us) sim_ntc_bias_age_min_us = age_us;
        double f = r / (r + rp) * (1.0 - exp(-age / tau));
        return (int32_t)(4095.0 * f + 0.5);
    }
    if (ch == 12) {
        if (!(adc_common.CCR & ADC_CCR_TSEN)) { sim_ts_reads_off++; return 0; }
        double t = SP.mcu_set ? SP.mcu_c10 / 10.0 : 30.0;
        double code3 = sim_otp_ts_cal1 + (double)(sim_otp_ts_cal2 - sim_otp_ts_cal1) * (t - 30.0) / 100.0;
        return (int32_t)(code3 * 3000.0 / vdda + 0.5);
    }
    if (!(adc_common.CCR & ADC_CCR_VREFEN)) { sim_ts_reads_off++; return 0; }
    return (int32_t)((double)sim_otp_vrefint_cal * 3000.0 / vdda + 0.5);
}
static int32_t adc_sample_v30(int ch)
{
    int mv = ch == 17 ? SP.vusb_mv : SP.vsol_mv;
    if (ch == 17 && SP.loop_couple >= 0 && SP.loop_couple <= 1) mv = (int)(pm[SP.loop_couple].vb * 1000.0 + 0.5);
    if (mv < 0) mv = 0;
    return (int32_t)((double)mv * 4095.0 / (3316.0 * 11.0) + 0.5);   /* pin = rail / 11, firmware assumes VDDA 3316 mV */
}
static int32_t adc_sample(int ch)
{
    int i = ch == 0 ? 0 : ch == 1 ? 1 : ch == 8 ? 2 : ch == 9 ? 3 : ch == 10 ? 4 : -1;
    int32_t v = i < 0 ? ((ch >= 4 && ch <= 6) || ch == 12 || ch == 13 ? adc_sample_v23(ch) : (ch == 17 || ch == 18 ? adc_sample_v30(ch) : 0)) : adc_sample_idx(i);
    if (SP.adc_noise_lsb) v += (int32_t)(rand() % (2 * SP.adc_noise_lsb + 1)) - SP.adc_noise_lsb;
    if (v < 0) v = 0;
    if (v > 4095) v = 4095;
    return v;
}
static void adc_conv_done(void)
{
    int32_t v = adc_sample(adc_seq[adc_pos]);
    adc_stat_conv++;
    if (adc.ISR & ADC_ISR_EOC) {
        adc.ISR |= ADC_ISR_OVR; adc_stat_ovr++;
        if (adc.CFGR1 & (1u << 12)) adc.DR = (uint32_t)v;       /* OVRMOD = 1 */
    } else {
        adc.DR = (uint32_t)v; adc.ISR |= ADC_ISR_EOC;
    }
    adc_pos++;
    if (adc_pos >= adc_nseq) { adc.ISR |= ADC_ISR_EOS; adc.CR &= ~ADC_CR_ADSTART; adc_run = 0; }
    else adc_end_ns += ADC_CONV_NS;
}
static void adc_advance(void)
{
    uint64_t target = now_ns;
    while (adc_t_ns < target) {
        uint64_t nx = target;
        if (adc_run && adc_end_ns < nx) nx = adc_end_ns;
        if (adc_ccrdy_pend && adc_ccrdy_ns < nx) nx = adc_ccrdy_ns;
        if (adc_stop_pend && adc_stop_ns < nx) nx = adc_stop_ns;
        adc_t_ns = nx;
        if (adc_ccrdy_pend && adc_t_ns >= adc_ccrdy_ns) { adc_ccrdy_pend = 0; adc.ISR |= ADC_ISR_CCRDY; }
        if (adc_stop_pend && adc_t_ns >= adc_stop_ns) { adc_stop_pend = 0; adc.CR &= ~(ADC_CR_ADSTP | ADC_CR_ADSTART); adc_run = 0; }
        if (adc_run && adc_t_ns >= adc_end_ns) adc_conv_done();
    }
}
ADC_Common_TypeDef *sim_adc_common(void) { hook(); return &adc_common; }
ADC_TypeDef *sim_adc(void)
{
    hook();
    /* ---- writes made by the firmware since the previous access ---- */
    /* ISR is rc_w1 and the firmware always writes a plain mask (ISR = BITS), so a write is visible unless the mask equals the current value.
       A plain store cannot be distinguished from "no write" in that one case; the firmware never does it (it clears CCRDY while ADRDY = 1). */
    uint32_t hw_isr = sh_isr;
    if (adc.ISR != sh_isr) hw_isr &= ~adc.ISR;       /* bits the firmware wrote 1 to are cleared */
    adc.ISR = hw_isr;
    uint32_t cr_w = adc.CR & ~sh_cr;                 /* CR bits set by the firmware */
    if (adc.CR & ADC_CR_ADCAL) adc.CR &= ~ADC_CR_ADCAL;
    if (cr_w & ADC_CR_ADSTP) {
        if (adc.CR & ADC_CR_ADSTART) { adc_stop_pend = 1; adc_stop_ns = now_ns + ADC_STOP_NS; adc_run = 0; adc_stat_stops++; }
        else adc.CR &= ~ADC_CR_ADSTP;
    }
    if (adc.CHSELR != sh_chselr) {
        if ((adc.CR & ADC_CR_ADSTART) || (adc.ISR & ADC_ISR_CCRDY)) { adc.CHSELR = sh_chselr; adc_stat_chselr_ignored++; }
        else { adc_ccrdy_pend = 1; adc_ccrdy_ns = now_ns + ADC_CCRDY_NS; }
    }
    if (cr_w & ADC_CR_ADSTART) {
        if (!(adc.ISR & ADC_ISR_CCRDY) || !(adc.CR & ADC_CR_ADEN) || adc_stop_pend) { adc.CR &= ~ADC_CR_ADSTART; adc_stat_start_ignored++; }
        else if (!adc_run) {
            adc_nseq = 0;
            for (int c = 0; c < 19; c++) if (adc.CHSELR & (1u << c)) adc_seq[adc_nseq++] = c;
            if (adc_nseq == 0) adc.CR &= ~ADC_CR_ADSTART;
            else { adc_run = 1; adc_pos = 0; adc_end_ns = now_ns + ADC_CONV_NS; }
        }
    }
    adc_advance();
    /* ---- DR read: this access is a read if the previous access saw EOC set and EOC is still set now ---- */
    if (adc_eoc_read && (adc.ISR & ADC_ISR_EOC)) adc.ISR &= ~ADC_ISR_EOC;
    adc_eoc_read = (adc.ISR & ADC_ISR_EOC) != 0u;
    if (adc.CR & ADC_CR_ADEN) adc.ISR |= ADC_ISR_ADRDY;
    adc.ISR &= 0x3FFFu;                              /* no flag above bit 13 */
    sh_isr = adc.ISR; sh_cr = adc.CR; sh_chselr = adc.CHSELR; sh_cfgr1 = adc.CFGR1;
    return &adc;
}

/* ---------------- setup / queries ---------------- */
void sim_ch224_spr(uint32_t n, const uint32_t *mv, const uint32_t *ma)
{
    uint32_t i;
    uint16_t hdr;
    memset(SP.ch224_src, 0, sizeof SP.ch224_src);
    if (!n || n > 7u || !mv || !ma) return;
    hdr = (uint16_t)((n << 12) | 1u);
    SP.ch224_src[0] = (uint8_t)hdr;
    SP.ch224_src[1] = (uint8_t)(hdr >> 8);
    for (i = 0; i < n; i++) {
        uint32_t pdo = ((mv[i] / 50u) << 10) | (ma[i] / 10u);
        uint8_t *p = SP.ch224_src + 2u + i * 4u;
        p[0] = (uint8_t)pdo;
        p[1] = (uint8_t)(pdo >> 8);
        p[2] = (uint8_t)(pdo >> 16);
        p[3] = (uint8_t)(pdo >> 24);
    }
}
void sim_ch224_spr_20v(uint32_t ma20)
{
    uint32_t mv[4] = {5000u, 9000u, 15000u, 20000u};
    uint32_t ma[4] = {3000u, 3000u, 2000u, ma20};   /* 15 V 2 A: 30 W ties 20 V 1.5 A, higher V wins */
    sim_ch224_spr(4u, mv, ma);
    if (ma20) SP.ch224_cur = (int)(ma20 / 50u);
}

void sim_reset(void)
{
    sk_p = &ska; sim_sk_cur = &SKA; memset(&SKA, 0, sizeof SKA); memset(&SKB, 0, sizeof SKB); memset(&ska, 0, sizeof ska); memset(&skb, 0, sizeof skb);
    sim_sink2 = SP.sink2_en; s2_port = 1 - SP.sink_port; s2_cc = SP.sink2_cc ? SP.sink2_cc : 1; s2_max = SP.sink2_max_mv; memset(pm, 0, sizeof pm); memset(um, 0, sizeof um); memset(im, 0, sizeof im);
    tps_reset(&pm[0]); tps_reset(&pm[1]);
    pm[0].tc0 = pm[1].tc0 = 0x08;
    memset(bq, 0, sizeof bq);
    cc_last_ns = 0; sim_cc_ready_n = 0; sim_cc_pd9_stick = 0; cc_q34_until = 0;
    sim_cc_counts = (int16_t)SP.cc_raw; sim_cc_w1c_ignore = SP.cc_w1c_ignore;
    sim_bq_ship_n = sim_bq_boot_n = sim_afe_pulses = sim_ship_bad = 0; sim_afe_pulse_us = sim_ship_gap_us = 0; bq_ship_st = bq_off = bq_ovrd_stuck = afe_pulse_on = 0; bq_ready_ns = 0;
    sim_chg_n = 0; pc0_prev = 0xFFFFFFFFu;
    bq[5] = (uint8_t)SP.bq_sc2_init;
    if (SP.bq_stat_init) bq[0] = (uint8_t)SP.bq_stat_init;
    if (SP.bq_ovrd_stick_boot) { bq[0] |= 0x10u; bq_ovrd_stuck = 1; }
    sim_u1_defaults(); u1_on = SP.u1_en; sim_u1_writes = sim_u1_first_reg = sim_u1_bad_writes = 0;
    memset(inar, 0, sizeof inar);
    for (int i = 0; i < 5; i++) { uint32_t raw = (i == 3) ? 0u : 10137u; bq[0x0C + 2 * i] = (uint8_t)(raw >> 8); bq[0x0D + 2 * i] = (uint8_t)raw; }
    bq[0x2A] = (uint8_t)(10137u >> 8); bq[0x2B] = (uint8_t)10137u;
    bq[0x09] = 0xAC; bq[0x0A] = 0x97;
    ucpd[0].TXDR = ucpd[1].TXDR = SENT; i2c[0].TXDR = i2c[1].TXDR = SENT;
    now_ns = 0; next_analog = 10000ull; next_tick_cb = 100000ull;
    stall_done = 0; sim_stall_at_us = sim_stall_len_us = 0; adc_t_ns = 0; sh_isr = sh_cr = sh_chselr = sh_cfgr1 = 0; adc_run = adc_pos = adc_nseq = 0; adc_ccrdy_pend = adc_stop_pend = adc_eoc_read = 0;
    memset(&adc, 0, sizeof adc); memset(&adc_common, 0, sizeof adc_common);
    sim_aux_att = 0; ntc_bias_prev = 0; ntc_bias_t0 = 0; sim_ntc_nobias = sim_ntc_reads = sim_ts_reads_off = 0; sim_ntc_bias_age_min_us = ~0ull;
    if (SP.tcpp_ocp_a <= 0) SP.tcpp_ocp_a = 4.2;
    if (!SP.sink_rev) SP.sink_rev = 3;
    if (!SP.sink_cc) SP.sink_cc = 1;
    if (!SP.sink_gcrc_delay_us) SP.sink_gcrc_delay_us = 40;
    if (!SP.sink_resp_delay_us) SP.sink_resp_delay_us = 2000;
    srand(SP.seed ? SP.seed : 1u);
    memset(&tim3, 0, sizeof tim3); memset(&usart1, 0, sizeof usart1); memset(&iwdg, 0, sizeof iwdg);
    usart1.TDR = 0x100u; usart1.ISR = USART_ISR_TXE_TXFNF | USART_ISR_TC;
    sim_btn_pressed = 0; sim_uart_rx_n = sim_uart_rx_i = sim_uart_tx_n = 0;
    sim_pd1_saw_out_low = 0;
    for (int gi = 0; gi < 6; gi++) {
        memset(&gpio[gi], 0, sizeof gpio[gi]);
        gpio[gi].MODER = 0xFFFFFFFFu;   /* STM32G0 reset: analog */
        odr_last[gi] = 0;
        moder_last[gi] = 0xFFFFFFFFu;
    }
}
double sim_vbus(int p) { return pm[p].vb; }
double sim_vtps(int p) { return pm[p].vt; }
int sim_tps_en(int p) { return pm[p].en; }
int sim_gate(int p) { return pm[p].gate; }
uint32_t sim_tps_ref(int p) { return pm[p].ref_committed; }
uint8_t sim_tcpp_reg0(int p) { return pm[p].tc0; }
int sim_tcpp_ocp(int p) { return pm[p].ocp_latched; }
uint32_t sim_tcpp_trips(int p) { return ocp_trips[p]; }

uint8_t sim_bq_reg(int r) { return bq[r & 0x5F]; }
void sim_chg_ev_reset(void) { sim_chg_n = 0; }
void sim_bq_set(int r, uint8_t v) { bq[r & 0x5F] = v; }   /* v23 test injection (SYS_CTRL1 TEMP_SEL, ...) */
void sim_bq_cell_mv(int i, int32_t mv)
{
    int32_t adc;
    if (i < 0 || i > 4) return;
    adc = (mv * 1000) / 365;
    if (adc < 0) adc = 0;
    if (adc > 0x3FFF) adc = 0x3FFF;
    bq[0x0C + 2 * i] = (uint8_t)((adc >> 8) & 0x3F);
    bq[0x0D + 2 * i] = (uint8_t)(adc & 0xFF);
}
uint32_t sim_gpio_moder(int n) { return gpio[n].MODER; }
uint32_t sim_gpio_odr(int n) { return gpio[n].ODR; }
uint32_t sim_gpio_pupdr(int n) { return gpio[n].PUPDR; }
uint32_t sim_i2c_6b, sim_u1_writes, sim_u1_first_reg, sim_u1_bad_writes;
uint8_t sim_u1_reg(int r) { return u1r[r & 0xFF]; }
void sim_u1_set(int r, uint8_t v) { u1r[r & 0xFF] = v; }
void sim_u1_power(int on) { u1_on = on; }
void sim_u1_defaults(void)
{
    memset(u1r, 0, sizeof u1r);
    u1r[0x00] = 0x10; u1r[0x02] = 0x40; u1r[0x03] = 0x06; u1r[0x06] = 0x40; u1r[0x07] = 0x06; u1r[0x08] = 0x48; u1r[0x09] = 0x03; u1r[0x14] = 0x0F; u1r[0x15] = 0x1D; u1r[0x17] = 0xC9; u1r[0x18] = 0xC0; u1r[0x1A] = 0x20; u1r[0x2B] = 0x60;
    u1r[0x22] = 0x80;                                   /* PG_STAT = 1, TS normal, no faults */
    u1r[0x31] = 0x01; u1r[0x32] = 0x17; u1r[0x37] = 0x71; u1r[0x38] = 0x03;   /* VAC 11778 mV, TS 86 % */
}
