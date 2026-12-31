/* Host board simulator for typec5v v11/v12: register-level STM32G0B1 peripherals used by main.c / pd_phy.c, the I2C devices
 * (TPS55289 x2, TCPP02 x2, BQ76920), a lumped electrical model of both ports and a USB PD sink modelled on a Galaxy Tab S10+. */
#ifndef SIM_H
#define SIM_H
#include <stdint.h>

typedef struct {
    int tim_cost_us, ucpd_cost_us;      /* modelled ISR execution time (time advanced after each ISR) */
    double gain_err[2];                 /* TPS VOUT gain error per port (U5 bench: 9.14 / 9.007 - 1 = +1.5 %) */
    int adc_noise_lsb;
    uint32_t seed;
    int sink_port;                      /* 0 = J2, 1 = J3 (the Tab) */
    int sink_cc;                        /* 1 or 2 */
    int sink_rev;                       /* 2 or 3 */
    int sink_no_pd;                     /* never answers PD at all (no GoodCRC) */
    int sink_req_pos;                   /* 0 = highest fixed PDO <= sink_max_mv */
    int sink_max_mv;                    /* v14: highest fixed PDO voltage the sink picks by itself, 0 = 9000 (Tab S10+ in Fixed mode); 20000 = Anker-like */
    int trans_load_set; uint32_t i_trans_ma;   /* v14: != 0: sink load during a transition (Accept .. PS_RDY) is i_trans_ma instead of i_5v_ma */
    int vbus_adc_off_mv[2];             /* v14: added to what the ADC sees on VBUS1/VBUS2 (sensing fault injection for the OVP/UVP threshold tests) */
    uint32_t sink_req_ma;               /* 0 = min(PDO max, 3000) */
    uint32_t sink_rdo_override;         /* != 0: raw RDO sent instead */
    int sink_gcrc_delay_us;             /* sink GoodCRC turnaround */
    int sink_resp_delay_us;             /* sink Request delay after Source_Capabilities GoodCRC */
    int sink_drop_gcrc;                 /* drop (no GoodCRC, no processing) the next N messages */
    int sink_drop_type;                 /* 0 = any type, else only this control/data type (data types + 0x100) */
    uint32_t i_def_ma, i_5v_ma, i_9v_ma;
    uint32_t i_extra_ma;                /* added to the sink load (overload / OCP tests) */
    double tcpp_ocp_a;                  /* TCPP02 OCP trip (35..45 mV / 10 mR) */
    int inrush;                         /* v18: 1 = model the TCPP02 gate turn-on (VGS ramp over tcpp_ton_us) with the real node separation instead of an instant charge share */
    double sink_cap_uf;                 /* v18: extra capacitance on the connector side (sink input), uF */
    double tcpp_ton_us, r_loop, inrush_trip_us;   /* v18 inrush model: gate turn-on time (default 1000), loop resistance (default 0.062 ohm), OCP response (default 5 us) */
    int rx_paysz_extra;                 /* RX_PAYSZ reports this many more bytes (CRC included variant) */
    int sink_get_src_cap_ms;            /* != 0: sink sends Get_Source_Cap every N ms in READY */
    int sink_wait_n;                    /* answer Wait instead of ... (unused by the sink: source side) */
    int strict_tsrc_turnon;             /* fail if tSrcTurnOn after a hard reset > 275 ms */
    int trace;                          /* print a readable trace to stderr */
    double ntc_r[3];                    /* v23: NTC resistance (ohm) on PA4 / PA5 / PA6; 0 = 10 k (25 C), < 0 = open (not populated) */
    int mcu_set, mcu_c10;               /* v23: STM32 die temperature (0.1 C) seen by the temperature sensor channel when mcu_set */
    int vdda_mv;                        /* v23: VDDA, 0 = 3300 mV */
    int bq_ts1_set, bq_ts1_raw;         /* v23: BQ76920 TS1 ADC value (14 bit); default 3141 = 1.200 V = 25 C die temperature */
    int aux_load_ma;                    /* v23: load of the Rd-only auxiliary sink on the port without the PD sink, 0 = 500 mA */
    int sink2_en, sink2_cc, sink2_max_mv;   /* v24: second PD sink on the port that is not SP.sink_port (CC, highest fixed PDO voltage it picks by itself, 0 = 9000); the other sink_* parameters are shared */
    int u1_en;                          /* v26: a BQ25756 (0x6B on I2C2) is present and powered */
    int vusb_mv, vsol_mv;               /* v30: J1 VBUS_IN_F and J5 SOL_F in mV, seen through the 11:1 dividers on PC4 / PC5 */
    int ch224_low;                      /* v30: 1 = CH224_PG (PB3) pulled LOW = PD contract */
    int bq_sc2_init;                    /* v27: SYS_CTRL2 value the BQ76920 powers up with (the AFE keeps it across an MCU reset) */
    int pk_model;                       /* v28: 1 = PACK_P follows PCHG_EN / DSG_ON / floating decay (starts at 0 V) instead of the constant 14.8 V */
    double pk_decay_vps;                /* v28: floating PACK_P decay (V/s) with PCHG_EN and DSG_ON both off (bench 2026-12-18: 4.7 V/s with the J13 NTC fitted, a loaded pack is worse) */
    int pk_never_up;                    /* v28: the precharge path never raises PACK_P (no pack / open fuse) */
    int bq_wr_nack_pchg;                /* v28: from the first PCHG_EN rising edge on, the BQ76920 NACKs every register write (NBYTES >= 2); reads still work */
    int bq_dsg_ignored;                 /* v28: the BQ76920 accepts SYS_CTRL2 writes but DSG_ON never sets */
    double pchg_slack_ms;               /* v28: allowed overshoot of the 1000 ms PCHG_EN limit in the simulator's invariant */
    uint32_t main_stall_us;             /* v13: stall the main loop (ISRs keep running) once, when a port is in PS_PDTRANS */
    int loop_couple;                    /* v33: 0/1 = J1 vusb_mv follows that port VBUS (self-loopback); < 0 = off */
    int ch224_cur;                      /* v35: CH224Q reg 0x50 CURRENT_DATA, 50 mA / LSB; 0 = unread / non-PD */
    int ch224_addr23;                   /* v35: 1 = CH224Q answers at 0x23 instead of 0x22 */
    uint8_t ch224_src[48];              /* v52: CH224 0x60 SRCCAP (header + PDOs) */
    int ch224_vwr;                      /* v52: last 0x0A write, -1 = none, 0..4 = SPR */
    int bq_stat_init;                   /* v38: SYS_STAT at BQ76920 power-up / sim_reset */
    int bq_ovrd_stick_boot;             /* v38: boot with stuck OVRD_ALERT until SHIP + AFE_BOOT */
    int c159;                           /* v42: 1 = C159 charged at MCU reset (SYS_EN pad high while PD1 analog) */
    int cc_raw;                         /* v43: BQ76920 CC (0x32/0x33) int16 after each CC_READY */
    int cc_w1c_ignore;                  /* v43: 1 = SYS_STAT 0x80 write-1-to-clear is ignored */
} sim_params_t;
extern uint32_t sim_cc_ready_n;
void sim_cc_set(int16_t v);
void sim_cc_pd9_hold(int on);
void sim_cc_w1c_fail(int on);
extern sim_params_t SP;

typedef struct {   /* sink observations, read by the scenarios */
    int att, st, rev_neg, contract_mv, accepted_mv, hv_ok, hv_mv;   /* v14: hv_mv = voltage of the Accepted Request above 5 V (9000/15000/20000) */
    uint32_t caps_rx, caps_bad, req_tx, accept_rx, reject_rx, wait_rx, psrdy_rx, psrdy_ok, psrdy_badv, ns_rx, sr_rx, sr_tx, hr_rx, hr_tx,
             gcrc_tx, gcrc_rx, dup_rx, proto_err, retries, tx_fail, unexpected_vbus_loss, other_rx, dropped;
    uint32_t gcrc_lat_max_us;           /* our GoodCRC start after the sink's EOP */
    uint64_t t_first_caps_us, t_vsafe5_us, t_accept_gcrc_us, t_psrdy_us, t_req_us;
    uint32_t first_caps_ms_max;         /* vSafe5V -> first Source_Capabilities */
    uint32_t hr_off_ms_min, hr_turnon_ms_max;
    uint32_t caps[7]; int ncaps;
    uint32_t log_n; uint16_t log[256]; uint64_t log_t[256];   /* 0x1xx rx control, 0x2xx rx data, 0x4xx sink tx control, 0x8xx sink tx data, 0xF00 HR rx, 0xF01 HR tx */
} sink_obs_t;
extern sink_obs_t SKA, SKB, *sim_sk_cur;
#define SK (*sim_sk_cur)   /* v24: the active sink; outside sim.c it is always the primary one */
#define SK2 SKB            /* observations of the second PD sink (SP.sink2_en) */
extern int sim_sink2;

typedef struct { uint64_t t_us; int port; uint32_t ref; } refw_t;
extern refw_t ref_log[512]; extern uint32_t ref_log_n;

/* firmware entry (main.c main renamed) */
int fw_main(void);
/* scenario callback, every 100 us of simulated time */
extern void (*sim_tick_cb)(void);
extern void (*sim_end_cb)(void);
extern uint64_t sim_end_us;

void sim_reset(void);
uint64_t sim_us(void);
void sim_fail(const char *fmt, ...);
void sim_check(int ok, const char *fmt, ...);
extern long sim_checks, sim_fails;
extern int sim_ref_lenient;
extern double sim_inject_hv_limit;

uint32_t ram_r32(uint32_t off);
void ram_w32(uint32_t off, uint32_t v);

void sink_attach(void);
void sink_detach(void);
void sink_send_ctrl(int type);
void sink_send_data(int type, const uint32_t *obj, int n);
void sink_send_raw(uint16_t hdr, const uint32_t *obj, int n);
void sink_send_raw_id(uint16_t hdr, const uint32_t *obj, int n);
void sink_send_hard_reset(void);
void sink2_attach(void);            /* v24: second PD sink */
void sink2_detach(void);
void sink2_send_data(int type, const uint32_t *obj, int n);
void aux_attach(void);              /* v23: Rd-only sink (no PD) on the port that is not SP.sink_port */
void aux_detach(void);
void aux_send_hard_reset(void);
extern int sim_aux_att;
extern uint32_t sim_ntc_nobias, sim_ntc_reads, sim_ts_reads_off;   /* v23: ADC reads of an NTC channel with NTC_BIAS low; of IN12 / IN13 with TSEN / VREFEN clear */
extern uint64_t sim_ntc_bias_age_min_us;

double sim_vbus(int p);
double sim_vtps(int p);
int sim_tps_en(int p);
int sim_gate(int p);
uint32_t sim_tps_ref(int p);
uint8_t sim_tcpp_reg0(int p);
int sim_tcpp_ocp(int p);
uint32_t sim_tcpp_trips(int p);
extern double sim_inrush_peak_a[2];
uint64_t sim_trace_hash(void);
uint64_t sim_trace_hash_notime(void);
uint64_t sim_trace_hash_streams(void);   /* v23: order-insensitive between devices, reads left out */
void sim_trace_streams_dump(void);
uint64_t sim_trace_n(void);
extern uint64_t sim_stall_at_us, sim_stall_len_us;
extern long adc_stat_conv, adc_stat_ovr, adc_stat_chselr_ignored, adc_stat_start_ignored, adc_stat_stops;
#endif
/* v15 test injection */
extern uint8_t tc_r1_xor[2], tc_r2_xor[2];
extern uint8_t bq_prot_stuck;
extern uint32_t sim_bq_ship_n, sim_bq_boot_n, sim_afe_pulses, sim_ship_bad; extern uint64_t sim_afe_pulse_us, sim_ship_gap_us;   /* v29: BQ76920 SHIP / AFE_BOOT (PC11) model */
void sim_bq_ovrd_stick(void);   /* v29: SYS_STAT OVRD_ALERT 0x10 that every SYS_STAT clear re-latches until SHIP + AFE_BOOT */
extern uint32_t sim_pchg_rises, sim_pchg_last_ms, sim_pchg_max_ms, sim_bq_wr_nacks;
extern uint64_t sim_pchg_rise_ns, sim_pchg_fall_ns; extern int sim_pchg_on;
uint8_t sim_bq_reg(int r);
/* v27: ordered events of the charge path: PC0 (CHG_CE_MCU) edges and BQ76920 SYS_CTRL2 (0x05) writes / reads (a read of register 0x05 inside the 100 ms block read counts too) */
enum { CHGEV_CHG_DIS = 1, CHGEV_CHG_EN, CHGEV_WR, CHGEV_RD, CHGEV_PCHG_H, CHGEV_PCHG_L };   /* PC0 fell = charging disabled, PC0 rose = charging enabled (Q26 2N7002 inverts into U1 /CE); PC9 (PCHG_EN) edges */
#define SIM_CHGEV_MAX 2048
typedef struct { int ev; uint8_t v; uint64_t t_ns; } sim_chgev_t;
extern sim_chgev_t sim_chg_ev[SIM_CHGEV_MAX];
extern int sim_chg_n;
void sim_chg_ev_reset(void);
void sim_bq_set(int r, uint8_t v);
void sim_bq_cell_mv(int i, int32_t mv);
uint32_t sim_gpio_moder(int n);
uint32_t sim_gpio_odr(int n);
uint32_t sim_gpio_pupdr(int n);
extern uint32_t sim_pd1_saw_out_low;    /* v42: 1 if PD1 was ever a push-pull output driven low */
void sim_btn_set(int pressed);
void sim_uart_rx_str(const char *s);
const char *sim_uart_tx_buf(void);
uint32_t sim_uart_tx_len(void);
/* v26: BQ25756 model on I2C2 0x6B */
uint8_t sim_u1_reg(int r);
void sim_u1_set(int r, uint8_t v);
void sim_u1_defaults(void);              /* factory defaults = what a power-up or a watchdog expiry leaves */
void sim_u1_power(int on);               /* 0 = unpowered: every transfer NACKs */
void sim_ch224_spr(uint32_t n, const uint32_t *mv, const uint32_t *ma);
void sim_ch224_spr_20v(uint32_t ma20);   /* 5/9/15/20 V; 15 V is 2 A so 20 V 1.5 A wins a 30 W tie */
extern uint32_t sim_u1_writes, sim_u1_first_reg, sim_u1_bad_writes;   /* writes since boot, register of the first write, writes outside REG0x00/02/06/08/14/15/1A/2B */
extern uint32_t sim_i2c_6b;   /* I2C transfers addressed to the BQ25756 (0x6B) that were NACKed (the simulator has no BQ25756: v26 probes it, v23..v25 never did) */
/* v16 test injection / log */
extern uint8_t tps_st_force[2];
extern uint8_t tps_lim_log[2][16]; extern uint32_t tps_lim_n[2];
