/* v38 host unit tests for prod.h: button FSM, input select, loopback, fan curve, JSON, command parser, VAC_DPM, INA226, pack current, J1 ICHG, boot SYS_STAT recovery. */
#include <stdio.h>
#include <string.h>
#include "../prod.h"

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

int main(void)
{
    prod_btn_t b;
    prod_cmd_t c;
    prod_telem_t t;
    char js[PROD_JSON_MAX];
    uint32_t n, ev;

    prod_btn_init(&b);
    CHECK(prod_btn_step(&b, 1, 0, 0) == PROD_BTN_NONE, "idle");
    CHECK(prod_btn_step(&b, 0, 10, 0) == PROD_BTN_NONE, "press edge");
    CHECK(prod_btn_step(&b, 0, 40, 0) == PROD_BTN_NONE, "debounce not yet");
    ev = prod_btn_step(&b, 0, 50, 0);
    CHECK(ev == PROD_BTN_SHORT, "OFF start on press %u", ev);
    CHECK(prod_btn_step(&b, 1, 140, 0) == PROD_BTN_NONE, "OFF release is not a second start");

    prod_btn_init(&b);
    (void)prod_btn_step(&b, 0, 0, 1); (void)prod_btn_step(&b, 0, 40, 1);
    (void)prod_btn_step(&b, 1, 200, 1);
    ev = prod_btn_step(&b, 1, 240, 1);
    CHECK(ev == PROD_BTN_SHORT, "ON short %u", ev);

    prod_btn_init(&b);
    (void)prod_btn_step(&b, 0, 0, 1); (void)prod_btn_step(&b, 0, 40, 1);
    ev = prod_btn_step(&b, 0, 4040, 1);
    CHECK(ev == PROD_BTN_LONG, "ON long hold %u", ev);

    CHECK(prod_wake_off_short(PROD_WAKE_PB5, 1u) == 1u, "Stop tap released");
    CHECK(prod_wake_off_short(PROD_WAKE_PB5, 0u) == 0u, "Stop tap still held");
    CHECK(prod_wake_off_short(PROD_WAKE_WUT, 1u) == 0u, "WUT is not a button");

    CHECK(prod_in_sel(20000, 1, 12000, 0) == 1u, "J1 priority");
    CHECK(prod_in_sel(5000, 0, 0, 0) == 1u, "J1 voltage present without CH224_PG");
    CHECK(prod_in_sel(4499, 1, 0, 0) == 0u, "J1 below 4500 ignored even with PG");
    CHECK(prod_j1_ready(20000, 1, 0, 1, 20000, 0) == 1u, "picked 20 V + PG");
    CHECK(prod_j1_ready(20000, 1, 100, 0, 0, 0) == 0u, "PG without pick is not ready");
    CHECK(prod_j1_ready(20000, 0, 100, 1, 20000, 0) == 0u, "picked, wait PG");
    CHECK(prod_j1_ready(20000, 0, 1999, 0, 0, 0) == 0u, "hold until 2 s");
    CHECK(prod_j1_ready(12000, 0, 2000, 0, 0, 0) == 1u, "non-PD timeout");
    CHECK(prod_j1_ready(4000, 1, 0, 1, 20000, 0) == 0u, "below 4.5 V not ready");
    CHECK(prod_j1_ready(20000, 1, 200, 1, 15000, 0) == 0u, "wait 15 V settle");
    CHECK(prod_j1_ready(15000, 1, 200, 1, 15000, 0) == 1u, "15 V contract ready");
    CHECK(prod_j1_ready(11600, 1, 200, 1, 20000, 0) == 0u, "sag before first match");
    CHECK(prod_j1_ready(11600, 1, 200, 1, 20000, 1) == 1u, "contracted sag keeps U12");
    CHECK(prod_j1_ready(11600, 0, 200, 1, 20000, 1) == 1u, "contracted sag no PG");
    CHECK(prod_j1_ready(4000, 1, 200, 1, 20000, 1) == 0u, "unplug not ready");
    CHECK(prod_j1_unplug_commit(249) == 0u && prod_j1_unplug_commit(250) == 1u, "unplug 250 ms");
    CHECK(prod_iac_reset_on_unplug(1u, 1u) == 1u, "J1 unplug resets USB hunt");
    CHECK(prod_iac_reset_on_unplug(0u, 1u) == 0u, "J1 empty does not reset J5 hunt");
    CHECK(prod_iac_reset_on_unplug(0u, 0u) == 1u, "J5 unplug resets solar hunt");
    CHECK(prod_iac_reset_on_unplug(1u, 0u) == 0u, "J5 empty does not reset USB hunt");
    CHECK(prod_iac_reset_on_unplug(0xFFu, 1u) == 0u, "never hunted");
    CHECK(prod_dpm_should_recapture(0, 0, 19600, 0) == 1u, "first DPM capture");
    CHECK(prod_dpm_should_recapture(1, 19600, 11600, 20000) == 0u, "sag must not recapture");
    CHECK(prod_dpm_should_recapture(1, 19600, 11600, 20000) == 0u, "CE blink sag");
    CHECK(prod_dpm_should_recapture(1, 12000, 20000, 20000) == 1u, "PD step-up recaptures");
    CHECK(prod_dpm_should_recapture(1, 12000, 20000, 0) == 0u, "no req_mv is not a recapture");
    CHECK(prod_dpm_should_recapture(1, 19600, 21000, 20000) == 0u, "load dump inside 20 V contract");
    CHECK(prod_dpm_should_recapture(1, 19600, 4000, 20000) == 0u, "dip not a recapture");
    CHECK(prod_ch224_volt_code(5000) == 0u && prod_ch224_volt_code(9000) == 1u && prod_ch224_volt_code(12000) == 2u
          && prod_ch224_volt_code(15000) == 3u && prod_ch224_volt_code(20000) == 4u, "SPR codes");
    CHECK(prod_ch224_code_mv(0) == 5000u && prod_ch224_code_mv(4) == 20000u && prod_ch224_code_mv(5) == 0u, "code mv");
    CHECK(prod_ch224_volt_code(28000) == 0xFFu && prod_ch224_volt_code(0) == 0xFFu, "no 28 V / PPS");
    CHECK(prod_in_sel(0, 0, 12000, 1) == 0u, "J5 only");
    CHECK(prod_in_sel(0, 0, 0, 1) == 1u, "neither keeps last");
    CHECK(prod_auto_vac_dpm_mv(5000) == 4200u, "5 V -> 4200");
    CHECK(prod_auto_vac_dpm_mv(6499) == 4200u, "below 6500 -> 4200");
    CHECK(prod_auto_vac_dpm_mv(9000) == 7000u, "9000 -> 7000");
    CHECK(prod_auto_vac_dpm_mv(12000) == 9600u, "12000 -> 9600");
    CHECK(prod_auto_vac_dpm_mv(15000) == 12000u, "15000 -> 12000");
    CHECK(prod_auto_vac_dpm_mv(20000) == 16000u, "20000 -> 16000");
    CHECK(prod_auto_vac_dpm_mv(19600) == 15680u, "Anker 19.6 V -> 15680");
    CHECK(prod_ina_sys_ma(800) == 1000, "INA 800 LSB * 1.25 = 1000 mA");
    CHECK(prod_ina_sys_ma(-800) == -1000, "INA negative");
    CHECK(prod_ina_bus_mv(9600) == 12000, "INA bus 9600 * 1.25 = 12000 mV");
    CHECK(prod_mw(12000, 1000) == 12000, "12 V * 1 A = 12000 mW");
    CHECK(prod_pack_ma(0, 1200) == -1200, "pack discharge = -sys_ma");
    CHECK(prod_pack_ma(3000, 1200) == 1800, "pack charge = chg - sys");
    CHECK(prod_pack_ma(0, 0) == 0, "pack idle");
    CHECK(prod_mw(14800, -1200) == -17760, "pack_mw from bat * pack_ma");
    CHECK(prod_iac_disp_ma(4550) == 2022, "IAC 4550 BQ -> 2.02 A vs LBP 2 A");
    CHECK(prod_iac_disp_ma(0) == 0, "IAC 0");
    CHECK(prod_ibat_disp_ma(3890) == 2723, "IBAT 3890 BQ -> 2.72 A");
    CHECK(prod_iac_disp_ma(4600) == 2044, "DPM 4.6 A BQ -> 2.04 A display");
    CHECK(prod_mw(19726, prod_iac_disp_ma(4550)) == 39885, "Pin ~40 W vs LBP 20 V / 2 A");
    CHECK(prod_pdo_reg_ma(30) == 1500u, "PDO 30 -> 1500 mA");
    CHECK(prod_pdo_reg_ma(65) == 3250u, "PDO 65 -> 3250 mA");
    CHECK(prod_pdo_reg_ma(100) == 5000u, "PDO 100 -> 5000 mA");
    CHECK(prod_pdo_reg_ma(9) == 0u && prod_pdo_reg_ma(101) == 0u, "PDO out of range");
    CHECK(prod_ichg_from_pdo(20000, 1500, 14000) == 2000u, "30 W PDO -> 2000 mA");
    CHECK(prod_ichg_from_pdo(20000, 3250, 14000) == 4400u, "65 W PDO -> 4400 mA");
    CHECK(prod_ichg_from_pdo(20000, 5000, 14000) == 6750u, "100 W PDO -> 6750 mA");
    CHECK(prod_ichg_from_pdo(19600, 1500, 14000) == 1950u, "Anker 19.6 V x 1.5 A");
    CHECK(prod_ichg_from_pdo(12000, 1500, 14000) == 1050u, "boost 12 V x 1.5 A");
    CHECK(prod_ichg_from_pdo(5000, 1500, 14000) == 450u, "boost 5 V x 1.5 A");
    CHECK(prod_iac_max_ma(0) == 14000u && prod_iac_max_ma(1) == 5000u, "hunt ceilings");
    CHECK(prod_iac_dpm_ma(0, 0) == 1500u, "J5 floor 1.5 A");
    CHECK(prod_iac_dpm_ma(1, 1700) == 1700u, "PDO 1.7 A floor");
    CHECK(prod_iac_dpm_ma(1, 0) == 1500u, "non-PD 1.5 A floor");
    CHECK(prod_iac_dpm_ma(1, 5000) == 5000u, "PDO 5 A floor");
    CHECK(prod_iac_dpm_ma(2, 1500) == 0u, "off leaves POR");
    {
        prod_iac_st_t h;
        uint32_t ma, t;
        prod_iac_st_init(&h);
        CHECK(prod_iac_hunt(&h, 0, 0, 0, 0, 0, 0, 0, 0) == 1500u, "hunt J5 starts at floor");
        prod_iac_st_init(&h);
        CHECK(prod_iac_hunt(&h, 2, 1500, 0, 0, 0, 0, 0, 0) == 0u, "hunt off");
        prod_iac_st_init(&h);
        ma = prod_iac_hunt(&h, 1, 1700, 1600, 12000, 12000, 0, 1, 1);
        CHECK(ma == 1700u, "hunt start at PDO floor %u", ma);
        ma = prod_iac_hunt(&h, 1, 1700, 1650, 12000, 12000, 1000, 1, 1);
        CHECK(ma == 1800u, "hunt climb on rail %u", ma);
        ma = prod_iac_hunt(&h, 1, 1700, 1750, 12000, 12000, 2000, 1, 1);
        CHECK(ma == 1900u, "hunt climb 2 %u", ma);
        ma = prod_iac_hunt(&h, 1, 1700, 1750, 12000, 12000, 3000, 1, 1);
        CHECK(ma == 1900u && h.hit == 0u && h.miss == 1u, "hunt IAC lag is not a ceiling %u miss %u", ma, h.miss);
        ma = prod_iac_hunt(&h, 1, 1700, 1750, 12000, 12000, 4000, 1, 1);
        CHECK(ma == 1900u && h.miss == 2u, "hunt miss 2 %u", ma);
        ma = prod_iac_hunt(&h, 1, 1700, 1750, 12000, 12000, 5000, 1, 1);
        CHECK(ma == 1800u && h.hit == 1u, "hunt snap after 3 misses %u", ma);
        ma = prod_iac_hunt(&h, 1, 1700, 1750, 12000, 12000, 7000, 1, 1);
        CHECK(ma == 1800u, "hunt holds after snap %u", ma);
        prod_iac_st_init(&h);
        (void)prod_iac_hunt(&h, 1, 1700, 1600, 12000, 12000, 0, 1, 1);
        ma = prod_iac_hunt(&h, 1, 1700, 1600, 2000, 12000, 100, 0, 0);
        CHECK(ma == 1700u && h.hit == 0u, "hunt PD blip at floor does not cap %u", ma);
        prod_iac_st_init(&h);
        (void)prod_iac_hunt(&h, 1, 1700, 1600, 12000, 12000, 0, 1, 1);
        (void)prod_iac_hunt(&h, 1, 1700, 1800, 12000, 12000, 1000, 1, 1);
        (void)prod_iac_hunt(&h, 1, 1700, 2400, 12000, 12000, 2000, 1, 1);
        ma = prod_iac_hunt(&h, 1, 1700, 0, 2000, 12000, 2100, 0, 0);
        CHECK(ma == 1800u && h.hit == 0u, "hunt overload sag caps one step %u", ma);
        ma = prod_iac_hunt(&h, 1, 1700, 0, 2000, 12000, 3000, 0, 0);
        CHECK(ma == 1800u, "hunt sag does not walk to floor %u", ma);
        prod_iac_st_init(&h);
        (void)prod_iac_hunt(&h, 1, 1700, 1600, 12000, 12000, 0, 1, 1);
        (void)prod_iac_hunt(&h, 1, 1700, 1800, 12000, 12000, 1000, 1, 1);
        ma = prod_iac_hunt(&h, 1, 1700, 1800, 12000, 12000, 1100, 1, 0);
        CHECK(ma == 1700u && h.hit == 1u, "hunt CE drop with bus up holds %u", ma);
        prod_iac_st_init(&h);
        ma = prod_iac_hunt(&h, 1, 5000, 4900, 20000, 20000, 0, 1, 1);
        CHECK(ma == 5000u, "hunt 5 A PDO stays max %u", ma);
        ma = prod_iac_hunt(&h, 1, 5000, 4900, 20000, 20000, 1000, 1, 1);
        CHECK(ma == 5000u, "hunt 5 A no climb past USB max %u", ma);
        prod_iac_st_init(&h);
        ma = prod_iac_hunt(&h, 1, 0, 1400, 12000, 12000, 0, 1, 1);
        CHECK(ma == 1500u, "hunt non-PD floor %u", ma);
        ma = prod_iac_hunt(&h, 1, 0, 1450, 12000, 12000, 1000, 1, 1);
        CHECK(ma == 1600u, "hunt non-PD climbs %u", ma);
        prod_iac_st_init(&h);
        ma = prod_iac_hunt(&h, 0, 0, 1400, 20000, 20000, 0, 1, 1);
        CHECK(ma == 1500u, "J5 start %u", ma);
        ma = prod_iac_hunt(&h, 0, 0, 1450, 20000, 20000, 1000, 1, 1);
        CHECK(ma == 1600u, "J5 climb %u", ma);
        prod_iac_st_init(&h);
        ma = 1500u;
        for (t = 0; t < 200000u; t += 1000u) {
            int32_t iac = (int32_t)(ma > 50u ? ma - 50u : 0u);
            ma = prod_iac_hunt(&h, 0, 0, iac, 20000, 20000, t, 1, 1);
        }
        CHECK(ma == 14000u, "J5 hunt ceiling 14 A %u", ma);
        ma = prod_iac_hunt(&h, 0, 0, 13900, 20000, 20000, 201000, 1, 1);
        CHECK(ma == 14000u, "J5 no climb past 14 A %u", ma);
        prod_iac_st_init(&h);
        (void)prod_iac_hunt(&h, 1, 1700, 1600, 12000, 12000, 0, 1, 1);
        ma = prod_iac_hunt(&h, 0, 0, 1400, 20000, 20000, 100, 1, 1);
        CHECK(ma == 1500u, "J1 to J5 resets hunt %u", ma);
        prod_iac_st_init(&h);
        (void)prod_iac_hunt(&h, 0, 0, 1600, 20000, 20000, 0, 1, 1);
        (void)prod_iac_hunt(&h, 0, 0, 1800, 20000, 20000, 1000, 1, 1);
        ma = prod_iac_hunt(&h, 0, 0, 0, 2000, 20000, 2100, 0, 0);
        CHECK(ma == 1500u && h.hit == 0u, "J5 overload sag caps one step %u", ma);
    }
    {
        uint8_t cap[48];
        uint32_t mv, ma, p15, p20;
        memset(cap, 0, sizeof cap);
        p15 = (300u << 10) | 300u;   /* 15 V / 3 A = 45 W */
        p20 = (400u << 10) | 150u;   /* 20 V / 1.5 A = 30 W */
        cap[0] = 0x01; cap[1] = 0x20; /* n=2, Source_Cap */
        cap[2] = (uint8_t)p20; cap[3] = (uint8_t)(p20 >> 8); cap[4] = (uint8_t)(p20 >> 16); cap[5] = (uint8_t)(p20 >> 24);
        cap[6] = (uint8_t)p15; cap[7] = (uint8_t)(p15 >> 8); cap[8] = (uint8_t)(p15 >> 16); cap[9] = (uint8_t)(p15 >> 24);
        CHECK(prod_pd_best_spr(cap, 48, &mv, &ma) == 1u && mv == 15000u && ma == 3000u, "best 15 V 3 A over 20 V 1.5 A mv %u ma %u", mv, ma);
        p20 = (400u << 10) | 500u;   /* 20 V / 5 A = 100 W */
        cap[2] = (uint8_t)p20; cap[3] = (uint8_t)(p20 >> 8); cap[4] = (uint8_t)(p20 >> 16); cap[5] = (uint8_t)(p20 >> 24);
        CHECK(prod_pd_best_spr(cap, 48, &mv, &ma) == 1u && mv == 20000u && ma == 5000u, "best 20 V 5 A mv %u ma %u", mv, ma);
        p20 = (560u << 10) | 500u;   /* 28 V skipped */
        cap[0] = 0x01; cap[1] = 0x10; cap[2] = (uint8_t)p20; cap[3] = (uint8_t)(p20 >> 8); cap[4] = (uint8_t)(p20 >> 16); cap[5] = (uint8_t)(p20 >> 24);
        CHECK(prod_pd_best_spr(cap, 48, &mv, &ma) == 0u, "28 V not SPR");
        CHECK(prod_pd_best_spr(0, 48, &mv, &ma) == 0u, "null src");
    }
    {
        prod_ichg_st_t s;
        uint32_t ma;
        prod_ichg_st_init(&s);
        CHECK(prod_ichg_auto(&s, 0, 0, 0, 0, 14000, 0, 0) == 14000u, "J5 -> 14000");
        prod_ichg_st_init(&s);
        ma = prod_ichg_auto(&s, 1, 12000, 12000, 0, 14000, 0, 0);
        CHECK(ma == 14000u, "J1 ichg pack max %u", ma);
        s.pdo_ma = 1500u;
        ma = prod_ichg_auto(&s, 1, 20000, 20000, 1, 14000, 100, 0);
        CHECK(ma == 14000u, "PD auto %u", ma);
        (void)prod_ichg_auto(&s, 1, 0, 0, 0, 14000, 200, 0);          /* yank */
        CHECK(s.pdo_ma == 0u, "unplug clears pdo");
        s.pdo_ma = 1500u;
        ma = prod_ichg_auto(&s, 1, 20000, 20000, 1, 14000, 600, 0);   /* replug within 1 s */
        CHECK(ma == 14000u, "replug ichg %u", ma);
        prod_ichg_st_init(&s);
        s.pdo_ma = 1500u;
        ma = prod_ichg_auto(&s, 1, 20000, 20000, 1, 14000, 0, 0);
        CHECK(ma == 14000u, "PD auto %u", ma);
        ma = prod_ichg_auto(&s, 1, 0, 20000, 1, 14000, 50, 1);
        CHECK(s.pdo_ma == 1500u && ma == 14000u, "contracted dip keeps PDO %u ma %u", s.pdo_ma, ma);
        (void)prod_ichg_auto(&s, 1, 0, 20000, 1, 14000, 300, 0);
        CHECK(s.pdo_ma == 0u, "committed unplug clears pdo");
    }
    CHECK(prod_loop_suspect(5000, 5100, 1) == 1, "near");
    CHECK(prod_loop_suspect(5000, 9000, 1) == 0, "far");
    CHECK(prod_loop_suspect(5000, 5000, 0) == 0, "inactive");
    CHECK(prod_loop_match(5000, 5200, 200) == 1, "match +200");
    CHECK(prod_loop_match(5000, 5010, 200) == 0, "no match");

    CHECK(prod_fan_pct(250, 0) == 0u, "quiet 25 C");
    CHECK(prod_fan_pct(400, 0) == 0u, "quiet 40 C");
    CHECK(prod_fan_pct(525, 0) == 50u, "mid 52.5 C");
    CHECK(prod_fan_pct(650, 0) == 100u, "full 65 C");
    CHECK(prod_fan_pct(370, 40) == 40u, "hysteresis holds");
    CHECK(prod_fan_pct(350, 40) == 0u, "hysteresis off below 36 C");
    CHECK(prod_fan_apply(40, 200, 0) == 40u, "manual");
    CHECK(prod_fan_apply(0, 650, 0) == 100u, "auto");
    CHECK(prod_fan_mode_from_arg(0xFFFFFFFFu) == 0u, "arg auto");
    CHECK(prod_fan_mode_from_arg(0u) == PROD_FAN_MAN0, "arg 0 is manual 0");
    CHECK(prod_fan_mode_from_arg(40u) == 40u, "arg 40");
    CHECK(prod_fan_apply(PROD_FAN_MAN0, 650, 50) == 0u, "manual 0 holds off");
    CHECK(prod_fan_m6_t(0, 800, 1000, 0) == 0, "m6 quiet until feed");
    CHECK(prod_fan_m6_t(1, 620, 1000, 1000) == 620, "m6 live");
    CHECK(prod_fan_m6_t(1, 620, 10000, 1000) == -32768, "m6 stale");
    CHECK(prod_fan_trip(0, 799, 800, 750) == 0u, "soc no trip");
    CHECK(prod_fan_trip(0, 800, 800, 750) == 1u, "soc trip");
    CHECK(prod_fan_trip(1, 750, 800, 750) == 1u, "soc hyst");
    CHECK(prod_fan_trip(1, 749, 800, 750) == 0u, "soc clear");
    CHECK(prod_fan_trip(0, -32768, 800, 750) == 0u, "invalid keeps");
    CHECK(prod_fan_out(20, 200, 0, 1u) == 100u, "trip overrides manual");
    CHECK(prod_fan_out(20, 200, 0, 0u) == 20u, "manual held");
    CHECK(prod_fault_blocks_start(2u) == 1 && prod_fault_blocks_start(25u) == 0, "button not blocked by TC_I2C");
    CHECK(prod_fault_keep_sys(25u) == 1 && prod_fault_keep_sys(24u) == 1 && prod_fault_keep_sys(19u) == 1 && prod_fault_keep_sys(2u) == 0, "J2/J3 TCPP/TPS I2C keep SYS_EN");
    CHECK(prod_linux_dead(0) == 1 && prod_linux_dead(400) == 0, "linux dead");
    CHECK(prod_j5_u11_stuck(19961, 1008) == 1 && prod_j5_u11_stuck(19961, 19800) == 0 && prod_j5_u11_stuck(1000, 1008) == 0, "J5 U11 stuck");
    CHECK(prod_start_from_dsg(4u, 1u, 14700u, 10500u) == 1, "charge-off already DSG");
    CHECK(prod_start_from_dsg(4u, 1u, 10000u, 10500u) == 0, "pack low still precharge");
    CHECK(prod_start_from_dsg(0u, 1u, 14700u, 10500u) == 0, "not DSG");

    memset(&t, 0, sizeof t);
    t.m6_c10 = -32768;
    t.stage = 4; t.sys_on = 1; t.bat_mv = 14800; t.pack_mv = 14750;
    t.cells_mv[0] = 3700; t.cells_mv[1] = 3701; t.cells_mv[2] = 3699; t.cells_mv[3] = 3702;
    t.chg_in = "j5"; t.t_ntc1 = 251; t.t_ntc2 = -32768; t.t_stm32 = 300; t.t_bq = 280;
    t.sys_ma = 1200; t.sys_mw = 14400; t.pack_ma = -800; t.pack_mw = -11840;
    n = prod_json(js, sizeof js, &t);
    CHECK(n > 20 && js[n - 1] == '\n', "json newline n %u", n);
    CHECK(strstr(js, "\"stage\":4") && strstr(js, "\"sys_on\":1") && strstr(js, "\"chg_in\":\"j5\""), "json fields %s", js);
    CHECK(strstr(js, "\"ntc2\":null") && strstr(js, "\"cells_mv\":[3700,3701,3699,3702]"), "json temps/cells %s", js);
    CHECK(strstr(js, "\"sys_ma\":1200") && strstr(js, "\"sys_mw\":14400") && strstr(js, "\"pack_ma\":-800") && strstr(js, "\"pack_mw\":-11840"), "json meters %s", js);
    CHECK(strstr(js, "\"fan2_pwm\":") && strstr(js, "\"fan1_mode\":") && strstr(js, "\"m6_c\":null") && strstr(js, "\"fw\":0"), "json fans %s", js);
    CHECK(n < PROD_JSON_MAX, "json length %u", n);
    t.bat_mv = 16800; t.pack_mv = 16800; t.ibat_ma = -20000; t.iac_ma = -20000;
    t.cells_mv[0] = t.cells_mv[1] = t.cells_mv[2] = t.cells_mv[3] = 4200;
    t.j2_vbus = t.j3_vbus = 20000; t.j2_iout = t.j3_iout = -5000;
    t.sys_ma = -20000; t.sys_mw = -400000; t.pack_ma = -20000; t.pack_mw = -336000;
    t.t_ntc1 = t.t_ntc2 = t.t_ntc3 = t.t_stm32 = t.t_bq = -400;
    t.sys_stat = 255; t.sc2 = 255; t.chg_reason = 0xFFFFFFFFu; t.ce_block = 0xFFFFFFFFu;
    t.gpio_in = 0xFFFFFFFFu; t.gpio_out = 0xFFFFFFFFu;
    t.last_fault = 65535; t.last_sys_stat = 255; t.last_t_s = 0xFFFFFFFFu;
    n = prod_json(js, sizeof js, &t);
    CHECK(n > 20 && n < PROD_JSON_MAX && js[n - 1] == '\n', "json full meters length %u", n);

    prod_parse_cmd("PING", &c); CHECK(c.kind == PROD_CMD_PING, "PING");
    prod_parse_cmd("DUMP", &c); CHECK(c.kind == PROD_CMD_DUMP, "DUMP");
    prod_parse_cmd("POWEROFF 5", &c); CHECK(c.kind == PROD_CMD_POWEROFF && c.arg == 5u, "POWEROFF");
    prod_parse_cmd("POWEROFF 0", &c); CHECK(c.kind == PROD_CMD_BAD, "POWEROFF 0");
    prod_parse_cmd("POWEROFF 31", &c); CHECK(c.kind == PROD_CMD_BAD, "POWEROFF 31");
    prod_parse_cmd("FAN auto", &c); CHECK(c.kind == PROD_CMD_FAN && c.arg == 0xFFFFFFFFu && c.arg2 == 0u, "FAN auto");
    prod_parse_cmd("FAN 40", &c); CHECK(c.kind == PROD_CMD_FAN && c.arg == 40u && c.arg2 == 0u, "FAN 40");
    prod_parse_cmd("FAN 0", &c); CHECK(c.kind == PROD_CMD_FAN && c.arg == 0u && prod_fan_mode_from_arg(c.arg) == PROD_FAN_MAN0, "FAN 0");
    prod_parse_cmd("FAN2 0", &c); CHECK(c.kind == PROD_CMD_FAN && c.arg == 0u && c.arg2 == 2u, "FAN2 0");
    prod_parse_cmd("FAN 101", &c); CHECK(c.kind == PROD_CMD_BAD, "FAN 101");
    prod_parse_cmd("FAN1 auto", &c); CHECK(c.kind == PROD_CMD_FAN && c.arg == 0xFFFFFFFFu && c.arg2 == 1u, "FAN1 auto");
    prod_parse_cmd("FAN2 40", &c); CHECK(c.kind == PROD_CMD_FAN && c.arg == 40u && c.arg2 == 2u, "FAN2 40");
    prod_parse_cmd("FAN1 101", &c); CHECK(c.kind == PROD_CMD_BAD, "FAN1 101");
    prod_parse_cmd("M6T 620", &c); CHECK(c.kind == PROD_CMD_M6T && c.arg == 620u, "M6T");
    prod_parse_cmd("M6T 1501", &c); CHECK(c.kind == PROD_CMD_BAD, "M6T 1501");
    prod_parse_cmd("PORTS 3", &c); CHECK(c.kind == PROD_CMD_PORTS && c.arg == 3u, "PORTS 3");
    prod_parse_cmd("PORTS 4", &c); CHECK(c.kind == PROD_CMD_BAD, "PORTS 4");
    prod_parse_cmd("NOPE", &c); CHECK(c.kind == PROD_CMD_BAD, "bad");
    prod_parse_cmd("UPDATE 41484 cbf43926 2", &c);
    CHECK(c.kind == PROD_CMD_UPDATE && c.arg == 41484u && c.arg2 == 0xCBF43926u && c.arg3 == 2u, "UPDATE");
    prod_parse_cmd("UPDATE 0 1 1", &c); CHECK(c.kind == PROD_CMD_UPDATE && c.arg == 0u, "UPDATE 0 parsed");
    prod_parse_cmd("ABORT", &c); CHECK(c.kind == PROD_CMD_ABORT, "ABORT");
    prod_parse_cmd("REBOOT", &c); CHECK(c.kind == PROD_CMD_REBOOT, "REBOOT");
    CHECK(strstr(js, "\"ota_slot\":0") && strstr(js, "\"ota_seq\":0"), "json ota %s", js);
    CHECK(strstr(js, "\"soc_pct\":0") && strstr(js, "\"cc_en\":0") && strstr(js, "\"cc_fault\":0"), "json soc %s", js);
    CHECK(strstr(js, "\"sys_stat\":") && strstr(js, "\"chg_reason\":") && strstr(js, "\"last_fault\":"), "json blog %s", js);
    CHECK(strstr(js, "\"bal_mask\":") && strstr(js, "\"bal_cell\":") && strstr(js, "\"bal_dv\":"), "json bal %s", js);
    CHECK(strstr(js, "\"wake_src\":") && strstr(js, "\"wake_n\":"), "json wake %s", js);
    CHECK(strstr(js, "\"vusb_mv\":") && strstr(js, "\"vac_mv\":") && strstr(js, "\"ichg_ma\":") && strstr(js, "\"pdo_ma\":"), "json chg raw %s", js);
    CHECK(strstr(js, "\"iac_dpm_ma\":") && strstr(js, "\"dpm_mv\":") && strstr(js, "\"reg22\":") && strstr(js, "\"reg24\":"), "json dpm %s", js);

    {
        const int32_t uv = 2800, ov = 4200, mn = 3700, mx = 3710;
        CHECK(prod_boot_stat_recoverable(0x10u, mn, mx, uv, ov, 1u) == 1u, "clean OVRD_ALERT");
        CHECK(prod_boot_stat_recoverable(0x08u, mn, mx, uv, ov, 1u) == 1u, "UV normal banks");
        CHECK(prod_boot_stat_recoverable(0x08u, 2800, mx, uv, ov, 1u) == 0u, "UV depleted bank");
        CHECK(prod_boot_stat_recoverable(0x01u, mn, mx, uv, ov, 1u) == 0u, "OCD");
        CHECK(prod_boot_stat_recoverable(0x02u, mn, mx, uv, ov, 1u) == 0u, "SCD");
        CHECK(prod_boot_stat_recoverable(0x04u, mn, mx, uv, ov, 1u) == 0u, "OV");
        CHECK(prod_boot_stat_recoverable(0x20u, mn, mx, uv, ov, 1u) == 0u, "DEVICE_XREADY");
        CHECK(prod_boot_stat_recoverable(0x10u, mn, mx, uv, ov, 0u) == 0u, "cold_ok=0");
        CHECK(prod_boot_stat_recoverable(0x10u, mn, 4160, uv, ov, 1u) == 0u, "max_cell above ov-50");
        CHECK(prod_boot_stat_recoverable(0x00u, mn, mx, uv, ov, 1u) == 1u, "SYS_STAT 0 stuck PD9");
        CHECK(prod_boot_stat_recoverable(0x80u, mn, mx, uv, ov, 1u) == 1u, "CC_READY only");
        CHECK(prod_boot_stat_recoverable(0x18u, mn, mx, uv, ov, 1u) == 1u, "OVRD_ALERT|UV");
        CHECK(prod_boot_stat_recoverable(0x10u, 2899, mx, uv, ov, 1u) == 0u, "min_cell below uv+100");
        CHECK(prod_boot_stat_recoverable(0x11u, mn, mx, uv, ov, 1u) == 0u, "OVRD_ALERT|OCD");
        CHECK(prod_boot_stat_recoverable(0x30u, mn, mx, uv, ov, 1u) == 0u, "OVRD_ALERT|DEVICE_XREADY before XREADY clear");
        CHECK(prod_boot_stat_recoverable(0x10u, mn, mx, uv, ov, 1u) == 1u, "OVRD_ALERT after XREADY clear");
    }

    printf("test_prod: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
