#!/bin/sh
# typec5v v28 host tests (v14 + ... + v23 non-blocking ports / temperatures + v24 thermal protection): ONE command, exit code 0 only if everything passes. Nothing here touches hardware.
#  1. PD core unit tests (pd.c alone, simulated sink, ASan+UBSan)
#  2. board simulator: the real main.c + pd.c + pd_phy.c against mocked STM32G0B1 registers (UCPD, TIM7, I2C1/2, ADC, GPIO, SysTick, NVIC),
#     TPS55289 x2 / TCPP02 x2 / BQ76920 register models, electrical model of both ports, Galaxy-Tab-S10+-like PD sink:
#     scenarios + detach sweeps + fuzz with safety invariants checked every 10 us of simulated time
#  2b. v24: thermal protection (derate / per-port cut / system cut / debounce / sensor faults / live RAM thresholds / ot_en bypass, second PD sink on the other port, same board simulator)
#  2a. v23: the cross-port stall scenarios fail on the v22 main.c and pass on v23; 0. temperature conversion unit test
#  3. differential: v11 main.c (test/v11_main.c, byte-identical to commit 16cd258) vs v12 with pd.enable = 0, same scenarios,
#     hashes of every GPIO/I2C/UCPD/TCPP02/TPS event (with timestamps) and of RAM 0x000..0x37F (version word excluded) must be equal
set -e
cd "$(dirname "$0")/.."
[ -z "$FUZZ" ] && FUZZ=120
B=build/host; GEN=$B/gen; mkdir -p $GEN
sed 's/#include "core_cm0plus.h"/#include "host_core.h"/' ../i2c-scan/vendor/stm32g0b1xx.h > $GEN/stm32g0b1xx_host.h
CF="-std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=undefined -DSTM32G0B1xx -Itest/sim -I$GEN -I../i2c-scan/vendor -I."
echo "== 0. v23 temperature conversions (calc.h: NTC LUT vs exact Beta, STM32 die + VDDA, BQ76920 TS1 die / thermistor, open / short edges)"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -I. -o $B/test_temp test/test_temp.c -lm
$B/test_temp
python3 test/gen_ntc_lut.py > $B/ntc_lut_gen.txt
python3 - <<PYEOF || { echo "NTC LUT IN calc.h IS NOT THE GENERATED ONE"; exit 1; }
import re, sys
gen = [int(x) for x in re.findall(r"\d+", open("$B/ntc_lut_gen.txt").read().split("{", 1)[1])]
src = open("calc.h").read(); body = src.split("ntc_lut16[NTC_LUT_N] = {", 1)[1].split("};", 1)[0]
cur = [int(x) for x in re.findall(r"\d+", body)]
sys.exit(0 if gen == cur and len(gen) == 77 else 1)
PYEOF
python3 test/gen_ntc_lut.py --check
echo "== 0b. v26 / v27 BQ25756 U1: configuration / readback sequence against a register model, CE gating rules, CHG_ON charge-enable sequence and exit paths (chg.h)"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -o $B/test_chg test/test_chg.c
$B/test_chg
echo "== 0c. v44 prod.h: button, input select, loopback, fan curve, JSON, USART1 command parser, DUMP, VAC_DPM, meters, J1 ICHG, boot SYS_STAT recovery, OTA commands"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -I. -o $B/test_prod test/test_prod.c
$B/test_prod
echo "== 0c2. v43 soc.h: OCV LUT, coulomb ΔmAh, sign, tte/ttf, TAMP magic/CRC"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -I. -o $B/test_soc test/test_soc.c
$B/test_soc
echo "== 0c3. v49 soc_nv.h: flash ring survives J4, both slots, skip same rem"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -I. -o $B/test_soc_nv test/test_soc_nv.c
$B/test_soc_nv
echo "== 0d. v42 OTA: CRC-32, slot pick, 3-boot rollback, trailer / seq / vector checks"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -I. -o $B/test_ota test/test_ota.c
$B/test_ota
echo "== 0e. v44 blog.h: 8 fault records, META scan stops before last 256 B"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -I. -o $B/test_blog test/test_blog.c
$B/test_blog
echo "== 0f. v45 bal.h: CELLBAL map, 3900/20, rest 150/300, duty 5/5"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -I. -o $B/test_bal test/test_bal.c
$B/test_bal
echo "== 1. PD core unit tests"
gcc -std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -o $B/test_pd test/test_pd.c pd.c
$B/test_pd
echo "== build board simulators"
gcc $CF -Dmain=fw_main -c main.c -o $B/main12.o
gcc $CF -Dmain=fw_main -c test/v11_main.c -o $B/main11.o
gcc $CF -Dmain=fw_main -Wno-unused-function -c test/v12_main.c -o $B/main12scan.o
gcc $CF -c pd.c -o $B/pd.o
gcc $CF -c pd_phy.c -o $B/pd_phy.o
gcc $CF -c test/sim/sim.c -o $B/sim.o
gcc $CF -c test/sim/test_board.c -o $B/tb12.o
gcc $CF -DFW11 -Wno-unused-function -Wno-unused-const-variable -Wno-unused-but-set-variable -Wno-unused-variable -c test/sim/test_board.c -o $B/tb11.o
gcc $CF $B/main12.o $B/pd.o $B/pd_phy.o $B/sim.o $B/tb12.o -lm -o $B/board12
gcc $CF $B/main11.o $B/sim.o $B/tb11.o -lm -o $B/board11
gcc $CF $B/main12scan.o $B/pd.o $B/pd_phy.o $B/sim.o $B/tb12.o -lm -o $B/board12scan
echo "== 2a. v23 regression proof: the same cross-port scenarios on the v22 main.c (test/v22_main.c = main.c of 93ff582) must FAIL"
gcc $CF -Dmain=fw_main -c test/v22_main.c -o $B/main22.o
gcc $CF $B/main22.o $B/pd.o $B/pd_phy.o $B/sim.o $B/tb12.o -lm -o $B/board22
for pk in "0 0" "1 0" "2 0" "3 300"; do
  if $B/board22 peer $pk > $B/peer22.txt 2>&1; then echo "V22 UNEXPECTEDLY PASSES peer $pk"; cat $B/peer22.txt; exit 1; fi
  gap=$(grep -m1 'peer kind' $B/peer22.txt | sed 's/.*max gap \([0-9]*\)\..*/\1/')
  { [ -n "$gap" ] && [ "$gap" -ge 100 ]; } || { echo "v22 peer $pk failed for another reason (no >= 100 ms stall of J3's port_task)"; cat $B/peer22.txt; exit 1; }
  echo "  v22 peer $pk: $(grep -m1 'peer kind' $B/peer22.txt | sed 's/^ *//')"
  $B/board12 peer $pk > $B/peer23.txt 2>&1 || { echo "v23 peer $pk FAILED"; cat $B/peer23.txt; exit 1; }
  echo "  v23 peer $pk: $(grep -m1 'peer kind' $B/peer23.txt | sed 's/^ *//')"
done
echo "== 2. board scenarios + detach sweeps + fuzz ($FUZZ runs)"
$B/board12 all_fuzz_$FUZZ 2>$B/board_stderr.txt || { tail -40 $B/board_stderr.txt; exit 1; }
echo "== 3. v11 vs v25 (pd.enable = 0) differential: per-device command streams + RAM"
# v13 reads the ADC one channel at a time with the real conversion time (~11 us) and the CCRDY wait, so events move by a few us.
# v23: the main loop is no longer one blocking sequence (non-blocking port jobs, NTC / die / TS1 sampling), so the global event order and the number of 100 ms polls in the window
# differ from v11 by design. Compared per device: the ordered sequence of commands each device receives (I2C writes per slave address, GPIO output / mode changes per bank, gate events;
# reads left out) and RAM 0..0x37F (version word, timing diagnostics and the NTC pin MODER words excluded). The full trace hashes and event counts are printed for information.
$B/board11 diff > $B/diff11.txt
$B/board12 diff > $B/diff12.txt
cat $B/diff12.txt
grep '^DIFF' $B/diff11.txt | awk '{print $2, $7, $8, $11, $12}' > $B/d11; grep '^DIFF' $B/diff12.txt | awk '{print $2, $7, $8, $11, $12}' > $B/d12
n=$(wc -l < $B/d11)
if [ "$n" -lt 6 ] || ! cmp -s $B/d11 $B/d12; then echo "DIFFERENTIAL FAILED"; diff $B/d11 $B/d12; exit 1; fi
echo "differential: $n scenarios identical (per-device command streams, RAM hash)"
echo "== 3c. ADC overrun: the v12 5-channel scan (test/v12_main.c = main.c of 9629e36) vs the v13 single-channel read, realistic ADC model"
for sc in contract9_isr_cost_60us v13_main_stall_350ms_in_pdtrans; do
  SIM_ADCSTAT=1 $B/board12scan one $sc > /dev/null 2> $B/adc12_$sc.txt || true
  SIM_ADCSTAT=1 $B/board12 one $sc > /dev/null 2> $B/adc13_$sc.txt || { echo "v13 ADC run $sc failed"; exit 1; }
  grep -h ADCSTAT $B/adc12_$sc.txt | sed "s/^/  v12 scan $sc: /"
  grep -h ADCSTAT $B/adc13_$sc.txt | sed "s/^/  v13 single $sc: /"
  o12=$(grep -h ADCSTAT $B/adc12_$sc.txt | sed 's/.*overruns \([0-9]*\).*/\1/')
  o13=$(grep -h ADCSTAT $B/adc13_$sc.txt | sed 's/.*overruns \([0-9]*\).*/\1/')
  p12=$(grep -h ADCSTAT $B/adc12_$sc.txt | sed 's/.*pack_raw \([-0-9]*\).*/\1/')
  if [ -z "$o12" ] || [ "$o12" -le 0 ]; then echo "ADC OVERRUN CHECK FAILED: the v12 scan did not overrun in $sc (overruns '$o12')"; exit 1; fi
  if [ "$o13" != "0" ]; then echo "ADC OVERRUN CHECK FAILED: v13 overruns '$o13' in $sc"; exit 1; fi
  echo "  $sc: v12 scan overruns $o12 (pack_raw $p12), v13 single-channel overruns $o13"
done
echo "== 4. decode_typec12.py on simulated RAM images (9 V contract on J3; v14: 20 V contract on J3)"
SIM_DUMP=$B/ram12.bin $B/board12 one contract9_j3_cc1 > /dev/null || { echo "DUMP RUN FAILED"; exit 1; }
python3 decode_typec12.py $B/ram12.bin > $B/decode12.txt 2>&1 || { echo "DECODER FAILED"; cat $B/decode12.txt; exit 1; }
for pat in "firmware version 74" "PE READY   rev 2  contract pos 2  explicit 1" "contract 9000 mV" "port1 0  port2 20" "hr_tx=0  hr_rx=0" "err  : 0x0" "PDOs offered at the next attach: 5 / 9 V" "ilim(0xB8)=80" "tps_ilim_en_mask(0x4C0)=2" "ilim_start(0x500)=40 (2.00 A with Current_Limit_EN = 1" "ilim_start_ms(0x504)=200 (clamp 0..400)" "recap_n(0x50C)=0" "fast_flg(0x510)=1 (FLGn polled every ms" "port 1 last PD transition (0x520): 0 -> 0 mV  no transition yet" "port 2 last PD transition (0x600): 5000 -> 9000 mV  done" "sw_ocp_ma(0x4C4)=0" "sw_ocp_ms(0x4C8)=50" "gate_ref(0x4CC)=0" "port 2 cc_stat(0x4FC)=0x"; do
  grep -qF "$pat" $B/decode12.txt || { echo "DECODER OUTPUT MISSING: $pat"; cat $B/decode12.txt; exit 1; }
done
SIM_DUMP=$B/ram21.bin $B/board12 one v21_live_sweep_j3_tsrctransition_slew_ilim > /dev/null || { echo "DUMP RUN FAILED (v21 sweep)"; exit 1; }
python3 decode_typec12.py $B/ram21.bin > $B/decode21.txt 2>&1 || { echo "DECODER FAILED (v21 sweep)"; cat $B/decode21.txt; exit 1; }
for pat in "recap_n(0x50C)=6" "port 2 last PD transition (0x600): 9000 -> 5000 mV  done" "REF writes 20" "faults: TC_OCP_VBUS 0  caught by the 1 ms FLGn poll 0"; do
  grep -qF "$pat" $B/decode21.txt || { echo "DECODER OUTPUT MISSING (v21 sweep): $pat"; cat $B/decode21.txt; exit 1; }
done
SIM_DUMP=$B/ram21b.bin $B/board12 one v21_trip_mid_ramp_fast_flgn_forensics > /dev/null || { echo "DUMP RUN FAILED (v21 trip)"; exit 1; }
python3 decode_typec12.py $B/ram21b.bin > $B/decode21b.txt 2>&1 || { echo "DECODER FAILED (v21 trip)"; cat $B/decode21b.txt; exit 1; }
for pat in "faults: TC_OCP_VBUS 1  caught by the 1 ms FLGn poll 1" "last fault code 26  state port 10 / PE 6" "first fault of the series: code 26" "ring frozen" "ring (oldest -> newest"; do
  grep -qF "$pat" $B/decode21b.txt || { echo "DECODER OUTPUT MISSING (v21 trip): $pat"; cat $B/decode21b.txt; exit 1; }
done
SIM_DUMP=$B/ram22.bin $B/board12 one v22_sw_ocp_backoff_100_1000_3000_5000_never_latches > /dev/null || { echo "DUMP RUN FAILED (v22 backoff)"; exit 1; }
python3 decode_typec12.py $B/ram22.bin > $B/decode22.txt 2>&1 || { echo "DECODER FAILED (v22 backoff)"; cat $B/decode22.txt; exit 1; }
for pat in "firmware version 74" "tps_ilim_en_mask(0x4C0)=0  port1/U4/J2 Current_Limit_EN=0  port2/U5/J3 Current_Limit_EN=0" "ilim_start(0x500)=0 (off)" "fpwm(0x6E0)=1 (PD ports: TPS MODE 0xA2" "pack_max_mv(0x6E4)=" "long_retry_n(0x6E8): port1=0 port2=3"; do
  grep -qF "$pat" $B/decode22.txt || { echo "DECODER OUTPUT MISSING (v22): $pat"; cat $B/decode22.txt; exit 1; }
done
SIM_DUMP=$B/ram20.bin $B/board12 one v14_contract20_j3 > /dev/null || { echo "DUMP RUN FAILED (20 V)"; exit 1; }
python3 decode_typec12.py $B/ram20.bin > $B/decode20.txt 2>&1 || { echo "DECODER FAILED (20 V)"; cat $B/decode20.txt; exit 1; }
for pat in "firmware version 74" "PE READY   rev 2  contract pos 4  explicit 1  PDOs 4" "contract 20000 mV" "VBUS target now 20000 mV" "max_mv=20000" "PDOs offered at the next attach: 5 / 9 / 15 / 20 V" "err  : 0x0"; do
  grep -qF "$pat" $B/decode20.txt || { echo "DECODER OUTPUT MISSING (20 V): $pat"; cat $B/decode20.txt; exit 1; }
done
SIM_DUMP=$B/ram23.bin $B/board12 one v23_temp_ntc_open_short_ok > /dev/null || { echo "DUMP RUN FAILED (v23 temperatures)"; exit 1; }
python3 decode_typec12.py $B/ram23.bin > $B/decode23.txt 2>&1 || { echo "DECODER FAILED (v23 temperatures)"; cat $B/decode23.txt; exit 1; }
for pat in "firmware version 74" "== v23 temperatures ==" "NTC1 (charger/L1)" "NTC2 (J2/L2)" "NTC3 (J3/L3)" "STM32 die" "(VDDA 3299 mV)" "BQ76920 TS1" "die (TEMP_SEL=0)" "ntc_flags(0x744)=" "NTC1 open, NTC2 short" "25.0 C  9995 ohm"; do
  grep -qF "$pat" $B/decode23.txt || { echo "DECODER OUTPUT MISSING (v23): $pat"; cat $B/decode23.txt; exit 1; }
done
SIM_DUMP=$B/ram23b.bin $B/board12 one v23_temp_bq_thermistor_mode_25c > /dev/null || { echo "DUMP RUN FAILED (v23 thermistor)"; exit 1; }
python3 decode_typec12.py $B/ram23b.bin > $B/decode23b.txt 2>&1 || { echo "DECODER FAILED (v23 thermistor)"; cat $B/decode23b.txt; exit 1; }
grep -qF "thermistor (TEMP_SEL=1)" $B/decode23b.txt || { echo "DECODER OUTPUT MISSING (v23 thermistor)"; cat $B/decode23b.txt; exit 1; }
SIM_DUMP=$B/ram24.bin $B/board12 one v24_state_for_decoder_j2_derated_j3_cut > /dev/null || { echo "DUMP RUN FAILED (v24 thermal)"; exit 1; }
[ "$(wc -c < $B/ram24.bin)" = 2336 ] || { echo "v43 RAM dump is not 2336 bytes"; exit 1; }
python3 decode_typec12.py $B/ram24.bin > $B/decode24.txt 2>&1 || { echo "DECODER FAILED (v24 thermal)"; cat $B/decode24.txt; exit 1; }
for pat in "firmware version 74" "== v24 thermal protection ==" "prod_en(0x890)=" "sys_on(0x894)=" "iwdg_on(0x8C4)=" "ot_en(0x760)=1 (ACTIVE)" "ot_debounce_n(0x764)=5" "ot_sensor_mode(0x768)=1" "mww 0x2000076C 1100" "mww 0x20000774 1200" "mww 0x2000077C 1200" "mww 0x20000784 850" "mww 0x2000078C 900" "110.0 C / 105.0 C" "120.0 C / 105.0 C" "85.0 C / 70.0 C" "90.0 C / 75.0 C" "ot_derate_mask(0x798)=0x3" "ot_cut_mask(0x79C)=0x2" "port 1 (J2): DERATED to 5 V" "port 2 (J3): DERATED to 5 V  CUT (held off)" "ot_last_src(0x7A4)=0x3 NTC3 (port 2 / J3)" "port cuts(0x7AC) J2=0 J3=1" "peak temperatures since boot:" "NTC3(0x7C8) 121.1 C" "STM32 die(0x7CC) 80.0 C" "BQ76920 die(0x7D0) 60.0 C" "== v26 BQ25756 U1 charger" "cfg_ok(0x800)=0 (NOT verified)" "ce_allowed(0x818)=0  PC0 LOW (charging disabled)" "U1 config not verified" "== v27 charge path through the BQ76920 CHG FET" "chg_on_requested(0x840)=0 (no charge requested" "sys_ctrl2_rd(0x844)=0x02 (DSG_ON)" "chg_state(0x848)=0x0  idle" "chg_starts(0x850)=0  chg_stops(0x854)=0" "chg_oc_ms(0x85C)=0 ms above 16 A" "== v28 precharge -> DSG handover ==" "pchg_total_ms(0x860)=0 ms" "== v30 charge inputs" "chg_in_sel(0x864)=0" "chg_in_active(0x868)=1" "ch224_pg(0x86C)=0" "vusb_mv(0x870)=" "vsol_mv(0x874)=" "chg_mppt_en(0x878)=0" "chg_ichg_ma(0x87C)=14000" "chg_ichg_reg(0x880)=" "chg_mpp_reg(0x884)=" "MPPT_STAT" "chg_vac_dpm_mv(0x888)=4200" "chg_vac_dpm_reg(0x88C)=" "sys_ma(0x8D0)=" "pack_ma(0x8D8)=" "== v43 coulomb / SOC ==" "soc_pct(0x8E0)=" "cc_en(0x8EC)=" "cc_fault(0x900)=" "== v45 cell balance ==" "bal_mask(0x904)="; do
  grep -qF "$pat" $B/decode24.txt || { echo "DECODER OUTPUT MISSING (v24): $pat"; cat $B/decode24.txt; exit 1; }
done
echo "decoder: 13 + 7 + 12 + 39 expected fields found"
echo "ALL HOST TESTS PASSED"
