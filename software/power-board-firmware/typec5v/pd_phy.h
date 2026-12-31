/* UCPD PHY glue for the PD core (target, and the host simulator through the same register names). */
#ifndef PD_PHY_H
#define PD_PHY_H
#include <stdint.h>
#include "pd.h"

extern pd_port_t pd_pe[2];
typedef struct { uint32_t isr_ucpd, isr_tim, rx_err, rx_ovr, tx_und, drop, gcrc_tx, rx_msgs; } pd_phy_stats_t;
extern volatile pd_phy_stats_t pd_phy_st;

void pd_phy_on(uint32_t p, uint32_t cc_sel);   /* main loop: PHY RX on the CC line of the attach, interrupts on, TIM7 running */
void pd_phy_off(uint32_t p);                   /* main loop: PHY off, IMR = 0 */
void USB_UCPD1_2_IRQHandler(void);
void TIM7_LPTIM2_IRQHandler(void);

/* RM0444 Rev 6 38.8.1 UCPD_CFGR1 with PD traffic: PSC_UCPDCLK = 1 (HSI16/2 = 8 MHz), TRANSWIN = 7, IFRGAP = 0x10, HBITCLKDIV = 0x0D
 * (= ST LL_UCPD_StructInit defaults, stm32g0xx_ll_ucpd.c), RXORDSETEN[28:20] = bit 0 SOP + bit 3 Hard Reset */
#define PD_UCPD_CFG1  ((0x9u << 20) | (1u << 17) | (7u << 11) | (0x10u << 6) | 0x0Du)
#endif
