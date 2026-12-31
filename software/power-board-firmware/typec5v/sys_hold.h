/* After reset PD1 is analog: IDR is 0 even if C159 still holds SYS_EN (RM0444:
 * analog disables the Schmitt trigger). Sample as a floating input, then ODR=1
 * before MODER=output. AUD_EN / FAN5V have no hold cap: raise them with SYS_EN. */
#ifndef SYS_HOLD_H
#define SYS_HOLD_H
#include <stdint.h>
#include "stm32g0xx.h"

static inline uint32_t sys_en_sample_hold(void)
{
    uint32_t m;
    RCC->IOPENR |= RCC_IOPENR_GPIODEN | RCC_IOPENR_GPIOCEN;
    (void)RCC->IOPENR;
    GPIOD->PUPDR &= ~(3u << 2);                          /* PD1 no pull */
    m = GPIOD->MODER;
    GPIOD->MODER = m & ~(3u << 2);                       /* PD1 input */
    (void)GPIOD->IDR;
    if (!((GPIOD->IDR >> 1) & 1u)) return 0u;
    GPIOD->BSRR = (1u << 1) | (1u << 3);                 /* SYS_EN, AUD_EN */
    m = GPIOD->MODER;
    GPIOD->MODER = (m & ~((3u << 2) | (3u << 6))) | (1u << 2) | (1u << 6);
    GPIOC->BSRR = 1u << 7;                               /* FAN5V_EN */
    m = GPIOC->MODER;
    GPIOC->MODER = (m & ~(3u << 14)) | (1u << 14);
    return 1u;
}

#endif
