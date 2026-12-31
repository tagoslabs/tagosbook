/* Host replacement for core_cm0plus.h (only what stm32g0b1xx.h, main.c and pd_phy.c use). */
#ifndef HOST_CORE_H
#define HOST_CORE_H
#include <stdint.h>
#define __I  volatile const
#define __O  volatile
#define __IO volatile
#define __IM volatile const
#define __OM volatile
#define __IOM volatile
typedef struct { __IOM uint32_t CTRL; __IOM uint32_t LOAD; __IOM uint32_t VAL; __IM uint32_t CALIB; } SysTick_Type;
#define SysTick_CTRL_ENABLE_Msk    (1UL << 0)
#define SysTick_CTRL_TICKINT_Msk   (1UL << 1)
#define SysTick_CTRL_CLKSOURCE_Msk (1UL << 2)
void sim_nvic_enable(int irq);
void sim_nvic_disable(int irq);
void sim_nvic_prio(int irq, uint32_t prio);
uint32_t sim_get_primask(void);
void sim_set_primask(uint32_t v);
#define NVIC_EnableIRQ(i)      sim_nvic_enable((int)(i))
#define NVIC_DisableIRQ(i)     sim_nvic_disable((int)(i))
#define NVIC_SetPriority(i, p) sim_nvic_prio((int)(i), (p))
#define __disable_irq()        sim_set_primask(1u)
#define __enable_irq()         sim_set_primask(0u)
#define __get_PRIMASK()        sim_get_primask()
#define __set_PRIMASK(v)       sim_set_primask(v)
#define __NOP()                ((void)0)
#define NVIC_SystemReset()     ((void)0)
#define __DSB()                ((void)0)
#define __ISB()                ((void)0)
#endif
