/* Host mock: real CMSIS/ST bit definitions and register layouts, but every
 * peripheral instance is redirected to a RAM struct the test controls. */
#ifndef MOCK_STM32_H
#define MOCK_STM32_H
#define STM32G0B1xx
#include_next <stm32g0xx.h>
#undef GPIOA
#undef GPIOB
#undef GPIOC
#undef GPIOD
#undef RCC
#undef SYSCFG
#undef SysTick
#undef NVIC
#undef SCB
#undef I2C1
#undef IWDG
#undef DBG
extern GPIO_TypeDef mock_ports[4];
extern RCC_TypeDef mock_rcc;
extern SYSCFG_TypeDef mock_syscfg;
extern SysTick_Type mock_systick;
extern NVIC_Type mock_nvic;
extern SCB_Type mock_scb;
extern I2C_TypeDef mock_i2c;
extern IWDG_TypeDef mock_iwdg;
extern DBG_TypeDef mock_dbg;
extern int mock_irq_enabled;
#define GPIOA (&mock_ports[0])
#define GPIOB (&mock_ports[1])
#define GPIOC (&mock_ports[2])
#define GPIOD (&mock_ports[3])
#define RCC (&mock_rcc)
#define SYSCFG (&mock_syscfg)
#define SysTick (&mock_systick)
#define NVIC (&mock_nvic)
#define SCB (&mock_scb)
#define I2C1 (&mock_i2c)
#define IWDG (&mock_iwdg)
#define DBG (&mock_dbg)
#define __DSB() ((void)0)
#define __ISB() ((void)0)
#define __DMB() ((void)0)
#define __enable_irq() (mock_irq_enabled = 1)
#define __disable_irq() (mock_irq_enabled = 0)
#endif
