#ifndef SIM_PERIPH_H
#define SIM_PERIPH_H
GPIO_TypeDef *sim_gpio(int n);
RCC_TypeDef *sim_rcc(void);
I2C_TypeDef *sim_i2c(int n);
ADC_TypeDef *sim_adc(void);
ADC_Common_TypeDef *sim_adc_common(void);
extern uint16_t sim_otp_ts_cal1, sim_otp_ts_cal2, sim_otp_vrefint_cal;
UCPD_TypeDef *sim_ucpd(int n);
SYSCFG_TypeDef *sim_syscfg(void);
TIM_TypeDef *sim_tim7(void);
TIM_TypeDef *sim_tim3(void);
USART_TypeDef *sim_usart1(void);
uint32_t sim_usart1_rdr(void);
IWDG_TypeDef *sim_iwdg(void);
SysTick_Type *sim_systick(void);
#undef GPIOA
#undef GPIOB
#undef GPIOC
#undef GPIOD
#undef GPIOE
#undef GPIOF
#undef RCC
#undef I2C1
#undef I2C2
#undef ADC1
#undef ADC1_COMMON
#undef UCPD1
#undef UCPD2
#undef SYSCFG
#undef TIM7
#undef TIM3
#undef USART1
#undef IWDG
#define GPIOA (sim_gpio(0))
#define GPIOB (sim_gpio(1))
#define GPIOC (sim_gpio(2))
#define GPIOD (sim_gpio(3))
#define GPIOE (sim_gpio(4))
#define GPIOF (sim_gpio(5))
#define RCC (sim_rcc())
#define I2C1 (sim_i2c(0))
#define I2C2 (sim_i2c(1))
#define ADC1 (sim_adc())
#define ADC1_COMMON (sim_adc_common())
#define OTP_TS_CAL1 (sim_otp_ts_cal1)
#define OTP_TS_CAL2 (sim_otp_ts_cal2)
#define OTP_VREFINT_CAL (sim_otp_vrefint_cal)
#define UCPD1 (sim_ucpd(0))
#define UCPD2 (sim_ucpd(1))
#define SYSCFG (sim_syscfg())
#define TIM7 (sim_tim7())
#define TIM3 (sim_tim3())
#define USART1 (sim_usart1())
#define IWDG (sim_iwdg())
#define SysTick (sim_systick())
#endif
