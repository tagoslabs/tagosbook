/* Host stm32g0xx.h: the vendor stm32g0b1xx.h (copied by run_tests.sh with core_cm0plus.h -> host_core.h), then every peripheral
 * instance macro is redirected to a simulator function.  Each register access through the macro first lets the simulated hardware
 * catch up (writes since the last access, flags, interrupts) and then returns the peripheral's register block in host RAM. */
#ifndef HOST_STM32G0XX_H
#define HOST_STM32G0XX_H
#include "stm32g0b1xx_host.h"
#include "sim_periph.h"
#endif
