.syntax unified
.cpu cortex-m0plus
.thumb
.global Reset_Handler
.extern main

.section .isr_vector,"a",%progbits
.balign 4
g_pfnVectors:
.word _estack
.word Reset_Handler
.word Default_Handler /* NMI */
.word HardFault_Handler /* HardFault (v12: main.c, TPS EN low) */
.rept 7
.word 0               /* reserved */
.endr
.word Default_Handler /* SVCall */
.word 0
.word 0
.word Default_Handler /* PendSV */
.word Default_Handler /* SysTick (interrupt never enabled: SysTick is polled) */
/* v12: external interrupts 0..31 (RM0444 Table 59). Enabled: 8 USB_UCPD1_2, 18 TIM7_LPTIM2, 27 USART1 (v40 RX ring).
 * v54: IRQ 2 RTC_TAMP (WUT EXTI19), IRQ 6 EXTI2_3 (PB3 CH224_PG), IRQ 7 EXTI4_15 (PB5 PWR_BTN, PD9 ALERT). */
.word Default_Handler /* IRQ 0 WWDG */
.word Default_Handler /* IRQ 1 PVD */
.word RTC_TAMP_IRQHandler /* IRQ 2 */
.word Default_Handler /* IRQ 3 FLASH */
.word Default_Handler /* IRQ 4 RCC */
.word Default_Handler /* IRQ 5 EXTI0_1 */
.word EXTI2_3_IRQHandler /* IRQ 6 */
.word EXTI4_15_IRQHandler /* IRQ 7 */
.word USB_UCPD1_2_IRQHandler /* IRQ 8 */
.rept 9
.word Default_Handler /* IRQ 9..17 */
.endr
.word TIM7_LPTIM2_IRQHandler /* IRQ 18 */
.rept 8
.word Default_Handler /* IRQ 19..26 */
.endr
.word USART1_IRQHandler /* IRQ 27 */
.rept 4
.word Default_Handler /* IRQ 28..31 */
.endr

.section .text.Reset_Handler,"ax",%progbits
.thumb_func
.type Reset_Handler,%function
Reset_Handler:
    cpsid i
    ldr r0, =_estack
    mov sp, r0
    /* copy .data from flash */
    ldr r0, =_sidata
    ldr r1, =_sdata
    ldr r2, =_edata
1:  cmp r1, r2
    bcs 2f
    ldr r3, [r0]
    str r3, [r1]
    adds r0, #4
    adds r1, #4
    b 1b
    /* zero .bss */
2:  ldr r1, =_sbss
    ldr r2, =_ebss
    movs r3, #0
3:  cmp r1, r2
    bcs 4f
    str r3, [r1]
    adds r1, #4
    b 3b
4:  bl main
5:  b 5b

.thumb_func
.type Default_Handler,%function
Default_Handler:
    ldr r0, =HardFault_Handler   /* v12: unexpected exception = same safe stop as a HardFault */
    bx r0
