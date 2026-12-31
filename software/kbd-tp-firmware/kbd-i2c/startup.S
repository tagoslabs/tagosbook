.syntax unified
.cpu cortex-m0plus
.thumb
.global Reset_Handler
.global Default_Handler
.extern main
.extern I2C1_IRQHandler

.section .isr_vector,"a",%progbits
.balign 256
.global g_pfnVectors
g_pfnVectors:
.word _estack
.word Reset_Handler
.word Default_Handler /* NMI */
.word Default_Handler /* HardFault */
.rept 7
.word 0
.endr
.word Default_Handler /* SVCall */
.word 0
.word 0
.word Default_Handler /* PendSV */
.word Default_Handler /* SysTick, unused: polling only */
.rept 23 /* IRQ0..IRQ22 unused */
.word Default_Handler
.endr
.word I2C1_IRQHandler /* IRQ23 = I2C1 (vector 39) */
.rept 8 /* IRQ24..IRQ31 unused */
.word Default_Handler
.endr
.size g_pfnVectors, .-g_pfnVectors

.section .text.Reset_Handler,"ax",%progbits
.thumb_func
.type Reset_Handler,%function
Reset_Handler:
    cpsid i
    ldr r0, =_estack
    mov sp, r0
    ldr r0, =_sidata
    ldr r1, =_sdata
    ldr r2, =_edata
1:
    cmp r1, r2
    bcs 2f
    ldr r3, [r0]
    str r3, [r1]
    adds r0, #4
    adds r1, #4
    b 1b
2:
    ldr r1, =_sbss
    ldr r2, =_ebss
    movs r3, #0
3:
    cmp r1, r2
    bcs 4f
    str r3, [r1]
    adds r1, #4
    b 3b
4:
    bl main
    b Default_Handler
.size Reset_Handler, .-Reset_Handler

.section .text.Default_Handler,"ax",%progbits
.thumb_func
.type Default_Handler,%function
Default_Handler:
    b .
.size Default_Handler, .-Default_Handler
