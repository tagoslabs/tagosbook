/* v42 OTA bootloader. Samples PD1 as input (analog IDR is always 0) and holds
 * SYS_EN/AUD_EN/FAN5V if C159 is still high. Picks a CRC-valid slot with
 * boot-attempts < 3, otherwise stays on USART1 and accepts UPDATE. */
#include <stdint.h>
#include "stm32g0xx.h"
#include "ota.h"
#include "ota_flash.h"
#include "sys_hold.h"

void HardFault_Handler(void);
void USB_UCPD1_2_IRQHandler(void);
void TIM7_LPTIM2_IRQHandler(void);
void USART1_IRQHandler(void);
void EXTI2_3_IRQHandler(void);
void EXTI4_15_IRQHandler(void);
void RTC_TAMP_IRQHandler(void);
static void ota_jump(uint32_t slot);

static uint8_t ota_buf[OTA_PAYLOAD_MAX];
static char line[64];
static uint32_t line_n, sys_held;

static void gpio_mode(GPIO_TypeDef *g, uint32_t pin, uint32_t mode)
{
    uint32_t s = pin * 2u;
    g->MODER = (g->MODER & ~(3u << s)) | (mode << s);
}
static void uart_putc(char c)
{
    uint32_t t = 200000u;
    while (!(USART1->ISR & USART_ISR_TXE_TXFNF) && --t) {}
    USART1->TDR = (uint8_t)c;
}
static void uart_s(const char *s)
{
    while (*s) uart_putc(*s++);
}
static void iwdg_feed(void) { IWDG->KR = 0xAAAAu; }
static void hold_sys(void)
{
    sys_held = sys_en_sample_hold();
}
static void uart_init(void)
{
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
    RCC->APBENR2 |= RCC_APBENR2_USART1EN;
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~((0xFu << 4) | (0xFu << 8))) | (1u << 4) | (1u << 8);
    gpio_mode(GPIOA, 9, 2u);
    gpio_mode(GPIOA, 10, 2u);
    USART1->CR1 = 0;
    USART1->BRR = 139u;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}
static void iwdg_init(void)
{
    RCC->CSR |= RCC_CSR_LSION;
    { uint32_t t = 200000u; while (!(RCC->CSR & RCC_CSR_LSIRDY) && --t) {} }
    IWDG->KR = 0x5555u;
    IWDG->PR = 4u;
    IWDG->RLR = 1499u;
    { uint32_t t = 200000u; while (IWDG->SR && --t) {} }
    IWDG->KR = 0xCCCCu;
    IWDG->KR = 0xAAAAu;
}
static int rx_byte(uint8_t *c, uint32_t spins)
{
    while (spins--) {
        uint32_t isr;
        iwdg_feed();
        isr = USART1->ISR;
        if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) {
            USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
        }
        if (isr & USART_ISR_RXNE_RXFNE) {
            *c = (uint8_t)USART1->RDR;
            return 1;
        }
    }
    return 0;
}
static uint32_t parse_u(const char *s, const char **end)
{
    uint32_t v = 0, n = 0;
    while (*s == ' ') s++;
    while (*s >= '0' && *s <= '9') { v = v * 10u + (uint32_t)(*s - '0'); s++; n++; if (n > 8u) break; }
    *end = s;
    return n ? v : 0xFFFFFFFFu;
}
static uint32_t parse_x(const char *s, const char **end)
{
    uint32_t v = 0, n = 0, d;
    while (*s == ' ') s++;
    for (;;) {
        char c = *s;
        if (c >= '0' && c <= '9') d = (uint32_t)(c - '0');
        else if (c >= 'a' && c <= 'f') d = (uint32_t)(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') d = (uint32_t)(c - 'A' + 10);
        else break;
        v = (v << 4) | d; s++; n++;
        if (n > 8u) break;
    }
    *end = s;
    return n ? v : 0u;
}
static int do_update(uint32_t size, uint32_t crc, uint32_t seq, uint32_t slot)
{
    uint32_t off = 0, gap = 0;
    uint8_t ch;
    uint32_t att[2], max_seq = 0;
    if (ota_accept_req(size, seq, 0) != OTA_ERR_OK) { uart_s("{\"update\":\"err\",\"why\":1}\n"); return -1; }
    ota_meta_scan(ota_meta_mem(), att, &max_seq);
    if (seq <= max_seq) { uart_s("{\"update\":\"err\",\"why\":2}\n"); return -1; }
    uart_s("{\"update\":\"ready\"}\n");
    while (off < size) {
        if (!rx_byte(&ch, 200000u)) {
            gap++;
            if (gap > 20u) { uart_s("{\"update\":\"err\",\"why\":5}\n"); return -1; }
            continue;
        }
        gap = 0;
        ota_buf[off++] = ch;
    }
    if (ota_crc32(ota_buf, size) != crc) { uart_s("{\"update\":\"err\",\"why\":3}\n"); return -1; }
    if (ota_commit_slot(slot, ota_buf, size, crc, 0, seq)) { uart_s("{\"update\":\"err\",\"why\":4}\n"); return -1; }
    uart_s("{\"update\":\"ok\"}\n");
    { uint32_t t = 200000u; while (t--) { if (USART1->ISR & USART_ISR_TC) break; } }
    (void)ota_meta_append(slot, 1u, seq);
    ota_jump(slot);
    return 0;
}
static void recover(void)
{
    uart_s("{\"boot\":1,\"sys\":");
    uart_putc(sys_held ? '1' : '0');
    uart_s("}\n");
    for (;;) {
        uint8_t ch;
        iwdg_feed();
        if (!rx_byte(&ch, 80000u)) continue;
        if (ch == '\r') continue;
        if (ch == '\n') {
            const char *s, *e;
            uint32_t size, crc, seq;
            line[line_n] = 0;
            line_n = 0;
            s = line;
            while (*s == ' ') s++;
            if (s[0]=='P' && s[1]=='I' && s[2]=='N' && s[3]=='G' && s[4]==0) { uart_s("{\"pong\":1,\"boot\":1}\n"); continue; }
            if (!(s[0]=='U' && s[1]=='P' && s[2]=='D' && s[3]=='A' && s[4]=='T' && s[5]=='E')) continue;
            size = parse_u(s + 6, &e);
            crc = parse_x(e, &e);
            seq = parse_u(e, &e);
            (void)do_update(size, crc, seq, 0u);
            continue;
        }
        if (line_n + 1u < sizeof line) line[line_n++] = (char)ch;
        else line_n = 0;
    }
}

int main(void)
{
    ota_choice_t c;
    uint32_t att[2], max_seq = 0;
    hold_sys();
    uart_init();
    iwdg_init();
    ota_meta_scan(ota_meta_mem(), att, &max_seq);
    if (ota_pick(ota_slot_mem(0), ota_slot_mem(1), att, &c)) {
        (void)ota_meta_append(c.slot, att[c.slot] + 1u, c.seq);
        ota_jump(c.slot);
    }
    recover();
    return 0;
}
static void ota_jump(uint32_t slot)
{
    uint32_t base = ota_slot_base(slot);
    uint32_t sp = *(const uint32_t *)base;
    uint32_t rv = *(const uint32_t *)(base + 4u);
    __disable_irq();
    SCB->VTOR = base;
    __DSB();
    __ISB();
    __set_MSP(sp);
    ((void (*)(void))rv)();
    for (;;) {}
}

void HardFault_Handler(void)
{
    hold_sys();
    for (;;) iwdg_feed();
}
void USB_UCPD1_2_IRQHandler(void) {}
void TIM7_LPTIM2_IRQHandler(void) {}
void USART1_IRQHandler(void) {}
void EXTI2_3_IRQHandler(void) {}
void EXTI4_15_IRQHandler(void) {}
void RTC_TAMP_IRQHandler(void) {}
