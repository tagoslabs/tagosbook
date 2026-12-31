/* kbd-tp-v2 kbd-i2c: keyboard matrix -> I2C1 slave register map (0x3C).
 *
 * Scanner, clock, GPIO init, UCPD strobes, keymap and the 220-byte SWD RAM
 * debug block at 0x20000000 are copied from TEST 5 (proven on hardware:
 * 105/105 keys, Esc=Esc, PA8 backlight ON). New in this image:
 *   - per-key 5-scan debounce, ghost (rectangle) flag
 *   - I2C1 slave on PB6=SCL / PB7=SDA (AF6), interrupt driven, address 0x3C
 *   - EC_IRQ on PB5, open-drain only, active low
 *   - IWDG ~0.5 s (software-started, frozen while the core is halted by SWD)
 * Never touched: PA13/PA14 (SWD; PA14 never read), PB3/PB4/PD4..PD6 (LEDs),
 * Flash/option bytes, ROM bootloader entry.
 */
#include <stddef.h>
#include <stdint.h>
#include "stm32g0xx.h"
#include "keymap.h"

#define MAGIC 0x4B425444U
#define HSI_HZ 16000000U
#define TICK_MASK 0x00FFFFFFU
#define FRAME_TICKS (HSI_HZ / 1000U)
#define SETTLE_TICKS (HSI_HZ / 100000U) /* >=10us per column */

/* ---- I2C protocol (see PROTOCOL.md) ---- */
#define I2C_ADDR7 0x3CU
#define PROTO_VERSION 1U
#define DEBOUNCE_SCANS 5U      /* 5 consecutive ~1 ms scans */
#define FN_KEY_INDEX 66U       /* keymap.json: MODIFIERKEY_FN, PC0/PB12 */
#define PAD_KEY_INDEX 67U      /* keymap.json: physical corner pad PD3/J1.8 */
#define BITMAP_BYTES 14U       /* 105 keys -> bits 0..104 */
#define FLAG_FN 0x01U
#define FLAG_GHOST 0x02U
#define FLAG_PAD 0x04U
#define I2C_TIMINGR_VALUE 0x10320309U /* RM0444 16 MHz Fm example; slave uses SDADEL/SCLDEL */
#define I2C_TIMEOUTA_25MS 195U        /* (195+1)*2048/16MHz = 25.1 ms SCL-low */
#define I2C_SW_TIMEOUT_TICKS (HSI_HZ / 20U) /* 50 ms without ISR progress */
#define IWDG_RELOAD 500U              /* LSI 32 kHz / 32 = 1 kHz -> ~0.5 s */

enum {
    REG_MAGIC0 = 0x00, REG_MAGIC1 = 0x01, REG_VERSION = 0x02, REG_SEQ = 0x03,
    REG_FLAGS = 0x04, REG_BITMAP = 0x05, REG_SCAN_LO = 0x13, REG_SCAN_HI = 0x14,
    REG_KEYCOUNT = 0x15, REG_DEBOUNCE = 0x16, REG_CHECKSUM = 0x17, REG_SIZE = 0x18
};
_Static_assert(REG_BITMAP + BITMAP_BYTES == REG_SCAN_LO, "map layout");
_Static_assert(KEY_COUNT <= BITMAP_BYTES * 8U, "bitmap size");

typedef struct {
    uint32_t magic;                    /* 0 */
    uint32_t sequence_begin;           /* 4: odd while updating */
    uint32_t scan_counter;             /* 8: completed full scans */
    uint32_t raw_matrix[COLUMN_COUNT]; /* 12..83: bit 0..7 = row active-low */
    uint32_t fn;                       /* 84: physical PD3/J1.8 -> GND */
    uint32_t pressed_count;            /* 88: total mapped keys, may exceed 16 */
    uint8_t pressed_indices[PRESSED_CAPACITY]; /* 92..107: 0-based, unused=255 */
    uint8_t ever_pressed[KEY_COUNT];    /* 108..212: sticky 0/1, reset at boot */
    uint8_t reserved[3];               /* 213..215: zero */
    uint32_t sequence_end;             /* 216: stable iff equal to begin, even */
} KeyboardDebug;

_Static_assert(sizeof(KeyboardDebug) == 220U, "debug size");
_Static_assert(offsetof(KeyboardDebug, raw_matrix) == 12U, "matrix offset");
_Static_assert(offsetof(KeyboardDebug, sequence_end) == 216U, "end offset");

/* Extra SWD-only counters right after the TEST 5 block (0x200000DC). */
typedef struct {
    uint32_t magic;          /* 0x44433249 "I2CD" */
    uint32_t addr_matches;
    uint32_t reads;
    uint32_t writes;
    uint32_t bytes_tx;
    uint32_t bytes_rx;
    uint32_t nack;
    uint32_t berr;
    uint32_t arlo;
    uint32_t ovr;
    uint32_t timeout;
    uint32_t sw_recover;
    uint32_t seq_changes;
} I2cDebug;
_Static_assert(sizeof(I2cDebug) == 52U, "i2c debug size");

volatile KeyboardDebug kbd_debug
    __attribute__((section(".kbd_debug"), used, aligned(4)));
volatile I2cDebug i2c_debug
    __attribute__((section(".i2c_debug"), used, aligned(4)));

/* ---- shared state main <-> I2C ISR ---- */
static volatile uint8_t snap_buf[2][REG_SIZE]; /* main writes [!snap_pub] */
static volatile uint8_t snap_pub;              /* index the ISR may latch */
static volatile uint8_t cur_seq;               /* written by main only */
static volatile uint8_t acked_seq;             /* written by ISR only */
static volatile uint8_t i2c_active;
static volatile uint32_t i2c_last_event;
/* ISR-private */
static uint8_t tx_buf[REG_SIZE];
static uint8_t reg_ptr;
static uint8_t xfer_dir; /* 0 idle, 1 host writes, 2 host reads */
static uint8_t rx_count;
static uint8_t tx_start;
static uint8_t tx_loaded;
/* main-private */
static uint8_t deb_state[BITMAP_BYTES];
static uint8_t deb_count[KEY_COUNT];
static uint8_t ghost_state;
static uint8_t ghost_count;
static uint16_t scan16;

static void clock_init(void)
{
    SysTick->CTRL = 0U;
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) { }
    RCC->CFGR &= ~(RCC_CFGR_SW | RCC_CFGR_HPRE | RCC_CFGR_PPRE);
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSISYS) { }
    RCC->CR &= ~RCC_CR_HSIDIV;
    RCC->CR &= ~RCC_CR_PLLON;
    __DSB();
    __ISB();
}

/* Per-pin RMW, never whole-port replacement: preserve SWD/LED pins. */
static void input_pullup(const Pin *p)
{
    const uint32_t shift = (uint32_t)p->pin * 2U;
    p->port->MODER &= ~(3U << shift);
    p->port->PUPDR = (p->port->PUPDR & ~(3U << shift)) | (1U << shift);
}

static void output_low(GPIO_TypeDef *port, uint32_t pin)
{
    port->BSRR = 1U << (pin + 16U); /* preload zero before enabling output */
    port->OTYPER &= ~(1U << pin);
    port->OSPEEDR &= ~(3U << (pin * 2U));
    port->PUPDR &= ~(3U << (pin * 2U));
    port->MODER = (port->MODER & ~(3U << (pin * 2U))) | (1U << (pin * 2U));
}

static void output_high(GPIO_TypeDef *port, uint32_t pin)
{
    port->BSRR = 1U << pin; /* preload one before enabling output */
    port->OTYPER &= ~(1U << pin);
    port->OSPEEDR &= ~(3U << (pin * 2U));
    port->PUPDR &= ~(3U << (pin * 2U));
    port->MODER = (port->MODER & ~(3U << (pin * 2U))) | (1U << (pin * 2U));
}

/* EC_IRQ PB5: open-drain ONLY. ODR=1 -> released (R13 10k pulls to 3V3). */
#define IRQ_PIN 5U
#define IRQ_RELEASE() (GPIOB->BSRR = 1U << IRQ_PIN)
#define IRQ_ASSERT() (GPIOB->BSRR = 1U << (IRQ_PIN + 16U))

static void gpio_init(void)
{
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN |
                   RCC_IOPENR_GPIOCEN | RCC_IOPENR_GPIODEN;
    RCC->APBENR2 |= RCC_APBENR2_SYSCFGEN;
    (void)RCC->IOPENR;
    (void)RCC->APBENR2;
    /* Volatile strobes disable BOTH UCPD dead-battery pull-down networks,
     * before PA8/PB15/PD0/PD2 are used. This does not touch option bytes. */
    SYSCFG->CFGR1 |= SYSCFG_CFGR1_UCPD1_STROBE | SYSCFG_CFGR1_UCPD2_STROBE;
    __DSB();
    output_high(GPIOA, 8U); /* backlight ON at 100% (as TEST 5) */
    output_low(GPIOA, 15U); /* D1 heartbeat only */
    for (uint32_t i = 0; i < COLUMN_COUNT; ++i) {
        const Pin *p = &columns[i];
        p->port->MODER &= ~(3U << ((uint32_t)p->pin * 2U)); /* Hi-Z first */
        p->port->PUPDR &= ~(3U << ((uint32_t)p->pin * 2U));
        p->port->BSRR = 1U << ((uint32_t)p->pin + 16U);
        p->port->OTYPER |= 1U << p->pin; /* never drive high */
        p->port->OSPEEDR &= ~(3U << ((uint32_t)p->pin * 2U));
    }
    for (uint32_t i = 0; i < ROW_COUNT; ++i) input_pullup(&rows[i]);
    const Pin physical_fn = {GPIOD, 3U};
    input_pullup(&physical_fn);
    /* PB5 EC_IRQ: preload released, open-drain BEFORE switching to output. */
    IRQ_RELEASE();
    GPIOB->OTYPER |= 1U << IRQ_PIN;
    GPIOB->PUPDR &= ~(3U << (IRQ_PIN * 2U));
    GPIOB->OSPEEDR &= ~(3U << (IRQ_PIN * 2U));
    GPIOB->MODER = (GPIOB->MODER & ~(3U << (IRQ_PIN * 2U))) | (1U << (IRQ_PIN * 2U));
}

static uint32_t ticks(void)
{
    return (TICK_MASK - SysTick->VAL) & TICK_MASK;
}

static void wait_ticks(uint32_t start, uint32_t duration)
{
    while (((ticks() - start) & TICK_MASK) < duration) { }
}

/* ---- TEST 5 RAM debug ABI, unchanged ---- */
static void debug_init(void)
{
    volatile uint8_t *bytes = (volatile uint8_t *)&kbd_debug;
    for (uint32_t i = 0; i < sizeof(kbd_debug); ++i) bytes[i] = 0U;
    for (uint32_t i = 0; i < PRESSED_CAPACITY; ++i)
        kbd_debug.pressed_indices[i] = 255U;
    bytes = (volatile uint8_t *)&i2c_debug;
    for (uint32_t i = 0; i < sizeof(i2c_debug); ++i) bytes[i] = 0U;
    __DMB();
    kbd_debug.magic = MAGIC;
    i2c_debug.magic = 0x44433249U;
}

static void publish(const uint32_t raw[COLUMN_COUNT], uint32_t physical_fn)
{
    const uint32_t next = kbd_debug.sequence_begin + 2U;
    kbd_debug.sequence_begin = next - 1U;
    __DMB();
    for (uint32_t i = 0; i < COLUMN_COUNT; ++i) kbd_debug.raw_matrix[i] = raw[i];
    kbd_debug.fn = physical_fn;
    uint32_t count = 0U;
    for (uint32_t i = 0; i < PRESSED_CAPACITY; ++i)
        kbd_debug.pressed_indices[i] = 255U;
    for (uint32_t i = 0; i < KEY_COUNT; ++i) {
        const KeyPair *key = &keypairs[i];
        const uint32_t down = key->column == 255U ? physical_fn :
                              ((raw[key->column] >> key->row) & 1U);
        if (down != 0U) {
            if (count < PRESSED_CAPACITY) kbd_debug.pressed_indices[count] = (uint8_t)i;
            ++count;
            kbd_debug.ever_pressed[i] = 1U;
        }
    }
    kbd_debug.pressed_count = count;
    kbd_debug.scan_counter++;
    __DMB();
    kbd_debug.sequence_end = next;
    __DMB();
    kbd_debug.sequence_begin = next;
}

/* ---- key processing ---- */
static void raw_to_bitmap(const uint32_t raw[COLUMN_COUNT], uint32_t pad,
                          uint8_t out[BITMAP_BYTES])
{
    for (uint32_t i = 0; i < BITMAP_BYTES; ++i) ((volatile uint8_t *)out)[i] = 0U;
    for (uint32_t i = 0; i < KEY_COUNT; ++i) {
        const KeyPair *key = &keypairs[i];
        const uint32_t down = key->column == 255U ? (pad & 1U) :
                              ((raw[key->column] >> key->row) & 1U);
        if (down != 0U) out[i >> 3] |= (uint8_t)(1U << (i & 7U));
    }
}

static uint32_t bit_count8(uint32_t v)
{
    uint32_t n = 0U;
    for (v &= 0xFFU; v != 0U; v &= v - 1U) ++n;
    return n;
}

/* 1 if any two columns c1,c2 and rows r1,r2 show >=3 of the 4 corners. */
static uint32_t ghost_detect(const uint32_t raw[COLUMN_COUNT])
{
    for (uint32_t a = 0; a < COLUMN_COUNT; ++a) {
        if ((raw[a] & 0xFFU) == 0U) continue;
        for (uint32_t b = a + 1U; b < COLUMN_COUNT; ++b) {
            const uint32_t common = raw[a] & raw[b] & 0xFFU;
            if (common != 0U && bit_count8(raw[a] | raw[b]) >= 2U) return 1U;
        }
    }
    return 0U;
}

/* A key changes only after DEBOUNCE_SCANS consecutive scans disagreeing with
 * the debounced state; any agreeing scan resets its counter. */
static uint32_t debounce_step(const uint8_t raw_bm[BITMAP_BYTES], uint32_t raw_ghost)
{
    uint32_t changed = 0U;
    for (uint32_t i = 0; i < KEY_COUNT; ++i) {
        const uint8_t mask = (uint8_t)(1U << (i & 7U));
        const uint32_t r = (raw_bm[i >> 3] & mask) != 0U;
        const uint32_t d = (deb_state[i >> 3] & mask) != 0U;
        if (r == d) {
            deb_count[i] = 0U;
        } else if (++deb_count[i] >= DEBOUNCE_SCANS) {
            deb_state[i >> 3] ^= mask;
            deb_count[i] = 0U;
            changed = 1U;
        }
    }
    if ((raw_ghost != 0U) == (ghost_state != 0U)) {
        ghost_count = 0U;
    } else if (++ghost_count >= DEBOUNCE_SCANS) {
        ghost_state = raw_ghost != 0U;
        ghost_count = 0U;
        changed = 1U;
    }
    return changed;
}

static uint32_t deb_key(uint32_t i)
{
    return (deb_state[i >> 3] >> (i & 7U)) & 1U;
}

/* Fill the buffer the ISR is NOT allowed to latch, then flip the index.
 * The ISR copies a whole buffer at address-match time and main cannot run
 * during the ISR, so every I2C read burst is one consistent snapshot. */
static void publish_snapshot(void)
{
    const uint8_t w = (uint8_t)(snap_pub ^ 1U);
    volatile uint8_t *s = snap_buf[w];
    s[REG_MAGIC0] = 0x4BU; /* 'K' */
    s[REG_MAGIC1] = 0x42U; /* 'B' */
    s[REG_VERSION] = PROTO_VERSION;
    s[REG_SEQ] = cur_seq;
    s[REG_FLAGS] = (uint8_t)((deb_key(FN_KEY_INDEX) ? FLAG_FN : 0U) |
                             (ghost_state ? FLAG_GHOST : 0U) |
                             (deb_key(PAD_KEY_INDEX) ? FLAG_PAD : 0U));
    for (uint32_t i = 0; i < BITMAP_BYTES; ++i) s[REG_BITMAP + i] = deb_state[i];
    s[REG_SCAN_LO] = (uint8_t)(scan16 & 0xFFU);
    s[REG_SCAN_HI] = (uint8_t)(scan16 >> 8);
    s[REG_KEYCOUNT] = (uint8_t)KEY_COUNT;
    s[REG_DEBOUNCE] = (uint8_t)DEBOUNCE_SCANS;
    uint8_t x = 0U;
    for (uint32_t i = 0; i < REG_CHECKSUM; ++i) x ^= s[i];
    s[REG_CHECKSUM] = x;
    __DMB();
    snap_pub = w;
    __DMB();
}

static void update_irq_line(void)
{
    __disable_irq();
    if (cur_seq != acked_seq) IRQ_ASSERT(); else IRQ_RELEASE();
    __enable_irq();
}

static void process_scan(const uint32_t raw[COLUMN_COUNT], uint32_t pad)
{
    uint8_t raw_bm[BITMAP_BYTES];
    publish(raw, pad); /* TEST 5 SWD debug block */
    raw_to_bitmap(raw, pad, raw_bm);
    if (debounce_step(raw_bm, ghost_detect(raw)) != 0U) {
        cur_seq = (uint8_t)(cur_seq + 1U);
        i2c_debug.seq_changes++;
    }
    scan16 = (uint16_t)(scan16 + 1U);
    publish_snapshot();
    update_irq_line();
}

/* ---- I2C1 slave ---- */
static void i2c_reset_state(void)
{
    xfer_dir = 0U;
    rx_count = 0U;
    tx_loaded = 0U;
    reg_ptr = 0U;
    i2c_active = 0U;
}

static void i2c_init(void)
{
    RCC->APBENR1 |= RCC_APBENR1_I2C1EN;
    (void)RCC->APBENR1;
    RCC->APBRSTR1 |= RCC_APBRSTR1_I2C1RST;
    RCC->APBRSTR1 &= ~RCC_APBRSTR1_I2C1RST;
    RCC->CCIPR &= ~RCC_CCIPR_I2C1SEL; /* I2C1 kernel clock = PCLK = HSI16 */
    /* PB6 SCL / PB7 SDA: AF6, open-drain, no internal pulls (R10/R11 2.2k
     * to 3V3 on the board), low speed. MODER switched last. */
    for (uint32_t pin = 6U; pin <= 7U; ++pin) {
        GPIOB->OTYPER |= 1U << pin;
        GPIOB->PUPDR &= ~(3U << (pin * 2U));
        GPIOB->OSPEEDR &= ~(3U << (pin * 2U));
        GPIOB->AFR[0] = (GPIOB->AFR[0] & ~(0xFU << (pin * 4U))) | (6U << (pin * 4U));
        GPIOB->MODER = (GPIOB->MODER & ~(3U << (pin * 2U))) | (2U << (pin * 2U));
    }
    I2C1->CR1 = 0U; /* PE=0, analog filter on, DNF=0, stretching allowed */
    I2C1->CR2 = 0U;
    I2C1->TIMINGR = I2C_TIMINGR_VALUE;
    I2C1->TIMEOUTR = I2C_TIMEOUTA_25MS; /* TIDLE=0: SCL-low timeout */
    I2C1->TIMEOUTR = I2C_TIMEOUTA_25MS | I2C_TIMEOUTR_TIMOUTEN;
    I2C1->OAR2 = 0U;
    I2C1->OAR1 = 0U;
    I2C1->OAR1 = I2C_OAR1_OA1EN | (I2C_ADDR7 << 1);
    i2c_reset_state();
    I2C1->CR1 = I2C_CR1_ADDRIE | I2C_CR1_RXIE | I2C_CR1_TXIE | I2C_CR1_STOPIE |
                I2C_CR1_NACKIE | I2C_CR1_ERRIE;
    I2C1->CR1 |= I2C_CR1_PE;
    NVIC->ISER[0] = 1U << (uint32_t)I2C1_IRQn;
}

/* PE=0 resets the I2C state machine and releases SCL/SDA (RM0444 software reset). */
static void i2c_recover(void)
{
    __disable_irq();
    I2C1->CR1 &= ~I2C_CR1_PE;
    for (uint32_t i = 0; i < 4U; ++i) (void)I2C1->CR1; /* PE low >= 3 APB clocks */
    I2C1->ICR = 0x3F38U; /* all clearable flags */
    i2c_reset_state();
    I2C1->CR1 |= I2C_CR1_PE;
    i2c_debug.sw_recover++;
    __enable_irq();
}

static uint32_t range_covers(uint32_t start, uint32_t n, uint32_t off)
{
    if (n >= REG_SIZE) return 1U;
    const uint32_t d = off >= start ? off - start : off + REG_SIZE - start;
    return d < n;
}

static void i2c_end_transfer(void)
{
    if (xfer_dir == 2U) {
        uint32_t sent = tx_loaded;
        /* A byte still sitting in TXDR was never clocked out. */
        if ((I2C1->ISR & I2C_ISR_TXE) == 0U && sent != 0U) --sent;
        I2C1->ISR = I2C_ISR_TXE; /* flush TXDR */
        i2c_debug.bytes_tx += sent;
        if (range_covers(tx_start, sent, REG_SEQ)) {
            acked_seq = tx_buf[REG_SEQ];
            if (acked_seq == cur_seq) IRQ_RELEASE();
        }
        reg_ptr = 0U; /* next plain read starts at 0x00 */
    }
    xfer_dir = 0U;
    rx_count = 0U;
    tx_loaded = 0U;
    i2c_active = 0U;
}

void I2C1_IRQHandler(void)
{
    const uint32_t isr = I2C1->ISR;
    i2c_last_event = ticks();
    if ((isr & (I2C_ISR_BERR | I2C_ISR_ARLO | I2C_ISR_OVR | I2C_ISR_TIMEOUT)) != 0U) {
        if (isr & I2C_ISR_BERR) i2c_debug.berr++;
        if (isr & I2C_ISR_ARLO) i2c_debug.arlo++;
        if (isr & I2C_ISR_OVR) i2c_debug.ovr++;
        if (isr & I2C_ISR_TIMEOUT) i2c_debug.timeout++;
        I2C1->ICR = I2C_ICR_BERRCF | I2C_ICR_ARLOCF | I2C_ICR_OVRCF |
                    I2C_ICR_TIMOUTCF | I2C_ICR_PECCF | I2C_ICR_ALERTCF;
        if (isr & I2C_ISR_RXNE) (void)I2C1->RXDR;
        xfer_dir = 0U; /* abort: no ack of IRQ, pointer back to 0 */
        I2C1->ISR = I2C_ISR_TXE;
        i2c_reset_state();
        return;
    }
    if (isr & I2C_ISR_RXNE) {
        const uint8_t b = (uint8_t)I2C1->RXDR;
        i2c_debug.bytes_rx++;
        if (xfer_dir == 1U) {
            if (rx_count == 0U) reg_ptr = b < REG_SIZE ? b : 0U;
            if (rx_count != 0xFFU) ++rx_count; /* further bytes ignored */
        }
    }
    if (isr & I2C_ISR_ADDR) {
        i2c_debug.addr_matches++;
        if (isr & I2C_ISR_DIR) { /* host reads */
            const uint8_t r = snap_pub;
            for (uint32_t i = 0; i < REG_SIZE; ++i) tx_buf[i] = snap_buf[r][i];
            xfer_dir = 2U;
            tx_start = reg_ptr;
            tx_loaded = 0U;
            I2C1->ISR = I2C_ISR_TXE; /* drop any stale byte */
            i2c_debug.reads++;
        } else {
            xfer_dir = 1U;
            rx_count = 0U;
            i2c_debug.writes++;
        }
        i2c_active = 1U;
        I2C1->ICR = I2C_ICR_ADDRCF;
    }
    if (isr & I2C_ISR_TXIS) {
        /* Always write something: an unserviced TXIS would stretch SCL. */
        I2C1->TXDR = xfer_dir == 2U ? tx_buf[reg_ptr] : 0xFFU;
        reg_ptr = (uint8_t)(reg_ptr + 1U >= REG_SIZE ? 0U : reg_ptr + 1U);
        ++tx_loaded;
    }
    if (isr & I2C_ISR_NACKF) {
        i2c_debug.nack++;
        I2C1->ICR = I2C_ICR_NACKCF;
    }
    if (isr & I2C_ISR_STOPF) {
        I2C1->ICR = I2C_ICR_STOPCF;
        i2c_end_transfer();
    }
}

static void i2c_watchdog(void)
{
    if (i2c_active != 0U &&
        ((ticks() - i2c_last_event) & TICK_MASK) > I2C_SW_TIMEOUT_TICKS)
        i2c_recover();
}

static void iwdg_init(void)
{
    RCC->APBENR1 |= RCC_APBENR1_DBGEN;
    (void)RCC->APBENR1;
    DBG->APBFZ1 |= DBG_APB_FZ1_DBG_IWDG_STOP; /* no reset while halted by SWD */
    IWDG->KR = 0xCCCCU; /* start (also starts LSI) */
    IWDG->KR = 0x5555U; /* unlock PR/RLR */
    IWDG->PR = 3U;      /* /32 */
    IWDG->RLR = IWDG_RELOAD;
    for (uint32_t i = 0; i < 100000U && IWDG->SR != 0U; ++i) { }
    IWDG->KR = 0xAAAAU;
}

int main(void)
{
    /* Mask inherited ROM interrupts; no PA14 read, no ROM jump. */
    NVIC->ICER[0] = 0xFFFFFFFFU;
    NVIC->ICPR[0] = 0xFFFFFFFFU;
    SCB->VTOR = 0x08000000U;
    __DSB();
    __ISB();
    clock_init();
    gpio_init();
    debug_init();
    SysTick->LOAD = TICK_MASK;
    SysTick->VAL = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
    publish_snapshot();
    i2c_init();
    iwdg_init();
    __enable_irq();
    uint32_t heartbeat = 0U;
    for (;;) {
        const uint32_t frame_start = ticks();
        uint32_t raw[COLUMN_COUNT];
        for (uint32_t col = 0; col < COLUMN_COUNT; ++col) {
            const Pin *p = &columns[col];
            const uint32_t shift = (uint32_t)p->pin * 2U;
            /* Only this column is OD-low; every other column stays input.
             * The I2C ISR never writes MODER, so this RMW is not racy. */
            p->port->MODER = (p->port->MODER & ~(3U << shift)) | (1U << shift);
            __DSB();
            wait_ticks(ticks(), SETTLE_TICKS);
            uint32_t bits = 0U;
            for (uint32_t row = 0; row < ROW_COUNT; ++row)
                if ((rows[row].port->IDR & (1U << rows[row].pin)) == 0U)
                    bits |= 1U << row;
            raw[col] = bits;
            p->port->MODER &= ~(3U << shift); /* release before next column */
        }
        const uint32_t physical_fn = (GPIOD->IDR & (1U << 3U)) == 0U;
        process_scan(raw, physical_fn);
        i2c_watchdog();
        IWDG->KR = 0xAAAAU;
        if (++heartbeat == 500U) {
            GPIOA->ODR ^= 1U << 15U; /* ~500ms on / 500ms off */
            heartbeat = 0U;
        }
        wait_ticks(frame_start, FRAME_TICKS); /* ~1kHz complete scans */
    }
}
