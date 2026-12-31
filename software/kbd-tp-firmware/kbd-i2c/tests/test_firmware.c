/* Host logic tests: real main.c compiled against RAM-backed mock registers
 * plus a small behavioural model of the STM32 I2C v2 slave (RM0444 §I2C
 * slave transmitter/receiver with clock stretching). This proves the C
 * logic, not electrical behaviour or exact silicon timing. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define main firmware_main
#include "../main.c"
#undef main
GPIO_TypeDef mock_ports[4];
RCC_TypeDef mock_rcc;
SYSCFG_TypeDef mock_syscfg;
SysTick_Type mock_systick;
NVIC_Type mock_nvic;
SCB_Type mock_scb;
I2C_TypeDef mock_i2c;
IWDG_TypeDef mock_iwdg;
DBG_TypeDef mock_dbg;
int mock_irq_enabled;

#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); exit(1); } } while (0)

/* ---------------- I2C slave hardware model ---------------- */
static uint32_t hw_isr;     /* model of the real ISR register */
static int txdr_full;
static uint8_t txdr_val;
#define SENTINEL 0xDEAD0000U
#define CLEARABLE (I2C_ISR_ADDR | I2C_ISR_NACKF | I2C_ISR_STOPF | I2C_ISR_BERR | \
                   I2C_ISR_ARLO | I2C_ISR_OVR | I2C_ISR_PECERR | I2C_ISR_TIMEOUT | I2C_ISR_ALERT)

static void run_isr(void)
{
    mock_i2c.ISR = hw_isr;
    mock_i2c.ICR = 0U;
    mock_i2c.TXDR = SENTINEL;
    const uint32_t before = hw_isr;
    I2C1_IRQHandler();
    if (mock_i2c.ISR & I2C_ISR_TXE) { /* software flush (TXE written to 1) */
        if (!(before & I2C_ISR_TXE) || mock_i2c.ISR != before) { txdr_full = 0; hw_isr |= I2C_ISR_TXE; }
    }
    if (mock_i2c.TXDR != SENTINEL) {
        txdr_full = 1;
        txdr_val = (uint8_t)mock_i2c.TXDR;
        hw_isr &= ~(I2C_ISR_TXIS | I2C_ISR_TXE);
    }
    hw_isr &= ~(mock_i2c.ICR & CLEARABLE);
    hw_isr &= ~I2C_ISR_RXNE; /* handler always reads RXDR when RXNE */
}

/* Real HW re-enters the ISR while enabled flags stay set; allow a few. */
static void service(void)
{
    const uint32_t en = I2C_ISR_ADDR | I2C_ISR_NACKF | I2C_ISR_STOPF | I2C_ISR_RXNE |
                        I2C_ISR_TXIS | I2C_ISR_BERR | I2C_ISR_ARLO | I2C_ISR_OVR | I2C_ISR_TIMEOUT;
    for (int i = 0; i < 4 && (hw_isr & en); ++i) run_isr();
    CHECK((hw_isr & en) == 0U); /* nothing left pending => no SCL stretch hang */
}

static int dir_read;
static void sim_addr(int read)
{
    dir_read = read;
    hw_isr = (hw_isr & ~I2C_ISR_DIR) | I2C_ISR_ADDR | (read ? I2C_ISR_DIR : 0U);
    run_isr();
    CHECK(!(hw_isr & I2C_ISR_ADDR));
    if (read && (hw_isr & I2C_ISR_TXE)) { hw_isr |= I2C_ISR_TXIS; service(); }
}
static void sim_write(uint8_t b)
{
    mock_i2c.RXDR = b;
    hw_isr |= I2C_ISR_RXNE;
    service();
}
static uint8_t sim_read(int ack)
{
    CHECK(txdr_full); /* ISR must have preloaded a byte */
    const uint8_t v = txdr_val;
    txdr_full = 0;
    hw_isr |= I2C_ISR_TXE | I2C_ISR_TXIS; /* byte moved to shift register */
    service();                            /* ISR preloads the next byte */
    if (!ack) { hw_isr |= I2C_ISR_NACKF; service(); }
    return v;
}
static void sim_stop(void)
{
    hw_isr |= I2C_ISR_STOPF;
    service();
}

/* mode 0: write ptr + repeated start + read; 1: write ptr, STOP, read; ptr<0: plain read */
static void i2c_read(int ptr, int mode, uint8_t *out, int n)
{
    if (ptr >= 0) {
        sim_addr(0);
        sim_write((uint8_t)ptr);
        if (mode == 1) sim_stop();
    }
    sim_addr(1);
    for (int i = 0; i < n; ++i) out[i] = sim_read(i != n - 1);
    sim_stop();
}

static int irq_low(void)
{
    const uint32_t b = mock_ports[1].BSRR;
    CHECK(((b >> 5) & 1U) ^ ((b >> 21) & 1U)); /* last write touched PB5 */
    CHECK(mock_ports[1].OTYPER & (1U << 5));   /* always open-drain */
    return (b >> 21) & 1U;
}

/* ---------------- helpers ---------------- */
static void reset_all(void)
{
    memset(deb_state, 0, sizeof(deb_state));
    memset(deb_count, 0, sizeof(deb_count));
    ghost_state = ghost_count = 0U;
    scan16 = 0U;
    cur_seq = 0U;
    acked_seq = 0U;
    snap_pub = 0U;
    memset((void *)snap_buf, 0, sizeof(snap_buf));
    memset(tx_buf, 0, sizeof(tx_buf));
    debug_init();
    i2c_reset_state();
    hw_isr = I2C_ISR_TXE;
    txdr_full = 0;
    publish_snapshot();
    IRQ_RELEASE();
}
static void scan(const uint32_t raw[COLUMN_COUNT], uint32_t pad, int n)
{
    for (int i = 0; i < n; ++i) process_scan(raw, pad);
}
static void key_raw(unsigned idx, uint32_t raw[COLUMN_COUNT], uint32_t *pad)
{
    const KeyPair *k = &keypairs[idx];
    if (k->column == 255U) *pad = 1U; else raw[k->column] |= 1U << k->row;
}
static void snap(uint8_t s[REG_SIZE])
{
    i2c_read(0, 0, s, REG_SIZE);
    uint8_t x = 0;
    for (int i = 0; i < REG_CHECKSUM; ++i) x ^= s[i];
    CHECK(s[REG_CHECKSUM] == x);
    CHECK(s[0] == 0x4B && s[1] == 0x42 && s[2] == PROTO_VERSION);
    CHECK(s[REG_KEYCOUNT] == 105 && s[REG_DEBOUNCE] == 5);
}
static int bm_bit(const uint8_t s[REG_SIZE], unsigned i)
{
    return (s[REG_BITMAP + (i >> 3)] >> (i & 7)) & 1;
}
static int bm_count(const uint8_t s[REG_SIZE])
{
    int n = 0;
    for (unsigned i = 0; i < BITMAP_BYTES * 8U; ++i) n += bm_bit(s, i);
    return n;
}

/* ---------------- tests ---------------- */
static void test_gpio_i2c_init(void)
{
    memset(mock_ports, 0xa5, sizeof(mock_ports));
    GPIO_TypeDef before[4];
    memcpy(before, mock_ports, sizeof(before));
    gpio_init();
    memset(&mock_i2c, 0, sizeof(mock_i2c));
    memset(&mock_rcc, 0, sizeof(mock_rcc));
    memset(&mock_nvic, 0, sizeof(mock_nvic));
    mock_rcc.CCIPR = 0xFFFFFFFFU;
    i2c_init();
    iwdg_init();
#define PRESERVED(port, prev, mask2, mask1) do { \
    CHECK(((port)->MODER & (mask2)) == ((prev).MODER & (mask2))); \
    CHECK(((port)->PUPDR & (mask2)) == ((prev).PUPDR & (mask2))); \
    CHECK(((port)->OSPEEDR & (mask2)) == ((prev).OSPEEDR & (mask2))); \
    CHECK(((port)->OTYPER & (mask1)) == ((prev).OTYPER & (mask1))); \
    CHECK(((port)->AFR[1] & 0xFF00000U) == ((prev).AFR[1] & 0xFF00000U)); \
} while (0)
    /* SWD PA13/PA14 untouched (AFR[1] nibbles 5,6) */
    PRESERVED(GPIOA, before[0], (3U << 26) | (3U << 28), (1U << 13) | (1U << 14));
    /* LED outputs PB3/PB4 and PD4..PD6 untouched */
    PRESERVED(GPIOB, before[1], (3U << 6) | (3U << 8), (1U << 3) | (1U << 4));
    PRESERVED(GPIOD, before[3], (3U << 8) | (3U << 10) | (3U << 12), (1U << 4) | (1U << 5) | (1U << 6));
    CHECK((SYSCFG->CFGR1 & (3U << 9)) == (3U << 9));
    CHECK(((GPIOA->MODER >> 16) & 3U) == 1U && !(GPIOA->OTYPER & (1U << 8))); /* PA8 PP output */
    CHECK(((GPIOA->MODER >> 30) & 3U) == 1U);
    for (unsigned i = 0; i < COLUMN_COUNT; i++) {
        const Pin *p = &columns[i];
        CHECK(((p->port->MODER >> (2U * p->pin)) & 3U) == 0U);
        CHECK((p->port->OTYPER & (1U << p->pin)) != 0U);
    }
    for (unsigned i = 0; i < ROW_COUNT; i++) {
        const Pin *p = &rows[i];
        CHECK(((p->port->MODER >> (2U * p->pin)) & 3U) == 0U);
        CHECK(((p->port->PUPDR >> (2U * p->pin)) & 3U) == 1U);
    }
    CHECK(((GPIOD->PUPDR >> 6) & 3U) == 1U && ((GPIOD->MODER >> 6) & 3U) == 0U);
    /* PB5 EC_IRQ: open-drain output, no pull, released first */
    CHECK(((GPIOB->MODER >> 10) & 3U) == 1U);
    CHECK(GPIOB->OTYPER & (1U << 5));
    CHECK(((GPIOB->PUPDR >> 10) & 3U) == 0U);
    /* PB6/PB7: AF6 open-drain, no internal pulls */
    for (unsigned pin = 6; pin <= 7; ++pin) {
        CHECK(((GPIOB->MODER >> (2 * pin)) & 3U) == 2U);
        CHECK(GPIOB->OTYPER & (1U << pin));
        CHECK(((GPIOB->PUPDR >> (2 * pin)) & 3U) == 0U);
        CHECK(((GPIOB->AFR[0] >> (4 * pin)) & 0xFU) == 6U);
    }
    /* I2C1 */
    CHECK((mock_rcc.CCIPR & RCC_CCIPR_I2C1SEL) == 0U);
    CHECK(mock_rcc.APBENR1 & RCC_APBENR1_I2C1EN);
    CHECK(mock_i2c.OAR1 == (I2C_OAR1_OA1EN | (0x3CU << 1)));
    const uint32_t a = (mock_i2c.OAR1 >> 1) & 0x7FU;
    CHECK(a != 0x2C && a != 0x5D && a != 0x33 && !(a >= 0x40 && a <= 0x4F));
    CHECK(mock_i2c.OAR2 == 0U && mock_i2c.TIMINGR == 0x10320309U);
    CHECK(mock_i2c.CR1 & I2C_CR1_PE);
    CHECK(!(mock_i2c.CR1 & (I2C_CR1_NOSTRETCH | I2C_CR1_SBC | I2C_CR1_GCEN | I2C_CR1_ANFOFF)));
    const uint32_t ie = I2C_CR1_ADDRIE | I2C_CR1_RXIE | I2C_CR1_TXIE | I2C_CR1_STOPIE | I2C_CR1_NACKIE | I2C_CR1_ERRIE;
    CHECK((mock_i2c.CR1 & ie) == ie);
    CHECK(mock_i2c.TIMEOUTR == (195U | I2C_TIMEOUTR_TIMOUTEN));
    CHECK(mock_nvic.ISER[0] == (1U << 23));
    CHECK(mock_iwdg.KR == 0xAAAAU && mock_iwdg.RLR == 500U && mock_iwdg.PR == 3U);
    CHECK(mock_dbg.APBFZ1 & DBG_APB_FZ1_DBG_IWDG_STOP);
}

static void test_keymap_all(void)
{
    for (unsigned i = 0; i < KEY_COUNT; ++i) {
        reset_all();
        uint32_t raw[COLUMN_COUNT] = {0}, pad = 0;
        key_raw(i, raw, &pad);
        scan(raw, pad, DEBOUNCE_SCANS);
        uint8_t s[REG_SIZE];
        snap(s);
        CHECK(bm_count(s) == 1 && bm_bit(s, i));
        CHECK(s[REG_SEQ] == 1);
        CHECK(((s[REG_FLAGS] & FLAG_FN) != 0) == (i == FN_KEY_INDEX));
        CHECK(((s[REG_FLAGS] & FLAG_PAD) != 0) == (i == PAD_KEY_INDEX));
        CHECK(!(s[REG_FLAGS] & FLAG_GHOST));
        memset(raw, 0, sizeof(raw));
        scan(raw, 0, DEBOUNCE_SCANS);
        snap(s);
        CHECK(bm_count(s) == 0 && s[REG_SEQ] == 2 && s[REG_FLAGS] == 0);
    }
    /* bits 105..111 never set, even with every key + pad down */
    reset_all();
    uint32_t raw[COLUMN_COUNT];
    for (unsigned c = 0; c < COLUMN_COUNT; ++c) raw[c] = 0xFFU;
    scan(raw, 1, DEBOUNCE_SCANS);
    uint8_t s[REG_SIZE];
    snap(s);
    CHECK(bm_count(s) == 105 && (s[REG_BITMAP + 13] & 0xFE) == 0);
    CHECK(s[REG_FLAGS] == (FLAG_FN | FLAG_GHOST | FLAG_PAD));
}

static void test_debounce(void)
{
    uint8_t s[REG_SIZE];
    uint32_t on[COLUMN_COUNT] = {0}, off[COLUMN_COUNT] = {0}, pad = 0;
    key_raw(0, on, &pad); /* Esc */
    reset_all();
    scan(on, 0, DEBOUNCE_SCANS - 1);
    snap(s); CHECK(!bm_bit(s, 0) && s[REG_SEQ] == 0);
    scan(on, 0, 1);
    snap(s); CHECK(bm_bit(s, 0) && s[REG_SEQ] == 1);
    /* bounce on release: 0,0,1,0,0,0,0 -> release only after 5 consecutive */
    scan(off, 0, 2); scan(on, 0, 1); scan(off, 0, 4);
    snap(s); CHECK(bm_bit(s, 0) && s[REG_SEQ] == 1);
    scan(off, 0, 1);
    snap(s); CHECK(!bm_bit(s, 0) && s[REG_SEQ] == 2);
    /* chatter every scan never registers */
    for (int i = 0; i < 200; ++i) scan((i & 1) ? off : on, 0, 1); /* ends with off */
    snap(s); CHECK(!bm_bit(s, 0) && s[REG_SEQ] == 2);
    /* 4 on / 1 off repeated never registers */
    for (int i = 0; i < 50; ++i) { scan(on, 0, 4); scan(off, 0, 1); }
    snap(s); CHECK(!bm_bit(s, 0) && s[REG_SEQ] == 2);
    /* scan counter is free running, one per scan */
    reset_all();
    scan(off, 0, 300);
    snap(s); CHECK((s[REG_SCAN_LO] | (s[REG_SCAN_HI] << 8)) == 300);
    scan(off, 0, 65536 - 300 + 7);
    snap(s); CHECK((s[REG_SCAN_LO] | (s[REG_SCAN_HI] << 8)) == 7);
}

static void test_snapshot_consistency(void)
{
    reset_all();
    uint32_t on[COLUMN_COUNT] = {0}, pad = 0, zero[COLUMN_COUNT] = {0};
    key_raw(28, on, &pad); /* Q */
    scan(on, 0, DEBOUNCE_SCANS);
    /* start a read, take 6 bytes, then the main loop keeps scanning and
     * changes the state before the host finishes the burst */
    sim_addr(0); sim_write(0); sim_addr(1);
    uint8_t s[REG_SIZE];
    for (int i = 0; i < 6; ++i) s[i] = sim_read(1);
    scan(zero, 0, DEBOUNCE_SCANS + 3);  /* Q released, seq -> 2, scan +8 */
    for (int i = 6; i < REG_SIZE; ++i) s[i] = sim_read(i != REG_SIZE - 1);
    sim_stop();
    uint8_t x = 0;
    for (int i = 0; i < REG_CHECKSUM; ++i) x ^= s[i];
    CHECK(x == s[REG_CHECKSUM]);
    CHECK(s[REG_SEQ] == 1 && bm_bit(s, 28) && bm_count(s) == 1);
    CHECK((s[REG_SCAN_LO] | (s[REG_SCAN_HI] << 8)) == DEBOUNCE_SCANS);
    /* the next transaction sees the new state */
    snap(s);
    CHECK(s[REG_SEQ] == 2 && bm_count(s) == 0);
    CHECK((s[REG_SCAN_LO] | (s[REG_SCAN_HI] << 8)) == 2 * DEBOUNCE_SCANS + 3);
    /* double buffer: main never writes the buffer the ISR may latch */
    const uint8_t pub = snap_pub;
    uint8_t copy[REG_SIZE];
    for (int i = 0; i < REG_SIZE; ++i) copy[i] = snap_buf[pub][i];
    process_scan(zero, 0);
    CHECK(snap_pub != pub);
    for (int i = 0; i < REG_SIZE; ++i) CHECK(snap_buf[pub][i] == copy[i]);
}

static void test_pointer(void)
{
    reset_all();
    uint32_t on[COLUMN_COUNT] = {0}, pad = 0;
    key_raw(70, on, &pad); /* Space */
    scan(on, 0, DEBOUNCE_SCANS);
    uint8_t full[REG_SIZE], b[64];
    snap(full);
    /* repeated start */
    i2c_read(REG_BITMAP, 0, b, BITMAP_BYTES);
    CHECK(!memcmp(b, full + REG_BITMAP, BITMAP_BYTES));
    /* separate transactions: pointer kept across STOP of the write */
    i2c_read(REG_SEQ, 1, b, 2);
    CHECK(b[0] == full[REG_SEQ] && b[1] == full[REG_FLAGS]);
    /* plain read after a completed read starts at 0x00 */
    i2c_read(-1, 0, b, 4);
    CHECK(!memcmp(b, full, 4));
    i2c_read(-1, 0, b, 1);
    CHECK(b[0] == 0x4B);
    /* wrap: 30 bytes from 0x10 -> 0x10..0x17, 0x00..0x15 */
    i2c_read(0x10, 0, b, 30);
    for (int i = 0; i < 30; ++i) CHECK(b[i] == full[(0x10 + i) % REG_SIZE]);
    /* two full laps */
    i2c_read(0, 0, b, 2 * REG_SIZE);
    for (int i = 0; i < 2 * REG_SIZE; ++i) CHECK(b[i] == full[i % REG_SIZE]);
    /* out-of-range pointer -> 0 */
    i2c_read(0x18, 0, b, 3);
    CHECK(!memcmp(b, full, 3));
    i2c_read(0xFF, 1, b, 3);
    CHECK(!memcmp(b, full, 3));
    /* extra written bytes are ignored, first byte is the pointer */
    sim_addr(0); sim_write(REG_SCAN_LO); sim_write(0x55); sim_write(0xAA); sim_stop();
    i2c_read(-1, 0, b, 1);
    CHECK(b[0] == snap_buf[snap_pub][REG_SCAN_LO]);
    /* zero-length write (i2cdetect quick write) leaves pointer alone */
    sim_addr(0); sim_write(REG_FLAGS); sim_stop();
    sim_addr(0); sim_stop();
    i2c_read(-1, 0, b, 1);
    CHECK(b[0] == full[REG_FLAGS]);
    /* RXNE (pointer byte) still pending when the repeated-start ADDR arrives */
    sim_addr(0);
    mock_i2c.RXDR = REG_SEQ;
    hw_isr |= I2C_ISR_RXNE | I2C_ISR_ADDR | I2C_ISR_DIR;
    run_isr();
    CHECK(!(hw_isr & (I2C_ISR_ADDR | I2C_ISR_RXNE)));
    hw_isr |= I2C_ISR_TXIS; service();
    b[0] = sim_read(0); sim_stop();
    CHECK(b[0] == full[REG_SEQ]);
    /* spurious TXIS while idle is answered (no clock stretch hang) */
    hw_isr |= I2C_ISR_TXE | I2C_ISR_TXIS; txdr_full = 0;
    service();
    CHECK(txdr_full && txdr_val == 0xFF);
    hw_isr |= I2C_ISR_STOPF; service(); txdr_full = 0;
}

static void test_ghost(void)
{
    uint8_t s[REG_SIZE];
    uint32_t raw[COLUMN_COUNT];
    reset_all();
    memset(raw, 0, sizeof(raw));
    raw[3] = 1U << 1; raw[9] = 1U << 1;            /* same row */
    scan(raw, 0, 10); snap(s); CHECK(!(s[REG_FLAGS] & FLAG_GHOST));
    memset(raw, 0, sizeof(raw));
    raw[3] = (1U << 1) | (1U << 3);                 /* same column */
    scan(raw, 0, 10); snap(s); CHECK(!(s[REG_FLAGS] & FLAG_GHOST));
    memset(raw, 0, sizeof(raw));
    raw[3] = 1U << 1; raw[9] = 1U << 3;             /* diagonal pair */
    scan(raw, 0, 10); snap(s); CHECK(!(s[REG_FLAGS] & FLAG_GHOST));
    const uint8_t seq0 = s[REG_SEQ];
    memset(raw, 0, sizeof(raw));
    raw[3] = (1U << 1) | (1U << 3); raw[9] = 1U << 1; /* 3 corners */
    scan(raw, 0, DEBOUNCE_SCANS - 1); snap(s); CHECK(!(s[REG_FLAGS] & FLAG_GHOST));
    scan(raw, 0, 1); snap(s); CHECK(s[REG_FLAGS] & FLAG_GHOST);
    CHECK(s[REG_SEQ] != seq0);
    /* raw keys still reported (no suppression) */
    CHECK(bm_count(s) >= 2);
    memset(raw, 0, sizeof(raw));
    raw[0] = 0x81U; raw[17] = 0x81U;                /* 4 corners, edge columns/rows */
    scan(raw, 0, DEBOUNCE_SCANS); snap(s); CHECK(s[REG_FLAGS] & FLAG_GHOST);
    memset(raw, 0, sizeof(raw));
    raw[16] = 1U << 7; raw[17] = 1U << 7; raw[17] |= 1U << 0; /* corners c16r7,c17r7,c17r0 */
    scan(raw, 0, DEBOUNCE_SCANS); snap(s); CHECK(s[REG_FLAGS] & FLAG_GHOST);
    memset(raw, 0, sizeof(raw));
    scan(raw, 0, DEBOUNCE_SCANS); snap(s); CHECK(!(s[REG_FLAGS] & FLAG_GHOST));
    /* exhaustive vs brute-force definition on random sparse matrices */
    srand(1234);
    for (int t = 0; t < 20000; ++t) {
        memset(raw, 0, sizeof(raw));
        const int k = 1 + rand() % 5;
        for (int j = 0; j < k; ++j) raw[rand() % COLUMN_COUNT] |= 1U << (rand() % ROW_COUNT);
        int want = 0;
        for (unsigned c1 = 0; c1 < COLUMN_COUNT; ++c1)
            for (unsigned c2 = c1 + 1; c2 < COLUMN_COUNT; ++c2)
                for (unsigned r1 = 0; r1 < ROW_COUNT; ++r1)
                    for (unsigned r2 = r1 + 1; r2 < ROW_COUNT; ++r2) {
                        int n = ((raw[c1] >> r1) & 1) + ((raw[c1] >> r2) & 1) +
                                ((raw[c2] >> r1) & 1) + ((raw[c2] >> r2) & 1);
                        if (n >= 3) want = 1;
                    }
        CHECK(ghost_detect(raw) == (uint32_t)want);
    }
}

static void test_irq(void)
{
    uint8_t b[REG_SIZE];
    uint32_t on[COLUMN_COUNT] = {0}, off[COLUMN_COUNT] = {0}, pad = 0;
    key_raw(42, on, &pad); /* A */
    reset_all();
    scan(off, 0, 20);
    CHECK(!irq_low());
    scan(on, 0, DEBOUNCE_SCANS);
    CHECK(irq_low());
    i2c_read(0, 0, b, 3);          /* magic+version only: no ack */
    scan(on, 0, 1); CHECK(irq_low());
    i2c_read(REG_BITMAP, 0, b, 14); /* bitmap without SEQ: no ack */
    scan(on, 0, 1); CHECK(irq_low());
    i2c_read(REG_SEQ, 0, b, 1);     /* SEQ read -> released immediately */
    CHECK(!irq_low());
    scan(on, 0, 3); CHECK(!irq_low());
    /* NACK accounting: host reads 3 bytes, ISR preloaded byte 3 (SEQ) but it
     * was never clocked out -> must NOT count as acknowledged */
    scan(off, 0, DEBOUNCE_SCANS); CHECK(irq_low());
    i2c_read(0, 0, b, 3); scan(off, 0, 1); CHECK(irq_low());
    /* wrap-around read covering SEQ acks */
    i2c_read(0x10, 0, b, 12); CHECK(!irq_low());
    /* host read an OLD seq (changed during the burst) -> stays asserted */
    scan(on, 0, DEBOUNCE_SCANS); CHECK(irq_low());
    sim_addr(0); sim_write(0); sim_addr(1);
    for (int i = 0; i < 4; ++i) b[i] = sim_read(1);
    scan(off, 0, DEBOUNCE_SCANS);   /* seq changes while latched */
    for (int i = 4; i < REG_SIZE; ++i) b[i] = sim_read(i != REG_SIZE - 1);
    sim_stop();
    scan(off, 0, 1); CHECK(irq_low());
    snap(b); CHECK(!irq_low());
    scan(off, 0, 1); CHECK(!irq_low());
}

static void test_errors(void)
{
    uint8_t b[REG_SIZE], full[REG_SIZE];
    const uint32_t errs[4] = {I2C_ISR_BERR, I2C_ISR_ARLO, I2C_ISR_OVR, I2C_ISR_TIMEOUT};
    uint32_t on[COLUMN_COUNT] = {0}, pad = 0;
    key_raw(5, on, &pad);
    for (int e = 0; e < 4; ++e) {
        reset_all();
        scan(on, 0, DEBOUNCE_SCANS);
        CHECK(irq_low());
        snap(full);
        scan(on, 0, 1);
        CHECK(!irq_low());
        uint32_t o2[COLUMN_COUNT] = {0};
        scan(o2, 0, DEBOUNCE_SCANS); CHECK(irq_low());
        sim_addr(0); sim_write(REG_SEQ); sim_addr(1);
        (void)sim_read(1);                 /* SEQ byte on the wire */
        hw_isr |= errs[e]; service();      /* bus error mid-burst */
        const uint32_t cnt[4] = {i2c_debug.berr, i2c_debug.arlo, i2c_debug.ovr, i2c_debug.timeout};
        for (int k = 0; k < 4; ++k) CHECK(cnt[k] == (k == e ? 1U : 0U));
        CHECK(!(hw_isr & CLEARABLE));
        CHECK(!i2c_active && xfer_dir == 0 && reg_ptr == 0);
        scan(o2, 0, 1); CHECK(irq_low()); /* aborted read never acks */
        txdr_full = 0; hw_isr = I2C_ISR_TXE;
        i2c_read(-1, 0, b, 2);             /* next plain read starts at 0 */
        CHECK(b[0] == 0x4B && b[1] == 0x42);
    }
    /* software watchdog: addressed but no ISR progress for > 50 ms */
    reset_all();
    mock_systick.VAL = TICK_MASK;            /* ticks() = 0 */
    sim_addr(1);                              /* stalls here, no STOP */
    CHECK(i2c_active);
    i2c_watchdog(); CHECK(i2c_active);        /* not yet */
    mock_systick.VAL = TICK_MASK - I2C_SW_TIMEOUT_TICKS; /* exactly 50 ms */
    i2c_watchdog(); CHECK(i2c_active);
    mock_systick.VAL = TICK_MASK - I2C_SW_TIMEOUT_TICKS - 1U;
    const uint32_t rec = i2c_debug.sw_recover;
    i2c_watchdog();
    CHECK(!i2c_active && i2c_debug.sw_recover == rec + 1);
    CHECK(mock_i2c.CR1 & I2C_CR1_PE);
    CHECK(mock_irq_enabled);
    mock_systick.VAL = 0;
}

/* Random bus traffic against a reference model of the register map. */
static void test_fuzz(void)
{
    srand(42);
    reset_all();
    uint32_t raw[COLUMN_COUNT] = {0};
    int ptr = 0;
    for (int t = 0; t < 20000; ++t) {
        const int op = rand() % 6;
        if (op == 0) {
            memset(raw, 0, sizeof(raw));
            if (rand() % 2) { uint32_t pad = 0; key_raw((unsigned)(rand() % KEY_COUNT), raw, &pad); }
            scan(raw, 0, rand() % 8);
        } else if (op == 1) { /* pointer write, STOP */
            const int p = rand() % 40;
            sim_addr(0); sim_write((uint8_t)p); sim_stop();
            ptr = p < REG_SIZE ? p : 0;
        } else { /* read (optionally with pointer + Sr) */
            if (op == 2) { const int p = rand() % 40; sim_addr(0); sim_write((uint8_t)p); ptr = p < REG_SIZE ? p : 0; }
            uint8_t want[REG_SIZE];
            for (int i = 0; i < REG_SIZE; ++i) want[i] = snap_buf[snap_pub][i];
            const int n = 1 + rand() % 50;
            sim_addr(1);
            for (int i = 0; i < n; ++i) {
                const uint8_t v = sim_read(i != n - 1);
                CHECK(v == want[(ptr + i) % REG_SIZE]);
                if (rand() % 7 == 0) scan(raw, 0, 1); /* main runs mid-burst */
            }
            sim_stop();
            ptr = 0;
        }
    }
}

static void dump_matrix(void)
{
    /* For tests/test_crosscheck.py: every raw position -> I2C snapshot. */
    uint8_t s[REG_SIZE];
    for (unsigned c = 0; c <= COLUMN_COUNT; ++c) {
        for (unsigned r = 0; r < ROW_COUNT; ++r) {
            if (c == COLUMN_COUNT && r) break;
            reset_all();
            uint32_t raw[COLUMN_COUNT] = {0};
            uint32_t pad = 0;
            if (c == COLUMN_COUNT) pad = 1; else raw[c] = 1U << r;
            scan(raw, pad, DEBOUNCE_SCANS);
            snap(s);
            if (c == COLUMN_COUNT) printf("PAD");
            else printf("M %u %u", c, r);
            printf(" ");
            for (int i = 0; i < REG_SIZE; ++i) printf("%02x", s[i]);
            printf("\n");
        }
    }
}

int main(int argc, char **argv)
{
    test_gpio_i2c_init();
    if (argc > 1 && !strcmp(argv[1], "--dump")) { dump_matrix(); return 0; }
    test_keymap_all();
    test_debounce();
    test_snapshot_consistency();
    test_pointer();
    test_ghost();
    test_irq();
    test_errors();
    test_fuzz();
    puts("PASS: init/GPIO preservation, 105 keys->bitmap, debounce, snapshot consistency, "
         "pointer/wrap/plain read, ghost flag, IRQ ack, error recovery, watchdog, 20k-op fuzz");
    return 0;
}
