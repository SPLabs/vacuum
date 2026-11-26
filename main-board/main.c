/*
 * Main board firmware - STM32F030K6T6 (LQFP32), bare-metal CMSIS
 *
 * Functions:
 *  - power latch: pin 26 high as the very first instruction, Hi-Z to power off
 *  - 3-position switch + charger detection on one ADC input (PA0)
 *  - suction motor PWM (pin 13, 10 kHz): 60 % / 100 % by switch position,
 *    ramp up 1 % every 20 ms, ramp down immediate
 *  - charging mode: charger enable (pin 12), red LED blinking, steady below
 *    50 mA of charge current, motor locked at 0 % until reboot
 *  - battery voltage, 5-LED charge ESTIMATE, NTC temperature ESTIMATE with
 *    motor derating (100 % at <= 40 C down to 10 % at >= 50 C)
 *  - brush board: power switch (pin 28) and single-wire serial link
 *    (pins 19/20), brush motor follows the suction motor duty
 *  - SEGGER RTT terminal (status screen + commands), I2C bus scan and
 *    read-only EEPROM dump
 *
 * Fixed screen: every 500 ms (and after every command) the cursor goes back
 * to the top left (VT100/ANSI sequences) and the screen is redrawn.
 *
 * Startup:
 *   0) power enable (pin 26) high as the very first thing, then outputs
 *      12/13/14 low
 *   1) 100 ms wait
 *   2) read the switch and decide
 *   2a) switch at zero: LED1 red 400 ms on / 400 ms off
 *   3) when the switch GOES from 1 or 2 to zero: all outputs low,
 *      enable (pin 26) Hi-Z, then idle
 *   Charger connected (PA0 ~21 mV), at startup or later: "charging" mode
 *   (pin 12 high, red blinking, switch ignored); when the charger is
 *   removed: shutdown as in step 3
 *   Always, while on: battery percentage (5S ESTIMATE) on LEDs
 *   22 (blue, first) 21 15 14 18 (100 %); a manual command on one of
 *   these LEDs or an 'all' suspends it until reboot.
 *
 * Pins:
 *   PB3  (pin 26)      output high: power enable
 *   PA9/PA10 (19/20): serial link to the brush, USART1, not inverted;
 *                      Hi-Z until the link starts with the brush power.
 *   PF0 (2): Hi-Z (input, no pull)
 *   ADC inputs, analog mode: pins 6..10 (PA0..PA4)
 *   PA5 (pin 11): unused
 *   Outputs, all ACTIVE HIGH:
 *     15 PB1  LED3                              } Z at startup
 *     12 PA6  charger enable                    } outputs, LOW at startup
 *     13 PA7  motor PWM                         }
 *     14 PB0  LED4                              }
 *     18 PA8  LED5                              } Z at startup
 *     21 PA11 LED2                              }
 *     22 PA12 LED1 blue                         }
 *     25 PA15 LED1 red                          }
 *     27 PB4  NTC enable: low -> pin 8 at 3.3 V;           } Z at startup
 *             high or Z -> NTC is read                     }
 *     28 PB5  brush power: switch, on 3 s after startup    }
 *     state "z" = digital input (high impedance)
 *   Unused, no ADC: 3 PF1 -> digital input without pull.
 *   I2C: 29 PB6 SCL, 30 PB7 SDA, EEPROM 0x50. Touched only by the
 *     scan/dump commands, then back to input.
 *   Not touched: PA13/PA14 (SWD).
 *
 * I2C scan ("scan" command), bit-bang on pin 29 PB6 = SCL, pin 30 PB7 = SDA.
 *   Open-drain only, no internal pull: the high level comes from the
 *   external pull-ups. First checks that both lines are high.
 *   Every address 0x08..0x77 is probed with a READ (address+R, one byte
 *   read with NACK, STOP): no writes, so the contents of an EEPROM are
 *   never touched. After the scan both pins go back to input.
 *
 * EEPROM 0x50 dump ("dump" command): see ee_dump(), read only.
 *
 * Commands (terminated by Enter): see the bottom of the screen.
 *
 * Calibration:
 *   VREFINT_CAL @0x1FFFF7BA at 3300 mV ... stm32f0xx_ll_adc.h
 *   Vbat = 0.011025 x mV - 0.016 V ...... linear fit on 4 measured points
 */

#include "stm32f0xx.h"
#include <stdint.h>

#define VREFINT_CAL_ADDR ((const uint16_t *)0x1FFFF7BAu)
#define VREFINT_CAL_MV   3300u
#define ADC_CH_VREFINT   17u
#define N_AVG            16u
#define REFRESH_MS       500u
#define LINE_MAX         32

#define ESC_CLS    "\x1b[2J"
#define ESC_HOME   "\x1b[H"
#define ESC_CLRDN  "\x1b[J"
#define EOL        "\x1b[K\r\n"

/* -------------------------------------------------------------- tables */

typedef struct {
    uint8_t     ch;       /* ADC_INx */
    uint8_t     pin;      /* LQFP32 pin */
    const char *port;
    const char *func;
} adc_ch_t;

static const adc_ch_t k_adc[] = {
    {0,  6, "PA0", "switch"},
    {1,  7, "PA1", "charge current"},
    {2,  8, "PA2", "battery NTC"},
    {3,  9, "PA3", "battery voltage"},
    {4, 10, "PA4", "motor current: not available"},
};
#define N_ADC ((int)(sizeof(k_adc) / sizeof(k_adc[0])))

typedef enum { ST_Z = 0, ST_ON, ST_OFF } io_state_t;

typedef struct {
    uint8_t       pin;
    GPIO_TypeDef *port;
    uint8_t       bit;
    uint8_t       off_at_boot;   /* 1: output LOW at startup, 0: Z */
    const char   *name;
    const char   *func;
} io_t;

static const io_t k_io[] = {
    {12, GPIOA,  6, 1, "PA6 ", "charger enable"},
    {13, GPIOA,  7, 1, "PA7 ", "motor PWM"},
    {14, GPIOB,  0, 1, "PB0 ", "LED4"},
    {15, GPIOB,  1, 0, "PB1 ", "LED3"},
    {18, GPIOA,  8, 0, "PA8 ", "LED5"},
    {21, GPIOA, 11, 0, "PA11", "LED2"},
    {22, GPIOA, 12, 0, "PA12", "LED1 blue"},
    {25, GPIOA, 15, 0, "PA15", "LED1 red"},
    {27, GPIOB,  4, 0, "PB4 ", "NTC enable"},
    {28, GPIOB,  5, 0, "PB5 ", "brush power"},
};
#define N_IO ((int)(sizeof(k_io) / sizeof(k_io[0])))

typedef struct {
    uint8_t       pin;
    GPIO_TypeDef *port;
    uint8_t       bit;
    const char   *name;
} in_t;

static const in_t k_in[] = {
    { 3, GPIOF, 1, "PF1"},
};
#define N_IN ((int)(sizeof(k_in) / sizeof(k_in[0])))

/* --------------------------------------------------------------- state */

#define STARTUP_WAIT_MS  100u      /* step 1 of the startup sequence */
#define BLINK_MS         400u      /* red blink: 400 ms on, 400 ms off */
#define RED_BIT          15u       /* PA15 = pin 25 = LED1 red */

static volatile uint32_t g_ms;
static volatile uint8_t  g_blink;  /* 1: SysTick blinks the red LED */
static int               g_batt_leds;  /* 1: the 5 LEDs show the battery */
static uint32_t          s_blink_cnt;

static uint16_t g_vcal;
static int      g_vcal_ok;
static uint32_t g_vdda_mv;
static uint32_t g_adc_val[N_ADC];  /* mV, or raw if VREFINT_CAL is invalid */

static char     g_line[LINE_MAX + 1];
static int      g_len;
static char     g_msg[72];
static uint32_t g_msg_len;

void SysTick_Handler(void)
{
    g_ms++;
    if (g_blink) {
        if (++s_blink_cnt >= BLINK_MS) {
            s_blink_cnt = 0;
            if (GPIOA->ODR & (1u << RED_BIT)) {
                GPIOA->BSRR = 1u << (RED_BIT + 16u);
            } else {
                GPIOA->BSRR = 1u << RED_BIT;
            }
        }
    } else {
        s_blink_cnt = 0;
    }
}

static void watchdog_kick(void)
{
    if ((FLASH->OBR & FLASH_OBR_IWDG_SW) == 0u) {
        IWDG->KR = 0xAAAAu;
    }
}

/* ------------------------------------------------------- RTT terminal
 *
 * The serial pins (19/20) are used by the brush link, so the terminal runs
 * over SEGGER RTT, i.e. over the J-Link SWD cable. Minimal implementation written here (NOT the SEGGER library):
 * only the "control block" in RAM that the J-Link finds through the
 * string "SEGGER RTT", with 1 up buffer (MCU -> PC) and 1 down (PC -> MCU).
 * Up buffer full: wait for the J-Link to drain it; if it is not drained
 * within RTT_WAIT_MS (no PC connected) the rest of this loop's output is
 * dropped, so the firmware does not hang without a J-Link.
 */

#define RTT_UP_SIZE    512u
#define RTT_DOWN_SIZE  16u
#define RTT_WAIT_MS    50u

typedef struct {
    const char        *name;
    char              *buf;
    uint32_t           size;
    volatile uint32_t  wr;
    volatile uint32_t  rd;
    uint32_t           flags;
} rtt_buf_t;

typedef struct {
    volatile char id[16];
    int32_t       max_up;
    int32_t       max_down;
    rtt_buf_t     up[1];
    rtt_buf_t     down[1];
} rtt_cb_t;

static rtt_cb_t g_rtt;
static char     g_rtt_up[RTT_UP_SIZE];
static char     g_rtt_down[RTT_DOWN_SIZE];
static int      g_rtt_drop;           /* 1: no J-Link in this loop */

static void rtt_init(void)
{
    static const char id[] = "SEGGER RTT";

    g_rtt.max_up   = 1;
    g_rtt.max_down = 1;
    g_rtt.up[0].name    = "Terminal";
    g_rtt.up[0].buf     = g_rtt_up;
    g_rtt.up[0].size    = RTT_UP_SIZE;
    g_rtt.down[0].name  = "Terminal";
    g_rtt.down[0].buf   = g_rtt_down;
    g_rtt.down[0].size  = RTT_DOWN_SIZE;
    /* identification string last, first character at the very end */
    for (uint32_t i = 1; i < sizeof(id); i++) {
        g_rtt.id[i] = id[i];
    }
    __DMB();
    g_rtt.id[0] = id[0];
    __DMB();
}

static void term_putc(char c)
{
    rtt_buf_t *u = &g_rtt.up[0];
    const uint32_t wr   = u->wr;
    const uint32_t next = (wr + 1u < u->size) ? wr + 1u : 0u;

    /* defensive: the read index written by the J-Link was seen out of range
     * twice during bench tests (cause not known) and the screen stopped.
     * Out of range -> realign to wr. */
    if (u->rd >= u->size) {
        u->rd = wr;
    }

    if (next == u->rd) {                               /* buffer full */
        if (g_rtt_drop) {
            return;
        }
        const uint32_t t0 = g_ms;
        while (next == u->rd) {
            watchdog_kick();
            if ((g_ms - t0) >= RTT_WAIT_MS) {
                g_rtt_drop = 1;
                return;
            }
        }
    }
    u->buf[wr] = c;
    __DMB();
    u->wr = next;
}

static int rx_get(char *c)
{
    rtt_buf_t *d = &g_rtt.down[0];
    const uint32_t rd = d->rd;
    if (rd == d->wr) {
        return 0;
    }
    __DMB();
    *c = d->buf[rd];
    __DMB();
    d->rd = (rd + 1u < d->size) ? rd + 1u : 0u;
    return 1;
}

static void rx_flush(void)
{
    g_rtt.down[0].rd = g_rtt.down[0].wr;
}

/* ---------------------------------------------------------------- GPIO */

static void power_enable_hold(void)
{
    RCC->AHBENR |= RCC_AHBENR_GPIOBEN;
    GPIOB->BSRR = (1u << 3);
    GPIOB->OTYPER &= ~(1u << 3);
    GPIOB->MODER = (GPIOB->MODER & ~(3u << (3 * 2))) | (1u << (3 * 2));
}

static void io_set(const io_t *io, io_state_t st)
{
    const uint32_t b  = io->bit;
    const uint32_t mm = 3u << (b * 2u);

    if (st == ST_Z) {
        io->port->MODER &= ~mm;                        /* input */
        return;
    }
    /* level first, then enable the output: no glitch */
    if (st == ST_ON) {
        io->port->BSRR = 1u << b;                      /* high = on */
    } else {
        io->port->BSRR = 1u << (b + 16u);              /* low  = off */
    }
    io->port->OTYPER &= ~(1u << b);                    /* push-pull */
    io->port->MODER = (io->port->MODER & ~mm) | (1u << (b * 2u));
}

static io_state_t io_get(const io_t *io)
{
    const uint32_t mode = (io->port->MODER >> (io->bit * 2u)) & 3u;
    if (mode != 1u) {
        return ST_Z;
    }
    return (io->port->ODR & (1u << io->bit)) ? ST_ON : ST_OFF;
}

static uint32_t pin_level(GPIO_TypeDef *port, uint32_t bit)
{
    return (port->IDR >> bit) & 1u;
}

static void pins_init(void)
{
    RCC->AHBENR |= RCC_AHBENR_GPIOAEN | RCC_AHBENR_GPIOBEN | RCC_AHBENR_GPIOFEN;

    /* motor, LED4, charger enable: outputs LOW right away */
    for (int i = 0; i < N_IO; i++) {
        if (k_io[i].off_at_boot) {
            io_set(&k_io[i], ST_OFF);
        }
    }

    /* ADC pins in analog mode: PA0..PA4 (bits 0..9) */
    GPIOA->MODER |= 0x000003FFu;

    /* serial line to the brush: Hi-Z (input, no pull) until the link
     * starts; pin 19 PA9, pin 20 PA10, pin 2 PF0 */
    GPIOA->MODER &= ~((3u << (9u * 2u)) | (3u << (10u * 2u)));
    GPIOA->PUPDR &= ~((3u << (9u * 2u)) | (3u << (10u * 2u)));
    GPIOF->MODER &= ~(3u << (0u * 2u));
    GPIOF->PUPDR &= ~(3u << (0u * 2u));

    /* unused: digital input, no pull */
    for (int i = 0; i < N_IN; i++) {
        const uint32_t mm = 3u << (k_in[i].bit * 2u);
        k_in[i].port->MODER &= ~mm;
        k_in[i].port->PUPDR &= ~mm;
    }
}

/* ------------------------------------------------- I2C bit-bang (scan) */

#define I2C_PORT       GPIOB
#define I2C_SCL        6u            /* pin 29 */
#define I2C_SDA        7u            /* pin 30 */
#define I2C_MAX_FOUND  16

static uint8_t     g_i2c_found[I2C_MAX_FOUND];
static int         g_i2c_n = -1;     /* -1: scan never run */
static const char *g_i2c_err;

static void i2c_delay(void)
{
    for (volatile uint32_t i = 0; i < 8u; i++) {
    }
}

static void sda_rel(void) { I2C_PORT->BSRR = 1u << I2C_SDA; }
static void sda_low(void) { I2C_PORT->BSRR = 1u << (I2C_SDA + 16u); }
static void scl_low(void) { I2C_PORT->BSRR = 1u << (I2C_SCL + 16u); }
static uint32_t sda_in(void) { return (I2C_PORT->IDR >> I2C_SDA) & 1u; }
static uint32_t scl_in(void) { return (I2C_PORT->IDR >> I2C_SCL) & 1u; }

/* release SCL and wait for it to rise (clock stretching); 0 = stuck low */
static int scl_rel(void)
{
    I2C_PORT->BSRR = 1u << I2C_SCL;
    for (uint32_t t = 0; t < 2000u; t++) {
        if (scl_in()) {
            return 1;
        }
    }
    return 0;
}

static void i2c_bus_open(void)
{
    const uint32_t bits = (1u << I2C_SCL) | (1u << I2C_SDA);
    const uint32_t mm   = (3u << (I2C_SCL * 2u)) | (3u << (I2C_SDA * 2u));
    I2C_PORT->BSRR    = bits;                          /* released */
    I2C_PORT->OTYPER |= bits;                          /* open-drain */
    I2C_PORT->PUPDR  &= ~mm;                           /* no pull */
    I2C_PORT->MODER   = (I2C_PORT->MODER & ~mm)
                      | (1u << (I2C_SCL * 2u)) | (1u << (I2C_SDA * 2u));
}

static void i2c_bus_close(void)
{
    const uint32_t mm = (3u << (I2C_SCL * 2u)) | (3u << (I2C_SDA * 2u));
    I2C_PORT->MODER &= ~mm;                            /* input */
}

static void i2c_start(void)
{
    sda_rel();
    (void)scl_rel();
    i2c_delay();
    sda_low();
    i2c_delay();
    scl_low();
    i2c_delay();
}

static void i2c_stop(void)
{
    sda_low();
    i2c_delay();
    (void)scl_rel();
    i2c_delay();
    sda_rel();
    i2c_delay();
}

/* 1 = ACK, 0 = NACK, -1 = SCL stuck */
static int i2c_write_byte(uint8_t b)
{
    for (int i = 0; i < 8; i++) {
        if (b & 0x80u) {
            sda_rel();
        } else {
            sda_low();
        }
        i2c_delay();
        if (!scl_rel()) {
            return -1;
        }
        i2c_delay();
        scl_low();
        b = (uint8_t)(b << 1);
    }
    sda_rel();
    i2c_delay();
    if (!scl_rel()) {
        return -1;
    }
    i2c_delay();
    const int ack = (sda_in() == 0u);
    scl_low();
    i2c_delay();
    return ack;
}

/* reads one byte; ack = 1 -> ACK (continue), 0 -> NACK (last byte) */
static int i2c_read_byte(int ack)
{
    uint32_t v = 0;
    sda_rel();
    for (int i = 0; i < 8; i++) {
        i2c_delay();
        if (!scl_rel()) {
            return -1;
        }
        i2c_delay();
        v = (v << 1) | sda_in();
        scl_low();
    }
    if (ack) {
        sda_low();
    } else {
        sda_rel();
    }
    i2c_delay();
    if (!scl_rel()) {
        return -1;
    }
    i2c_delay();
    scl_low();
    sda_rel();
    i2c_delay();
    return (int)v;
}

static void i2c_scan(void)
{
    g_i2c_err = 0;
    g_i2c_n = 0;

    i2c_bus_open();
    i2c_delay();
    if (!scl_in() || !sda_in()) {
        g_i2c_err = "bus NOT idle: SCL or SDA low, scan aborted";
        i2c_bus_close();
        return;
    }

    for (uint32_t addr = 0x08u; addr <= 0x77u; addr++) {
        watchdog_kick();
        i2c_start();
        const int r = i2c_write_byte((uint8_t)((addr << 1) | 1u));   /* R */
        if (r < 0) {
            g_i2c_err = "SCL stuck low during the scan";
            break;
        }
        if (r == 1) {
            if (i2c_read_byte(0) < 0) {
                g_i2c_err = "SCL stuck low during the read";
                break;
            }
            if (g_i2c_n < I2C_MAX_FOUND) {
                g_i2c_found[g_i2c_n] = (uint8_t)addr;
            }
            g_i2c_n++;
        }
        i2c_stop();
    }
    i2c_stop();
    i2c_bus_close();
}

/* -------------------------------------------- EEPROM 0x50: dump (read only)
 *
 * Size and addressing of the chip are NOT known (part number not given).
 * Procedure, without writing any data:
 *  1) internal pointer to 0 with ONE address byte, then sequential read.
 *     A 24Cxx in sequential read wraps around at the end of memory: the
 *     size is the first period P (power of 2, 128..65536) for which the
 *     512 bytes after P match the first 512.
 *     The period does not depend on the start point, so it also holds if
 *     the chip uses 2 address bytes.
 *  2) P <= 256  -> 1 address byte (24C01/02 type)
 *     P >= 4096 -> 2 address bytes (24C32 type and larger)
 *     512..2048 with a single address 0x50 does not match the 24C04/08/16
 *     (they use several addresses): dump aborted.
 *  3) aligned read from 0, in 256-byte blocks, with "random read"
 *     (address + restart + read): the chip never receives a data byte
 *     followed by STOP, so no write cycle is ever started.
 */

#define EE_ADDR   0x50u
#define EE_REF_N  1024u
#define EE_WIN    512u

static uint8_t g_ee_buf[EE_REF_N];
static int     g_paused;              /* 1: screen frozen after a dump */

static void term_put_u32w(uint32_t v, int width);
static void term_putc(char c);
static void term_puts(const char *s);

static void put_hex8(uint32_t v)
{
    static const char hx[] = "0123456789ABCDEF";
    term_putc(hx[(v >> 4) & 0xFu]);
    term_putc(hx[v & 0xFu]);
}

static void put_hex16(uint32_t v)
{
    put_hex8(v >> 8);
    put_hex8(v);
}


/* START + device address; 1 on ACK */
static int ee_select(uint32_t rd)
{
    i2c_start();
    return i2c_write_byte((uint8_t)((EE_ADDR << 1) | rd)) == 1;
}

static uint32_t ee_find_size(const char **err)
{
    *err = 0;
    if (!ee_select(0) || i2c_write_byte(0x00u) != 1 || !ee_select(1)) {
        i2c_stop();
        *err = "no ACK while setting the pointer";
        return 0;
    }
    for (uint32_t i = 0; i < EE_REF_N; i++) {
        const int b = i2c_read_byte(1);
        if (b < 0) {
            i2c_stop();
            *err = "SCL stuck low";
            return 0;
        }
        g_ee_buf[i] = (uint8_t)b;
    }

    uint32_t size = 0;
    for (uint32_t p = 128u; p <= 512u && size == 0u; p <<= 1) {
        uint32_t i = 0;
        while (i < EE_WIN && g_ee_buf[i + p] == g_ee_buf[i]) {
            i++;
        }
        if (i == EE_WIN) {
            size = p;
        }
    }

    uint32_t p = 1024u;
    uint32_t pos = EE_REF_N;
    while (size == 0u && p <= 65536u) {
        const int b = i2c_read_byte(1);
        if (b < 0) {
            i2c_stop();
            *err = "SCL stuck low";
            return 0;
        }
        if (pos >= p) {
            if ((uint8_t)b != g_ee_buf[pos - p]) {
                p <<= 1;                  /* 2p > pos: comparison restarts */
            } else if (pos - p == EE_WIN - 1u) {
                size = p;
            }
        }
        pos++;
        if ((pos & 0x3FFu) == 0u) {
            watchdog_kick();
        }
    }
    (void)i2c_read_byte(0);               /* end the read with NACK */
    i2c_stop();

    if (size == 0u) {
        *err = "no repetition within 64 kB";
    }
    return size;
}

static void ee_dump(void)
{
    g_paused = 1;
    term_puts(ESC_CLS ESC_HOME);
    term_puts("I2C EEPROM 0x50 dump (pin 29 SCL, 30 SDA) - read only\r\n\r\n");

    i2c_bus_open();
    i2c_delay();
    if (!scl_in() || !sda_in()) {
        term_puts("ERR: bus NOT idle (SCL or SDA low), dump aborted\r\n");
        goto end;
    }

    term_puts("1) size search (sequential read, up to ~64 kB)...\r\n");
    const char *err;
    const uint32_t size = ee_find_size(&err);
    if (size == 0u) {
        term_puts("ERR: ");
        term_puts(err);
        term_puts("\r\n");
        goto end;
    }
    term_puts("   repetition period = size = ");
    term_put_u32w(size, 0);
    term_puts(" bytes\r\n");

    {
        uint32_t i = 1;
        while (i < EE_REF_N && g_ee_buf[i] == g_ee_buf[0]) {
            i++;
        }
        if (i == EE_REF_N) {
            term_puts("   WARNING: first 1024 bytes all equal (0x");
            put_hex8(g_ee_buf[0]);
            term_puts("): the size is NOT reliable\r\n");
        }
    }

    int abytes;
    if (size <= 256u) {
        abytes = 1;
    } else if (size >= 4096u) {
        abytes = 2;
    } else {
        term_puts("ERR: size with a single address 0x50 not consistent with"
                  " 24C04/08/16, dump aborted\r\n");
        goto end;
    }
    term_puts("   internal addressing: ");
    term_putc((char)('0' + abytes));
    term_puts(" byte(s)\r\n\r\n2) contents from 0x0000 (lines equal to the previous = *)\r\n");

    uint32_t sum = 0;
    uint8_t  prev[16];
    int      have_prev = 0;
    int      star = 0;

    for (uint32_t base = 0; base < size; base += 256u) {
        const uint32_t n = (size - base < 256u) ? size - base : 256u;
        int ok = ee_select(0);
        if (ok && abytes == 2) {
            ok = (i2c_write_byte((uint8_t)(base >> 8)) == 1);
        }
        ok = ok && (i2c_write_byte((uint8_t)base) == 1) && ee_select(1);
        for (uint32_t i = 0; ok && i < n; i++) {
            const int b = i2c_read_byte(i + 1u < n);
            if (b < 0) {
                ok = 0;
            } else {
                g_ee_buf[i] = (uint8_t)b;
            }
        }
        i2c_stop();
        if (!ok) {
            term_puts("ERR: read failed at block 0x");
            put_hex16(base);
            term_puts("\r\n");
            goto end;
        }
        watchdog_kick();

        for (uint32_t l = 0; l < n; l += 16u) {
            const uint8_t *r = &g_ee_buf[l];
            for (int k = 0; k < 16; k++) {
                sum += r[k];
            }
            int same = have_prev;
            for (int k = 0; same && k < 16; k++) {
                same = (r[k] == prev[k]);
            }
            for (int k = 0; k < 16; k++) {
                prev[k] = r[k];
            }
            have_prev = 1;
            if (same) {
                if (!star) {
                    term_puts("*\r\n");
                    star = 1;
                }
                continue;
            }
            star = 0;
            put_hex16(base + l);
            term_puts(": ");
            for (int k = 0; k < 16; k++) {
                put_hex8(r[k]);
                term_putc(k == 7 ? '-' : ' ');
            }
            term_puts(" |");
            for (int k = 0; k < 16; k++) {
                term_putc((r[k] >= 0x20u && r[k] <= 0x7Eu) ? (char)r[k] : '.');
            }
            term_puts("|\r\n");
        }
    }
    term_puts("end (");
    term_put_u32w(size, 0);
    term_puts(" bytes)\r\n");
    term_puts("sum of all bytes (32 bit) = 0x");
    put_hex16(sum >> 16);
    put_hex16(sum);
    term_puts("\r\n");

end:
    i2c_stop();
    i2c_bus_close();
    term_puts("\r\nPress a key to return to the screen.\r\n");
    rx_flush();                            /* drop keys pressed during the dump */
}


/* ------------------------------------------------- motor PWM (pin 13)
 *
 * PA7 = TIM14_CH1, AF4 (CubeMX DB, GPIO-STM32F031_gpio_v1_0_Modes.xml).
 * Timer clock = PCLK = SystemCoreClock (APB prescaler = 1 after reset),
 * PSC = 0, period = SystemCoreClock / 10 kHz (800 at 8 MHz).
 * PWM mode 1, active high (the motor driver is active high, verified):
 * CCR1 = 0 -> always low, CCR1 > ARR (100 %) -> always high.
 * The pin switches to AF only on the "pwm" command; "13 on/off/z",
 * "all ..." and the shutdown put it back to GPIO.
 */

#define PWM_FREQ_HZ  10000u
#define PWM_AF       4u              /* GPIO_AF4_TIM14 on PA7 */

static uint32_t g_pwm_period;
static uint32_t g_pwm_pct;

static void pwm_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM14EN;
    g_pwm_period = SystemCoreClock / PWM_FREQ_HZ;
    TIM14->CR1   = 0;
    TIM14->PSC   = 0;
    TIM14->ARR   = g_pwm_period - 1u;
    TIM14->CCR1  = 0;
    TIM14->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE;
    TIM14->CCER  = TIM_CCER_CC1E;                      /* active high polarity */
    TIM14->EGR   = TIM_EGR_UG;
    TIM14->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;
}

static void pwm_set(uint32_t pct)
{
    g_pwm_pct = pct;
    TIM14->CCR1 = (pct * g_pwm_period) / 100u;         /* 100 % -> > ARR */
    GPIOA->AFR[0]  = (GPIOA->AFR[0] & ~(0xFu << (7u * 4u))) | (PWM_AF << (7u * 4u));
    GPIOA->OTYPER &= ~(1u << 7);
    GPIOA->MODER   = (GPIOA->MODER & ~(3u << (7u * 2u))) | (2u << (7u * 2u));
}

/* pin 13 goes back to GPIO through io_set: here only duty to 0 */
static void pwm_stop(void)
{
    g_pwm_pct = 0;
    TIM14->CCR1 = 0;
}

static int pwm_active(void)
{
    return ((GPIOA->MODER >> (7u * 2u)) & 3u) == 2u;
}

/* ------------------------------------------------- motor from the switch
 *
 * Behaviour:
 *  - switch in position 1 -> 60 %, position 2 -> 100 %
 *  - powered on with the switch in 1 or 2: the motor starts right away, ramped
 *  - charging -> 0 %, and it stays at 0 % until reboot (also after charging)
 *  - ramp up: 0 -> 100 % in 2 s (1 % every 20 ms); ramp down immediate
 * A manual motor command (pwm, 13 ..., all ...) suspends the automatic
 * logic until reboot, as for the battery LEDs.
 */

#define MOTOR_P1_PCT     60u
#define MOTOR_P2_PCT     100u
#define MOTOR_STEP_MS    20u          /* 100 steps of 1 % = 2 s */

static uint32_t g_motor_target;       /* requested % */
static int      g_motor_locked;       /* 1: at 0 % until reboot (charging) */
static int      g_motor_manual;       /* 1: manual command, auto suspended */

/* battery temperature derating, in thousandths (1000 = none),
 * updated by temp_update() */
static uint32_t g_derate_pm = 1000u;

/* effective target = setpoint x temperature factor */
static uint32_t motor_eff_target(void)
{
    return (g_motor_target * g_derate_pm + 500u) / 1000u;
}

static void motor_target_set(uint32_t pct)
{
    if (g_motor_locked || g_motor_manual) {
        return;
    }
    g_motor_target = pct;
    const uint32_t eff = motor_eff_target();
    if (eff < g_pwm_pct) {
        pwm_set(eff);                 /* immediate ramp down */
    }
}

/* called every MOTOR_STEP_MS: up 1 % toward the effective target,
 * down immediately */
static void motor_ramp_step(void)
{
    if (g_motor_locked || g_motor_manual) {
        return;
    }
    const uint32_t eff = motor_eff_target();
    if (g_pwm_pct < eff) {
        pwm_set(g_pwm_pct + 1u);
    } else if (g_pwm_pct > eff) {
        pwm_set(eff);
    }
}

static void motor_lock(void)
{
    g_motor_target = 0;
    g_motor_locked = 1;
    pwm_set(0);
}

static void motor_manual(void)
{
    g_motor_target = 0;
    g_motor_manual = 1;
}

/* --------------------------------------- brush power switch (pin 28)
 *
 * Pin 28 (PB5, active high) switches the brush supply from the battery.
 * Used as an on/off switch: on = brush at ~Vbat. PWM regulation of this
 * stage was tried (20..100 kHz) and gave no proportional range, so it was
 * dropped.
 * On BRUSH_POWER_DELAY_MS after startup (pin Hi-Z until then: with the pin
 * driven at startup the board did not power on from the switch, cause not
 * known), off while charging.
 * Manual command on 28 or "all": logic suspended until reboot.
 */

#define BRUSH_POWER_DELAY_MS 3000u      /* delayed brush power-on */

static int g_bpwr_on;                 /* 1: brush power on (automatic) */
static int g_bpwr_manual;             /* 1: manual command, auto suspended */
static int g_bpwr_test;               /* 1: switched on by "brush on" (test) */

static const io_t *io_find(uint32_t pin);

static void brush_power_on(void)
{
    if (g_bpwr_manual) {
        return;
    }
    g_bpwr_on = 1;
    io_set(io_find(28u), ST_ON);
}

static void brush_power_off(void)
{
    g_bpwr_on   = 0;
    g_bpwr_test = 0;
    io_set(io_find(28u), ST_OFF);
}

static void term_puts(const char *s)
{
    while (*s) {
        term_putc(*s++);
    }
}

/* string right-padded to 'width' characters */
static void term_putsw(const char *s, int width)
{
    while (*s) {
        term_putc(*s++);
        width--;
    }
    while (width-- > 0) {
        term_putc(' ');
    }
}

/* number right-aligned on 'width' characters */
static void term_put_u32w(uint32_t v, int width)
{
    char buf[11];
    int i = 0;
    do {
        buf[i++] = (char)('0' + (v % 10u));
        v /= 10u;
    } while (v != 0u);
    for (int pad = width - i; pad > 0; pad--) {
        term_putc(' ');
    }
    while (i > 0) {
        term_putc(buf[--i]);
    }
}

/* ----------------------------------------------------------------- ADC */

static void adc_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_ADCEN;

    ADC1->CFGR2 = ADC_CFGR2_CKMODE_0;           /* ADC clock = PCLK/2 = 4 MHz */

    ADC1->CR = ADC_CR_ADCAL;                    /* calibration with ADEN = 0 */
    while (ADC1->CR & ADC_CR_ADCAL) {
        watchdog_kick();
    }

    ADC1->CFGR1 = 0;                            /* 12 bit, right, single */
    ADC1->SMPR  = 7u;                           /* longest sampling time */
    ADC1_COMMON->CCR |= ADC_CCR_VREFEN;

    ADC1->ISR = ADC_ISR_ADRDY;
    do {
        ADC1->CR |= ADC_CR_ADEN;
        watchdog_kick();
    } while ((ADC1->ISR & ADC_ISR_ADRDY) == 0u);
}

static uint16_t adc_read_once(uint32_t ch)
{
    ADC1->CHSELR = 1u << ch;
    ADC1->CR |= ADC_CR_ADSTART;
    while ((ADC1->ISR & ADC_ISR_EOC) == 0u) {
        watchdog_kick();
    }
    return (uint16_t)ADC1->DR;
}

static uint32_t adc_read_avg(uint32_t ch)
{
    uint32_t sum = 0;
    for (uint32_t i = 0; i < N_AVG; i++) {
        sum += adc_read_once(ch);
    }
    return (sum + N_AVG / 2u) / N_AVG;
}

static void measure(void)
{
    const uint32_t vref_raw = adc_read_avg(ADC_CH_VREFINT);
    g_vdda_mv = 0;
    if (g_vcal_ok && vref_raw != 0u) {
        g_vdda_mv = (VREFINT_CAL_MV * g_vcal + vref_raw / 2u) / vref_raw;
    }
    for (int i = 0; i < N_ADC; i++) {
        const uint32_t raw = adc_read_avg(k_adc[i].ch);
        g_adc_val[i] = (g_vcal_ok && g_vdda_mv) ? (raw * g_vdda_mv + 2047u) / 4095u
                                                : raw;
    }
}

/* -------------------------------------------------- switch and shutdown
 *
 * PA0 levels measured on the board (VDDA 3283 mV): zero ("off")
 * 3283 mV, position 1 1765 mV, position 2 1196 mV, charger
 * connected ~21 mV.
 * Thresholds = midpoints: zero/1 = 2524 mV, 1/2 = 1480 mV, 2/charger = 608 mV.
 * Stable states after 5 equal readings 10 ms apart (50 ms debounce).
 *
 * Logic:
 *  - without charger: shut down on the TRANSITION from 1 or 2 to zero
 *  - charger connected (at startup or later): "charging" mode =
 *    charger enable (pin 12) high + red blinking, the white LEDs keep
 *    showing the battery, switch logic ignored
 *  - charger removed: shut down
 */

#define BTN_ZERO_MV    2524u
#define BTN_P2_MV      1480u
#define BTN_CHG_MV     608u
#define BTN_POLL_MS    10u
#define BTN_STABLE_N   5u
#define BTN_CHG        3u             /* "charger connected" state */

static uint32_t g_btn_mv;
static uint8_t  g_btn_pos;            /* stable state: 0, 1, 2, BTN_CHG */
static uint8_t  g_btn_boot;           /* state at startup */
static uint8_t  s_btn_cand;
static uint8_t  s_btn_cnt;
static int      g_off;                /* 1: shutdown done */
static int      g_charging;           /* 1: "charging" mode */
static const char *g_off_reason = "";

static uint32_t btn_read_mv(void)
{
    const uint32_t raw  = adc_read_avg(0u);
    /* measured VDDA; if VREFINT_CAL is invalid, the typical VDDA */
    const uint32_t vdda = (g_vcal_ok && g_vdda_mv) ? g_vdda_mv : 3283u;
    return (raw * vdda + 2047u) / 4095u;
}

static uint8_t btn_pos(uint32_t mv)
{
    if (mv >= BTN_ZERO_MV) {
        return 0u;
    }
    if (mv >= BTN_P2_MV) {
        return 1u;
    }
    return (mv >= BTN_CHG_MV) ? 2u : BTN_CHG;
}

static const io_t *io_find(uint32_t pin)
{
    for (int i = 0; i < N_IO; i++) {
        if (k_io[i].pin == pin) {
            return &k_io[i];
        }
    }
    return 0;
}

static void link_off(void);

static void board_off(void)
{
    link_off();
    g_blink = 0;
    g_batt_leds = 0;
    pwm_stop();
    brush_power_off();
    for (int i = 0; i < N_IO; i++) {
        io_set(&k_io[i], ST_OFF);                      /* all LOW */
    }
    /* enable pin 26 Hi-Z (input, no pull): with the output driven low the
     * 3V3 did not drop */
    GPIOB->PUPDR &= ~(3u << (3u * 2u));
    GPIOB->MODER &= ~(3u << (3u * 2u));
    g_off = 1;
    term_puts(ESC_CLS ESC_HOME "SHUTDOWN: ");
    term_puts(g_off_reason);
    term_puts("\r\nEnable (pin 26) Hi-Z, all other outputs LOW.\r\n"
              "If you can read this the MCU is still powered from another source\r\n"
              "(J-Link, charger...): it stays idle until it loses power.\r\n");
}

static void msg_clear(void);
static void msg_add(const char *s);

static void charge_mode_enter(void)
{
    g_charging = 1;
    motor_lock();                                      /* 0 % until reboot */
    brush_power_off();                                       /* brush off while charging */
    io_set(io_find(28u), ST_OFF);
    io_set(io_find(12u), ST_ON);                       /* charger enable */
    io_set(io_find(25u), ST_ON);                       /* red, then blinks */
    g_blink = 1;
    msg_clear();
    msg_add("CHARGING: charger enabled, red blinking");
}

/* Charge current from PA1: line through 2 measured points,
 * 1 mV = 0 mA (at rest), 788 mV = 520 mA */
static uint32_t charge_ma(uint32_t mv)
{
    return (mv > 1u) ? ((mv - 1u) * 520u + 393u) / 787u : 0u;
}

/* While charging, charge current < 50 mA -> red stops blinking and stays
 * ON; it blinks again above 70 mA (hysteresis). Checked at every
 * measurement (500 ms), no filter.
 * A manual command on pin 25 or "all" suspends it until reboot. */
#define CHG_DONE_MA      50u
#define CHG_RESUME_MA    70u

static int g_chg_low;                 /* 1: current below threshold, red steady */
static int g_red_manual;              /* 1: manual command on the red LED */

static void charge_led_update(void)
{
    if (!g_charging || g_red_manual || !g_vcal_ok) {
        return;
    }
    uint32_t mv = 0;
    for (int i = 0; i < N_ADC; i++) {
        if (k_adc[i].ch == 1u) {
            mv = g_adc_val[i];
        }
    }
    const uint32_t ma = charge_ma(mv);
    if (!g_chg_low && ma < CHG_DONE_MA) {
        g_chg_low = 1;
        g_blink = 0;
        io_set(io_find(25u), ST_ON);                   /* red steady */
    } else if (g_chg_low && ma > CHG_RESUME_MA) {
        g_chg_low = 0;
        g_blink = 1;                                   /* red blinks again */
    }
}

static void btn_poll(void)
{
    g_btn_mv = btn_read_mv();
    const uint8_t p = btn_pos(g_btn_mv);
    if (p == s_btn_cand) {
        if (s_btn_cnt < BTN_STABLE_N) {
            s_btn_cnt++;
        }
    } else {
        s_btn_cand = p;
        s_btn_cnt = 1u;
    }
    if (s_btn_cnt >= BTN_STABLE_N && p != g_btn_pos) {
        const uint8_t old = g_btn_pos;
        g_btn_pos = p;
        if (g_charging) {
            if (p != BTN_CHG) {
                g_off_reason = "charger removed.";
                board_off();
            }
        } else if (p == BTN_CHG) {
            charge_mode_enter();
        } else if (p == 0u && old != 0u) {
            g_off_reason = "switch back to zero.";
            board_off();                               /* step 3 */
        } else if (p == 1u) {
            motor_target_set(MOTOR_P1_PCT);            /* change -> 60 % */
        } else if (p == 2u) {
            motor_target_set(MOTOR_P2_PCT);            /* change -> 100 % */
        }
    }
}

/* ------------------------------------------------- 5S battery: ESTIMATE
 *
 * Vbat from a linear fit on 4 measured points. The percentage is an
 * ESTIMATE: GENERIC open-circuit voltage / charge curve for a Li-ion cell,
 * NOT taken from the cell datasheet, applied to Vbat / 5 (cells assumed
 * balanced). Under load (motor on) the
 * voltage drops and the estimate comes out lower than the real value.
 */

static const uint16_t k_ocv_cell_mv[11] = {     /* 0 %, 10 %, ..., 100 % */
    3300, 3550, 3650, 3700, 3740, 3790, 3850, 3920, 4000, 4100, 4200
};

static uint32_t vbat_mv_from_pin(uint32_t pin_mv)
{
    const uint32_t vb = (pin_mv * 11025u + 500u) / 1000u;
    return (vb > 16u) ? vb - 16u : 0u;
}

static uint32_t batt_pct(uint32_t vbat_mv)
{
    const uint32_t cell = vbat_mv / 5u;
    if (cell <= k_ocv_cell_mv[0]) {
        return 0u;
    }
    if (cell >= k_ocv_cell_mv[10]) {
        return 100u;
    }
    for (uint32_t i = 0; i < 10u; i++) {
        if (cell < k_ocv_cell_mv[i + 1u]) {
            return i * 10u + ((cell - k_ocv_cell_mv[i]) * 10u)
                             / (k_ocv_cell_mv[i + 1u] - k_ocv_cell_mv[i]);
        }
    }
    return 100u;
}

/* --------------------------------------------- battery temperature: ESTIMATE
 *
 * Assumed model: 10 kOhm pull-up to 3V3, NTC between pin 8 (PA2) and GND,
 * "standard" NTC R25 = 10 kOhm, B = 3950. It is NOT the datasheet of the
 * pack's real NTC.
 *   R_ntc = 10k x V / (VDDA - V)
 *   R(T) table from 0 to 100 C in 1 C steps, computed with
 *   R = 10k x exp(B x (1/T - 1/298.15)), linear interpolation.
 *   Outside the table: < 0 C or > 100 C (shown as such).
 * MOTOR power derating (motor only):
 *   T <= 40 C -> 100 % of the setpoint, T >= 50 C -> 10 % (also above),
 *   linear in between. Updated at every measurement (500 ms).
 */

#define NTC_PULLUP_OHM   10000u
#define TEMP_DERATE_LO   400          /* tenths of C: derating starts */
#define TEMP_DERATE_HI   500          /* tenths of C: 10 % */
#define DERATE_MIN_PM    100u         /* 10 % */
#define TEMP_BELOW       (-1000)      /* marker: below 0 C */
#define TEMP_ABOVE       (10000)      /* marker: above 100 C */

static const uint16_t k_ntc_ohm[101] = {
    33621, 31893, 30266, 28733, 27288, 25925, 24639, 23425, 22279, 21197,  /* 0..9 C */
    20175, 19208, 18294, 17430, 16612, 15837, 15104, 14409, 13751, 13127,  /* 10..19 C */
    12535, 11974, 11441, 10936, 10456, 10000, 9567, 9155, 8764, 8391,  /* 20..29 C */
    8037, 7700, 7379, 7074, 6783, 6506, 6241, 5989, 5749, 5520,  /* 30..39 C */
    5301, 5093, 4894, 4703, 4522, 4348, 4182, 4024, 3872, 3727,  /* 40..49 C */
    3588, 3455, 3328, 3207, 3090, 2978, 2871, 2769, 2671, 2577,  /* 50..59 C */
    2486, 2399, 2316, 2237, 2160, 2086, 2016, 1948, 1883, 1820,  /* 60..69 C */
    1760, 1702, 1646, 1593, 1541, 1492, 1444, 1398, 1354, 1311,  /* 70..79 C */
    1270, 1231, 1193, 1156, 1121, 1087, 1054, 1022, 992, 962,  /* 80..89 C */
    934, 906, 880, 854, 829, 805, 782, 760, 738, 718,  /* 90..99 C */
    698,  /* 100 C */
};

static int32_t  g_temp_dc = TEMP_BELOW;   /* tenths of C */
static uint32_t g_ntc_ohm;

/* tenths of C from resistance; TEMP_BELOW / TEMP_ABOVE outside the table */
static int32_t ntc_temp_dc(uint32_t r)
{
    if (r > k_ntc_ohm[0]) {
        return TEMP_BELOW;
    }
    if (r < k_ntc_ohm[100]) {
        return TEMP_ABOVE;
    }
    for (uint32_t i = 0; i < 100u; i++) {
        const uint32_t hi = k_ntc_ohm[i];
        const uint32_t lo = k_ntc_ohm[i + 1u];
        if (r >= lo) {
            return (int32_t)(i * 10u + ((hi - r) * 10u + (hi - lo) / 2u) / (hi - lo));
        }
    }
    return TEMP_ABOVE;
}

static void temp_update(void)
{
    if (!g_vcal_ok || g_vdda_mv == 0u) {
        return;                       /* no VDDA: no estimate */
    }
    uint32_t mv = 0;
    for (int i = 0; i < N_ADC; i++) {
        if (k_adc[i].ch == 2u) {
            mv = g_adc_val[i];
        }
    }
    if (mv >= g_vdda_mv) {
        g_ntc_ohm = 0xFFFFFFFFu;      /* open / pin at 3.3 V */
        g_temp_dc = TEMP_BELOW;
    } else {
        g_ntc_ohm = (NTC_PULLUP_OHM * mv + (g_vdda_mv - mv) / 2u) / (g_vdda_mv - mv);
        g_temp_dc = ntc_temp_dc(g_ntc_ohm);
    }

    uint32_t pm = 1000u;
    if (g_temp_dc >= TEMP_DERATE_HI) {
        pm = DERATE_MIN_PM;
    } else if (g_temp_dc > TEMP_DERATE_LO) {
        pm = 1000u - (uint32_t)(g_temp_dc - TEMP_DERATE_LO) * (1000u - DERATE_MIN_PM)
                     / (uint32_t)(TEMP_DERATE_HI - TEMP_DERATE_LO);
    }
    g_derate_pm = pm;
}

/* Battery LEDs: blue (22) = first, battery empty;
 * then LED2 (21), LED3 (15), LED4 (14), LED5 (18) = 100 %.
 * Always at least 1 LED: 0-19 % = 1, 20-39 % = 2, ..., 80-100 % = 5.
 * 2 percentage-point hysteresis so the boundary does not flicker. */

static const uint8_t k_batt_led_pin[5] = {22, 21, 15, 14, 18};
#define BATT_HYS_PCT  2u

static uint32_t g_batt_n;             /* LEDs on, 0 = not computed yet */
static uint32_t g_batt_pct;

static int is_batt_led(uint32_t pin)
{
    for (int k = 0; k < 5; k++) {
        if (k_batt_led_pin[k] == pin) {
            return 1;
        }
    }
    return 0;
}

static void batt_leds_update(void)
{
    if (!g_batt_leds || !g_vcal_ok) {
        return;
    }
    uint32_t pin_mv = 0;
    for (int i = 0; i < N_ADC; i++) {
        if (k_adc[i].ch == 3u) {
            pin_mv = g_adc_val[i];
        }
    }
    const uint32_t pct = batt_pct(vbat_mv_from_pin(pin_mv));
    g_batt_pct = pct;

    uint32_t n = g_batt_n;
    if (n == 0u) {
        n = pct / 20u + 1u;
    } else if (n < 5u && pct >= n * 20u + BATT_HYS_PCT) {
        n = pct / 20u + 1u;
    } else if (n > 1u && pct + BATT_HYS_PCT < (n - 1u) * 20u) {
        n = pct / 20u + 1u;
    }
    if (n > 5u) {
        n = 5u;
    }
    g_batt_n = n;

    for (uint32_t k = 0; k < 5u; k++) {
        io_set(io_find(k_batt_led_pin[k]), (k < n) ? ST_ON : ST_OFF);
    }
}

/* ----------------------------------------------- brush serial link (master)
 *
 * Protocol v1: see README.md (brush side: ../brush-board).
 * Pins: pin 19 PA9 = USART1_TX, pin 20 PA10 = USART1_RX, AF1 for both.
 * TX polarity: NORMAL (no TXINV): the wire is pulled low when the TX pin
 * is LOW, so the pin must idle high. RX normal.
 * Pin 2 (PF0) stays Hi-Z.
 * 19200 8N1. Receiver off while transmitting: our own echo is dropped.
 * USART started together with the brush power (3 s after startup, or
 * "brush on").
 *
 * Every LINK_PERIOD_MS: SET(motor, LED), then up to LINK_RESP_MS for the
 * 14-byte response. Brush "detected" at the first valid response, "lost"
 * after LINK_LOST_N requests in a row without a valid response (then
 * motor/LED sent go back to 0).
 * Behaviour:
 *  - brush motor = APPLIED duty of the vacuum motor (ramp, temperature
 *    derating, 0 % while charging included). At every detection: from 0,
 *    +1 % every 20 ms up to that duty, then it follows it; down immediately.
 *  - brush LEDs 100 %, ramp 0 -> 100 % in 2 s at every detection; 0 % while
 *    charging.
 */

#ifndef LINK_TEST_IN_CHARGE
#define LINK_TEST_IN_CHARGE 0         /* 1 = link diagnosis build */
#endif
#define LINK_BAUD        19200u
#define LINK_AF          1u           /* GPIO_AF1_USART1 on PA9 / PA10 */
#define LINK_PERIOD_MS   100u
#define LINK_RESP_MS     30u          /* response ~7.3 ms + brush latency */
#define LINK_LOST_N      3u
#define LINK_RING        64u          /* power of 2 */
#define LINK_RESP_LEN    14u
#define BRUSH_LED_PCT    100u

static volatile uint8_t  g_lrx[LINK_RING];
static volatile uint32_t g_lrx_w;
static uint32_t          g_lrx_r;
static volatile uint32_t g_link_fe;   /* framing / noise / overrun errors */

static int      g_link_on;            /* USART configured */
static int      g_brush;              /* 1: brush detected */
static uint32_t g_link_miss;          /* requests in a row without answer */
static uint32_t g_link_tx;
static uint32_t g_link_ok;
static uint32_t g_link_crc;
static uint32_t g_link_noresp;
static uint32_t g_brush_motor;        /* % sent */
static uint32_t g_brush_led;          /* % sent */
static uint8_t  g_resp[LINK_RESP_LEN];/* last valid response */
static int      g_resp_valid;
static int      g_link_wait;
static uint32_t g_link_t;
static uint32_t g_link_idx;
static uint8_t  g_link_buf[LINK_RESP_LEN];
static int      g_echo_res = -1;      /* last echo test: bytes equal, -1 never */
static uint32_t g_echo_n;
static uint8_t  g_echo_rx[6];

static const uint8_t k_echo_pat[6] = {0x55, 0xAA, 0x00, 0xFF, 0x0F, 0xF0};

/* test commands (link diagnosis) */
static int      g_force_led = -1;     /* "link led N": LED % sent always */
static uint32_t g_link_cr2 = 0u;     /* TX/RX normal; "link tx/rx norm|inv" */

static void link_set_pol(uint32_t cr2)
{
    g_link_cr2 = cr2;
    if (!g_link_on) {
        return;
    }
    USART1->CR1 = 0;                                   /* CR2 needs UE = 0 */
    USART1->CR2 = cr2;
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;
}

void USART1_IRQHandler(void)
{
    const uint32_t isr = USART1->ISR;
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) {
        USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NCF;
        g_link_fe++;
    }
    if (isr & USART_ISR_RXNE) {
        const uint8_t  b = (uint8_t)USART1->RDR;
        const uint32_t w = g_lrx_w;
        const uint32_t n = (w + 1u) & (LINK_RING - 1u);
        if (n != g_lrx_r) {
            g_lrx[w] = b;
            g_lrx_w = n;
        }
    }
}

static int lrx_get(uint8_t *b)
{
    if (g_lrx_r == g_lrx_w) {
        return 0;
    }
    *b = g_lrx[g_lrx_r];
    g_lrx_r = (g_lrx_r + 1u) & (LINK_RING - 1u);
    return 1;
}

static void lrx_flush(void)
{
    g_lrx_r = g_lrx_w;
}

/* CRC-8, poly 0x07, init 0x00, no reflection, no final XOR (CRC-8/SMBUS),
 * same as the brush board */
static uint8_t crc8(const uint8_t *p, uint32_t n)
{
    uint8_t crc = 0u;
    while (n--) {
        crc ^= *p++;
        for (int i = 0; i < 8; i++) {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

static void link_init(void)
{
    if (g_link_on) {
        return;
    }
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    USART1->CR1 = 0;
    USART1->BRR = (SystemCoreClock + LINK_BAUD / 2u) / LINK_BAUD;
    USART1->CR2 = g_link_cr2;                          /* default: normal */
    USART1->CR3 = 0;
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;
    /* pins to AF only now: the TX is already idle (pin high) */
    GPIOA->AFR[1]  = (GPIOA->AFR[1] & ~((0xFu << 4u) | (0xFu << 8u)))
                   | (LINK_AF << 4u) | (LINK_AF << 8u);
    GPIOA->OTYPER &= ~(1u << 9);
    GPIOA->PUPDR  &= ~((3u << (9u * 2u)) | (3u << (10u * 2u)));
    GPIOA->MODER   = (GPIOA->MODER & ~((3u << (9u * 2u)) | (3u << (10u * 2u))))
                   | (2u << (9u * 2u)) | (2u << (10u * 2u));
    lrx_flush();
    NVIC_EnableIRQ(USART1_IRQn);
    g_link_on = 1;
    g_link_t  = g_ms;
}

/* shutdown: pins back to Hi-Z, USART off */
static void link_off(void)
{
    GPIOA->MODER &= ~((3u << (9u * 2u)) | (3u << (10u * 2u)));
    NVIC_DisableIRQ(USART1_IRQn);
    USART1->CR1 = 0;
    g_link_on = 0;
    g_brush = 0;
}

/* echo = 0: receiver off while transmitting (normal requests) */
static void link_send(const uint8_t *p, uint32_t n, int echo)
{
    if (!echo) {
        USART1->CR1 &= ~USART_CR1_RE;
    }
    for (uint32_t i = 0; i < n; i++) {
        while ((USART1->ISR & USART_ISR_TXE) == 0u) {
        }
        USART1->TDR = p[i];
    }
    while ((USART1->ISR & USART_ISR_TC) == 0u) {
    }
    if (!echo) {
        USART1->CR1 |= USART_CR1_RE;
    }
}

/* every 20 ms (with the vacuum motor ramp) */
static void brush_ramp_step(void)
{
    if (g_force_led >= 0) {                            /* test: "link led N" */
        g_brush_led = (uint32_t)g_force_led;
        if (!g_brush) {
            g_brush_motor = 0;
            return;
        }
    }
    if (!g_brush) {
        g_brush_motor = 0;
        g_brush_led = 0;
        return;
    }
    const uint32_t mt = g_pwm_pct;                     /* applied duty */
    if (g_brush_motor < mt) {
        g_brush_motor++;
    } else {
        g_brush_motor = mt;                            /* down immediately */
    }
    if (g_force_led >= 0) {
        return;
    }
    const uint32_t lt = g_charging ? 0u : BRUSH_LED_PCT;
    if (g_brush_led < lt) {
        g_brush_led++;
    } else {
        g_brush_led = lt;
    }
}

static uint32_t resp_u16(uint32_t off)
{
    return (uint32_t)g_resp[off] | ((uint32_t)g_resp[off + 1u] << 8);
}

static void link_result(int ok)
{
    g_link_wait = 0;
    if (ok) {
        g_link_ok++;
        g_link_miss = 0;
        for (uint32_t i = 0; i < LINK_RESP_LEN; i++) {
            g_resp[i] = g_link_buf[i];
        }
        g_resp_valid = 1;
        g_brush = 1;                                   /* ramps start from 0 */
        return;
    }
    if (g_link_miss < 255u) {
        g_link_miss++;
    }
    if (g_brush && g_link_miss >= LINK_LOST_N) {
        g_brush = 0;                                   /* lost */
        g_brush_motor = 0;
        g_brush_led = 0;
    }
}

static void link_request(void)
{
    uint8_t q[5] = {0xA5u, 0x01u, (uint8_t)g_brush_motor, (uint8_t)g_brush_led, 0u};
    q[4] = crc8(&q[1], 3u);
    lrx_flush();
    g_link_idx = 0;
    link_send(q, 5u, 0);
    g_link_tx++;
    g_link_t = g_ms;
    g_link_wait = 1;
}

/* main loop: parse the response / timeout / next request */
static void link_poll(void)
{
    if (!g_link_on) {
        return;
    }
    if (g_link_wait) {
        uint8_t b;
        while (g_link_wait && lrx_get(&b)) {
            if (g_link_idx == 0u && b != 0x5Au) {
                continue;                              /* wait for the start */
            }
            g_link_buf[g_link_idx++] = b;
            if (g_link_idx == LINK_RESP_LEN) {
                g_link_idx = 0;
                if (crc8(&g_link_buf[1], 12u) == g_link_buf[13] && g_link_buf[1] == 0x81u) {
                    link_result(1);
                } else {
                    g_link_crc++;
                    link_result(0);
                }
            }
        }
        if (g_link_wait && (g_ms - g_link_t) >= LINK_RESP_MS) {
            g_link_noresp++;
            link_result(0);
        }
        return;
    }
    if ((g_ms - g_link_t) >= LINK_PERIOD_MS) {
        link_request();
    }
}

/* "link echo": 6 bytes sent with the receiver ON, compared with what comes
 * back on pin 20. None is 0xA5, so the brush ignores them. */
static void link_echo_test(void)
{
    g_link_wait = 0;
    lrx_flush();
    link_send(k_echo_pat, 6u, 1);
    const uint32_t t0 = g_ms;
    while ((g_ms - t0) < 5u) {
    }
    uint32_t n = 0;
    int eq = 0;
    uint8_t b;
    while (n < 6u && lrx_get(&b)) {
        g_echo_rx[n] = b;
        if (b == k_echo_pat[n]) {
            eq++;
        }
        n++;
    }
    lrx_flush();
    g_echo_n = n;
    g_echo_res = eq;
    g_link_t = g_ms;
}

/* ------------------------------------------------------------- message */

static void msg_clear(void)
{
    g_msg_len = 0;
    g_msg[0] = '\0';
}

static void msg_add(const char *s)
{
    while (*s && g_msg_len < sizeof(g_msg) - 1u) {
        g_msg[g_msg_len++] = *s++;
    }
    g_msg[g_msg_len] = '\0';
}

static void msg_addu(uint32_t v)
{
    char b[11];
    char o[11];
    int i = 0;
    int j = 0;
    do {
        b[i++] = (char)('0' + (v % 10u));
        v /= 10u;
    } while (v != 0u);
    while (i > 0) {
        o[j++] = b[--i];
    }
    o[j] = '\0';
    msg_add(o);
}

/* -------------------------------------------------------------- screen */

static void put_io_state(const io_t *io)
{
    if (io->pin == 13u && pwm_active()) {
        term_puts("PWM  ");
        term_put_u32w(g_pwm_pct, 3);
        term_puts(" % at 10 kHz");
        return;
    }
    switch (io_get(io)) {
    case ST_ON:
        term_puts("ON   output HIGH");
        break;
    case ST_OFF:
        term_puts("OFF  output LOW");
        break;
    default:
        term_puts("Z    input, reads ");
        term_putc((char)('0' + pin_level(io->port, io->bit)));
        break;
    }
}

/* mV as "xx.xx V" */
static void put_volt(uint32_t mv)
{
    const uint32_t cv = (mv + 5u) / 10u;
    term_put_u32w(cv / 100u, 2);
    term_putc('.');
    term_putc((char)('0' + (cv / 10u) % 10u));
    term_putc((char)('0' + cv % 10u));
    term_puts(" V");
}

static void draw_link(void)
{
    term_puts(" brush link (19 TX / 20 RX, 19200, SET every 100 ms): ");
    if (!g_link_on) {
        term_puts("not started (starts with the brush power)" EOL);
    } else {
        term_puts(g_brush ? "DETECTED" : "not detected");
        term_puts("   pin 20 = ");
        term_putc((char)('0' + pin_level(GPIOA, 10u)));
        term_puts("   TX ");
        term_puts((g_link_cr2 & USART_CR2_TXINV) ? "inv" : "norm");
        term_puts(" RX ");
        term_puts((g_link_cr2 & USART_CR2_RXINV) ? "inv" : "norm");
        if (g_force_led >= 0) {
            term_puts("   LED FORCED (test)");
        }
        term_puts(EOL);
    }
    term_puts("   requests ");
    term_put_u32w(g_link_tx, 0);
    term_puts("  ok ");
    term_put_u32w(g_link_ok, 0);
    term_puts("  bad ");
    term_put_u32w(g_link_crc, 0);
    term_puts("  no answer ");
    term_put_u32w(g_link_noresp, 0);
    term_puts("  rx errors ");
    term_put_u32w(g_link_fe, 0);
    term_puts("  echo test: ");
    if (g_echo_res < 0) {
        term_puts("not run");
    } else {
        term_put_u32w((uint32_t)g_echo_res, 0);
        term_puts("/6 (rx");
        for (uint32_t i = 0; i < g_echo_n; i++) {
            term_putc(' ');
            put_hex8(g_echo_rx[i]);
        }
        term_puts(")");
    }
    term_puts(EOL);
    term_puts("   sent: motor ");
    term_put_u32w(g_brush_motor, 3);
    term_puts(" %  LED ");
    term_put_u32w(g_brush_led, 3);
    term_puts(" %");
    if (g_resp_valid) {
        term_puts("    last answer: flags ");
        put_hex8(g_resp[2]);
        term_puts("  motor ");
        term_put_u32w(g_resp[3], 3);
        term_puts(" %  LED ");
        term_put_u32w(g_resp[4], 3);
        term_puts(" %  count ");
        term_put_u32w(resp_u16(11u), 0);
        term_puts(EOL "   brush: supply ");
        if (resp_u16(5u) == 0xFFFFu) {
            term_puts("invalid");
        } else {
            put_volt(resp_u16(5u));
        }
        term_puts("  drain ");
        if (resp_u16(7u) == 0xFFFFu) {
            term_puts("invalid");
        } else {
            put_volt(resp_u16(7u));
        }
        term_puts("  motor current ");
        if (resp_u16(9u) == 0xFFFFu) {
            term_puts("invalid");
        } else {
            term_put_u32w(resp_u16(9u), 0);
            term_puts(" mA");
        }
    }
    term_puts(EOL);
    term_puts("   brush power (pin 28): ");
    term_puts(g_bpwr_on ? "ON" : "off");
    if (g_bpwr_test) {
        term_puts(" by 'brush on' (test)");
    }
    term_puts(EOL EOL);
}

static void draw(void)
{
    term_puts(ESC_HOME);

    term_puts("ADC + GPIO - STM32F030K6 vacuum cleaner     t=");
    const uint32_t t_ds = g_ms / 100u;
    term_put_u32w(t_ds / 10u, 6);
    term_putc('.');
    term_putc((char)('0' + (t_ds % 10u)));
    term_puts(" s" EOL);

    if (g_vcal_ok) {
        term_puts("VDDA ");
        term_put_u32w(g_vdda_mv, 4);
        term_puts(" mV (from VREFINT)" EOL);
    } else {
        term_puts("VREFINT_CAL not plausible: RAW ADC values 0..4095" EOL);
    }
    term_puts(EOL);

    term_puts(" pin  port   ADC   value         function" EOL);
    for (int i = 0; i < N_ADC; i++) {
        term_put_u32w(k_adc[i].pin, 4);
        term_puts("  ");
        term_puts(k_adc[i].port);
        term_puts("    IN");
        term_putc((char)('0' + k_adc[i].ch));
        term_puts("  ");
        term_put_u32w(g_adc_val[i], 6);
        term_putsw(g_vcal_ok ? " mV" : "", 6);
        term_puts("  ");
        term_puts(k_adc[i].func);
        if (k_adc[i].ch == 3u && g_vcal_ok) {
            /* Vbat = 0.011025 x mV - 0.016 V  (linear fit) */
            const uint32_t vb = vbat_mv_from_pin(g_adc_val[i]);
            const uint32_t cv = (vb + 5u) / 10u;       /* hundredths of V */
            term_puts("  Vbat(fit) ");
            term_put_u32w(cv / 100u, 2);
            term_putc('.');
            term_putc((char)('0' + (cv / 10u) % 10u));
            term_putc((char)('0' + cv % 10u));
            term_puts(" V  ~");
            term_put_u32w(batt_pct(vb), 3);
            term_puts(" % (5S ESTIMATE)");
        }
        if (k_adc[i].ch == 2u && g_vcal_ok) {
            /* ESTIMATE: NTC 10k B3950, 10k pull-up (assumed model) */
            term_puts("  ~");
            if (g_temp_dc == TEMP_BELOW) {
                term_puts("< 0");
            } else if (g_temp_dc == TEMP_ABOVE) {
                term_puts("> 100");
            } else {
                term_put_u32w((uint32_t)g_temp_dc / 10u, 3);
                term_putc('.');
                term_putc((char)('0' + (uint32_t)g_temp_dc % 10u));
            }
            term_puts(" C (ESTIMATE 10k B3950)");
        }
        if (k_adc[i].ch == 1u && g_vcal_ok) {
            /* charge current: line through 2 measured points,
             * 1 mV = 0 mA (at rest), 788 mV = 520 mA */
            const uint32_t ma = charge_ma(g_adc_val[i]);
            term_puts("  ~");
            term_put_u32w(ma, 4);
            term_puts(" mA (2 points)");
        }
        term_puts(EOL);
    }
    term_puts(EOL);

    {
        static const char *const pos_txt[4] = {"zero", "pos. 1", "pos. 2", "charger"};
        term_puts(" PA0: ");
        term_putsw(pos_txt[g_btn_pos], 11);
        term_puts("(at startup: ");
        term_puts(pos_txt[g_btn_boot]);
        term_puts(")   mode: ");
        term_puts(g_charging ? "CHARGING" : "normal");
        term_puts("   red blink: ");
        term_puts(g_blink ? "ACTIVE" : "no");
        if (g_charging) {
            term_puts(g_chg_low ? "   (charge current < 50 mA: red steady)"
                                : "   (red steady below 50 mA)");
        }
        term_puts(EOL);
        term_puts(" battery LEDs (22 21 15 14 18): ");
        if (g_batt_leds) {
            term_put_u32w(g_batt_n, 0);
            term_puts("/5 on, ~");
            term_put_u32w(g_batt_pct, 0);
            term_puts(" % (ESTIMATE)");
        } else {
            term_puts("SUSPENDED (manual command) until reboot");
        }
        term_puts(EOL);
        term_puts(" temperature: motor power ");
        term_put_u32w(g_derate_pm / 10u, 3);
        term_puts(" % of setpoint (100 % <= 40 C, 10 % >= 50 C)" EOL);
        term_puts(" motor (1 = 60 %, 2 = 100 %, 2 s ramp up): ");
        if (g_motor_manual) {
            term_puts("MANUAL (command) until reboot");
        } else if (g_motor_locked) {
            term_puts("LOCKED at 0 % (charging) until reboot");
        } else {
            term_puts("auto, setpoint ");
            term_put_u32w(g_motor_target, 3);
            term_puts(" %, effective ");
            term_put_u32w(motor_eff_target(), 3);
            term_puts(" %, actual ");
            term_put_u32w(g_pwm_pct, 3);
            term_puts(" %");
            if (g_motor_target == 0u) {
                term_puts("  (stopped)");
            }
        }
        term_puts(EOL);
        term_puts(EOL);
    }

    draw_link();

    term_puts(" outputs (all active high; 27 in Z = same as high)" EOL);
    for (int i = 0; i < N_IO; i++) {
        term_put_u32w(k_io[i].pin, 4);
        term_puts("  ");
        term_puts(k_io[i].name);
        term_puts("  ");
        term_putsw(k_io[i].func, 23);
        put_io_state(&k_io[i]);
        term_puts(EOL);
    }
    term_puts(EOL);

    term_puts(" unused inputs (digital input, no pull)" EOL " ");
    for (int i = 0; i < N_IN; i++) {
        term_put_u32w(k_in[i].pin, 3);
        term_putc(' ');
        term_puts(k_in[i].name);
        term_putc('=');
        term_putc((char)('0' + pin_level(k_in[i].port, k_in[i].bit)));
        term_puts("  ");
    }
    term_puts(EOL);
    term_puts(EOL);

    term_puts(" I2C bit-bang  SCL = 29 PB6  SDA = 30 PB7 :  ");
    if (g_i2c_n < 0) {
        term_puts("scan not run yet");
    } else {
        if (g_i2c_n == 0) {
            term_puts("no device answers");
        } else {
            term_put_u32w((uint32_t)g_i2c_n, 0);
            term_puts(" addresses (7 bit):");
            for (int i = 0; i < g_i2c_n && i < I2C_MAX_FOUND; i++) {
                static const char hx[] = "0123456789ABCDEF";
                term_puts(" 0x");
                term_putc(hx[g_i2c_found[i] >> 4]);
                term_putc(hx[g_i2c_found[i] & 0xFu]);
            }
        }
        if (g_i2c_err) {
            term_puts("  ERR: ");
            term_puts(g_i2c_err);
        }
    }
    term_puts(EOL);
    term_puts(EOL);

    term_puts(" commands: <pin> on | off | z    all off | all z    pwm 0..100    scan    dump" EOL
              "           brush on | brush off (test)    link echo | led N | led off | tx inv|norm | rx inv|norm" EOL);
    term_puts(" result: ");
    term_puts(g_msg);
    term_puts(EOL);
    term_puts(ESC_CLRDN);

    term_puts(" > ");
    for (int i = 0; i < g_len; i++) {
        term_putc(g_line[i]);
    }
}

/* ------------------------------------------------------------ commands */

static int str_eq(const char *a, const char *b)
{
    while (*a && *a == *b) {
        a++;
        b++;
    }
    return *a == *b;
}

static const char *skip_sp(const char *p)
{
    while (*p == ' ') {
        p++;
    }
    return p;
}

static int parse_state(const char *w, io_state_t *st)
{
    if (str_eq(w, "on"))  { *st = ST_ON;  return 1; }
    if (str_eq(w, "off")) { *st = ST_OFF; return 1; }
    if (str_eq(w, "z"))   { *st = ST_Z;   return 1; }
    return 0;
}

static const char *state_word(io_state_t st)
{
    switch (st) {
    case ST_ON:  return "ON (output HIGH)";
    case ST_OFF: return "OFF (output LOW)";
    default:     return "Z";
    }
}

static void exec_line(char *line)
{
    int n = 0;
    for (char *p = line; *p; p++, n++) {
        if (*p >= 'A' && *p <= 'Z') {
            *p = (char)(*p - 'A' + 'a');
        }
    }
    while (n > 0 && line[n - 1] == ' ') {
        line[--n] = '\0';
    }
    const char *p = skip_sp(line);
    if (*p == '\0') {
        return;
    }

    msg_clear();

    if (p[0] == 'p' && p[1] == 'w' && p[2] == 'm' && p[3] == ' ') {
        const char *q = skip_sp(p + 4);
        uint32_t v = 0;
        int nd = 0;
        while (*q >= '0' && *q <= '9' && nd < 4) {
            v = v * 10u + (uint32_t)(*q - '0');
            q++;
            nd++;
        }
        if (nd == 0 || *q != '\0' || v > 100u) {
            msg_add("ERR: use pwm 0..100");
            return;
        }
        motor_manual();
        pwm_set(v);
        msg_add("pin 13 -> PWM ");
        msg_addu(v);
        msg_add(" % at 10 kHz");
        return;
    }

    if (str_eq(p, "dump")) {
        ee_dump();
        msg_add("EEPROM 0x50 dump done");
        return;
    }

    /* test: brush power on also while charging,
     * so the brush is powered and the link can be tested */
    if (str_eq(p, "brush on")) {
        g_bpwr_manual = 0;
        brush_power_on();
        g_bpwr_test = 1;
        link_init();
        msg_add("brush power ON (test), link started");
        return;
    }
    if (str_eq(p, "brush off")) {
        brush_power_off();
        msg_add("brush power OFF (stays off until reboot)");
        return;
    }
    if (str_eq(p, "link echo")) {
        if (!g_link_on) {
            msg_add("ERR: link not started");
            return;
        }
        link_echo_test();
        msg_add("echo test done (result in the link section)");
        return;
    }
    if (p[0] == 'l' && p[1] == 'i' && p[2] == 'n' && p[3] == 'k' && p[4] == ' ') {
        const char *q = skip_sp(p + 5);
        if (str_eq(q, "led off")) {
            g_force_led = -1;
            msg_add("brush LED back to automatic");
            return;
        }
        if (q[0] == 'l' && q[1] == 'e' && q[2] == 'd' && q[3] == ' ') {
            const char *r = skip_sp(q + 4);
            uint32_t v = 0;
            int nd = 0;
            while (*r >= '0' && *r <= '9' && nd < 4) {
                v = v * 10u + (uint32_t)(*r - '0');
                r++;
                nd++;
            }
            if (nd == 0 || *r != '\0' || v > 100u) {
                msg_add("ERR: use link led 0..100 | link led off");
                return;
            }
            g_force_led = (int)v;
            msg_add("brush LED forced to ");
            msg_addu(v);
            msg_add(" % (test)");
            return;
        }
        uint32_t cr2 = g_link_cr2;
        if (str_eq(q, "tx inv")) {
            cr2 |= USART_CR2_TXINV;
        } else if (str_eq(q, "tx norm")) {
            cr2 &= ~USART_CR2_TXINV;
        } else if (str_eq(q, "rx inv")) {
            cr2 |= USART_CR2_RXINV;
        } else if (str_eq(q, "rx norm")) {
            cr2 &= ~USART_CR2_RXINV;
        } else {
            msg_add("ERR: link echo | led N | led off | tx inv|norm | rx inv|norm");
            return;
        }
        link_set_pol(cr2);
        msg_add("link polarity changed (test)");
        return;
    }

    if (str_eq(p, "scan")) {
        i2c_scan();
        msg_add("I2C scan done (result above)");
        return;
    }

    if (p[0] == 'a' && p[1] == 'l' && p[2] == 'l' && p[3] == ' ') {
        io_state_t st;
        if (parse_state(skip_sp(p + 4), &st) && st != ST_ON) {
            g_blink = 0;                  /* manual command: stop blinking */
            g_red_manual = 1;             /* and charge-current red logic */
            g_batt_leds = 0;              /* and stop battery LEDs */
            motor_manual();               /* and automatic motor */
            pwm_stop();                   /* and PWM: io_set puts PA7 back to GPIO */
            g_bpwr_manual = 1;            /* and brush power */
            brush_power_off();                  /* io_set puts PB5 back to GPIO */
            for (int i = 0; i < N_IO; i++) {
                io_set(&k_io[i], st);
            }
            msg_add("all outputs -> ");
            msg_add(state_word(st));
        } else {
            msg_add("ERR: use 'all off' or 'all z'");
        }
        return;
    }

    uint32_t pin = 0;
    int digits = 0;
    while (*p >= '0' && *p <= '9' && digits < 3) {
        pin = pin * 10u + (uint32_t)(*p - '0');
        p++;
        digits++;
    }
    if (digits == 0 || *p != ' ') {
        msg_add("ERR: invalid command");
        return;
    }
    io_state_t st;
    if (!parse_state(skip_sp(p), &st)) {
        msg_add("ERR: invalid state, use on / off / z");
        return;
    }
    for (int i = 0; i < N_IO; i++) {
        if (k_io[i].pin == pin) {
            if (pin == 25u) {
                g_blink = 0;              /* manual command: stop blinking */
                g_red_manual = 1;         /* and charge-current red logic */
            }
            if (pin == 13u) {
                motor_manual();           /* stop automatic motor */
                pwm_stop();               /* io_set puts PA7 back to GPIO */
            }
            if (pin == 28u) {
                g_bpwr_manual = 1;        /* stop automatic brush power */
                brush_power_off();              /* io_set puts PB5 back to GPIO */
            }
            if (is_batt_led(pin)) {
                g_batt_leds = 0;          /* manual command: stop battery LEDs */
            }
            io_set(&k_io[i], st);
            msg_add("pin ");
            msg_addu(pin);
            msg_add(" -> ");
            msg_add(state_word(st));
            return;
        }
    }
    msg_add("ERR: pin not controllable (12 13 14 15 18 21 22 25 27 28)");
}

/* returns 1 if a redraw is needed */
static int handle_char(char c)
{
    if (c == '\r' || c == '\n') {
        if (g_len == 0 && c == '\n') {
            return 0;                           /* LF after CR */
        }
        g_line[g_len] = '\0';
        exec_line(g_line);
        g_len = 0;
        return 1;
    }
    if (c == '\b' || c == 0x7F) {
        if (g_len > 0) {
            g_len--;
            term_puts("\b \b");
        }
        return 0;
    }
    if (c >= ' ' && c <= '~' && g_len < LINE_MAX) {
        g_line[g_len++] = c;
        term_putc(c);
    }
    return 0;
}

/* ---------------------------------------------------------------- main */

int main(void)
{
    /* 1) board on: enable (pin 26) high as the VERY FIRST thing.
     *    Before this only the C startup code runs. */
    power_enable_hold();

    SystemCoreClockUpdate();
    SysTick_Config(SystemCoreClock / 1000u);
    pins_init();                  /* motor/LED4/charger LOW right away */

    /* 2) 100 ms for everything to settle */
    const uint32_t t0 = g_ms;
    while ((g_ms - t0) < STARTUP_WAIT_MS) {
        watchdog_kick();
    }

    /* 3) then switch and decision, below */
    rtt_init();
    adc_init();
    pwm_init();                   /* timer ready, PA7 stays GPIO low */

    g_vcal = *VREFINT_CAL_ADDR;
    /* loose guard: rejects only absurd values (0xFFFF, 0) */
    g_vcal_ok = (g_vcal > 1000u) && (g_vcal < 2000u);

    measure();                    /* VDDA for reading the switch */
    temp_update();                /* temperature estimate, motor derating */
    g_btn_mv   = btn_read_mv();
    g_btn_pos  = btn_pos(g_btn_mv);
    g_btn_boot = g_btn_pos;
    s_btn_cand = g_btn_pos;
    s_btn_cnt  = BTN_STABLE_N;

    g_batt_leds = 1;              /* percentage on the 5 LEDs, always */
    batt_leds_update();

    msg_clear();
    if (g_btn_pos == BTN_CHG) {
        /* powered on with the charger: "charging" mode */
        charge_mode_enter();
    } else if (g_btn_pos == 0u) {
        /* 2a) powered on with the switch at zero: red 400 ms on / 400 ms off */
        io_set(io_find(25u), ST_ON);
        g_blink = 1;
        msg_add("startup with switch at zero: red blinking");
    } else {
        /* powered on with the switch in 1 or 2: motor right away, ramped */
        motor_target_set(g_btn_pos == 1u ? MOTOR_P1_PCT : MOTOR_P2_PCT);
        msg_add("startup with switch in position ");
        msg_addu(g_btn_pos);
        msg_add(": motor ramping");
    }
    /* brush power: always while on, except when charging. Switched on only
     * BRUSH_POWER_DELAY_MS after startup; until then PB5 (pin 28) stays
     * Hi-Z (input). All in the main loop. */
    /* LINK_TEST_IN_CHARGE = 1 (link diagnosis only): brush power + link also while
     * charging, brush LED forced to 100 %, as after "brush on" + "link led 100" */
    int bpwr_pending = !g_charging || LINK_TEST_IN_CHARGE;
    if (LINK_TEST_IN_CHARGE && g_charging) {
        g_force_led = 100;
    }
    const uint32_t t_boot = g_ms;
    term_puts(ESC_CLS);

    uint32_t last = g_ms;
    uint32_t poll = g_ms;
    uint32_t ramp = g_ms;
#if LINK_TEST_IN_CHARGE
    uint32_t t_pol = g_ms;
#endif
    int redraw = 1;

    for (;;) {
        watchdog_kick();
        g_rtt_drop = 0;               /* every loop retries writing to RTT */
        if (g_off) {
            continue;                 /* idle after shutdown */
        }

        /* 3) switch back to zero, or charger removed -> shut down */
        if ((g_ms - poll) >= BTN_POLL_MS) {
            poll = g_ms;
            btn_poll();
            if (g_off) {
                continue;
            }
            if (bpwr_pending && (!g_charging || LINK_TEST_IN_CHARGE)
                && (g_ms - t_boot) >= BRUSH_POWER_DELAY_MS) {
                bpwr_pending = 0;
                brush_power_on();
                g_bpwr_test = g_charging;
                link_init();          /* brush serial link with the brush power */
            }
        }

        /* motor ramp: +1 % every 20 ms toward the target */
        if ((g_ms - ramp) >= MOTOR_STEP_MS) {
            ramp = g_ms;
            motor_ramp_step();
            brush_ramp_step();        /* brush motor / LEDs, same rate */
        }

        link_poll();                  /* brush: response, timeout, next SET */
#if LINK_TEST_IN_CHARGE
        /* TEST: TX polarity alternated every 5 s while charging */
        if (g_link_on && g_bpwr_test && (g_ms - t_pol) >= 5000u) {
            t_pol = g_ms;
            link_set_pol(g_link_cr2 ^ USART_CR2_TXINV);
        }
#endif

        char c;
        while (rx_get(&c)) {
            if (g_paused) {               /* end of the dump reading */
                g_paused = 0;
                term_puts(ESC_CLS);
                redraw = 1;
                continue;
            }
            if (handle_char(c)) {
                redraw = 1;
            }
        }

        if (!g_paused && (redraw || (g_ms - last) >= REFRESH_MS)) {
            last = g_ms;
            redraw = 0;
            measure();
            temp_update();
            batt_leds_update();
            charge_led_update();
            draw();
        }
    }
}
