/*
 * Brush board - serial link firmware
 * MCU: STM32F030F4P6 (TSSOP20), bare-metal CMSIS
 *
 * The main board (master) sets motor % and LED % and reads voltages and
 * current over a single-wire serial line. Protocol: see README.md
 * (version 1). RTT (J-Link) is a read-only monitor.
 *
 * Physical layer:
 *   single wire, pulled up on the main board; each board pulls it low when
 *   its TX pin is LOW -> USART TX NOT inverted (pin high at idle).
 *   pin 8 PA2 TX, pin 9 PA3 RX (not inverted), USART1 AF1.
 *   every byte sent is also received (echo): the receiver is disabled
 *   (CR1.RE = 0) while transmitting.
 *   19200 baud 8N1.
 *
 * Outputs:
 *   pin 10 PA4 motor: TIM14_CH1 AF4, PWM 5 kHz (current reading valid up
 *              to 5 kHz)
 *   pin 13 PA7 LED:   TIM3_CH2 AF1,  PWM 10 kHz
 *   both active high, output LOW at startup.
 *   Safety: no valid request for 500 ms -> motor and LED 0 %.
 *
 * Measurements (ADC conversions from bench calibration):
 *   pin 6  PA0 ADC_IN0 supply: V = 10.96582 x mV + 100.3 mV (fit 4 points)
 *   pin 7  PA1 ADC_IN1 motor low-side voltage, same scale
 *   pin 11 PA5 ADC_IN5 motor current: I = mV / 0.110 Ohm
 *   updated every 50 ms, each the mean of 16 ADC samples.
 *
 * RTT commands: "echotest" (sends 6 bytes on the wire and checks the echo:
 * needs the pull-up, i.e. the main board powered).
 */

#include "stm32f0xx.h"
#include <stdint.h>

#define VREFINT_CAL_ADDR ((const uint16_t *)0x1FFFF7BAu)
#define VREFINT_CAL_MV   3300u
#define ADC_CH_VREFINT   17u
#define N_AVG            16u
#define MEASURE_MS       50u
#define REFRESH_MS       500u
#define LINE_MAX         16

#define ESC_CLS    "\x1b[2J"
#define ESC_HOME   "\x1b[H"
#define ESC_CLRDN  "\x1b[J"
#define EOL        "\x1b[K\r\n"

static volatile uint32_t g_ms;

void SysTick_Handler(void)
{
    g_ms++;
}

/* ------------------------------------------------------- RTT terminal
 *
 * Minimal control block (NOT the SEGGER library).
 * Here the up buffer NEVER waits: if it is full the character is dropped,
 * so a missing or slow J-Link can never delay the serial link answers.
 */

#define RTT_UP_SIZE    1280u
#define RTT_DOWN_SIZE  16u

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
    if (next == u->rd) {
        return;                                        /* full: drop */
    }
    u->buf[wr] = c;
    __DMB();
    u->wr = next;
}

static int rtt_get(char *c)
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

static void term_puts(const char *s)
{
    while (*s) {
        term_putc(*s++);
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

static void put_hex8(uint32_t v)
{
    static const char hx[] = "0123456789ABCDEF";
    term_putc(hx[(v >> 4) & 0xFu]);
    term_putc(hx[v & 0xFu]);
}

/* mV as "xx.xx V" */
static void put_volts(uint32_t mv)
{
    const uint32_t cv = (mv + 5u) / 10u;
    term_put_u32w(cv / 100u, 2);
    term_putc('.');
    term_putc((char)('0' + (cv / 10u) % 10u));
    term_putc((char)('0' + cv % 10u));
    term_puts(" V");
}

/* --------------------------------------------------------- PWM outputs
 *
 * Pin 10 PA4 = TIM14_CH1 AF4, pin 13 PA7 = TIM3_CH2 AF1.
 * Timer clock = PCLK = SystemCoreClock, PSC = 0. PWM mode 1, active high:
 * CCR = 0 -> always low, CCR > ARR -> always high.
 */

#define MOTOR_FREQ_HZ  5000u
#define LED_FREQ_HZ    10000u

static uint32_t g_motor_pct;
static uint32_t g_led_pct;

static void gpio_af(uint32_t bit, uint32_t af)
{
    volatile uint32_t *afr = &GPIOA->AFR[bit >> 3];
    const uint32_t sh = (bit & 7u) * 4u;
    *afr = (*afr & ~(0xFu << sh)) | (af << sh);
    GPIOA->OTYPER &= ~(1u << bit);
    GPIOA->MODER = (GPIOA->MODER & ~(3u << (bit * 2u))) | (2u << (bit * 2u));
}

static void pwm_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM14EN | RCC_APB1ENR_TIM3EN;

    TIM14->CR1   = 0;
    TIM14->PSC   = 0;
    TIM14->ARR   = SystemCoreClock / MOTOR_FREQ_HZ - 1u;
    TIM14->CCR1  = 0;
    TIM14->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE;
    TIM14->CCER  = TIM_CCER_CC1E;
    TIM14->EGR   = TIM_EGR_UG;
    TIM14->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;

    TIM3->CR1   = 0;
    TIM3->PSC   = 0;
    TIM3->ARR   = SystemCoreClock / LED_FREQ_HZ - 1u;
    TIM3->CCR2  = 0;
    TIM3->CCMR1 = TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE;
    TIM3->CCER  = TIM_CCER_CC2E;
    TIM3->EGR   = TIM_EGR_UG;
    TIM3->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;

    /* pins to the timers only now: CCR = 0, so they stay low */
    gpio_af(4u, 4u);                                   /* PA4 TIM14_CH1 */
    gpio_af(7u, 1u);                                   /* PA7 TIM3_CH2 */
}

static void outputs_set(uint32_t motor_pct, uint32_t led_pct)
{
    g_motor_pct = motor_pct;
    g_led_pct   = led_pct;
    TIM14->CCR1 = (motor_pct * (TIM14->ARR + 1u)) / 100u;  /* 100 % -> > ARR */
    TIM3->CCR2  = (led_pct * (TIM3->ARR + 1u)) / 100u;
}

/* ---------------------------------------------------------------- GPIO */

static void pins_init(void)
{
    RCC->AHBENR |= RCC_AHBENR_GPIOAEN;

    /* pins 10 (PA4) and 13 (PA7): output LOW right away */
    GPIOA->BSRR = (1u << (4u + 16u)) | (1u << (7u + 16u));
    GPIOA->OTYPER &= ~((1u << 4) | (1u << 7));
    GPIOA->MODER = (GPIOA->MODER & ~((3u << 8) | (3u << 14))) | (1u << 8) | (1u << 14);

    /* ADC pins in analog mode: PA0, PA1, PA5 */
    GPIOA->MODER |= (3u << 0) | (3u << 2) | (3u << 10);

    /* serial pins: input, no pull, until the USART is ready (PA2, PA3) */
    GPIOA->MODER &= ~((3u << 4) | (3u << 6));
    GPIOA->PUPDR &= ~((3u << 4) | (3u << 6));
}

/* ----------------------------------------------------------------- ADC */

static uint16_t g_vcal;
static int      g_vcal_ok;
static uint32_t g_vdda_mv;
static uint32_t g_pin_mv[3];          /* PA0, PA1, PA5 at the pin */
static uint16_t g_sup_mv;
static uint16_t g_drain_mv;
static uint16_t g_cur_ma;

static void adc_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_ADCEN;
    ADC1->CFGR2 = ADC_CFGR2_CKMODE_0;           /* ADC clock = PCLK/2 = 4 MHz */
    ADC1->CR = ADC_CR_ADCAL;                    /* calibration with ADEN = 0 */
    while (ADC1->CR & ADC_CR_ADCAL) {
    }
    ADC1->CFGR1 = 0;                            /* 12 bit, right, single */
    ADC1->SMPR  = 7u;                           /* longest sampling time */
    ADC1_COMMON->CCR |= ADC_CCR_VREFEN;
    ADC1->ISR = ADC_ISR_ADRDY;
    do {
        ADC1->CR |= ADC_CR_ADEN;
    } while ((ADC1->ISR & ADC_ISR_ADRDY) == 0u);
}

static uint32_t adc_read_avg(uint32_t ch)
{
    uint32_t sum = 0;
    ADC1->CHSELR = 1u << ch;
    for (uint32_t i = 0; i < N_AVG; i++) {
        ADC1->CR |= ADC_CR_ADSTART;
        while ((ADC1->ISR & ADC_ISR_EOC) == 0u) {
        }
        sum += ADC1->DR;
    }
    return (sum + N_AVG / 2u) / N_AVG;
}

/* supply / drain voltage in mV from the pin mV (fit, see header) */
static uint32_t supply_mv(uint32_t pin_mv)
{
    return (pin_mv * 109658u + 5000u) / 10000u + 100u;
}

/* motor current in mA: I = mV / 0.110 Ohm */
static uint32_t motor_ma(uint32_t pin_mv)
{
    return (pin_mv * 100u + 5u) / 11u;
}

static uint16_t clamp16(uint32_t v)
{
    return (v > 0xFFFFu) ? 0xFFFFu : (uint16_t)v;
}

static void measure(void)
{
    static const uint8_t ch[3] = {0u, 1u, 5u};
    const uint32_t vref_raw = adc_read_avg(ADC_CH_VREFINT);
    g_vdda_mv = (g_vcal_ok && vref_raw != 0u)
              ? (VREFINT_CAL_MV * g_vcal + vref_raw / 2u) / vref_raw : 0u;
    for (int i = 0; i < 3; i++) {
        const uint32_t raw = adc_read_avg(ch[i]);
        g_pin_mv[i] = g_vdda_mv ? (raw * g_vdda_mv + 2047u) / 4095u : 0u;
    }
    if (g_vdda_mv) {
        g_sup_mv   = clamp16(supply_mv(g_pin_mv[0]));
        g_drain_mv = clamp16(supply_mv(g_pin_mv[1]));
        g_cur_ma   = clamp16(motor_ma(g_pin_mv[2]));
    } else {                                    /* no VDDA: values invalid */
        g_sup_mv = g_drain_mv = g_cur_ma = 0xFFFFu;
    }
}

/* ---------------------------------------------------------- serial link
 *
 * USART1, PA2 TX / PA3 RX (both normal), AF1. RX by interrupt into a ring
 * with the arrival time (ms, 16 bit) of every byte.
 */

#define LINK_BAUD        19200u
#define LINK_TIMEOUT_MS  500u
#define LINK_GAP_MS      3u          /* resync if a request pauses longer */
#define RX_RING          32u         /* power of 2 */

#define PKT_START_REQ    0xA5u
#define PKT_START_RSP    0x5Au
#define CMD_SET          0x01u
#define CMD_GET          0x02u
#define FLAG_TIMEOUT     0x01u
#define FLAG_REJECTED    0x02u
#define RSP_LEN          14u

typedef struct {
    uint8_t  b;
    uint16_t t;
} rx_ent_t;

static volatile rx_ent_t g_rx[RX_RING];
static volatile uint32_t g_rx_w, g_rx_r;
static volatile uint32_t g_err_fe, g_err_ne, g_err_ore, g_rx_drop;

static uint32_t g_last_valid_ms;
static int      g_timeout_flag;
static uint16_t g_req_ok;
static uint32_t g_crc_err, g_bad_cmd, g_timeouts, g_rejected;
static uint8_t  g_last_req[5];
static uint32_t g_last_req_len;
static int      g_link_seen;          /* 1: at least one valid request */

void USART1_IRQHandler(void)
{
    const uint32_t isr = USART1->ISR;
    if (isr & USART_ISR_FE) {
        g_err_fe++;
    }
    if (isr & USART_ISR_NE) {
        g_err_ne++;
    }
    if (isr & USART_ISR_ORE) {
        g_err_ore++;
    }
    USART1->ICR = USART_ICR_FECF | USART_ICR_NCF | USART_ICR_ORECF;
    if (isr & USART_ISR_RXNE) {
        const uint8_t c = (uint8_t)USART1->RDR;
        const uint32_t next = (g_rx_w + 1u) & (RX_RING - 1u);
        if (next != g_rx_r) {
            g_rx[g_rx_w].b = c;
            g_rx[g_rx_w].t = (uint16_t)g_ms;
            g_rx_w = next;
        } else {
            g_rx_drop++;
        }
    }
}

static void link_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    USART1->CR1 = 0;
    USART1->BRR = (SystemCoreClock + LINK_BAUD / 2u) / LINK_BAUD;
    USART1->CR2 = 0;                   /* TX normal: pin high at idle */
    USART1->CR3 = 0;
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;
    /* pins to the USART only now: the idle TX pin is already HIGH, so the
     * wire is not pulled down */
    gpio_af(2u, 1u);                                   /* PA2 USART1_TX */
    gpio_af(3u, 1u);                                   /* PA3 USART1_RX */
    GPIOA->PUPDR &= ~((3u << 4) | (3u << 6));
    NVIC_EnableIRQ(USART1_IRQn);
}

static int rx_get(uint8_t *b, uint16_t *t)
{
    if (g_rx_r == g_rx_w) {
        return 0;
    }
    *b = g_rx[g_rx_r].b;
    *t = g_rx[g_rx_r].t;
    g_rx_r = (g_rx_r + 1u) & (RX_RING - 1u);
    return 1;
}

/* CRC-8, poly 0x07, init 0x00, no reflection, no final XOR (CRC-8/SMBUS) */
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

/* sends with the receiver OFF (no echo), then turns it back on */
static void link_send(const uint8_t *p, uint32_t n)
{
    USART1->CR1 &= ~USART_CR1_RE;
    for (uint32_t i = 0; i < n; i++) {
        while ((USART1->ISR & USART_ISR_TXE) == 0u) {
        }
        USART1->TDR = p[i];
    }
    while ((USART1->ISR & USART_ISR_TC) == 0u) {
    }
    USART1->ICR = USART_ICR_FECF | USART_ICR_NCF | USART_ICR_ORECF;
    USART1->CR1 |= USART_CR1_RE;
}

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void link_handle(const uint8_t *req, uint32_t len)
{
    uint8_t flags = 0u;

    g_last_valid_ms = g_ms;
    g_link_seen = 1;
    g_req_ok++;
    for (uint32_t i = 0; i < len && i < sizeof(g_last_req); i++) {
        g_last_req[i] = req[i];
    }
    g_last_req_len = len;

    if (req[1] == CMD_SET) {
        if (req[2] <= 100u && req[3] <= 100u) {
            outputs_set(req[2], req[3]);
            g_timeout_flag = 0;
        } else {
            flags |= FLAG_REJECTED;
            g_rejected++;
        }
    }
    if (g_timeout_flag) {
        flags |= FLAG_TIMEOUT;
    }

    uint8_t r[RSP_LEN];
    r[0] = PKT_START_RSP;
    r[1] = (uint8_t)(req[1] | 0x80u);
    r[2] = flags;
    r[3] = (uint8_t)g_motor_pct;
    r[4] = (uint8_t)g_led_pct;
    put_u16(&r[5], g_sup_mv);
    put_u16(&r[7], g_drain_mv);
    put_u16(&r[9], g_cur_ma);
    put_u16(&r[11], g_req_ok);
    r[13] = crc8(&r[1], 12u);
    link_send(r, RSP_LEN);
}

static void link_poll(void)
{
    static uint8_t  pk[5];
    static uint32_t pk_n;
    static uint32_t pk_len;
    static uint16_t pk_t;
    uint8_t  b;
    uint16_t t;

    while (rx_get(&b, &t)) {
        if (pk_n > 0u && (uint16_t)(t - pk_t) > LINK_GAP_MS) {
            pk_n = 0u;                                 /* pause: resync */
        }
        pk_t = t;
        if (pk_n == 0u) {
            if (b == PKT_START_REQ) {
                pk[pk_n++] = b;
            }
            continue;
        }
        pk[pk_n++] = b;
        if (pk_n == 2u) {
            pk_len = (b == CMD_SET) ? 5u : (b == CMD_GET) ? 3u : 0u;
            if (pk_len == 0u) {
                g_bad_cmd++;
                pk_n = 0u;
            }
            continue;
        }
        if (pk_n == pk_len) {
            if (crc8(&pk[1], pk_len - 2u) == pk[pk_len - 1u]) {
                link_handle(pk, pk_len);
            } else {
                g_crc_err++;
            }
            pk_n = 0u;
        }
    }

    if ((g_ms - g_last_valid_ms) >= LINK_TIMEOUT_MS
        && (g_motor_pct != 0u || g_led_pct != 0u)) {
        outputs_set(0u, 0u);                           /* safety stop */
        g_timeout_flag = 1;
        g_timeouts++;
    }
}

/* "echotest": 6 bytes on the wire with the receiver ON, compare the echo.
 * Polled, RX interrupt off meanwhile so nothing reaches the parser. */
static const uint8_t k_echo[6] = {0x55u, 0xAAu, 0x00u, 0xFFu, 0x0Fu, 0xF0u};
static uint8_t  g_echo_rx[6];
static uint8_t  g_echo_got[6];
static int      g_echo_done;
static uint32_t g_echo_wire_before;

static void echo_test(void)
{
    g_echo_wire_before = (GPIOA->IDR >> 3) & 1u;
    USART1->CR1 &= ~USART_CR1_RXNEIE;
    (void)USART1->RDR;
    USART1->ICR = USART_ICR_FECF | USART_ICR_NCF | USART_ICR_ORECF;
    for (int i = 0; i < 6; i++) {
        g_echo_got[i] = 0u;
        while ((USART1->ISR & USART_ISR_TXE) == 0u) {
        }
        USART1->TDR = k_echo[i];
        const uint32_t t0 = g_ms;
        while ((g_ms - t0) < 3u) {
            if (USART1->ISR & USART_ISR_RXNE) {
                g_echo_rx[i] = (uint8_t)USART1->RDR;
                g_echo_got[i] = 1u;
                break;
            }
        }
    }
    while ((USART1->ISR & USART_ISR_TC) == 0u) {
    }
    USART1->ICR = USART_ICR_FECF | USART_ICR_NCF | USART_ICR_ORECF;
    USART1->CR1 |= USART_CR1_RXNEIE;
    g_echo_done = 1;
}

/* -------------------------------------------------------------- screen */

static void draw(void)
{
    term_puts(ESC_HOME "Brush board - serial link v1   t=");
    term_put_u32w(g_ms / 1000u, 6);
    term_puts(" s" EOL);
    term_puts(" VDDA ");
    term_put_u32w(g_vdda_mv, 4);
    term_puts(" mV" EOL EOL);

    term_puts(" supply  ");
    put_volts(g_sup_mv);
    term_puts("   (pin 6 ");
    term_put_u32w(g_pin_mv[0], 4);
    term_puts(" mV)" EOL " drain   ");
    put_volts(g_drain_mv);
    term_puts("   (pin 7 ");
    term_put_u32w(g_pin_mv[1], 4);
    term_puts(" mV)" EOL " current ");
    term_put_u32w(g_cur_ma, 5);
    term_puts(" mA   (pin 11 ");
    term_put_u32w(g_pin_mv[2], 4);
    term_puts(" mV)" EOL EOL);

    term_puts(" motor ");
    term_put_u32w(g_motor_pct, 3);
    term_puts(" % (5 kHz)   LED ");
    term_put_u32w(g_led_pct, 3);
    term_puts(" % (10 kHz)" EOL EOL);

    term_puts(" link 19200 8N1, wire (pin 9) now ");
    term_putc((char)('0' + ((GPIOA->IDR >> 3) & 1u)));
    term_puts(EOL "  valid requests ");
    term_put_u32w(g_req_ok, 0);
    term_puts("   last ");
    if (g_link_seen) {
        term_put_u32w(g_ms - g_last_valid_ms, 0);
        term_puts(" ms ago:");
        for (uint32_t i = 0; i < g_last_req_len; i++) {
            term_putc(' ');
            put_hex8(g_last_req[i]);
        }
    } else {
        term_puts("never");
    }
    term_puts(EOL "  CRC err ");
    term_put_u32w(g_crc_err, 0);
    term_puts("  bad cmd ");
    term_put_u32w(g_bad_cmd, 0);
    term_puts("  rejected ");
    term_put_u32w(g_rejected, 0);
    term_puts("  timeouts ");
    term_put_u32w(g_timeouts, 0);
    term_puts(g_timeout_flag ? " (outputs zeroed)" : "");
    term_puts(EOL "  UART framing ");
    term_put_u32w(g_err_fe, 0);
    term_puts("  noise ");
    term_put_u32w(g_err_ne, 0);
    term_puts("  overrun ");
    term_put_u32w(g_err_ore, 0);
    term_puts("  ring drop ");
    term_put_u32w(g_rx_drop, 0);
    term_puts(EOL EOL);

    term_puts(" echotest: ");
    if (!g_echo_done) {
        term_puts("not run");
    } else {
        int ok = 0;
        for (int i = 0; i < 6; i++) {
            ok += (g_echo_got[i] && g_echo_rx[i] == k_echo[i]);
        }
        term_put_u32w((uint32_t)ok, 0);
        term_puts("/6 ok, wire before ");
        term_putc((char)('0' + g_echo_wire_before));
        term_puts(", sent/recv:");
        for (int i = 0; i < 6; i++) {
            term_putc(' ');
            put_hex8(k_echo[i]);
            term_putc('/');
            if (g_echo_got[i]) {
                put_hex8(g_echo_rx[i]);
            } else {
                term_puts("--");
            }
        }
    }
    term_puts(EOL " RTT commands: echotest" ESC_CLRDN);
}

/* ---------------------------------------------------------------- main */

int main(void)
{
    SystemCoreClockUpdate();
    SysTick_Config(SystemCoreClock / 1000u);
    pins_init();                  /* pins 10 and 13 LOW right away */

    rtt_init();
    adc_init();
    pwm_init();                   /* PWM at 0 % */

    g_vcal = *VREFINT_CAL_ADDR;
    /* loose guard: rejects only absurd values (0xFFFF, 0) */
    g_vcal_ok = (g_vcal > 1000u) && (g_vcal < 2000u);
    measure();

    link_init();
    term_puts(ESC_CLS);

    uint32_t t_meas = g_ms;
    uint32_t t_draw = g_ms;
    char     line[LINE_MAX + 1];
    uint32_t len = 0;

    for (;;) {
        link_poll();

        if ((g_ms - t_meas) >= MEASURE_MS) {
            t_meas = g_ms;
            measure();
            link_poll();
        }

        char c;
        while (rtt_get(&c)) {
            if (c == '\r' || c == '\n') {
                line[len] = '\0';
                if (len == 8u && line[0] == 'e' && line[1] == 'c' && line[2] == 'h'
                    && line[3] == 'o' && line[4] == 't' && line[5] == 'e'
                    && line[6] == 's' && line[7] == 't') {
                    echo_test();
                }
                len = 0;
            } else if (c >= ' ' && c <= '~' && len < LINE_MAX) {
                line[len++] = c;
            }
        }

        if ((g_ms - t_draw) >= REFRESH_MS) {
            t_draw = g_ms;
            draw();
        }
    }
}
