/*
 * LoRa-???? UART <-> ???? ??? SAM R34 Xplained Pro (??? lora_terminal.py).
 * UART: EDBG Virtual COM, 115200 8N1 (SERCOM0: PA04 TX, PA05 RX)
 * ?????: ?????????? SX1276 (SERCOM4), ???????? ????? RFO_HF, ?? +14 dBm
 * LED0 (??????) - ????????, LED1 (???????) - ????????? ?????
 */
#include <xc.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define F_CPU_HZ   4000000UL          /* OSC16M ????? ???????? */
#define BAUD       115200UL
#define STX        0x02
#define LINE_MAX   200

#define LED0       (1u << 19)         /* PA19, ???????? 0 */
#define LED1       (1u << 18)         /* PA18, ???????? 0 */
#define TCXO_PWR   (1u << 9)          /* PA09 */
#define RF_SW      (1u << 13)         /* PA13: 1 = RX ??? TX ????? RFO_HF */
#define RF_RST     (1u << 15)         /* PB15 */
#define RF_CS      (1u << 31)         /* PB31 */

/* ------------------------------------------------ ??? */
static volatile uint32_t ms;
void SysTick_Handler(void) { ms++; }
static void delay_ms(uint32_t d) { uint32_t t = ms; while (ms - t <= d); }

/* ------------------------------------------------ UART */
static volatile uint8_t rxb[1024];
static volatile uint16_t rx_head, rx_tail;

void SERCOM0_Handler(void)
{
    if (SERCOM0_REGS->USART_INT.SERCOM_INTFLAG & SERCOM_USART_INT_INTFLAG_RXC_Msk) {
        SERCOM0_REGS->USART_INT.SERCOM_STATUS = SERCOM0_REGS->USART_INT.SERCOM_STATUS;
        uint8_t c = (uint8_t)SERCOM0_REGS->USART_INT.SERCOM_DATA;
        uint16_t n = (rx_head + 1) % sizeof rxb;
        if (n != rx_tail) { rxb[rx_head] = c; rx_head = n; }
    }
}

static void uart_init(void)
{
    MCLK_REGS->MCLK_APBCMASK |= MCLK_APBCMASK_SERCOM0_Msk;
    GCLK_REGS->GCLK_PCHCTRL[18] = GCLK_PCHCTRL_GEN(0) | GCLK_PCHCTRL_CHEN_Msk;
    while (!(GCLK_REGS->GCLK_PCHCTRL[18] & GCLK_PCHCTRL_CHEN_Msk));

    PORT_REGS->GROUP[0].PORT_PINCFG[4] = PORT_PINCFG_PMUXEN_Msk;
    PORT_REGS->GROUP[0].PORT_PINCFG[5] = PORT_PINCFG_PMUXEN_Msk;
    PORT_REGS->GROUP[0].PORT_PMUX[2] = 0x33;                 /* ??????? D */

    SERCOM0_REGS->USART_INT.SERCOM_CTRLA = SERCOM_USART_INT_CTRLA_MODE(1) |
        SERCOM_USART_INT_CTRLA_RXPO(1) | SERCOM_USART_INT_CTRLA_TXPO(0) |
        SERCOM_USART_INT_CTRLA_DORD_Msk;
    SERCOM0_REGS->USART_INT.SERCOM_BAUD =
        (uint16_t)(65536UL - (65536ULL * 16 * BAUD) / F_CPU_HZ);
    SERCOM0_REGS->USART_INT.SERCOM_CTRLB =
        SERCOM_USART_INT_CTRLB_RXEN_Msk | SERCOM_USART_INT_CTRLB_TXEN_Msk;
    while (SERCOM0_REGS->USART_INT.SERCOM_SYNCBUSY);
    SERCOM0_REGS->USART_INT.SERCOM_INTENSET = SERCOM_USART_INT_INTENSET_RXC_Msk;
    SERCOM0_REGS->USART_INT.SERCOM_CTRLA |= SERCOM_USART_INT_CTRLA_ENABLE_Msk;
    while (SERCOM0_REGS->USART_INT.SERCOM_SYNCBUSY);
    NVIC_EnableIRQ(SERCOM0_IRQn);
}

static void uart_write(const void *p, size_t n)
{
    const uint8_t *s = p;
    while (n--) {
        while (!(SERCOM0_REGS->USART_INT.SERCOM_INTFLAG & SERCOM_USART_INT_INTFLAG_DRE_Msk));
        SERCOM0_REGS->USART_INT.SERCOM_DATA = *s++;
    }
}

/* ????????? ?????: STX + text + \n */
static void reply(const char *text)
{
    uint8_t stx = STX;
    uart_write(&stx, 1);
    uart_write(text, strlen(text));
    uart_write("\n", 1);
}

/* ------------------------------------------------ SPI ?? SX1276 */
static void spi_init(void)
{
    MCLK_REGS->MCLK_APBCMASK |= MCLK_APBCMASK_SERCOM4_Msk;
    GCLK_REGS->GCLK_PCHCTRL[22] = GCLK_PCHCTRL_GEN(0) | GCLK_PCHCTRL_CHEN_Msk;
    while (!(GCLK_REGS->GCLK_PCHCTRL[22] & GCLK_PCHCTRL_CHEN_Msk));

    PORT_REGS->GROUP[2].PORT_PINCFG[18] = PORT_PINCFG_PMUXEN_Msk;   /* SCK  PC18 */
    PORT_REGS->GROUP[2].PORT_PINCFG[19] = PORT_PINCFG_PMUXEN_Msk;   /* MISO PC19 */
    PORT_REGS->GROUP[2].PORT_PMUX[9] = 0x55;                        /* ??????? F */
    PORT_REGS->GROUP[1].PORT_PINCFG[30] = PORT_PINCFG_PMUXEN_Msk;   /* MOSI PB30 */
    PORT_REGS->GROUP[1].PORT_PMUX[15] = 0x05;

    SERCOM4_REGS->SPIM.SERCOM_CTRLB = SERCOM_SPIM_CTRLB_RXEN_Msk;
    while (SERCOM4_REGS->SPIM.SERCOM_SYNCBUSY);
    SERCOM4_REGS->SPIM.SERCOM_BAUD = 0;                             /* 2 ??? */
    SERCOM4_REGS->SPIM.SERCOM_CTRLA = SERCOM_SPIM_CTRLA_MODE(3) |
        SERCOM_SPIM_CTRLA_DOPO(1) | SERCOM_SPIM_CTRLA_DIPO(0) |
        SERCOM_SPIM_CTRLA_ENABLE_Msk;
    while (SERCOM4_REGS->SPIM.SERCOM_SYNCBUSY);
}

static uint8_t spi_xfer(uint8_t v)
{
    while (!(SERCOM4_REGS->SPIM.SERCOM_INTFLAG & SERCOM_SPIM_INTFLAG_DRE_Msk));
    SERCOM4_REGS->SPIM.SERCOM_DATA = v;
    while (!(SERCOM4_REGS->SPIM.SERCOM_INTFLAG & SERCOM_SPIM_INTFLAG_RXC_Msk));
    return (uint8_t)SERCOM4_REGS->SPIM.SERCOM_DATA;
}

static uint8_t rd(uint8_t reg)
{
    PORT_REGS->GROUP[1].PORT_OUTCLR = RF_CS;
    spi_xfer(reg & 0x7F);
    uint8_t v = spi_xfer(0);
    PORT_REGS->GROUP[1].PORT_OUTSET = RF_CS;
    return v;
}

static void wr(uint8_t reg, uint8_t v)
{
    PORT_REGS->GROUP[1].PORT_OUTCLR = RF_CS;
    spi_xfer(reg | 0x80);
    spi_xfer(v);
    PORT_REGS->GROUP[1].PORT_OUTSET = RF_CS;
}

/* ------------------------------------------------ SX1276 */
enum { SLEEP = 0x80, STDBY = 0x81, TX = 0x83, RXCONT = 0x85 };

typedef struct {
    uint32_t f;
    int bw, sf, cr, pwr, pre, sync, crc;
} cfg_t;

static cfg_t cfg = { 868100000UL, 0, 7, 1, 14, 8, 0x12, 1 };

static void radio_rx(void)
{
    wr(0x01, STDBY);
    wr(0x0F, 0x00);                 /* RxBaseAddr */
    wr(0x12, 0xFF);                 /* ??????? ???????? */
    wr(0x01, RXCONT);
}

static void radio_apply(void)
{
    uint32_t frf = (uint32_t)(((uint64_t)cfg.f << 19) / 32000000UL);
    /* LDRO, ???? ?????? ?????? ?? 16 ?? */
    int ldro = ((1000UL << cfg.sf) / (125000UL << cfg.bw)) > 16;

    wr(0x01, SLEEP);
    wr(0x06, frf >> 16); wr(0x07, frf >> 8); wr(0x08, frf);
    wr(0x09, cfg.pwr >= 0 ? (0x70 | cfg.pwr) : 0x03);       /* RFO_HF */
    wr(0x0C, 0x23);                                         /* LNA */
    wr(0x1D, ((cfg.bw + 7) << 4) | (cfg.cr << 1));
    wr(0x1E, (cfg.sf << 4) | (cfg.crc << 2));
    wr(0x26, (ldro << 3) | 0x04);                           /* AGC */
    wr(0x20, cfg.pre >> 8); wr(0x21, cfg.pre);
    wr(0x39, cfg.sync);
    if (cfg.bw == 2) { wr(0x36, 0x02); wr(0x3A, 0x64); }    /* errata 500 ??? */
    else             { wr(0x36, 0x03); }
    radio_rx();
}

static bool radio_init(void)
{
    PORT_REGS->GROUP[0].PORT_DIRSET = TCXO_PWR | RF_SW;
    PORT_REGS->GROUP[0].PORT_OUTSET = TCXO_PWR | RF_SW;
    PORT_REGS->GROUP[1].PORT_OUTSET = RF_CS;
    PORT_REGS->GROUP[1].PORT_DIRSET = RF_CS | RF_RST;
    spi_init();
    delay_ms(10);

    PORT_REGS->GROUP[1].PORT_OUTCLR = RF_RST;
    delay_ms(1);
    PORT_REGS->GROUP[1].PORT_OUTSET = RF_RST;
    delay_ms(10);

    if (rd(0x42) != 0x12) return false;                     /* ?????? SX1276 */
    wr(0x01, 0x00);                                         /* FSK sleep */
    wr(0x01, SLEEP);                                        /* LoRa sleep */
    wr(0x4B, rd(0x4B) | 0x10);                              /* ???? TCXO */
    radio_apply();
    return true;
}

static bool radio_send(const uint8_t *p, uint8_t n)
{
    wr(0x01, STDBY);
    wr(0x12, 0xFF);
    wr(0x0E, 0x00); wr(0x0D, 0x00);
    for (uint8_t i = 0; i < n; i++) wr(0x00, p[i]);
    wr(0x22, n);

    PORT_REGS->GROUP[0].PORT_OUTCLR = LED0;
    wr(0x01, TX);
    uint32_t t = ms;
    bool ok = true;
    while (!(rd(0x12) & 0x08)) {                            /* TxDone */
        if (ms - t > 15000) { ok = false; break; }
    }
    PORT_REGS->GROUP[0].PORT_OUTSET = LED0;
    radio_rx();
    return ok;
}

static void radio_poll(void)
{
    static uint32_t led_t;
    if (ms - led_t > 150) PORT_REGS->GROUP[0].PORT_OUTSET = LED1;

    uint8_t irq = rd(0x12);
    if (!(irq & 0x40)) return;                              /* RxDone */
    wr(0x12, 0xFF);
    if (irq & 0x20) { reply("ERR CRC"); return; }

    uint8_t n = rd(0x13);
    int snr4 = (int8_t)rd(0x19);
    int rssi = -157 + rd(0x1A);
    if (snr4 < 0) rssi += snr4 / 4;

    uint8_t pkt[255];
    wr(0x0D, rd(0x10));
    for (uint8_t i = 0; i < n; i++) {
        uint8_t c = rd(0x00);
        pkt[i] = (c == '\n' || c == '\r') ? ' ' : c;
    }

    char head[32];
    uint8_t stx = STX;
    int len = snprintf(head, sizeof head, "RX %d %d ", rssi, snr4 / 4);
    uart_write(&stx, 1);
    uart_write(head, len);
    uart_write(pkt, n);
    uart_write("\n", 1);

    PORT_REGS->GROUP[0].PORT_OUTCLR = LED1;
    led_t = ms;
}

/* ------------------------------------------------ ??????? */
static void send_cfg(void)
{
    uint32_t frf = ((uint32_t)rd(0x06) << 16) | ((uint32_t)rd(0x07) << 8) | rd(0x08);
    uint8_t m1 = rd(0x1D), m2 = rd(0x1E), pa = rd(0x09);
    char s[128];
    snprintf(s, sizeof s,
             "CFG F=%lu BW=%d SF=%d CR=%d PWR=%d PRE=%u SYNC=%u CRC=%d",
             (unsigned long)(((uint64_t)frf * 32000000UL + (1UL << 18)) >> 19),
             (m1 >> 4) - 7, m2 >> 4, (m1 >> 1) & 7,
             (pa & 0x70) ? (pa & 0x0F) : -1,
             (unsigned)((rd(0x20) << 8) | rd(0x21)), (unsigned)rd(0x39), (m2 >> 2) & 1);
    reply(s);
}

static void command(const char *s)
{
    if (!strcmp(s, "GET")) { send_cfg(); return; }

    cfg_t c;
    unsigned long f;
    if (sscanf(s, "SET F=%lu BW=%d SF=%d CR=%d PWR=%d PRE=%d SYNC=%d CRC=%d",
               &f, &c.bw, &c.sf, &c.cr, &c.pwr, &c.pre, &c.sync, &c.crc) != 8) {
        reply("ERR CMD");
        return;
    }
    if (f < 862000000UL || f > 1020000000UL || c.bw < 0 || c.bw > 2 ||
        c.sf < 7 || c.sf > 12 || c.cr < 1 || c.cr > 4 || c.pwr < -1 || c.pwr > 14 ||
        c.pre < 6 || c.pre > 65535 || c.sync < 0 || c.sync > 255 ||
        c.crc < 0 || c.crc > 1) {
        reply("ERR RANGE");
        return;
    }
    c.f = f;
    cfg = c;
    radio_apply();
    reply("OK");
}

static void uart_poll(void)
{
    static char line[LINE_MAX + 1];
    static uint16_t len;
    static bool overflow;

    while (rx_tail != rx_head) {
        char c = rxb[rx_tail];
        rx_tail = (rx_tail + 1) % sizeof rxb;

        if (c == '\r') continue;
        if (c != '\n') {
            if (len < LINE_MAX) line[len++] = c;
            else overflow = true;
            continue;
        }
        line[len] = 0;
        if (overflow)              reply("ERR LONG");
        else if (line[0] == STX)   command(line + 1);
        else if (len && !radio_send((const uint8_t *)line, len)) reply("ERR TX");
        len = 0;
        overflow = false;
        return;                    /* ??? ??????? ??????????? ???? */
    }
}

int main(void)
{
    PORT_REGS->GROUP[0].PORT_OUTSET = LED0 | LED1;
    PORT_REGS->GROUP[0].PORT_DIRSET = LED0 | LED1;
    SysTick_Config(F_CPU_HZ / 1000);
    uart_init();

    if (!radio_init()) {
        while (1) {                /* ????? ?? ?????????? */
            reply("ERR RADIO");
            PORT_REGS->GROUP[0].PORT_OUTTGL = LED0 | LED1;
            delay_ms(500);
        }
    }

    while (1) {
        radio_poll();
        uart_poll();
    }
}