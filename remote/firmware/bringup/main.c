// Keyfob bring-up: probes RFM95W over bit-banged SPI, logs results, boots and button presses to two alternating HEF rows (0x7E0/0x7F0).
#pragma config FOSC = INTOSC, WDTE = OFF, PWRTE = ON, MCLRE = OFF, CP = OFF, BOREN = ON, CLKOUTEN = OFF
#pragma config WRT = OFF, STVREN = ON, BORV = LO, LPBOR = OFF, LVP = OFF

#include <xc.h>
#include <stdint.h>

#define _XTAL_FREQ 4000000UL
#define MOSI LATAbits.LATA0
#define SCK  LATAbits.LATA1
#define NSS  LATAbits.LATA2
#define BTN  PORTAbits.RA3
#define MISO PORTAbits.RA5

#define ROW_A 0x7E0
#define ROW_B 0x7F0
enum { L_MAGIC, L_SEQ, L_VERSION, L_OPMODE, L_SYNC, L_BOOTS, L_PRESSES, L_LEN };

static uint8_t rec[L_LEN];
static uint16_t row;

static uint8_t spi_xfer(uint8_t out)
{
    uint8_t in = 0;
    for (uint8_t i = 0; i < 8; i++) {
        MOSI = (out & 0x80) ? 1 : 0;
        out <<= 1;
        SCK = 1;
        in = (uint8_t)((in << 1) | MISO);
        SCK = 0;
    }
    return in;
}

static uint8_t rf_read(uint8_t reg)
{
    NSS = 0;
    spi_xfer(reg & 0x7F);
    uint8_t v = spi_xfer(0);
    NSS = 1;
    return v;
}

static void rf_write(uint8_t reg, uint8_t v)
{
    NSS = 0;
    spi_xfer(reg | 0x80);
    spi_xfer(v);
    NSS = 1;
}

static void nvm_go(void)
{
    PMCON2 = 0x55;
    PMCON2 = 0xAA;
    PMCON1bits.WR = 1;
    NOP();
    NOP();
}

static uint8_t flash_read(uint16_t a)
{
    PMCON1bits.CFGS = 0;
    PMADRH = (uint8_t)(a >> 8);
    PMADRL = (uint8_t)a;
    PMCON1bits.RD = 1;
    NOP();
    NOP();
    return PMDATH ? 0xFF : PMDATL;
}

static uint8_t row_load(uint16_t a, uint8_t *dst)
{
    for (uint8_t i = 0; i < L_LEN; i++)
        dst[i] = flash_read(a + i);
    return dst[L_MAGIC] == 0xA5;
}

static void log_flush(void)
{
    row = row == ROW_A ? ROW_B : ROW_A;
    rec[L_SEQ]++;
    INTCONbits.GIE = 0;
    PMCON1bits.CFGS = 0;
    PMADRH = (uint8_t)(row >> 8);
    PMADRL = (uint8_t)row;
    PMCON1bits.FREE = 1;
    PMCON1bits.WREN = 1;
    nvm_go();
    PMCON1bits.LWLO = 1;
    for (uint8_t i = 0; i < 16; i++) {
        PMADRL = (uint8_t)(row + i);
        PMDATH = 0;
        PMDATL = i < L_LEN ? rec[i] : 0xFF;
        if (i == 15)
            PMCON1bits.LWLO = 0;
        nvm_go();
    }
    PMCON1bits.WREN = 0;
}

void main(void)
{
    OSCCON = 0b01101000;
    ANSELA = 0;
    LATA = 0b000100;
    TRISA = 0b111000;
    WPUA = 0b001000;
    OPTION_REGbits.nWPUEN = 0;

    __delay_ms(20);

    uint8_t b[L_LEN];
    uint8_t va = row_load(ROW_A, rec), vb = row_load(ROW_B, b);
    if (vb && (!va || (int8_t)(b[L_SEQ] - rec[L_SEQ]) > 0)) {
        for (uint8_t i = 0; i < L_LEN; i++)
            rec[i] = b[i];
        row = ROW_B;
    } else if (va) {
        row = ROW_A;
    } else {
        for (uint8_t i = 0; i < L_LEN; i++)
            rec[i] = 0;
        row = ROW_B;
    }
    rec[L_MAGIC] = 0xA5;
    rec[L_BOOTS]++;
    rec[L_VERSION] = rf_read(0x42);
    rf_write(0x01, 0x00);
    __delay_ms(10);
    rf_write(0x01, 0x80);
    __delay_ms(10);
    rec[L_OPMODE] = rf_read(0x01);
    rf_write(0x39, 0x5A);
    rec[L_SYNC] = rf_read(0x39);
    log_flush();

    uint8_t prev = BTN;
    for (;;) {
        uint8_t now = BTN;
        if (prev && !now) {
            __delay_ms(20);
            if (!BTN) {
                rec[L_PRESSES]++;
                log_flush();
            }
        }
        prev = now;
        __delay_ms(5);
    }
}
