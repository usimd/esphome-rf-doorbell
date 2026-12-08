// Minimal TX-only SX1276 LoRa driver (registers per SX1276 datasheet rev 7), bit-banged SPI mode 0.
#include "board.h"
#include "packet.h"
#include "sx1276.h"

#define REG_FIFO       0x00
#define REG_OPMODE     0x01
#define REG_FIFO_PTR   0x0D
#define REG_IRQ_FLAGS  0x12
#define REG_VERSION    0x42

#define MODE_FSK_SLEEP 0x00
#define MODE_SLEEP     0x80
#define MODE_STDBY     0x81
#define MODE_TX        0x83

static const uint8_t cfg[][2] = {
    {0x06, 0xD9}, {0x07, 0x13}, {0x08, 0x33}, // 868.3 MHz
    {0x09, 0x88},                             // PA_BOOST, +10 dBm
    {0x0E, 0x00},                             // FIFO TX base
    {0x1D, 0x72},                             // BW125, CR4/5, explicit header
    {0x1E, 0x94},                             // SF9, CRC on
    {0x26, 0x04},                             // AGC auto, LDRO off
    {0x20, 0x00}, {0x21, 136},                // preamble symbols
    {0x22, PKT_LEN},
    {0x39, 0x12},                             // sync word
    {0x40, 0x40},                             // DIO0 = TxDone
};

static uint8_t xfer(uint8_t out)
{
    uint8_t in = 0;
    for (uint8_t i = 0; i < 8; i++) {
        PIN_MOSI = (out & 0x80) ? 1 : 0;
        out <<= 1;
        PIN_SCK = 1;
        in = (uint8_t)((in << 1) | PIN_MISO);
        PIN_SCK = 0;
    }
    return in;
}

static uint8_t reg_read(uint8_t reg)
{
    PIN_NSS = 0;
    xfer(reg & 0x7F);
    uint8_t v = xfer(0);
    PIN_NSS = 1;
    return v;
}

static void reg_write(uint8_t reg, uint8_t v)
{
    PIN_NSS = 0;
    xfer(reg | 0x80);
    xfer(v);
    PIN_NSS = 1;
}

uint8_t rf_init(void)
{
    if (reg_read(REG_VERSION) != 0x12)
        return 0;
    reg_write(REG_OPMODE, MODE_FSK_SLEEP);
    __delay_ms(10);
    reg_write(REG_OPMODE, MODE_SLEEP);
    __delay_ms(10);
    for (uint8_t i = 0; i < sizeof cfg / sizeof cfg[0]; i++)
        reg_write(cfg[i][0], cfg[i][1]);
    return reg_read(REG_OPMODE) == MODE_SLEEP;
}

void rf_load(const uint8_t *buf, uint8_t len)
{
    reg_write(REG_OPMODE, MODE_STDBY);
    __delay_us(500);
    reg_write(REG_FIFO_PTR, 0x00);
    PIN_NSS = 0;
    xfer(REG_FIFO | 0x80);
    while (len--)
        xfer(*buf++);
    PIN_NSS = 1;
    reg_write(REG_IRQ_FLAGS, 0xFF);
}

void rf_tx(void)
{
    reg_write(REG_OPMODE, MODE_TX);
}

void rf_sleep(void)
{
    reg_write(REG_IRQ_FLAGS, 0xFF);
    reg_write(REG_OPMODE, MODE_SLEEP);
}
