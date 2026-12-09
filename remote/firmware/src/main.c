// Keyfob firmware: sleeps until SW1, sends one authenticated LoRa packet, sleeps again.
#pragma config FOSC = INTOSC, WDTE = SWDTEN, PWRTE = ON, MCLRE = OFF, CP = OFF, BOREN = NSLEEP, CLKOUTEN = OFF
#pragma config WRT = OFF, STVREN = ON, BORV = LO, LPBOR = OFF, LVP = OFF

#include <stdint.h>
#include "board.h"
#include "hef.h"
#include "packet.h"
#include "sx1276.h"

#define CTR_BLOCK 16
#define WDT_256MS (0x08 << 1)
#define TX_TIMEOUT_TICKS 8

static uint8_t id[4];
static uint8_t key[16];
static uint32_t ctr, limit;
static uint8_t jrow;

static void io_init(void)
{
    OSCCON = 0b01101000;
    ANSELA = 0;
    LATA = 0b000100;
    TRISA = 0b111000;
    WPUA = 0b100000;
    OPTION_REGbits.nWPUEN = 0;
    WDTCON = WDT_256MS;
    INTCON = 0;
    INTCONbits.IOCIE = 1;
}

static uint8_t prov_load(void)
{
    if (hef_read(HEF_PROV) != PROV_MAGIC)
        return 0;
    for (uint8_t i = 0; i < 4; i++)
        id[i] = hef_read(HEF_PROV + 1 + i);
    for (uint8_t i = 0; i < 16; i++)
        key[i] = hef_read(HEF_PROV + 5 + i);
    return 1;
}

static uint8_t journal_chk(const uint8_t b[4])
{
    return (uint8_t)(0x5A ^ b[0] ^ b[1] ^ b[2] ^ b[3]);
}

static void journal_scan(void)
{
    uint8_t found = 0;
    limit = 0;
    jrow = HEF_ROWS - 1;
    for (uint8_t r = 0; r < HEF_ROWS; r++) {
        uint16_t a = HEF_JOURNAL + (uint16_t)r * HEF_ROW_SIZE;
        uint8_t b[4];
        if (hef_read(a) != JOURNAL_MAGIC)
            continue;
        for (uint8_t i = 0; i < 4; i++)
            b[i] = hef_read(a + 1 + i);
        if (hef_read(a + 5) != journal_chk(b))
            continue;
        uint32_t v = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3];
        if (!found || v > limit) {
            limit = v;
            jrow = r;
            found = 1;
        }
    }
    ctr = limit;
}

static void journal_reserve(void)
{
    uint8_t row[HEF_ROW_SIZE];
    for (uint8_t i = 0; i < HEF_ROW_SIZE; i++)
        row[i] = 0xFF;
    limit += CTR_BLOCK;
    row[0] = JOURNAL_MAGIC;
    row[1] = (uint8_t)(limit >> 24);
    row[2] = (uint8_t)(limit >> 16);
    row[3] = (uint8_t)(limit >> 8);
    row[4] = (uint8_t)limit;
    row[5] = journal_chk(row + 1);
    jrow = (uint8_t)((jrow + 1) % HEF_ROWS);
    hef_row_write(HEF_JOURNAL + (uint16_t)jrow * HEF_ROW_SIZE, row);
}

static uint8_t vdd_raw(void)
{
    FVRCON = 0x81;
    while (!FVRCONbits.FVRRDY)
        ;
    ADCON1 = 0b00010000;
    ADCON0 = (0x1F << 2) | 1;
    __delay_us(20);
    ADCON0bits.GO = 1;
    while (ADCON0bits.GO)
        ;
    uint8_t v = ADRESH;
    ADCON0 = 0;
    FVRCON = 0;
    return v;
}

static void sleep_until(uint8_t rise, uint8_t fall)
{
    IOCAP = rise;
    IOCAN = fall;
    IOCAF = 0;
}

static void send_press(void)
{
    uint8_t pkt[PKT_LEN];

    if (ctr >= limit)
        journal_reserve();
    packet_build(pkt, PKT_HDR_KEYFOB, id, ctr, CMD_PRESS, vdd_raw(), key);
    ctr++;

    rf_load(pkt, PKT_LEN);
    sleep_until(MASK_DIO0, 0);
    WDTCON = WDT_256MS | 1;
    rf_tx();
    for (uint8_t n = 0; n < TX_TIMEOUT_TICKS && !PIN_DIO0; n++) {
        CLRWDT();
        SLEEP();
        NOP();
    }
    WDTCON = WDT_256MS;
    rf_sleep();
}

void main(void)
{
    io_init();
    __delay_ms(15);

    uint8_t ok = rf_init() & prov_load();
    journal_scan();

    // Programmer holds RA3 (MCLR/VPP) low while powering: arm only after release.
    sleep_until(MASK_BTN, 0);
    while (!PIN_BTN) {
        SLEEP();
        NOP();
        IOCAF = 0;
    }

    for (;;) {
        if (!ok) {
            sleep_until(0, 0);
            SLEEP();
            continue;
        }

        sleep_until(0, MASK_BTN);
        if (PIN_BTN) {
            SLEEP();
            NOP();
        }
        __delay_ms(10);
        if (!PIN_BTN)
            send_press();

        sleep_until(MASK_BTN, 0);
        while (!PIN_BTN) {
            SLEEP();
            NOP();
            IOCAF = 0;
        }
        __delay_ms(10);
    }
}
