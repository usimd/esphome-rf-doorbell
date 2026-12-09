#include "board.h"
#include "hef.h"

uint8_t hef_read(uint16_t addr)
{
    PMCON1bits.CFGS = 0;
    PMADRH = (uint8_t)(addr >> 8);
    PMADRL = (uint8_t)addr;
    PMCON1bits.RD = 1;
    NOP();
    NOP();
    return PMDATH ? 0xFF : PMDATL;
}

static void unlock_and_go(void)
{
    PMCON2 = 0x55;
    PMCON2 = 0xAA;
    PMCON1bits.WR = 1;
    NOP();
    NOP();
}

void hef_row_write(uint16_t addr, const uint8_t data[HEF_ROW_SIZE])
{
    INTCONbits.GIE = 0;
    PMCON1bits.CFGS = 0;
    PMADRH = (uint8_t)(addr >> 8);
    PMADRL = (uint8_t)addr;
    PMCON1bits.FREE = 1;
    PMCON1bits.WREN = 1;
    unlock_and_go();
    PMCON1bits.FREE = 0;
    PMCON1bits.LWLO = 1;
    for (uint8_t i = 0; i < HEF_ROW_SIZE; i++) {
        PMADRL = (uint8_t)(addr + i);
        PMDATH = 0;
        PMDATL = data[i];
        if (i == HEF_ROW_SIZE - 1)
            PMCON1bits.LWLO = 0;
        unlock_and_go();
    }
    PMCON1bits.WREN = 0;
}
