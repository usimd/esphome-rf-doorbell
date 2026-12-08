#ifndef BOARD_H
#define BOARD_H

#include <xc.h>

#define _XTAL_FREQ 4000000UL

#define PIN_MOSI LATAbits.LATA0
#define PIN_SCK  LATAbits.LATA1
#define PIN_NSS  LATAbits.LATA2
#define PIN_BTN  PORTAbits.RA3
#define PIN_DIO0 PORTAbits.RA4
#define PIN_MISO PORTAbits.RA5

#define MASK_BTN  0x08
#define MASK_DIO0 0x10

#endif
