#ifndef HEF_H
#define HEF_H

#include <stdint.h>

#define HEF_PROV     0x780
#define HEF_JOURNAL  0x7A0
#define HEF_ROWS     6
#define HEF_ROW_SIZE 16

#define PROV_MAGIC    0x4B
#define JOURNAL_MAGIC 0xC5

uint8_t hef_read(uint16_t addr);
void hef_row_write(uint16_t addr, const uint8_t data[HEF_ROW_SIZE]);

#endif
