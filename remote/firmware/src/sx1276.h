#ifndef SX1276_H
#define SX1276_H

#include <stdint.h>

uint8_t rf_init(void);
void rf_load(const uint8_t *buf, uint8_t len);
void rf_tx(void);
void rf_sleep(void);

#endif
