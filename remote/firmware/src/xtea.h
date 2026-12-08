#ifndef XTEA_H
#define XTEA_H

#include <stdint.h>

void xtea_encrypt(uint8_t block[8], const uint8_t key[16]);

#endif
