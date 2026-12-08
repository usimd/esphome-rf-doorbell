#include "xtea.h"

static uint32_t load_be(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static void store_be(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

void xtea_encrypt(uint8_t block[8], const uint8_t key[16])
{
    uint32_t v0 = load_be(block), v1 = load_be(block + 4), sum = 0;
    for (uint8_t i = 0; i < 32; i++) {
        v0 += (((v1 << 4) ^ (v1 >> 5)) + v1) ^ (sum + load_be(key + 4 * ((uint8_t)sum & 3)));
        sum += 0x9E3779B9UL;
        v1 += (((v0 << 4) ^ (v0 >> 5)) + v0) ^ (sum + load_be(key + 4 * ((uint8_t)(sum >> 11) & 3)));
    }
    store_be(block, v0);
    store_be(block + 4, v1);
}
