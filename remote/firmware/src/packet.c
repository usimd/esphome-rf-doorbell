#include "packet.h"
#include "xtea.h"

void packet_build(uint8_t out[PKT_LEN], uint8_t hdr, const uint8_t id[4], uint32_t ctr,
                  uint8_t cmd, uint8_t data, const uint8_t key[16])
{
    uint8_t x[8];
    uint8_t i;

    out[0] = hdr;
    for (i = 0; i < 4; i++)
        out[1 + i] = id[i];
    out[5] = (uint8_t)(ctr >> 24);
    out[6] = (uint8_t)(ctr >> 16);
    out[7] = (uint8_t)(ctr >> 8);
    out[8] = (uint8_t)ctr;
    out[9] = cmd;
    out[10] = data;

    for (i = 0; i < 8; i++)
        x[i] = out[i];
    xtea_encrypt(x, key);
    for (i = 0; i < 8; i++)
        x[i] ^= i < 3 ? out[8 + i] : 0;
    xtea_encrypt(x, key);
    for (i = 0; i < 8; i++)
        out[11 + i] = x[i];
}
