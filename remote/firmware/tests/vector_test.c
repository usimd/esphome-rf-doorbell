#include <stdio.h>
#include "packet.h"

static const uint8_t key[16] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
                                0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f};
static const uint8_t id[4] = {0xde, 0xad, 0xbe, 0xef};
static const uint32_t ctrs[] = {0, 1, 16, 0x01020304};

int main(void)
{
    uint8_t p[PKT_LEN];
    for (unsigned c = 0; c < sizeof ctrs / sizeof ctrs[0]; c++) {
        packet_build(p, PKT_HDR_KEYFOB, id, ctrs[c], CMD_PRESS, 0x57, key);
        for (unsigned i = 0; i < PKT_LEN; i++)
            printf("%02x", p[i]);
        printf("\n");
    }
    return 0;
}
