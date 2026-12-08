#ifndef PACKET_H
#define PACKET_H

#include <stdint.h>

#define PKT_LEN 19
#define PKT_HDR_KEYFOB 0x11
#define CMD_PRESS 0x01

void packet_build(uint8_t out[PKT_LEN], uint8_t hdr, const uint8_t id[4], uint32_t ctr,
                  uint8_t cmd, uint8_t data, const uint8_t key[16]);

#endif
