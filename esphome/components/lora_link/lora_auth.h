#pragma once

// Packet format and XTEA CBC-MAC shared with remote/firmware. Header-only, host-testable.

#include <array>
#include <cstddef>
#include <cstdint>

namespace esphome {
namespace lora_link {

static constexpr size_t PACKET_LEN = 19;
static constexpr size_t BODY_LEN = 11;
static constexpr uint8_t PROTOCOL_VERSION = 1;

using Key = std::array<uint8_t, 16>;

struct Packet {
  uint8_t version;
  uint8_t type;
  uint32_t id;
  uint32_t counter;
  uint8_t command;
  uint8_t data;
};

inline uint32_t load_be(const uint8_t *p) {
  return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | p[3];
}

inline void store_be(uint8_t *p, uint32_t v) {
  p[0] = v >> 24;
  p[1] = v >> 16;
  p[2] = v >> 8;
  p[3] = v;
}

inline void xtea_encrypt(uint8_t block[8], const Key &key) {
  uint32_t v0 = load_be(block), v1 = load_be(block + 4), sum = 0;
  for (int i = 0; i < 32; i++) {
    v0 += (((v1 << 4) ^ (v1 >> 5)) + v1) ^ (sum + load_be(&key[4 * (sum & 3)]));
    sum += 0x9E3779B9u;
    v1 += (((v0 << 4) ^ (v0 >> 5)) + v0) ^ (sum + load_be(&key[4 * ((sum >> 11) & 3)]));
  }
  store_be(block, v0);
  store_be(block + 4, v1);
}

inline std::array<uint8_t, 8> compute_mac(const uint8_t *body, const Key &key) {
  std::array<uint8_t, 8> x{};
  for (size_t i = 0; i < 8; i++)
    x[i] = body[i];
  xtea_encrypt(x.data(), key);
  for (size_t i = 0; i < BODY_LEN - 8; i++)
    x[i] ^= body[8 + i];
  xtea_encrypt(x.data(), key);
  return x;
}

inline bool mac_valid(const uint8_t *packet, const Key &key) {
  auto mac = compute_mac(packet, key);
  uint8_t diff = 0;
  for (size_t i = 0; i < mac.size(); i++)
    diff |= mac[i] ^ packet[BODY_LEN + i];
  return diff == 0;
}

inline bool parse(const uint8_t *p, size_t len, Packet &out) {
  if (len != PACKET_LEN)
    return false;
  out.version = p[0] >> 4;
  out.type = p[0] & 0x0F;
  out.id = load_be(p + 1);
  out.counter = load_be(p + 5);
  out.command = p[9];
  out.data = p[10];
  return out.version == PROTOCOL_VERSION;
}

}  // namespace lora_link
}  // namespace esphome
