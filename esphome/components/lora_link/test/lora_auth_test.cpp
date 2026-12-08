// g++ -std=c++17 -I.. lora_auth_test.cpp && ./a.out  — vectors from remote/firmware/tools/provision.py vector
#include <cstdio>
#include <string>
#include "lora_auth.h"

using namespace esphome::lora_link;

static const char *const VECTORS[] = {
    "11deadbeef000000000157e32dbabfe7ba174c",
    "11deadbeef000000010157107f6a6300d8c5d1",
    "11deadbeef000000100157bede813b0e573824",
    "11deadbeef01020304015789310dca9876a028",
};

int main() {
  Key key;
  for (int i = 0; i < 16; i++)
    key[i] = i;
  int fails = 0;
  for (auto hex : VECTORS) {
    uint8_t p[PACKET_LEN];
    for (size_t i = 0; i < PACKET_LEN; i++)
      p[i] = std::stoi(std::string(hex + 2 * i, 2), nullptr, 16);
    Packet pk;
    bool ok = parse(p, PACKET_LEN, pk) && pk.id == 0xdeadbeef && pk.type == 1 && mac_valid(p, key);
    p[9] ^= 1;
    bool tampered = mac_valid(p, key);
    if (!ok || tampered) {
      std::printf("FAIL %s\n", hex);
      fails++;
    }
  }
  std::printf(fails ? "%d failures\n" : "all vectors OK\n", fails);
  return fails != 0;
}
