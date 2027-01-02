// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../BaldurUnitSeed.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <set>
#include <string>
using namespace baldurunit;
int main()
{
  uint8_t zero[16] = {}, ones[16], seed[8], w[6], b[6], again[6];
  memset(ones, 0xff, sizeof ones);
  assert(!seedFromGuid(nullptr, seed) && !seedFromGuid(zero, seed) && !seedFromGuid(ones, seed));
  std::set<std::string> seen;
  std::set<std::string> seenSerials;
  std::set<std::string> seenMlbs;
  for (unsigned n = 1; n <= 20000; ++n) {
    uint8_t guid[16] = {};
    memcpy(guid, &n, sizeof n);
    assert(seedFromGuid(guid, seed));
    assert(wifiAddress(seed, 8, w) && btAddress(seed, 8, b) && wifiAddress(seed, 8, again));
    assert(!memcmp(w, again, 6) && memcmp(w, b, 6));
    for (const uint8_t *m : {w, b}) {
      assert((m[0] & 3) == 2 && !isPlaceholder(m, kWifiPlaceholder) && !isPlaceholder(m, kBtPlaceholder));
      assert(seen.insert(std::string(reinterpret_cast<const char *>(m), 6)).second);
    }

    char serial[kSerialLen + 1], serialAgain[kSerialLen + 1];
    char mlb[kMlbLen + 1], mlbAgain[kMlbLen + 1];
    assert(serialFromSeed(seed, 8, serial) && serialFromSeed(seed, 8, serialAgain));
    assert(mlbFromSeed(seed, 8, mlb) && mlbFromSeed(seed, 8, mlbAgain));
    assert(strcmp(serial, serialAgain) == 0 && strcmp(mlb, mlbAgain) == 0);
    assert(strlen(serial) == kSerialLen && strlen(mlb) == kMlbLen);
    assert(hasValidToken(serial, kSerialLen, kSerialLen));
    assert(hasValidToken(serial, kSerialLen + 1, kSerialLen));
    assert(hasValidToken(mlb, kMlbLen, kMlbLen));
    assert(hasValidToken(mlb, kMlbLen + 1, kMlbLen));
    assert(seenSerials.insert(serial).second);
    assert(seenMlbs.insert(mlb).second);
  }
  assert(!wifiAddress(seed, 7, w) && !btAddress(nullptr, 8, b));
  char badSerial[kSerialLen + 1], badMlb[kMlbLen + 1];
  assert(!serialFromSeed(nullptr, 8, badSerial) && !serialFromSeed(seed, 7, badSerial));
  assert(!mlbFromSeed(nullptr, 8, badMlb) && !mlbFromSeed(seed, 7, badMlb));
  assert(!tokenFromSeed(nullptr, seed, 8, badSerial, kSerialLen));
  assert(!tokenFromSeed("baldur-serial", seed, 8, nullptr, kSerialLen));
  assert(!tokenFromSeed("baldur-serial", seed, 8, badSerial, 0));
  assert(!hasValidToken(nullptr, kSerialLen, kSerialLen));
  assert(!hasValidToken("unknown", 7, kSerialLen));
  assert(!hasValidToken("abcde12345", 10, kSerialLen));
  assert(!hasValidToken("ABCDE-2345", 10, kSerialLen));
  assert(!hasValidToken("ABCDE12345X", 11, kSerialLen));
  assert(!hasValidToken("ABCDE12345", 9, kSerialLen));
  puts("unit_seed_host: ok");
}
