// SPDX-License-Identifier: BSD-2-Clause-Patent
// Per-tablet Wi-Fi / Bluetooth addresses for images that every tablet shares.
//
// The ESP image is the same file for everybody, so an address baked into its ADT is the same on every tablet and two of them
// cannot share a network. The `macos` GPT partition's unique GUID is random (sgdisk draws it when the user partitions the tablet)
// and stays the same across ESP and system-disk reflashes. NativeUfs publishes a one-way digest of it as /chosen
// baldur-unit-seed before the NativeUfsRoot resource; the radios derive locally administered unicast addresses from it.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace baldurunit {

constexpr const char *kSeedProperty = "baldur-unit-seed";
constexpr const char *kReadyResource = "NativeUfsRoot";
constexpr size_t kSeedBytes = 8;
// The placeholders tools/pack-baldur-esp.py writes: never a tablet's own.
constexpr uint8_t kWifiPlaceholder[6] = {0x02, 0x50, 0x49, 0x41, 0x4e, 0x01};
constexpr uint8_t kBtPlaceholder[6] = {0x02, 0x50, 0x49, 0x41, 0x4e, 0x02};

inline uint64_t mix(uint64_t h)
{
  h ^= h >> 33; h *= 0xff51afd7ed558ccdULL;
  h ^= h >> 33; h *= 0xc4ceb9fe1a85ec53ULL;
  return h ^ (h >> 33);
}

inline uint64_t digest(const char *domain, const uint8_t *data, size_t bytes)
{
  uint64_t h = 0xcbf29ce484222325ULL;
  for (const char *c = domain; *c; ++c) h = (h ^ uint8_t(*c)) * 0x100000001b3ULL;
  for (size_t i = 0; i < bytes; ++i) h = (h ^ data[i]) * 0x100000001b3ULL;
  return mix(h);
}

inline bool uniform(const uint8_t *data, size_t bytes)
{
  for (size_t i = 1; i < bytes; ++i)
    if (data[i] != data[0]) return false;
  return true;
}

// guid: the GPT entry's 16-byte UniquePartitionGUID. An all-zero / all-one GUID identifies nothing.
inline bool seedFromGuid(const uint8_t *guid, uint8_t seed[kSeedBytes])
{
  if (!guid || (uniform(guid, 16) && (guid[0] == 0 || guid[0] == 0xff))) return false;
  const uint64_t h = digest("baldur-unit-seed", guid, 16);
  for (size_t i = 0; i < kSeedBytes; ++i) seed[i] = uint8_t(h >> (8 * i));
  return true;
}

inline bool isPlaceholder(const uint8_t *mac, const uint8_t (&placeholder)[6])
{
  for (unsigned i = 0; i < 6; ++i)
    if (mac[i] != placeholder[i]) return false;
  return true;
}

// Locally administered (bit 1), unicast (bit 0 clear). domain keeps the two radios' addresses apart.
inline bool addressFromSeed(const char *domain, const uint8_t *seed, size_t bytes, uint8_t mac[6])
{
  if (!seed || bytes != kSeedBytes) return false;
  const uint64_t h = digest(domain, seed, bytes);
  for (unsigned i = 0; i < 6; ++i) mac[i] = uint8_t(h >> (8 * i));
  mac[0] = uint8_t((mac[0] & 0xfcu) | 0x02u);
  return true;
}
inline bool wifiAddress(const uint8_t *seed, size_t bytes, uint8_t mac[6]) { return addressFromSeed("baldur-wifi", seed, bytes, mac); }
inline bool btAddress(const uint8_t *seed, size_t bytes, uint8_t mac[6]) { return addressFromSeed("baldur-bluetooth", seed, bytes, mac); }

// Platform identity (serial number, MLB, NVRAM keys) derived from the same per-tablet seed when the shared ESP image
// carries no IDENTITY.BIN (UniXNU boots Payloads/kernel.macho directly, bypassing DarwinBoot's IDENTITY.BIN loader).
constexpr const char *kSerialProperty = "serial-number";
constexpr const char *kMlbProperty = "mlb-serial-number";
constexpr const char *kPlatformSerialProperty = "IOPlatformSerialNumber";
constexpr const char *kNvramMlbKey = "4D1EDE05-38C7-4A6A-9CC6-4BCCA8B38C14:MLB";
constexpr const char *kNvramRomKey = "4D1EDE05-38C7-4A6A-9CC6-4BCCA8B38C14:ROM";
constexpr size_t kSerialLen = 10;
constexpr size_t kMlbLen = 17;

inline bool isUpperAlnum(uint8_t b)
{
  return (b >= '0' && b <= '9') || (b >= 'A' && b <= 'Z');
}

// Validates a fixed-length uppercase ASCII alphanumeric token (matching DarwinBundle.c darwin_identity_parse).
// Accepts an optional trailing NUL byte (as stored in ADT /serial-number and /mlb-serial-number OSData properties).
inline bool hasValidToken(const void *data, size_t len, size_t expectedLen)
{
  if (!data) return false;
  if (len == expectedLen + 1) {
    const auto *b = static_cast<const uint8_t *>(data);
    if (b[expectedLen] != '\0') return false;
    len = expectedLen;
  }
  if (len != expectedLen) return false;
  const auto *b = static_cast<const uint8_t *>(data);
  for (size_t i = 0; i < expectedLen; ++i)
    if (!isUpperAlnum(b[i])) return false;
  return true;
}

// 32 unambiguous uppercase ASCII alphanumeric characters (power of two -> zero modulo bias, subset of [0-9A-Z]).
inline bool tokenFromSeed(const char *domain, const uint8_t *seed, size_t bytes, char *out, size_t outLen)
{
  static constexpr char kAlphabet[33] = "0123456789ACDEFGHJKLMNPQRTUVWXYZ";
  if (!domain || !seed || bytes != kSeedBytes || !out || outLen == 0) return false;
  uint64_t h = digest(domain, seed, bytes);
  for (size_t i = 0; i < outLen; ++i) {
    h = mix(h ^ (uint64_t(i) + 0x9e3779b97f4a7c15ULL));
    out[i] = kAlphabet[h & 31u];
  }
  out[outLen] = '\0';
  return true;
}

inline bool serialFromSeed(const uint8_t *seed, size_t bytes, char serial[kSerialLen + 1])
{
  return tokenFromSeed("baldur-serial", seed, bytes, serial, kSerialLen);
}

inline bool mlbFromSeed(const uint8_t *seed, size_t bytes, char mlb[kMlbLen + 1])
{
  return tokenFromSeed("baldur-mlb", seed, bytes, mlb, kMlbLen);
}

#if defined(KERNEL) && defined(__cplusplus) && !defined(BALDUR_UNIT_SEED_HOST)
}  // namespace baldurunit
#include <IOKit/IOService.h>
namespace baldurunit {
// Until NativeUfs decided about the root partition (a second or so; at most 10 s). Never from a start(): NativeUfs matches the
// same platform-expert provider and its start may be queued behind the caller's.
inline void waitForSeed()
{
  OSDictionary *match = IOService::resourceMatching(kReadyResource);
  if (!match) return;
  if (IOService *ready = IOService::waitForMatchingService(match, 10ull * 1000000000ull)) ready->release();
  match->release();
}
#endif

}  // namespace baldurunit
