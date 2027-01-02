#pragma once
#include <esp_random.h>
#include <mbedtls/md.h>
extern "C" {
#include <mbedtls/constant_time.h>
}
#if __has_include("PadKey.h")
#include "PadKey.h"
#else
// No key provisioned: no beacons, no radio commands.
static const char padKeyHex[] = "";
#endif

namespace PadRadio {
static uint8_t key[32];
static bool enabled = false;
static char current[17] = {}, previous[17] = {};
static uint32_t lastBeacon = 0;
static bool listening = false;
static char request[17] = {};

static bool initialize() {
  if (strlen(padKeyHex) != 64) return false;
  for (int i=0; i<32; ++i) {
    char pair[] = {padKeyHex[2*i], padKeyHex[2*i+1], 0};
    if (!isxdigit(pair[0]) || !isxdigit(pair[1])) return false;
    key[i] = strtoul(pair, nullptr, 16);
  }
  enabled = true;
  return true;
}

static bool tag(const char *data, size_t size, char *hex) {
  uint8_t digest[32];
  const auto *md = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  if (!md || mbedtls_md_hmac(md,key,sizeof(key),(const uint8_t*)data,size,digest)) return false;
  for (int i=0;i<16;++i) snprintf(hex+2*i,3,"%02x",digest[i]);
  return true;
}

static void receive(const uint8_t *bytes, size_t len) {
  if (!enabled || !listening || len!=52 || memcmp(bytes,"DZ1Z",4) || request[0]) return;
  if (!previous[0] || memcmp(bytes+4,previous,16)) return;
  char mac[33];
  if (!tag((const char*)bytes,20,mac) || mbedtls_ct_memcmp(mac,bytes+20,32)) return;
  memcpy(request,previous,17);
  previous[0]=current[0]=0; // consume before calibration, including failure paths
}
}
