#include "rtcm_stats.h"
#include "syslog.h"
#include "geo.h"

namespace {
constexpr size_t MAX_TYPES = 40;
struct TypeCount {
  uint16_t type;
  uint32_t count;
};
TypeCount gTypes[MAX_TYPES];
size_t gTypeCount = 0;
uint32_t gMessages = 0;
uint32_t gCrcErrors = 0;

// Rahmen: 0xD3, 6 Bit reserviert + 10 Bit Länge, Nutzdaten, 24 Bit CRC-24Q
enum class State { Sync, Len1, Len2, Body };
State gState = State::Sync;
uint16_t gLen = 0;
uint16_t gPos = 0;
uint8_t gFrame[3 + 1023 + 3];

uint32_t crc24q(const uint8_t *data, size_t len) {
  uint32_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint32_t)data[i] << 16;
    for (int b = 0; b < 8; b++) {
      crc <<= 1;
      if (crc & 0x1000000) crc ^= 0x1864CFB;
    }
  }
  return crc & 0xFFFFFF;
}

void count(uint16_t type) {
  gMessages++;
  for (size_t i = 0; i < gTypeCount; i++) {
    if (gTypes[i].type == type) {
      gTypes[i].count++;
      return;
    }
  }
  if (gTypeCount >= MAX_TYPES) return;
  // sortiert einfügen
  size_t pos = gTypeCount;
  while (pos > 0 && gTypes[pos - 1].type > type) {
    gTypes[pos] = gTypes[pos - 1];
    pos--;
  }
  gTypes[pos] = {type, 1};
  gTypeCount++;
  const char *d = RtcmStats::describe(type);
  LOGF("[RTCM] Neuer Nachrichtentyp %u%s%s", type, *d ? ": " : "", d);
}

void frameDone() {
  size_t total = 3 + gLen + 3;
  uint32_t crc = ((uint32_t)gFrame[total - 3] << 16) | ((uint32_t)gFrame[total - 2] << 8) | gFrame[total - 1];
  if (crc24q(gFrame, total - 3) != crc) {
    gCrcErrors++;
    return;
  }
  if (gLen < 2) return;
  uint16_t type = (uint16_t)((gFrame[3] << 4) | (gFrame[4] >> 4));
  count(type);
  Geo::onRtcmMessage(type, gFrame + 3, gLen);
}
}  // namespace

namespace RtcmStats {

void feed(const uint8_t *data, size_t len) {
  for (size_t i = 0; i < len; i++) {
    uint8_t c = data[i];
    switch (gState) {
      case State::Sync:
        if (c == 0xD3) {
          gFrame[0] = c;
          gState = State::Len1;
        }
        break;
      case State::Len1:
        gFrame[1] = c;
        if (c & 0xFC) {  // reservierte Bits müssen 0 sein
          gState = State::Sync;
        } else {
          gState = State::Len2;
        }
        break;
      case State::Len2:
        gFrame[2] = c;
        gLen = ((gFrame[1] & 0x03) << 8) | c;
        gPos = 3;
        gState = State::Body;
        break;
      case State::Body:
        gFrame[gPos++] = c;
        if (gPos >= 3 + gLen + 3) {
          frameDone();
          gState = State::Sync;
        }
        break;
    }
  }
}

String summary() {
  String s;
  for (size_t i = 0; i < gTypeCount; i++) {
    if (i) s += ' ';
    s += String(gTypes[i].type) + ':' + String(gTypes[i].count);
  }
  return s;
}

uint32_t messages() { return gMessages; }
uint32_t crcErrors() { return gCrcErrors; }

bool seen(uint16_t type) {
  for (size_t i = 0; i < gTypeCount; i++)
    if (gTypes[i].type == type) return true;
  return false;
}

const char *describe(uint16_t t) {
  if (t == 1005 || t == 1006) return "Referenzstation (Koordinaten)";
  if (t == 1007 || t == 1008 || t == 1033) return "Antennen-/Empfaengerbeschreibung";
  if (t == 1019 || t == 1020 || t == 1042 || t == 1044 || t == 1045 || t == 1046) return "Bahndaten (Ephemeriden)";
  if (t == 1021) return "Transformation Helmert/Molodensky (Datum)";
  if (t == 1022) return "Transformation Molodensky-Badekas";
  if (t == 1023) return "Transformation Residuen-Gitter ellipsoidisch (Hoehe)";
  if (t == 1024) return "Transformation Residuen-Gitter eben";
  if (t == 1025 || t == 1026 || t == 1027) return "Transformation Projektion";
  if (t == 1230) return "GLONASS-Code-Phasen-Bias";
  if (t >= 1071 && t <= 1137) {
    switch (t / 10) {
      case 107: return "MSM GPS";
      case 108: return "MSM GLONASS";
      case 109: return "MSM Galileo";
      case 111: return "MSM QZSS";
      case 112: return "MSM BeiDou";
      case 113: return "MSM NavIC";
      default: return "MSM";
    }
  }
  return "";
}

}  // namespace RtcmStats
