#include "raw_log.h"

#include "config.h"
#include "gnss.h"
#include "sd_logger.h"
#include "survey.h"
#include "syslog.h"

namespace RawLog {
namespace {
constexpr size_t BUF_SIZE = 96 * 1024;
constexpr uint32_t FLUSH_MS = 2000;
constexpr size_t FLUSH_AT = 64 * 1024;

uint8_t *gBuf = nullptr;
size_t gLen = 0;
uint32_t gLastFlush = 0;
String gFolder, gFile, gError;
uint32_t gBytes = 0;
bool gWriting = false;
uint32_t gDropped = 0;

// Zwischenspeicher der letzten Ephemeride je Satellit
struct Eph {
  uint16_t type = 0;
  uint8_t sat = 0;
  uint8_t len = 0;
  uint8_t data[80];
};
constexpr size_t EPH_MAX = 140;
Eph *gEph = nullptr;
size_t gEphN = 0;

uint16_t msgType(const uint8_t *f) { return ((uint16_t)f[3] << 4) | (f[4] >> 4); }
bool isEph(uint16_t t) { return t == 1019 || t == 1020 || t == 1042 || t == 1044 || t == 1046; }

void cacheEph(const uint8_t *f, size_t len, uint16_t t) {
  if (!gEph || len > sizeof(gEph[0].data)) return;
  // Satellitennummer: 6 Bit nach dem Typ (QZSS 1044: 4 Bit), Unterschied hier egal, nur Schlüssel
  uint8_t sat = ((f[4] & 0x0F) << 2) | (f[5] >> 6);
  size_t i = 0;
  while (i < gEphN && !(gEph[i].type == t && gEph[i].sat == sat)) i++;
  if (i == gEphN) {
    if (gEphN >= EPH_MAX) return;
    gEphN++;
  }
  gEph[i].type = t;
  gEph[i].sat = sat;
  gEph[i].len = len;
  memcpy(gEph[i].data, f, len);
}

void put(const uint8_t *d, size_t len) {
  if (!gBuf) return;
  if (gLen + len > BUF_SIZE) {
    gDropped += len;
    return;
  }
  memcpy(gBuf + gLen, d, len);
  gLen += len;
}

void flush() {
  gLastFlush = millis();
  if (!gLen || gFile.isEmpty()) {
    gLen = 0;
    return;
  }
  if (SdLogger::appendBytes(gFile, gBuf, gLen)) {
    gBytes += gLen;
    gError = gDropped ? "Daten verloren (Karte zu langsam)" : "";
  } else {
    gError = "Schreiben auf die SD-Karte fehlgeschlagen";
  }
  gLen = 0;
}

// Ordner der Rohdaten: laufende Erhebung, sonst RTK/Rohdaten
String targetFolder() { return Survey::active() ? Survey::folder() : String("Rohdaten"); }

bool recordNow() {
  if (!SdLogger::mounted()) return false;
  if (config.rawMode == 2) return true;
  return config.rawMode == 1 && Survey::measuring();
}

void openFile() {
  flush();
  gFolder = targetFolder();
  if (!SdLogger::makeDir(gFolder)) {
    gError = "Ordner kann nicht angelegt werden";
    gFile = "";
    return;
  }
  gFile = gFolder + "/rohdaten_" + SdLogger::fileTimeTag() + ".rtcm3";
  gBytes = 0;
  gDropped = 0;
  for (size_t i = 0; i < gEphN; i++) put(gEph[i].data, gEph[i].len);
  LOGF("[Rohdaten] Datei %s (%s)", gFile.c_str(), config.rawMode == 2 ? "durchgehend" : "waehrend Punktmessungen");
}

void onFrame(const uint8_t *f, size_t len) {
  uint16_t t = msgType(f);
  bool eph = isEph(t);
  if (eph) cacheEph(f, len, t);
  if (config.rawMode == 0 || !SdLogger::mounted()) return;
  bool rec = recordNow();
  if (rec && (gFile.isEmpty() || gFolder != targetFolder())) openFile();
  if (gFile.isEmpty()) return;
  if (rec || eph) put(f, len);
  gWriting = rec;
}
}  // namespace

void begin() {
  gBuf = (uint8_t *)ps_malloc(BUF_SIZE);
  gEph = (Eph *)ps_malloc(sizeof(Eph) * EPH_MAX);
  if (!gBuf || !gEph) LOGF("[Rohdaten] kein PSRAM fuer den Puffer");
  Gnss::onRawFrame(onFrame);
}

void loop() {
  bool want = config.rawMode != 0 && SdLogger::mounted();
  Gnss::setRawOutput(want);
  if (!want) {
    if (!gFile.isEmpty()) {
      flush();
      LOGF("[Rohdaten] Aufzeichnung beendet: %s, %lu KB", gFile.c_str(), (unsigned long)(gBytes / 1024));
      gFile = "";
    }
    gWriting = false;
    return;
  }
  if (!recordNow()) gWriting = false;
  // Erhebung beendet/neu: nächste Datei im neuen Ordner
  if (!gFile.isEmpty() && gFolder != targetFolder()) {
    flush();
    gFile = "";
  }
  if (gLen >= FLUSH_AT || (gLen && millis() - gLastFlush >= FLUSH_MS)) flush();
}

Status status() {
  Status s;
  s.mode = config.rawMode;
  s.writing = gWriting && Gnss::rawFlowing();
  s.flowing = Gnss::rawFlowing();
  s.file = gFile;
  s.bytes = gBytes + gLen;
  s.error = gError;
  if (s.mode && !SdLogger::mounted()) s.error = "Keine SD-Karte";
  else if (s.mode && Gnss::rawOutput() && !s.flowing && millis() > 30000) s.error = "Empfänger liefert keine Rohdaten";
  return s;
}

}  // namespace RawLog
