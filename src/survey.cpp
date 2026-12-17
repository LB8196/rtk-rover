#include "survey.h"

#include <math.h>

#include "gnss.h"
#include "height_out.h"
#include "sd_logger.h"
#include "syslog.h"

namespace Survey {
namespace {
constexpr uint32_t MEASURE_MS = 1000;
constexpr const char *FILE_NAME = "punkte.csv";

bool gActive = false;
String gFolder;
String gError;
std::vector<Point> gPoints;
uint16_t gNextNr = 1;

// laufende Messung
bool gMeasuring = false;
uint32_t gMeasureStart = 0;
String gCode;
uint8_t gWorstFix = 0;
uint16_t gN = 0, gNhnN = 0;
// Summen der Abweichungen von der ersten Epoche (vermeidet Rundungsfehler bei UTM-Werten)
double gE0, gN0, gH0, gSumE, gSumN, gSumE2, gSumN2, gSumH, gSumH2, gSumNhn, gSumLat, gSumLon;
uint8_t gSats;
float gHdop, gAge, gPdop, gVdop;

// Rangfolge der Lösung: RTK FIX besser als FLOAT besser als DGNSS/GNSS
int rank(uint8_t q) {
  switch (q) {
    case 4: return 4;
    case 5: return 3;
    case 2: return 2;
    case 1: return 1;
    default: return 0;
  }
}

const char *fixCode(uint8_t q) {
  switch (q) {
    case 4: return "RTK FIX";
    case 5: return "RTK FLOAT";
    case 2: return "DGNSS";
    case 1: return "GNSS";
    default: return "keine";
  }
}

String csvField(String s) {
  s.replace("\"", "'");
  s.replace(",", " ");
  s.replace("\n", " ");
  s.trim();
  return s;
}

void finishMeasurement() {
  gMeasuring = false;
  if (gN == 0) {
    gError = "Keine Position während der Messung, Punkt nicht gespeichert.";
    LOGF("[Erhebung] %s", gError.c_str());
    return;
  }
  const HeightOut::State &h = HeightOut::state();
  Point p;
  p.nr = gNextNr;
  p.code = gCode;
  uint64_t utc = Gnss::utcMsAt(millis());
  p.time = utc ? Gnss::formatLocal(utc).substring(0, 19) : "";
  double de = gSumE / gN, dn = gSumN / gN, dh = gSumH / gN;
  p.east = gE0 + de;
  p.north = gN0 + dn;
  p.hEll = gH0 + dh - h.pole;
  p.hNhn = gNhnN == gN ? gSumNhn / gN - h.pole : NAN;  // NHN nur, wenn in jeder Epoche verfügbar
  p.lat = gSumLat / gN;
  p.lon = gSumLon / gN;
  p.fix = gWorstFix;
  p.epochs = gN;
  double ve = gSumE2 / gN - de * de, vn = gSumN2 / gN - dn * dn, vh = gSumH2 / gN - dh * dh;
  p.sdPos = sqrt(fmax(0, ve + vn));
  p.sdH = sqrt(fmax(0, vh));
  p.sats = gSats;
  p.hdop = gHdop;
  p.diffAge = gAge;
  p.pdop = gPdop;
  p.vdop = gVdop;

  char nhn[16] = "";
  if (!isnan(p.hNhn)) snprintf(nhn, sizeof(nhn), "%.3f", p.hNhn);
  char pdop[12] = "", vdop[12] = "";
  if (!isnan(p.pdop)) snprintf(pdop, sizeof(pdop), "%.2f", p.pdop);
  if (!isnan(p.vdop)) snprintf(vdop, sizeof(vdop), "%.2f", p.vdop);
  char row[340];
  snprintf(row, sizeof(row), "%u,%s,%s,%.3f,%.3f,%s,%.3f,%.9f,%.9f,%s,%u,%.1f,%.1f,%u,%.2f,%s,%s,%.1f,%.3f\n", p.nr,
           csvField(p.code).c_str(), p.time.c_str(), p.east, p.north, nhn, p.hEll, p.lat, p.lon, fixCode(p.fix),
           p.epochs, p.sdPos * 100, p.sdH * 100, p.sats, p.hdop, pdop, vdop, p.diffAge, h.pole);
  if (!SdLogger::appendText(gFolder + "/" + FILE_NAME, row)) {
    gError = "Punkt konnte nicht auf die SD-Karte geschrieben werden.";
    LOGF("[Erhebung] %s", gError.c_str());
    return;
  }
  gPoints.push_back(p);
  gNextNr++;
  gError = "";
  LOGF("[Erhebung] Punkt %u gespeichert: %s, %u Epochen, E %.3f N %.3f", p.nr, fixCode(p.fix), p.epochs, p.east,
       p.north);
}
}  // namespace

bool start(String &err) {
  if (gActive) {
    err = "Es läuft bereits eine Erhebung.";
    return false;
  }
  if (!SdLogger::mounted()) {
    err = "Keine SD-Karte.";
    return false;
  }
  String folder = "Erhebung_" + SdLogger::fileTimeTag();
  const char *header =
      "punkt,code,zeit,ostwert_utm32,nordwert_utm32,hoehe_nhn,hoehe_ell,breite,laenge,loesung,epochen,"
      "streuung_lage_cm,streuung_hoehe_cm,satelliten,hdop,pdop,vdop,korrekturalter_s,stab_m\n";
  if (!SdLogger::makeDir(folder) || !SdLogger::appendText(folder + "/" + FILE_NAME, header)) {
    err = "Ordner/Datei auf der SD-Karte konnte nicht angelegt werden.";
    return false;
  }
  gFolder = folder;
  gActive = true;
  gPoints.clear();
  gNextNr = 1;
  gError = "";
  LOGF("[Erhebung] gestartet: %s", gFolder.c_str());
  return true;
}

bool stop(String &err) {
  if (!gActive) {
    err = "Keine Erhebung aktiv.";
    return false;
  }
  if (gMeasuring) {
    err = "Bitte warten, Punkt wird gerade gemessen.";
    return false;
  }
  gActive = false;
  LOGF("[Erhebung] beendet: %s, %u Punkte", gFolder.c_str(), (unsigned)gPoints.size());
  return true;
}

bool measure(const String &code, String &err) {
  if (!gActive) {
    err = "Erst eine Erhebung starten.";
    return false;
  }
  if (gMeasuring) {
    err = "Messung läuft bereits.";
    return false;
  }
  gCode = code.substring(0, 40);
  gMeasuring = true;
  gMeasureStart = millis();
  gWorstFix = 4;
  gN = gNhnN = 0;
  gSumE = gSumN = gSumE2 = gSumN2 = gSumH = gSumH2 = gSumNhn = gSumLat = gSumLon = 0;
  gError = "";
  return true;
}

void onEpoch() {
  if (!gMeasuring) return;
  const GgaData &g = Gnss::gga();
  const HeightOut::State &h = HeightOut::state();
  if (!g.valid || g.fixQuality == 0 || !h.hasFix) return;
  if (rank(g.fixQuality) < rank(gWorstFix)) gWorstFix = g.fixQuality;
  if (gN == 0) {
    gE0 = h.utmE;
    gN0 = h.utmN;
    gH0 = h.hEll;
  }
  gN++;
  double e = h.utmE - gE0, n = h.utmN - gN0, hh = h.hEll - gH0;
  gSumE += e;
  gSumN += n;
  gSumE2 += e * e;
  gSumN2 += n * n;
  gSumH += hh;
  gSumH2 += hh * hh;
  if (h.nhnValid && !isnan(h.hNhn)) {
    gSumNhn += h.hNhn;
    gNhnN++;
  }
  gSumLat += g.latitude;
  gSumLon += g.longitude;
  gSats = g.satellites;
  gHdop = g.hdop;
  gAge = g.diffAge;
  const DopData &d = Gnss::dop();
  bool dopFresh = d.valid && millis() - d.receivedAt < 2000;
  gPdop = dopFresh ? d.pdop : NAN;
  gVdop = dopFresh ? d.vdop : NAN;
}

void loop() {
  if (gMeasuring && millis() - gMeasureStart >= MEASURE_MS) finishMeasurement();
  if (gActive && !SdLogger::mounted()) {
    gActive = false;
    gMeasuring = false;
    gError = "SD-Karte entfernt, Erhebung beendet.";
    LOGF("[Erhebung] %s", gError.c_str());
  }
}

bool active() { return gActive; }
bool measuring() { return gMeasuring; }
const String &folder() { return gFolder; }
const String &lastError() { return gError; }
const std::vector<Point> &points() { return gPoints; }

}  // namespace Survey
