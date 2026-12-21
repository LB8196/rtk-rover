#include "survey.h"

#include <math.h>

#include <vector>

#include "config.h"
#include "gnss.h"
#include "height_out.h"
#include "sd_logger.h"
#include "syslog.h"

namespace Survey {
namespace {
constexpr const char *HEADER =
    "punkt,code,zeit,ostwert_utm32,nordwert_utm32,hoehe_nhn,hoehe_ell,breite,laenge,loesung,dauer_s,epochen,"
    "streuung_lage_cm,streuung_hoehe_cm,satelliten,hdop,pdop,vdop,korrekturalter_s,stab_m,start_utc,ende_utc,"
    "methode,qualitaet,bemerkung,status,hoehenkorr_m";
constexpr const char *LOG_FILE = "aenderungen.csv";
constexpr const char *GEOJSON_FILE = "punkte.geojson";

bool gActive = false;
String gFolder;
String gError;
uint32_t gCount = 0;
uint32_t gNextNr = 1;
bool gPending = false;
Point gPendingPt;
uint64_t gStartUtc = 0;
bool gFreeMode = false;  // laufende Messung ist eine Einzelmessung
Point gFree;
uint32_t gFreeId = 0;

// laufende Messung
bool gMeasuring = false;  // irgendeine Phase läuft
Phase gPhase = Phase::Idle;
uint32_t gPhaseStart = 0;
uint16_t gSeconds = 10;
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

String csvField(String s) {
  s.replace("\"", "'");
  s.replace(",", " ");
  s.replace("\n", " ");
  s.trim();
  return s;
}

void setPhase(Phase p) {
  gPhase = p;
  gPhaseStart = millis();
}

String num(double v, int dec) { return isnan(v) ? String() : String(v, dec); }

String rowFor(const Point &p) {
  String r;
  r.reserve(360);
  r += csvField(p.nr) + "," + csvField(p.code) + "," + p.time + "," + num(p.east, 3) + "," + num(p.north, 3) + "," +
       num(p.hNhn, 3) + "," + num(p.hEll, 3) + "," + num(p.lat, 9) + "," + num(p.lon, 9) + "," + fixCode(p.fix) + "," +
       String(p.seconds) + "," + String(p.epochs) + "," + num(p.sdPos * 100, 1) + "," + num(p.sdH * 100, 1) + "," +
       String(p.sats) + "," + num(p.hdop, 2) + "," + num(p.pdop, 2) + "," + num(p.vdop, 2) + "," +
       num(p.diffAge, 1) + "," + num(p.pole, 3) + "," + p.tStart + "," + p.tEnd + "," + csvField(p.methode) + "," +
       csvField(p.qual) + "," + csvField(p.note) + ",,\n";
  return r;
}

bool writePoint(Point &p, String &err) {
  p.nr = String(gNextNr);
  if (!SdLogger::appendText(gFolder + "/" + FILE_NAME, rowFor(p))) {
    err = "Punkt konnte nicht auf die SD-Karte geschrieben werden.";
    return false;
  }
  gCount++;
  gNextNr++;
  return true;
}

void finishMeasurement() {
  gMeasuring = false;
  setPhase(Phase::Idle);
  if (gN == 0) {
    gError = "Keine Position während der Messung, Punkt nicht gespeichert.";
    gFreeMode = false;
    LOGF("[Erhebung] %s", gError.c_str());
    return;
  }
  const HeightOut::State &h = HeightOut::state();
  Point p;
  p.code = gCode;
  uint64_t utc = Gnss::utcMsAt(millis());
  p.time = utc ? Gnss::formatLocal(utc).substring(0, 19) : "";
  p.tStart = Gnss::formatUtc(gStartUtc);
  p.tEnd = Gnss::formatUtc(utc);
  double de = gSumE / gN, dn = gSumN / gN, dh = gSumH / gN;
  p.east = gE0 + de;
  p.north = gN0 + dn;
  p.hEll = gH0 + dh - h.pole;
  p.hNhn = gNhnN == gN ? gSumNhn / gN - h.pole : NAN;  // NHN nur, wenn in jeder Epoche verfügbar
  p.lat = gSumLat / gN;
  p.lon = gSumLon / gN;
  p.fix = gWorstFix;
  p.epochs = gN;
  p.seconds = gSeconds;
  double ve = gSumE2 / gN - de * de, vn = gSumN2 / gN - dn * dn, vh = gSumH2 / gN - dh * dh;
  p.sdPos = sqrt(fmax(0, ve + vn));
  p.sdH = sqrt(fmax(0, vh));
  p.sats = gSats;
  p.hdop = gHdop;
  p.diffAge = gAge;
  p.pdop = gPdop;
  p.vdop = gVdop;
  p.pole = h.pole;
  p.qual = qualityIssues(p);

  if (gFreeMode) {
    gFreeMode = false;
    gFree = p;
    gFreeId++;
    gError = "";
    LOGF("[Messen] Einzelmessung %u: %s, %u s, E %.3f N %.3f%s%s", (unsigned)gFreeId, fixCode(p.fix), p.seconds,
         p.east, p.north, p.qual.isEmpty() ? "" : ", ausserhalb Toleranz: ", p.qual.c_str());
    return;
  }
  if (!p.qual.isEmpty()) {  // erst nach Rückfrage speichern
    gPending = true;
    gPendingPt = p;
    gError = "";
    LOGF("[Erhebung] Punkt ausserhalb der Toleranz (%s), warte auf Entscheidung", p.qual.c_str());
    return;
  }
  String err;
  if (!writePoint(p, err)) {
    gError = err;
    LOGF("[Erhebung] %s", gError.c_str());
    return;
  }
  gError = "";
  LOGF("[Erhebung] Punkt %s gespeichert: %s, %u s, %u Epochen, E %.3f N %.3f", p.nr.c_str(), fixCode(p.fix),
       p.seconds, p.epochs, p.east, p.north);
}

// ---------- Bearbeiten ----------
int findCol(const std::vector<String> &hdr, const char *name) {
  for (size_t i = 0; i < hdr.size(); i++)
    if (hdr[i] == name) return (int)i;
  return -1;
}

void splitCsv(const String &line, std::vector<String> &out) {
  out.clear();
  int from = 0;
  while (true) {
    int c = line.indexOf(',', from);
    if (c < 0) {
      out.push_back(line.substring(from));
      break;
    }
    out.push_back(line.substring(from, c));
    from = c + 1;
  }
}

// GeoJSON der Erhebung (punkte.geojson, EPSG:25832) aus punkte.csv erzeugen. Als gelöscht markierte
// Punkte und Zeilen ohne Koordinaten fehlen. Wird beim Beenden und nach jeder Änderung an einer
// beendeten Erhebung neu geschrieben.
bool isTextCol(const String &h) {
  static const char *const T[] = {"punkt", "code", "zeit", "loesung", "start_utc", "ende_utc",
                                  "methode", "qualitaet", "bemerkung", "status"};
  for (const char *t : T)
    if (h == t) return true;
  return false;
}

String jsonStr(const String &v) {
  String o = "\"";
  for (size_t i = 0; i < v.length(); i++) {
    char c = v[i];
    if (c == '"' || c == '\\') o += '\\';
    if ((uint8_t)c >= 0x20) o += c;
  }
  return o + "\"";
}

bool isNumber(const String &v) {
  if (v.isEmpty() || !(isdigit((uint8_t)v[0]) || v[0] == '-')) return false;  // kein nan/inf
  char *end = nullptr;
  strtod(v.c_str(), &end);
  return end && *end == 0;
}

void splitCsv(const String &line, std::vector<String> &out);

bool writeGeoJson(const String &folder) {
  String text;
  if (!SdLogger::readText(folder + "/" + FILE_NAME, text)) return false;
  std::vector<String> hdr, f;
  String out;
  out.reserve(text.length() * 2 + 300);
  out = "{\"type\":\"FeatureCollection\",\"name\":" + jsonStr(folder) +
        ",\"crs\":{\"type\":\"name\",\"properties\":{\"name\":\"urn:ogc:def:crs:EPSG::25832\"}},\"features\":[";
  int cE = -1, cN = -1, cH = -1, cHe = -1, cSt = -1, n = 0;
  int from = 0;
  bool first = true;
  while (from < (int)text.length()) {
    int nl = text.indexOf('\n', from);
    if (nl < 0) nl = text.length();
    String line = text.substring(from, nl);
    from = nl + 1;
    line.trim();
    if (line.isEmpty()) continue;
    if (first) {
      splitCsv(line, hdr);
      cE = findCol(hdr, "ostwert_utm32"), cN = findCol(hdr, "nordwert_utm32");
      cH = findCol(hdr, "hoehe_nhn"), cHe = findCol(hdr, "hoehe_ell"), cSt = findCol(hdr, "status");
      first = false;
      if (cE < 0 || cN < 0) return false;
      continue;
    }
    splitCsv(line, f);
    while (f.size() < hdr.size()) f.push_back("");
    if (!isNumber(f[cE]) || !isNumber(f[cN])) continue;
    if (cSt >= 0 && f[cSt] == "geloescht") continue;
    String props;
    for (size_t i = 0; i < hdr.size(); i++) {
      if ((int)i == cSt) continue;
      if (i) props += ',';
      props += jsonStr(hdr[i]) + ":";
      if (isTextCol(hdr[i])) props += jsonStr(f[i]);
      else props += isNumber(f[i]) ? f[i] : String("null");
    }
    String coord = f[cE] + "," + f[cN];
    if (cH >= 0 && isNumber(f[cH])) coord += "," + f[cH];
    else if (cHe >= 0 && isNumber(f[cHe])) coord += "," + f[cHe];
    if (n++) out += ',';
    out += "{\"type\":\"Feature\",\"properties\":{" + props + "},\"geometry\":{\"type\":\"Point\",\"coordinates\":[" +
           coord + "]}}";
  }
  out += "]}\n";
  text = String();
  bool ok = SdLogger::replaceText(folder + "/" + GEOJSON_FILE, out);
  LOGF("[Erhebung] %s: GeoJSON mit %d Punkten %s", folder.c_str(), n, ok ? "geschrieben" : "NICHT geschrieben");
  return ok;
}

String joinCsv(const std::vector<String> &f) {
  String s;
  for (size_t i = 0; i < f.size(); i++) {
    if (i) s += ',';
    s += f[i];
  }
  return s;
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
  if (!SdLogger::makeDir(folder) || !SdLogger::appendText(folder + "/" + FILE_NAME, String(HEADER) + "\n")) {
    err = "Ordner/Datei auf der SD-Karte konnte nicht angelegt werden.";
    return false;
  }
  gFolder = folder;
  gActive = true;
  gCount = 0;
  gNextNr = 1;
  gPending = false;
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
  if (gPending) {
    err = "Erst über den Punkt außerhalb der Toleranz entscheiden.";
    return false;
  }
  gActive = false;
  LOGF("[Erhebung] beendet: %s, %u Punkte", gFolder.c_str(), (unsigned)gCount);
  if (!writeGeoJson(gFolder)) err = "GeoJSON konnte nicht geschrieben werden.";  // Erhebung ist trotzdem beendet
  return true;
}

void startObserve() {
  setPhase(Phase::Observe);
  gWorstFix = 4;
  gN = gNhnN = 0;
  gAge = 0;
  gPdop = gVdop = NAN;
  gStartUtc = Gnss::utcMsAt(millis());
  gSumE = gSumN = gSumE2 = gSumN2 = gSumH = gSumH2 = gSumNhn = gSumLat = gSumLon = 0;
}

bool measure(const String &code, uint16_t seconds, String &err) {
  if (!gActive) {
    err = "Erst eine Erhebung starten.";
    return false;
  }
  if (gMeasuring) {
    err = "Messung läuft bereits.";
    return false;
  }
  if (gPending) {
    err = "Erst über den letzten Punkt (außerhalb der Toleranz) entscheiden.";
    return false;
  }
  gCode = code.substring(0, 40);
  gSeconds = constrain(seconds, 1, 600);
  gMeasuring = true;
  gError = "";
  startObserve();
  LOGF("[Erhebung] Punktmessung: %u s Beobachtung", gSeconds);
  return true;
}

bool measureFree(uint16_t seconds, uint32_t &id, String &err) {
  if (gMeasuring) {
    err = "Es läuft bereits eine Messung.";
    return false;
  }
  gFreeMode = true;
  gSeconds = constrain(seconds, 1, 600);
  gMeasuring = true;
  gError = "";
  startObserve();
  id = gFreeId + 1;
  LOGF("[Messen] Einzelmessung: %u s", gSeconds);
  return true;
}

bool measuringFree() { return gMeasuring && gFreeMode; }
uint32_t freeId() { return gFreeId; }
const Point &freeResult() { return gFree; }

void cancel() {
  if (!gMeasuring) return;
  gFreeMode = false;
  gMeasuring = false;
  setPhase(Phase::Idle);
  gError = "Messung abgebrochen.";
  LOGF("[Erhebung] Messung abgebrochen");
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
  if (g.diffAge > gAge) gAge = g.diffAge;  // größtes Korrekturalter während der Messung
  const DopData &d = Gnss::dop();
  bool dopFresh = d.valid && millis() - d.receivedAt < 2000;
  if (dopFresh) {
    if (isnan(gPdop) || d.pdop > gPdop) gPdop = d.pdop;
    if (isnan(gVdop) || d.vdop > gVdop) gVdop = d.vdop;
  }
}

void loop() {
  if (gMeasuring) {
    uint32_t inPhase = millis() - gPhaseStart;
    if (gPhase == Phase::Observe && inPhase >= (uint32_t)gSeconds * 1000) {
      finishMeasurement();
    }
  }
  if (gActive && !SdLogger::mounted()) {
    gActive = false;
    if (!gFreeMode) gMeasuring = false;
    gError = "SD-Karte entfernt, Erhebung beendet.";
    LOGF("[Erhebung] %s", gError.c_str());
  }
}

bool active() { return gActive; }
bool measuring() { return gMeasuring; }
Phase phase() { return gPhase; }
uint32_t phaseSeconds() { return gMeasuring ? (millis() - gPhaseStart) / 1000 : 0; }
uint16_t observeSeconds() { return gSeconds; }
const String &folder() { return gFolder; }
const String &lastError() { return gError; }
uint32_t count() { return gCount; }
uint32_t nextNr() { return gNextNr; }

const char *fixCode(uint8_t q) {
  switch (q) {
    case 4: return "RTK FIX";
    case 5: return "RTK FLOAT";
    case 2: return "DGNSS";
    case 1: return "GNSS";
    default: return "keine";
  }
}

String qualityIssues(const Point &p) {
  String q;
  auto add = [&](const String &s) {
    if (!q.isEmpty()) q += "; ";
    q += s;
  };
  if (p.fix != 4 && (config.qFixOnly || p.fix != 5)) add(String("Lösung ") + fixCode(p.fix));
  if (p.sdPos * 100 > config.qMaxPosCm)
    add("Lage " + String(p.sdPos * 100, 1) + " cm > " + String(config.qMaxPosCm, 1) + " cm");
  if (p.sdH * 100 > config.qMaxHCm) add("Höhe " + String(p.sdH * 100, 1) + " cm > " + String(config.qMaxHCm, 1) + " cm");
  if (!isnan(p.pdop) && p.pdop > config.qMaxPdop)
    add("PDOP " + String(p.pdop, 1) + " > " + String(config.qMaxPdop, 1));
  if (p.diffAge > config.qMaxAgeS)
    add("Korrekturalter " + String(p.diffAge, 0) + " s > " + String(config.qMaxAgeS, 0) + " s");
  return q;
}

bool hasPending() { return gPending; }
const Point &pendingPoint() { return gPendingPt; }

bool resolvePending(bool save, String &err) {
  if (!gPending) {
    err = "Kein Punkt wartet auf eine Entscheidung.";
    return false;
  }
  if (!save) {
    gPending = false;
    LOGF("[Erhebung] Punkt ausserhalb der Toleranz verworfen (%s)", gPendingPt.qual.c_str());
    return true;
  }
  if (!gActive) {
    err = "Keine Erhebung aktiv.";
    return false;
  }
  if (!writePoint(gPendingPt, err)) return false;
  gPending = false;
  LOGF("[Erhebung] Punkt %s trotz Toleranz gespeichert: %s", gPendingPt.nr.c_str(), gPendingPt.qual.c_str());
  return true;
}

bool addPoint(Point p, String &nrOut, String &err) {
  if (!gActive) {
    err = "Keine Erhebung aktiv.";
    return false;
  }
  uint64_t utc = Gnss::utcMsAt(millis());
  if (p.time.isEmpty()) p.time = utc ? Gnss::formatLocal(utc).substring(0, 19) : "";
  if (!writePoint(p, err)) return false;
  nrOut = p.nr;
  LOGF("[Erhebung] Punkt %s berechnet (%s): E %.3f N %.3f", p.nr.c_str(), p.methode.c_str(), p.east, p.north);
  return true;
}

bool editPoint(const String &folder, int row, const String &time, const String &action, const Edit &e,
               String &err) {
  if (!folder.startsWith("Erhebung_") || folder.indexOf('/') >= 0 || folder.indexOf("..") >= 0) {
    err = "Ungültiger Ordner.";
    return false;
  }
  if (gMeasuring && gActive && folder == gFolder && !gFreeMode) {
    err = "Bitte warten, es wird gerade gemessen.";
    return false;
  }
  String path = folder + "/" + FILE_NAME, text;
  if (!SdLogger::readText(path, text)) {
    err = "Datei kann nicht gelesen werden.";
    return false;
  }
  std::vector<String> lines;
  {
    int from = 0;
    while (from < (int)text.length()) {
      int nl = text.indexOf('\n', from);
      if (nl < 0) nl = text.length();
      String l = text.substring(from, nl);
      if (l.endsWith("\r")) l.remove(l.length() - 1);
      lines.push_back(l);
      from = nl + 1;
    }
  }
  text = String();
  while (!lines.empty() && lines.back().isEmpty()) lines.pop_back();
  if (row < 1 || row >= (int)lines.size()) {
    err = "Punkt nicht gefunden, bitte Liste neu laden.";
    return false;
  }
  std::vector<String> hdr, f;
  splitCsv(lines[0], hdr);
  // ältere Tabellen: fehlende Spalten hinten ergänzen
  std::vector<String> want;
  splitCsv(HEADER, want);
  bool extended = false;
  for (const String &w : want)
    if (findCol(hdr, w.c_str()) < 0) {
      hdr.push_back(w);
      extended = true;
    }
  splitCsv(lines[row], f);
  int cZeit = findCol(hdr, "zeit"), cNr = findCol(hdr, "punkt");
  if (cZeit < 0 || cZeit >= (int)f.size() || f[cZeit] != time) {
    err = "Die Tabelle hat sich geändert, bitte Liste neu laden.";
    return false;
  }
  while (f.size() < hdr.size()) f.push_back("");
  String nrOld = f[cNr];
  int cStatus = findCol(hdr, "status");
  std::vector<String> log;  // feld,alt,neu
  auto setField = [&](const char *name, const String &v) {
    int c = findCol(hdr, name);
    String nv = csvField(v);
    if (f[c] == nv) return;
    log.push_back(String(name) + "," + f[c] + "," + nv);
    f[c] = nv;
  };

  if (action == "set") {
    if (e.setNr) {
      if (csvField(e.nr).isEmpty()) {
        err = "Die Punktnummer darf nicht leer sein.";
        return false;
      }
      setField("punkt", e.nr);
    }
    if (e.setCode) setField("code", e.code);
    if (e.setNote) setField("bemerkung", e.note);
    if (e.setMethode) setField("methode", e.methode);
    if (e.setPole) {
      int cS = findCol(hdr, "stab_m");
      float oldPole = f[cS].isEmpty() ? 0 : f[cS].toFloat();
      float newPole = constrain(e.pole, 0.0f, 10.0f);
      if (fabsf(oldPole - newPole) > 0.0005f) {
        double d = (double)oldPole - newPole;  // Boden = Antenne - Stab
        for (const char *hc : {"hoehe_nhn", "hoehe_ell"}) {
          int c = findCol(hdr, hc);
          if (!f[c].isEmpty()) setField(hc, String(f[c].toDouble() + d, 3));
        }
        setField("stab_m", String(newPole, 3));
      }
    }
    if (e.setKorr) {  // Höhenkorrektur, z. B. -1.20 m, wenn der Stab auf einem Zaunpfosten stand
      int cK = findCol(hdr, "hoehenkorr_m");
      float oldK = f[cK].isEmpty() ? 0 : f[cK].toFloat();
      float newK = constrain(e.korr, -100.0f, 100.0f);
      if (fabsf(oldK - newK) > 0.0005f) {
        double d = (double)newK - oldK;
        for (const char *hc : {"hoehe_nhn", "hoehe_ell"}) {
          int c = findCol(hdr, hc);
          if (!f[c].isEmpty()) setField(hc, String(f[c].toDouble() + d, 3));
        }
        setField("hoehenkorr_m", fabsf(newK) < 0.0005f ? String() : String(newK, 3));
      }
    }
  } else if (action == "delete") {
    setField("status", "geloescht");
  } else if (action == "restore") {
    setField("status", "");
  } else if (action == "purge") {
    if (f[cStatus] != "geloescht") {
      err = "Nur als gelöscht markierte Punkte können endgültig gelöscht werden.";
      return false;
    }
    String all = joinCsv(f).substring(0, 200);
    all.replace(",", ";");
    log.push_back("zeile,endgueltig geloescht," + all);
  } else {
    err = "Unbekannte Aktion.";
    return false;
  }
  if (log.empty() && !extended) return true;

  // neu zusammensetzen; bei ergänzten Spalten alle Zeilen auffüllen
  String out;
  out.reserve(lines.size() * 200);
  out += joinCsv(hdr) + "\n";
  for (size_t i = 1; i < lines.size(); i++) {
    if ((int)i == row) {
      if (action != "purge") out += joinCsv(f) + "\n";
      continue;
    }
    if (extended) {
      std::vector<String> o;
      splitCsv(lines[i], o);
      while (o.size() < hdr.size()) o.push_back("");
      out += joinCsv(o) + "\n";
    } else {
      out += lines[i] + "\n";
    }
  }
  if (!SdLogger::replaceText(path, out)) {
    err = "Schreiben auf die SD-Karte fehlgeschlagen.";
    return false;
  }
  if (action == "purge" && gActive && folder == gFolder && gCount) gCount--;

  // Änderungsprotokoll
  String logPath = folder + "/" + LOG_FILE;
  String entries;
  uint64_t utc = Gnss::utcMsAt(millis());
  String now = utc ? Gnss::formatLocal(utc).substring(0, 19) : "";
  for (const String &l : log) entries += now + "," + String(row) + "," + csvField(nrOld) + "," + l + "\n";
  if (!SdLogger::exists(logPath)) entries = "zeit,zeile,punkt,feld,alt,neu\n" + entries;
  SdLogger::appendText(logPath, entries);
  LOGF("[Erhebung] %s: Punkt %s (%s) bearbeitet: %s", folder.c_str(), nrOld.c_str(), action.c_str(),
       log.empty() ? "Spalten ergaenzt" : log[0].c_str());
  if (!(gActive && folder == gFolder)) writeGeoJson(folder);  // beendete Erhebung: GeoJSON aktuell halten
  return true;
}

}  // namespace Survey
