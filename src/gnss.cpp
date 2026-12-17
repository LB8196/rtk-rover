#include "gnss.h"
#include "syslog.h"
#include "rtcm_stats.h"

namespace {
HardwareSerial &gnssSerial = Serial1;

constexpr size_t NMEA_LINE_MAX = 120;  // NMEA ist max. 82 Zeichen, etwas Reserve
char gLine[NMEA_LINE_MAX];
size_t gLineLen = 0;
bool gInSentence = false;

GgaData gGga;
String gLastGga;
uint32_t gSentences = 0;
uint32_t gChecksumErrors = 0;
uint32_t gRtcmBytes = 0;
bool gEcho = false;
Gnss::SentenceHandler gHandler = nullptr;

int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// Prüft "$...*HH". Liefert die Position von '*' oder -1.
int verifyChecksum(const char *s, size_t len) {
  const char *star = (const char *)memchr(s, '*', len);
  if (!star || star + 2 >= s + len) return -1;
  uint8_t sum = 0;
  for (const char *p = s + 1; p < star; p++) sum ^= (uint8_t)*p;
  int hi = hexVal(star[1]), lo = hexVal(star[2]);
  if (hi < 0 || lo < 0) return -1;
  return (sum == (uint8_t)((hi << 4) | lo)) ? (int)(star - s) : -1;
}

// "ddmm.mmmm" bzw. "dddmm.mmmm" in Dezimalgrad
double nmeaToDegrees(const char *v, char hemi) {
  if (!*v) return 0;
  double raw = atof(v);
  int deg = (int)(raw / 100);
  double deg_dec = deg + (raw - deg * 100) / 60.0;
  return (hemi == 'S' || hemi == 'W') ? -deg_dec : deg_dec;
}

// Zerlegt die Zeile (ohne Prüfsumme) in Felder. Ändert den Puffer.
size_t splitFields(char *s, char **fields, size_t maxFields) {
  size_t n = 0;
  fields[n++] = s;
  for (char *p = s; *p && n < maxFields; p++) {
    if (*p == ',') {
      *p = '\0';
      fields[n++] = p + 1;
    }
  }
  return n;
}

void parseGga(char *body) {
  // $xxGGA,time,lat,N/S,lon,E/W,quality,numSV,HDOP,alt,M,sep,M,diffAge,diffStation
  char *f[16];
  size_t n = splitFields(body, f, 16);
  if (n < 10) return;

  gGga.utcTime = f[1];
  gGga.latitude = nmeaToDegrees(f[2], f[3][0]);
  gGga.longitude = nmeaToDegrees(f[4], f[5][0]);
  gGga.fixQuality = (uint8_t)atoi(f[6]);
  gGga.satellites = (uint8_t)atoi(f[7]);
  gGga.hdop = atof(f[8]);
  gGga.altitude = atof(f[9]);
  gGga.geoidSep = (n > 11) ? atof(f[11]) : 0;
  gGga.diffAge = (n > 13 && *f[13]) ? atof(f[13]) : 0;
  gGga.receivedAt = millis();
  gGga.valid = true;
}

GstData gGst;
DopData gDop;
bool gReinitRunning = false, gReinitDropped = false, gReinitDone = false, gReinitTimeout = false;
uint32_t gReinitStart = 0, gReinitSeconds = 0;
Gnss::EpochHandler gEpochHandler = nullptr;

// Datum aus RMC (ddmmyy) als Tage seit 1970
int32_t gUtcDays = -1;
uint32_t gUtcDateAt = 0;

int32_t daysFromCivil(int y, unsigned m, unsigned d) {  // H. Hinnant, proleptisch gregorianisch
  y -= m <= 2;
  const int era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = (unsigned)(y - era * 400);
  const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + (int32_t)doe - 719468;
}

void parseRmc(char *body) {
  // $xxRMC,time,status,lat,N,lon,E,speed,course,date(ddmmyy),...
  char *f[14];
  size_t n = splitFields(body, f, 14);
  if (n < 10 || strlen(f[9]) != 6) return;
  int dd = (f[9][0] - '0') * 10 + (f[9][1] - '0');
  int mm = (f[9][2] - '0') * 10 + (f[9][3] - '0');
  int yy = (f[9][4] - '0') * 10 + (f[9][5] - '0');
  if (dd < 1 || dd > 31 || mm < 1 || mm > 12) return;
  // Ohne Fix meldet der LG290P ein Fantasiedatum (z. B. 2080-01-06): nur gültige
  // RMC (Status A) mit plausiblem Jahr übernehmen
  if (f[2][0] != 'A' || yy < 24 || yy > 79) return;
  gUtcDays = daysFromCivil(2000 + yy, mm, dd);
  gUtcDateAt = millis();
}

void parseGst(char *body) {
  // $xxGST,time,rms,stdMajor,stdMinor,orient,stdLat,stdLon,stdAlt
  char *f[10];
  size_t n = splitFields(body, f, 10);
  if (n < 9 || !*f[6]) return;
  gGst.stdLat = atof(f[6]);
  gGst.stdLon = atof(f[7]);
  gGst.stdAlt = atof(f[8]);
  gGst.receivedAt = millis();
  gGst.valid = true;
}

void parseGsa(char *body) {
  // $xxGSA,mode,fix,sv1..sv12,PDOP,HDOP,VDOP[,systemId] – der LG290P sendet je System eine GSA
  // mit denselben DOP-Werten
  char *f[20];
  size_t n = splitFields(body, f, 20);
  if (n < 18 || !*f[15] || !*f[17]) return;
  gDop.pdop = atof(f[15]);
  gDop.hdop = atof(f[16]);
  gDop.vdop = atof(f[17]);
  gDop.receivedAt = millis();
  gDop.valid = true;
}

// Signalstärke je System aus GSV, gesammelt über eine Epoche
SatSystemInfo gSysAcc[Gnss::SAT_SYSTEMS];
SatSystemInfo gSysSnapshot[Gnss::SAT_SYSTEMS];
const char *const SYSTEM_NAMES[Gnss::SAT_SYSTEMS] = {"GPS", "GLONASS", "Galileo", "BeiDou", "QZSS", "NavIC"};

int systemIndex(const char *talker) {
  if (!strncmp(talker, "GP", 2)) return 0;
  if (!strncmp(talker, "GL", 2)) return 1;
  if (!strncmp(talker, "GA", 2)) return 2;
  if (!strncmp(talker, "GB", 2) || !strncmp(talker, "BD", 2)) return 3;
  if (!strncmp(talker, "GQ", 2)) return 4;
  if (!strncmp(talker, "GI", 2)) return 5;
  return -1;
}

void parseGsv(char *body) {
  // $xxGSV,numMsg,msgNum,satsInView,{prn,elev,az,snr}x1..4[,signalId]
  int sys = systemIndex(body + 1);
  if (sys < 0) return;
  char *f[24];
  size_t n = splitFields(body, f, 24);
  if (n < 4) return;
  SatSystemInfo &acc = gSysAcc[sys];
  uint8_t inView = (uint8_t)atoi(f[3]);
  if (inView > acc.inView) acc.inView = inView;
  for (size_t i = 4; i + 3 < n; i += 4) {
    if (*f[i + 3]) {
      acc.snrSum += atoi(f[i + 3]);
      acc.snrCount++;
    }
  }
}

void publishSatEpoch() {
  // GSV kommt evtl. seltener als GGA: nur veröffentlichen, wenn neue Daten da sind
  bool any = false;
  for (int i = 0; i < Gnss::SAT_SYSTEMS; i++) any |= gSysAcc[i].inView > 0;
  if (!any) return;
  for (int i = 0; i < Gnss::SAT_SYSTEMS; i++) {
    gSysSnapshot[i] = gSysAcc[i];
    gSysAcc[i] = SatSystemInfo();
  }
}

// ---------- Konfiguration des Empfängers (Quectel PQTM-Befehle) ----------
// Ablauf: Rate lesen -> ggf. schreiben, GST-Ausgabe lesen -> ggf. einschalten,
// bei Änderungen im NVM speichern, Neustart nur wenn sich die Rate geändert hat.
// So wird der Flash des LG290P nur beschrieben, wenn sich wirklich etwas ändert.
// GST liefert die Standardabweichungen (Lage-/Höhenunsicherheit).
enum class CfgStep { Idle, WaitData, ReadRate, WriteRate, ReadGst, WriteGst, ReadGsa, WriteGsa, SaveParams, Done };
CfgStep gCfgStep = CfgStep::Idle;
uint16_t gWantIntervalMs = 0;
uint16_t gReceiverIntervalMs = 0;  // zuletzt vom Empfänger gemeldet
uint32_t gCfgSentAt = 0;
uint8_t gCfgTries = 0;
bool gCfgReplyOk = false;
bool gCfgReplyErr = false;
int gReceiverGstRate = -1;  // zuletzt gemeldete GST-Rate (-1 = unbekannt)
int gReceiverGsaRate = -1;  // zuletzt gemeldete GSA-Rate (-1 = unbekannt)
bool gGsaChanged = false;
bool gRateChanged = false;
bool gGstChanged = false;
constexpr uint32_t CFG_REPLY_TIMEOUT_MS = 1500;
constexpr uint8_t CFG_MAX_TRIES = 3;

void sendCommand(const char *body) {  // body ohne '$' und ohne Prüfsumme
  uint8_t sum = 0;
  for (const char *p = body; *p; p++) sum ^= (uint8_t)*p;
  char buf[96];
  int n = snprintf(buf, sizeof(buf), "$%s*%02X\r\n", body, sum);
  gnssSerial.write(reinterpret_cast<const uint8_t *>(buf), n);
}

void cfgSend(CfgStep step) {
  char body[48];
  switch (step) {
    case CfgStep::ReadRate: sendCommand("PQTMCFGFIXRATE,R"); break;
    case CfgStep::WriteRate:
      snprintf(body, sizeof(body), "PQTMCFGFIXRATE,W,%u", gWantIntervalMs);
      sendCommand(body);
      break;
    case CfgStep::ReadGst: sendCommand("PQTMCFGMSGRATE,R,GST"); break;
    case CfgStep::WriteGst: sendCommand("PQTMCFGMSGRATE,W,GST,1"); break;  // GST in jeder Epoche
    case CfgStep::ReadGsa: sendCommand("PQTMCFGMSGRATE,R,GSA"); break;
    case CfgStep::WriteGsa: sendCommand("PQTMCFGMSGRATE,W,GSA,1"); break;  // GSA (PDOP/VDOP) in jeder Epoche
    case CfgStep::SaveParams: sendCommand("PQTMSAVEPAR"); break;
    default: return;
  }
  gCfgStep = step;
  gCfgSentAt = millis();
  gCfgReplyOk = gCfgReplyErr = false;
}

// z. B. "$PQTMCFGFIXRATE,OK,200" oder "$PQTMSAVEPAR,OK" / ",ERROR,..."
void handleQuectelReply(char *body) {
  bool ok = strstr(body, ",OK") != nullptr;
  bool err = strstr(body, ",ERROR") != nullptr;
  if (strncmp(body, "$PQTMCFGFIXRATE", 15) == 0) {
    const char *val = strstr(body, ",OK,");
    if (val) gReceiverIntervalMs = (uint16_t)atoi(val + 4);
  } else if (strncmp(body, "$PQTMCFGMSGRATE", 15) == 0) {
    const char *val = strstr(body, ",OK,GST,");
    if (val) gReceiverGstRate = atoi(val + 8);
    val = strstr(body, ",OK,GSA,");
    if (val) gReceiverGsaRate = atoi(val + 8);
  } else if (strncmp(body, "$PQTMSAVEPAR", 12) != 0) {
    return;  // andere PQTM-Meldungen ignorieren
  }
  gCfgReplyOk |= ok;
  gCfgReplyErr |= err;
}

// Nach den Prüfungen: nur speichern, wenn sich etwas geändert hat
void cfgFinish() {
  if (gRateChanged || gGstChanged || gGsaChanged) {
    cfgSend(CfgStep::SaveParams);
  } else {
    gCfgStep = CfgStep::Done;
  }
}

bool cfgIsGstStep() { return gCfgStep == CfgStep::ReadGst || gCfgStep == CfgStep::WriteGst; }
bool cfgIsGsaStep() { return gCfgStep == CfgStep::ReadGsa || gCfgStep == CfgStep::WriteGsa; }

void cfgLoop() {
  switch (gCfgStep) {
    case CfgStep::Idle:
    case CfgStep::Done:
      return;

    case CfgStep::WaitData:  // erst konfigurieren, wenn der Empfänger spricht
      if (gSentences >= 5) {
        gCfgTries = 0;
        cfgSend(CfgStep::ReadRate);
      }
      return;

    default:
      break;
  }

  if (gCfgReplyErr) {
    if (cfgIsGstStep()) {
      LOGF("[GNSS] Empfaenger lehnt GST-Einstellung ab, Genauigkeit bleibt unbekannt.");
      cfgSend(CfgStep::ReadGsa);
    } else if (cfgIsGsaStep()) {
      LOGF("[GNSS] Empfaenger lehnt GSA-Einstellung ab, PDOP/VDOP bleiben unbekannt.");
      cfgFinish();
    } else {
      LOGF("[GNSS] Empfaenger meldet Fehler bei der Konfiguration.");
      gCfgStep = CfgStep::Done;
    }
    return;
  }

  if (gCfgReplyOk) {
    gCfgTries = 0;
    switch (gCfgStep) {
      case CfgStep::ReadRate:
        if (gReceiverIntervalMs == gWantIntervalMs) {
          LOGF("[GNSS] Ausgaberate %.0f Hz bereits eingestellt.", 1000.0 / gWantIntervalMs);
          cfgSend(CfgStep::ReadGst);
        } else {
          LOGF("[GNSS] Ausgaberate %u ms -> %u ms (%.0f Hz)", gReceiverIntervalMs, gWantIntervalMs,
                        1000.0 / gWantIntervalMs);
          cfgSend(CfgStep::WriteRate);
        }
        break;
      case CfgStep::WriteRate:
        gRateChanged = true;
        cfgSend(CfgStep::ReadGst);
        break;
      case CfgStep::ReadGst:
        if (gReceiverGstRate >= 1) {
          LOGF("[GNSS] GST (Genauigkeit) bereits eingeschaltet.");
          cfgSend(CfgStep::ReadGsa);
        } else {
          LOGF("[GNSS] Schalte GST (Genauigkeit) ein.");
          cfgSend(CfgStep::WriteGst);
        }
        break;
      case CfgStep::WriteGst:
        gGstChanged = true;
        cfgSend(CfgStep::ReadGsa);
        break;
      case CfgStep::ReadGsa:
        if (gReceiverGsaRate >= 1) {
          LOGF("[GNSS] GSA (PDOP/VDOP) bereits eingeschaltet.");
          cfgFinish();
        } else {
          LOGF("[GNSS] Schalte GSA (PDOP/VDOP) ein.");
          cfgSend(CfgStep::WriteGsa);
        }
        break;
      case CfgStep::WriteGsa:
        gGsaChanged = true;
        cfgFinish();
        break;
      case CfgStep::SaveParams:
        if (gRateChanged) {
          LOGF("[GNSS] Gespeichert, starte Empfaenger neu.");
          sendCommand("PQTMSRR");  // Neustart, damit die Rate wirksam wird
        } else {
          LOGF("[GNSS] Einstellungen im Empfaenger gespeichert.");
        }
        gCfgStep = CfgStep::Done;
        break;
      default:
        break;
    }
    return;
  }

  if (millis() - gCfgSentAt > CFG_REPLY_TIMEOUT_MS) {
    if (++gCfgTries >= CFG_MAX_TRIES) {
      if (cfgIsGstStep()) {
        LOGF("[GNSS] Keine Antwort auf GST-Befehl, Genauigkeit bleibt unbekannt.");
        gCfgTries = 0;
        cfgSend(CfgStep::ReadGsa);
      } else if (cfgIsGsaStep()) {
        LOGF("[GNSS] Keine Antwort auf GSA-Befehl, PDOP/VDOP bleiben unbekannt.");
        gCfgTries = 0;
        cfgFinish();
      } else {
        LOGF("[GNSS] Keine Antwort auf Konfigurationsbefehl, Rate unveraendert.");
        gCfgStep = CfgStep::Done;
      }
    } else {
      cfgSend(gCfgStep);  // erneut senden
    }
  }
}

void handleLine() {
  gLine[gLineLen] = '\0';
  int starPos = verifyChecksum(gLine, gLineLen);
  if (starPos < 0) {
    gChecksumErrors++;
    return;
  }
  gSentences++;
  if (gEcho) Serial.println(gLine);

  // Antworten auf Quectel-Befehle auswerten, nicht an Apps weitergeben
  if (strncmp(gLine, "$PQTM", 5) == 0) {
    gLine[starPos] = '\0';
    handleQuectelReply(gLine);
    return;
  }

  // Kopie mit CRLF für die Ausgabe (das Parsen verändert gLine)
  char out[NMEA_LINE_MAX + 2];
  memcpy(out, gLine, gLineLen);
  out[gLineLen] = '\r';
  out[gLineLen + 1] = '\n';
  size_t outLen = gLineLen + 2;

  // Satztyp: "$GNGGA", "$GPGGA", ... -> Zeichen 3..5
  bool isGga = false;
  if (gLineLen > 6) {
    const char *type = gLine + 3;
    if (strncmp(type, "GGA", 3) == 0) {
      gLastGga = String(gLine) + "\r\n";  // für den NTRIP-Caster
      gLine[starPos] = '\0';
      parseGga(gLine);
      if (gReinitRunning) {
        uint32_t el = millis() - gReinitStart;
        if (!gReinitDropped && el > 1000 && gGga.fixQuality != 4) gReinitDropped = true;
        bool fixBack = gGga.fixQuality == 4 && (gReinitDropped || el > 8000);  // FIX nie verloren: nach 8 s fertig
        if (fixBack || el > 300000) {
          gReinitRunning = false;
          gReinitDone = true;
          gReinitTimeout = !fixBack;
          gReinitSeconds = (el + 500) / 1000;
          if (fixBack && gReinitDropped) LOGF("[GNSS] Neu-Initialisierung: RTK FIX nach %lu s", (unsigned long)gReinitSeconds);
          else if (fixBack) LOGF("[GNSS] Neu-Initialisierung: FIX blieb bestehen, Loesung wurde nicht verworfen");
          else LOGF("[GNSS] Neu-Initialisierung: kein RTK FIX nach 5 min");
        }
      }
      publishSatEpoch();  // GGA beginnt beim LG290P eine neue Epoche
      isGga = true;
    } else if (strncmp(type, "RMC", 3) == 0) {
      gLine[starPos] = '\0';
      parseRmc(gLine);
    } else if (strncmp(type, "GST", 3) == 0) {
      gLine[starPos] = '\0';
      parseGst(gLine);
    } else if (strncmp(type, "GSA", 3) == 0) {
      gLine[starPos] = '\0';
      parseGsa(gLine);
    } else if (strncmp(type, "GSV", 3) == 0) {
      gLine[starPos] = '\0';
      parseGsv(gLine);
    }
  }

  // Erst nach dem Parsen weitergeben, damit Empfänger aktuelle Werte sehen
  if (gHandler) gHandler(out, outLen);
  if (isGga && gEpochHandler) gEpochHandler();
}
}  // namespace

namespace Gnss {

void begin(uint32_t baud, int rxPin, int txPin) {
  gnssSerial.setRxBufferSize(4096);  // vor begin() setzen
  gnssSerial.begin(baud, SERIAL_8N1, rxPin, txPin);
  LOGF("[GNSS] UART1 %lu Baud, RX=GPIO%d, TX=GPIO%d", (unsigned long)baud, rxPin, txPin);
}

void loop() {
  while (gnssSerial.available()) {
    char c = (char)gnssSerial.read();
    if (c == '$') {  // Satzanfang, auch mitten in einer kaputten Zeile
      gInSentence = true;
      gLineLen = 0;
    }
    if (!gInSentence) continue;  // Binärdaten (z. B. RTCM-Echo) ignorieren

    if (c == '\r' || c == '\n') {
      if (gLineLen > 0) handleLine();
      gInSentence = false;
      gLineLen = 0;
    } else if (gLineLen < NMEA_LINE_MAX - 1) {
      gLine[gLineLen++] = c;
    } else {  // zu lang, verwerfen
      gInSentence = false;
      gLineLen = 0;
    }
  }
  cfgLoop();
}

ReinitState reinitState() {
  ReinitState s;
  s.running = gReinitRunning;
  s.dropped = gReinitDropped;
  s.done = gReinitDone;
  s.timeout = gReinitTimeout;
  s.elapsedS = gReinitRunning ? (millis() - gReinitStart) / 1000 : gReinitSeconds;
  return s;
}

void reinitialize() {
  gReinitRunning = true;
  gReinitDropped = gReinitDone = gReinitTimeout = false;
  gReinitStart = millis();
  sendCommand("PQTMHOT");
  LOGF("[GNSS] Neu-Initialisierung angefordert (Hot Start)");
}

void setRate(uint8_t hz) {
  if (hz == 0 || hz > 20) return;
  gWantIntervalMs = 1000 / hz;
  gCfgStep = CfgStep::WaitData;
}

float receiverRateHz() { return gReceiverIntervalMs ? 1000.0f / gReceiverIntervalMs : 0; }

const GgaData &gga() { return gGga; }
const GstData &gst() { return gGst; }
const DopData &dop() { return gDop; }
const SatSystemInfo &satSystem(int index) { return gSysSnapshot[index]; }
const char *satSystemName(int index) { return SYSTEM_NAMES[index]; }
const String &lastGgaSentence() { return gLastGga; }

size_t writeCorrections(const uint8_t *data, size_t len) {
  size_t written = gnssSerial.write(data, len);
  gRtcmBytes += written;
  RtcmStats::feed(data, written);  // nur Diagnose: Nachrichtentypen zählen
  return written;
}

uint32_t nmeaSentences() { return gSentences; }
uint32_t checksumErrors() { return gChecksumErrors; }
uint32_t rtcmBytesWritten() { return gRtcmBytes; }

const char *fixQualityText(uint8_t q) {
  switch (q) {
    case 0: return "kein Fix";
    case 1: return "GPS (autonom)";
    case 2: return "DGPS";
    case 4: return "RTK FIX";
    case 5: return "RTK FLOAT";
    case 6: return "geschaetzt";
    default: return "?";
  }
}

void setEcho(bool on) { gEcho = on; }

size_t rewriteHeight(const char *in, size_t len, char *out, size_t outMax, double newAlt, double newSep) {
  auto copyRaw = [&]() {
    size_t n = len < outMax ? len : outMax;
    memcpy(out, in, n);
    return n;
  };
  bool isGga = len > 6 && strncmp(in + 3, "GGA", 3) == 0;
  bool isGns = len > 6 && strncmp(in + 3, "GNS", 3) == 0;
  if (!isGga && !isGns) return copyRaw();
  const char *end = (const char *)memchr(in, '*', len);
  if (!end || in[0] != '$') return copyRaw();

  // Felder zwischen '$' und '*' zerlegen
  constexpr int MAXF = 20;
  const char *fs[MAXF];
  int fl[MAXF];
  int nf = 0;
  const char *p = in + 1;
  while (nf < MAXF) {
    const char *c = (const char *)memchr(p, ',', end - p);
    const char *e = c ? c : end;
    fs[nf] = p;
    fl[nf] = e - p;
    nf++;
    if (!c) break;
    p = c + 1;
  }
  const int altIdx = 9;
  const int sepIdx = isGga ? 11 : 10;
  if (nf <= sepIdx || fl[altIdx] == 0) return copyRaw();  // kein Fix: unverändert

  char altBuf[24], sepBuf[24];
  if (!isnan(newAlt)) snprintf(altBuf, sizeof(altBuf), "%.4f", newAlt);
  if (!isnan(newSep)) snprintf(sepBuf, sizeof(sepBuf), "%.4f", newSep);

  char body[NMEA_LINE_MAX + 16];
  size_t bl = 0;
  for (int k = 0; k < nf; k++) {
    const char *src = fs[k];
    int sl = fl[k];
    if (k == altIdx && !isnan(newAlt)) {
      src = altBuf;
      sl = strlen(altBuf);
    } else if (k == sepIdx && !isnan(newSep)) {
      src = sepBuf;
      sl = strlen(sepBuf);
    }
    if (bl + sl + 2 >= sizeof(body)) return copyRaw();
    if (k) body[bl++] = ',';
    memcpy(body + bl, src, sl);
    bl += sl;
  }
  body[bl] = '\0';
  uint8_t sum = 0;
  for (size_t k = 0; k < bl; k++) sum ^= (uint8_t)body[k];
  int m = snprintf(out, outMax, "$%s*%02X\r\n", body, sum);
  return (m > 0 && (size_t)m < outMax) ? (size_t)m : copyRaw();
}

void onSentence(SentenceHandler handler) { gHandler = handler; }
void onEpoch(EpochHandler handler) { gEpochHandler = handler; }

bool utcValid() {
  return gUtcDays >= 0 && gGga.valid && gGga.utcTime.length() >= 6 && millis() - gUtcDateAt < 600000;
}

uint64_t utcMsAt(uint32_t ms) {
  if (!utcValid()) return 0;
  const char *t = gGga.utcTime.c_str();  // hhmmss.ss
  uint32_t sec = ((t[0] - '0') * 10 + (t[1] - '0')) * 3600 + ((t[2] - '0') * 10 + (t[3] - '0')) * 60 +
                 (t[4] - '0') * 10 + (t[5] - '0');
  uint32_t frac = (gGga.utcTime.length() > 7) ? (uint32_t)(atof(t + 6) * 1000) : 0;
  uint64_t atFix = (uint64_t)gUtcDays * 86400000ULL + sec * 1000ULL + frac;
  return atFix + (int32_t)(ms - gGga.receivedAt);
}

String formatLocal(uint64_t utcMs, bool compact, bool withZone) {
  if (utcMs == 0) return String();
  static bool tzSet = false;
  if (!tzSet) {  // Mitteleuropa: MEZ, Sommerzeit letzter So im März 2 Uhr bis letzter So im Oktober 3 Uhr
    setenv("TZ", "CET-1CEST,M3.5.0,M10.5.0/3", 1);
    tzset();
    tzSet = true;
  }
  time_t s = (time_t)(utcMs / 1000);
  struct tm tm;
  localtime_r(&s, &tm);
  char buf[64];
  if (compact)
    strftime(buf, sizeof(buf), "%Y-%m-%d_%H%M%S", &tm);
  else
    snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d.%03u%s", tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
             tm.tm_hour, tm.tm_min, tm.tm_sec, (unsigned)(utcMs % 1000),
             withZone ? (tm.tm_isdst > 0 ? " MESZ" : " MEZ") : "");
  return String(buf);
}

String formatUtc(uint64_t utcMs, bool compact) {
  if (utcMs == 0) return String();
  time_t s = (time_t)(utcMs / 1000);
  struct tm tm;
  gmtime_r(&s, &tm);
  char buf[64];
  if (compact)
    strftime(buf, sizeof(buf), "%Y-%m-%d_%H%M%S", &tm);
  else
    snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d.%03u", tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
             tm.tm_hour, tm.tm_min, tm.tm_sec, (unsigned)(utcMs % 1000));
  return String(buf);
}

}  // namespace Gnss
