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

// In der Lösung verwendete Satelliten (aus GSA), gesammelt über eine Epoche
struct UsedSat {
  uint8_t sys, prn;
};
constexpr size_t MAX_USED = 80;
UsedSat gUsedAcc[MAX_USED], gUsedSnap[MAX_USED];
size_t gUsedAccN = 0, gUsedSnapN = 0;

void parseGsa(char *body) {
  // $xxGSA,mode,fix,sv1..sv12,PDOP,HDOP,VDOP[,systemId] – der LG290P sendet je System eine GSA
  // mit denselben DOP-Werten
  char *f[20];
  size_t n = splitFields(body, f, 20);
  if (n >= 19) {
    int sys = atoi(f[18]) - 1;  // System-ID 1..6
    if (sys >= 0 && sys < Gnss::SAT_SYSTEMS)
      for (int i = 3; i <= 14; i++)
        if (*f[i] && gUsedAccN < MAX_USED) gUsedAcc[gUsedAccN++] = {(uint8_t)sys, (uint8_t)atoi(f[i])};
  }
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

// Satelliten je Epoche
constexpr size_t MAX_SATS = 120;
Gnss::SatInfo gSatAcc[MAX_SATS], gSatSnap[MAX_SATS];
size_t gSatAccN = 0, gSatSnapN = 0;
const char *const BAND_NAMES[Gnss::SAT_SYSTEMS] = {"L1,L2,L5", "G1,G2", "E1,E5a,E5b,E6", "B1I,B1C,B2I,B2a,B2b,B3I",
                                                   "L1,L2,L5", "L5"};

// NMEA-Signal-ID (LG290P, NMEA 4.11) auf Bandspalte abbilden, -1 = unbekannt
int bandSlot(int sys, char sig) {
  switch (sys) {
    case 0:
    case 4: return sig == '1' ? 0 : sig == '6' ? 1 : sig == '8' ? 2 : -1;  // GPS, QZSS: L1 C/A, L2C, L5-Q
    case 1: return sig == '1' ? 0 : sig == '3' ? 1 : -1;                   // GLONASS G1, G2
    case 2: return sig == '7' ? 0 : sig == '1' ? 1 : sig == '2' ? 2 : sig == '5' ? 3 : -1;  // E1, E5a, E5b, E6
    case 3:
      return sig == '1' ? 0 : sig == '3' ? 1 : sig == 'B' ? 2 : sig == '5' ? 3 : sig == '6' ? 4 : sig == '8' ? 5 : -1;
    case 5: return sig == '1' ? 0 : -1;  // NavIC L5
    default: return -1;
  }
}

Gnss::SatInfo *satSlot(int sys, int prn) {
  for (size_t i = 0; i < gSatAccN; i++)
    if (gSatAcc[i].sys == sys && gSatAcc[i].prn == prn) return &gSatAcc[i];
  if (gSatAccN >= MAX_SATS) return nullptr;
  Gnss::SatInfo &s = gSatAcc[gSatAccN++];
  s = Gnss::SatInfo();
  s.sys = sys;
  s.prn = prn;
  return &s;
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
  // Signal-ID steht als letztes Feld, wenn nach den Vierergruppen genau eines übrig ist
  int slot = 0;
  size_t groupsEnd = n;
  if ((n - 4) % 4 == 1) {
    groupsEnd = n - 1;
    slot = bandSlot(sys, f[n - 1][0]);
  }
  for (size_t i = 4; i + 3 < groupsEnd; i += 4) {
    if (*f[i + 3]) {
      acc.snrSum += atoi(f[i + 3]);
      acc.snrCount++;
    }
    if (!*f[i]) continue;
    Gnss::SatInfo *s = satSlot(sys, atoi(f[i]));
    if (!s) continue;
    if (*f[i + 1]) s->elev = (int8_t)atoi(f[i + 1]);
    if (*f[i + 2]) s->az = (int16_t)atoi(f[i + 2]);
    if (slot >= 0 && *f[i + 3]) s->cn0[slot] = (uint8_t)atoi(f[i + 3]);
  }
}

void publishSatEpoch() {
  if (gUsedAccN) {  // GSA je Epoche
    memcpy(gUsedSnap, gUsedAcc, gUsedAccN * sizeof(UsedSat));
    gUsedSnapN = gUsedAccN;
    gUsedAccN = 0;
  }
  // GSV kommt evtl. seltener als GGA: nur veröffentlichen, wenn neue Daten da sind
  bool any = false;
  for (int i = 0; i < Gnss::SAT_SYSTEMS; i++) any |= gSysAcc[i].inView > 0;
  if (!any) return;
  for (int i = 0; i < Gnss::SAT_SYSTEMS; i++) {
    gSysSnapshot[i] = gSysAcc[i];
    gSysAcc[i] = SatSystemInfo();
  }
  memcpy(gSatSnap, gSatAcc, gSatAccN * sizeof(Gnss::SatInfo));
  gSatSnapN = gSatAccN;
  gSatAccN = 0;
}

// ---------- Konfiguration des Empfängers (Quectel PQTM-Befehle) ----------
// Ablauf: Rate lesen -> ggf. schreiben, GST-Ausgabe lesen -> ggf. einschalten,
// bei Änderungen im NVM speichern, Neustart nur wenn sich die Rate geändert hat.
// So wird der Flash des LG290P nur beschrieben, wenn sich wirklich etwas ändert.
// GST liefert die Standardabweichungen (Lage-/Höhenunsicherheit).
enum class CfgStep {
  Idle, WaitData, ReadRate, WriteRate, ReadGst, WriteGst, ReadGsa, WriteGsa,
  ReadEle, WriteEle, ReadRtcm, WriteRtcm, SaveParams, Done
};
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
bool gEleChanged = false;
bool gRtcmChanged = false;
float gWantEle = 10.0f;
float gReceiverEle = NAN;
int gReceiverMsmType = -1, gReceiverEphMode = -1;
// Rohdaten
bool gRawWant = false, gRawApplied = false;
uint32_t gRawAppliedAt = 0, gRawLastFrameAt = 0, gRawFrames = 0;
Gnss::RawHandler gRawHandler = nullptr;
constexpr uint32_t CFG_REPLY_TIMEOUT_MS = 1500;
constexpr uint8_t CFG_MAX_TRIES = 3;

void sendCommand(const char *body) {  // body ohne '$' und ohne Prüfsumme
  uint8_t sum = 0;
  for (const char *p = body; *p; p++) sum ^= (uint8_t)*p;
  char buf[96];
  int n = snprintf(buf, sizeof(buf), "$%s*%02X\r\n", body, sum);
  gnssSerial.write(reinterpret_cast<const uint8_t *>(buf), n);
}

bool cfgIsGstStep() { return gCfgStep == CfgStep::ReadGst || gCfgStep == CfgStep::WriteGst; }
bool cfgIsGsaStep() { return gCfgStep == CfgStep::ReadGsa || gCfgStep == CfgStep::WriteGsa; }
bool cfgIsMsgRateStep() { return cfgIsGstStep() || cfgIsGsaStep(); }

void cfgSend(CfgStep step) {
  char body[64];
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
    case CfgStep::ReadEle: sendCommand("PQTMCFGELETHD,R"); break;
    case CfgStep::WriteEle:
      snprintf(body, sizeof(body), "PQTMCFGELETHD,W,%.1f", gWantEle);
      sendCommand(body);
      break;
    case CfgStep::ReadRtcm: sendCommand("PQTMCFGRTCM,R"); break;
    // MSM7 (volle Auflösung für PPK), Ephemeriden bei jeder Aktualisierung
    case CfgStep::WriteRtcm: sendCommand("PQTMCFGRTCM,W,7,0,-90,07,06,1,0"); break;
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
    if (!cfgIsMsgRateStep()) return;  // Antworten auf die Rohdaten-Befehle nicht als Konfigurationsantwort werten
  } else if (strncmp(body, "$PQTMCFGELETHD", 14) == 0) {
    const char *val = strstr(body, ",OK,");
    if (val) gReceiverEle = atof(val + 4);
  } else if (strncmp(body, "$PQTMCFGRTCM", 12) == 0) {
    const char *val = strstr(body, ",OK,");  // OK,<MSM_Type>,<Mode>,<Elev>,07,06,<EPH_Mode>,<EPH_Int>
    if (val) {
      char tmp[64];
      strlcpy(tmp, val + 4, sizeof(tmp));
      char *f[8];
      size_t n = splitFields(tmp, f, 8);
      gReceiverMsmType = n > 0 ? atoi(f[0]) : -1;
      gReceiverEphMode = n > 5 ? atoi(f[5]) : -1;
    }
  } else if (strncmp(body, "$PQTMSAVEPAR", 12) != 0) {
    return;  // andere PQTM-Meldungen ignorieren
  }
  gCfgReplyOk |= ok;
  gCfgReplyErr |= err;
}

// Nach den Prüfungen: nur speichern, wenn sich etwas geändert hat
void cfgFinish() {
  if (gRateChanged || gGstChanged || gGsaChanged || gEleChanged || gRtcmChanged) {
    cfgSend(CfgStep::SaveParams);
  } else {
    gCfgStep = CfgStep::Done;
  }
}

// Fehler oder keine Antwort: diesen Punkt überspringen und mit dem nächsten weitermachen
void cfgSkip() {
  gCfgTries = 0;
  if (cfgIsGstStep()) {
    LOGF("[GNSS] GST-Einstellung nicht moeglich, Genauigkeit bleibt unbekannt.");
    cfgSend(CfgStep::ReadGsa);
  } else if (cfgIsGsaStep()) {
    LOGF("[GNSS] GSA-Einstellung nicht moeglich, PDOP/VDOP bleiben unbekannt.");
    cfgSend(CfgStep::ReadEle);
  } else if (gCfgStep == CfgStep::ReadEle || gCfgStep == CfgStep::WriteEle) {
    LOGF("[GNSS] Elevationsmaske nicht einstellbar (Empfaenger-Firmware zu alt?).");
    cfgSend(CfgStep::ReadRtcm);
  } else if (gCfgStep == CfgStep::ReadRtcm || gCfgStep == CfgStep::WriteRtcm) {
    LOGF("[GNSS] RTCM-Ausgabe (MSM7) nicht einstellbar, Rohdaten ggf. nur MSM4.");
    cfgFinish();
  } else {
    LOGF("[GNSS] Empfaenger antwortet nicht bzw. meldet Fehler bei der Konfiguration.");
    gCfgStep = CfgStep::Done;
  }
}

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
    cfgSkip();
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
          cfgSend(CfgStep::ReadEle);
        } else {
          LOGF("[GNSS] Schalte GSA (PDOP/VDOP) ein.");
          cfgSend(CfgStep::WriteGsa);
        }
        break;
      case CfgStep::WriteGsa:
        gGsaChanged = true;
        cfgSend(CfgStep::ReadEle);
        break;
      case CfgStep::ReadEle:
        if (!isnan(gReceiverEle) && fabsf(gReceiverEle - gWantEle) < 0.05f) {
          cfgSend(CfgStep::ReadRtcm);
        } else {
          LOGF("[GNSS] Elevationsmaske %.1f -> %.1f Grad", gReceiverEle, gWantEle);
          cfgSend(CfgStep::WriteEle);
        }
        break;
      case CfgStep::WriteEle:
        gEleChanged = true;
        gReceiverEle = gWantEle;
        cfgSend(CfgStep::ReadRtcm);
        break;
      case CfgStep::ReadRtcm:
        if (gReceiverMsmType == 7 && gReceiverEphMode == 1) {
          cfgFinish();
        } else {
          LOGF("[GNSS] RTCM-Ausgabe auf MSM7 mit Ephemeriden einstellen (fuer PPK).");
          cfgSend(CfgStep::WriteRtcm);
        }
        break;
      case CfgStep::WriteRtcm:
        gRtcmChanged = true;
        cfgFinish();
        break;
      case CfgStep::SaveParams:
        if (gRateChanged || gRtcmChanged) {
          LOGF("[GNSS] Gespeichert, starte Empfaenger neu.");
          sendCommand("PQTMSRR");  // Neustart, damit Rate bzw. RTCM-Einstellung wirksam werden
          gRawAppliedAt = 0;       // Rohdatenausgabe danach neu einschalten
        } else {
          LOGF("[GNSS] Einstellungen im Empfaenger gespeichert.");
        }
        gRateChanged = gGstChanged = gGsaChanged = gEleChanged = gRtcmChanged = false;
        gCfgStep = CfgStep::Done;
        break;
      default:
        break;
    }
    return;
  }

  if (millis() - gCfgSentAt > CFG_REPLY_TIMEOUT_MS) {
    if (++gCfgTries >= CFG_MAX_TRIES) {
      cfgSkip();
    } else {
      cfgSend(gCfgStep);  // erneut senden
    }
  }
}

// ---------- Rohdaten (RTCM3 vom Empfänger) ----------
// Befehle für die Rohdatenausgabe werden nacheinander mit kurzem Abstand gesendet
constexpr size_t RAW_CMD_MAX = 12;
String gRawCmds[RAW_CMD_MAX];
size_t gRawCmdN = 0, gRawCmdPos = 0;
uint32_t gRawCmdAt = 0;

void rawQueue(bool on) {
  static const char *const MSM[] = {"RTCM3-107X", "RTCM3-108X", "RTCM3-109X", "RTCM3-111X", "RTCM3-112X"};
  static const char *const EPH[] = {"RTCM3-1019", "RTCM3-1020", "RTCM3-1042", "RTCM3-1044", "RTCM3-1046"};
  // einmal pro Sekunde: alle N Positionsepochen
  unsigned n = gWantIntervalMs ? max(1u, 1000u / gWantIntervalMs) : 1;
  gRawCmdN = gRawCmdPos = 0;
  char b[64];
  for (const char *m : MSM) {
    if (on) snprintf(b, sizeof(b), "PQTMCFGMSGRATE,W,%s,%u,0", m, n);
    else snprintf(b, sizeof(b), "PQTMCFGMSGRATE,W,%s,0", m);
    gRawCmds[gRawCmdN++] = b;
  }
  for (const char *m : EPH) {
    snprintf(b, sizeof(b), "PQTMCFGMSGRATE,W,%s,%u", m, on ? n : 0);
    gRawCmds[gRawCmdN++] = b;
  }
  gRawApplied = on;
  gRawAppliedAt = millis();
  LOGF("[GNSS] Rohdatenausgabe (RTCM3 MSM7) %s", on ? "ein" : "aus");
}

void rawLoop() {
  if (gRawCmdPos < gRawCmdN) {
    if (millis() - gRawCmdAt >= 80) {
      sendCommand(gRawCmds[gRawCmdPos++].c_str());
      gRawCmdAt = millis();
    }
    return;
  }
  if (gCfgStep != CfgStep::Done) return;  // erst nach der Grundkonfiguration
  uint32_t now = millis();
  bool flowing = gRawLastFrameAt && now - gRawLastFrameAt < 3000;
  if (gRawWant != gRawApplied || gRawAppliedAt == 0) {
    if (gRawWant || gRawAppliedAt == 0 || flowing) rawQueue(gRawWant);
    else gRawApplied = false;
    return;
  }
  // Überwachung: Empfänger neu gestartet oder Befehl verloren -> erneut senden (höchstens alle 15 s)
  if (now - gRawAppliedAt > 15000 && (gRawWant ? !flowing : flowing)) rawQueue(gRawWant);
}

uint32_t crc24q(const uint8_t *d, size_t len) {
  uint32_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint32_t)d[i] << 16;
    for (int b = 0; b < 8; b++) {
      crc <<= 1;
      if (crc & 0x1000000) crc ^= 0x1864CFB;
    }
  }
  return crc & 0xFFFFFF;
}

constexpr size_t RTCM_MAX = 3 + 1023 + 3;
uint8_t gRtcm[RTCM_MAX];
size_t gRtcmLen = 0, gRtcmNeed = 0;
bool gInRtcm = false;

// Liefert true, solange das Byte zu einer RTCM-Nachricht gehört
bool rtcmByte(uint8_t c) {
  if (!gInRtcm) return false;
  gRtcm[gRtcmLen++] = c;
  if (gRtcmLen == 3) {
    size_t payload = ((gRtcm[1] & 0x03) << 8) | gRtcm[2];
    if (gRtcm[1] & 0xFC) {  // reservierte Bits gesetzt: keine RTCM-Nachricht
      gInRtcm = false;
      return true;
    }
    gRtcmNeed = 3 + payload + 3;
  }
  if (gRtcmLen >= 3 && gRtcmLen == gRtcmNeed) {
    gInRtcm = false;
    uint32_t crc = ((uint32_t)gRtcm[gRtcmLen - 3] << 16) | ((uint32_t)gRtcm[gRtcmLen - 2] << 8) | gRtcm[gRtcmLen - 1];
    if (crc24q(gRtcm, gRtcmLen - 3) == crc) {
      gRawFrames++;
      gRawLastFrameAt = millis();
      if (gRawHandler) gRawHandler(gRtcm, gRtcmLen);
    }
  }
  return true;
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
  gnssSerial.setRxBufferSize(16384);  // Rohdaten (MSM7) kommen in Schüben von einigen KB  // vor begin() setzen
  gnssSerial.begin(baud, SERIAL_8N1, rxPin, txPin);
  LOGF("[GNSS] UART1 %lu Baud, RX=GPIO%d, TX=GPIO%d", (unsigned long)baud, rxPin, txPin);
}

void loop() {
  while (gnssSerial.available()) {
    char c = (char)gnssSerial.read();
    if (rtcmByte((uint8_t)c)) continue;
    if (!gInSentence && (uint8_t)c == 0xD3) {  // Beginn einer RTCM3-Nachricht (Rohdaten)
      gInRtcm = true;
      gRtcmLen = 0;
      rtcmByte((uint8_t)c);
      continue;
    }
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
  rawLoop();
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

void setRawOutput(bool on) { gRawWant = on; }
bool rawOutput() { return gRawWant; }
bool rawFlowing() { return gRawLastFrameAt && millis() - gRawLastFrameAt < 3000; }
void onRawFrame(RawHandler handler) { gRawHandler = handler; }
uint32_t rawFrames() { return gRawFrames; }

void setElevationMask(float deg) {
  gWantEle = constrain(deg, -90.0f, 90.0f);
  if (gCfgStep == CfgStep::Done) {  // im laufenden Betrieb nur die Maske prüfen und ggf. schreiben
    gCfgTries = 0;
    cfgSend(CfgStep::ReadEle);
  }
}
float receiverElevationMask() { return gReceiverEle; }

size_t satellites(SatInfo *out, size_t max) {
  size_t n = min(max, gSatSnapN);
  for (size_t i = 0; i < n; i++) {
    out[i] = gSatSnap[i];
    out[i].used = false;
    for (size_t k = 0; k < gUsedSnapN; k++)
      if (gUsedSnap[k].sys == out[i].sys && gUsedSnap[k].prn == out[i].prn) out[i].used = true;
  }
  return n;
}
const char *bandNames(int sys) { return sys >= 0 && sys < SAT_SYSTEMS ? BAND_NAMES[sys] : ""; }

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
