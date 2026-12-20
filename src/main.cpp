// RTK-Rover Firmware: ESP32-S3-DevKitC-1 N16R8 + Waveshare LG290P
//
// Ablauf im Feld:
//   iPhone-Hotspot -> ESP32 holt SAPOS-Korrekturen (NTRIP) -> LG290P rechnet RTK
//   -> ESP32 gibt die korrigierte Position (NMEA) per Bluetooth LE und TCP an
//      QField / SW Maps auf dem iPhone weiter.
//
// Statusausgabe alle 5 s auf dem seriellen Monitor (115200 Baud).
// Eingabe im Monitor: "e" schaltet die NMEA-Ausgabe ein/aus, "c" zeigt die Konfiguration.

#include <Arduino.h>

#include "config.h"
#include "geo.h"
#include "gnss.h"
#include "height_out.h"
#include "ntrip_client.h"
#include "ota.h"
#include "pins.h"
#include "position_out.h"
#include "raw_log.h"
#include "rtcm_stats.h"
#include "sd_logger.h"
#include "status_led.h"
#include "survey.h"
#include "syslog.h"
#include "web_ui.h"
#include "version.h"
#include "wifi_manager.h"

namespace {
constexpr uint32_t STATUS_INTERVAL_MS = 5000;
uint32_t lastStatus = 0;
bool nmeaEcho = false;

void printStatus() {
  const GgaData &g = Gnss::gga();
  Serial.println(F("------------------------------------------------"));
  Serial.printf("WLAN:  %s\n", WifiManager::statusText().c_str());

  if (!g.valid) {
    Serial.printf("GNSS:  keine GGA empfangen (Saetze ok: %lu, Pruefsummenfehler: %lu)\n",
                  (unsigned long)Gnss::nmeaSentences(), (unsigned long)Gnss::checksumErrors());
  } else {
    Serial.printf("GNSS:  %s | Sat %u | HDOP %.2f | Alter %.1f s | UTC %s\n",
                  Gnss::fixQualityText(g.fixQuality), g.satellites, g.hdop, g.diffAge, g.utcTime.c_str());
    Serial.printf("       %.8f, %.8f, %.3f m | Rate %.0f Hz\n", g.latitude, g.longitude, g.altitude,
                  Gnss::receiverRateHz());
  }

  Serial.printf("NTRIP: %s | %lu Bytes RTCM | %lu Reconnects", NtripClient::stateText(),
                (unsigned long)NtripClient::bytesReceived(), (unsigned long)NtripClient::reconnects());
  if (!NtripClient::lastError().isEmpty()) Serial.printf(" | Fehler: %s", NtripClient::lastError().c_str());
  Serial.println();
  if (RtcmStats::messages())
    Serial.printf("RTCM:  %s%s\n", RtcmStats::summary().c_str(),
                  RtcmStats::seen(1023) ? "  -> 1023 (Hoehe) vorhanden" : "");
  {
    const HeightOut::State &h = HeightOut::state();
    if (h.hasFix) {
      Serial.printf("Hoehe: an Apps %.3f m [%s]", h.hOut, h.code.c_str());
      if (h.nhnValid)
        Serial.printf(" | NHN %.3f m (Korrektur %.3f m, %s)", h.hNhn, h.hNhn - h.hEll, h.nhnSource.c_str());
      if (h.gridValid) Serial.printf(" | GCG2016 %.3f m", -h.gridN);
      Serial.printf(" | UTM32 E %.3f N %.3f\n", h.utmE, h.utmN);
      if (!h.warning.isEmpty()) Serial.printf("       WARNUNG: %s\n", h.warning.c_str());
    }
  }
  Serial.printf("Apps:  TCP %u, Bluetooth %u verbunden", (unsigned)PositionOut::tcpClients(),
                (unsigned)PositionOut::bleClients());
  if (PositionOut::externalRtcmBytes() > 0)
    Serial.printf(" | %lu Bytes RTCM von App", (unsigned long)PositionOut::externalRtcmBytes());
  Serial.println();
  SdLogger::Status sd = SdLogger::status();
  if (sd.mounted)
    Serial.printf("SD:    %s, %.1f GB frei%s\n", sd.fsType.c_str(), sd.freeBytes / 1e9,
                  sd.recording ? (" | Aufzeichnung " + sd.session).c_str() : "");
  else
    Serial.println(F("SD:    keine Karte"));
  Serial.printf("Heap:  %lu frei, PSRAM %lu frei\n", (unsigned long)ESP.getFreeHeap(),
                (unsigned long)ESP.getFreePsram());
}

// Jeder NMEA-Satz: an Apps und SD-Karte
// Die SD-Karte bekommt immer die Rohdaten des Empfängers. Die Apps bekommen die
// gewählte Höhe (NHN/ellipsoidisch/Empfänger, auf Wunsch mit Stabkorrektur).
void onNmeaSentence(const char *data, size_t len) {
  SdLogger::onSentence(data, len);
  if (len > 6 && (strncmp(data + 3, "GGA", 3) == 0 || strncmp(data + 3, "GNS", 3) == 0)) {
    if (strncmp(data + 3, "GGA", 3) == 0) HeightOut::update();
    char out[200];
    size_t n = HeightOut::rewrite(data, len, out, sizeof(out));
    PositionOut::send(out, n);
  } else {
    PositionOut::send(data, len);
  }
}

// Betriebsmodus über Kippschalter (GPIO4 gegen GND): geschlossen = RTK, offen = Nur GNSS.
// Der Schalter ist Pflicht und bestimmt immer den Modus. Im Modus
// Nur GNSS sucht der Rover keinen Hotspot und öffnet sofort sein eigenes WLAN.

int8_t swCandidate = -1;
uint32_t swCandidateSince = 0;

void applyMode(bool rtk) {
  config.ntripEnabled = rtk;
  NtripClient::setEnabled(rtk);
  WifiManager::setOffline(!rtk);
}

void handleModeSwitch(bool immediate = false) {
  int8_t raw = digitalRead(PIN_MODE_SWITCH) == LOW ? 1 : 0;
  if (raw != swCandidate) {
    swCandidate = raw;
    swCandidateSince = millis();
    if (!immediate) return;
  }
  if (!immediate && millis() - swCandidateSince < 80) return;  // Entprellen
  if (raw == modeSwitchState) return;
  modeSwitchState = raw;
  LOGF("[Schalter] auf %s -> Modus %s", raw ? "I" : "0", raw ? "RTK (Hotspot + SAPOS)" : "Nur GNSS (offline, eigenes WLAN)");
  applyMode(raw == 1);
}

// Jede Positionsepoche: Track-Zeile, Fix-Wechsel ins Systemprotokoll
uint8_t lastFix = 255;
void onGnssEpoch() {
  HeightOut::update();
  Survey::onEpoch();
  SdLogger::onEpoch();
  uint8_t fix = Gnss::gga().fixQuality;
  if (fix != lastFix) {
    LOGF("[GNSS] Fix: %s (%u Satelliten, HDOP %.2f)", Gnss::fixQualityText(fix), Gnss::gga().satellites,
         Gnss::gga().hdop);
    lastFix = fix;
  }
}

// Aufzeichnung automatisch starten, sobald Karte und (möglichst) GNSS-Zeit da sind
bool autoStartDone = false;
void handleAutoStart() {
  if (!config.logAutoStart || autoStartDone) return;
  SdLogger::Status s = SdLogger::status();
  if (!s.mounted || s.recording) return;
  if (!Gnss::utcValid() && millis() < 90000) return;  // max. 90 s auf die Uhrzeit warten
  SdLogger::Options opt;
  opt.track = config.logTrack;
  opt.nmea = config.logNmea;
  opt.trackIntervalMs = config.logTrackIntervalMs;
  SdLogger::startRecording(opt);
  autoStartDone = true;
}

void handleSerialInput() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == 'e') {
      nmeaEcho = !nmeaEcho;
      Gnss::setEcho(nmeaEcho);
      Serial.printf("NMEA-Ausgabe %s\n", nmeaEcho ? "an" : "aus");
    } else if (c == 'c') {
      Config::print(Serial);
    }
  }
}
}  // namespace

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);

  Serial.printf("\n=== RTK-Rover Firmware v%s ===\n", FW_VERSION);
  Serial.printf("Flash %.0f MB, PSRAM %.1f MB\n", ESP.getFlashChipSize() / 1048576.0,
                ESP.getPsramSize() / 1048576.0);

  SysLog::begin();
  LOGF("[System] Start, Firmware v%s, Neustartgrund %d", FW_VERSION, (int)esp_reset_reason());

  Config::load();
  StatusLed::begin();  // nach Config::load(), damit die eingestellte Helligkeit gilt
  Ota::begin();
  Config::print(Serial);

  // SD-Karte: Systemprotokoll sofort, Track/NMEA bei laufender Aufzeichnung
  SdLogger::begin(PIN_SD_CS, PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI);

  // GNSS-Empfänger: jeder gültige NMEA-Satz geht an die Apps und auf die SD-Karte
  Gnss::begin(config.gnssBaud, PIN_GNSS_RX, PIN_GNSS_TX);
  Gnss::setElevationMask(config.elevMaskDeg);
  RawLog::begin();
  Gnss::onSentence(onNmeaSentence);
  Gnss::onEpoch(onGnssEpoch);
  Gnss::setRate(config.gnssRateHz);

  // WLAN: nur der Handy-Hotspot (optional mit fester IP im iPhone-Netz)
  IPAddress hsIp;
  if (config.hotspotStaticIp && hsIp.fromString(config.hotspotIp)) {
    WifiManager::addNetwork(config.hotspotSsid, config.hotspotPassword, hsIp, IPAddress(172, 20, 10, 1),
                            IPAddress(255, 255, 255, 240));
  } else {
    WifiManager::addNetwork(config.hotspotSsid, config.hotspotPassword);
  }
  // Kippschalter vor dem WLAN lesen: offen = gar nicht erst nach dem Hotspot suchen
  pinMode(PIN_MODE_SWITCH, INPUT_PULLUP);
  delay(5);
  bool startOffline = digitalRead(PIN_MODE_SWITCH) == HIGH;
  config.ntripEnabled = !startOffline;
  WifiManager::begin(config.deviceName, config.apPassword, startOffline);
  WebUi::begin();

  // Ausgabe an die Apps
  PositionOut::beginTcp(config.tcpPort);
  if (config.bleEnabled) PositionOut::beginBle(config.deviceName);

  // SAPOS über NTRIP
  NtripClient::Settings ns;
  ns.host = config.ntripHost;
  ns.port = config.ntripPort;
  ns.mountpoint = config.ntripMountpoint;
  ns.user = config.ntripUser;
  ns.password = config.ntripPassword;
  ns.version = config.ntripVersion;
  ns.ggaIntervalMs = config.ntripGgaIntervalMs;
  NtripClient::begin(ns);
  NtripClient::setEnabled(config.ntripEnabled);
  handleModeSwitch(true);
}

void loop() {
  Gnss::loop();
  handleModeSwitch();
  WifiManager::loop();
  NtripClient::loop(WifiManager::connected());
  Gnss::loop();
  PositionOut::loop(NtripClient::state() == NtripClient::State::Streaming);
  WebUi::loop();
  SdLogger::loop();
  StatusLed::loop();
  Ota::loop();
  Survey::loop();
  RawLog::loop();
  Geo::loop();
  handleAutoStart();
  handleSerialInput();

  if (millis() - lastStatus > STATUS_INTERVAL_MS) {
    lastStatus = millis();
    printStatus();
  }
  delay(1);
}
