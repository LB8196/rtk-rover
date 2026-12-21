#include "ntrip_client.h"
#include "syslog.h"

#include <WiFi.h>
#include <base64.h>

#include "gnss.h"

#include <atomic>

namespace {
using NtripClient::State;

NtripClient::Settings gCfg;
WiFiClient gClient;
State gState = State::Disabled;

uint32_t gStateSince = 0;
uint32_t gLastData = 0;
uint32_t gLastGgaSent = 0;
uint32_t gBytes = 0;
uint32_t gReconnects = 0;
uint32_t gBackoffMs = 0;
String gLastError;

// HTTP-Chunked-Decoding (nur NTRIP v2)
bool gChunked = false;
enum class ChunkPhase { Size, SizeLf, Data, DataCr, DataLf };
ChunkPhase gChunkPhase = ChunkPhase::Size;
uint32_t gChunkRemaining = 0;

constexpr uint32_t BACKOFF_MIN = 3000;
constexpr uint32_t BACKOFF_MAX = 30000;
constexpr uint32_t CONNECT_TIMEOUT_MS = 10000;
constexpr uint32_t DATA_TIMEOUT_MS = 10000;  // SAPOS sendet jede Sekunde, 10 s Stille = Verbindung tot

// Der Verbindungsaufbau (DNS, TCP, Login) kann bis zu 20 s dauern. Er läuft deshalb in einem
// eigenen Task auf Kern 0, damit loop() den Empfänger in der Zeit weiter ausliest (sonst
// läuft der UART-Puffer über und NMEA/Rohdaten bekommen Lücken). Während der Task läuft,
// fasst loop() gClient nicht an; das Ergebnis holt es über gConnResult ab.
std::atomic<int> gConnResult{0};    // 0 = läuft/kein Auftrag, 1 = verbunden, -1 = Fehler
std::atomic<bool> gConnBusy{false};
String gConnRequest;                // vom Hauptprogramm vorbereitet (enthält ggf. GGA)
String gConnError;                  // vom Task gesetzt, gelesen erst nach gConnResult != 0
bool gConnChunked = false;
constexpr uint32_t GGA_MAX_AGE_MS = 5000;

void setState(State s) {
  gState = s;
  gStateSince = millis();
}

void fail(const String &why) {
  gLastError = why;
  LOGF("[NTRIP] %s, neuer Versuch in %lu s", why.c_str(), (unsigned long)(gBackoffMs / 1000));
  gClient.stop();
  setState(State::Backoff);
}

bool positionAvailable() {
  const GgaData &g = Gnss::gga();
  return g.valid && g.fixQuality > 0 && millis() - g.receivedAt < GGA_MAX_AGE_MS &&
         !Gnss::lastGgaSentence().isEmpty();
}

void sendGga() {
  if (!positionAvailable()) return;
  gClient.print(Gnss::lastGgaSentence());
  gLastGgaSent = millis();
}

// Liest eine Headerzeile (bis LF) mit Timeout. Liefert false bei Timeout.
bool readLine(String &line, uint32_t deadline) {
  line = "";
  while (millis() < deadline) {
    while (gClient.available()) {
      char c = (char)gClient.read();
      if (c == '\n') {
        line.trim();
        return true;
      }
      if (line.length() < 256) line += c;
    }
    if (!gClient.connected()) return false;
    delay(5);
  }
  return false;
}

void connectTask(void *) {
  auto done = [](int res, const char *err) {
    gConnError = err ? err : "";
    gConnResult = res;
    gConnBusy = false;
    vTaskDelete(nullptr);
  };
  gClient.setTimeout(CONNECT_TIMEOUT_MS / 1000);
  if (!gClient.connect(gCfg.host.c_str(), gCfg.port, CONNECT_TIMEOUT_MS)) return done(-1, "TCP-Verbindung fehlgeschlagen");
  gClient.setNoDelay(true);
  gClient.print(gConnRequest);

  uint32_t deadline = millis() + CONNECT_TIMEOUT_MS;
  String line;
  if (!readLine(line, deadline)) return done(-1, "Keine Antwort vom Caster");
  bool ok = line.startsWith("ICY 200") || line.startsWith("HTTP/1.1 200") || line.startsWith("HTTP/1.0 200");
  if (!ok) {
    static String msg;
    if (line.indexOf("401") >= 0) msg = "Login abgelehnt (401), Benutzer/Passwort pruefen";
    else if (line.startsWith("SOURCETABLE")) msg = "Mountpoint unbekannt (Sourcetable erhalten)";
    else msg = "Caster-Antwort: " + line;
    return done(-1, msg.c_str());
  }
  gConnChunked = false;
  if (!line.startsWith("ICY")) {  // HTTP: Header bis Leerzeile lesen
    while (true) {
      if (!readLine(line, deadline)) return done(-1, "Header unvollstaendig");
      if (line.isEmpty()) break;
      String lower = line;
      lower.toLowerCase();
      if (lower.startsWith("transfer-encoding:") && lower.indexOf("chunked") >= 0) gConnChunked = true;
    }
  }
  done(1, nullptr);
}

// Startet den Verbindungsaufbau im Hintergrund. Die Anfrage (mit GGA) wird hier im
// Hauptprogramm gebaut, weil Gnss nicht threadsicher ist.
void connectCaster() {
  setState(State::Connecting);
  LOGF("[NTRIP] Verbinde mit %s:%u/%s (v%u) ...", gCfg.host.c_str(), gCfg.port,
                gCfg.mountpoint.c_str(), gCfg.version);
  String auth = base64::encode(gCfg.user + ":" + gCfg.password);
  String req;
  req.reserve(320);
  req += "GET /" + gCfg.mountpoint + " HTTP/1." + String(gCfg.version == 2 ? 1 : 0) + "\r\n";
  req += "Host: " + gCfg.host + "\r\n";
  if (gCfg.version == 2) req += "Ntrip-Version: Ntrip/2.0\r\n";
  req += "User-Agent: NTRIP RTK-Rover/0.2\r\n";
  req += "Authorization: Basic " + auth + "\r\n";
  if (gCfg.version == 2 && positionAvailable()) {  // v2 erlaubt die Startposition im Header, VRS braucht sie
    String gga = Gnss::lastGgaSentence();
    gga.trim();
    req += "Ntrip-GGA: " + gga + "\r\n";
  }
  req += "Connection: close\r\n\r\n";
  gConnRequest = req;
  gConnResult = 0;
  gConnBusy = true;
  if (xTaskCreatePinnedToCore(connectTask, "ntrip", 6144, nullptr, 1, nullptr, 0) != pdPASS) {
    gConnBusy = false;
    fail("Task fuer den Verbindungsaufbau nicht gestartet");
  }
}

// Ergebnis des Hintergrund-Verbindungsaufbaus übernehmen (nur im Hauptprogramm).
void connectFinished() {
  int res = gConnResult.exchange(0);
  gConnRequest = String();
  if (gState != State::Connecting) {  // inzwischen abgeschaltet oder WLAN weg
    gClient.stop();
    return;
  }
  if (res < 0) {
    fail(gConnError);
    return;
  }
  gChunked = gConnChunked;
  gChunkPhase = ChunkPhase::Size;
  gChunkRemaining = 0;
  LOGF("[NTRIP] Verbunden%s, empfange RTCM", gChunked ? " (chunked)" : "");
  gBackoffMs = BACKOFF_MIN;
  gLastData = millis();
  gLastError = "";
  setState(State::Streaming);
  sendGga();  // v1: Position direkt nach dem Login schicken
}

// Bytes aus dem Stream an den Empfänger weitergeben, ggf. Chunked entfernen
void forward(uint8_t *buf, size_t n) {
  if (!gChunked) {
    Gnss::writeCorrections(buf, n);
    gBytes += n;
    return;
  }
  size_t i = 0;
  while (i < n) {
    uint8_t c = buf[i];
    switch (gChunkPhase) {
      case ChunkPhase::Size: {
        if (c == '\r') { gChunkPhase = ChunkPhase::SizeLf; i++; break; }
        int v = (c >= '0' && c <= '9') ? c - '0' : (c >= 'a' && c <= 'f') ? c - 'a' + 10
              : (c >= 'A' && c <= 'F') ? c - 'A' + 10 : -1;
        if (v >= 0) gChunkRemaining = gChunkRemaining * 16 + v;  // Erweiterungen (;...) ignorieren
        i++;
        break;
      }
      case ChunkPhase::SizeLf:
        i++;
        gChunkPhase = gChunkRemaining ? ChunkPhase::Data : ChunkPhase::DataCr;
        break;
      case ChunkPhase::Data: {
        size_t take = min((size_t)gChunkRemaining, n - i);
        Gnss::writeCorrections(buf + i, take);
        gBytes += take;
        gChunkRemaining -= take;
        i += take;
        if (gChunkRemaining == 0) gChunkPhase = ChunkPhase::DataCr;
        break;
      }
      case ChunkPhase::DataCr:
        i++;
        gChunkPhase = ChunkPhase::DataLf;
        break;
      case ChunkPhase::DataLf:
        i++;
        gChunkPhase = ChunkPhase::Size;
        gChunkRemaining = 0;
        break;
    }
  }
}
}  // namespace

namespace NtripClient {

void begin(const Settings &s) {
  gCfg = s;
  gBackoffMs = BACKOFF_MIN;
  if (gCfg.host.isEmpty() || gCfg.mountpoint.isEmpty()) {
    LOGF("[NTRIP] Kein Caster konfiguriert, deaktiviert.");
    setState(State::Disabled);
    return;
  }
  if (gCfg.user.isEmpty()) LOGF("[NTRIP] Warnung: kein Benutzer gesetzt (include/secrets.h).");
  setState(State::WaitWifi);
}

void setEnabled(bool on) {
  if (!on) {
    if (gState == State::Off) return;
    if (!gConnBusy) gClient.stop();  // sonst schließt connectFinished() die Verbindung
    if (gState != State::Disabled) LOGF("[NTRIP] Modus Nur GNSS: Verbindung zu %s getrennt", gCfg.host.c_str());
    if (gState != State::Disabled) setState(State::Off);
    return;
  }
  if (gState != State::Off) return;
  gBackoffMs = BACKOFF_MIN;
  LOGF("[NTRIP] Modus RTK: verbinde mit %s", gCfg.host.c_str());
  setState(State::WaitWifi);
}

bool enabled() { return gState != State::Disabled && gState != State::Off; }

void loop(bool wifiUp) {
  if (!gConnBusy && gConnResult != 0) connectFinished();
  if (gState == State::Disabled || gState == State::Off) return;
  if (gConnBusy) {  // Verbindungsaufbau läuft im Hintergrund
    if (!wifiUp) setState(State::WaitWifi);
    return;
  }

  if (!wifiUp && gState != State::WaitWifi) {
    gClient.stop();
    LOGF("[NTRIP] WLAN weg, warte.");
    setState(State::WaitWifi);
    return;
  }

  switch (gState) {
    case State::WaitWifi:
      if (wifiUp) {
        gBackoffMs = BACKOFF_MIN;  // Netz wieder da: sofort neu versuchen, nicht die alte Wartezeit abwarten
        setState(State::WaitPosition);
      }
      break;

    case State::WaitPosition:
      // VRS braucht eine Näherungsposition, also erst nach dem ersten Fix verbinden
      if (positionAvailable()) connectCaster();
      break;

    case State::Backoff:
      if (millis() - gStateSince > gBackoffMs) {
        gReconnects++;
        gBackoffMs = min(gBackoffMs * 2, BACKOFF_MAX);
        setState(State::WaitPosition);
      }
      break;

    case State::Streaming: {
      if (!gClient.connected() && !gClient.available()) {
        fail("Verbindung vom Caster getrennt");
        break;
      }
      uint8_t buf[512];
      int avail;
      while ((avail = gClient.available()) > 0) {
        int n = gClient.read(buf, min((size_t)avail, sizeof(buf)));
        if (n <= 0) break;
        forward(buf, (size_t)n);
        gLastData = millis();
      }
      if (millis() - gLastData > DATA_TIMEOUT_MS) {
        fail("Keine Daten seit 10 s");
        break;
      }
      if (gCfg.ggaIntervalMs > 0 && millis() - gLastGgaSent > gCfg.ggaIntervalMs) sendGga();
      break;
    }

    default:
      break;
  }
}

State state() { return gState; }

const char *stateText() {
  switch (gState) {
    case State::Disabled: return "aus";
    case State::Off: return "aus (Nur GNSS)";
    case State::WaitWifi: return "wartet auf WLAN";
    case State::WaitPosition: return "wartet auf GNSS-Position";
    case State::Connecting: return "verbindet";
    case State::Streaming: return "empfaengt";
    case State::Backoff: return "Pause vor neuem Versuch";
  }
  return "?";
}

uint32_t bytesReceived() { return gBytes; }
uint32_t reconnects() { return gReconnects; }
uint32_t msSinceLastData() { return gState == State::Streaming ? millis() - gLastData : 0; }
const String &lastError() { return gLastError; }

}  // namespace NtripClient
