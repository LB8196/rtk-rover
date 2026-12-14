#include "position_out.h"
#include "syslog.h"

#include <BLE.h>
#include <WiFi.h>

#include "gnss.h"

namespace {
// ---------- TCP ----------
constexpr size_t MAX_TCP_CLIENTS = 4;
WiFiServer *gServer = nullptr;
WiFiClient gClients[MAX_TCP_CLIENTS];
bool gTcpStarted = false;
uint16_t gTcpPort = 0;

// ---------- BLE ----------
BLEStream gBle(2048);  // großer Empfangspuffer für RTCM aus der App
bool gBleStarted = false;

uint32_t gExternalRtcm = 0;

void acceptTcpClients() {
  if (!gServer) return;
  WiFiClient incoming = gServer->accept();
  if (!incoming) return;

  for (auto &c : gClients) {
    if (!c.connected()) {
      c.stop();
      c = incoming;
      c.setNoDelay(true);
      LOGF("[TCP] App verbunden: %s", c.remoteIP().toString().c_str());
      return;
    }
  }
  LOGF("[TCP] Zu viele Verbindungen, abgelehnt.");
  incoming.stop();
}

// Daten, die eine App an den Rover schickt (RTCM vom NTRIP-Client der App)
void forwardExternal(Stream &s, bool ownCorrectionsActive) {
  uint8_t buf[256];
  int avail;
  while ((avail = s.available()) > 0) {
    size_t n = s.readBytes(buf, min((size_t)avail, sizeof(buf)));
    if (n == 0) break;
    if (!ownCorrectionsActive) {  // nie zwei Korrekturquellen mischen
      Gnss::writeCorrections(buf, n);
      gExternalRtcm += n;
    }
  }
}
}  // namespace

namespace PositionOut {

void beginTcp(uint16_t port) {
  gTcpPort = port;
  gServer = new WiFiServer(port, MAX_TCP_CLIENTS);
}

void beginBle(const String &deviceName) {
  BTStatus status = gBle.begin(deviceName);
  if (!status) {
    LOGF("[BLE] Start fehlgeschlagen: %s", status.toString());
    return;
  }
  gBle.setTimeout(0);
  gBle.onConnect([](const BLEConnInfo &info) {
    LOGF("[BLE] App verbunden: %s", info.getAddress().toString().c_str());
  });
  gBle.onDisconnect([](const BLEConnInfo &info, uint8_t reason) {
    LOGF("[BLE] App getrennt (0x%02X)", reason);
  });
  gBleStarted = true;
  LOGF("[BLE] Bereit als \"%s\" (Nordic UART Service)", deviceName.c_str());
}

void send(const char *data, size_t len) {
  const uint8_t *bytes = reinterpret_cast<const uint8_t *>(data);
  for (auto &c : gClients) {
    if (c.connected() && c.write(bytes, len) != len) {
      LOGF("[TCP] Senden fehlgeschlagen, trenne App.");
      c.stop();
    }
  }
  if (gBleStarted && gBle.peerCount() > 0) gBle.write(bytes, len);
}

void loop(bool ownCorrectionsActive) {
  // Server erst starten, wenn das WLAN steht, und bei Neuverbindung neu starten
  bool wifiUp = WiFi.status() == WL_CONNECTED;
  if (gServer && wifiUp && !gTcpStarted) {
    gServer->begin();
    gServer->setNoDelay(true);
    gTcpStarted = true;
    LOGF("[TCP] NMEA-Server auf %s:%u", WiFi.localIP().toString().c_str(), gTcpPort);
  } else if (gServer && !wifiUp && gTcpStarted) {
    for (auto &c : gClients) c.stop();
    gServer->end();
    gTcpStarted = false;
  }

  if (gTcpStarted) {
    acceptTcpClients();
    for (auto &c : gClients) {
      if (c.connected()) forwardExternal(c, ownCorrectionsActive);
    }
  }
  if (gBleStarted) forwardExternal(gBle, ownCorrectionsActive);
}

size_t tcpClients() {
  size_t n = 0;
  for (auto &c : gClients)
    if (c.connected()) n++;
  return n;
}

size_t bleClients() { return gBleStarted ? gBle.peerCount() : 0; }

uint32_t externalRtcmBytes() { return gExternalRtcm; }

}  // namespace PositionOut
