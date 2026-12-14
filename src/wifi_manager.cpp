#include "wifi_manager.h"
#include "syslog.h"

#include <DNSServer.h>
#include <ESPmDNS.h>
#include <WiFi.h>

#include <vector>

namespace {
struct Network {
  String ssid;
  String password;
  IPAddress ip, gateway, subnet;
};

std::vector<Network> gNetworks;
String gHostname;
const Network *gCurrent = nullptr;  // Netz, mit dem gerade verbunden wird

// Feste IP nur als Versuch: Sie wird gesetzt, wenn die per DHCP erhaltene
// Adresse im selben Netz liegt (z. B. iPhone-Hotspot 172.20.10.x). Bei einem
// anderen Netz (z. B. Android-Hotspot) bleibt die automatische Adresse.
void applyStaticIp() {
  if (!gCurrent || gCurrent->ip == IPAddress()) return;
  const Network &n = *gCurrent;
  IPAddress got = WiFi.localIP();
  uint32_t mask = (uint32_t)n.subnet;
  if (((uint32_t)got & mask) != ((uint32_t)n.ip & mask)) {
    LOGF("[WiFi] Feste IP %s passt nicht zum Netz (%s), nutze automatische Adresse", n.ip.toString().c_str(),
         got.toString().c_str());
    return;
  }
  if (got == n.ip) return;
  // Im iPhone-Hotspot ist das iPhone Gateway und DNS
  if (WiFi.config(n.ip, n.gateway, n.subnet, n.gateway))
    LOGF("[WiFi] Feste IP %s gesetzt", n.ip.toString().c_str());
  else
    LOGF("[WiFi] Feste IP %s nicht moeglich, bleibe bei %s", n.ip.toString().c_str(), got.toString().c_str());
}

enum class Phase { Idle, Scanning, Connecting, Connected };
Phase gPhase = Phase::Idle;

uint32_t gPhaseSince = 0;
uint32_t gRetryDelay = 0;
constexpr uint32_t RETRY_MIN = 3000;
constexpr uint32_t RETRY_MAX = 30000;
constexpr uint32_t CONNECT_TIMEOUT_MS = 15000;
constexpr uint32_t SCAN_TIMEOUT_MS = 10000;

void setPhase(Phase p) {
  gPhase = p;
  gPhaseSince = millis();
}

void connectTo(const Network &n) {
  LOGF("[WiFi] Verbinde mit \"%s\" ...", n.ssid.c_str());
  // Immer erst automatisch (DHCP). Eine feste IP wird erst nach der Verbindung
  // gesetzt, und nur wenn sie zum Netz passt (siehe applyStaticIp).
  WiFi.config(IPAddress(), IPAddress(), IPAddress());
  gCurrent = &n;
  WiFi.begin(n.ssid.c_str(), n.password.c_str());
  setPhase(Phase::Connecting);
}

// Wertet den Scan aus und verbindet mit dem stärksten bekannten Netz
void pickNetwork(int found) {
  int best = -1;
  int bestRssi = -1000;
  for (int i = 0; i < found; i++) {
    for (size_t k = 0; k < gNetworks.size(); k++) {
      if (WiFi.SSID(i) == gNetworks[k].ssid && WiFi.RSSI(i) > bestRssi) {
        best = (int)k;
        bestRssi = WiFi.RSSI(i);
      }
    }
  }
  WiFi.scanDelete();

  if (best < 0) {
    LOGF("[WiFi] Kein bekanntes Netz in Reichweite (Hotspot an? \"Kompatibilitaet maximieren\"?)");
    setPhase(Phase::Idle);
    gRetryDelay = min(max(gRetryDelay * 2, RETRY_MIN), RETRY_MAX);
    return;
  }
  connectTo(gNetworks[best]);
}

void startScan() {
  WiFi.disconnect();
  WiFi.scanNetworks(true);  // asynchron
  setPhase(Phase::Scanning);
}

// ---------- Einrichtungs-WLAN (Access Point) ----------
// Startet, wenn kein bekanntes Netz erreichbar ist, damit die Weboberfläche
// immer erreichbar bleibt (http://192.168.4.1).
String gApPassword;
String gApName;
bool gApActive = false;
DNSServer gDns;  // beantwortet im Einrichtungs-WLAN jede Adresse mit 192.168.4.1 (Captive Portal)
uint32_t gLastConnected = 0;
uint32_t gApSince = 0;
constexpr uint32_t AP_OFF_AFTER_MS = 30000;  // nach WLAN-Verbindung AP wieder aus (wenn leer)

bool gOffline = false;

void startAp() {
  // Offline nur Access Point, sonst AP + Station (Hotspot-Suche läuft weiter)
  WiFi.mode(gOffline ? WIFI_AP : WIFI_AP_STA);
  // Offline dieselbe Adresse wie im iPhone-Hotspot (172.20.10.10), damit ein Lesezeichen
  // für beide reicht. Das Notfall-WLAN parallel zur Hotspot-Suche bleibt auf 192.168.4.1,
  // sonst hätten beide Netze dieselben Adressen. Netzmaske /24: Der Arduino-Treiber
  // verlangt Platz für 10 DHCP-Adressen, mit /28 wie beim iPhone lehnt er ab.
  bool cfgOk;
  if (gOffline)
    cfgOk = WiFi.softAPConfig(IPAddress(172, 20, 10, 10), IPAddress(172, 20, 10, 10), IPAddress(255, 255, 255, 0));
  else
    cfgOk = WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  if (!cfgOk) LOGF("[WiFi] Adresse fuer das Rover-WLAN nicht uebernommen");
  bool ok = WiFi.softAP(gApName.c_str(), gApPassword.c_str());
  gApActive = ok;
  gApSince = millis();
  if (ok) gDns.start(53, "*", WiFi.softAPIP());
  if (ok) {
    LOGF("[WiFi] Einrichtungs-WLAN \"%s\" aktiv, Weboberflaeche: http://%s", WiFi.softAPSSID().c_str(),
                  WiFi.softAPIP().toString().c_str());
    MDNS.end();
    if (MDNS.begin(gHostname.c_str())) LOGF("[WiFi] Erreichbar als %s.local", gHostname.c_str());
  }
}

void stopAp() {
  gDns.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  gApActive = false;
  LOGF("[WiFi] Einrichtungs-WLAN aus.");
}

bool apHasClients() { return gApActive && WiFi.softAPgetStationNum() > 0; }
}  // namespace

namespace WifiManager {

void addNetwork(const String &ssid, const String &password, IPAddress staticIp, IPAddress gateway,
                IPAddress subnet) {
  if (ssid.isEmpty()) return;
  gNetworks.push_back({ssid, password, staticIp, gateway, subnet});
}

void begin(const String &hostname, const String &apPassword, bool offline) {
  gApPassword = apPassword;
  gApName = hostname;
  gHostname = hostname;
  gHostname.toLowerCase();
  WiFi.persistent(false);  // keine Zugangsdaten im WLAN-Treiber speichern (kein Auto-Verbinden)
  if (offline) {
    gOffline = true;
    LOGF("[WiFi] Start im Offline-Betrieb (Schalter offen): kein Hotspot, eigenes WLAN");
    WiFi.setHostname(gHostname.c_str());
    startAp();
    return;
  }
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(gHostname.c_str());
  WiFi.setAutoReconnect(false);  // Wiederverbindung macht loop() selbst (Netzwechsel)
  // Hinweis: Modem-Sleep bleibt an, das ist bei WLAN + Bluetooth Pflicht.

  if (gNetworks.empty()) {
    LOGF("[WiFi] Kein Netz konfiguriert, starte Einrichtungs-WLAN.");
    startAp();
    return;
  }
  gRetryDelay = 0;
  setPhase(Phase::Idle);
}

void setOffline(bool off) {
  if (off == gOffline) return;
  gOffline = off;
  if (off) {
    LOGF("[WiFi] Offline-Betrieb: kein Hotspot, eigenes WLAN");
    WiFi.scanDelete();
    WiFi.disconnect();
    MDNS.end();
    setPhase(Phase::Idle);
    startAp();  // auch bei laufendem AP: Station abschalten (nur AP)
  } else {
    LOGF("[WiFi] Online-Betrieb: Rover-WLAN aus, suche Hotspot");
    if (gApActive && !gNetworks.empty()) stopAp();  // ohne Hotspot-Daten bleibt das Rover-WLAN an
    else if (gApActive) startAp();                   // Adresse wieder 192.168.4.1, Station dazu
    else WiFi.mode(WIFI_STA);
    MDNS.end();
    gRetryDelay = 0;
    gLastConnected = millis();
    setPhase(Phase::Idle);
  }
}

bool offline() { return gOffline; }

void loop() {
  if (gApActive) gDns.processNextRequest();
  if (gOffline) {
    if (!gApActive) startAp();
    return;
  }
  if (gNetworks.empty()) return;

  // Einrichtungs-WLAN ein- und ausschalten
  if (gPhase == Phase::Connected) {
    gLastConnected = millis();
    if (gApActive && !apHasClients() && millis() - gApSince > AP_OFF_AFTER_MS) stopAp();
  }

  switch (gPhase) {
    case Phase::Idle:
      // Solange jemand im Einrichtungs-WLAN ist, nicht scannen (Kanalwechsel stört)
      if (apHasClients()) break;
      if (millis() - gPhaseSince >= gRetryDelay) startScan();
      break;

    case Phase::Scanning: {
      int r = WiFi.scanComplete();
      if (r >= 0) {
        pickNetwork(r);
      } else if (r == WIFI_SCAN_FAILED || millis() - gPhaseSince > SCAN_TIMEOUT_MS) {
        WiFi.scanDelete();
        setPhase(Phase::Idle);
        gRetryDelay = RETRY_MIN;
      }
      break;
    }

    case Phase::Connecting:
      if (WiFi.status() == WL_CONNECTED) {
        applyStaticIp();
        LOGF("[WiFi] Verbunden mit \"%s\", IP %s, RSSI %d dBm", WiFi.SSID().c_str(),
                      WiFi.localIP().toString().c_str(), (int)WiFi.RSSI());
        MDNS.end();
        if (MDNS.begin(gHostname.c_str())) LOGF("[WiFi] Erreichbar als %s.local", gHostname.c_str());
        gRetryDelay = 0;
        setPhase(Phase::Connected);
      } else if (millis() - gPhaseSince > CONNECT_TIMEOUT_MS) {
        LOGF("[WiFi] Verbindung fehlgeschlagen (Passwort?)");
        WiFi.disconnect();
        setPhase(Phase::Idle);
        gRetryDelay = min(max(gRetryDelay * 2, RETRY_MIN), RETRY_MAX);
      }
      break;

    case Phase::Connected:
      if (WiFi.status() != WL_CONNECTED) {
        LOGF("[WiFi] Verbindung verloren, suche neu.");
        WiFi.disconnect();
        setPhase(Phase::Idle);
        gRetryDelay = RETRY_MIN;
      }
      break;
  }
}

bool connected() { return gPhase == Phase::Connected && WiFi.status() == WL_CONNECTED; }

String ssid() { return connected() ? WiFi.SSID() : String(); }

bool apActive() { return gApActive; }
String apSsid() { return gApActive ? WiFi.softAPSSID() : String(); }
String apIp() { return gApActive ? WiFi.softAPIP().toString() : String(); }

String statusText() {
  String ap = gApActive ? " | Einrichtungs-WLAN " + WiFi.softAPIP().toString() : String();
  if (gNetworks.empty()) return "kein Netz konfiguriert" + ap;
  return statusTextSta() + ap;
}

String statusTextSta() {
  if (gOffline) return "offline (Nur GNSS)";
  switch (gPhase) {
    case Phase::Scanning: return "sucht Netze";
    case Phase::Connecting: return "verbindet";
    case Phase::Idle: return "getrennt";
    case Phase::Connected: break;
  }
  return "\"" + WiFi.SSID() + "\" " + WiFi.localIP().toString() + " (" + String((int)WiFi.RSSI()) + " dBm)";
}

}  // namespace WifiManager
