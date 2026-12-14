// WLAN-Verbindung im Station-Modus mit mehreren Netzen (z. B. iPhone- und
// Android-Hotspot) und automatischer Wiederverbindung. Es wird jeweils das
// stärkste bekannte Netz in Reichweite gewählt.
// Ist länger kein bekanntes Netz erreichbar, öffnet der Rover ein eigenes
// Einrichtungs-WLAN (Access Point), über das die Weboberfläche erreichbar ist.
#pragma once

#include <Arduino.h>
#include <IPAddress.h>

namespace WifiManager {

// Netz hinzufügen (vor begin()). Mit staticIp != 0 wird eine feste Adresse gesetzt.
void addNetwork(const String &ssid, const String &password, IPAddress staticIp = IPAddress(),
                IPAddress gateway = IPAddress(), IPAddress subnet = IPAddress());
// offline = true: Start direkt im Modus Nur GNSS (kein Hotspot-Suchen, nur eigenes WLAN)
void begin(const String &hostname, const String &apPassword, bool offline = false);
// Regelmäßig aus loop() aufrufen. Blockiert nicht.
void loop();
bool connected();
String ssid();
String statusText();     // Gesamtstatus inkl. Einrichtungs-WLAN
String statusTextSta();  // nur die Verbindung zum Hotspot

// Offline-Betrieb (Modus Nur GNSS): kein Hotspot suchen, sofort eigenes WLAN.
void setOffline(bool offline);
bool offline();

bool apActive();
String apSsid();
String apIp();

}  // namespace WifiManager
