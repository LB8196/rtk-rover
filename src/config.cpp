#include "config.h"

#include <Preferences.h>

// secrets.h ist optional, ohne sie baut das Projekt mit leeren Zugangsdaten.
#if __has_include("secrets.h")
#include "secrets.h"
#else
#include "secrets.example.h"
#endif

// Ältere secrets.h ohne Hotspot-Einträge weiter unterstützen
#ifndef SECRET_HOTSPOT_SSID
#define SECRET_HOTSPOT_SSID ""
#endif
#ifndef SECRET_HOTSPOT_PASSWORD
#define SECRET_HOTSPOT_PASSWORD ""
#endif

AppConfig config;
int8_t modeSwitchState = -1;

namespace {
constexpr const char *NVS_NAMESPACE = "rtkcfg";
}

namespace Config {

void load() {
  config = AppConfig();  // Standardwerte
  config.hotspotSsid = SECRET_HOTSPOT_SSID;
  config.hotspotPassword = SECRET_HOTSPOT_PASSWORD;
  config.ntripUser = SECRET_NTRIP_USER;
  config.ntripPassword = SECRET_NTRIP_PASSWORD;

  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, true)) return;  // noch nichts gespeichert

  config.hotspotSsid = prefs.getString("hsSsid", config.hotspotSsid);
  config.hotspotPassword = prefs.getString("hsPass", config.hotspotPassword);
  config.hotspotStaticIp = prefs.getBool("hsStatic", config.hotspotStaticIp);
  config.hotspotIp = prefs.getString("hsIp", config.hotspotIp);
  config.gnssBaud = prefs.getUInt("gnssBaud", config.gnssBaud);
  config.gnssRateHz = prefs.getUChar("gnssRate", config.gnssRateHz);
  config.ntripEnabled = prefs.getBool("ntripOn", config.ntripEnabled);
  config.ntripHost = prefs.getString("ntripHost", config.ntripHost);
  config.ntripPort = prefs.getUShort("ntripPort", config.ntripPort);
  config.ntripMountpoint = prefs.getString("ntripMount", config.ntripMountpoint);
  config.ntripUser = prefs.getString("ntripUser", config.ntripUser);
  config.ntripPassword = prefs.getString("ntripPass", config.ntripPassword);
  config.ntripVersion = prefs.getUChar("ntripVer", config.ntripVersion);
  config.ntripGgaIntervalMs = prefs.getUInt("ntripGga", config.ntripGgaIntervalMs);
  config.tcpPort = prefs.getUShort("tcpPort", config.tcpPort);
  config.bleEnabled = prefs.getBool("bleOn", config.bleEnabled);
  config.deviceName = prefs.getString("devName", config.deviceName);
  config.apPassword = prefs.getString("apPass", config.apPassword);
  config.poleHeightM = prefs.getFloat("poleH", config.poleHeightM);
  config.antennaOffsetM = prefs.getFloat("antOff", config.antennaOffsetM);
  config.poleToApps = prefs.getBool("poleApps", config.poleToApps);
  config.heightMode = prefs.getUChar("hMode", config.heightMode);
  config.ledBrightness = ledStep(prefs.getUChar("ledBri", config.ledBrightness));
  config.logTrack = prefs.getBool("logTrack", config.logTrack);
  config.logNmea = prefs.getBool("logNmea", config.logNmea);
  config.logTrackIntervalMs = prefs.getUInt("logTrkInt", config.logTrackIntervalMs);
  config.logAutoStart = prefs.getBool("logAuto", config.logAutoStart);
  config.qFixOnly = prefs.getBool("qFix", config.qFixOnly);
  config.qMaxPosCm = prefs.getFloat("qPos", config.qMaxPosCm);
  config.qMaxHCm = prefs.getFloat("qH", config.qMaxHCm);
  config.qMaxPdop = prefs.getFloat("qPdop", config.qMaxPdop);
  config.qMaxAgeS = prefs.getFloat("qAge", config.qMaxAgeS);
  config.elevMaskDeg = prefs.getFloat("elev", config.elevMaskDeg);
  config.rawMode = min<uint8_t>(prefs.getUChar("rawMode", config.rawMode), 2);
  prefs.end();
}

void save() {
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, false)) return;
  // Heim-WLAN gibt es nicht mehr: alte Einträge samt Passwort entfernen
  prefs.remove("wifiSsid");
  prefs.remove("wifiPass");
  prefs.putString("hsSsid", config.hotspotSsid);
  prefs.putString("hsPass", config.hotspotPassword);
  prefs.putBool("hsStatic", config.hotspotStaticIp);
  prefs.putString("hsIp", config.hotspotIp);
  prefs.putUInt("gnssBaud", config.gnssBaud);
  prefs.putUChar("gnssRate", config.gnssRateHz);
  prefs.putBool("ntripOn", config.ntripEnabled);
  prefs.putString("ntripHost", config.ntripHost);
  prefs.putUShort("ntripPort", config.ntripPort);
  prefs.putString("ntripMount", config.ntripMountpoint);
  prefs.putString("ntripUser", config.ntripUser);
  prefs.putString("ntripPass", config.ntripPassword);
  prefs.putUChar("ntripVer", config.ntripVersion);
  prefs.putUInt("ntripGga", config.ntripGgaIntervalMs);
  prefs.putUShort("tcpPort", config.tcpPort);
  prefs.putBool("bleOn", config.bleEnabled);
  prefs.putString("devName", config.deviceName);
  prefs.putString("apPass", config.apPassword);
  prefs.putFloat("poleH", config.poleHeightM);
  prefs.putFloat("antOff", config.antennaOffsetM);
  prefs.putBool("poleApps", config.poleToApps);
  prefs.putUChar("hMode", config.heightMode);
  prefs.putUChar("ledBri", config.ledBrightness);
  prefs.putBool("logTrack", config.logTrack);
  prefs.putBool("logNmea", config.logNmea);
  prefs.putUInt("logTrkInt", config.logTrackIntervalMs);
  prefs.putBool("logAuto", config.logAutoStart);
  prefs.putBool("qFix", config.qFixOnly);
  prefs.putFloat("qPos", config.qMaxPosCm);
  prefs.putFloat("qH", config.qMaxHCm);
  prefs.putFloat("qPdop", config.qMaxPdop);
  prefs.putFloat("qAge", config.qMaxAgeS);
  prefs.putFloat("elev", config.elevMaskDeg);
  prefs.putUChar("rawMode", config.rawMode);
  prefs.end();
}

void reset() {
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, false)) return;
  prefs.clear();
  prefs.end();
}

void print(Print &out) {
  auto orEmpty = [](const String &s) { return s.isEmpty() ? "(leer)" : s.c_str(); };
  out.println(F("--- Konfiguration ---"));
  out.printf("iPhone-Hotspot: %s%s\n", orEmpty(config.hotspotSsid),
             config.hotspotStaticIp ? (" (feste IP " + config.hotspotIp + ")").c_str() : " (DHCP)");
  out.printf("GNSS Baudrate:  %lu\n", (unsigned long)config.gnssBaud);
  out.printf("GNSS Rate:      %u Hz\n", config.gnssRateHz);
  out.printf("NTRIP:          %s, v%u\n", config.ntripEnabled ? "an" : "aus", config.ntripVersion);
  out.printf("NTRIP Caster:   %s:%u/%s\n", config.ntripHost.c_str(), config.ntripPort,
             config.ntripMountpoint.c_str());
  out.printf("NTRIP User:     %s\n", orEmpty(config.ntripUser));
  out.printf("GGA-Intervall:  %lu ms\n", (unsigned long)config.ntripGgaIntervalMs);
  out.printf("TCP-Port:       %u\n", config.tcpPort);
  out.printf("Bluetooth LE:   %s (\"%s\")\n", config.bleEnabled ? "an" : "aus", config.deviceName.c_str());
  out.printf("Stab/Antenne:   %.3f m + %.3f m, an Apps %s\n", config.poleHeightM, config.antennaOffsetM,
             config.poleToApps ? "an" : "aus");
  out.printf("SD-Aufzeichnung: Track %s, NMEA %s, Autostart %s\n", config.logTrack ? "an" : "aus",
             config.logNmea ? "an" : "aus", config.logAutoStart ? "an" : "aus");
}

}  // namespace Config
