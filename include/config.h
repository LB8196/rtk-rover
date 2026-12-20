// Zentrale Konfiguration. Standardwerte kommen aus dem Code bzw. aus secrets.h,
// gespeicherte Werte aus dem NVS (Preferences) haben Vorrang.
#pragma once

#include <Arduino.h>

struct AppConfig {
  // WLAN: iPhone-Hotspot (Feld). Optional mit fester IP im Hotspot-Netz 172.20.10.0/28.
  String hotspotSsid;
  String hotspotPassword;
  bool   hotspotStaticIp = true;
  String hotspotIp = "172.20.10.10";

  // GNSS
  uint32_t gnssBaud = 460800;  // LG290P-Werkseinstellung
  uint8_t  gnssRateHz = 5;     // Positionsrate: 1 Hz Punktaufnahme, 5 Hz Abstecken

  // NTRIP
  bool     ntripEnabled = true;
  String   ntripHost = "www.sapos-bw-ntrip.de";
  uint16_t ntripPort = 2101;
  String   ntripMountpoint = "VRS_3_4G_BW";
  String   ntripUser;
  String   ntripPassword;
  uint8_t  ntripVersion = 1;            // 1 = NTRIP v1, 2 = NTRIP v2
  uint32_t ntripGgaIntervalMs = 10000;  // GGA-Intervall an den Caster (VRS)

  // Ausgabe der Position an Apps
  uint16_t tcpPort = 9000;              // QField-Standardport
  bool     bleEnabled = true;
  String   deviceName = "RTK-Rover";    // BLE-Name, Hostname, Name des Einrichtungs-WLANs
  String   apPassword = "rtk-rover";    // Passwort des Einrichtungs-WLANs (min. 8 Zeichen)

  // Stab und Antenne: Bodenhöhe = Antennenhöhe - (Stablänge + Antennenoffset)
  float    poleHeightM = 0.0f;          // Stablänge bis Antennengewinde (m)
  float    antennaOffsetM = 0.0f;       // Gewinde (ARP) bis Phasenzentrum (m), laut Datenblatt
  bool     poleToApps = false;          // korrigierte Höhe in der GGA an die Apps senden
  // Welche Höhe die Apps bekommen (QField/SW Maps mit Höhenkorrektur „keine“):
  // 0 = ellipsoidisch (ETRS89), 1 = NHN (DHHN2016 aus SAPOS), 2 = Geoidhöhe des Empfängers
  uint8_t  heightMode = 1;
  // (ledStep() rundet auf die nächste Stufe)
  // Helligkeit der Status-LEDs in Prozent: 100, 75, 50, 10 (Nacht) oder 0 (aus)
  uint8_t  ledBrightness = 100;

  // SD-Aufzeichnung (das Systemprotokoll läuft immer, sobald eine Karte steckt)
  bool     logTrack = true;             // Positions-Track als CSV
  bool     logNmea = true;              // NMEA-Rohdaten
  uint32_t logTrackIntervalMs = 0;      // 0 = jede Epoche
  bool     logAutoStart = false;        // Aufzeichnung nach dem Einschalten automatisch starten

  // Messqualität (Toleranzen wie bei Trimble/Leica). Außerhalb kommt eine Rückfrage,
  // speichern ist danach trotzdem möglich (Grund steht in der Spalte qualitaet).
  bool     qFixOnly = true;             // nur RTK FIX (sonst auch FLOAT)
  float    qMaxPosCm = 2.0f;            // Streuung Lage während der Beobachtung
  float    qMaxHCm = 3.0f;              // Streuung Höhe
  float    qMaxPdop = 6.0f;             // PDOP (Trimble-Standard)
  float    qMaxAgeS = 10.0f;            // Korrekturalter

  float    elevMaskDeg = 10.0f;         // Elevationsmaske des LG290P (Satelliten darunter nicht verwenden)
  // Rohdaten für PPK (RTCM3 MSM7, 1 Hz): 0 = aus, 1 = während Punktmessungen, 2 = durchgehend
  uint8_t  rawMode = 0;
};

// Globale Konfiguration
extern AppConfig config;

// Gesamter Höhenabzug vom Phasenzentrum bis zum Boden
inline float poleOffsetM() { return config.poleHeightM + config.antennaOffsetM; }

// Kippschalter (main.cpp): -1 = nicht aktiv, 0 = offen (Nur GNSS), 1 = geschlossen (RTK)
extern int8_t modeSwitchState;

// Rundet auf eine der LED-Helligkeitsstufen 100/75/50/10/0 (ältere Einstellung 25 % wird zu 10 %)
inline uint8_t ledStep(int b) { return b >= 88 ? 100 : b >= 63 ? 75 : b >= 30 ? 50 : b >= 5 ? 10 : 0; }

namespace Config {
// Lädt Standardwerte und überschreibt sie mit den im NVS gespeicherten.
void load();
// Speichert die aktuelle Konfiguration ins NVS (für die spätere Weboberfläche).
void save();
// Löscht alle gespeicherten Werte (zurück auf Standard).
void reset();
// Gibt die Konfiguration ohne Passwörter aus.
void print(Print &out);
}  // namespace Config
