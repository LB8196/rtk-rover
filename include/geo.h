// Höhen und Koordinaten wie bei einem Vermessungs-Controller:
//  - NHN-Höhe (DHHN2016) aus den SAPOS-Transformationsnachrichten RTCM 1021/1023,
//    ohne SAPOS aus dem Quasigeoid GCG2016 (BKG) auf der SD-Karte (/geoid/gcg2016.bin)
//  - UTM32-Koordinaten (ETRS89 / UTM zone 32N, EPSG:25832) aus Breite/Länge
//  - Projektionsangaben aus RTCM 1025 (nur zur Kontrolle/Anzeige)
#pragma once

#include <Arduino.h>

namespace Geo {

// Vollständige RTCM3-Nachricht (Nutzdaten ohne Kopf/CRC) zur Auswertung.
void onRtcmMessage(uint16_t type, const uint8_t *payload, size_t len);

// Regelmäßig aus loop() aufrufen: lädt die Quasigeoid-Datei, sobald eine Karte steckt.
void loop();

enum class HeightSource : uint8_t { None, Sapos, Grid };

struct HeightInfo {
  bool valid = false;        // NHN-Korrektur verfügbar
  double correction = 0;     // NHN = h_ell + correction (in BW ca. -48 m)
  HeightSource source = HeightSource::None;
  bool saposValid = false;   // SAPOS 1023 aktuell und plausibel
  double saposN = 0;         // Quasigeoidhöhe aus SAPOS (m)
  bool gridValid = false;    // Quasigeoid-Datei deckt die Position ab
  double gridN = 0;          // Quasigeoidhöhe aus GCG2016 (m)
  uint32_t ageS = 0;         // Alter der letzten 1023 in s
  String target;             // Zielsystem laut 1021, z. B. "DHHN2016"
  String reason;             // warum nicht gültig (für die Anzeige)
};

// NHN-Korrektur für die aktuelle Position. Vorrang: SAPOS 1023, sonst GCG2016
// von der SD-Karte. geoidSepReceiver dient als Plausibilitätsprüfung für SAPOS.
HeightInfo height(double lat, double lon, double geoidSepReceiver);
const char *sourceName(HeightSource s);

struct GridStatus {
  bool loaded = false;
  uint32_t rows = 0, cols = 0;
  double lat0 = 0, lon0 = 0, dlat = 0, dlon = 0;
  String error;              // z. B. "Datei fehlt"
};
const GridStatus &grid();
// Quasigeoidhöhe aus der Datei (bilinear). false außerhalb oder ohne Datei.
bool gridLookup(double lat, double lon, double &n);

struct Projection {
  bool valid = false;
  uint8_t type = 0;
  double lat0 = 0, lon0 = 0, k0 = 0, fe = 0, fn = 0;
};
const Projection &projection();  // aus RTCM 1025

// ETRS89 -> UTM Zone 32N (EPSG:25832), Genauigkeit < 1 mm
void utm32(double latDeg, double lonDeg, double &east, double &north);

}  // namespace Geo
