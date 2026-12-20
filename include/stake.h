// Abstecken: Absteckdateien unter RTK/Absteckung/ auf der SD-Karte.
// Standard ist GeoJSON in ETRS89/UTM32 (Punkte, Linien, Flächen); ältere CSV-Dateien bleiben ladbar.
// Die Weboberfläche liest und normalisiert die Dateien, rechnet die Führung (Punkt, Linie, Station)
// und schreibt Kontrollmessungen selbst (über /api/sd/put). Die Firmware verwaltet nur die Dateien
// und merkt sich, welche gerade geladen ist.
#pragma once

#include <Arduino.h>
#include <vector>

namespace Stake {

constexpr const char *FOLDER = "Absteckung";
constexpr size_t MAX_BYTES = 2000000;

// Speichert text als RTK/Absteckung/<name>.geojson (ersetzt eine gleichnamige Datei) und lädt sie.
bool importGeoJson(const String &name, const String &text, String &err);
// Wählt eine vorhandene Datei (Name mit Endung, z. B. "Testfeld.geojson").
bool select(const String &file, String &err);
void listFiles(std::vector<String> &out);  // Namen mit Endung, ohne Kontrolldateien

const String &file();  // geladene Datei mit Endung, leer = keine
void unload();         // geladene Datei vergessen (z. B. nach dem Löschen)

}  // namespace Stake
