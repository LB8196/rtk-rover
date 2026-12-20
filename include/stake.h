// Abstecken: Sollpunkte (UTM32) aus einer CSV vom Handy, gespeichert unter RTK/Absteckung/ auf der SD-Karte.
// Die Führung (Richtung, Entfernung, Höhe) rechnet die Weboberfläche aus der aktuellen Position.
// Kontrollmessungen laufen über Survey::measureCheck() und landen in <Datei>_kontrolle.csv.
#pragma once

#include <Arduino.h>
#include <vector>

namespace Stake {

constexpr const char *FOLDER = "Absteckung";
constexpr size_t MAX_POINTS = 3000;

struct Target {
  String nr, code;
  double e = 0, n = 0, h = NAN;  // h: NHN, NAN wenn nicht angegeben
};

// csv: bereits normalisiert von der Weboberfläche, Zeilen "nr,code,ost,nord,hoehe" (Kopfzeile erlaubt)
bool importCsv(const String &name, const String &csv, String &err);
bool load(const String &name, String &err);
void listFiles(std::vector<String> &out);  // Namen ohne .csv

const String &file();  // geladene Datei, leer = keine
const std::vector<Target> &points();
const Target *find(const String &nr);
void unload();  // geladene Datei vergessen (z. B. nach dem Löschen)

}  // namespace Stake
