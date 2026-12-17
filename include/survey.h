// Erhebung: einfache Punktvermessung über die Weboberfläche (Reiter Speicher).
//
// „Erhebung starten“ legt auf der SD-Karte den Ordner RTK/Erhebung_<Datum_Zeit>/ mit
// punkte.csv an. „Punkt erheben“ mittelt alle Positionen der nächsten Sekunde
// (bei 5 Hz also 5 Epochen) und hängt den Mittelwert sofort als Zeile an die Tabelle an.
// Höhen gelten für den Bodenpunkt (Stablänge + Antennenoffset abgezogen).
#pragma once

#include <Arduino.h>
#include <vector>

namespace Survey {

struct Point {
  uint16_t nr = 0;
  String code;
  String time;       // deutsche Zeit
  double east = 0, north = 0;
  double hNhn = NAN, hEll = 0;  // Boden
  double lat = 0, lon = 0;
  uint8_t fix = 0;   // schlechteste Lösung während der Messung
  uint8_t epochs = 0;
  float sdPos = 0, sdH = 0;  // Streuung innerhalb der Sekunde (m)
  uint8_t sats = 0;
  float hdop = 0, diffAge = 0;
  float pdop = NAN, vdop = NAN;  // aus GSA, NAN wenn der Empfänger keine liefert
};

bool start(String &err);
bool stop(String &err);
bool measure(const String &code, String &err);  // startet 1 s Messung

void onEpoch();  // nach jeder Position aufrufen
void loop();

bool active();
bool measuring();
const String &folder();  // Ordnername unter RTK/, leer ohne Erhebung
const String &lastError();
const std::vector<Point> &points();  // Punkte der laufenden bzw. letzten Erhebung

}  // namespace Survey
