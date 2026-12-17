// Erhebung: einfache Punktvermessung über die Weboberfläche (Reiter Speicher).
//
// „Erhebung starten“ legt auf der SD-Karte den Ordner RTK/Erhebung_<Datum_Zeit>/ mit
// punkte.csv an. „Punkt erheben“ beobachtet sofort mit der aktuellen Lösung über die eingestellte
// Dauer (Standard 10 s) und hängt den Mittelwert als Zeile an die Tabelle an.
// Die Neu-Initialisierung des Empfängers ist davon getrennt (Knopf im Reiter System).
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
  uint16_t epochs = 0;
  uint16_t seconds = 0;   // Beobachtungsdauer
  float sdPos = 0, sdH = 0;  // Streuung innerhalb der Sekunde (m)
  uint8_t sats = 0;
  float hdop = 0, diffAge = 0;
  float pdop = NAN, vdop = NAN;  // aus GSA, NAN wenn der Empfänger keine liefert
};

bool start(String &err);
bool stop(String &err);
enum class Phase : uint8_t { Idle, Observe };
// startet die Punktmessung: seconds = Beobachtungsdauer (1–600)
bool measure(const String &code, uint16_t seconds, String &err);
void cancel();

// Kontrollmessung beim Abstecken: misst wie ein Erhebungspunkt (ohne laufende Erhebung) und
// schreibt Soll, Ist und Abweichung nach RTK/Absteckung/<file>_kontrolle.csv.
struct CheckTarget {
  String file, nr, code;
  double e = 0, n = 0, h = NAN;
};
struct CheckResult {
  bool valid = false;
  String nr, time;
  double dE = 0, dN = 0, dH = NAN;  // Ist minus Soll (m)
  uint8_t fix = 0;
  uint16_t seconds = 0;
  bool saved = false;
};
bool measureCheck(const CheckTarget &t, uint16_t seconds, String &err);
bool checking();  // läuft gerade eine Kontrollmessung
const CheckResult &lastCheck();
Phase phase();
uint32_t phaseSeconds();   // Sekunden seit Beginn der aktuellen Phase
uint16_t observeSeconds(); // eingestellte Beobachtungsdauer der laufenden Messung

void onEpoch();  // nach jeder Position aufrufen
void loop();

bool active();
bool measuring();
const String &folder();  // Ordnername unter RTK/, leer ohne Erhebung
const String &lastError();
const std::vector<Point> &points();  // Punkte der laufenden bzw. letzten Erhebung

}  // namespace Survey
