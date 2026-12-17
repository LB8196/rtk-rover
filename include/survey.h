// Erhebung: einfache Punktvermessung über die Weboberfläche (Reiter Speicher).
//
// „Erhebung starten“ legt auf der SD-Karte den Ordner RTK/Erhebung_<Datum_Zeit>/ mit
// punkte.csv an. „Punkt erheben“ läuft in Phasen (Ablauf wie im LGL-Handbuch Testfeld):
//  1. optional Neu-Initialisierung: Hot Start des LG290P, warten bis die Lösung verworfen ist
//  2. warten auf RTK FIX (höchstens FIX_TIMEOUT_S, danach wird mit der aktuellen Lösung gemessen)
//  3. Beobachtung über die eingestellte Dauer (Standard 10 s), Mittelwert als Zeile in die Tabelle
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
  int16_t initS = -1;      // Zeit bis RTK FIX nach Neu-Initialisierung, -1 = ohne Neu-Init
  bool fixTimeout = false; // kein FIX innerhalb der Wartezeit
  float sdPos = 0, sdH = 0;  // Streuung innerhalb der Sekunde (m)
  uint8_t sats = 0;
  float hdop = 0, diffAge = 0;
  float pdop = NAN, vdop = NAN;  // aus GSA, NAN wenn der Empfänger keine liefert
};

bool start(String &err);
bool stop(String &err);
enum class Phase : uint8_t { Idle, Reinit, WaitFix, Observe };
// startet die Punktmessung: seconds = Beobachtungsdauer (1–600), reinit = Neu-Initialisierung vorab
bool measure(const String &code, uint16_t seconds, bool reinit, String &err);
void cancel();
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
