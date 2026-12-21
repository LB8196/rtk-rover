// Erhebung: einfache Punktvermessung über die Weboberfläche (Reiter Erhebung).
//
// „Erhebung starten“ legt auf der SD-Karte den Ordner RTK/Erhebung_<Datum_Zeit>/ mit
// punkte.csv an. „Punkt erheben“ beobachtet sofort mit der aktuellen Lösung über die eingestellte
// Dauer (Standard 10 s) und hängt den Mittelwert als Zeile an die Tabelle an.
// Liegt der Punkt außerhalb der Messqualität (config.q*), wird er erst nach Rückfrage gespeichert
// (pendingPoint / resolvePending), der Grund steht dann in der Spalte qualitaet.
// Punkte lassen sich nachträglich bearbeiten (Nr, Code, Bemerkung, Stabhöhe, Methode) und als
// gelöscht markieren bzw. endgültig löschen. Jede Änderung steht in aenderungen.csv.
// Höhen gelten für den Bodenpunkt (Stablänge + Antennenoffset abgezogen).
#pragma once

#include <Arduino.h>

namespace Survey {

constexpr const char *FILE_NAME = "punkte.csv";

struct Point {
  String nr;
  String code;
  String time;       // deutsche Zeit
  String tStart, tEnd;  // UTC Beginn/Ende der Beobachtung (für PPK)
  double east = 0, north = 0;
  double hNhn = NAN, hEll = 0;  // Boden
  double lat = 0, lon = 0;
  uint8_t fix = 0;   // schlechteste Lösung während der Messung
  uint16_t epochs = 0;
  uint16_t seconds = 0;   // Beobachtungsdauer
  float sdPos = 0, sdH = 0;  // Streuung innerhalb der Beobachtung (m)
  uint8_t sats = 0;
  float hdop = 0, diffAge = 0;  // diffAge: größtes Korrekturalter während der Messung
  float pdop = NAN, vdop = NAN;  // aus GSA (größter Wert), NAN wenn der Empfänger keine liefert
  float pole = 0;
  String methode;    // leer = gemessen, „Hilfspunkt“, „Bogenschnitt aus 3, 4“ …
  String qual;       // Toleranzüberschreitungen, leer = in Ordnung
  String note;       // Bemerkung
};

// Toleranzprüfung nach config (leer = in Ordnung), z. B. "Lage 3,4 cm > 2 cm; RTK FLOAT"
String qualityIssues(const Point &p);
const char *fixCode(uint8_t q);

bool start(String &err);
bool stop(String &err);
enum class Phase : uint8_t { Idle, Observe };
// startet die Punktmessung: seconds = Beobachtungsdauer (1–600)
bool measure(const String &code, uint16_t seconds, String &err);
void cancel();

// Punkt außerhalb der Toleranz wartet auf die Entscheidung
bool hasPending();
const Point &pendingPoint();
bool resolvePending(bool save, String &err);

// Berechneten Punkt (Exzentermessung) an die laufende Erhebung anhängen. nr wird vergeben.
bool addPoint(Point p, String &nrOut, String &err);

// Bearbeiten einer Zeile in RTK/<folder>/punkte.csv. row = Datenzeile ab 1, time = Inhalt der
// Spalte zeit zur Kontrolle. action: "set", "delete", "restore", "purge".
struct Edit {
  bool setNr = false, setCode = false, setNote = false, setPole = false, setMethode = false, setKorr = false;
  String nr, code, note, methode;
  float pole = 0;
  float korr = 0;  // Höhenkorrektur in m (+/-), wird zu den Höhen addiert und in hoehenkorr_m vermerkt
};
bool editPoint(const String &folder, int row, const String &time, const String &action, const Edit &e,
               String &err);

// Einzelmessung ohne Erhebung (Kontrollmessung beim Abstecken, Reiter Messen): beobachtet und
// mittelt wie ein Erhebungspunkt, speichert aber nichts. Die Weboberfläche holt das Ergebnis ab,
// rechnet Abweichungen bzw. Flächen usw. selbst und schreibt bei Bedarf über /api/sd/put.
// id: Nummer, die das Ergebnis tragen wird.
bool measureFree(uint16_t seconds, uint32_t &id, String &err);
bool measuringFree();      // läuft gerade eine Einzelmessung
uint32_t freeId();         // Nummer der zuletzt fertigen Einzelmessung (0 = noch keine)
const Point &freeResult();
Phase phase();
uint32_t phaseSeconds();   // Sekunden seit Beginn der aktuellen Phase
uint16_t observeSeconds(); // eingestellte Beobachtungsdauer der laufenden Messung

void onEpoch();  // nach jeder Position aufrufen
void loop();

bool active();
bool measuring();
const String &folder();  // Ordnername unter RTK/, leer ohne Erhebung
const String &lastError();
uint32_t count();        // Punkte (Zeilen) der laufenden bzw. letzten Erhebung
uint32_t nextNr();

}  // namespace Survey
