// Aufzeichnung auf MicroSD (Adafruit 4682, SPI). FAT32 und exFAT.
//
// Ordner auf der Karte:
//   RTK/system.log                      Systemprotokoll, immer wenn eine Karte steckt
//   RTK/2026-12-11_081502/track_081502.csv   Positions-Track (bei laufender Aufzeichnung)
//   RTK/2026-12-11_081502/nmea_081502.nmea   NMEA-Rohdaten   (bei laufender Aufzeichnung)
// Track- und NMEA-Dateien beginnen stündlich neu. Gepuffert wird im RAM,
// alle 2 s wird auf die Karte geschrieben (Datenverlust bei Stromausfall max. ~2 s).
#pragma once

#include <Arduino.h>

namespace SdLogger {

struct Options {
  bool track = true;          // Positions-Track als CSV
  bool nmea = true;           // NMEA-Rohdaten
  uint32_t trackIntervalMs = 0;  // 0 = jede Epoche
};

void begin(int cs, int sck, int miso, int mosi);
void loop();

// Aus dem GNSS-Modul aufrufen
void onSentence(const char *data, size_t len);
void onEpoch();

bool startRecording(const Options &opt);
void stopRecording();

struct Status {
  bool mounted = false;
  String fsType;              // "FAT32" / "exFAT"
  uint64_t cardBytes = 0;
  uint64_t freeBytes = 0;     // geschätzt (beim Einlegen gemessen, minus geschrieben)
  bool recording = false;
  String session;             // Ordnername der laufenden Aufzeichnung
  uint32_t recordingSeconds = 0;
  uint32_t trackRows = 0;
  uint64_t bytesWritten = 0;  // seit dem Einlegen
  String error;
  Options options;
};
Status status();
bool recording();  // läuft gerade eine Aufzeichnung
bool fault();      // Aufzeichnung abgebrochen (Karte weg) oder Schreibfehler, bis Neustart der Aufzeichnung
bool mounted();    // Karte eingelegt und lesbar

// Für die Erhebung: Ordner unter RTK/ anlegen und Text an eine Datei anhängen
// (öffnen, schreiben, synchronisieren, schließen – so geht bei Stromausfall nichts verloren).
String fileTimeTag();  // Zeitstempel für Ordner-/Dateinamen (deutsche Zeit)
bool makeDir(const String &relDir);
bool appendText(const String &relPath, const String &text);
bool appendBytes(const String &relPath, const uint8_t *data, size_t len);
// Ganze Textdatei lesen (höchstens maxBytes) bzw. sicher ersetzen (erst .tmp schreiben, dann umbenennen)
bool readText(const String &relPath, String &out, size_t maxBytes = 2000000);
bool replaceText(const String &relPath, const String &text);
bool removeFile(const String &relPath);
bool exists(const String &relPath);
// Erste Zeile einer Datei (ohne Zeilenende), leer wenn nicht vorhanden
String firstLine(const String &relPath);

// Dateiliste für die Weboberfläche: fn wird für jede Datei unter RTK/ aufgerufen.
void listFiles(void (*fn)(const char *session, const char *name, uint64_t size, void *ctx), void *ctx);

// Datei lesen (für Downloads). Pfade relativ zu RTK/, z. B. "2026-12-11_081502/track_081502.csv".
// Liefert die Dateigröße oder -1, wenn die Datei fehlt.
int64_t openForRead(const String &relPath);
int readChunk(uint8_t *buf, size_t len);  // 0 = Ende
void closeRead();

// Aufzeichnungsordner löschen (nicht die laufende Aufzeichnung).
bool deleteSession(const String &session);

// Einzelne Datei löschen (Pfad relativ zu RTK/, z. B. "Absteckung/Testfeld.csv").
// Nicht möglich: Dateien der laufenden Aufzeichnung und das aktuelle system.log.
// Ist der Ordner danach leer, wird er mit entfernt. err enthält den Grund bei false.
bool deleteFile(const String &relPath, String &err);

// Beliebige Datei auf der Karte lesen (absoluter Pfad, z. B. "/geoid/gcg2016.bin").
// Liefert false, wenn keine Karte steckt oder nicht len Bytes gelesen werden.
bool readAt(const char *path, uint64_t offset, void *buf, size_t len);
// Dateigröße, -1 wenn nicht vorhanden
int64_t fileSize(const char *path);
// Zählt bei jedem erfolgreichen Einlegen der Karte hoch (0 = noch nie)
uint32_t mountCount();

}  // namespace SdLogger
