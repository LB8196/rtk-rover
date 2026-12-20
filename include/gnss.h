// UART-Verbindung zum Quectel LG290P: liest NMEA, wertet GGA aus,
// schreibt RTCM-Korrekturdaten in den Empfänger.
#pragma once

#include <Arduino.h>

struct GgaData {
  bool valid = false;        // Mindestens eine GGA mit gültiger Prüfsumme gelesen
  uint8_t fixQuality = 0;    // 0 kein Fix, 1 GPS, 2 DGPS, 4 RTK fix, 5 RTK float
  uint8_t satellites = 0;
  float hdop = 0;
  double latitude = 0;       // Grad, Süd negativ
  double longitude = 0;      // Grad, West negativ
  float altitude = 0;        // m über Geoid
  float geoidSep = 0;        // Geoidundulation in m (ellipsoidische Höhe = altitude + geoidSep)
  float diffAge = 0;         // Alter der Korrekturdaten in s
  String utcTime;            // hhmmss.ss
  uint32_t receivedAt = 0;   // millis() beim Empfang
};

// Genauigkeitsschätzung aus GST (1 Sigma, Meter)
struct GstData {
  bool valid = false;
  float stdLat = 0, stdLon = 0, stdAlt = 0;
  uint32_t receivedAt = 0;
};

// Geometriefaktoren aus GSA (Lage, 3D-Position, Höhe)
struct DopData {
  bool valid = false;
  float pdop = 0, hdop = 0, vdop = 0;
  uint32_t receivedAt = 0;
};

// Satelliten je System aus GSV
struct SatSystemInfo {
  uint8_t inView = 0;
  uint32_t snrSum = 0;
  uint16_t snrCount = 0;  // Signale mit C/N0-Wert
};

namespace Gnss {
constexpr int SAT_SYSTEMS = 6;  // GPS, GLONASS, Galileo, BeiDou, QZSS, NavIC
constexpr int SAT_BANDS = 6;    // Frequenzbänder je Satellit (Reihenfolge je System, siehe bandNames)

// Einzelner Satellit aus GSV (Richtung, Höhe, C/N0 je Band) und GSA (in der Lösung verwendet)
struct SatInfo {
  uint8_t sys = 0;     // Index wie satSystemName
  uint8_t prn = 0;     // NMEA-Nummer
  int8_t elev = -1;    // Grad über dem Horizont (-1 = unbekannt)
  int16_t az = -1;     // Grad (-1 = unbekannt)
  uint8_t cn0[SAT_BANDS] = {0};  // dB-Hz, 0 = Band nicht empfangen
  bool used = false;
};
// Kopiert die Satelliten der letzten Epoche, liefert die Anzahl
size_t satellites(SatInfo *out, size_t max);
// Bandnamen eines Systems, durch Komma getrennt, z. B. "L1,L2,L5"
const char *bandNames(int sys);

void begin(uint32_t baud, int rxPin, int txPin);
// Regelmäßig aus loop() aufrufen: liest alle verfügbaren Bytes.
void loop();

const GgaData &gga();
const GstData &gst();
const DopData &dop();
const SatSystemInfo &satSystem(int index);
const char *satSystemName(int index);
// Letzte vollständige GGA-Zeile inkl. Prüfsumme und CRLF (für NTRIP/VRS).
const String &lastGgaSentence();

// Rohdaten (RTCM3 MSM7 + Ephemeriden) für PPK: Ausgabe des Empfängers ein-/ausschalten.
// Die Ausgabe wird überwacht und bei Bedarf erneut eingeschaltet (z. B. nach Neustart des Empfängers).
void setRawOutput(bool on);
bool rawOutput();             // gewünscht
bool rawFlowing();            // in den letzten 3 s RTCM-Daten vom Empfänger
using RawHandler = void (*)(const uint8_t *frame, size_t len);
void onRawFrame(RawHandler handler);  // vollständige RTCM3-Nachricht inkl. Kopf und CRC
uint32_t rawFrames();

// Elevationsmaske (Grad) im Empfänger setzen und speichern
void setElevationMask(float deg);
float receiverElevationMask();  // vom Empfänger gemeldet, NAN = unbekannt

// RTCM-Korrekturen an den Empfänger weitergeben.
size_t writeCorrections(const uint8_t *data, size_t len);

uint32_t nmeaSentences();
uint32_t checksumErrors();
uint32_t rtcmBytesWritten();

const char *fixQualityText(uint8_t q);

// Gewünschte Ausgaberate (1..20 Hz). Wird nach dem Start geprüft und nur bei
// Abweichung im LG290P gespeichert (mit anschließendem Neustart des Empfängers).
void setRate(uint8_t hz);

// Neu-Initialisierung: Warmstart-Befehl (PQTMHOT) an den LG290P. Die Positionslösung
// einschließlich RTK-Mehrdeutigkeiten wird verworfen, Ephemeriden bleiben erhalten.
void reinitialize();
struct ReinitState {
  bool running = false;     // läuft: warten bis Lösung verworfen und neuer RTK FIX da ist
  bool dropped = false;     // Lösung wurde verworfen (kein FIX mehr)
  uint32_t elapsedS = 0;    // Sekunden seit dem Befehl (laufend) bzw. bis zum FIX (fertig)
  bool done = false;        // letzte Neu-Initialisierung abgeschlossen
  bool timeout = false;     // kein FIX innerhalb von 5 min
};
ReinitState reinitState();
// Vom Empfänger gemeldete Rate (0 = noch unbekannt)
float receiverRateHz();

// Wird für jeden gültigen NMEA-Satz aufgerufen (inkl. CRLF), z. B. zur Ausgabe an Apps.
using SentenceHandler = void (*)(const char *sentence, size_t len);
void onSentence(SentenceHandler handler);

// Ersetzt in GGA/GNS die Höhe über Geoid (newAlt) und/oder den Geoidabstand
// (newSep) und berechnet die Prüfsumme neu. NAN = Feld unverändert lassen.
// Andere Sätze und Sätze ohne Fix werden unverändert kopiert. Liefert die neue Länge.
size_t rewriteHeight(const char *in, size_t len, char *out, size_t outMax, double newAlt, double newSep);

// Wird nach jeder ausgewerteten GGA aufgerufen (neue Positionsepoche).
using EpochHandler = void (*)();
void onEpoch(EpochHandler handler);

// UTC aus RMC-Datum und GGA-Zeit
bool utcValid();
uint64_t utcMsAt(uint32_t ms);  // UTC in ms seit 1970 zum Zeitpunkt millis()==ms, 0 = unbekannt
// "2026-12-11 08:15:02.200" bzw. kompakt "2026-12-11_081502"
String formatUtc(uint64_t utcMs, bool compact = false);
// Deutsche Zeit (MEZ/MESZ, Sommerzeit automatisch). compact: für Dateinamen,
// withZone: hängt " MEZ" bzw. " MESZ" an
String formatLocal(uint64_t utcMs, bool compact = false, bool withZone = false);

// Optional: alle NMEA-Zeilen auf Serial ausgeben (Debug).
void setEcho(bool on);
}  // namespace Gnss
