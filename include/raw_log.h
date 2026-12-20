// Rohdaten für PPK (Postprocessing am PC mit RTKLIB gegen SAPOS GPPS).
//
// Der LG290P gibt RTCM3 MSM7 und Ephemeriden einmal pro Sekunde über dieselbe UART aus
// (Gnss::setRawOutput). Gespeichert wird je nach config.rawMode:
//   1 = während Punktmessungen (Erhebung, Messen, Kontrollmessung), Stop-and-Go
//   2 = durchgehend
// Datei: im Ordner der laufenden Erhebung, sonst RTK/Rohdaten/, Name rohdaten_<Zeit>.rtcm3.
// Ephemeriden werden immer geschrieben, sobald die Datei existiert, und beim Anlegen einer
// Datei aus dem Zwischenspeicher vorangestellt (sie kommen nur bei Aktualisierung).
#pragma once

#include <Arduino.h>

namespace RawLog {

void begin();
void loop();

struct Status {
  uint8_t mode = 0;
  bool writing = false;   // es wird gerade aufgezeichnet
  bool flowing = false;   // Empfänger liefert Rohdaten
  String file;            // Pfad relativ zu RTK/
  uint32_t bytes = 0;     // in diese Datei geschrieben
  String error;
};
Status status();

}  // namespace RawLog
