// Systemprotokoll: Ereignisse (WLAN, NTRIP, Fix, Apps, Neustarts ...).
// Jede Meldung geht auf den seriellen Monitor, in einen Ringpuffer für die
// Weboberfläche und, sobald eine SD-Karte steckt, in RTK/system.log.
// Darf aus jedem Task aufgerufen werden (z. B. Bluetooth-Callbacks).
#pragma once

#include <Arduino.h>

namespace SysLog {

struct Entry {
  uint32_t ms;   // millis() zum Zeitpunkt der Meldung
  String text;
};

void begin();
void printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

// Für den SD-Logger: nächste noch nicht gespeicherte Meldung holen.
bool popPending(Entry &out);
// Letzte Meldungen für die Weboberfläche (älteste zuerst).
void recent(void (*fn)(const Entry &e, void *ctx), void *ctx);

}  // namespace SysLog

// Kurzform für Modul-Meldungen
#define LOGF(...) SysLog::printf(__VA_ARGS__)
