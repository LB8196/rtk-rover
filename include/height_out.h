// Legt fest, welche Höhe die Apps bekommen (eine einzige Stelle im System).
// QField und SW Maps zeigen mit Höhenkorrektur „keine“ GGA-Höhe + Geoidabstand.
//  - Ellipsoidisch: GGA unverändert (ggf. Stab abgezogen)
//  - NHN: GGA-Höhe = NHN (DHHN2016 aus SAPOS 1021/1023), Geoidabstand = 0
//  - Empfänger: GGA-Höhe = Geoidhöhe des LG290P (Näherung), Geoidabstand = 0
// Ist NHN gewählt, aber nicht verfügbar, wird die Empfängerhöhe gesendet und gewarnt.
#pragma once

#include <Arduino.h>

namespace HeightOut {

enum Mode : uint8_t { Ellipsoid = 0, Nhn = 1, Receiver = 2 };

struct State {
  bool hasFix = false;
  uint8_t requested = Nhn;
  uint8_t used = Nhn;
  bool fallback = false;      // NHN gewünscht, aber Empfängerhöhe gesendet
  bool nhnValid = false;
  String nhnSource;           // "SAPOS" | "GCG2016 SD"
  bool saposValid = false, gridValid = false;
  double saposN = 0, gridN = 0;  // Quasigeoidhöhen (m), zum Vergleich
  bool rtkMode = true;        // Betriebsmodus RTK (NTRIP an) / Nur GNSS
  double hEll = 0;            // Antenne, ellipsoidisch
  double hNhn = NAN;          // Antenne, NHN
  double hReceiver = 0;       // Antenne, Geoidhöhe Empfänger
  double pole = 0;            // Stab + Antennenoffset
  bool poleToApps = false;
  double hOut = 0;            // Höhe, die die Apps anzeigen
  double utmE = 0, utmN = 0;  // ETRS89 / UTM32
  String label;               // z. B. "NHN (DHHN2016 · SAPOS)"
  String code;                // "ell" | "nhn" | "rx" (für Track-CSV)
  String sourceCode;          // "sapos" | "gcg2016" | "" (für Track-CSV)
  String warning;             // leer, wenn alles passt
};

// Nach jeder neuen Position aufrufen
void update();
const State &state();

// NMEA-Satz für die Apps umschreiben (GGA/GNS), andere Sätze unverändert
size_t rewrite(const char *in, size_t len, char *out, size_t outMax);

const char *modeName(uint8_t mode);

}  // namespace HeightOut
