// Firmware-Update über das Internet (GitHub Releases)
//
// Ablauf: „Nach Update suchen“ fragt die GitHub-API nach dem neuesten Release.
// „Installieren“ lädt firmware.bin per HTTPS in den freien Programmplatz, prüft die
// SHA-256-Prüfsumme und startet neu. Startet die neue Firmware nicht sauber
// (Absturz/Neustart in der ersten Minute), lädt der Bootloader wieder die alte.
#pragma once

#include <Arduino.h>

namespace Ota {

enum class State { Idle, Checking, UpToDate, Available, Downloading, Done, Error };

struct Info {
  State state = State::Idle;
  String latest;          // neueste Version auf GitHub (ohne "v")
  String published;       // Datum der Veröffentlichung (ISO)
  String notes;           // Änderungen (gekürzt)
  String url;             // Download-Adresse von firmware.bin
  String sha256;          // erwartete Prüfsumme (hex), leer = unbekannt
  uint32_t size = 0;      // Downloadgröße in Bytes
  uint8_t progress = 0;   // 0–100 beim Herunterladen
  String error;
  uint32_t checkedAt = 0; // millis() der letzten Prüfung, 0 = nie
};

void begin();  // nach dem Start: neue Firmware noch unbestätigt?
void loop();   // bestätigt neue Firmware nach 60 s, startet nach Update neu

bool startCheck(String &err);
bool startInstall(String &err);

Info info();           // Kopie des aktuellen Stands
const char *stateName(State s);
bool pendingVerify();  // läuft gerade eine frisch installierte, noch unbestätigte Firmware
bool rolledBack();     // letzte Installation ist beim Start gescheitert und wurde zurückgesetzt

}  // namespace Ota
