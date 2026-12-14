// Vorlage für die Zugangsdaten.
// Kopiere diese Datei nach include/secrets.h und trage deine Daten ein.
// secrets.h steht in .gitignore und landet nie im Repo.
#pragma once

// iPhone-Hotspot für den Feldeinsatz.
// SSID = Gerätename des iPhones (Einstellungen > Allgemein > Info > Name).
// Am iPhone "Kompatibilität maximieren" einschalten (der ESP32 kann nur 2,4 GHz).
#define SECRET_HOTSPOT_SSID     ""
#define SECRET_HOTSPOT_PASSWORD ""

// SAPOS-BW-Zugang
#define SECRET_NTRIP_USER     ""
#define SECRET_NTRIP_PASSWORD ""
