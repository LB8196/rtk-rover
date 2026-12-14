// Weboberfläche und JSON-API auf Port 80.
//   /             Weboberfläche (web/index.html, in die Firmware eingebettet)
//   /api/status   GET  Live-Status (Position, Fix, Satelliten, Verbindungen)
//   /api/config   GET  Einstellungen (ohne Passwörter), POST speichern + Neustart
//   /api/restart  POST Neustart
#pragma once

namespace WebUi {
void begin();
void loop();
}  // namespace WebUi
