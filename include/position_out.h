// Gibt die (RTK-korrigierten) NMEA-Sätze des LG290P an die Apps auf dem
// Smartphone weiter:
//  - TCP-Server (QField: Verbindungstyp TCP, IP des Rovers, Port 9000)
//  - Bluetooth LE mit Nordic UART Service (QField BLE, SW Maps "Generic NMEA (Bluetooth LE)")
//
// Schickt eine App selbst RTCM-Korrekturen (eigener NTRIP-Client in der App),
// werden diese an den Empfänger weitergereicht, solange der eigene NTRIP-Client
// des Rovers keine Daten liefert.
#pragma once

#include <Arduino.h>

namespace PositionOut {

void beginTcp(uint16_t port);
void beginBle(const String &deviceName);

// Einen vollständigen NMEA-Satz (inkl. CRLF) an alle verbundenen Apps senden.
void send(const char *data, size_t len);

// Regelmäßig aufrufen. ownCorrectionsActive = eigener NTRIP-Client liefert gerade RTCM.
void loop(bool ownCorrectionsActive);

size_t tcpClients();
size_t bleClients();
uint32_t externalRtcmBytes();

}  // namespace PositionOut
