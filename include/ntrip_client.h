// NTRIP-Client (v1 und v2, Basic Auth) mit automatischer Wiederverbindung.
// Sendet die aktuelle GGA-Position periodisch an den Caster (nötig für VRS)
// und reicht die empfangenen RTCM-Daten an den GNSS-Empfänger weiter.
#pragma once

#include <Arduino.h>

namespace NtripClient {

struct Settings {
  String host;
  uint16_t port = 2101;
  String mountpoint;
  String user;
  String password;
  uint8_t version = 1;           // 1 oder 2
  uint32_t ggaIntervalMs = 10000;
};

enum class State { Disabled, Off, WaitWifi, WaitPosition, Connecting, Streaming, Backoff };

void begin(const Settings &s);
// Betriebsmodus RTK (an) / Nur GNSS (aus), wirkt sofort ohne Neustart.
void setEnabled(bool on);
bool enabled();
// Regelmäßig aus loop() aufrufen. wifiUp = WLAN verbunden.
void loop(bool wifiUp);

State state();
const char *stateText();
uint32_t bytesReceived();
uint32_t reconnects();
uint32_t msSinceLastData();
const String &lastError();

}  // namespace NtripClient
