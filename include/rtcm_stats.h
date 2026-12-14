// Zählt die RTCM3-Nachrichtentypen im Korrekturdatenstrom (nur Diagnose).
// Damit lässt sich z. B. prüfen, ob SAPOS die Transformationsnachrichten
// 1021/1023 (Höhe DHHN2016) mitsendet.
#pragma once

#include <Arduino.h>

namespace RtcmStats {

// Rohdaten einspeisen (beliebige Stückelung)
void feed(const uint8_t *data, size_t len);

// Kurzer Text, z. B. "1005:12 1074:60 1021:2 ..." (nach Typ sortiert)
String summary();
// Anzahl gültiger Nachrichten und Prüfsummenfehler
uint32_t messages();
uint32_t crcErrors();
// true, wenn Typ schon einmal empfangen wurde
bool seen(uint16_t type);
// Kurzbeschreibung eines Typs, z. B. "Transformation Hoehe" (leer, wenn unbekannt)
const char *describe(uint16_t type);

}  // namespace RtcmStats
