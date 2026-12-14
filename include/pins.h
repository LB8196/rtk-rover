// Pinbelegung ESP32-S3-DevKitC-1 N16R8
//
// Nicht verwenden: GPIO 35/36/37 (vom OPI-PSRAM belegt), GPIO 19/20 (USB),
// GPIO 0/3/45/46 (Strapping-Pins), GPIO 48 (RGB-LED auf dem DevKit).
#pragma once

// UART zum Waveshare LG290P über den 4-Pin-SH1.0-Stecker "UART" (= LG290P UART3,
// Belegung laut Platinenrückseite: GND, 3V3, TXD3, RXD3; Versorgung 3,3 V).
// Alternativ gehen die Lötpins RXD2/TXD2 (UART2), die Firmware ist dieselbe.
constexpr int PIN_GNSS_TX = 17;  // ESP32 TX  -> LG290P RXD3 (RTCM-Korrekturen rein)
constexpr int PIN_GNSS_RX = 18;  // ESP32 RX  <- LG290P TXD3 (NMEA raus)

// Reserviert für später (MicroSD Adafruit 4682 über SPI)
constexpr int PIN_SD_CS   = 10;
constexpr int PIN_SD_MOSI = 11;
constexpr int PIN_SD_SCK  = 12;
constexpr int PIN_SD_MISO = 13;

// Kippschalter Betriebsmodus (Gehäuse): ein Kontakt an GPIO4, der andere an GND.
// Geschlossen = RTK (iPhone-Hotspot + SAPOS), offen = Nur GNSS (eigenes WLAN, offline).
// Interner Pull-up, nur aktiv, wenn in der Weboberfläche „Schalter eingebaut“ gesetzt ist.
constexpr int PIN_MODE_SWITCH = 4;

// Status-LEDs im Gehäuse, aktiv high: GPIO -> 330 Ohm -> LED (Anode) -> GND.
// PWR leuchtet, sobald die Firmware startet (aus = kein Strom oder Firmware hängt).
constexpr int PIN_LED_PWR = 15; // grün, an = Firmware läuft
constexpr int PIN_LED_FIX = 5;  // gelb, an = RTK-Fix, blinkt = Float, sonst aus
constexpr int PIN_LED_RTK = 6;  // blau, an = Korrekturdaten, blinkt = Offline-/Einrichtungsmodus
constexpr int PIN_LED_SD  = 7;  // blinkt während der Aufzeichnung
// Alarm: alle vier blinken schnell gleichzeitig (keine Daten vom LG290P, SD-Fehler bei Aufzeichnung)
