#include "status_led.h"

#include <Arduino.h>

#include "config.h"
#include "gnss.h"
#include "ntrip_client.h"
#include "pins.h"
#include "sd_logger.h"
#include "syslog.h"
#include "wifi_manager.h"

// LED-Konzept:
//   PWR (grÃ¼n)  an, solange die Firmware lÃ¤uft
//   FIX (gelb)  an = RTK-Fix, blinkt = RTK-Float, sonst aus (auch bei normalem GNSS)
//   RTK (blau)  an = Korrekturdaten kommen an, blinkt = Offline-/Einrichtungsmodus
//   SD          blinkt wÃ¤hrend der Aufzeichnung, sonst aus
//   Alarm: alle vier blinken schnell und gleichzeitig bei grundlegenden Fehlern:
//     - keine Daten vom LG290P
//     - SD-Fehler bei Aufzeichnung (Karte weg/Schreibfehler, oder Autostart an und keine Karte)
//   Ein fehlender Fix ist nie ein Alarm.

namespace StatusLed {
namespace {
constexpr uint32_t UPDATE_MS = 20;
constexpr uint32_t GNSS_TIMEOUT_MS = 5000;    // so lange ohne NMEA-Satz = LG290P liefert nichts
constexpr uint32_t BOOT_GRACE_MS = 10000;     // nach dem Start erst einmal abwarten
constexpr uint32_t RTCM_TIMEOUT_MS = 5000;    // so lange ohne SAPOS-Daten = keine Korrekturen
constexpr uint32_t SLOW_PERIOD_MS = 1000;     // normales Blinken: 0,5 s an, 0,5 s aus
constexpr uint32_t ALARM_PERIOD_MS = 200;     // Alarm: 0,1 s an, 0,1 s aus
uint32_t lastUpdate = 0;
uint32_t lastSentences = 0;
uint32_t lastSentenceAt = 0;
bool alarmActive = false;

bool blink(uint32_t now, uint32_t period) { return (now % period) < period / 2; }

// Helligkeit per PWM (LEDC-Hardware im ESP32, keine Rechenlast). Das Auge empfindet Helligkeit
// nicht linear, deshalb Gammakurve: 75 % -> Tastgrad 547/1023, 50 % -> 223, 10 % -> 6.
// 10 bit Auflösung, damit auch die Nachtstufe 10 % noch fein genug ist.
constexpr uint32_t PWM_FREQ = 5000;
constexpr uint8_t PWM_BITS = 10;
uint16_t dutyFor(uint8_t percent) {
  if (percent == 0) return 0;
  return (uint16_t)max(1L, lroundf(1023.0f * powf(percent / 100.0f, 2.2f)));
}
uint16_t duty() { return dutyFor(config.ledBrightness); }

void set(int pin, bool on) { ledcWrite(pin, on ? duty() : 0); }
void setAll(bool on, uint16_t d) {
  for (int pin : {PIN_LED_PWR, PIN_LED_FIX, PIN_LED_RTK, PIN_LED_SD}) ledcWrite(pin, on ? d : 0);
}
}  // namespace

void begin() {
  for (int pin : {PIN_LED_PWR, PIN_LED_FIX, PIN_LED_RTK, PIN_LED_SD}) ledcAttach(pin, PWM_FREQ, PWM_BITS);
  // Lampentest beim Start: alle vier LEDs blinken 3× gleichzeitig, damit eine defekte LED auffällt.
  // Mit der eingestellten Helligkeit, bei „aus“ mit 25 %, damit der Test sichtbar bleibt.
  uint16_t d = config.ledBrightness ? duty() : dutyFor(25);
  for (int i = 0; i < 3; i++) {
    setAll(true, d);
    delay(250);
    setAll(false, d);
    delay(250);
  }
  set(PIN_LED_PWR, true);  // PWR an, die übrigen setzt loop()
}

bool alarm() { return alarmActive; }

void loop() {
  uint32_t now = millis();
  if (now - lastUpdate < UPDATE_MS) return;
  lastUpdate = now;

  // Kommen noch NMEA-SÃ¤tze vom LG290P?
  uint32_t sentences = Gnss::nmeaSentences();
  if (sentences != lastSentences) {
    lastSentences = sentences;
    lastSentenceAt = now;
  }
  bool gnssDead = now > BOOT_GRACE_MS && now - lastSentenceAt > GNSS_TIMEOUT_MS;

  // SD-Fehler nur, wenn aufgezeichnet wird bzw. werden soll
  bool sdFault = SdLogger::fault() || (config.logAutoStart && !SdLogger::mounted() && now > BOOT_GRACE_MS);

  bool alarmNow = gnssDead || sdFault;
  if (alarmNow != alarmActive) {
    alarmActive = alarmNow;
    LOGF("[LED] Alarm %s%s%s", alarmNow ? "an:" : "aus", gnssDead ? " keine Daten vom LG290P" : "",
         sdFault ? " SD-Fehler bei Aufzeichnung" : "");
  }

  if (alarmActive) {
    bool on = blink(now, ALARM_PERIOD_MS);
    for (int pin : {PIN_LED_PWR, PIN_LED_FIX, PIN_LED_RTK, PIN_LED_SD}) set(pin, on);
    return;
  }

  set(PIN_LED_PWR, true);

  // FIX: 4 = RTK-Fix an, 5 = RTK-Float blinkt, alles andere aus
  const GgaData &g = Gnss::gga();
  uint8_t q = (g.valid && now - g.receivedAt < GNSS_TIMEOUT_MS) ? g.fixQuality : 0;
  set(PIN_LED_FIX, q == 4 || (q == 5 && blink(now, SLOW_PERIOD_MS)));

  // RTK: Offline-/Einrichtungsmodus blinkt, sonst an, solange SAPOS-Daten ankommen
  bool rtcm = NtripClient::state() == NtripClient::State::Streaming &&
              NtripClient::msSinceLastData() < RTCM_TIMEOUT_MS;
  set(PIN_LED_RTK, WifiManager::offline() ? blink(now, SLOW_PERIOD_MS) : rtcm);

  // SD: blinkt wÃ¤hrend der Aufzeichnung
  set(PIN_LED_SD, SdLogger::recording() && blink(now, SLOW_PERIOD_MS));
}

}  // namespace StatusLed
