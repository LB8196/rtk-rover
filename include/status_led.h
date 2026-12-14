// Status-LEDs FIX, RTK und SD im Gehäuse (Pins in pins.h)
#pragma once

namespace StatusLed {
void begin();
void loop();
bool alarm();  // alle LEDs blinken wegen eines grundlegenden Fehlers
}  // namespace StatusLed
