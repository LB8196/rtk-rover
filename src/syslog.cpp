#include "syslog.h"

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include <deque>

namespace {
SemaphoreHandle_t gMutex = nullptr;
std::deque<SysLog::Entry> gPending;  // noch nicht auf SD
std::deque<SysLog::Entry> gRecent;   // für die Weboberfläche
constexpr size_t MAX_PENDING = 300;  // ohne SD-Karte werden alte Meldungen verworfen
constexpr size_t MAX_RECENT = 60;
}  // namespace

namespace SysLog {

void begin() {
  if (!gMutex) gMutex = xSemaphoreCreateMutex();
}

void printf(const char *fmt, ...) {
  char buf[256];
  va_list args;
  va_start(args, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  if (n <= 0) return;
  // Zeilenende entfernen, die Ausgabe ergänzt es selbst
  size_t len = strnlen(buf, sizeof(buf));
  while (len && (buf[len - 1] == '\n' || buf[len - 1] == '\r')) buf[--len] = '\0';

  Serial.println(buf);
  if (!gMutex) return;

  Entry e{millis(), String(buf)};
  if (xSemaphoreTake(gMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    gPending.push_back(e);
    if (gPending.size() > MAX_PENDING) gPending.pop_front();
    gRecent.push_back(e);
    if (gRecent.size() > MAX_RECENT) gRecent.pop_front();
    xSemaphoreGive(gMutex);
  }
}

bool popPending(Entry &out) {
  if (!gMutex || xSemaphoreTake(gMutex, pdMS_TO_TICKS(10)) != pdTRUE) return false;
  bool ok = !gPending.empty();
  if (ok) {
    out = gPending.front();
    gPending.pop_front();
  }
  xSemaphoreGive(gMutex);
  return ok;
}

void recent(void (*fn)(const Entry &e, void *ctx), void *ctx) {
  if (!gMutex || xSemaphoreTake(gMutex, pdMS_TO_TICKS(50)) != pdTRUE) return;
  for (const auto &e : gRecent) fn(e, ctx);
  xSemaphoreGive(gMutex);
}

}  // namespace SysLog
