#include "ota.h"

#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <NetworkClientSecure.h>
#include <Update.h>
#include <WiFi.h>
#include <esp_heap_caps.h>
#include <esp_ota_ops.h>
#include <SHA2Builder.h>

#include "sd_logger.h"
#include "syslog.h"
#include "version.h"
#include "wifi_manager.h"

// Neue Firmware erst nach erfolgreichem Lauf als gültig markieren (sonst Rollback beim nächsten Start)
extern "C" bool verifyRollbackLater() { return true; }

namespace Ota {
namespace {
constexpr uint32_t VALID_AFTER_MS = 60000;  // so lange muss die neue Firmware laufen
constexpr size_t NOTES_MAX = 800;
constexpr uint32_t TASK_STACK = 16384;

SemaphoreHandle_t gMutex = nullptr;
Info gInfo;
volatile bool gBusy = false;
bool gPending = false;
bool gRolledBack = false;
uint32_t gRestartAt = 0;

struct Lock {
  Lock() { xSemaphoreTake(gMutex, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(gMutex); }
};

void setState(State s, const String &err = "") {
  Lock l;
  gInfo.state = s;
  gInfo.error = err;
}

// "v0.6.1" / "0.6.1-dev" -> Zahlen; dev-Stände zählen als älter als das Release
int compareVersions(String a, String b) {
  a.trim();
  b.trim();
  if (a.startsWith("v")) a.remove(0, 1);
  if (b.startsWith("v")) b.remove(0, 1);
  const char *pa = a.c_str(), *pb = b.c_str();
  for (int i = 0; i < 3; i++) {
    long x = strtol(pa, (char **)&pa, 10), y = strtol(pb, (char **)&pb, 10);
    if (x != y) return x < y ? -1 : 1;
    if (*pa == '.') pa++;
    if (*pb == '.') pb++;
  }
  bool da = *pa == '-', db = *pb == '-';  // Zusatz wie "-dev"
  if (da != db) return da ? -1 : 1;
  return 0;
}

// Ursache eines Verbindungsfehlers für das Protokoll: TLS-Fehler und freier interner Speicher
String netDetail(NetworkClientSecure &client) {
  char buf[96] = "";
  int e = client.lastError(buf, sizeof(buf));
  String d = "TLS " + String(e);
  if (buf[0]) d += " " + String(buf);
  d += ", RAM frei " + String(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024) + " KB, groesster Block " +
       String(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) / 1024) + " KB";
  return d;
}

// GET mit einem zweiten Versuch (Hotspot/DNS hakt gelegentlich)
int getWithRetry(HTTPClient &http, NetworkClientSecure &client) {
  int code = http.GET();
  if (code < 0) {
    LOGF("[Update] Verbindung fehlgeschlagen (%s), neuer Versuch", netDetail(client).c_str());
    delay(1500);
    code = http.GET();
  }
  return code;
}

bool internetReady(String &err) {
  if (WifiManager::offline()) {
    err = "Nur in Schalterstellung I (RTK) möglich, dann hat der Rover Internet.";
    return false;
  }
  if (!WifiManager::connected()) {
    err = "Keine Verbindung zum Hotspot.";
    return false;
  }
  return true;
}

void doCheck() {
  NetworkClientSecure client;
  client.useBuiltinCACertBundle();
  HTTPClient http;
  http.setTimeout(15000);
  http.setUserAgent("RTK-Rover/" FW_VERSION);
  String err;
  if (!http.begin(client, "https://api.github.com/repos/" OTA_REPO "/releases/latest")) {
    err = "Verbindung zu GitHub fehlgeschlagen.";
  } else {
    http.addHeader("Accept", "application/vnd.github+json");
    int code = getWithRetry(http, client);
    if (code == 404) {
      err = "Auf GitHub gibt es noch keine Version.";
    } else if (code != 200) {
      err = code < 0 ? "GitHub nicht erreichbar (" + HTTPClient::errorToString(code) + "; " + netDetail(client) + ")."
                     : "GitHub antwortet mit Fehler " + String(code) + ".";
    } else {
      String body = http.getString();
      JsonDocument filter;
      filter["tag_name"] = true;
      filter["published_at"] = true;
      filter["body"] = true;
      filter["assets"][0]["name"] = true;
      filter["assets"][0]["size"] = true;
      filter["assets"][0]["digest"] = true;
      filter["assets"][0]["browser_download_url"] = true;
      JsonDocument doc;
      if (deserializeJson(doc, body, DeserializationOption::Filter(filter))) {
        err = "Antwort von GitHub unverständlich.";
      } else {
        String tag = doc["tag_name"] | "";
        if (tag.startsWith("v")) tag.remove(0, 1);
        JsonObject asset;
        for (JsonObject a : doc["assets"].as<JsonArray>())
          if (a["name"] == OTA_ASSET) asset = a;
        if (tag.isEmpty() || asset.isNull()) {
          err = "Die neueste Version auf GitHub enthält keine " OTA_ASSET ".";
        } else {
          String notes = doc["body"] | "";
          if (notes.length() > NOTES_MAX) notes = notes.substring(0, NOTES_MAX) + " …";
          String digest = asset["digest"] | "";
          Lock l;
          gInfo.latest = tag;
          gInfo.published = doc["published_at"] | "";
          gInfo.notes = notes;
          gInfo.url = asset["browser_download_url"] | "";
          gInfo.size = asset["size"] | 0;
          gInfo.sha256 = digest.startsWith("sha256:") ? digest.substring(7) : "";
          gInfo.checkedAt = millis();
          gInfo.error = "";
          gInfo.state = compareVersions(FW_VERSION, tag) < 0 ? State::Available : State::UpToDate;
        }
      }
    }
    http.end();
  }
  if (!err.isEmpty()) {
    setState(State::Error, err);
    LOGF("[Update] Pruefung fehlgeschlagen: %s", err.c_str());
  } else {
    Info i = info();
    LOGF("[Update] installiert %s, auf GitHub %s (%lu Bytes)", FW_VERSION, i.latest.c_str(), (unsigned long)i.size);
  }
}

void doInstall() {
  Info i = info();
  String err;
  NetworkClientSecure client;
  client.useBuiltinCACertBundle();
  HTTPClient http;
  http.setTimeout(20000);
  http.setUserAgent("RTK-Rover/" FW_VERSION);
  http.setFollowRedirects(HTTPC_FORCE_FOLLOW_REDIRECTS);  // GitHub leitet auf seinen Download-Server um
  LOGF("[Update] lade %s (%lu Bytes)", i.latest.c_str(), (unsigned long)i.size);

  if (!http.begin(client, i.url)) {
    err = "Download konnte nicht gestartet werden.";
  } else {
    int code = getWithRetry(http, client);
    int len = http.getSize();
    if (code != 200) {
      err = "Download fehlgeschlagen (" + (code < 0 ? HTTPClient::errorToString(code) + "; " + netDetail(client) : String(code)) + ").";
    } else if (len <= 0) {
      err = "Downloadgröße unbekannt.";
    } else if (!Update.begin(len)) {
      err = String("Kein Platz für die neue Firmware: ") + Update.errorString();
    } else {
      SHA256Builder sha;
      sha.begin();
      NetworkClient *stream = http.getStreamPtr();
      static uint8_t buf[4096];
      int done = 0;
      uint32_t lastData = millis();
      while (done < len && err.isEmpty()) {
        size_t avail = stream->available();
        if (!avail) {
          if (!http.connected() || millis() - lastData > 20000) err = "Download abgebrochen.";
          else delay(5);
          continue;
        }
        int n = stream->readBytes(buf, min(avail, sizeof(buf)));
        if (n <= 0) continue;
        lastData = millis();
        sha.add(buf, n);
        if (Update.write(buf, n) != (size_t)n) err = String("Schreibfehler: ") + Update.errorString();
        done += n;
        Lock l;
        gInfo.progress = (uint8_t)((uint64_t)done * 100 / len);
      }
      sha.calculate();
      if (err.isEmpty() && !i.sha256.isEmpty() && !i.sha256.equalsIgnoreCase(sha.toString()))
        err = "Prüfsumme stimmt nicht, Datei beschädigt.";
      if (!err.isEmpty()) Update.abort();
      else if (!Update.end()) err = String("Firmware ungültig: ") + Update.errorString();
    }
    http.end();
  }

  if (!err.isEmpty()) {
    setState(State::Error, err);
    LOGF("[Update] fehlgeschlagen: %s", err.c_str());
  } else {
    setState(State::Done);
    LOGF("[Update] %s installiert, Neustart", i.latest.c_str());
    gRestartAt = millis() + 3000;
  }
}

// Wichtig: Die Arbeit läuft in einer eigenen Funktion, damit HTTP-/TLS-Objekte beim
// Verlassen wieder freigegeben werden. vTaskDelete() kehrt nicht zurück, lokale Objekte
// direkt in der Task-Funktion würden nie zerstört (Speicherleck ~40 KB je Vorgang).
void checkTask(void *) {
  doCheck();
  gBusy = false;
  vTaskDelete(nullptr);
}

void installTask(void *) {
  doInstall();
  gBusy = false;
  vTaskDelete(nullptr);
}

bool startTask(TaskFunction_t fn, const char *name, String &err) {
  if (gBusy) {
    err = "Läuft bereits.";
    return false;
  }
  gBusy = true;
  if (xTaskCreatePinnedToCore(fn, name, TASK_STACK, nullptr, 1, nullptr, 0) != pdPASS) {
    gBusy = false;
    err = "Zu wenig Speicher.";
    return false;
  }
  return true;
}
}  // namespace

void begin() {
  gMutex = xSemaphoreCreateMutex();
  esp_ota_img_states_t st;
  if (esp_ota_get_state_partition(esp_ota_get_running_partition(), &st) == ESP_OK &&
      st == ESP_OTA_IMG_PENDING_VERIFY) {
    gPending = true;
    LOGF("[Update] neue Firmware %s gestartet, wird nach 60 s bestaetigt", FW_VERSION);
  }
  // Eine als ungültig markierte Firmware im anderen Programmplatz = letztes Update ist beim Start gescheitert
  const esp_partition_t *bad = esp_ota_get_last_invalid_partition();
  if (bad && bad != esp_ota_get_running_partition()) {
    gRolledBack = true;
    LOGF("[Update] letztes Update ist beim Start gescheitert, alte Firmware %s laeuft", FW_VERSION);
  }
}

void loop() {
  if (gPending && millis() > VALID_AFTER_MS) {
    gPending = false;
    if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK)
      LOGF("[Update] Firmware %s laeuft stabil und ist bestaetigt", FW_VERSION);
  }
  if (gRestartAt && (int32_t)(millis() - gRestartAt) > 0) {
    SdLogger::stopRecording();
    delay(200);
    ESP.restart();
  }
}

bool startCheck(String &err) {
  if (!internetReady(err)) return false;
  if (gBusy) {
    err = "Läuft bereits.";
    return false;
  }
  State before = info().state;
  setState(State::Checking);
  if (!startTask(checkTask, "otaCheck", err)) {
    setState(before);
    return false;
  }
  return true;
}

bool startInstall(String &err) {
  if (!internetReady(err)) return false;
  {
    Lock l;
    if (gInfo.state != State::Available || gInfo.url.isEmpty()) {
      err = "Erst nach Update suchen.";
      return false;
    }
  }
  if (gBusy) {
    err = "Läuft bereits.";
    return false;
  }
  {
    Lock l;
    gInfo.state = State::Downloading;
    gInfo.progress = 0;
    gInfo.error = "";
  }
  if (!startTask(installTask, "otaInstall", err)) {
    setState(State::Available);
    return false;
  }
  return true;
}

Info info() {
  Lock l;
  return gInfo;
}

const char *stateName(State s) {
  switch (s) {
    case State::Checking: return "checking";
    case State::UpToDate: return "uptodate";
    case State::Available: return "available";
    case State::Downloading: return "downloading";
    case State::Done: return "done";
    case State::Error: return "error";
    default: return "idle";
  }
}

bool pendingVerify() { return gPending; }
bool rolledBack() { return gRolledBack; }

}  // namespace Ota
