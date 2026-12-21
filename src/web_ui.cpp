#include "web_ui.h"
#include "syslog.h"

#include <ArduinoJson.h>
#include <WebServer.h>
#include <WiFi.h>

#include "config.h"
#include "geo.h"
#include "gnss.h"
#include "height_out.h"
#include "ntrip_client.h"
#include "ota.h"
#include "position_out.h"
#include "raw_log.h"
#include "rtcm_stats.h"
#include "sd_logger.h"
#include "stake.h"
#include "survey.h"
#include "version.h"
#include "wifi_manager.h"

// web/index.html.gz (von tools/gzip_web.py erzeugt) wird über board_build.embed_files gelinkt
extern const uint8_t index_gz_start[] asm("_binary_web_index_html_gz_start");
extern const uint8_t index_gz_end[] asm("_binary_web_index_html_gz_end");

namespace {
WebServer server(80);
uint32_t gRestartAt = 0;

void sendJson(JsonDocument &doc, int code = 200) {
  String out;
  serializeJson(doc, out);
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", out);
}

void handleIndex() {
  server.sendHeader("Cache-Control", "no-cache");
  server.sendHeader("Content-Encoding", "gzip");
  server.send_P(200, "text/html; charset=utf-8", (const char *)index_gz_start, index_gz_end - index_gz_start);
}

void handleStatus() {
  JsonDocument doc;
  const GgaData &g = Gnss::gga();
  const GstData &s = Gnss::gst();
  uint32_t now = millis();

  JsonObject gnss = doc["gnss"].to<JsonObject>();
  bool fresh = g.valid && now - g.receivedAt < 3000;
  gnss["receiving"] = fresh;
  gnss["fix"] = fresh ? g.fixQuality : 0;
  gnss["fixText"] = fresh ? Gnss::fixQualityText(g.fixQuality) : "keine Daten";
  gnss["sats"] = g.satellites;
  gnss["hdop"] = g.hdop;
  {
    const DopData &d = Gnss::dop();
    if (fresh && d.valid && millis() - d.receivedAt < 3000) gnss["pdop"] = d.pdop;
  }
  if (fresh && g.fixQuality > 0) {
    gnss["lat"] = serialized(String(g.latitude, 9));
    gnss["lon"] = serialized(String(g.longitude, 9));
    gnss["alt"] = g.altitude;
    gnss["hEll"] = g.altitude + g.geoidSep;
    gnss["hEllGround"] = g.altitude + g.geoidSep - poleOffsetM();
    gnss["altGround"] = g.altitude - poleOffsetM();
  }
  {
    const HeightOut::State &h = HeightOut::state();
    JsonObject ho = gnss["height"].to<JsonObject>();
    ho["mode"] = h.requested;
    ho["used"] = h.used;
    ho["label"] = h.label;
    ho["warning"] = h.warning;
    ho["fallback"] = h.fallback;
    ho["nhnValid"] = h.nhnValid;
    ho["source"] = h.nhnSource;
    if (h.saposValid) ho["saposN"] = serialized(String(h.saposN, 3));
    if (h.gridValid) ho["gridN"] = serialized(String(h.gridN, 3));
    const Geo::GridStatus &gs = Geo::grid();
    JsonObject gj = ho["grid"].to<JsonObject>();
    gj["loaded"] = gs.loaded;
    if (gs.loaded) {
      gj["rows"] = gs.rows;
      gj["cols"] = gs.cols;
    } else {
      gj["error"] = gs.error;
    }
    if (fresh && h.hasFix) {
      ho["out"] = serialized(String(h.hOut, 3));
      if (h.nhnValid) {
        ho["nhn"] = serialized(String(h.hNhn, 3));
        ho["nhnGround"] = serialized(String(h.hNhn - h.pole, 3));
        ho["correction"] = serialized(String(h.hNhn - h.hEll, 3));
      }
      gnss["utmE"] = serialized(String(h.utmE, 3));
      gnss["utmN"] = serialized(String(h.utmN, 3));
    }
    const Geo::Projection &pr = Geo::projection();
    if (pr.valid) {
      JsonObject pj = ho["projection"].to<JsonObject>();
      pj["type"] = pr.type;
      pj["lon0"] = pr.lon0;
      pj["k0"] = serialized(String(pr.k0, 6));
      pj["fe"] = pr.fe;
      pj["fn"] = pr.fn;
    }
  }
  gnss["poleOffset"] = poleOffsetM();
  gnss["poleToApps"] = config.poleToApps;
  gnss["age"] = g.diffAge;
  gnss["utc"] = g.utcTime;
  {
    uint64_t u = Gnss::utcMsAt(g.receivedAt);
    gnss["local"] = u ? Gnss::formatLocal(u, false, true).substring(11, 19) + Gnss::formatLocal(u, false, true).substring(23) : "";
  }
  gnss["rateHz"] = Gnss::receiverRateHz();
  if (s.valid && now - s.receivedAt < 5000) {
    gnss["hAcc"] = sqrtf(s.stdLat * s.stdLat + s.stdLon * s.stdLon);
    gnss["vAcc"] = s.stdAlt;
  }
  gnss["sentences"] = Gnss::nmeaSentences();
  gnss["checksumErrors"] = Gnss::checksumErrors();
  gnss["gga"] = Gnss::lastGgaSentence();

  JsonArray systems = gnss["systems"].to<JsonArray>();
  for (int i = 0; i < Gnss::SAT_SYSTEMS; i++) {
    const SatSystemInfo &si = Gnss::satSystem(i);
    if (si.inView == 0) continue;
    JsonObject o = systems.add<JsonObject>();
    o["name"] = Gnss::satSystemName(i);
    o["inView"] = si.inView;
    o["cn0"] = si.snrCount ? (float)si.snrSum / si.snrCount : 0;
  }

  JsonObject wifi = doc["wifi"].to<JsonObject>();
  wifi["connected"] = WifiManager::connected();
  wifi["ssid"] = WifiManager::ssid();
  wifi["ip"] = WifiManager::connected() ? WiFi.localIP().toString() : "";
  wifi["rssi"] = WifiManager::connected() ? WiFi.RSSI() : 0;
  wifi["status"] = WifiManager::statusTextSta();
  wifi["apActive"] = WifiManager::apActive();
  wifi["apSsid"] = WifiManager::apSsid();
  wifi["apIp"] = WifiManager::apIp();

  JsonObject ntrip = doc["ntrip"].to<JsonObject>();
  ntrip["enabled"] = config.ntripEnabled;
  doc["rtkMode"] = config.ntripEnabled;
  doc["switchState"] = modeSwitchState;
  doc["offline"] = WifiManager::offline();
  ntrip["state"] = NtripClient::stateText();
  ntrip["streaming"] = NtripClient::state() == NtripClient::State::Streaming;
  ntrip["host"] = config.ntripHost;
  ntrip["mount"] = config.ntripMountpoint;
  ntrip["bytes"] = NtripClient::bytesReceived();
  ntrip["rtcmTypes"] = RtcmStats::summary();
  ntrip["rtcmMessages"] = RtcmStats::messages();
  ntrip["transform"] = RtcmStats::seen(1021) || RtcmStats::seen(1023);
  ntrip["reconnects"] = NtripClient::reconnects();
  ntrip["error"] = NtripClient::lastError();
  ntrip["sinceData"] = NtripClient::bytesReceived() ? NtripClient::msSinceLastData() : -1;
  {
    RawLog::Status rs = RawLog::status();
    JsonObject rj = doc["raw"].to<JsonObject>();
    rj["mode"] = rs.mode;
    rj["writing"] = rs.writing;
    rj["flowing"] = rs.flowing;
    rj["file"] = rs.file;
    rj["kb"] = rs.bytes / 1024;
    rj["error"] = rs.error;
  }
  doc["qMaxAgeS"] = config.qMaxAgeS;

  JsonObject apps = doc["apps"].to<JsonObject>();
  apps["tcp"] = PositionOut::tcpClients();
  apps["ble"] = PositionOut::bleClients();
  apps["tcpPort"] = config.tcpPort;
  apps["externalRtcm"] = PositionOut::externalRtcmBytes();

  SdLogger::Status sdst = SdLogger::status();
  JsonObject sd = doc["sd"].to<JsonObject>();
  sd["mounted"] = sdst.mounted;
  sd["recording"] = sdst.recording;
  sd["session"] = sdst.session;
  sd["seconds"] = sdst.recordingSeconds;
  sd["freeGB"] = sdst.freeBytes / 1e9;
  sd["error"] = sdst.error;

  JsonObject sys = doc["system"].to<JsonObject>();
  sys["uptime"] = now / 1000;
  sys["heap"] = ESP.getFreeHeap();
  sys["psram"] = ESP.getFreePsram();
  sys["name"] = config.deviceName;
  sys["version"] = FW_VERSION;
  {
    Gnss::ReinitState r = Gnss::reinitState();
    JsonObject ri = doc["reinit"].to<JsonObject>();
    ri["running"] = r.running;
    ri["dropped"] = r.dropped;
    ri["done"] = r.done;
    ri["timeout"] = r.timeout;
    ri["seconds"] = r.elapsedS;
  }

  sendJson(doc);
}

void handleGetConfig() {
  JsonDocument doc;
  doc["deviceName"] = config.deviceName;
  doc["hotspotSsid"] = config.hotspotSsid;
  doc["hotspotPasswordSet"] = !config.hotspotPassword.isEmpty();
  doc["hotspotStaticIp"] = config.hotspotStaticIp;
  doc["hotspotIp"] = config.hotspotIp;
  doc["gnssBaud"] = config.gnssBaud;
  doc["gnssRateHz"] = config.gnssRateHz;
  doc["ntripEnabled"] = config.ntripEnabled;
  doc["ntripHost"] = config.ntripHost;
  doc["ntripPort"] = config.ntripPort;
  doc["ntripMountpoint"] = config.ntripMountpoint;
  doc["ntripUser"] = config.ntripUser;
  doc["ntripPasswordSet"] = !config.ntripPassword.isEmpty();
  doc["ntripVersion"] = config.ntripVersion;
  doc["ntripGgaIntervalMs"] = config.ntripGgaIntervalMs;
  doc["tcpPort"] = config.tcpPort;
  doc["bleEnabled"] = config.bleEnabled;
  doc["poleHeightM"] = config.poleHeightM;
  doc["antennaOffsetM"] = config.antennaOffsetM;
  doc["poleToApps"] = config.poleToApps;
  doc["heightMode"] = config.heightMode;
  doc["ledBrightness"] = config.ledBrightness;
  doc["qFixOnly"] = config.qFixOnly;
  doc["qMaxPosCm"] = config.qMaxPosCm;
  doc["qMaxHCm"] = config.qMaxHCm;
  doc["qMaxPdop"] = config.qMaxPdop;
  doc["qMaxAgeS"] = config.qMaxAgeS;
  doc["elevMaskDeg"] = config.elevMaskDeg;
  float re = Gnss::receiverElevationMask();
  if (!isnan(re)) doc["elevMaskReceiver"] = re;
  doc["rawMode"] = config.rawMode;
  sendJson(doc);
}

// Übernimmt nur Felder, die im JSON vorkommen. Leere Passwörter = unverändert.
void handlePostConfig() {
  JsonDocument in;
  if (deserializeJson(in, server.arg("plain"))) {
    JsonDocument err;
    err["ok"] = false;
    err["error"] = "Ungueltiges JSON";
    sendJson(err, 400);
    return;
  }

  auto setStr = [&](const char *key, String &target) {
    if (in[key].is<const char *>()) target = in[key].as<String>();
  };
  auto setPass = [&](const char *key, String &target) {
    if (in[key].is<const char *>() && !in[key].as<String>().isEmpty()) target = in[key].as<String>();
  };

  setStr("deviceName", config.deviceName);
  setStr("hotspotSsid", config.hotspotSsid);
  setPass("hotspotPassword", config.hotspotPassword);
  if (in["hotspotStaticIp"].is<bool>()) config.hotspotStaticIp = in["hotspotStaticIp"];
  setStr("hotspotIp", config.hotspotIp);
  if (in["gnssBaud"].is<uint32_t>()) config.gnssBaud = in["gnssBaud"];
  if (in["gnssRateHz"].is<uint8_t>()) config.gnssRateHz = constrain(in["gnssRateHz"].as<int>(), 1, 20);
  setStr("ntripHost", config.ntripHost);
  if (in["ntripPort"].is<uint16_t>()) config.ntripPort = in["ntripPort"];
  setStr("ntripMountpoint", config.ntripMountpoint);
  setStr("ntripUser", config.ntripUser);
  setPass("ntripPassword", config.ntripPassword);
  if (in["ntripVersion"].is<uint8_t>()) config.ntripVersion = in["ntripVersion"] == 2 ? 2 : 1;
  if (in["tcpPort"].is<uint16_t>()) config.tcpPort = in["tcpPort"];
  if (in["bleEnabled"].is<bool>()) config.bleEnabled = in["bleEnabled"];
  if (in["poleHeightM"].is<float>()) config.poleHeightM = constrain(in["poleHeightM"].as<float>(), 0.0f, 10.0f);
  if (in["antennaOffsetM"].is<float>())
    config.antennaOffsetM = constrain(in["antennaOffsetM"].as<float>(), -1.0f, 1.0f);
  if (in["poleToApps"].is<bool>()) config.poleToApps = in["poleToApps"];
  if (in["heightMode"].is<uint8_t>()) config.heightMode = min<uint8_t>(in["heightMode"].as<uint8_t>(), 2);
  if (in["ledBrightness"].is<int>()) {
    config.ledBrightness = ledStep(in["ledBrightness"].as<int>());
  }
  if (in["qFixOnly"].is<bool>()) config.qFixOnly = in["qFixOnly"];
  if (in["qMaxPosCm"].is<float>()) config.qMaxPosCm = constrain(in["qMaxPosCm"].as<float>(), 0.1f, 1000.0f);
  if (in["qMaxHCm"].is<float>()) config.qMaxHCm = constrain(in["qMaxHCm"].as<float>(), 0.1f, 1000.0f);
  if (in["qMaxPdop"].is<float>()) config.qMaxPdop = constrain(in["qMaxPdop"].as<float>(), 1.0f, 99.0f);
  if (in["qMaxAgeS"].is<float>()) config.qMaxAgeS = constrain(in["qMaxAgeS"].as<float>(), 1.0f, 600.0f);
  if (in["elevMaskDeg"].is<float>()) {
    config.elevMaskDeg = constrain(in["elevMaskDeg"].as<float>(), 0.0f, 45.0f);
    Gnss::setElevationMask(config.elevMaskDeg);
  }
  if (in["rawMode"].is<int>()) config.rawMode = constrain(in["rawMode"].as<int>(), 0, 2);

  Config::save();

  // Stab-Einstellungen wirken sofort, alles andere braucht einen Neustart
  bool restart = false;
  for (JsonPair kv : in.as<JsonObject>()) {
    const char *k = kv.key().c_str();
    static const char *const LIVE[] = {"poleHeightM", "antennaOffsetM", "poleToApps", "heightMode",
                                       "ledBrightness", "qFixOnly", "qMaxPosCm", "qMaxHCm",
                                       "qMaxPdop", "qMaxAgeS", "elevMaskDeg", "rawMode"};
    bool live = false;
    for (const char *l : LIVE) live |= !strcmp(k, l);
    if (!live) restart = true;
  }
  if (restart) {
    LOGF("[Web] Konfiguration gespeichert, Neustart in 1 s.");
    gRestartAt = millis() + 1000;
  } else if (in["ledBrightness"].is<int>()) {
    LOGF("[Web] LED-Helligkeit %u %%", config.ledBrightness);
  } else if (in["rawMode"].is<int>()) {
    LOGF("[Web] Rohdaten: %s", config.rawMode == 2 ? "durchgehend" : config.rawMode == 1 ? "waehrend Punktmessungen" : "aus");
  } else if (in["qMaxPosCm"].is<float>() || in["elevMaskDeg"].is<float>()) {
    LOGF("[Web] Messqualitaet: %s, Lage %.1f cm, Hoehe %.1f cm, PDOP %.1f, Korrekturalter %.0f s, Elevationsmaske %.0f Grad",
         config.qFixOnly ? "nur FIX" : "FIX/FLOAT", config.qMaxPosCm, config.qMaxHCm, config.qMaxPdop, config.qMaxAgeS,
         config.elevMaskDeg);
  } else {
    LOGF("[Web] Modus %s (Schalter), Stab %.3f m + Antenne %.3f m, an Apps %s, Hoehe: %s",
         config.ntripEnabled ? "RTK" : "Nur GNSS", config.poleHeightM, config.antennaOffsetM,
         config.poleToApps ? "an" : "aus", HeightOut::modeName(config.heightMode));
  }

  JsonDocument out;
  out["ok"] = true;
  out["restart"] = restart;
  sendJson(out);
}

// ---------- SD-Karte ----------
void handleSdStatus() {
  JsonDocument doc;
  SdLogger::Status s = SdLogger::status();
  doc["mounted"] = s.mounted;
  doc["fsType"] = s.fsType;
  doc["cardGB"] = s.cardBytes / 1e9;
  doc["freeGB"] = s.freeBytes / 1e9;
  doc["recording"] = s.recording;
  doc["session"] = s.session;
  doc["seconds"] = s.recordingSeconds;
  doc["trackRows"] = s.trackRows;
  doc["error"] = s.error;
  doc["logTrack"] = config.logTrack;
  doc["logNmea"] = config.logNmea;
  doc["logTrackIntervalMs"] = config.logTrackIntervalMs;
  doc["logAutoStart"] = config.logAutoStart;

  JsonArray files = doc["files"].to<JsonArray>();
  SdLogger::listFiles(
      [](const char *session, const char *name, uint64_t size, void *ctx) {
        JsonObject o = static_cast<JsonArray *>(ctx)->add<JsonObject>();
        o["session"] = session;
        o["name"] = name;
        o["size"] = size;
      },
      &files);
  sendJson(doc);
}

// Body: {"logTrack":true,"logNmea":true,"logTrackIntervalMs":0,"logAutoStart":false}
// Die Auswahl wird gespeichert (ohne Neustart) und die Aufzeichnung gestartet.
void handleSdStart() {
  JsonDocument in;
  deserializeJson(in, server.arg("plain"));
  if (in["logTrack"].is<bool>()) config.logTrack = in["logTrack"];
  if (in["logNmea"].is<bool>()) config.logNmea = in["logNmea"];
  if (in["logTrackIntervalMs"].is<uint32_t>()) config.logTrackIntervalMs = in["logTrackIntervalMs"];
  if (in["logAutoStart"].is<bool>()) config.logAutoStart = in["logAutoStart"];
  Config::save();

  JsonDocument out;
  if (!config.logTrack && !config.logNmea) {
    out["ok"] = false;
    out["error"] = "Bitte Track oder NMEA auswaehlen";
    sendJson(out, 400);
    return;
  }
  SdLogger::Options opt;
  opt.track = config.logTrack;
  opt.nmea = config.logNmea;
  opt.trackIntervalMs = config.logTrackIntervalMs;
  bool ok = SdLogger::startRecording(opt);
  out["ok"] = ok;
  if (!ok) out["error"] = SdLogger::status().error;
  sendJson(out, ok ? 200 : 409);
}

void handleSdStop() {
  SdLogger::stopRecording();
  JsonDocument out;
  out["ok"] = true;
  sendJson(out);
}

// Nur die Optionen speichern (z. B. Autostart umschalten), ohne Aufzeichnung zu starten
void handleSdOptions() {
  JsonDocument in;
  deserializeJson(in, server.arg("plain"));
  if (in["logTrack"].is<bool>()) config.logTrack = in["logTrack"];
  if (in["logNmea"].is<bool>()) config.logNmea = in["logNmea"];
  if (in["logTrackIntervalMs"].is<uint32_t>()) config.logTrackIntervalMs = in["logTrackIntervalMs"];
  if (in["logAutoStart"].is<bool>()) config.logAutoStart = in["logAutoStart"];
  Config::save();
  JsonDocument out;
  out["ok"] = true;
  sendJson(out);
}

void handleSdDownload() {
  String path = server.arg("path");
  int64_t size = SdLogger::openForRead(path);
  if (size < 0) {
    server.send(404, "text/plain", "Datei nicht gefunden");
    return;
  }
  String name = path.substring(path.lastIndexOf('/') + 1);
  server.sendHeader("Content-Disposition", "attachment; filename=\"" + name + "\"");
  server.setContentLength((size_t)size);
  server.send(200, name.endsWith(".csv") ? "text/csv" : name.endsWith(".geojson") ? "application/geo+json" : "text/plain", "");
  static uint8_t buf[4096];
  int n;
  while ((n = SdLogger::readChunk(buf, sizeof(buf))) > 0) {
    server.sendContent(reinterpret_cast<const char *>(buf), n);
  }
  SdLogger::closeRead();
}

void handleSdDelete() {
  bool ok = !(Survey::active() && server.arg("session") == Survey::folder()) &&
            SdLogger::deleteSession(server.arg("session"));
  if (ok && server.arg("session") == Stake::FOLDER) Stake::unload();
  JsonDocument out;
  out["ok"] = ok;
  if (!ok) out["error"] = "Loeschen nicht moeglich (laufende Aufzeichnung?)";
  sendJson(out, ok ? 200 : 409);
}

void handleSdDeleteFile() {
  String path = server.arg("path");
  JsonDocument out;
  String err;
  bool ok;
  if (Survey::active() && path.startsWith(Survey::folder() + "/")) {
    ok = false;
    err = "Datei gehört zur laufenden Erhebung.";
  } else {
    ok = SdLogger::deleteFile(path, err);
  }
  // Gelöschte Absteckdatei war geladen: Punktliste leeren
  if (ok && !Stake::file().isEmpty() && path == String(Stake::FOLDER) + "/" + Stake::file()) Stake::unload();
  out["ok"] = ok;
  if (!ok) out["error"] = err;
  sendJson(out, ok ? 200 : 409);
}

void handleLog() {
  JsonDocument doc;
  JsonArray lines = doc["lines"].to<JsonArray>();
  SysLog::recent(
      [](const SysLog::Entry &e, void *ctx) {
        uint64_t utc = Gnss::utcMsAt(e.ms);
        String ts = utc ? Gnss::formatLocal(utc).substring(11, 19) : "+" + String(e.ms / 1000) + "s";
        static_cast<JsonArray *>(ctx)->add(ts + "  " + e.text);
      },
      &lines);
  sendJson(doc);
}

void handleOta() {
  JsonDocument doc;
  Ota::Info i = Ota::info();
  doc["current"] = FW_VERSION;
  doc["repo"] = OTA_REPO;
  doc["state"] = Ota::stateName(i.state);
  doc["latest"] = i.latest;
  doc["published"] = i.published;
  doc["notes"] = i.notes;
  doc["size"] = i.size;
  doc["progress"] = i.progress;
  doc["error"] = i.error;
  doc["checkedAgo"] = i.checkedAt ? (millis() - i.checkedAt) / 1000 : -1;
  doc["online"] = !WifiManager::offline() && WifiManager::connected();
  doc["pendingVerify"] = Ota::pendingVerify();
  doc["rolledBack"] = Ota::rolledBack();
  sendJson(doc);
}

void handleOtaAction(bool install) {
  JsonDocument out;
  String err;
  bool ok = install ? Ota::startInstall(err) : Ota::startCheck(err);
  out["ok"] = ok;
  if (!ok) out["error"] = err;
  sendJson(out);
}

void pointJson(JsonObject o, const Survey::Point &p) {
  o["nr"] = p.nr;
  o["code"] = p.code;
  o["time"] = p.time;
  o["tStart"] = p.tStart;
  o["tEnd"] = p.tEnd;
  o["e"] = serialized(String(p.east, 3));
  o["n"] = serialized(String(p.north, 3));
  if (!isnan(p.hNhn)) o["hNhn"] = serialized(String(p.hNhn, 3));
  o["hEll"] = serialized(String(p.hEll, 3));
  o["lat"] = serialized(String(p.lat, 9));
  o["lon"] = serialized(String(p.lon, 9));
  o["fix"] = p.fix;
  o["epochs"] = p.epochs;
  o["seconds"] = p.seconds;
  o["sdPos"] = serialized(String(p.sdPos * 100, 1));
  o["sdH"] = serialized(String(p.sdH * 100, 1));
  o["sats"] = p.sats;
  o["hdop"] = serialized(String(p.hdop, 2));
  if (!isnan(p.pdop)) o["pdop"] = serialized(String(p.pdop, 2));
  if (!isnan(p.vdop)) o["vdop"] = serialized(String(p.vdop, 2));
  o["age"] = serialized(String(p.diffAge, 1));
  o["pole"] = serialized(String(p.pole, 3));
  o["qual"] = p.qual;
}

void handleSurvey() {
  JsonDocument doc;
  doc["active"] = Survey::active();
  doc["measuring"] = Survey::measuring() && !Survey::measuringFree();
  static const char *const PHASES[] = {"idle", "observe"};
  doc["phase"] = PHASES[(int)Survey::phase()];
  doc["phaseS"] = Survey::phaseSeconds();
  doc["observeS"] = Survey::observeSeconds();
  doc["folder"] = Survey::folder();
  doc["error"] = Survey::lastError();
  doc["count"] = Survey::count();
  doc["nextNr"] = Survey::nextNr();
  if (Survey::hasPending()) pointJson(doc["pending"].to<JsonObject>(), Survey::pendingPoint());
  sendJson(doc);
}

void handleSurveyAction(int action) {
  JsonDocument in, out;
  deserializeJson(in, server.arg("plain"));
  String err;
  bool ok = true;
  if (action == 0) ok = Survey::start(err);
  else if (action == 1) ok = Survey::stop(err);
  else if (action == 2) ok = Survey::measure(in["code"] | "", in["seconds"] | 10, err);
  else if (action == 4) ok = Survey::resolvePending(in["save"] | false, err);
  else if (action == 5) {  // berechneter Punkt (Exzentermessung)
    Survey::Point p;
    p.code = in["code"] | "";
    p.east = in["e"] | NAN;
    p.north = in["n"] | NAN;
    p.hNhn = in["hNhn"].is<double>() ? in["hNhn"].as<double>() : NAN;
    p.hEll = in["hEll"].is<double>() ? in["hEll"].as<double>() : NAN;
    p.lat = in["lat"] | 0.0;
    p.lon = in["lon"] | 0.0;
    p.fix = in["fix"] | 0;
    p.sdPos = (in["sdPos"] | 0.0f) / 100;
    p.sdH = (in["sdH"] | 0.0f) / 100;
    p.sats = in["sats"] | 0;
    p.pdop = in["pdop"].is<float>() ? in["pdop"].as<float>() : NAN;
    p.diffAge = in["age"] | 0.0f;
    p.pole = in["pole"] | 0.0f;
    p.methode = in["methode"] | "";
    p.qual = in["qual"] | "";
    p.note = in["note"] | "";
    String nr;
    if (isnan(p.east) || isnan(p.north)) {
      ok = false;
      err = "Koordinaten fehlen.";
    } else {
      ok = Survey::addPoint(p, nr, err);
      if (ok) out["nr"] = nr;
    }
  } else if (action == 6) {  // Punkt bearbeiten
    Survey::Edit e;
    if (in["nr"].is<const char *>()) e.setNr = true, e.nr = in["nr"].as<String>();
    if (in["code"].is<const char *>()) e.setCode = true, e.code = in["code"].as<String>();
    if (in["note"].is<const char *>()) e.setNote = true, e.note = in["note"].as<String>();
    if (in["methode"].is<const char *>()) e.setMethode = true, e.methode = in["methode"].as<String>();
    if (in["pole"].is<float>()) e.setPole = true, e.pole = in["pole"].as<float>();
    if (in["korr"].is<float>()) e.setKorr = true, e.korr = in["korr"].as<float>();
    ok = Survey::editPoint(in["folder"] | "", in["row"] | 0, in["time"] | "", in["action"] | "", e, err);
  } else Survey::cancel();
  out["ok"] = ok;
  if (!ok) out["error"] = err;
  sendJson(out, ok ? 200 : 409);
}

// Satelliten je Band (Reiter GNSS)
void handleSats() {
  static Gnss::SatInfo sats[120];
  size_t n = Gnss::satellites(sats, 120);
  JsonDocument doc;
  JsonArray bands = doc["bands"].to<JsonArray>();
  for (int i = 0; i < Gnss::SAT_SYSTEMS; i++) bands.add(Gnss::bandNames(i));
  JsonArray names = doc["systems"].to<JsonArray>();
  for (int i = 0; i < Gnss::SAT_SYSTEMS; i++) names.add(Gnss::satSystemName(i));
  JsonArray a = doc["sats"].to<JsonArray>();
  for (size_t i = 0; i < n; i++) {
    const Gnss::SatInfo &s = sats[i];
    JsonArray o = a.add<JsonArray>();
    o.add(s.sys);
    o.add(s.prn);
    o.add(s.elev);
    o.add(s.az);
    o.add(s.used ? 1 : 0);
    JsonArray c = o.add<JsonArray>();
    for (int k = 0; k < Gnss::SAT_BANDS; k++) c.add(s.cn0[k]);
  }
  doc["mask"] = config.elevMaskDeg;
  sendJson(doc);
}

void handleStake() {
  JsonDocument doc;
  doc["file"] = Stake::file();
  std::vector<String> files;
  Stake::listFiles(files);
  JsonArray fa = doc["files"].to<JsonArray>();
  for (const String &f : files) fa.add(f);
  sendJson(doc);
}

void handleStakeAction(int action) {
  JsonDocument out;
  String err;
  bool ok = action == 0 ? Stake::importGeoJson(server.arg("name"), server.arg("plain"), err)
                        : Stake::select(server.arg("name"), err);
  out["ok"] = ok;
  if (!ok) out["error"] = err;
  out["file"] = Stake::file();
  sendJson(out);
}

// Einzelmessung (Kontrollmessung beim Abstecken, Reiter Messen)
void handleMeasure() {
  JsonDocument doc;
  doc["measuring"] = Survey::measuringFree();
  doc["busy"] = Survey::measuring() && !Survey::measuringFree();  // Erhebung misst gerade
  doc["phaseS"] = Survey::phaseSeconds();
  doc["observeS"] = Survey::observeSeconds();
  doc["error"] = Survey::lastError();
  doc["id"] = Survey::freeId();
  if (Survey::freeId()) pointJson(doc["p"].to<JsonObject>(), Survey::freeResult());
  sendJson(doc);
}

void handleMeasureAction(bool start) {
  JsonDocument out;
  if (start) {
    JsonDocument in;
    deserializeJson(in, server.arg("plain"));
    String err;
    uint32_t id = 0;
    bool ok = Survey::measureFree(in["seconds"] | 5, id, err);
    out["ok"] = ok;
    if (ok) out["id"] = id;
    else out["error"] = err;
  } else {
    if (Survey::measuringFree()) Survey::cancel();
    out["ok"] = true;
  }
  sendJson(out);
}

// Schreibt Text in RTK/Absteckung/ oder RTK/Messen/ (nur .csv, .geojson, .txt).
// mode=append hängt an; mit header wird eine neue Datei mit dieser Kopfzeile begonnen. Hat eine
// vorhandene Datei eine andere Kopfzeile (ältere Version), geht es in <Name>_2.csv usw. weiter.
// mode=replace ersetzt die Datei.
bool putPathAllowed(const String &p) {
  int s = p.indexOf('/');
  if (s < 0 || p.indexOf('/', s + 1) >= 0) return false;
  String dir = p.substring(0, s), name = p.substring(s + 1);
  if (dir != Stake::FOLDER && dir != "Messen") return false;
  if (name.isEmpty() || name.length() > 80 || name.startsWith(".")) return false;
  for (char c : name)
    if (!isalnum((unsigned char)c) && c != '_' && c != '-' && c != '.') return false;
  return name.endsWith(".csv") || name.endsWith(".geojson") || name.endsWith(".txt");
}

void handleSdPut() {
  JsonDocument out;
  String path = server.arg("path"), header = server.arg("header");
  bool append = server.arg("mode") != "replace";
  String text = server.arg("plain");
  String err;
  if (!putPathAllowed(path)) err = "Ungültiger Pfad.";
  else if (!SdLogger::mounted()) err = "Keine SD-Karte.";
  else if (text.length() > Stake::MAX_BYTES) err = "Zu groß.";
  if (err.isEmpty()) {
    SdLogger::makeDir(path.substring(0, path.indexOf('/')));
    if (append && !header.isEmpty()) {
      int dot = path.lastIndexOf('.');
      String base = path.substring(0, dot), ext = path.substring(dot);
      for (int i = 2; i < 10 && SdLogger::exists(path) && SdLogger::firstLine(path) != header; i++)
        path = base + "_" + String(i) + ext;
      if (!SdLogger::exists(path)) text = header + "\n" + text;
    }
    bool ok = append ? SdLogger::appendText(path, text) : SdLogger::replaceText(path, text);  // ersetzen über .tmp
    if (!ok) err = "Schreiben auf die SD-Karte fehlgeschlagen.";
  }
  out["ok"] = err.isEmpty();
  if (err.isEmpty()) out["path"] = path;
  else out["error"] = err;
  sendJson(out, err.isEmpty() ? 200 : 409);
}

void handleRestart() {
  JsonDocument out;
  out["ok"] = true;
  sendJson(out);
  gRestartAt = millis() + 500;
}
}  // namespace

namespace WebUi {

// Captive Portal: Im Einrichtungs-WLAN leitet jede unbekannte Adresse (auch die
// Pruefseiten von iOS/Android/Windows) auf die Weboberflaeche um. Das Handy
// oeffnet die Seite dann von selbst.
void handleNotFound() {
  if (WifiManager::apActive() && server.client().localIP() == WiFi.softAPIP()) {
    server.sendHeader("Location", "http://" + WiFi.softAPIP().toString() + "/", true);
    server.send(302, "text/plain", "");
    return;
  }
  server.send(404, "text/plain", "Nicht gefunden");
}

void begin() {
  server.on("/", HTTP_GET, handleIndex);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/config", HTTP_GET, handleGetConfig);
  server.on("/api/config", HTTP_POST, handlePostConfig);
  server.on("/api/restart", HTTP_POST, handleRestart);
  server.on("/api/sd", HTTP_GET, handleSdStatus);
  server.on("/api/sd/start", HTTP_POST, handleSdStart);
  server.on("/api/sd/stop", HTTP_POST, handleSdStop);
  server.on("/api/sd/options", HTTP_POST, handleSdOptions);
  server.on("/api/sd/download", HTTP_GET, handleSdDownload);
  server.on("/api/sd/delete", HTTP_POST, handleSdDelete);
  server.on("/api/sd/deletefile", HTTP_POST, handleSdDeleteFile);
  server.on("/api/log", HTTP_GET, handleLog);
  server.on("/api/ota", HTTP_GET, handleOta);
  server.on("/api/survey", HTTP_GET, handleSurvey);
  server.on("/api/survey/start", HTTP_POST, [] { handleSurveyAction(0); });
  server.on("/api/survey/stop", HTTP_POST, [] { handleSurveyAction(1); });
  server.on("/api/survey/point", HTTP_POST, [] { handleSurveyAction(2); });
  server.on("/api/gnss/reinit", HTTP_POST, [] {
    Gnss::reinitialize();
    JsonDocument out;
    out["ok"] = true;
    sendJson(out);
  });
  server.on("/api/stake", HTTP_GET, handleStake);
  server.on("/api/stake/import", HTTP_POST, [] { handleStakeAction(0); });
  server.on("/api/stake/load", HTTP_POST, [] { handleStakeAction(1); });
  server.on("/api/measure", HTTP_GET, handleMeasure);
  server.on("/api/measure", HTTP_POST, [] { handleMeasureAction(true); });
  server.on("/api/measure/cancel", HTTP_POST, [] { handleMeasureAction(false); });
  server.on("/api/sd/put", HTTP_POST, handleSdPut);
  server.on("/api/survey/cancel", HTTP_POST, [] { handleSurveyAction(3); });
  server.on("/api/survey/pending", HTTP_POST, [] { handleSurveyAction(4); });
  server.on("/api/survey/add", HTTP_POST, [] { handleSurveyAction(5); });
  server.on("/api/survey/edit", HTTP_POST, [] { handleSurveyAction(6); });
  server.on("/api/sats", HTTP_GET, handleSats);
  server.on("/api/ota/check", HTTP_POST, [] { handleOtaAction(false); });
  server.on("/api/ota/install", HTTP_POST, [] { handleOtaAction(true); });
  server.onNotFound(handleNotFound);
  server.begin();
  LOGF("[Web] Weboberflaeche auf Port 80 gestartet.");
}

void loop() {
  server.handleClient();
  if (gRestartAt && (int32_t)(millis() - gRestartAt) > 0) ESP.restart();
}

}  // namespace WebUi
