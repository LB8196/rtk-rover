"""Simulator für die Weboberfläche des RTK-Rovers.

Startet einen kleinen Webserver, der web/index.html ausliefert und die
JSON-API des Rovers (/api/status, /api/config, /api/restart) mit simulierten
Daten nachbildet. Gespeicherte Einstellungen bleiben erhalten, solange der
Simulator läuft. Änderungen an web/index.html sind nach Neuladen sofort sichtbar.

Start (im Projektordner):
    %USERPROFILE%\\.platformio\\penv\\Scripts\\python.exe tools\\web_sim.py
Dann im Browser: http://localhost:8080
Simulationssteuerung: http://localhost:8080/sim
"""

import json
import math
import os
import random
import re
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

PORT = 8080
HERE = os.path.dirname(os.path.abspath(__file__))
INDEX = os.path.join(HERE, "..", "web", "index.html")
START = time.time()

FIX_TEXT = {0: "kein Fix", 1: "GPS (autonom)", 2: "DGPS", 4: "RTK FIX", 5: "RTK FLOAT"}

config = {
    "deviceName": "RTK-Rover",
    "hotspotSsid": "Mein iPhone", "hotspotPassword": "beispiel",
    "hotspotStaticIp": True, "hotspotIp": "172.20.10.10",
    "gnssBaud": 460800, "gnssRateHz": 5,
    "ntripEnabled": True, "ntripHost": "www.sapos-bw-ntrip.de", "ntripPort": 2101,
    "ntripMountpoint": "VRS_3_4G_BW", "ntripUser": "", "ntripPassword": "",
    "ntripVersion": 1, "ntripGgaIntervalMs": 10000,
    "tcpPort": 9000, "bleEnabled": True,
}

config.update({"poleHeightM": 0.0, "antennaOffsetM": 0.0, "poleToApps": False, "heightMode": 1, "ledBrightness": 100})
config.update({"logTrack": True, "logNmea": True, "logTrackIntervalMs": 0, "logAutoStart": False})

# Steuerbar über /sim
ota = {"state": "idle", "t": 0, "latest": "", "published": "", "notes": "", "size": 0, "progress": 0}
sim = {"switch": 1, "scenario": "fix", "wifi": True, "receiver": True, "ble": 1, "tcp": 0, "sdcard": True}

# Simulierte SD-Karte
sd = {"recording": False, "session": "", "started": 0.0, "rows": 0,
      "files": [{"session": "", "name": "system.log", "size": 18234},
                {"session": "2026-12-11_081502", "name": "track_081502.csv", "size": 412880},
                {"session": "2026-12-11_081502", "name": "nmea_081502.nmea", "size": 2381120}]}
logs = []


def log(text):
    logs.append(time.strftime("%H:%M:%S", time.gmtime()) + "  " + text)
    del logs[:-60]


log("[System] Start, Firmware v0.5 (Simulator)")
log("[SD] Karte erkannt: exFAT, 63.9 GB, 63.2 GB frei")


def pole_offset():
    return round(float(config["poleHeightM"]) + float(config["antennaOffsetM"]), 3)


def sd_status():
    if sd["recording"]:
        sd["rows"] = int((time.time() - sd["started"]) * config["gnssRateHz"])
    secs = int(time.time() - sd["started"]) if sd["recording"] else 0
    files = list(sd["files"])
    if sd["recording"]:
        hh = sd["session"][-6:]
        if config["logTrack"]:
            files.append({"session": sd["session"], "name": f"track_{hh}.csv", "size": sd["rows"] * 110})
        if config["logNmea"]:
            files.append({"session": sd["session"], "name": f"nmea_{hh}.nmea", "size": secs * 2900})
    return {"mounted": sim["sdcard"], "fsType": "exFAT", "cardGB": 63.9, "freeGB": 63.2, "recording": sd["recording"],
            "session": sd["session"], "seconds": secs, "trackRows": sd["rows"], "error": "",
            "logTrack": config["logTrack"], "logNmea": config["logNmea"],
            "logTrackIntervalMs": config["logTrackIntervalMs"], "logAutoStart": config["logAutoStart"],
            "files": files if sim["sdcard"] else []}
survey = {"active": False, "folder": "", "points": [], "measure_t": 0, "code": "", "error": "", "seconds": 10}
reinit = {"t": 0}
walk = {"e": 0.0, "n": 0.0}  # Versatz der simulierten Position (m), per /sim/walk
stake = {"file": ""}
store = {}  # Inhalte der von der Weboberfläche geschriebenen Dateien: "Ordner/Name" -> Text
measure = {"t": 0, "seconds": 5, "id": 0, "p": None, "error": ""}


def sd_write(path, text, append):
    sess, _, name = path.partition("/")
    store[path] = (store.get(path, "") + text) if append else text
    sd["files"] = [f for f in sd["files"] if not (f["session"] == sess and f["name"] == name)]
    sd["files"].append({"session": sess, "name": name, "size": len(store[path].encode())})


def stake_files():
    return sorted(f["name"] for f in sd["files"] if f["session"] == "Absteckung"
                  and f["name"].endswith((".geojson", ".csv")) and "_kontrolle" not in f["name"])


def measure_status():
    if measure["t"] and time.time() - measure["t"] >= measure["seconds"]:
        measure["t"] = 0
        g = status()["gnss"]
        if g.get("utmE") is None:
            measure["error"] = "Keine Position während der Messung, Punkt nicht gespeichert."
        else:
            measure["id"] += 1
            h = g.get("height", {})
            measure["p"] = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "e": g["utmE"], "n": g["utmN"],
                            "hNhn": h.get("nhnGround"), "hEll": g["hEllGround"], "fix": g["fix"],
                            "epochs": measure["seconds"] * 5, "seconds": measure["seconds"], "sdPos": 0.4,
                            "sdH": 0.7, "sats": g["sats"], "pdop": g["pdop"]}
            if measure["p"]["hNhn"] is None:
                del measure["p"]["hNhn"]
            measure["error"] = ""
    st = {"measuring": bool(measure["t"]), "busy": False,
          "phaseS": int(time.time() - measure["t"]) if measure["t"] else 0,
          "observeS": measure["seconds"], "error": measure["error"], "id": measure["id"]}
    if measure["p"]:
        st["p"] = measure["p"]
    return st


def reinit_status():
    if not reinit["t"]:
        return {"running": False, "dropped": False, "done": False, "timeout": False, "seconds": 0}
    t = time.time() - reinit["t"]
    total = SIM_REINIT_S + SIM_FIX_S
    if t < total:
        return {"running": True, "dropped": t >= SIM_REINIT_S, "done": False, "timeout": False, "seconds": int(t)}
    return {"running": False, "dropped": True, "done": True, "timeout": False, "seconds": total}


def survey_phase():
    if not survey["measure_t"]:
        return "idle", 0
    return "observe", time.time() - survey["measure_t"]


def survey_status():
    phase, pt = survey_phase()
    if phase == "observe" and pt >= survey["seconds"]:
        survey["measure_t"] = 0
        scen = sim["scenario"]
        if scen == "none" or not sim["receiver"]:
            survey["error"] = "Keine Position während der Messung, Punkt nicht gespeichert."
        else:
            import random
            n = len(survey["points"]) + 1
            fix = {"fix": 4, "float": 5, "single": 1}[scen]
            spread = {4: 0.008, 5: 0.15, 1: 1.5}[fix]
            survey["points"].append({"nr": n, "code": survey["code"], "time": time.strftime("%Y-%m-%d %H:%M:%S"),
                                     "e": 513201.920 + random.uniform(-20, 20), "n": 5402837.608 + random.uniform(-20, 20),
                                     "hNhn": 243.0 + random.uniform(-1, 1), "hEll": 291.1, "fix": fix, "epochs": survey["seconds"] * 5,
                                     "sdPos": spread * 100 * random.uniform(.3, 1), "sdH": spread * 150,
                                     "seconds": survey["seconds"],
                                     "hdop": 0.55, "pdop": 0.98, "vdop": 0.81})
            survey["error"] = ""
    phase, pt = survey_phase()
    return {"active": survey["active"], "measuring": bool(survey["measure_t"]), "folder": survey["folder"],
            "phase": phase, "phaseS": int(pt), "observeS": survey["seconds"],
            "error": survey["error"], "count": len(survey["points"]), "points": list(reversed(survey["points"]))}


counters = {"rtcm": 0, "sentences": 0, "last": time.time()}
BASE = (48.778400, 9.179700, 245.12, 48.10)  # Beispielpunkt Stuttgart: Breite, Länge, Höhe über Geoid, Undulation


def nmea_checksum(body):
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return f"${body}*{cs:02X}\r\n"


def to_nmea(value, lat):
    deg = int(abs(value))
    minutes = (abs(value) - deg) * 60
    s = f"{deg:02d}{minutes:08.5f}" if lat else f"{deg:03d}{minutes:08.5f}"
    return s, ("N" if value >= 0 else "S") if lat else ("E" if value >= 0 else "W")


def status():
    config["ntripEnabled"] = sim["switch"] == 1  # Schalter bestimmt immer den Modus
    now = time.time()
    dt = now - counters["last"]
    counters["last"] = now
    scen = sim["scenario"]
    receiving = sim["receiver"]
    streaming = config["ntripEnabled"] and sim["wifi"] and scen in ("fix", "float") and receiving
    fix = {"fix": 4, "float": 5, "single": 1, "none": 0}[scen] if receiving else 0
    noise = {4: 0.008, 5: 0.25, 1: 1.5, 0: 0}[fix]
    if receiving:
        counters["sentences"] += int(dt * config["gnssRateHz"] * 6)
    if streaming:
        counters["rtcm"] += int(dt * 1100)

    lat = BASE[0] + (random.gauss(0, noise) + walk["n"]) / 111320
    lon = BASE[1] + (random.gauss(0, noise) + walk["e"]) / (111320 * math.cos(math.radians(BASE[0])))
    alt = BASE[2] + random.gauss(0, noise * 1.6)
    sats = {4: 34, 5: 31, 1: 24, 0: 0}[fix]
    hdop = {4: 0.62, 5: 0.7, 1: 0.9, 0: 99.0}[fix]
    age = round(0.8 + random.random() * 0.6, 1) if streaming else 0
    utc = time.strftime("%H%M%S", time.gmtime()) + f".{int((now % 1) * 100):02d}"
    la, ns = to_nmea(lat, True)
    lo, ew = to_nmea(lon, False)
    gga = nmea_checksum(f"GNGGA,{utc},{la},{ns},{lo},{ew},{fix},{sats},{hdop:.2f},{alt:.3f},M,{BASE[3]:.3f},M,"
                        f"{age if age else ''},{'0001' if age else ''}") if receiving else ""

    g = {"receiving": receiving, "fix": fix, "fixText": FIX_TEXT.get(fix, "?") if receiving else "keine Daten",
         "sats": sats, "hdop": hdop, "pdop": round(hdop * 1.6, 2), "age": age, "utc": utc if receiving else "",
         "rateHz": config["gnssRateHz"] if receiving else 0,
         "sentences": counters["sentences"], "checksumErrors": 0, "gga": gga, "systems": []}
    g.update({"poleOffset": pole_offset(), "poleToApps": config["poleToApps"]})
    if receiving and fix > 0:
        g.update({"lat": round(lat, 9), "lon": round(lon, 9), "alt": round(alt, 3), "hEll": round(alt + BASE[3], 3),
                  "hEllGround": round(alt + BASE[3] - pole_offset(), 3), "altGround": round(alt - pole_offset(), 3),
                  "hAcc": round(noise * 1.3 + 0.002, 4), "vAcc": round(noise * 2.1 + 0.003, 4)})
        # NHN aus SAPOS 1023 nur mit Korrekturen; Korrektur ca. -48.15 m
        grid_ok = sim["sdcard"]
        nhn_ok = streaming or grid_ok
        source = "SAPOS" if streaming else ("GCG2016 SD" if grid_ok else "")
        corr = -(BASE[3] - 0.30)
        h_ell = alt + BASE[3]
        mode = int(config["heightMode"])
        used = 2 if (mode == 1 and not nhn_ok) else mode
        base = {0: h_ell, 1: h_ell + corr, 2: alt}[used]
        out = base - (pole_offset() if config["poleToApps"] else 0)
        names = {0: "Ellipsoidisch (ETRS89)", 1: "NHN (DHHN2016) · " + source, 2: "Geoidhöhe Empfänger (Näherung)"}
        h = {"source": source, "grid": {"loaded": True, "rows": 1052, "cols": 950} if grid_ok else
             {"loaded": False, "error": "keine SD-Karte"}, "mode": mode, "used": used, "fallback": used != mode, "nhnValid": nhn_ok, "out": round(out, 3),
             "label": names[used] + (" · Bodenpunkt" if config["poleToApps"] else " · Antennenpunkt"),
             "warning": "NHN nicht verfügbar (keine Transformationsdaten (1023) empfangen), Apps erhalten die "
                        "Empfängerhöhe" if used != mode else ""}
        if nhn_ok:
            if streaming:
                h["saposN"] = round(-corr, 3)
            if grid_ok:
                h["gridN"] = round(-corr - 0.0005, 3)
            h.update({"nhn": round(h_ell + corr, 3), "nhnGround": round(h_ell + corr - pole_offset(), 3),
                      "correction": round(corr, 3),
                      "projection": {"type": 1, "lon0": 9.0, "k0": "0.999600", "fe": 500000.0, "fn": 0.0}})
        g["height"] = h
        g["utmE"] = round(513201.920 + (lon - BASE[1]) * 73600, 3)
        g["utmN"] = round(5402837.608 + (lat - BASE[0]) * 111200, 3)
        g["systems"] = [{"name": n, "inView": v, "cn0": round(c + random.uniform(-1, 1), 1)}
                        for n, v, c in (("GPS", 11, 43), ("Galileo", 9, 45), ("BeiDou", 12, 41), ("GLONASS", 7, 38))]

    wifi_ok = sim["wifi"] and bool(config["hotspotSsid"])
    ap = not wifi_ok
    ip = config["hotspotIp"] if config["hotspotStaticIp"] else "172.20.10.3"
    if not config["ntripEnabled"]:
        nstate = "aus"
    elif not wifi_ok:
        nstate = "wartet auf WLAN"
    elif not receiving or fix == 0:
        nstate = "wartet auf GNSS-Position"
    elif streaming:
        nstate = "empfaengt"
    else:
        nstate = "verbindet"

    return {
        "gnss": g,
        "wifi": {"connected": wifi_ok, "ssid": config["hotspotSsid"] if wifi_ok else "",
                 "ip": ip if wifi_ok else "", "rssi": -52 if wifi_ok else 0,
                 "status": "verbunden" if wifi_ok else "getrennt",
                 "apActive": ap, "apSsid": config["deviceName"] if ap else "", "apIp": "192.168.4.1" if ap else ""},
        "ntrip": {"enabled": config["ntripEnabled"], "state": nstate, "streaming": streaming,
                  "host": config["ntripHost"], "mount": config["ntripMountpoint"], "bytes": counters["rtcm"],
                  "rtcmTypes": "1005:12 1006:12 1033:12 1074:60 1084:60 1094:60 1124:60 1230:12" if streaming else "",
                  "rtcmMessages": 288 if streaming else 0, "transform": streaming,
                  "reconnects": 0, "error": ""},
        "rtkMode": config["ntripEnabled"],
        "switchState": sim["switch"],
        "apps": {"tcp": sim["tcp"] if wifi_ok else 0, "ble": sim["ble"] if config["bleEnabled"] else 0,
                 "tcpPort": config["tcpPort"], "externalRtcm": 0},
        "sd": {"mounted": sim["sdcard"], "recording": sd["recording"], "session": sd["session"],
               "seconds": int(now - sd["started"]) if sd["recording"] else 0, "freeGB": 63.2, "error": ""},
        "system": {"uptime": int(now - START), "heap": 182000 + random.randint(-2000, 2000), "psram": 8250000,
                   "name": config["deviceName"], "version": "0.6.0-dev"},
        "reinit": reinit_status(),
    }


def public_config():
    c = {k: v for k, v in config.items() if "Password" not in k}
    for k in ("hotspotPassword", "ntripPassword"):
        c[k + "Set"] = bool(config[k])
    return c


SIM_PAGE = """<!doctype html><html lang=de><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<title>Simulator</title><style>body{font:15px system-ui;background:#101815;color:#e9f2ec;max-width:520px;margin:auto;padding:16px}
a,button{color:#a6e873}button{font:inherit;background:#17231e;border:1px solid #42554a;border-radius:8px;padding:9px 12px;margin:3px;color:#e9f2ec;cursor:pointer}
button.on{background:#a6e873;color:#152216}h2{font-size:15px;margin:18px 0 6px}</style>
<h1>Simulator-Steuerung</h1><p>Hier stellst du ein, was der simulierte Rover meldet. Die Weboberfläche: <a href="/" target="_blank">öffnen</a></p>
<div id=c></div><script>
const groups={scenario:[['fix','RTK Fix'],['float','RTK Float'],['single','GNSS Single'],['none','Kein Fix']],wifi:[[true,'WLAN verbunden'],[false,'WLAN weg']],
switch:[[1,'Schalter zu (RTK)'],[0,'Schalter offen (GNSS)']],receiver:[[true,'LG290P sendet'],[false,'LG290P stumm']],sdcard:[[true,'SD-Karte steckt'],[false,'keine SD-Karte']],ble:[[0,'0 BLE'],[1,'1 BLE']],tcp:[[0,'0 TCP'],[1,'1 TCP']]};
async function draw(){const s=await (await fetch('/sim/state')).json();c.innerHTML=Object.entries(groups).map(([k,opts])=>'<h2>'+k+'</h2>'+opts.map(([v,l])=>
`<button class="${s[k]===v?'on':''}" onclick='set("${k}",${JSON.stringify(v)})'>${l}</button>`).join('')).join('')}
async function set(k,v){await fetch('/sim/set?'+k+'='+encodeURIComponent(JSON.stringify(v)),{method:'POST'});draw()}draw()</script>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        if "/api/status" not in self.path:
            super().log_message(fmt, *args)

    def send(self, code, body, ctype):
        data = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def json(self, obj, code=200):
        self.send(code, json.dumps(obj), "application/json")

    def ota_status(self):
        o = ota
        if o["state"] == "checking" and time.time() - o["t"] > 1.5:
            o.update(state="available", latest="0.6.1", published="2026-12-14T09:00:00Z", size=1512448,
                     notes="- Beispiel: Firmware-Update ueber GitHub\n- Beispiel: kleinere Verbesserungen")
        if o["state"] == "downloading":
            o["progress"] = min(100, int((time.time() - o["t"]) * 10))
            if o["progress"] >= 100:
                o["state"] = "done"
        online = sim["switch"] == 1 and sim["wifi"]
        return {"current": "0.6.0-dev", "repo": "LB8196/rtk-rover", "state": o["state"], "latest": o["latest"],
                "published": o["published"], "notes": o["notes"], "size": o["size"], "progress": o["progress"],
                "error": "", "checkedAgo": -1, "online": online, "pendingVerify": False, "rolledBack": False}

    def do_GET(self):
        path = urlparse(self.path).path
        if path == "/":
            with open(INDEX, encoding="utf-8") as f:  # bei jedem Aufruf neu lesen
                self.send(200, f.read(), "text/html; charset=utf-8")
        elif path == "/api/status":
            self.json(status())
        elif path == "/api/config":
            self.json(public_config())
        elif path == "/api/sd":
            self.json(sd_status())
        elif path == "/api/ota":
            self.json(self.ota_status())
        elif path == "/api/stake":
            self.json({"file": stake["file"], "files": stake_files()})
        elif path == "/api/measure":
            self.json(measure_status())
        elif path == "/api/survey":
            self.json(survey_status())
        elif path == "/api/log":
            self.json({"lines": logs})
        elif path == "/api/sd/download":
            name = parse_qs(urlparse(self.path).query).get("path", [""])[0]
            self.send_response(200)
            self.send_header("Content-Disposition", f'attachment; filename="{os.path.basename(name)}"')
            self.send_header("Content-Type", "text/plain")
            self.end_headers()
            self.wfile.write(store[name].encode() if name in store else f"Simulierte Datei {name}\n".encode())
        elif path == "/sim":
            self.send(200, SIM_PAGE, "text/html; charset=utf-8")
        elif path == "/sim/state":
            self.json(sim)
        else:
            self.send(404, "Nicht gefunden", "text/plain")

    def do_POST(self):
        url = urlparse(self.path)
        length = int(self.headers.get("Content-Length") or 0)
        body = self.rfile.read(length).decode("utf-8") if length else ""
        if url.path == "/api/config":
            try:
                data = json.loads(body)
            except ValueError:
                return self.json({"ok": False, "error": "Ungueltiges JSON"}, 400)
            for k, v in data.items():
                if k not in config:
                    continue
                if "Password" in k and v == "":
                    continue  # leeres Passwort = unverändert
                config[k] = v
            print("[Sim] Gespeichert:", {k: ("***" if "Password" in k else v) for k, v in data.items()})
            live = {"poleHeightM", "antennaOffsetM", "poleToApps", "heightMode", "ledBrightness"}
            self.json({"ok": True, "restart": not set(data) <= live})
        elif url.path in ("/api/sd/start", "/api/sd/options"):
            try:
                data = json.loads(body or "{}")
            except ValueError:
                data = {}
            for k in ("logTrack", "logNmea", "logTrackIntervalMs", "logAutoStart"):
                if k in data:
                    config[k] = data[k]
            if url.path == "/api/sd/options":
                return self.json({"ok": True})
            if not sim["sdcard"]:
                return self.json({"ok": False, "error": "Keine SD-Karte"}, 409)
            if not (config["logTrack"] or config["logNmea"]):
                return self.json({"ok": False, "error": "Bitte Track oder NMEA auswaehlen"}, 400)
            sd.update({"recording": True, "session": time.strftime("%Y-%m-%d_%H%M%S", time.gmtime()),
                       "started": time.time(), "rows": 0})
            log(f"[SD] Aufzeichnung gestartet: {sd['session']}")
            self.json({"ok": True})
        elif url.path == "/api/sd/stop":
            if sd["recording"]:
                st = sd_status()
                sd["files"] += [f for f in st["files"] if f["session"] == sd["session"]]
                sd["recording"] = False
                log(f"[SD] Aufzeichnung beendet: {sd['session']}, {sd['rows']} Positionen")
            self.json({"ok": True})
        elif url.path == "/api/sd/deletefile":
            rel = parse_qs(url.query).get("path", [""])[0]
            sess, _, name = rel.rpartition("/")
            if not sess and name == "system.log":
                return self.json({"ok": False, "error": "Das aktuelle Systemprotokoll kann nicht gelöscht werden."}, 409)
            if survey["active"] and sess == survey["folder"]:
                return self.json({"ok": False, "error": "Datei gehört zur laufenden Erhebung."}, 409)
            before = len(sd["files"])
            sd["files"] = [f for f in sd["files"] if not (f["session"] == sess and f["name"] == name)]
            store.pop(rel, None)
            if sess == "Absteckung" and stake["file"] == name:
                stake["file"] = ""
            self.json({"ok": len(sd["files"]) < before} if len(sd["files"]) < before else {"ok": False, "error": "Datei nicht gefunden."})
        elif url.path == "/api/sd/delete":
            sess = parse_qs(url.query).get("session", [""])[0]
            sd["files"] = [f for f in sd["files"] if f["session"] != sess]
            for k in [k for k in store if k.startswith(sess + "/")]:
                del store[k]
            if sess == "Absteckung":
                stake["file"] = ""
            log(f"[SD] Aufzeichnung geloescht: {sess}")
            self.json({"ok": True})
        elif url.path == "/api/survey/start":
            if survey["active"]:
                return self.json({"ok": False, "error": "Es läuft bereits eine Erhebung."})
            if not sim["sdcard"]:
                return self.json({"ok": False, "error": "Keine SD-Karte."})
            survey.update(active=True, folder="Erhebung_" + time.strftime("%Y-%m-%d_%H%M%S"), points=[], error="")
            sd["files"].append({"session": survey["folder"], "name": "punkte.csv", "size": 180})
            self.json({"ok": True})
        elif url.path == "/api/survey/stop":
            survey_status()
            if survey["measure_t"]:
                return self.json({"ok": False, "error": "Bitte warten, Punkt wird gerade gemessen."})
            survey["active"] = False
            self.json({"ok": True})
        elif url.path == "/api/survey/point":
            if not survey["active"]:
                return self.json({"ok": False, "error": "Erst eine Erhebung starten."})
            data = json.loads(body or "{}")
            survey.update(measure_t=time.time(), code=(data.get("code") or "")[:40], error="",
                          seconds=max(1, min(600, int(data.get("seconds") or 10))))
            self.json({"ok": True})
        elif url.path == "/sim/walk":
            q = parse_qs(url.query)
            walk["e"] = float(q.get("e", ["0"])[0])
            walk["n"] = float(q.get("n", ["0"])[0])
            self.json({"ok": True})
        elif url.path == "/api/stake/import":
            name = re.sub(r"[^A-Za-z0-9_-]", "_", parse_qs(url.query).get("name", ["Absteckung"])[0])[:40]
            if '"features"' not in body:
                return self.json({"ok": False, "error": "Keine gültige GeoJSON-Datei."})
            sd_write(f"Absteckung/{name}.geojson", body, False)
            stake["file"] = name + ".geojson"
            self.json({"ok": True, "file": stake["file"]})
        elif url.path == "/api/stake/load":
            name = parse_qs(url.query).get("name", [""])[0]
            if name not in stake_files():
                return self.json({"ok": False, "error": "Datei nicht gefunden."})
            stake["file"] = name
            self.json({"ok": True, "file": name})
        elif url.path == "/api/measure":
            data = json.loads(body or "{}")
            if measure["t"] or survey["measure_t"]:
                return self.json({"ok": False, "error": "Es läuft bereits eine Messung."})
            measure.update(t=time.time(), seconds=max(1, min(600, int(data.get("seconds") or 5))), error="")
            self.json({"ok": True, "id": measure["id"] + 1})
        elif url.path == "/api/measure/cancel":
            if measure["t"]:
                measure.update(t=0, error="Messung abgebrochen.")
            self.json({"ok": True})
        elif url.path == "/api/sd/put":
            q = parse_qs(url.query)
            path = q.get("path", [""])[0]
            mode = q.get("mode", ["append"])[0]
            header = q.get("header", [""])[0]
            if not re.fullmatch(r"(Absteckung|Messen)/[A-Za-z0-9_\-][A-Za-z0-9_.\-]{0,79}\.(csv|geojson|txt)", path):
                return self.json({"ok": False, "error": "Ungültiger Pfad."}, 409)
            if mode != "replace" and header:
                base, ext = path.rsplit(".", 1)
                i = 2
                while path in store and store[path].split("\n", 1)[0] != header and i < 10:
                    path = f"{base}_{i}.{ext}"
                    i += 1
                if path not in store:
                    body = header + "\n" + body
            sd_write(path, body, mode != "replace")
            self.json({"ok": True, "path": path})
        elif url.path == "/api/gnss/reinit":
            reinit["t"] = time.time()
            self.json({"ok": True})
        elif url.path == "/api/survey/cancel":
            survey.update(measure_t=0, error="Messung abgebrochen.")
            self.json({"ok": True})
        elif url.path == "/api/ota/check":
            ota.update(state="checking", t=time.time())
            self.json({"ok": True})
        elif url.path == "/api/ota/install":
            ota.update(state="downloading", t=time.time(), progress=0)
            self.json({"ok": True})
        elif url.path == "/api/restart":
            print("[Sim] Neustart angefordert")
            self.json({"ok": True})
        elif url.path == "/sim/set":
            for k, v in parse_qs(url.query).items():
                if k in sim:
                    sim[k] = json.loads(v[0])
            self.json(sim)
        else:
            self.send(404, "Nicht gefunden", "text/plain")


if __name__ == "__main__":
    print(f"Weboberflaeche:   http://localhost:{PORT}")
    print(f"Simulator-Steuerung: http://localhost:{PORT}/sim")
    print("Beenden mit Strg+C")
    ThreadingHTTPServer(("127.0.0.1", PORT), Handler).serve_forever()
