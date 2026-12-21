#include "sd_logger.h"

#include <SPI.h>
#include <SdFat.h>

#include <vector>

#include "config.h"
#include "gnss.h"
#include "height_out.h"
#include "syslog.h"

namespace {
SdFs sd;
int gCs = -1;
bool gMounted = false;
uint32_t gLastMountTry = 0;
constexpr uint32_t MOUNT_RETRY_MS = 3000;
constexpr uint32_t FLUSH_INTERVAL_MS = 2000;
constexpr uint32_t ROTATE_MS = 3600UL * 1000UL;        // neue Dateien jede Stunde
constexpr uint64_t SYSLOG_MAX_BYTES = 10ULL << 20;     // system.log ab 10 MB umbenennen
constexpr const char *ROOT = "/RTK";

SdLogger::Status gStatus;
bool gFault = false;  // Aufzeichnung durch Kartenfehler abgebrochen oder Schreibfehler
uint32_t gLastFlush = 0;

// ---------- gepufferte Datei ----------
struct BufferedFile {
  FsFile file;
  String buf;
  size_t limit = 8192;

  bool isOpen() { return file.isOpen(); }
  bool open(const String &path) {
    buf = "";
    buf.reserve(limit + 256);
    return file.open(path.c_str(), O_WRONLY | O_CREAT | O_APPEND);
  }
  void write(const char *data, size_t len) {
    if (!file.isOpen()) return;
    buf.concat(data, len);
    if (buf.length() >= limit) flushBuf();
  }
  // Puffer schreiben, ohne die Karte zu synchronisieren
  bool flushBuf() {
    if (!file.isOpen() || buf.isEmpty()) return true;
    size_t n = file.write(reinterpret_cast<const uint8_t *>(buf.c_str()), buf.length());
    bool ok = n == buf.length();
    gStatus.bytesWritten += n;
    buf = "";
    return ok;
  }
  bool sync() {
    bool ok = flushBuf();
    if (file.isOpen()) ok &= file.sync();
    return ok;
  }
  void close() {
    sync();
    file.close();
  }
};

BufferedFile gSyslog;
BufferedFile gTrack;
BufferedFile gNmea;

String gSessionDir;
uint32_t gRecStart = 0;
uint32_t gPartStart = 0;
uint32_t gLastTrackRow = 0;

FsFile gReadFile;

// ---------- Hilfsfunktionen ----------
String timestamp(uint32_t ms) {
  uint64_t utc = Gnss::utcMsAt(ms);
  if (utc) return Gnss::formatLocal(utc, false, true);
  char buf[24];
  snprintf(buf, sizeof(buf), "+%lu.%03lus", (unsigned long)(ms / 1000), (unsigned long)(ms % 1000));
  return String(buf);
}

String timeTag() {  // für Dateinamen
  uint64_t utc = Gnss::utcMsAt(millis());
  if (utc) return Gnss::formatLocal(utc, true);
  char buf[24];
  snprintf(buf, sizeof(buf), "ohneZeit_%lu", (unsigned long)(millis() / 1000));
  return String(buf);
}

void unmount(const char *why) {
  gSyslog.file.close();
  gTrack.file.close();
  gNmea.file.close();
  gReadFile.close();
  if (gStatus.recording) {
    gStatus.error = "Aufzeichnung abgebrochen";
    gFault = true;
  }
  gStatus.recording = false;
  gMounted = false;
  gStatus.mounted = false;
  sd.end();
  LOGF("[SD] Karte nicht mehr verfuegbar (%s)", why);
}

bool openSyslog() {
  String path = String(ROOT) + "/system.log";
  FsFile probe;
  if (probe.open(path.c_str(), O_RDONLY)) {
    uint64_t size = probe.fileSize();
    probe.close();
    if (size > SYSLOG_MAX_BYTES) {  // alte Datei umbenennen
      String old = String(ROOT) + "/system_" + timeTag() + ".log";
      sd.rename(path.c_str(), old.c_str());
    }
  }
  return gSyslog.open(path);
}

uint32_t gMountCount = 0;

// replaceText() schreibt erst <datei>.tmp, löscht dann das Original und benennt um. Fällt
// genau dazwischen der Strom aus, fehlt das Original. Beim Einlegen/Start reparieren:
// Original fehlt -> .tmp wird zum Original; Original da -> .tmp ist Rest und wird gelöscht.
void recoverTmpFiles() {
  FsFile root, dir, file;
  if (!root.open(ROOT, O_RDONLY)) return;
  char dirName[64], fileName[80];
  int fixed = 0, removed = 0;
  while (dir.openNext(&root, O_RDONLY)) {
    if (dir.isDir()) {
      dir.getName(dirName, sizeof(dirName));
      std::vector<String> tmps;
      while (file.openNext(&dir, O_RDONLY)) {
        file.getName(fileName, sizeof(fileName));
        size_t n = strlen(fileName);
        if (!file.isDir() && n > 4 && strcmp(fileName + n - 4, ".tmp") == 0) tmps.push_back(fileName);
        file.close();
      }
      for (const String &t : tmps) {
        String tmp = String(ROOT) + "/" + dirName + "/" + t, orig = tmp.substring(0, tmp.length() - 4);
        if (sd.exists(orig.c_str())) {
          if (sd.remove(tmp.c_str())) removed++;
        } else if (sd.rename(tmp.c_str(), orig.c_str())) {
          fixed++;
        }
      }
    }
    dir.close();
  }
  root.close();
  if (fixed || removed)
    LOGF("[SD] Nach Stromausfall repariert: %d Datei(en) wiederhergestellt, %d Rest(e) entfernt", fixed, removed);
}

void tryMount() {
  gLastMountTry = millis();
  if (!sd.begin(SdSpiConfig(gCs, DEDICATED_SPI, SD_SCK_MHZ(20), &SPI))) return;

  gMounted = true;
  gMountCount++;
  gStatus = SdLogger::Status{.options = gStatus.options};
  gStatus.mounted = true;
  gStatus.fsType = sd.fatType() == FAT_TYPE_EXFAT ? "exFAT" : sd.fatType() == 32 ? "FAT32" : "FAT16";
  uint64_t clusterBytes = (uint64_t)sd.bytesPerCluster();
  gStatus.cardBytes = (uint64_t)sd.clusterCount() * clusterBytes;
  int32_t freeClusters = sd.freeClusterCount();  // kann bei großen Karten etwas dauern
  gStatus.freeBytes = freeClusters > 0 ? (uint64_t)freeClusters * clusterBytes : 0;

  if (!sd.exists(ROOT)) sd.mkdir(ROOT);
  if (!openSyslog()) {
    gStatus.error = "system.log nicht schreibbar";
  }
  gSyslog.write("\n", 1);
  LOGF("[SD] Karte erkannt: %s, %.1f GB, %.1f GB frei", gStatus.fsType.c_str(), gStatus.cardBytes / 1e9,
       gStatus.freeBytes / 1e9);
  recoverTmpFiles();
}

void writeSyslog() {
  SysLog::Entry e;
  while (SysLog::popPending(e)) {
    if (!gSyslog.isOpen()) continue;  // ohne Karte nur Ringpuffer
    String line = timestamp(e.ms) + "  " + e.text + "\n";
    gSyslog.write(line.c_str(), line.length());
  }
}

bool openParts() {
  String tag = timeTag();
  String hhmmss = tag.substring(tag.length() - 6);
  bool ok = true;
  if (gStatus.options.track) {
    String path = gSessionDir + "/track_" + hhmmss + ".csv";
    gTrack.close();
    ok &= gTrack.open(path);
    const char *header =
        "utc,local,lat,lon,utm_e,utm_n,h_ell,h_msl,h_nhn,h_ell_ground,h_msl_ground,h_nhn_ground,pole_offset,height_to_apps,"
        "height_system,nhn_source,mode,fix,fix_text,sats,hdop,std_lat,std_lon,std_alt,diff_age\n";
    gTrack.write(header, strlen(header));
  }
  if (gStatus.options.nmea) {
    String path = gSessionDir + "/nmea_" + hhmmss + ".nmea";
    gNmea.close();
    ok &= gNmea.open(path);
  }
  gPartStart = millis();
  return ok;
}
}  // namespace

namespace SdLogger {

void begin(int cs, int sck, int miso, int mosi) {
  gCs = cs;
  SPI.begin(sck, miso, mosi, cs);
  tryMount();
  if (!gMounted) LOGF("[SD] Keine Karte erkannt, pruefe alle %lu s erneut", (unsigned long)(MOUNT_RETRY_MS / 1000));
}

void loop() {
  if (!gMounted) {
    if (millis() - gLastMountTry > MOUNT_RETRY_MS) tryMount();
    writeSyslog();  // Warteschlange leeren (Meldungen bleiben im Ringpuffer der Weboberfläche)
    return;
  }

  writeSyslog();

  if (gStatus.recording) {
    gStatus.recordingSeconds = (millis() - gRecStart) / 1000;
    if (millis() - gPartStart > ROTATE_MS) {
      LOGF("[SD] Neue Stundendatei");
      openParts();
    }
  }

  if (millis() - gLastFlush > FLUSH_INTERVAL_MS) {
    gLastFlush = millis();
    bool ok = gSyslog.sync();
    if (gTrack.isOpen()) ok &= gTrack.sync();
    if (gNmea.isOpen()) ok &= gNmea.sync();
    if (!ok) {
      // Schreibfehler: prüfen, ob die Karte noch da ist
      if (!sd.card() || sd.card()->sectorCount() == 0) unmount("Schreibfehler, Karte entfernt?");
      else {
        gStatus.error = "Schreibfehler";
        if (gStatus.recording) gFault = true;
      }
    }
  }
}

void onSentence(const char *data, size_t len) {
  if (gStatus.recording && gStatus.options.nmea) gNmea.write(data, len);
}

void onEpoch() {
  if (!gStatus.recording || !gStatus.options.track) return;
  const GgaData &g = Gnss::gga();
  if (!g.valid || g.fixQuality == 0) return;  // ohne Position keine Zeile
  if (gStatus.options.trackIntervalMs && millis() - gLastTrackRow < gStatus.options.trackIntervalMs) return;
  gLastTrackRow = millis();

  const GstData &s = Gnss::gst();
  bool gst = s.valid && millis() - s.receivedAt < 5000;
  uint64_t utc = Gnss::utcMsAt(g.receivedAt);
  char row[384];
  const HeightOut::State &h = HeightOut::state();
  double off = poleOffsetM();
  double hEll = (double)g.altitude + g.geoidSep;
  char nhn[16] = "", nhnG[16] = "";
  if (h.nhnValid) {
    snprintf(nhn, sizeof(nhn), "%.3f", h.hNhn);
    snprintf(nhnG, sizeof(nhnG), "%.3f", h.hNhn - off);
  }
  int n = snprintf(row, sizeof(row), "%s,%s,%.9f,%.9f,%.3f,%.3f,%.3f,%.3f,%s,%.3f,%.3f,%s,%.3f,%.3f,%s,%s,%s,%u,%s,%u,%.2f,",
                   utc ? Gnss::formatUtc(utc).c_str() : "", utc ? Gnss::formatLocal(utc).c_str() : "", g.latitude, g.longitude, h.utmE, h.utmN, hEll,
                   (double)g.altitude, nhn, hEll - off, (double)g.altitude - off, nhnG, off, h.hOut, h.code.c_str(),
                   h.sourceCode.c_str(), h.rtkMode ? "rtk" : "gnss",
                   g.fixQuality, Gnss::fixQualityText(g.fixQuality), g.satellites, g.hdop);
  if (gst) n += snprintf(row + n, sizeof(row) - n, "%.4f,%.4f,%.4f,", s.stdLat, s.stdLon, s.stdAlt);
  else n += snprintf(row + n, sizeof(row) - n, ",,,");
  n += snprintf(row + n, sizeof(row) - n, "%.1f\n", g.diffAge);
  gTrack.write(row, n);
  gStatus.trackRows++;
}

bool startRecording(const Options &opt) {
  gFault = false;
  if (!gMounted) {
    gStatus.error = "Keine SD-Karte";
    return false;
  }
  if (gStatus.recording) stopRecording();
  gStatus.options = opt;
  gSessionDir = String(ROOT) + "/" + timeTag();
  if (!sd.mkdir(gSessionDir.c_str())) {
    gStatus.error = "Ordner konnte nicht angelegt werden";
    return false;
  }
  gStatus.session = gSessionDir.substring(strlen(ROOT) + 1);
  gStatus.trackRows = 0;
  gStatus.error = "";
  gRecStart = millis();
  if (!openParts()) {
    gStatus.error = "Datei konnte nicht angelegt werden";
    return false;
  }
  gStatus.recording = true;
  LOGF("[SD] Aufzeichnung gestartet: %s (Track %s, NMEA %s)", gStatus.session.c_str(), opt.track ? "an" : "aus",
       opt.nmea ? "an" : "aus");
  return true;
}

void stopRecording() {
  gFault = false;
  if (!gStatus.recording) return;
  gTrack.close();
  gNmea.close();
  gStatus.recording = false;
  LOGF("[SD] Aufzeichnung beendet: %s, %lu Positionen, %lu s", gStatus.session.c_str(),
       (unsigned long)gStatus.trackRows, (unsigned long)gStatus.recordingSeconds);
}

bool recording() { return gStatus.recording; }

String fileTimeTag() { return timeTag(); }

static bool safeRelPath(const String &p);

String firstLine(const String &relPath) {
  if (!gMounted || !safeRelPath(relPath)) return "";
  FsFile f;
  String path = String(ROOT) + "/" + relPath;
  if (!f.open(path.c_str(), O_RDONLY)) return "";
  String line;
  int c;
  while (line.length() < 1024 && (c = f.read()) >= 0 && c != '\n') {
    if (c != '\r') line += (char)c;
  }
  f.close();
  return line;
}

bool exists(const String &relPath) {
  if (!gMounted || !safeRelPath(relPath)) return false;
  return sd.exists((String(ROOT) + "/" + relPath).c_str());
}

bool removeFile(const String &relPath) {
  if (!gMounted || !safeRelPath(relPath)) return false;
  String path = String(ROOT) + "/" + relPath;
  return sd.exists(path.c_str()) && sd.remove(path.c_str());
}

bool makeDir(const String &relDir) {
  if (!gMounted) return false;
  String path = String(ROOT) + "/" + relDir;
  return sd.exists(path.c_str()) || sd.mkdir(path.c_str());
}

bool appendBytes(const String &relPath, const uint8_t *data, size_t len) {
  if (!gMounted) return false;
  String path = String(ROOT) + "/" + relPath;
  FsFile f;
  if (!f.open(path.c_str(), O_WRONLY | O_CREAT | O_APPEND)) return false;
  size_t n = f.write(data, len);
  bool ok = n == len && f.sync();
  f.close();
  gStatus.bytesWritten += n;
  return ok;
}

bool readText(const String &relPath, String &out, size_t maxBytes) {
  out = "";
  if (!gMounted || !safeRelPath(relPath)) return false;
  String path = String(ROOT) + "/" + relPath;
  FsFile f;
  if (!f.open(path.c_str(), O_RDONLY)) return false;
  uint64_t size = f.fileSize();
  if (size > maxBytes || !out.reserve((size_t)size + 1)) {
    f.close();
    return false;
  }
  char buf[512];
  int n;
  while ((n = f.read(buf, sizeof(buf))) > 0) out.concat(buf, n);
  f.close();
  return out.length() == size;
}

bool replaceText(const String &relPath, const String &text) {
  if (!gMounted || !safeRelPath(relPath)) return false;
  String path = String(ROOT) + "/" + relPath, tmp = path + ".tmp";
  sd.remove(tmp.c_str());
  FsFile f;
  if (!f.open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC)) return false;
  size_t n = f.write(reinterpret_cast<const uint8_t *>(text.c_str()), text.length());
  bool ok = n == text.length() && f.sync();
  f.close();
  if (!ok) {
    sd.remove(tmp.c_str());
    return false;
  }
  gStatus.bytesWritten += n;
  if (sd.exists(path.c_str()) && !sd.remove(path.c_str())) return false;
  return sd.rename(tmp.c_str(), path.c_str());
}

bool appendText(const String &relPath, const String &text) {
  if (!gMounted) return false;
  String path = String(ROOT) + "/" + relPath;
  FsFile f;
  if (!f.open(path.c_str(), O_WRONLY | O_CREAT | O_APPEND)) return false;
  size_t n = f.write(reinterpret_cast<const uint8_t *>(text.c_str()), text.length());
  bool ok = n == text.length() && f.sync();
  f.close();
  gStatus.bytesWritten += n;
  return ok;
}
bool fault() { return gFault; }
bool mounted() { return gMounted; }

Status status() {
  Status s = gStatus;
  if (s.mounted) {
    s.freeBytes = gStatus.freeBytes > gStatus.bytesWritten ? gStatus.freeBytes - gStatus.bytesWritten : 0;
  }
  return s;
}

void listFiles(void (*fn)(const char *session, const char *name, uint64_t size, void *ctx), void *ctx) {
  if (!gMounted) return;
  FsFile root, dir, file;
  if (!root.open(ROOT, O_RDONLY)) return;
  char dirName[64], fileName[64];
  while (dir.openNext(&root, O_RDONLY)) {
    dir.getName(dirName, sizeof(dirName));
    if (dir.isDir()) {
      while (file.openNext(&dir, O_RDONLY)) {
        file.getName(fileName, sizeof(fileName));
        if (!file.isDir()) fn(dirName, fileName, file.fileSize(), ctx);
        file.close();
      }
    } else {
      fn("", dirName, dir.fileSize(), ctx);  // Dateien direkt in RTK/ (system.log)
    }
    dir.close();
  }
  root.close();
}

static bool safeRelPath(const String &p) {
  return !p.isEmpty() && p.indexOf("..") < 0 && !p.startsWith("/") && p.indexOf('\\') < 0;
}

bool deleteFile(const String &relPath, String &err) {
  if (!gMounted) {
    err = "Keine SD-Karte.";
    return false;
  }
  if (!safeRelPath(relPath) || relPath.endsWith("/")) {
    err = "Ungültiger Pfad.";
    return false;
  }
  int slash = relPath.lastIndexOf('/');
  String session = slash < 0 ? "" : relPath.substring(0, slash);
  if (session.indexOf('/') >= 0) {
    err = "Ungültiger Pfad.";
    return false;
  }
  if (session.isEmpty() && relPath == "system.log") {
    err = "Das aktuelle Systemprotokoll kann nicht gelöscht werden.";
    return false;
  }
  if (gStatus.recording && session == gStatus.session) {
    err = "Datei gehört zur laufenden Aufzeichnung.";
    return false;
  }
  String path = String(ROOT) + "/" + relPath;
  gReadFile.close();
  if (!sd.exists(path.c_str()) || !sd.remove(path.c_str())) {
    err = "Datei konnte nicht gelöscht werden.";
    return false;
  }
  LOGF("[SD] Datei geloescht: %s", relPath.c_str());
  if (!session.isEmpty()) {  // leeren Ordner mit entfernen
    String dirPath = String(ROOT) + "/" + session;
    FsFile dir, f;
    bool empty = true;
    if (dir.open(dirPath.c_str(), O_RDONLY)) {
      if (f.openNext(&dir, O_RDONLY)) {
        empty = false;
        f.close();
      }
      dir.close();
      if (empty) sd.rmdir(dirPath.c_str());
    }
  }
  return true;
}

int64_t openForRead(const String &relPath) {
  if (!gMounted || !safeRelPath(relPath)) return -1;
  gReadFile.close();
  // Laufende Dateien vorher auf die Karte schreiben, damit der Download aktuell ist
  gSyslog.sync();
  gTrack.sync();
  gNmea.sync();
  String path = String(ROOT) + "/" + relPath;
  if (!gReadFile.open(path.c_str(), O_RDONLY) || gReadFile.isDir()) return -1;
  return (int64_t)gReadFile.fileSize();
}

int readChunk(uint8_t *buf, size_t len) { return gReadFile.isOpen() ? gReadFile.read(buf, len) : 0; }

void closeRead() { gReadFile.close(); }

bool readAt(const char *path, uint64_t offset, void *buf, size_t len) {
  if (!gMounted) return false;
  FsFile f;
  if (!f.open(path, O_RDONLY)) return false;
  bool ok = f.seekSet(offset) && f.read(buf, len) == (int)len;
  f.close();
  return ok;
}

int64_t fileSize(const char *path) {
  if (!gMounted) return -1;
  FsFile f;
  if (!f.open(path, O_RDONLY) || f.isDir()) return -1;
  int64_t s = (int64_t)f.fileSize();
  f.close();
  return s;
}

uint32_t mountCount() { return gMountCount; }

bool deleteSession(const String &session) {
  if (!gMounted || !safeRelPath(session) || session.indexOf('/') >= 0) return false;
  if (gStatus.recording && session == gStatus.session) return false;
  String path = String(ROOT) + "/" + session;
  FsFile dir;
  if (!dir.open(path.c_str(), O_RDONLY) || !dir.isDir()) return false;
  // Aufzeichnungsordner enthalten nur Dateien: einzeln löschen, dann den Ordner
  bool ok = true;
  FsFile f;
  char name[64];
  while (f.openNext(&dir, O_RDONLY)) {
    f.getName(name, sizeof(name));
    bool isDir = f.isDir();
    f.close();
    if (isDir) continue;
    ok &= sd.remove((path + "/" + name).c_str());
  }
  dir.close();
  ok = ok && sd.rmdir(path.c_str());
  if (ok) LOGF("[SD] Aufzeichnung geloescht: %s", session.c_str());
  return ok;
}

}  // namespace SdLogger
