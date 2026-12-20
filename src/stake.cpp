#include "stake.h"

#include "sd_logger.h"
#include "syslog.h"

namespace Stake {
namespace {
String gFile;
std::vector<Target> gPoints;

String cleanName(String s) {
  String out;
  for (char c : s) {
    if (isalnum((unsigned char)c) || c == '-' || c == '_') out += c;
    else if (c == ' ' || c == '.') out += '_';
  }
  if (out.endsWith("_csv")) out.remove(out.length() - 4);
  return out.substring(0, 40);
}

bool parse(const String &csv, std::vector<Target> &out, String &err) {
  out.clear();
  int start = 0, lineNo = 0;
  while (start < (int)csv.length()) {
    int end = csv.indexOf('\n', start);
    if (end < 0) end = csv.length();
    String line = csv.substring(start, end);
    start = end + 1;
    lineNo++;
    line.trim();
    if (line.isEmpty()) continue;
    String f[5];
    int k = 0, from = 0;
    while (k < 5) {
      int c = line.indexOf(',', from);
      f[k++] = c < 0 ? line.substring(from) : line.substring(from, c);
      if (c < 0) break;
      from = c + 1;
    }
    char *endE, *endN;
    double e = strtod(f[2].c_str(), &endE), n = strtod(f[3].c_str(), &endN);
    if (f[2].isEmpty() || f[3].isEmpty() || *endE || *endN) {
      if (lineNo == 1) continue;  // Kopfzeile
      err = "Zeile " + String(lineNo) + " ist ungültig.";
      return false;
    }
    if (out.size() >= MAX_POINTS) {
      err = "Zu viele Punkte (höchstens " + String(MAX_POINTS) + ").";
      return false;
    }
    Target t;
    t.nr = f[0];
    t.code = f[1];
    t.e = e;
    t.n = n;
    f[4].trim();
    if (!f[4].isEmpty()) t.h = atof(f[4].c_str());
    out.push_back(t);
  }
  if (out.empty()) {
    err = "Keine Punkte in der Datei gefunden.";
    return false;
  }
  return true;
}
}  // namespace

bool importCsv(const String &name, const String &csv, String &err) {
  String n = cleanName(name);
  if (n.isEmpty()) n = "Absteckung_" + SdLogger::fileTimeTag();
  std::vector<Target> pts;
  if (!parse(csv, pts, err)) return false;
  if (!SdLogger::mounted()) {
    err = "Keine SD-Karte.";
    return false;
  }
  String path = String(FOLDER) + "/" + n + ".csv";
  SdLogger::makeDir(FOLDER);
  SdLogger::removeFile(path);
  String text = "punkt,code,ostwert_utm32,nordwert_utm32,hoehe_nhn\n";
  for (const Target &t : pts) {
    char row[160];
    char h[16] = "";
    if (!isnan(t.h)) snprintf(h, sizeof(h), "%.3f", t.h);
    snprintf(row, sizeof(row), "%s,%s,%.3f,%.3f,%s\n", t.nr.c_str(), t.code.c_str(), t.e, t.n, h);
    text += row;
  }
  if (!SdLogger::appendText(path, text)) {
    err = "Datei konnte nicht auf die SD-Karte geschrieben werden.";
    return false;
  }
  gPoints = std::move(pts);
  gFile = n;
  LOGF("[Abstecken] %s importiert, %u Punkte", n.c_str(), (unsigned)gPoints.size());
  return true;
}

bool load(const String &name, String &err) {
  String path = String(FOLDER) + "/" + cleanName(name) + ".csv";
  int64_t size = SdLogger::openForRead(path);
  if (size < 0) {
    err = "Datei nicht gefunden.";
    return false;
  }
  if (size > 400000) {
    SdLogger::closeRead();
    err = "Datei zu groß.";
    return false;
  }
  String csv;
  csv.reserve(size + 1);
  uint8_t buf[512];
  int n;
  while ((n = SdLogger::readChunk(buf, sizeof(buf))) > 0) csv.concat((const char *)buf, n);
  SdLogger::closeRead();
  std::vector<Target> pts;
  if (!parse(csv, pts, err)) return false;
  gPoints = std::move(pts);
  gFile = cleanName(name);
  LOGF("[Abstecken] %s geladen, %u Punkte", gFile.c_str(), (unsigned)gPoints.size());
  return true;
}

void listFiles(std::vector<String> &out) {
  out.clear();
  SdLogger::listFiles(
      [](const char *session, const char *name, uint64_t, void *ctx) {
        String n(name);
        if (strcmp(session, FOLDER) != 0 || !n.endsWith(".csv") || n.endsWith("_kontrolle.csv")) return;
        static_cast<std::vector<String> *>(ctx)->push_back(n.substring(0, n.length() - 4));
      },
      &out);
}

const String &file() { return gFile; }
void unload() {
  gFile = "";
  gPoints.clear();
}
const std::vector<Target> &points() { return gPoints; }
const Target *find(const String &nr) {
  for (const Target &t : gPoints)
    if (t.nr == nr) return &t;
  return nullptr;
}

}  // namespace Stake
