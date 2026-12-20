#include "stake.h"

#include "sd_logger.h"
#include "syslog.h"

namespace Stake {
namespace {
String gFile;

String cleanName(String s) {
  String out;
  for (char c : s) {
    if (isalnum((unsigned char)c) || c == '-' || c == '_') out += c;
    else if (c == ' ' || c == '.') out += '_';
  }
  return out.substring(0, 40);
}

bool isStakeFile(const String &n) {
  return (n.endsWith(".geojson") || n.endsWith(".csv")) && n.indexOf("_kontrolle") < 0;
}
}  // namespace

bool importGeoJson(const String &name, const String &text, String &err) {
  String n = cleanName(name);
  if (n.isEmpty()) n = "Absteckung_" + SdLogger::fileTimeTag();
  if (text.length() < 20 || text.indexOf("\"features\"") < 0) {
    err = "Keine gültige GeoJSON-Datei.";
    return false;
  }
  if (text.length() > MAX_BYTES) {
    err = "Datei zu groß (höchstens 2 MB).";
    return false;
  }
  if (!SdLogger::mounted()) {
    err = "Keine SD-Karte.";
    return false;
  }
  String path = String(FOLDER) + "/" + n + ".geojson";
  SdLogger::makeDir(FOLDER);
  SdLogger::removeFile(path);
  if (!SdLogger::appendText(path, text)) {
    err = "Datei konnte nicht auf die SD-Karte geschrieben werden.";
    return false;
  }
  gFile = n + ".geojson";
  LOGF("[Abstecken] %s importiert (%u Bytes)", gFile.c_str(), (unsigned)text.length());
  return true;
}

bool select(const String &file, String &err) {
  if (!isStakeFile(file) || file.indexOf('/') >= 0 || file.indexOf("..") >= 0) {
    err = "Ungültiger Dateiname.";
    return false;
  }
  if (!SdLogger::exists(String(FOLDER) + "/" + file)) {
    err = "Datei nicht gefunden.";
    return false;
  }
  gFile = file;
  LOGF("[Abstecken] %s geladen", gFile.c_str());
  return true;
}

void listFiles(std::vector<String> &out) {
  out.clear();
  SdLogger::listFiles(
      [](const char *session, const char *name, uint64_t, void *ctx) {
        String n(name);
        if (strcmp(session, FOLDER) != 0 || !isStakeFile(n)) return;
        static_cast<std::vector<String> *>(ctx)->push_back(n);
      },
      &out);
}

const String &file() { return gFile; }
void unload() { gFile = ""; }

}  // namespace Stake
