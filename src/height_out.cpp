#include "height_out.h"

#include "config.h"
#include "geo.h"
#include "gnss.h"
#include "ntrip_client.h"
#include "syslog.h"

namespace {
HeightOut::State gState;
int8_t gLastUsed = -1;
bool gLastFallback = false;
String gLastSource;
}  // namespace

namespace HeightOut {

const char *modeName(uint8_t mode) {
  switch (mode) {
    case Ellipsoid: return "Ellipsoidisch (ETRS89)";
    case Nhn: return "NHN (DHHN2016)";
    case Receiver: return "Geoidh\xC3\xB6he Empf\xC3\xA4nger (N\xC3\xA4herung)";
  }
  return "?";
}

void update() {
  const GgaData &g = Gnss::gga();
  State &s = gState;
  s.requested = config.heightMode <= (uint8_t)Receiver ? config.heightMode : (uint8_t)Nhn;
  s.pole = poleOffsetM();
  s.poleToApps = config.poleToApps;
  s.rtkMode = config.ntripEnabled;
  s.hasFix = g.valid && g.fixQuality > 0;
  if (!s.hasFix) {
    s.used = s.requested;
    s.label = modeName(s.used);
    s.warning = "keine Position";
    return;
  }
  s.hEll = (double)g.altitude + g.geoidSep;
  s.hReceiver = g.altitude;
  Geo::HeightInfo hi = Geo::height(g.latitude, g.longitude, g.geoidSep);
  s.nhnValid = hi.valid;
  s.nhnSource = hi.valid ? Geo::sourceName(hi.source) : "";
  s.sourceCode = hi.source == Geo::HeightSource::Sapos ? "sapos" : hi.source == Geo::HeightSource::Grid ? "gcg2016" : "";
  s.saposValid = hi.saposValid;
  s.saposN = hi.saposN;
  s.gridValid = hi.gridValid;
  s.gridN = hi.gridN;
  s.hNhn = hi.valid ? s.hEll + hi.correction : NAN;
  Geo::utm32(g.latitude, g.longitude, s.utmE, s.utmN);

  s.used = s.requested;
  s.fallback = false;
  s.warning = "";
  if (s.requested == Nhn && !hi.valid) {
    s.used = Receiver;
    s.fallback = true;
    s.warning = "NHN nicht verf\xC3\xBCgbar (" + hi.reason + "), Apps erhalten die Empf\xC3\xA4ngerh\xC3\xB6he";
  }
  double base = s.used == Ellipsoid ? s.hEll : s.used == Nhn ? s.hNhn : s.hReceiver;
  s.hOut = base - (s.poleToApps ? s.pole : 0.0);
  s.code = s.used == Ellipsoid ? "ell" : s.used == Nhn ? "nhn" : "rx";
  s.label = String(modeName(s.used)) + (s.used == Nhn ? String(" \xC2\xB7 ") + s.nhnSource : String("")) +
            (s.poleToApps ? " \xC2\xB7 Bodenpunkt" : " \xC2\xB7 Antennenpunkt");

  if (s.used != gLastUsed || s.fallback != gLastFallback || (s.used == Nhn && s.nhnSource != gLastSource)) {
    gLastSource = s.nhnSource;
    if (s.fallback)
      LOGF("[Hoehe] WARNUNG: %s", s.warning.c_str());
    else
      LOGF("[Hoehe] Apps erhalten: %s", s.label.c_str());
    gLastUsed = s.used;
    gLastFallback = s.fallback;
  }
}

const State &state() { return gState; }

size_t rewrite(const char *in, size_t len, char *out, size_t outMax) {
  const GgaData &g = Gnss::gga();
  const State &s = gState;
  double pole = s.poleToApps ? s.pole : 0.0;
  if (!g.valid || g.fixQuality == 0) return Gnss::rewriteHeight(in, len, out, outMax, NAN, NAN);
  switch (s.used) {
    case Ellipsoid:
      // Summe aus Höhe und Geoidabstand bleibt ellipsoidisch, nur der Stab wird abgezogen
      return Gnss::rewriteHeight(in, len, out, outMax, pole != 0 ? (double)g.altitude - pole : NAN, NAN);
    case Nhn: {
      // Aktuelle ellipsoidische Höhe + zuletzt bestimmte NHN-Korrektur
      double corr = s.hNhn - s.hEll;
      double h = (double)g.altitude + g.geoidSep + corr - pole;
      return Gnss::rewriteHeight(in, len, out, outMax, h, 0.0);
    }
    default:
      return Gnss::rewriteHeight(in, len, out, outMax, (double)g.altitude - pole, 0.0);
  }
}

}  // namespace HeightOut
