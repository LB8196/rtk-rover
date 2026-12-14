#include "geo.h"

#include <math.h>

#include "sd_logger.h"
#include "syslog.h"

namespace {

// ---------- Bits lesen (RTCM: MSB zuerst) ----------
uint64_t bitsU(const uint8_t *buf, uint32_t pos, uint8_t len) {
  uint64_t v = 0;
  for (uint8_t i = 0; i < len; i++, pos++) v = (v << 1) | ((buf[pos >> 3] >> (7 - (pos & 7))) & 1);
  return v;
}
int64_t bitsS(const uint8_t *buf, uint32_t pos, uint8_t len) {
  uint64_t v = bitsU(buf, pos, len);
  if (len < 64 && (v & (1ULL << (len - 1)))) v |= ~((1ULL << len) - 1);  // Zweierkomplement
  return (int64_t)v;
}
struct Reader {
  const uint8_t *buf;
  size_t bits;
  uint32_t pos = 0;
  bool ok() const { return pos <= bits; }
  uint64_t u(uint8_t n) {
    uint64_t v = pos + n <= bits ? bitsU(buf, pos, n) : 0;
    pos += n;
    return v;
  }
  int64_t s(uint8_t n) {
    int64_t v = pos + n <= bits ? bitsS(buf, pos, n) : 0;
    pos += n;
    return v;
  }
  String str(uint8_t n) {
    String r;
    for (uint8_t i = 0; i < n; i++) r += (char)u(8);
    return r;
  }
};

// ---------- Zustand aus 1021 ----------
bool g1021 = false;
String gSource, gTarget;
uint8_t gHeightIndicator = 0;
uint8_t gSysId1021 = 0;

// ---------- Zustand aus 1023 ----------
bool g1023 = false;
uint8_t gSysId1023 = 0;
double gMeanDh = 0;          // m
double gCenterRes = 0;       // m, Mittel der 4 mittleren Gitterpunkte
double gGridLat0 = 0, gGridLon0 = 0, gGridDLat = 0, gGridDLon = 0;  // Grad
uint32_t g1023At = 0;
double gLastLogged = NAN;

Geo::Projection gProj;

// ---------- Quasigeoid-Datei (GCG2016) ----------
constexpr const char *GRID_PATH = "/geoid/gcg2016.bin";
constexpr uint32_t GRID_HDR = 64;
Geo::GridStatus gGrid;
int32_t gGridOffsetMm = 0;
uint32_t gGridMount = 0;      // Karte, für die die Datei geprüft wurde
uint32_t gGridChecked = 0;
int32_t gCellR = -1, gCellC = -1;
int16_t gCell[4];             // SW, SO, NW, NO
bool gCellOk = false;
double gGridSaposDiffLogged = NAN;

void gridLoad() {
  gGrid = Geo::GridStatus{};
  gCellR = gCellC = -1;
  uint8_t h[GRID_HDR];
  int64_t size = SdLogger::fileSize(GRID_PATH);
  if (size < 0) {
    gGrid.error = "Datei /geoid/gcg2016.bin fehlt";
    return;
  }
  if (!SdLogger::readAt(GRID_PATH, 0, h, GRID_HDR) || memcmp(h, "RTKGEOID", 8) != 0) {
    gGrid.error = "Datei ungueltig";
    return;
  }
  uint32_t ver, rows, cols;
  memcpy(&ver, h + 8, 4);
  memcpy(&rows, h + 12, 4);
  memcpy(&cols, h + 16, 4);
  memcpy(&gGrid.lat0, h + 24, 8);
  memcpy(&gGrid.lon0, h + 32, 8);
  memcpy(&gGrid.dlat, h + 40, 8);
  memcpy(&gGrid.dlon, h + 48, 8);
  memcpy(&gGridOffsetMm, h + 56, 4);
  if (ver != 1 || rows < 2 || cols < 2 || gGrid.dlat <= 0 || gGrid.dlon <= 0 ||
      (int64_t)GRID_HDR + 2LL * rows * cols != size) {
    gGrid.error = "Datei ungueltig (Kopf/Groesse)";
    return;
  }
  gGrid.rows = rows;
  gGrid.cols = cols;
  gGrid.loaded = true;
  LOGF("[Geoid] GCG2016 geladen: %lu x %lu Punkte, %.4f..%.4f N, %.4f..%.4f E", (unsigned long)rows,
       (unsigned long)cols, gGrid.lat0, gGrid.lat0 + gGrid.dlat * (rows - 1), gGrid.lon0,
       gGrid.lon0 + gGrid.dlon * (cols - 1));
}

constexpr double ARCSEC = 1.0 / 3600.0;

void decode1021(Reader &r) {
  uint8_t n = r.u(5);
  String src = r.str(n);
  n = r.u(5);
  String tgt = r.str(n);
  uint8_t sysId = r.u(8);
  r.u(10);  // genutzte Transformationsnachrichten
  r.u(5);   // Platte
  r.u(4);   // Rechenverfahren
  uint8_t hInd = r.u(2);
  r.s(19); r.s(20); r.u(14); r.u(14);  // Gültigkeitsbereich
  double dX = r.s(23) * 0.001, dY = r.s(23) * 0.001, dZ = r.s(23) * 0.001;
  if (!r.ok()) return;
  bool changed = !g1021 || src != gSource || tgt != gTarget || hInd != gHeightIndicator;
  gSource = src;
  gTarget = tgt;
  gHeightIndicator = hInd;
  gSysId1021 = sysId;
  g1021 = true;
  if (changed) {
    LOGF("[RTCM] 1021: \"%s\" -> \"%s\", Hoehenindikator %u, Translation %.3f/%.3f/%.3f m", src.c_str(),
         tgt.c_str(), hInd, dX, dY, dZ);
    if (fabs(dX) + fabs(dY) + fabs(dZ) > 0.01)
      LOGF("[RTCM] Hinweis: Lage-Transformation nicht null, Lage bleibt ETRS89 (nur Hoehe wird genutzt)");
  }
}

void decode1023(Reader &r) {
  uint8_t sysId = r.u(8);
  r.u(1);  // horizontale Verschiebung
  bool vShift = r.u(1);
  double lat0 = r.s(21) * 0.5 * ARCSEC;
  double lon0 = r.s(22) * 0.5 * ARCSEC;
  double dLat = r.u(12) * 0.5 * ARCSEC;
  double dLon = r.u(12) * 0.5 * ARCSEC;
  r.s(8); r.s(8);  // mittlere Lageverschiebung
  double meanDh = r.s(15) * 0.01;
  double res[16];
  for (int i = 0; i < 16; i++) {
    r.s(9); r.s(9);
    res[i] = r.s(9) * 0.001;
  }
  if (!r.ok()) return;
  (void)vShift;
  // Die vier mittleren Punkte (5, 6, 9, 10) umschließen in einem 4x4-Gitter
  // die Gittermitte, unabhängig von Startecke und Zählrichtung. SAPOS legt das
  // Gitter um die per GGA gemeldete Position, daher genügt deren Mittel.
  gCenterRes = (res[5] + res[6] + res[9] + res[10]) / 4.0;
  gMeanDh = meanDh;
  gGridLat0 = lat0;
  gGridLon0 = lon0;
  gGridDLat = dLat;
  gGridDLon = dLon;
  gSysId1023 = sysId;
  g1023At = millis();
  g1023 = true;
  double corr = meanDh + gCenterRes;
  if (isnan(gLastLogged) || fabs(corr - gLastLogged) > 0.005) {
    LOGF("[RTCM] 1023: mittlere Hoehenverschiebung %.3f m, Residuum Mitte %.3f m, Raster %.4f/%.4f Grad", meanDh,
         gCenterRes, lat0, lon0);
    gLastLogged = corr;
  }
}

void decode1025(Reader &r) {
  r.u(8);  // System-ID
  uint8_t type = r.u(6);
  double lat0 = r.s(34) * 0.000000011;
  double lon0 = r.s(35) * 0.000000011;
  double addSno = r.u(30) * 0.00001;  // ppm, Massstab = 993000 ppm + addSno
  double fe = r.u(36) * 0.001;
  double fn = r.s(35) * 0.001;
  if (!r.ok()) return;
  bool changed = !gProj.valid || type != gProj.type || fabs(lon0 - gProj.lon0) > 1e-6;
  gProj.valid = true;
  gProj.type = type;
  gProj.lat0 = lat0;
  gProj.lon0 = lon0;
  gProj.k0 = (993000.0 + addSno) * 1e-6;
  gProj.fe = fe;
  gProj.fn = fn;
  if (changed)
    LOGF("[RTCM] 1025: Projektion Typ %u, Mittelmeridian %.4f, Massstab %.6f, FE %.1f, FN %.1f", type, lon0,
         gProj.k0, fe, fn);
}

}  // namespace

namespace Geo {

void onRtcmMessage(uint16_t type, const uint8_t *payload, size_t len) {
  if (type != 1021 && type != 1023 && type != 1025) return;
  Reader r{payload, len * 8};
  r.u(12);  // Nachrichtennummer
  if (type == 1021) decode1021(r);
  else if (type == 1023) decode1023(r);
  else decode1025(r);
}

HeightInfo height(double lat, double lon, double geoidSepReceiver) {
  HeightInfo h;
  h.target = gTarget;

  // 1. SAPOS 1021/1023
  String saposWhy;
  if (!g1023) {
    saposWhy = "keine SAPOS-Transformation (1023)";
  } else {
    h.ageS = (millis() - g1023At) / 1000;
    double corr = gMeanDh + gCenterRes;
    if (h.ageS > 600) {
      saposWhy = "SAPOS-Transformation aelter als 10 min";
    } else if (g1021 && gHeightIndicator == 0) {
      saposWhy = "SAPOS liefert keine physikalische Hoehe";
    } else if (fabs(corr - geoidSepReceiver) < 2.0) {
      // SAPOS-BW sendet die Quasigeoidhöhe positiv (ca. +48 m): NHN = h_ell - N
      h.saposN = corr;
      h.saposValid = true;
    } else if (fabs(corr + geoidSepReceiver) < 2.0) {
      h.saposN = -corr;
      h.saposValid = true;
    } else {
      saposWhy = "SAPOS-Transformation unplausibel";
    }
  }

  // 2. Quasigeoid-Datei auf der SD-Karte
  h.gridValid = gridLookup(lat, lon, h.gridN);

  if (h.saposValid && h.gridValid) {
    double d = h.saposN - h.gridN;
    if (fabs(d) > 0.05 && (isnan(gGridSaposDiffLogged) || fabs(d - gGridSaposDiffLogged) > 0.02)) {
      LOGF("[Geoid] Hinweis: SAPOS und GCG2016 weichen um %.3f m ab", d);
      gGridSaposDiffLogged = d;
    }
  }

  if (h.saposValid) {
    h.source = HeightSource::Sapos;
    h.correction = -h.saposN;
  } else if (h.gridValid) {
    h.source = HeightSource::Grid;
    h.correction = -h.gridN;
  } else {
    h.reason = saposWhy + (gGrid.loaded ? ", Position ausserhalb GCG2016" : ", " + gGrid.error);
    return h;
  }
  h.valid = true;
  return h;
}

const Projection &projection() { return gProj; }

const char *sourceName(HeightSource s) {
  switch (s) {
    case HeightSource::Sapos: return "SAPOS";
    case HeightSource::Grid: return "GCG2016 SD";
    default: return "-";
  }
}

const GridStatus &grid() { return gGrid; }

void loop() {
  uint32_t mc = SdLogger::mountCount();
  bool mounted = SdLogger::status().mounted;
  if (!mounted) {
    if (gGrid.loaded) LOGF("[Geoid] Karte entfernt, Quasigeoid nicht mehr verfuegbar");
    if (gGrid.loaded || gGrid.error.isEmpty()) gGrid = GridStatus{};
    gGrid.error = "keine SD-Karte";
    return;
  }
  // Einmal je eingelegter Karte laden; ohne Datei alle 30 s erneut schauen
  if (mc != gGridMount || (!gGrid.loaded && millis() - gGridChecked > 30000)) {
    bool fresh = mc != gGridMount;
    gGridMount = mc;
    gGridChecked = millis();
    gridLoad();
    if (!gGrid.loaded && fresh) LOGF("[Geoid] %s, NHN ohne SAPOS nicht moeglich", gGrid.error.c_str());
  }
}

bool gridLookup(double lat, double lon, double &n) {
  if (!gGrid.loaded) return false;
  double fr = (lat - gGrid.lat0) / gGrid.dlat;
  double fc = (lon - gGrid.lon0) / gGrid.dlon;
  if (fr < 0 || fc < 0 || fr >= gGrid.rows - 1 || fc >= gGrid.cols - 1) return false;
  int32_t r = (int32_t)fr, c = (int32_t)fc;
  if (r != gCellR || c != gCellC) {
    gCellR = r;
    gCellC = c;
    uint64_t base = GRID_HDR + 2ULL * ((uint64_t)r * gGrid.cols + c);
    gCellOk = SdLogger::readAt(GRID_PATH, base, gCell, 4) &&
              SdLogger::readAt(GRID_PATH, base + 2ULL * gGrid.cols, gCell + 2, 4);
    if (!gCellOk) {
      gCellR = gCellC = -1;  // beim nächsten Mal erneut lesen
      return false;
    }
  }
  if (!gCellOk) return false;
  for (int i = 0; i < 4; i++)
    if (gCell[i] == -32768) return false;  // Rand des Modells (Ausland/Meer)
  double ty = fr - r, tx = fc - c;
  double v = gCell[0] * (1 - tx) * (1 - ty) + gCell[1] * tx * (1 - ty) + gCell[2] * (1 - tx) * ty +
             gCell[3] * tx * ty;
  n = (v + gGridOffsetMm) / 1000.0;
  return true;
}

void utm32(double latDeg, double lonDeg, double &east, double &north) {
  // GRS80, Krüger-Reihen (n^4), UTM: k0 = 0.9996, L0 = 9°, FE = 500000
  const double a = 6378137.0, f = 1 / 298.257222101, k0 = 0.9996;
  const double n = f / (2 - f);
  const double n2 = n * n, n3 = n2 * n, n4 = n3 * n;
  const double A = a / (1 + n) * (1 + n2 / 4 + n4 / 64);
  const double al1 = n / 2 - 2 * n2 / 3 + 5 * n3 / 16 + 41 * n4 / 180;
  const double al2 = 13 * n2 / 48 - 3 * n3 / 5 + 557 * n4 / 1440;
  const double al3 = 61 * n3 / 240 - 103 * n4 / 140;
  const double al4 = 49561 * n4 / 161280;
  const double e = sqrt(f * (2 - f));
  double phi = latDeg * M_PI / 180, dl = (lonDeg - 9.0) * M_PI / 180;
  double t = sinh(atanh(sin(phi)) - e * atanh(e * sin(phi)));
  double xi = atan2(t, cos(dl));
  double eta = atanh(sin(dl) / sqrt(1 + t * t));
  double x = xi + al1 * sin(2 * xi) * cosh(2 * eta) + al2 * sin(4 * xi) * cosh(4 * eta) +
             al3 * sin(6 * xi) * cosh(6 * eta) + al4 * sin(8 * xi) * cosh(8 * eta);
  double y = eta + al1 * cos(2 * xi) * sinh(2 * eta) + al2 * cos(4 * xi) * sinh(4 * eta) +
             al3 * cos(6 * xi) * sinh(6 * eta) + al4 * cos(8 * xi) * sinh(8 * eta);
  east = 500000.0 + k0 * A * y;
  north = k0 * A * x;
}

}  // namespace Geo
