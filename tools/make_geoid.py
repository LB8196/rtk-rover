"""Erzeugt die Quasigeoid-Datei für die SD-Karte des Rovers (NHN ohne SAPOS).

Quelle: GCG2016 des BKG als PROJ-Gitter de_bkg_gcg2016.tif
(https://cdn.proj.org/de_bkg_gcg2016.tif, CC BY 4.0, "Derived from work by BKG").

Ablauf (einmalig am PC, GDAL aus QGIS):
  gdal_translate -of XYZ de_bkg_gcg2016.tif gcg.xyz
  python tools/make_geoid.py gcg.xyz sdcard/geoid/gcg2016.bin

Dateiformat gcg2016.bin (Little Endian):
  0   char[8]  "RTKGEOID"
  8   uint32   Version (1)
  12  uint32   Zeilen (Breite, von Süd nach Nord)
  16  uint32   Spalten (Länge, von West nach Ost)
  20  uint32   reserviert
  24  double   Breite des südlichsten Gitterpunkts (Grad)
  32  double   Länge des westlichsten Gitterpunkts (Grad)
  40  double   Gitterabstand Breite (Grad)
  48  double   Gitterabstand Länge (Grad)
  56  int32    Nullpunkt in mm (Wert = Nullpunkt + int16)
  60  int32    reserviert
  64  int16[Zeilen*Spalten]  Quasigeoidhöhe in mm relativ zum Nullpunkt,
                             -32768 = keine Daten, zeilenweise ab Süden
NHN = ellipsoidische Höhe (ETRS89) - Quasigeoidhöhe
"""
import struct
import sys

OFFSET_MM = 40000
NODATA = -32768


def main(src, dst):
    lons, lats, vals = [], [], []
    with open(src, encoding="ascii") as f:
        for line in f:
            x, y, v = line.split()
            lons.append(float(x))
            lats.append(float(y))
            vals.append(float(v))
    ulon = sorted(set(round(x, 9) for x in lons))
    ulat = sorted(set(round(y, 9) for y in lats))
    ncols, nrows = len(ulon), len(ulat)
    assert ncols * nrows == len(vals), "Gitter nicht vollständig"
    dlon = (ulon[-1] - ulon[0]) / (ncols - 1)
    dlat = (ulat[-1] - ulat[0]) / (nrows - 1)
    lon0, lat0 = ulon[0], ulat[0]
    grid = [[NODATA] * ncols for _ in range(nrows)]
    vmin, vmax = 1e9, -1e9
    for x, y, v in zip(lons, lats, vals):
        c = round((x - lon0) / dlon)
        r = round((y - lat0) / dlat)
        if v <= -1000:
            continue
        mm = round(v * 1000) - OFFSET_MM
        assert -32767 <= mm <= 32767, v
        grid[r][c] = mm
        vmin, vmax = min(vmin, v), max(vmax, v)
    with open(dst, "wb") as f:
        f.write(struct.pack("<8sIIII4dii", b"RTKGEOID", 1, nrows, ncols, 0,
                            lat0, lon0, dlat, dlon, OFFSET_MM, 0))
        for row in grid:
            f.write(struct.pack(f"<{ncols}h", *row))
    print(f"{nrows} x {ncols} Punkte, Breite {lat0:.6f}..{ulat[-1]:.6f}, Länge {lon0:.6f}..{ulon[-1]:.6f}")
    print(f"Abstand {dlat * 3600:.1f}\" x {dlon * 3600:.1f}\", Werte {vmin:.3f}..{vmax:.3f} m -> {dst}")


def lookup(path, lat, lon):
    """Bilineare Interpolation wie in der Firmware (zum Prüfen)."""
    with open(path, "rb") as f:
        hdr = f.read(64)
        _, _, nrows, ncols, _, lat0, lon0, dlat, dlon, off, _ = struct.unpack("<8sIIII4dii", hdr)
        fr, fc = (lat - lat0) / dlat, (lon - lon0) / dlon
        r, c = int(fr), int(fc)
        ty, tx = fr - r, fc - c

        def node(rr, cc):
            f.seek(64 + 2 * (rr * ncols + cc))
            return struct.unpack("<h", f.read(2))[0]

        n = [node(r, c), node(r, c + 1), node(r + 1, c), node(r + 1, c + 1)]
        if NODATA in n:
            return None
        v = (n[0] * (1 - tx) * (1 - ty) + n[1] * tx * (1 - ty) + n[2] * (1 - tx) * ty + n[3] * tx * ty)
        return (v + off) / 1000.0


if __name__ == "__main__":
    if len(sys.argv) == 4 and sys.argv[1] == "--test":
        lat, lon = map(float, sys.argv[3].split(","))
        print(lookup(sys.argv[2], lat, lon))
    else:
        main(sys.argv[1], sys.argv[2])
