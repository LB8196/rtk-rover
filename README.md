# RTK-Rover

Firmware für einen RTK-GNSS-Rover aus ESP32-S3-DevKitC-1 (N16R8) und Waveshare LG290P.
Der Rover holt SAPOS-Korrekturen über den Handy-Hotspot (NTRIP), rechnet NHN-Höhen
(DHHN2016) und gibt die korrigierte Position per Bluetooth und TCP an QField oder SW Maps.

## Bauen

PlatformIO: `pio run`. Zugangsdaten optional in `include/secrets.h`
(Vorlage `include/secrets.example.h`, wird nie hochgeladen). Ohne diese Datei
richtet man Hotspot und SAPOS über die Weboberfläche ein.

## Updates

Ein Tag `vX.Y.Z` baut über GitHub Actions automatisch `firmware.bin` und
veröffentlicht sie als Release. Der Rover zeigt neue Versionen unter
System → Firmware an und installiert sie über das Internet.

## Daten

`sdcard/geoid/gcg2016.bin`: Quasigeoid GCG2016, © BKG, CC BY 4.0.
