# Dateien für die SD-Karte

Den Inhalt dieses Ordners 1:1 auf die MicroSD-Karte des Rovers kopieren:

    geoid/gcg2016.bin  ->  <SD-Karte>/geoid/gcg2016.bin

`gcg2016.bin` ist das Quasigeoid GCG2016 für ganz Deutschland (1052 × 950 Punkte,
30" × 45"). Damit rechnet der Rover die NHN-Höhe (DHHN2016) auch ohne SAPOS,
z. B. im Modus „Nur GNSS“. Mit SAPOS nimmt er die Transformation aus RTCM 1023
und vergleicht sie mit dieser Datei (System → „Vergleich SAPOS − GCG2016“).

Quelle: GCG2016, © BKG (Bundesamt für Kartographie und Geodäsie), CC BY 4.0,
über das PROJ-Gitter `de_bkg_gcg2016.tif` (https://cdn.proj.org/). Erzeugt mit
`tools/make_geoid.py`.
