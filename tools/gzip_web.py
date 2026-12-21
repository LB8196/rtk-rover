# PlatformIO-Vorstufe: packt web/index.html als web/index.html.gz (wird in die Firmware
# eingebettet und gepackt ausgeliefert, etwa ein Drittel der Größe).
# mtime=0, damit gleiche Eingabe immer dieselbe Datei ergibt.
import gzip
import os

Import("env")  # noqa: F821  (von PlatformIO bereitgestellt)

root = env.subst("$PROJECT_DIR")  # noqa: F821
src = os.path.join(root, "web", "index.html")
dst = src + ".gz"
with open(src, "rb") as f:
    data = f.read()
packed = gzip.compress(data, compresslevel=9, mtime=0)
old = open(dst, "rb").read() if os.path.exists(dst) else b""
if packed != old:
    with open(dst, "wb") as f:
        f.write(packed)
print(f"Weboberflaeche: {len(data)} -> {len(packed)} Bytes (gzip)")
