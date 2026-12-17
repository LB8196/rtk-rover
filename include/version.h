// Firmware-Version und Update-Quelle
//
// Lokale Builds heißen "x.y.z-dev". Die Release-Builds auf GitHub setzen FW_VERSION
// über PLATFORMIO_BUILD_FLAGS auf das Tag (z. B. "0.6.0"), siehe .github/workflows/release.yml.
#pragma once

#ifndef FW_VERSION
#define FW_VERSION "0.6.10-dev"
#endif

// GitHub-Repository mit den Releases (öffentlich) und Name der Firmware-Datei im Release
#define OTA_REPO "LB8196/rtk-rover"
#define OTA_ASSET "firmware.bin"
