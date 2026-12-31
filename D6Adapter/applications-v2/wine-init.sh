#!/usr/bin/env bash
set -eu
source "$S/wine.sh"
# Use wineserver64 via WINESERVER rather than patching the system or a shared launcher.
"$WINESERVER" -p300 </dev/null >"$W/keep-wine.log" 2>&1 || true
timeout 60 "$WINELOADER" cmd /c ver >"$R/wine-init.log" 2>&1 || true
cp "$W/tools/usr/x86_64-w64-mingw32/lib/zlib1.dll" "$WINEPREFIX/drive_c/windows/system32/"
timeout 20 "$WINELOADER" "$W/win64/bin/MicroDuckLeftHipTest.exe" --backend d6 >>"$R/wine-init.log" 2>&1
tail -3 "$R/wine-init.log"
