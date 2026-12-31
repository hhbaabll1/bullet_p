export WINEDLLPATH="$W/tools/usr/lib/x86_64-linux-gnu/wine"
export WINEPREFIX="$W/winprefix3" WINEARCH=win64 WINEDEBUG=-all WINESERVER="$W/tools/usr/lib/wine/wineserver64" WINELOADER="$W/tools/usr/lib/wine/wine64"
export WINEDLLOVERRIDES="mscoree,mshtml="
unset DISPLAY
export HOME="$W/win-user"
mkdir -p "$HOME"
mkdir -p "$WINEPREFIX"
export LD_LIBRARY_PATH="$WINEDLLPATH/x86_64-unix"
