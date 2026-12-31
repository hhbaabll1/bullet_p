set -euo pipefail
export PYTHONPATH=$W/py OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1;for p in scalar simd;do python3 -B "$S/run_apps.py" --root "$R" --apps "$T19/$p/install/libexec/d6-history-apps" --standalone "$A/build/step01-20261215-122702-3tByYx/linux_all/bridge" --registry "$H/registry191.csv" --out "$R/evidence/$p-final";bash "$S/compare.sh" "$p-final";done
source "$S/wine.sh"
"$WINESERVER" -p300 </dev/null >"$W/keep-wine.log" 2>&1 || { cat "$W/keep-wine.log"; "$WINELOADER" cmd /c ver; }
export PYTHONPATH=$W/py OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B "$S/run_apps.py" --root "$R" --apps "$W/win64/bin" --standalone "$W/win64/bin" --registry "$H/registry191.csv" --out "$R/evidence/win64-final" --wine "$WINELOADER" >"$R/wine-final.log" 2>&1 || { tail -5 "$R/wine-final.log";exit 1;}
tail -6 "$R/wine-final.log"
bash "$S/compare.sh" win64-final
python3 -B "$S/recovery.py" scalar-final simd-final win64-final
