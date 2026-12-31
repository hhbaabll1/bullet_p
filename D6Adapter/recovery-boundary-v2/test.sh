#!/usr/bin/env bash
set -eu -o pipefail
p=$1
d="$W/$p"
o="$R/${2:-final-$p}"
mkdir -p "$o"
san=OFF
if [[ $p == san ]];then san=ON;fi
python3 -B special-contact-v2/assemble.py "$d/tests"
cp "$A"/lifecycle-v2/tests/*.cpp "$d/tests/fixtures/"
cp "$S"/{CMakeLists.txt,ccd18.cpp,islands18.cpp} "$d/tests/"
if [[ -f "$S/atomic18.cpp" ]]; then cp "$S/atomic18.cpp" "$d/tests/";fi
bash special-contact-v2/test.sh "$d" "$d/install" "$o" "$san"
