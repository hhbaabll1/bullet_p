#!/usr/bin/env bash
set -eu -o pipefail
dest="$R/accepted"
mkdir "$dest"
cp -a "$R"/{prev.log,before.log,after.log,four18.log,four18,release.patch,san.patch,release.log,san.log,final-release,final-san} "$dest/"
for p in scalar simd checked; do
    mkdir "$dest/$p"
    cp -a "$R/$p"/{final,topology,*.csv,*.log,*.patch} "$dest/$p/"
done
export R=$dest
bash "$S/package.sh"
