#!/bin/bash
# Builds gnss_receiver and jgnss for Windows, and makes
# dist/jgnss-VERSION-windows.zip: a folder to unpack anywhere and run
# jgnss.exe from (the programs, MinGW's and Qt's DLLs, Qt's plugins,
# INSTALL.md). Run in MSYS2's MINGW64 shell, from the source's root (the git
# tree, or a copy of it with a VERSION file):
#
#   packaging/windows/build.sh [SDRPLAY_INCLUDE_DIR]
#
# It needs MSYS2's mingw-w64-x86_64-gcc and mingw-w64-x86_64-qt6-base, and
# CMake and Ninja
# (MSYS2's, or Windows' own on PATH). SDRPLAY_INCLUDE_DIR has SDRplay's API
# headers (sdrplay_api*.h, the same as Linux's; default the API's own folder,
# C:/Program Files/SDRplay/API/inc): the receiver loads the API's DLL when it
# runs (src/gnss/sdrplay_dynload.cpp), so the API needn't be installed here.
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
cd "$root"
sdr_inc=${1:-"C:/Program Files/SDRplay/API/inc"}
version=$(cat VERSION 2>/dev/null || git describe --always --dirty --abbrev=7 2>/dev/null || echo unknown)
for t in cmake ninja g++; do command -v $t >/dev/null || { echo "$t isn't on PATH"; exit 1; }; done
b=build-windows
gen=(-G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DCMAKE_PREFIX_PATH="$(cygpath -m /mingw64)")
cmake -S src -B $b/src "${gen[@]}" -DGNSS_SDRPLAY=ON -DSDRPLAY_API_INCLUDE_DIR="$sdr_inc" -DGNSS_RTLSDR=OFF
cmake --build $b/src -j "$(nproc)" --target gnss_receiver gnss_postproc gnss_rtcm gnss_recorder gnss_ppp gnss_datum
cmake -S gui -B $b/gui "${gen[@]}"
cmake --build $b/gui -j "$(nproc)"

out=dist/jgnss-$version-windows
rm -rf "$out" "$out.zip"
mkdir -p "$out"
for p in gnss_receiver gnss_postproc gnss_rtcm gnss_recorder gnss_ppp gnss_datum; do cp $b/src/$p.exe "$out/"; done
cp $b/gui/jgnss.exe "$out/"
# (Qt's plugins: the window system, Windows' style, images, and TLS for the
# map's tiles (https); offscreen for jgnss -platform offscreen. Their DLLs
# and Qt's own come with the rest, below)
plug=/mingw64/share/qt6/plugins
for f in platforms/qwindows.dll platforms/qoffscreen.dll styles/qwindowsvistastyle.dll \
         imageformats/qico.dll imageformats/qjpeg.dll imageformats/qgif.dll imageformats/qsvg.dll \
         iconengines/qsvgicon.dll tls/qschannelbackend.dll tls/qcertonlybackend.dll; do
    if [ -f "$plug/$f" ]; then mkdir -p "$out/$(dirname $f)"; cp "$plug/$f" "$out/$f"; fi
done
# (every DLL the programs and plugins need from MinGW's folder, and theirs)
need() { objdump -p "$1" 2>/dev/null | sed -n 's/^\s*DLL Name: //p'; }
todo=$(ls "$out"/*.exe; find "$out" -name '*.dll')
seen=" "
while [ -n "$todo" ]; do
    next=""
    for f in $todo; do
        for d in $(need "$f"); do
            case "$seen" in *" ${d,,} "*) continue ;; esac
            seen="$seen${d,,} "
            if [ -f "/mingw64/bin/$d" ] && [ ! -f "$out/$d" ]; then
                cp "/mingw64/bin/$d" "$out/"
                next="$next $out/$d"
            fi
        done
    done
    todo=$next
done
cp packaging/INSTALL.md "$out/INSTALL.md"
# (the third parties' notices: LINZ's CC BY 4.0 data the PPP tab uses)
cp packaging/NOTICE.md "$out/NOTICE.md"
echo "$version" > "$out/VERSION"
# (Windows' own tar makes a standard zip: PowerShell 5's Compress-Archive
# writes backslashes in the paths, which other unzips don't take)
(cd dist && rm -f "jgnss-$version-windows.zip" && /c/Windows/System32/tar.exe -a -c -f "jgnss-$version-windows.zip" "jgnss-$version-windows")
echo "dist/jgnss-$version-windows.zip ($(du -h "dist/jgnss-$version-windows.zip" | cut -f1)), $(ls "$out" | wc -l) files"
