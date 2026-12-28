#!/bin/bash
# Makes the packages to install gnss_receiver and jgnss on another computer:
#
#   packaging/make-package.sh          dist/jgnss-VERSION-source.tar.gz: the source
#                                      and packaging/linux/install.sh, to build and
#                                      install it on a Linux computer (see INSTALL.md)
#
# (Windows: packaging/windows/build.sh, from MSYS2, makes a zip to unpack.)
#
# What's in it is what git has committed, and only that (git archive of HEAD):
# never a file git doesn't have, nor a change not yet committed (it says so
# when there are some, and VERSION is the commit's). It has src/, gui/ and
# packaging/, not the tests (src/tests, gui/tests: the build doesn't need
# them), the
# Octave, the recordings or any build folders.
#
# Before it's packed it's checked for what must never leave this computer,
# and with anything found there's no package and the files are named:
#   - a receiver's state, survey points, the GUI's settings, a login, a key
#     or a recording, by name;
#   - this computer's own antenna position (its receivers' states'
#     last_fix.txt and base_position.txt in ~/.gnss_receiver, to 4 decimals
#     of a degree, about 10 m) or its home folder's path, in any file;
#   - any line of ~/.config/gnss_receiver/package-private.txt (yours to add
#     to: a place's coordinates, a name), in any file.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root"
version=$(git describe --always --abbrev=7 HEAD 2>/dev/null || echo unknown)
name=jgnss-$version
if [ -n "$(git status --porcelain --untracked-files=no -- src gui packaging 2>/dev/null)" ]; then
    echo "note: src/, gui/ or packaging/ have changes not committed: they are NOT in the package ($version is HEAD's)"
fi
mkdir -p dist
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
stage="$tmp/$name"
# (the committed files only)
git archive --format=tar --prefix="$name/" HEAD src gui packaging | tar -x -C "$tmp"
rm -rf "$stage/src/tests" "$stage/gui/tests"

problems="$tmp/problems.txt"
: > "$problems"
# (by name: what the receiver, the GUI and the user keep, never source)
(cd "$stage" && find . \( -name points.json -o -name 'points-backups' -o -name 'gnss_gui.conf' -o -name 'gnss_gui.ini' \
    -o -name last_fix.txt -o -name base_position.txt -o -name rtk_known.txt -o -name ephemerides.rnx \
    -o -name 'almanac_*.txt' -o -name sbas_geo.txt -o -iname '*linz_ntrip*' -o -iname '*login*' -o -name '.netrc' \
    -o -iname '*.pem' -o -iname '*.key' -o -iname 'id_rsa*' -o -iname '*.wav' -o -iname '*.iq' -o -iname '*.bin' \
    -o -iname '*.rtcm' -o -iname '*.rtcm3' -o -iname '*.nmea' -o -iname '*.ubx' -o -iname '*.obs' -o -iname '*.rnx' \
    -o -iname '*.[0-9][0-9][oO]' \) -print | sed 's|^\./|  a file that is data, not source: |') >> "$problems" || true
# (this computer's home folder's path, in any file)
if [ -n "${HOME:-}" ] && [ "$HOME" != "/" ]; then
    grep -rlF -- "$HOME/" "$stage" 2>/dev/null | sed "s|^$stage/|  names this computer's home folder ($HOME): |" >> "$problems" || true
fi
# (this computer's own positions: "position LAT LON H" in its receivers'
# states, each as its first four decimals, sign left off)
four() { local v=${1#-}; v=${v#+}; local i=${v%%.*} f=${v#*.}; [ "$f" = "$v" ] && return 1; f=${f:0:4}; [ ${#f} -eq 4 ] || return 1; echo "$i.$f"; }
for f in "$HOME"/.gnss_receiver/last_fix.txt "$HOME"/.gnss_receiver/*/last_fix.txt \
         "$HOME"/.gnss_receiver/base_position.txt "$HOME"/.gnss_receiver/*/base_position.txt; do
    [ -f "$f" ] || continue
    while read -r key lat lon _; do
        [ "$key" = position ] || continue
        la=$(four "$lat") || continue
        lo=$(four "$lon") || continue
        grep -rlF -- "$la" "$stage" 2>/dev/null | while read -r hit; do
            if grep -qF -- "$lo" "$hit"; then echo "  has this computer's position ($la, $lo, from $f): ${hit#$stage/}"; fi
        done >> "$problems" || true
    done < "$f"
done
# (the user's own list of what must not go)
priv="$HOME/.config/gnss_receiver/package-private.txt"
if [ -f "$priv" ]; then
    while IFS= read -r line; do
        [ -n "$line" ] || continue
        case "$line" in \#*) continue ;; esac
        grep -rlF -- "$line" "$stage" 2>/dev/null | sed "s|^$stage/|  has a line of $priv: |" >> "$problems" || true
    done < "$priv"
fi
if [ -s "$problems" ]; then
    echo "no package: what's below must not leave this computer (take it out of git, or out of the file, and commit):"
    sort -u "$problems"
    exit 1
fi

echo "$version" > "$stage/VERSION"
cp "$stage/packaging/INSTALL.md" "$stage/INSTALL.md"
cp "$stage/packaging/NOTICE.md" "$stage/NOTICE.md"
cp "$stage/packaging/linux/install.sh" "$stage/install.sh"
chmod +x "$stage/install.sh"
# (no owner's name in the tar's headers)
tar -C "$tmp" --owner=0 --group=0 --numeric-owner -czf "dist/$name-source.tar.gz" "$name"
echo "dist/$name-source.tar.gz ($(du -h "dist/$name-source.tar.gz" | cut -f1))"
