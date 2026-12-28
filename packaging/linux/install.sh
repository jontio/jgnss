#!/bin/bash
# Builds and installs gnss_receiver, jgnss and the other programs on this
# Linux computer, from the source package (dist/gnss-VERSION-source.tar.gz,
# made by packaging/make-package.sh) or the git tree.
#
#   ./install.sh                 the packages it needs (asks for sudo), SDRplay's
#                                API if it isn't installed, then builds and
#                                installs into ~/.local (bin, the menu entry)
#   ./install.sh --prefix DIR    installs into DIR/bin etc. instead (a folder you
#                                can't write to, /usr/local say: with sudo)
#   ./install.sh --no-deps       doesn't install packages (they're there already)
#   ./install.sh --sdrplay-run FILE   SDRplay's API installer to run if the API
#                                isn't installed (else one is looked for beside
#                                this script, above it and in ~/Downloads)
#   ./install.sh --no-sdrplay    builds without SDRplay's API (no --sdrplay: files,
#                                RTL-SDR and the network inputs only)
#   ./install.sh --rtlsdr-blacklist   keeps the TV driver off RTL-SDR dongles
#                                (/etc/modprobe.d, with sudo; unplug and plug in after)
#   ./install.sh --native        optimized for this computer's CPU (-march=native)
#   ./install.sh --jobs N        compiles N files at once (by default one for
#                                each CPU thread, but no more than one for each
#                                GB of memory free: the biggest take 0.8 GB)
#   ./install.sh --uninstall     takes out what it installed (in --prefix)
#
#   DESTDIR=STAGE ./install.sh --prefix /usr --no-deps
#                                for making a package: installs into STAGE/usr
#                                instead, its menu entry saying /usr/bin/jgnss
#   CMAKE_PREFIX_PATH=QTDIR ./install.sh --no-deps
#                                a Qt 6 that isn't the system's (QTDIR has
#                                lib/cmake/Qt6: Qt's own installer's gcc_64, say)
set -euo pipefail

prefix="$HOME/.local"
deps=1
sdrplay=1
sdrplay_run=""
blacklist=0
native=OFF
uninstall=0
jobs=""
while [ $# -gt 0 ]; do
    case "$1" in
        --prefix) prefix="$2"; shift ;;
        --no-deps) deps=0 ;;
        --sdrplay-run) sdrplay_run="$2"; shift ;;
        --no-sdrplay) sdrplay=0 ;;
        --rtlsdr-blacklist) blacklist=1 ;;
        --native) native=ON ;;
        --jobs) jobs="$2"; shift ;;
        --uninstall) uninstall=1 ;;
        # (the comments at the top, up to the first line that isn't one)
        -h|--help) awk 'NR>1 && /^#/ {sub(/^# ?/,""); print; next} NR>1 {exit}' "$0"; exit 0 ;;
        *) echo "unknown option $1 (--help)"; exit 1 ;;
    esac
    shift
done
# (absolute, without making it: one that isn't there yet, /opt/gnss say, is
# made below, with sudo if it needs it)
prefix=$(realpath -m -- "$prefix")
# (DESTDIR: a staging folder the files go into, for a package; where they'll
# end up, and what the menu entry says, is still the prefix)
dest=""
if [ -n "${DESTDIR:-}" ]; then dest=$(realpath -m -- "$DESTDIR"); [ "$dest" != / ] || dest=""; fi
programs="gnss_receiver jgnss gnss_postproc gnss_ppp gnss_datum gnss_rtcm gnss_recorder"
# (jgnss was gnss_gui until 29 December 2026: what an install from before then left)
old_name="bin/gnss_gui share/applications/gnss_gui.desktop share/icons/hicolor/48x48/apps/gnss_gui.png"
apps="$prefix/share/applications"
# (sudo only for a folder that isn't yours to write: it, or the nearest one
# above it that's there)
writable() { local d=$1; while [ ! -e "$d" ]; do d=$(dirname "$d"); done; [ -w "$d" ]; }
sudo_if() { if writable "$1"; then shift; "$@"; else shift; sudo "$@"; fi; }

if [ $uninstall = 1 ]; then
    there=()
    for f in $(for p in $programs; do echo "bin/$p"; done) share/applications/jgnss.desktop \
             share/icons/hicolor/48x48/apps/jgnss.png $old_name; do
        if [ -e "$dest$prefix/$f" ] || [ -L "$dest$prefix/$f" ]; then there+=("$dest$prefix/$f"); fi
    done
    if [ ${#there[@]} = 0 ]; then
        echo "nothing of it is installed in $dest$prefix"
    else
        sudo_if "$dest$prefix" rm -f "${there[@]}"
        echo "taken out of $dest$prefix:"
        printf '  %s\n' "${there[@]}"
    fi
    echo "(the settings, state, logs and survey points in your home folder are kept:"
    echo "~/.config/gnss_receiver, ~/.cache/gnss_receiver, ~/.local/share/gnss_receiver, ~/.gnss_receiver;"
    echo "so are the daily RINEX and PPP products in ~/Documents/gnss_rinex and ~/Documents/gnss_products)"
    exit 0
fi

# the source: beside this script (the package), or two folders up (the git tree)
here=$(cd "$(dirname "$0")" && pwd)
root=""
for d in "$here" "$here/../.."; do
    if [ -f "$d/src/CMakeLists.txt" ] && [ -f "$d/gui/CMakeLists.txt" ]; then root=$(cd "$d" && pwd); break; fi
done
[ -n "$root" ] || { echo "can't find src/ and gui/ beside $here"; exit 1; }
echo "source: $root ($(cat "$root/VERSION" 2>/dev/null || git -C "$root" describe --always --dirty 2>/dev/null || echo unknown))"

# ---- the packages it builds with (zlib: gunzipping the PPP products and the
# bias files; libgl-dev: Ubuntu 22.04's qt6-base-dev wants OpenGL's headers
# for its CMake files but doesn't bring them)
if [ $deps = 1 ]; then
    if command -v apt-get >/dev/null; then
        sudo apt-get update
        sudo apt-get install -y build-essential cmake ninja-build pkg-config zlib1g-dev qt6-base-dev libgl-dev librtlsdr-dev rtl-sdr
    elif command -v dnf >/dev/null; then
        sudo dnf install -y gcc-c++ make cmake ninja-build pkgconf-pkg-config zlib-devel qt6-qtbase-devel rtl-sdr-devel
    elif command -v pacman >/dev/null; then
        sudo pacman -S --needed --noconfirm base-devel cmake ninja pkgconf zlib qt6-base rtl-sdr
    elif command -v zypper >/dev/null; then
        sudo zypper install -y gcc-c++ cmake ninja pkg-config zlib-devel qt6-base-devel rtl-sdr-devel
    else
        echo "install these yourself, then run again with --no-deps: a C++17 compiler, CMake 3.16+,"
        echo "Ninja, zlib, Qt 6.2+ (Widgets, Network) and librtlsdr (optional)"
        exit 1
    fi
fi
for t in cmake ninja c++; do command -v $t >/dev/null || { echo "$t isn't installed"; exit 1; }; done
cmake=$(command -v cmake)

# ---- SDRplay's API (the RSP1A and the other RSPs): its own installer, from
# SDRplay (its licence is theirs: not in the package)
# (grep's output to /dev/null, not -q: -q stops at the first match, ldconfig
# then dies of SIGPIPE, and pipefail made that "not installed")
have_api() { ldconfig -p 2>/dev/null | grep libsdrplay_api >/dev/null || ls /usr/local/lib/libsdrplay_api.so* >/dev/null 2>&1; }
if [ $sdrplay = 1 ] && ! have_api; then
    if [ -z "$sdrplay_run" ]; then
        for d in "$here" "$root" "$root/.." "$HOME/Downloads"; do
            f=$(ls -t "$d"/SDRplay_RSP_API-Linux-*.run 2>/dev/null | head -1 || true)
            [ -n "$f" ] && { sdrplay_run="$f"; break; }
        done
    fi
    if [ -z "$sdrplay_run" ]; then
        echo
        echo "SDRplay's API isn't installed. Download its Linux installer (API 3.15:"
        echo "SDRplay_RSP_API-Linux-3.15.x.run) from https://www.sdrplay.com/api/"
        echo "into ~/Downloads and run this again, or run with --no-sdrplay to build without it."
        exit 1
    fi
    echo "installing SDRplay's API from $sdrplay_run (it asks you to accept SDRplay's licence)"
    chmod +x "$sdrplay_run"
    (cd "$(dirname "$sdrplay_run")" && sudo "./$(basename "$sdrplay_run")")
    have_api || { echo "SDRplay's API still isn't there"; exit 1; }
    # (its service, sdrplay.service, runs the RSPs: started by its installer)
fi

# ---- build (in build-install/ beside the source; a rerun builds only what changed)
b="$root/build-install"
if [ -z "$jobs" ]; then
    # (a thread each, but no more than the GB of memory free: -j8 on a 4 GB
    # laptop with 8 threads could run out)
    jobs=$(nproc 2>/dev/null || echo 4)
    mem=$(awk '/^MemAvailable:/ {print int($2/1048576)}' /proc/meminfo 2>/dev/null || true)
    if [ "${mem:-0}" -ge 1 ] && [ "$mem" -lt "$jobs" ]; then jobs=$mem; fi
fi
case "$jobs" in ''|*[!0-9]*|0) echo "--jobs is a number, 1 or more"; exit 1 ;; esac
echo "building with $jobs jobs at once (--jobs N for another number)"
"$cmake" -S "$root/src" -B "$b/src" -G Ninja -DCMAKE_BUILD_TYPE=Release -DGNSS_NATIVE=$native \
         -DGNSS_SDRPLAY=$([ $sdrplay = 1 ] && echo ON || echo OFF)
"$cmake" --build "$b/src" -j "$jobs" --target gnss_receiver gnss_postproc gnss_ppp gnss_datum gnss_rtcm gnss_recorder
if ! "$cmake" -S "$root/gui" -B "$b/gui" -G Ninja -DCMAKE_BUILD_TYPE=Release; then
    echo
    echo "jgnss can't be built (above): most likely Qt 6.2 or newer wasn't found. Ubuntu and"
    echo "Debian: sudo apt install qt6-base-dev libgl-dev; Fedora: qt6-qtbase-devel; Arch: qt6-base;"
    echo "openSUSE: qt6-base-devel. A Qt of your own: CMAKE_PREFIX_PATH=its folder ./install.sh --no-deps"
    exit 1
fi
"$cmake" --build "$b/gui" -j "$jobs"

# ---- install: CMake's install rules (src/CMakeLists.txt, gui/CMakeLists.txt):
# the programs in bin, and jgnss's menu entry and icon in share
for p in src gui; do
    # (one a sudo install left behind is root's, and CMake can't write over it)
    rm -f "$b/$p/install_manifest.txt"
    sudo_if "$dest$prefix" env DESTDIR="$dest" "$cmake" --install "$b/$p" --prefix "$prefix"
done

# ---- the program under its old name, from an earlier install here: out, or the
# menu has both
for f in $old_name; do
    if [ -e "$dest$prefix/$f" ]; then sudo_if "$dest$prefix" rm -f "$dest$prefix/$f"; echo "taken out: $prefix/$f (it's jgnss now)"; fi
done

# ---- RTL-SDR dongles: the TV driver off
if [ $blacklist = 1 ]; then
    echo "blacklist dvb_usb_rtl28xxu" | sudo tee /etc/modprobe.d/blacklist-rtl-sdr.conf >/dev/null
    sudo modprobe -r dvb_usb_rtl28xxu 2>/dev/null || true
    echo "RTL-SDR: the TV driver is kept off (unplug the dongle and plug it in again)"
fi

echo
echo "installed $("$dest$prefix/bin/gnss_receiver" --version 2>/dev/null | head -1) in $dest$prefix/bin:"
echo "  $programs"
if [ -z "$dest" ]; then
    # (the menu reads the applications folders of XDG_DATA_HOME and XDG_DATA_DIRS)
    menu=0
    case ":${XDG_DATA_HOME:-$HOME/.local/share}:${XDG_DATA_DIRS:-/usr/local/share:/usr/share}:" in
        *":$prefix/share:"*) menu=1 ;;
    esac
    if [ $menu = 1 ]; then echo "  and \"JGNSS\" in the applications menu"
    else echo "  (its menu entry is in $apps, a folder the applications menu doesn't read: start $prefix/bin/jgnss)"; fi
    case ":$PATH:" in
        *":$prefix/bin:"*) ;;
        *) echo "($prefix/bin isn't on your PATH$([ $menu = 1 ] && echo ': the menu entry works without it'); for a terminal, add it to PATH)" ;;
    esac
fi
if [ $sdrplay = 1 ]; then echo "RSP: plug it in and pick SDRplay on the Settings window's Input page"; fi
