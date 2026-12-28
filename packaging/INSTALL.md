# Installing JGNSS, the GNSS receiver, on another computer

Two programs do the work: `gnss_receiver` (the receiver itself: it reads the
SDR, tracks the satellites, works out positions and RTK) and `jgnss` (the
window: settings, map, sky, plots, survey points; it starts and stops the
receiver). They talk over a local TCP port, so the GUI can be closed and opened
again while the receiver keeps going.

## Linux

From the source package (`jgnss-VERSION-source.tar.gz`):

    tar xzf jgnss-VERSION-source.tar.gz
    cd jgnss-VERSION
    ./install.sh

It asks for your password (sudo) to install what it builds with, installs
SDRplay's API if it isn't there (download
`SDRplay_RSP_API-Linux-3.15.x.run` from <https://www.sdrplay.com/api/> into
`~/Downloads` first: its licence is SDRplay's), builds (13 minutes on a
4-thread i7 laptop, 3.5 on 16 cores) and installs into `~/.local`:

- `~/.local/bin`: `jgnss`, `gnss_receiver`, `gnss_ppp`, `gnss_datum`,
  `gnss_postproc`, `gnss_rtcm` and `gnss_recorder`. The GUI finds the
  receiver, `gnss_ppp` (its PPP tab) and `gnss_datum` (New Zealand's datums,
  Settings' Datums page) beside it. NOTICE.md says whose data they use: LINZ's
  deformation model and geoid, CC BY 4.0.
- "JGNSS" in the applications menu (`~/.local/share/applications`,
  its icon in `~/.local/share/icons`). `~/.local/bin` is on PATH, for a
  terminal, once you've logged in again (Ubuntu and Debian add it when it's
  there); the menu entry doesn't need it.

What it builds with, on Ubuntu 22.04 or newer and Debian 12 (what
`./install.sh` installs; with `--no-deps`, install them yourself first):

    sudo apt install build-essential cmake ninja-build pkg-config zlib1g-dev \
        qt6-base-dev libgl-dev librtlsdr-dev rtl-sdr

- `qt6-base-dev`: Qt 6 for the GUI, with its window plugins. Ubuntu 22.04's
  needs `libgl-dev` beside it: its CMake files look for OpenGL's headers,
  which it doesn't bring.
- `zlib1g-dev`: gunzipping the PPP products and the bias files (without it
  everything builds, but PPP can't read what it downloads).
- `librtlsdr-dev` and `rtl-sdr`: RTL-SDR dongles (without them, no
  `--rtlsdr`).
- Fedora: `gcc-c++ cmake ninja-build pkgconf-pkg-config zlib-devel
  qt6-qtbase-devel rtl-sdr-devel`; Arch: `base-devel cmake ninja pkgconf zlib
  qt6-base rtl-sdr`; openSUSE: `gcc-c++ cmake ninja pkg-config zlib-devel
  qt6-base-devel rtl-sdr-devel`.

Qt 6.2 or newer is needed: Ubuntu 22.04 or newer, Debian 12, Fedora 36, or
any rolling distribution.

`./install.sh --help` lists the options:

- `--prefix DIR`: into `DIR/bin` and `DIR/share` instead of `~/.local`. A
  folder you can't write to (`/usr/local`, `/opt/gnss`) is installed with
  sudo. The menu reads `~/.local/share`, `/usr/local/share` and `/usr/share`
  only: elsewhere you get the programs but no menu entry (it says so; start
  `DIR/bin/jgnss`).
- `--uninstall` (with the same `--prefix`): takes the programs, the menu
  entry and the icon out again. Your settings, state, logs and survey points
  stay (`~/.config/gnss_receiver`, `~/.cache/gnss_receiver`,
  `~/.local/share/gnss_receiver`, `~/.gnss_receiver`), and so do the daily
  RINEX and the PPP products (`~/Documents/gnss_rinex`,
  `~/Documents/gnss_products`).
- `--no-deps` (no packages installed), `--no-sdrplay` (no RSPs), `--native`
  (for this computer's CPU only), `--rtlsdr-blacklist` (RTL-SDR dongles: the
  TV driver kept off), `--sdrplay-run FILE` (SDRplay's installer).
- `--jobs N`: how many files it compiles at once. By default one for each CPU
  thread, but no more than one for each GB of memory free (the biggest take
  0.8 to 0.9 GB): 8 threads with 4.9 GB, 3.3 of it free, compile 3 at a time.
- **For a package:** `DESTDIR=STAGE ./install.sh --no-deps --prefix /usr`
  puts the files in `STAGE/usr`, the menu entry saying `/usr/bin/jgnss`.
- **A Qt of your own** (Qt's online installer, not the distribution's):
  `CMAKE_PREFIX_PATH=$HOME/Qt/6.8.0/gcc_64 ./install.sh --no-deps`; the
  installed `jgnss` keeps that folder for its libraries.

It builds in `build-install/` beside the source, so running it again builds
only what changed. Without the script, the same install is CMake's own
(`cmake --install`, which `DESTDIR` works with too), after building `src` and
`gui` as their READMEs say:

    cmake --install src/build --prefix ~/.local
    cmake --install gui/build --prefix ~/.local

## Windows

Unpack `jgnss-VERSION-windows.zip` anywhere (say `C:\gnss`) and run
`jgnss.exe` there. Nothing else in the zip needs installing.

- **RSP1A (or another RSP):** install SDRplay's API for Windows
  (`SDRplay_RSP_API-Windows-3.15.x.exe`, from <https://www.sdrplay.com/api/>).
  The receiver finds it in `C:\Program Files\SDRplay\API\x64`. SDRconnect and
  the receiver can't use the RSP at the same time: close SDRconnect first.
- **RTL-SDR dongles** aren't in the Windows build yet.
- The first time it runs, Windows' firewall may ask about network access:
  allow it on private networks (the GUI talks to the receiver on port 7790,
  and RTK fetches corrections from the NTRIP caster).

## Passwords, downloads and the NTRIP caster

- **The passwords** (LINZ's login on the Corrections page, the caster's on
  the Base station page) are kept in the GUI's settings:
  - **Windows:** in the registry, protected with Windows' own encryption for
    your account (DPAPI): another account, or the registry copied to another
    computer, can't read them (type them again there). A password an older
    version saved in plain text is protected the first time this one starts.
  - **Linux:** in `~/.config/gnss_receiver/gnss_gui.conf`, which only your
    account can read (mode 0600, set at every start). They're not in a
    keyring (libsecret): treat a copy or backup of that file as you would the
    passwords themselves.
  - They reach the receiver in its environment, never on its command line,
    and no log prints them (one typed as `--ntrip-user USER:PASSWORD` in
    More options is shown as `USER:...` in the GUI's log).
- **Downloads** run `curl` (Windows: `C:\Windows\System32\curl.exe` by its
  full path, Windows 10 1803 and later; never a `curl.exe` in the current
  folder). A file of more than 2 GB, or one that unpacks past 4 GB, isn't
  kept, nor anything that would leave the disk with less than 512 MB.
- **The NTRIP caster** (Base station page) listens on every address unless
  you pick "This computer only" or one address. **Without a password anyone
  who can reach its port takes the stream and with it the antenna's exact
  position**: the page and the log say so. Tick "Require a password" to keep
  it from starting without one. At most 32 clients connect at once, and a
  wrong password's answer is held back (1 s, doubling to 30 s).
- **The source package** has what git has committed, without the tests: `packaging/make-package.sh` refuses to make
  one with a receiver state, survey points, settings, a login or a recording
  in it, or with this computer's own antenna position or home path in any
  file.

## A Quectel LC29H instead of an SDR

An LC29H (DA) GNSS module on a USB serial adapter can be the input instead
of an SDR (Settings, Input): its own L1 and L5 measurements go through the
receiver's fixes and RTK, and its own RTK position shows beside them. It
needs an L1+L5 antenna.

- **Linux:** the adapter is `/dev/ttyUSB0` (or `/dev/ttyACM0`); to open it
  you need to be in the `dialout` group: `sudo usermod -aG dialout $USER`,
  then log out and in again.
- **Windows:** the adapter is a COM port (Device Manager, Ports). CH340 and
  CP210x adapters may need their maker's driver.
- The refresh button beside the port lists the ports there are now.

## Using it in a car

- Antenna on the roof (a metal roof is a good ground plane), the SDR and the
  laptop inside; the laptop's power from the car if you can.
- **A slower laptop: Settings, Input, Sample rate 4 MS/s.** At 8 MS/s the
  receiver needs about 3.5 cores of an 11th generation i7 (on Windows), and
  the RSP loses samples when it can't keep up; at 4 MS/s about 1 core over
  2.5 hours (1.75 in the first 5 minutes, while it searches), with the
  satellites' signals within a dB or two, and RTK as good (96 to 99% fixed
  on 2 December's night run). The receiver's log says if the RSP lost samples
  or the receiver fell behind.
- **Still too slow: leave BeiDou out** (Settings, Satellites). Its search is
  most of the CPU at the start: at 4 MS/s without it 0.6 cores of that i7 in
  the first 5 minutes, against 1.75. Leaving SBAS out saves next to nothing.
- The laptop plugged in, its power mode on best performance, and not to
  sleep when its lid's closed: on battery a laptop slows its CPU and the
  RSP loses samples, and asleep the receiver stops (it says so, and the
  GUI's receiver light goes yellow when nothing's come for 5 s).
- Settings: Positions, antenna "In a car"; Corrections, your LINZ login and
  the nearest station (a phone's hotspot is enough: about 1.5 kB/s).
- RTK fixes first when the antenna's still: park for a few minutes at the
  start, until the RTK tab says fixed. After that it stays fixed while the
  satellites stay tracked; bridges and tall trees lose them, and it goes back
  to float until it fixes again (on the simulator, driving at 12 m/s: about
  half a minute after a bridge or a short tunnel).
- If the phone's data drops out for up to a minute, RTK carries on from the
  antenna's own carrier phase and is fixed again as soon as the corrections
  are back; the NTRIP client notices a silent connection in 15 s and
  connects again.
- Float is still RTK: decimetres, against a metre or two without corrections.
  The map shows it orange (fixed green).
- Further than about 10–15 km from the station, fixes get unreliable (they
  can be confidently wrong by decimetres): trust float there, and fixes only
  near a station.
