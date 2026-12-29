# JGNSS

A software GNSS receiver in C++, and a window to run it from. It takes the raw signal from an SDR (an SDRplay RSP or an RTL-SDR dongle) with an active L1 antenna, tracks the satellites, decodes their data and works out where the antenna is, live. With corrections from a nearby base station its positions are good to about 10 mm.

There are two main programs:

- **`gnss_receiver`** does the work, on the command line.
- **`jgnss`** is the display (Qt 6): the sky, every satellite's numbers, a map, plots, survey points and the settings. It starts and stops the receiver, and they talk over a local TCP port.

## What it does

- **Signals:** GPS L1 C/A and L1C, Galileo E1, BeiDou B1C, QZSS L1 and SBAS. Ephemerides, clocks, ionosphere and almanacs are decoded from the air, so it needs no internet connection for a position.
- **Positions:** any mix of the systems, carrier smoothed, through a navigation filter; or from code and carrier phase together.
- **RTK:** static or moving, with corrections from an NTRIP caster. It can be a base station too, with its own NTRIP caster, or send compact corrections over a low-bandwidth radio link.
- **PPP:** a day's data processed with precise orbits and clocks, which it downloads itself (`gnss_ppp`, and the PPP tab).
- **Datums:** ITRF2020 and earlier, WGS84 and plate-fixed frames anywhere, and New Zealand's NZGD2000 and NZVD2016 by LINZ's own method.
- **A Quectel LC29H** (L1 + L5) can be the input instead of an SDR.
- **Output:** NMEA, RINEX 3 and 4, RTCM 3, GPX and CSV.
- **A simulator** (`gnss_sim`) that makes GPS, Galileo and BeiDou signals, so you can try it with no antenna.

It started as a C++ port of the Octave receivers in `octave/`, which are still here and still what its tests compare it with.

## Trying it without an antenna

```
cmake -S src -B src/build -G Ninja && ninja -C src/build
cmake -S gui -B gui/build -G Ninja && ninja -C gui/build
src/build/gnss_receiver --sim --realtime --search all --gui-port 7790 &
gui/build/jgnss --connect 127.0.0.1:7790
```

## Installing

On Linux, `packaging/linux/install.sh` installs what it needs (it asks first for your password, for `apt` and the like), builds everything and puts it in `~/.local`. It needs Qt 6.2 or newer: Ubuntu 22.04, Debian 12, Fedora 36, or later. For Windows, `packaging/windows/build.sh` makes a zip in MSYS2. [packaging/INSTALL.md](packaging/INSTALL.md) has the details of both, including SDRplay's API, which you download from SDRplay.

## With an SDR

```
src/build/gnss_receiver --sdrplay --bias-t --search all --gui-port 7790     # an SDRplay RSP
src/build/gnss_receiver --rtlsdr --bias-t --search all --gui-port 7790      # an RTL-SDR dongle
```

`--bias-t` powers an active antenna through the SDR's socket: leave it off if yours is powered some other way. `gnss_receiver --help` lists every option. Or open `jgnss`, choose the input in **Settings** and press **Start receiver**.

It isn't for navigation or anything else where a wrong position could hurt someone.

## What's where

| | |
|---|---|
| `src/` | the receiver library, the command line programs and their tests ([README](src/README.md)) |
| `gui/` | `jgnss` ([README](gui/README.md)), and what it and the receiver send each other ([PROTOCOL.md](gui/PROTOCOL.md)) |
| `octave/gps`, `octave/gal` | the Octave receivers it grew from |
| `hardware/e32bridge` | an Arduino sketch that makes a LoRa board talk to Ebyte E32 radios, for the compact corrections |
| `packaging/` | installing it |
| `doc/` | the signal specifications, and where to get the rest ([README](doc/README.md)) |

The tests' positions are made-up ones or public survey marks, mostly in Auckland and Wellington.

## Licence

GPL 3.0 or later ([LICENSE](LICENSE)), except:

- `src/third_party/jfft` is [JFFT](https://github.com/jontio/JFFT), MIT.
- `gui/icons` (but not `gui/icons/app`) is KDE's Oxygen icon theme, LGPL 3.0 or later (`gui/icons/COPYING`).
- The PDFs in `doc/` are their publishers' ([doc/README.md](doc/README.md)).
- `octave/gal/GNSScodegen.m` is by Daniel Pascual, Raul Onrubia, Scott Gleason, D. Akos and others, GPL 3.0.

[packaging/NOTICE.md](packaging/NOTICE.md) credits the data it downloads and uses.
