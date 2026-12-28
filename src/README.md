# The receiver

The receiver library (`gnss/`) and the programs built on it (`app/`). Plain C++17 and CMake; [JFFT](https://github.com/jontio/JFFT) is included, and zlib and librtlsdr are used if they're there.

## Building

```
cmake -S src -B src/build -G Ninja      # or leave out -G Ninja for make
ninja -C src/build
```

- **SDRplay:** the API is loaded when it's used, on Windows; on Linux, install it before building.
- **`-DGNSS_NATIVE=ON`** builds for this computer's CPU only. There's little to gain: the hot loops are built for AVX2 as well and the best the CPU has is picked when the program runs.
- `gnss_receiver --version` says when it was built and from which commit.

## The programs

| | |
|---|---|
| `gnss_receiver` | the receiver: live, or from a recording |
| `gnss_ppp` | PPP on a day's RINEX file |
| `gnss_postproc` | positions and RTK from observation files |
| `gnss_datum` | a position from one datum to another |
| `gnss_rtcm` | what's in an RTCM 3 stream |
| `gnss_recorder` | records an SDRplay RSP to a WAV file |
| `gnss_sim` | makes GNSS signals |

Each says what it takes with `--help`.

## Recordings

```
src/build/gnss_receiver --file recording.wav --search all
src/build/gnss_receiver --file SDRuno_20201025_223133Z_1575409kHz.wav --search gps --nmea fix.nmea
src/build/gnss_receiver --raw recording.u8 --format u8 --rate 2.4e6 --upsample 3 --search all
```

16 bit stereo IQ WAV files, as SDRuno, SDRconnect and `gnss_recorder` write them, RF64 (over 4 GB) included. The centre frequency and start time come from the file or its name. SDRuno's names are in UTC; SDRconnect's and `gnss_recorder`'s are in this computer's time zone. A recording has to be over about 30 s long for positions with no other help, as that's how long the satellites take to send their ephemerides.

**A recording gives away where it was made**, to a metre or so. So do RINEX observation files, a base station's RTCM stream and NMEA logs. Think before you share one.

## `--exact` and the Octave

`--exact` runs the port as the Octave receivers in `../octave` were, block for block: the tests check that its tracking gives the same numbers to the last bit. Without it you get the realtime receiver, which shares the signal definitions but little else. `gnss/octave_compat` has Octave's own `mod`, `linspace`, `median` and `std`, so that the numbers can come out the same.

## Tests

```
src/build/gnss_tests --quick        # a few minutes
src/build/gnss_tests                # also the searches, the live path and the simulator end to end
```

Some tests need files that aren't here, and are skipped without them:

- `octave/gal/demo.wav`, one second of real signal, for the comparisons with Octave.
- `octave/gps/test/test_signal.wav`, a synthetic recording. Make it with `run_tests(true)` in `octave/gps/test`.
- `src/tests/data/linz_35s.rtcm`, 35 s of a real base station's stream.
- Some precise products and station files, looked for in `../../gnss_data`, beside the folder the repository is in.

## Where the tables came from

- **Galileo E1 codes** (`gnss/galileo_e1_codes.cpp`): made by `tools/make_galileo_e1_codes.m` from `octave/gal/GNSScodegen.m`.
- **L1C codes** (`gnss/gps_l1c_tables.cpp`): made by `tools/make_l1c_tables.py` from IS-GPS-800J's own tables.
- **EGM96** (`gnss/egm96_data.cpp`): every other point of NGA's 15 minute geoid grid, from GeographicLib's `egm96-15.pgm`, by `tools/make_egm96_data.py`.
- **NeQuick G** (`gnss/nequick_data.cpp`): the ITU-R maps and the MODIP grid of the Galileo document *Ionospheric Correction Algorithm for Galileo Single Frequency Users* (issue 1.2, annex C), made by `tools/make_nequick_data.py` from the files that come with the JRC's implementation. The model (`gnss/nequick.cpp`) is written from that document, not from the JRC's code. `tests/data/nequick_benchmark_*.txt` are its validation data (annex E).
