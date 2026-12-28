# Legacy GPS receiver in Octave

This is the receiver from the writeup *Legacy GPS receiver in Matlab* (not included here), assembled into a program that runs in Octave. It's tested in Octave 6.4 only; it should mostly run in Matlab, but that hasn't been tried. It takes an IQ WAV recording of the L1 band from an SDR and does the following:

1. Finds the satellites with the 2D FFT search.
2. Tracks the carrier and PRN, with carrier aiding.
3. Bit-syncs, then decodes the TLM and HOW words to get the time of week.
4. Resolves the PRN NCO's 1-second ambiguity to get each satellite's transmission time.
5. With a RINEX nav file, applies the clock, relativistic, TGD, Sagnac and Klobuchar corrections and computes least-squares position solutions at 67 Hz.

## Running it

From this folder, in Octave:

```
gps_receiver
```

Edit the settings at the top of `gps_receiver.m` first. The defaults track the GPS satellites in `../gal/demo.wav`, a 1 second recording that isn't included here: put one of your own there or change `cfg.filename`. One second shows tracking only. A subframe (and with it the time) takes 6 seconds to arrive, so position solutions need a recording of at least 7–12 seconds, plus a RINEX nav file for that day:

```
cfg.filename='/path/to/SDRuno_20201025_223133Z_1575409kHz.wav';
cfg.svs=[7 8 30 28];              %or cfg.search_for_detectable=true
cfg.rinex_nav_filename='brdc2990.20n';
cfg.reference_lla=[lat lon height];   %optional, e.g. from Google Earth
```

Recordings are read one block at a time, so their length isn't limited by memory any more.

Needs the Octave `signal` package for `butter` (`pkg install -forge signal`, or `sudo apt install octave-signal` on Ubuntu/WSL). Nothing else is needed: no symbolic, communications or mapping packages.

### Nav files

`brdcDDD0.YYn` (RINEX 2.11) or `BRDC00IGS_R_YYYYDDD0000_01D_MN.rnx` (RINEX 3) for the day of year of the recording. Both formats are read. They're available from https://cddis.nasa.gov/archive/gnss/data/daily/ (free Earthdata account) or https://igs.bkg.bund.de/root_ftp/IGS/BRDC/. Files ending in `.Z` or `.gz` can be uncompressed with `gzip -d`.

The GPS week isn't in the subframes that get decoded. It's taken from `cfg.gps_week`, or else from the date in an SDRuno filename, or else from the nav file.

## Files

| File | Writeup section |
|---|---|
| `gps_receiver.m` | Settings. Run this |
| `run_gps_receiver.m` | Runs everything below, prints results and makes the plots |
| `find_detectable_svs.m` | What satellites are detectable? |
| `search_2d_for_prn_class.m` | 2D coarse search / Matlab classes |
| `track_sv.m` | The main tracking loop: tracking, PRN tracking again, ambiguity resolution |
| `prn_block_nco_class.m` | PRN NCO class |
| `integrate_and_dump_class.m` | Integrate and dump class |
| `agc_class.m` | AGC class |
| `carrier_point_bpsk_phase_tracker_class.m` | Carrier tracking class |
| `bit_sync_class.m` | Bit synchronization |
| `ca_nav_decoder_class.m` | Word alignment and subframe decoding |
| `paritycheck.m` | Parity check |
| `satposcalulator_class.m` | Rinex, SP3, ephemerides and satellite positions; Corrections |
| `solve_positions.m` | Position solutions; Ionospheric correction |
| `read_rinex_nav.m` | Replaces Meysam Mahooti's `read_rinex_nav`, `parsef` and `cal2gpstime` |
| `klobuchar.m` | Replaces Meysam Mahooti's `klobuchar` |
| `cacode.m` | Replaces Dan Boschen's `cacode` (same interface) |
| `wav_iq_reader_class.m` | New: reads one block of the WAV at a time |
| `ecef_to_lla.m`, `lla_to_ecef.m`, `ecef_to_enu.m`, `ecef_to_aer.m` | Replace the Mapping Toolbox `ecef2lla`, `ecef2ned`, `ecef2aer` and `wgs84Ellipsoid` |
| `gps_time_from_calendar.m`, `gps_tow_to_str.m`, `heaviside_bit.m` | Small helpers (see below) |

## Differences from the writeup

**One bug fix: the transmission time was 1 ms early.** When a subframe is found, the writeup sets
`prn_nco.phase=mod(prn_nco.phase,1023)+1023*bit_sync.prn_numbers(end)`.
Every tracking output is the dump of a PRN that has already finished, so `prn_numbers(end)` is the last *finished* PRN, and at the end of the block the NCO is already in the next one. In `track_sv.m` it's now `+1023*(bit_sync.prn_numbers(end)+1)`. On the synthetic test signal this took the t_s error from 1 ms to a few ns for every satellite. Because the error was the same for all satellites, most of it went into the clock bias. That's why the 2020 solutions still looked good. It did put every satellite about 3.9 m along its orbit, though.

**Changes for Octave (and for not needing toolboxes):**
- `heaviside(x)` with `sympref('HeavisideAtOrigin',1)` → `heaviside_bit(x)` (no symbolic package needed)
- `datestr(datetime(tow,'ConvertFrom','epochtime',...))` → `gps_tow_to_str(tow)`, because Octave has no `datetime`
- `bi2de` in `paritycheck.m` → plain arithmetic (no communications package)
- `cacode`, `read_rinex_nav` and `klobuchar` were rewritten from IS-GPS-200 and the RINEX specs, because the originals aren't in this folder. `cacode` matches `GNSScodegen` for all 32 PRNs. Satellite positions match the writeup's SV7 example to 2e-8 m (0.401 m from SP3).

**Small additions:**
- `satposcalulator_class` includes the `af2` term (as in the corrections section). Each correction can be switched off from `gps_receiver.m`, to reproduce the "position solution accuracy without corrections" table.
- The ephemeris age check in `getpos` takes the week into account.
- For the Klobuchar correction, the approximate receiver position comes from solving that epoch without it first.
- On re-lock, the carrier tracker and carrier phase are reset (from `gal_test.m`).
- The tracking gains are the ones from `gal_test.m`.
- `find_detectable_svs` uses the outlier rule from `gal_test.m` (more than 3 scaled MADs above the median) and its 5-PRN × 6-block search. On `demo.wav` this finds exactly the nine GPS satellites in 1.75 minutes. The writeup's rule (max of the 16 weakest plus 3 std) with 20 × 4 blocks took 11.6 minutes and also let through 3 noise-level PRNs. The writeup's 20 × 4 setting is still available via `cfg.search_prns_per_correlation` and `cfg.search_number_of_blocks`.

## Tests

```
cd test
run_tests          % quick tests, about 10 seconds
run_tests(true)    % also makes a synthetic recording and runs the whole receiver on it
```

`run_tests(true)` runs `make_test_signal.m`, which writes a 7.5 s, 8 MS/s recording (about 240 MB, a few minutes to make) of six satellites. They're built from the writeup's SV7 ephemeris with their orbits shifted around the sky over Auckland, and each has its own clock offset, TGD and C/N0. The recording includes:
- nav subframes encoded straight from the IS-GPS-200 parity equations
- light travel time with earth rotation
- the satellite clock offset, with relativistic and TGD terms
- Klobuchar ionospheric delay
- Doppler and the 11 kHz SDRuno tuning offset

It comes with a matching RINEX file, and the truth as `test_signal_truth.mat` and `test_signal_truth.csv` (the C++ tests in `src/` read the CSV). The receiver should find TOW 81006 on every satellite, get transmission times right to within about 10 ns, and land within a couple of metres of the true position.
