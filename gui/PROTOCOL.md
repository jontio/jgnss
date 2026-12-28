# gnss_receiver ↔ jgnss protocol

`gnss_receiver --gui-port PORT` listens on TCP (on `127.0.0.1` unless `--gui-listen ADDR` says otherwise). Whoever connects gets one JSON object per line (UTF-8, `\n` at the end of each). It can send commands back the same way. Several clients can be connected at once. This file is the only contract between the receiver and the GUI.

- Numbers that aren't known are `null`.
- Angles are in degrees, distances in metres, times in seconds.
- Satellites are named RINEX style: `G07` (GPS), `E11` (Galileo), `C21` (BeiDou), `J03` (QZSS).
- Fields may be added; a client should ignore ones it doesn't know. `protocol` goes up if an existing field changes meaning.

## Receiver → client

### hello

Sent first, when a client connects.

```json
{"type":"hello","program":"gnss_receiver","protocol":1,"input":"SDRplay RSP1A ...","fs":8000000,"args":"--sdrplay --bias-t --search all --gui-port 7790",
 "build":"2026-11-29T01:52:10Z","git":"98bdfba-dirty"}
```

- `input`: what the samples come from.
- `fs`: the sample rate.
- `args`: the receiver's command line, without the program name.
- `build`: when it was built (UTC, ISO 8601), and `git`: the git commit it was built from (`git describe --dirty`: `-dirty` when there were changes not yet committed). Missing from receivers built before 29 November 2026.

### snapshot

Sent every second of signal (`StreamConfig::snapshot_interval`).

```json
{"type":"snapshot","t":35.00,"gps_week":2446,"gps_tow":521003.912,"utc":"2026-11-28T00:43:05.9Z","leap_seconds":18,
 "fix":{"ok":true,"lat":-36.84850012,"lon":174.76220031,"height":50.02,"height_msl":16.27,
        "vel_enu":[0.002,-0.001,0.004],"hdop":0.95,"vdop":1.40,"sigma_enu":[0.31,0.35,0.82],
        "used":{"G":6,"E":4,"C":0,"J":0},"sbas":0,"solver":"filter walk","iono":"NeQuick G",
        "first_fix":21.0,"clock_bias":-123.45,"clock_drift":0.012},
 "input":{"name":"simulator","fs":8000000,"lost":null,"behind":null},
 "sats":[{"id":"G07","sys":"G","prn":7,"state":3,"cn0":48.2,"el":79.8,"az":99.2,"used":true,"excluded":false,"masked":false,
          "doppler":-519.8,"locked_s":34.9,"pr":20360510.880,"L":106993112.442,"res":-0.01,"mp":null,"iono":3.10,"tropo":2.42,
          "loop":"bits","aided":true,"time_from_rx":false,"nav":5,"eph":"decoded","iod":48,"eph_age":2358,"health":0,"healthy":true,
          "sig":"L1C","l1c":{"state":3,"cn0":47.9,"alone":false,"pr":21456789.123,"L":-112757654.321,"doppler":-1234.5,"locked_s":512.0,"mp":0.21,"loop":"pilot","aided":false,"nav":12}}],
 "sbas":[{"prn":122,"cn0":33.1,"used":true,"el":36.1,"az":314.7}]}
```

**The top level**

| field | meaning |
|---|---|
| `t` | seconds of signal since the receiver started |
| `gps_week`, `gps_tow` | GPS time now: from the fix, else the approximate start time. 0 and `null` until known |
| `utc` | the same as UTC, ISO 8601, to 0.1 s |
| `leap_seconds` | GPS − UTC |

**`fix`**

| field | meaning |
|---|---|
| `ok` | a fix in the last 2 s. When false, the position fields are `null` |
| `lat`, `lon` | WGS84 latitude and longitude |
| `height` | above the WGS84 ellipsoid |
| `height_msl` | above sea level (EGM96) |
| `vel_enu` | east, north and up velocity (m/s) |
| `hdop`, `vdop` | dilution of precision |
| `sigma_enu` | the navigation filter's 1σ east, north and up (`null` for least squares) |
| `used` | satellites in the fix by system: `G`, `E`, `C`, and QZSS as `J` (not counted in `G`) |
| `sbas` | the SBAS satellite whose corrections are in the fix, 0 for none |
| `solver` | `filter static`, `filter walk`, `filter car`, `least squares` or `graphic` |
| `iono` | `BDGIM`, `NeQuick G`, `Klobuchar`, `Klobuchar (default)` or `none`, with `, SBAS grid` added where SBAS's grid was used |
| `first_fix` | seconds of signal to the first fix |
| `clock_bias` | c × (receiver clock − GPS time), in m |
| `clock_drift` | its rate, in m/s |

**`input`**: `name` and `fs` (the sample rate). `lost` and `behind` count the samples the SDR lost and the ones dropped because the receiver fell behind. They're `null` when the input can't tell. An RTL-SDR's `lost` is an estimate from the wall clock (librtlsdr doesn't number its samples); the hello's `fs` is its own rate (2.4 MS/s), the snapshots' the receiver's after the x3 interpolation.

**`sats`**: every satellite with a channel, one object each.

| field | meaning |
|---|---|
| `sys` | `G`, `E`, `C`, `J`, or `S` (SBAS, below) |
| `state` | 0 searching, 1 pulling in, 2 tracking but no transmission time yet, 3 tracking with its time (usable) |
| `cn0` | dB-Hz (`null` while searching) |
| `el`, `az` | from the fix, else predicted from an ephemeris or almanac and the approximate position |
| `used` | in the last fix |
| `excluded` | left out of it as an outlier |
| `masked` | below the elevation or C/N0 mask |
| `doppler` | Hz |
| `locked_s` | seconds since it locked |
| `pr` | the latest raw pseudorange, in m |
| `L` | carrier phase in cycles (RINEX's L1C/L1P) |
| `res` | its residual in the fix, in m |
| `mp` | multipath rms from code minus carrier (after 2 minutes of lock) |
| `iono`, `tropo` | the corrections applied, in m |
| `loop` | the carrier loop: `search`, `hold`, `bits` (GPS PLL), `pilot` (Galileo/BeiDou/L1C pilot PLL; on a GPS or QZSS satellite's C/A, its carrier on its L1C pilot's, `--l1c-aiding`) or `costas` |
| `aided` | the carrier follows the receiver's prediction (vector tracking) |
| `time_from_rx` | its transmission time came from the receiver's fix rather than its own data |
| `nav` | nav data decoded: GPS subframes, Galileo I/NAV pages, BeiDou B-CNAV1 frames |
| `eph` | where its ephemeris is from: `decoded`, `nav file`, `state`, or `""` for none |
| `iod` | IODE or IODnav |
| `eph_age` | seconds since its toe |
| `health` | as broadcast; 0 is healthy |
| `healthy` | whether the receiver takes the signal it tracks as healthy (Galileo's E5 bits and QZSS's L6 bit aside; a CNAV-2 ephemeris's L1C health). Missing from receivers before 30 November 2026 |
| `sig` | the signal its range in the last fix is from: `L1C/A`, `L1C` (GPS III's and QZSS's, with `--l1c auto`), `E1` or `B1C` (an LC29H's: `B1I`); `""` if it isn't in it |
| `band2` | (an LC29H's input, receivers since 3 December) its second band: `sig` (`L5`, `E5a`, `B2a`), its `cn0`, and (since 3 December's afternoon) its `pr` (m), `L` (cycles), `doppler` (Hz) and `locked_s`; `null` if there isn't one (always, with an SDR) |
| `l1c` | its L1C channel (`--l1c auto`): `state` (as `state`) and `cn0`, and `alone` for a satellite with no C/A (QZS-1R), whose row is its L1C channel's (`loop` `pilot`, `nav` CNAV-2 frames); with a C/A beside it (`alone` false), as the row's own values are its C/A's, its L1C channel's too: `pr`, `L`, `doppler`, `locked_s`, `mp`, `loop`, `aided` and `nav` (CNAV-2 frames), as the row's (the GUI's Satellites table gives its L1C a row of its own); `null` if it has none |

**SBAS satellites** are in `sats` too, as RINEX names them (`S22` for PRN 122; `sys` `S`, `prn` 122):
- **`state`:** 3 once its loop has locked (its messages decoding), 1 while pulling in.
- **`used`:** its corrections are in the fix.
- **`el`, `az`:** from where it says it is (message type 9), else where it was the last run (the state's `sbas_geo.txt`).
- **`eph`:** where that position is from: `MT9`, `state`, or `""` until one comes.
- **`nav`:** its messages decoded. **`locked_s`:** seconds it's been tracked. **`loop`:** `pll`, or `hold` while it's in a dip (its loops held until the signal's back).
- **The rest** (`pr`, `L`, `res`, `mp`, `iono`, `tropo`, `iod`, `eph_age`) are null or -1, as SBAS isn't used for ranging; `health` 0 isn't decoded; `sig` `""` and `l1c` null.

**`sbas`**: each SBAS satellite tracked, with `used` true if its corrections are in the fix, and its `el` and `az` (as in `sats`).

**`state`** (from receivers since 30 November 2026): what the receiver keeps for its next run (`--state`), as it would save it now.

```json
"state":{"dir":"/home/me/.gnss_receiver_gui/sdrplay",
         "learned":[{"key":"oscillator_offset_hz","value":741.1,"this_run":true,"week":2447,"tow":76836,"n":12},
                    {"key":"galileo_minus_gps_m","value":1.26,"this_run":false,"week":2447,"tow":70244,"n":35798}],
         "held":[{"sys":"G","eph":12,"eph_age":1240,"alm":31,"alm_age":-160000}]}
```

| Field | What it is |
|---|---|
| `dir` | the state's folder, `""` for none (`--no-state`) |
| `learned` | what it has learnt about the receiver: `key` as in the state's `last_fix.txt` (`oscillator_offset_hz`, `galileo_minus_gps_m`, `beidou_minus_gps_m`, `qzss_minus_gps_m`, `l1c_minus_ca_m`), and `lo_minus_sample_clock_hz` (the SDR's LO against its sample clock, kept with its tuning); `value` null if it isn't known yet; `this_run` true once this run has worked it out (else the state's); `week` and `tow` when it was last measured (GPS time; 0 and null if not known); `n` from how many fixes (the oscillator's: satellites); `now` (the delays) what the position filters have now while it isn't learnt this run yet, null otherwise: they work it out from the first fix, and it's learnt from 5 minutes after, once they've settled |
| `held` | each system's (`G`, `E`, `C`, `J`) satellites with an ephemeris (`eph`) and an almanac (`alm`), and the seconds since the newest one's toe (`eph_age`) and toa (`alm_age`, negative for a reference time still to come) |

**`rtk`** (only with a base: `--ntrip-client`, `--base-rtcm` or `--base-obs`): the last epoch solved against the base, about a second behind the fix (each rover epoch waits for the base's for the same second).

```json
"rtk":{"mode":"fixed","t":1234.0,"age":1.2,"current":true,"ratio":8.4,"need":3.0,"kinematic":false,"still":false,"holding":true,"float_only":false,
       "held_dd":11,"held_s":42.0,"solved":1233.0,"carried":false,"rechecking":false,"dropped":0,"known_unchecked":false,"sats":14,"dd":11,"fixed_dd":11,
       "lat":-36.566793775,"lon":174.867899992,"height":54.663,"enu":[3000.0,4000.0,-80.0],"baseline":5000.6,
       "sigma_enu":[0.004,0.004,0.010],"limit":{"km":10.0,"resume_km":9.0,"bands":1,"base_km":5.00,"too_far":false},
       "base":{"name":"AUCK00NZL0","id":0,"antenna":"TRM57971.00     NONE","lat":-36.602844000,"lon":174.834386000,"height":132.700},
       "caster":{"connected":true,"bytes":1843200,"state":"connected"},"datum":"NZGD2000",
       "epochs":1200,"fixed":950,"floated":250,"first_fix":420}
```

| Field | What it is |
|---|---|
| `mode` | `fixed` (the carrier phase ambiguities fixed to integers: about 10 to 20 mm), `float` (not yet: tenths of a metre to metres), `dgnss` (code only), `none` (none solved yet) |
| `t` | the position's time, seconds of signal (as the snapshot's `t`): the last epoch solved, carried on to the last position given out (`--fix-rate`, below; since 2 December), else that epoch's |
| `age` | seconds from the base's epoch to now (the corrections' delay, and how long since one was solved) |
| `current` | RTK's position is the one the receiver's giving out now (the NMEA's): a solution within the last 8 s, carried on. `false`: the corrections have stopped (or the carrier phase can't carry it on), the fix's position is the one given out, and this is the last RTK one, as it was: a client shouldn't show it as where the antenna is. Receivers since 3 December; a client of older ones takes `age` under 10 s |
| `ratio` | the integer fix's ratio test (the second best's distance over the best's; fixed from 3, the first fixes from 8) |
| `need` | the ratio a fix needs now: static (and kinematic while still), 5 for the first ones (the same set 3 epochs in a row; 8 on 2 December, before the code's and phase's errors were modelled, 5 until then) and then 3 once 30 fixes agree; kinematic and moving, 8 (10 until 2 December's models) until fixes are held, then 5 (receivers since 1 December; kinematic's since 2 December) null from an LC29H until its fixes are held: they also come by its phases' coherence, at ratios well under this (the GUI then shows the ratio alone) |
| `cand_na`, `cand_of`, `cand_coh`, `cand_why` | display only, a `float` epoch: the best-ratio candidate the fix's search tried, of the phase double differences there were (`cand_na` of `cand_of`), the phases' coherence around it (`cand_coh`; null when not measured), and why it didn't fix: `ratio` (below `need`), `share` (under half the phases there are, before a fix is held), `coherence` (the phases say no), `residuals` (one phase's double difference is out), `confirm` (it passed, not confirmed in enough epochs yet), `other`, or `none` (nothing to report). The ratio above is the best over all the sets the search tried, which are the full set reduced, so a high ratio on a small set may still not fix: the line says which and why. Fixed epochs: `cand_na` 0 and `cand_why` `none`. Only an SDR's receiver sends these (receivers since 5 December); an LC29H's `rtk` has none of these fields |
| `post_fail`, `post_need`, `post_n` | display only, an LC29H's (receivers since 7 December): the test its first fixes go by, the candidates' weights. `post_fail` is the chance its best candidate's integers are wrong, as the float's covariance has them (the largest set it tried this epoch, which may be the position's estimate's rather than the test's; `null` when it didn't try: too few phases, the float too far from them, or fixes already held), in exponent form (`3.12e-04`); a fix takes it at or under `post_need` (`1.00e-03`) from a set of `post_n` ambiguities or more (16), with nine tenths of the phases in the set, them coherent at its place, and two epochs the same. Missing from an SDR's `rtk` (it fixes by the ratio test: `ratio`, `need` and `cand_*`) and from older receivers |
| `kinematic` | RTK takes the antenna to be moving (`--rtk kinematic`, or `--dynamics` other than static with no `--rtk`); false: static (receivers since 1 December) |
| `still`, `holding` | kinematic: the antenna's still now (its own time differenced carrier phase says: its fixes come as static's, first ratio 5 and each with the others), and fixes are held (it can move and stay fixed while the satellites' carriers stay continuous; the first, moving, needs a ratio of 10). Receivers since 2 December |
| `float_only` | the float solution only, by choice (`--rtk-float-only`, the GUI's Corrections tab): the ambiguities are never fixed nor held, so `mode` is always `float` (receivers since 5 December) |
| `limit` | the distance guard (receivers since 8 December): RTK fixes only while the base is within `km` (`--rtk-max-km`: 10 km on one band, 15 on two by default, 30 at most), on `bands` (1: an SDR's L1, or a base without a second band; 2: an LC29H against a base that sends both); `base_km` is the base's distance it went by (km; null before a position), and `too_far` true while it's float only for it: beyond `km`, and until back within `resume_km`, so a rover along the edge doesn't flip. While `too_far`, `mode` is `float` (or `dgnss`), nothing is fixed nor held (and no BIE: `bie` false), and a fix held as the limit was crossed was dropped (not found wrong: `rechecking` and `dropped` don't count it) |
| `bie` | display only, a `float` epoch: `true`, its position is the best integer equivariant estimate (`--rtk-bie`, the GUI's Corrections tab, on by default): the integer candidates' places weighed by how likely each is, where they have nearly all the weight between them; `false`, the float filter's own (none stands out, or BIE is off). Still `float`: nothing is fixed or held by it. A `fixed` epoch has `false`. Receivers since 8 December, an SDR's and an LC29H's; missing from older ones |
| `held_dd`, `held_s` | (an SDR's RTK, receivers since 5 December) the phase double differences whose integers are held now, counted whether or not there are enough for a hold (0: none; 1 to 4 can come, a held satellite lost, but `holding` is true only from `min_fix`, 5 by default), and seconds since `holding` began (`t` less then; null while it's false) |
| `solved`, `carried` | the last epoch solved (seconds of signal: `t` is the position's, carried on from it), and none solved for over 2.5 s (they come once a second): the mode, ratio, `dd` and the rest are that epoch's, its position carried on (kinematic: by the antenna's own carrier phase; static, where it was) for up to `carry_max` (8 s by default) before `current` goes false. Normally `t` − `solved` is the base's delay, 1 to 2 s, and `carried` false |
| `rechecking`, `dropped` | a held fix was found wrong (`check_hold`: a filter that holds nothing kept fixing elsewhere) and dropped, and nothing's been held since; and how many times that's happened this run |
| `known_unchecked` | (`--rtk-known`) what's held is the known place's, and the filter that holds nothing hasn't fixed there yet: held on the place's word alone (it isn't saved again until it has) |
| `sats`, `dd`, `fixed_dd` | satellites in it, phase double differences, those fixed |
| `lat`, `lon`, `height` | the RTK position (degrees, m above the ellipsoid), in the base's datum, at `t`: the epoch solved's, carried on (kinematic: by the antenna's own carrier phase since, mm; still, past its noise) |
| `enu`, `baseline` | the antenna from the base: east, north, up and the distance, m |
| `sigma_enu` | its sigmas, m (the float filter's) |
| `base` | the base: its name (the mount point or file), its station ID (-1 not known), antenna, and its antenna's position (its antenna reference point: 1006's, or a RINEX header's mark plus its delta H) |
| `caster` | the NTRIP caster: `connected`, `bytes` received, its `state` (`connecting`, `connected`, `waiting`, `refused: trying again` (refused after it had worked: tried again at the usual 2 to 10 s for about 5 minutes), `refused: waiting 5 minutes`, `stopped`; `recorded` for a file) |
| `datum` | the datum the base's positions (so RTK's) are in, when it's known: `NZGD2000` for LINZ's casters, or `--base-datum`'s; `null` when it isn't |
| `epochs`, `fixed`, `floated`, `first_fix` | this run's: epochs solved, fixed and float, and the seconds of signal to the first fix (null: none yet) |

`held_dd` to `known_unchecked` are missing from older receivers and from an LC29H's input (its RTK says `holding` alone): a client takes them as not known. jgnss shows the state beside the mode: **held** (with the DDs and seconds; **unchecked** after it while `known_unchecked`), **not held** (fixed, its integers not constraints, with the few held if any), **re-checking**, and **carried** (from receivers since 2 December, which say `holding`, held or not held alone).

**`ext`** (only with a module as the input, `--lc29h`, receivers since 3 December): the module's own position, as its GGA and PQTMEPE say: its own RTK, with the same corrections as the receiver's.

```json
"ext":{"name":"LC29H","firmware":"LC29HDANR11A03S_RSA 2024/03/19 13:55:31","mode":"fixed","quality":4,"t":120.0,
       "lat":-36.848500000,"lon":174.762200000,"height":50.012,"height_msl":16.262,"sats":30,"hdop":0.55,"age":1.0,"station":0,
       "epe":[0.010,0.010,0.020],"d_h":0.012,"d_v":-0.004,"epochs":120,"fixed":95,"floated":20,"first_fix":24}
```

| field | |
|---|---|
| `mode`, `quality` | its solution: GGA's quality (0 none, 1 standalone, 2 DGNSS, 4 RTK fixed, 5 RTK float, 6 dead reckoning) and its name (`none`, `single`, `dgnss`, `fixed`, `float`, `dr`). `quality` 0 when its last position is over 2 s old |
| `t` | its last position's time, seconds of signal |
| `lat`, `lon`, `height`, `height_msl` | where it says it is: degrees, m above the ellipsoid (its height above sea level plus its own geoid's separation) and above sea level; RTK's in the base's datum |
| `sats`, `hdop`, `age`, `station` | GGA's: satellites used, HDOP, its corrections' age (s) and their base's ID |
| `epe` | its PQTMEPE: its own error estimate north, east and down, m (null if it doesn't send it) |
| `d_h`, `d_v` | the last second both it and the receiver's own RTK were fixed: its position from the receiver's, horizontally and up, m (null: not yet) |
| `epochs`, `fixed`, `floated`, `first_fix` | this run's: its positions, RTK fixed and float, and the seconds of signal to its first fix |

**`nmea_tcp`** (only with `--nmea-tcp`, receivers since 8 December): its NMEA over TCP server, which a phone's GIS app (QField) takes the positions from.

```json
"nmea_tcp":{"listen":"127.0.0.1","port":10110,"clients":1,"served":3,"dropped":0}
```

| field | |
|---|---|
| `listen`, `port` | where it listens: `127.0.0.1` this computer only, `*` every address, or one of this computer's |
| `clients` | connected now (8 at most) |
| `served`, `dropped` | this run's: connections taken, and those dropped for falling behind (64 kB behind, or nothing taken for 30 s while sentences waited) |

jgnss shows a light for it in the status bar while it's there: **NMEA** (off, no app connected) or **NMEA: 2** (green, two connected), its tooltip the address and this run's counts.

**`ntrip_caster`** (only with `--ntrip-caster`, receivers since 10 December): its own NTRIP caster's mount points and their clients; with `--ntrip-relay-mount`, the corrections it passes on and where from.

```json
"ntrip_caster":{"port":2101,"mounts":[{"name":"GNSS","clients":1,"served":3},
                {"name":"AUCK00NZL0","clients":2,"served":2,
                 "relay":{"from":"positionz-rt.linz.govt.nz:2101/AUCK00NZL0","connected":true,"bytes":1843200,"state":"connected","frames":24310}}]}
```

| field | |
|---|---|
| `port` | the port it listens on |
| `mounts` | its mount points, its own (`--ntrip-mount`, the receiver's own observations) first: each one's `name`, `clients` streaming now and streams `served` this run |
| `relay` | on the relay's mount point only (`--ntrip-relay-mount`): the caster it passes on (`from`, HOST:PORT/MOUNT; never its login), its NTRIP client's `connected`, `bytes` received and `state` (as `rtk`'s `caster`), and the RTCM `frames` passed on |

jgnss shows it at the top of the RTK tab, with RTK on or off (a base passing corrections on has RTK off): each mount point's clients, the relay's marked "passed on", and the relay's caster and frames.

**`radio_out`** and **`radio_in`** (only with `--compact-out` or `--compact-in`, receivers since 10 December): the compact radio link ([COMPACT.md](COMPACT.md)), a base sending its corrections to a one-way radio and a rover taking them.

```json
"radio_out":{"link":"serial:/dev/ttyUSB0@9600","state":"sending","rate":26.2,"packet":0,"every":15,"whole":true,"fits":true,"refresh":15,
             "bytes_per_s":24.8,"packets":482,"bytes":29410,"epochs_in":1187,"epochs_sent":79,"queued":0,"dropped":0,"clients":-1,"source":"base"}
"radio_in":{"link":"serial:COM5@9600","state":"listening","connected":true,"bytes":29410,"packets":482,"lost":3,"bad_crc":1,
            "age":0.8,"joined":true,"every":15,"epochs":78,"partial":2,"cells_pct":98.7}
```

| field | |
|---|---|
| `link` | as given: `serial:PORT@BAUD`, `tcp:...`, `udp:...`, `file:...` |
| `state` | the link's: `sending`, `listening`, `connected`, `the port can't be written: trying again` ... |
| `rate`, `packet` | (out) the link's capacity set, bytes a second (0 none), and the packet size set (0 automatic) |
| `every`, `whole`, `refresh`, `fits` | (out) an epoch every this many seconds now, each sent whole (a slow link) or not, every satellite refreshed within `refresh` s, and false if even that is more than the link carries |
| `bytes_per_s`, `packets`, `bytes`, `queued`, `dropped` | (out) sent over the last minute or so; this run's; waiting for the link; packets dropped having waited 30 s for it (no use to a rover then) |
| `epochs_in`, `epochs_sent` | (out) the base's epochs, and those sent |
| `clients` | (out, `tcp::PORT` only) connected now; -1 otherwise |
| `source`, `from`, `signals` | (out, receivers since 11 December) what's sent: `base`, this receiver's own base station's measurements, or `corrections`, its NTRIP client's (`--compact-from corrections`), then with `from`, the client's mount point (`AUCK00NZL0`), and `signals`, `rover` or `all` (`--compact-signals`). Older receivers: no `source`, their own base's |
| `connected`, `age` | (in) the port open (a TCP connection made); seconds since the last packet (-1 none yet) |
| `packets`, `lost`, `bad_crc` | (in) packets decoded, lost (by their sequence numbers), and candidates whose CRC failed |
| `joined` | (in) the base's configuration, roster, position (1005/1006) and a whole epoch decoded: usable |
| `every`, `epochs`, `partial`, `cells_pct` | (in) the base's epoch interval as it comes; epochs given to RTK, those with cells missing (after a loss); cells decoded of those sent (%) |

jgnss shows them at the top of the RTK tab: what's sent, and what's heard (packets, losses, the last one's age, joined).

### RTCM 1029: a base's datum

Not this protocol's, but the receiver's own RTCM (`--ntrip-caster`, `--rtcm`), which its rovers read: an RTCM 1029 (Unicode text string) with the text `datum NAME`, NAME a datum gnss/datums.h's catalogue knows (`NZGD2000`, `ITRF2020`, `WGS84` ...: `gnss_datum --list`), says the datum the base's positions (1005/1006) are in. A base sends it with `--base-datum-out NAME` (or `WGS84` for a position it surveyed itself) every 30 s and to each caster client first as it connects; the relay (`--ntrip-relay-mount`) sends one to each client first, the datum the relaying receiver knows its caster's to be in (LINZ's: NZGD2000; else `--base-datum`'s), unless that caster sends its own `datum` 1029, which is passed on as it came and none added. A rover running this receiver takes it as its base's datum (RTK's `datum` above) unless `--base-datum` says otherwise; LINZ's casters, which send none, are NZGD2000 by their address. Any other 1029 text is left alone; a NAME the catalogue doesn't know is said once in the log and left.

### fix

With `--fix-rate` over 1 (receivers since 2 December), each position given out between the snapshots: that many a second, on the receiver clock's whole 1/rate s. The snapshot's times and `fix` object, and `rtk` (with a base) with its solution's fields alone (`mode` to `sigma_enu`, with `held_dd` to `known_unchecked` where the snapshot has them, and `datum`): no satellites, base, caster or state. A client shows it over the last snapshot (jgnss: the map's latest position, the Navigate and RTK tabs, the status bar's position, a point being marked; the map's track and statistics take a point a second at most, the Navigate tab's arrivals step once a second).

```json
{"type":"fix","t":35.30,"gps_week":2446,"gps_tow":521004.212,"utc":"2026-11-28T00:43:06.2Z","leap_seconds":18,
 "fix":{"ok":true,"lat":-36.84850020,"lon":174.76220019,"height":50.01,"height_msl":16.26,"vel_enu":[0.412,1.093,0.004],"hdop":0.71,"vdop":1.12,
        "sigma_enu":[0.31,0.33,0.61],"used":{"G":9,"E":7,"C":8,"J":1},"sbas":0,"solver":"filter walk","iono":"bdgim","first_fix":27.6,"clock_bias":-1813.33,"clock_drift":-171.402},
 "rtk":{"mode":"fixed","t":35.30,"age":1.6,"current":true,"ratio":41.2,"need":5.0,"kinematic":true,"still":false,"holding":true,"sats":21,"dd":17,"fixed_dd":17,
        "lat":-36.848500173,"lon":174.762200211,"height":49.994,"enu":[2981.233,-3990.442,-80.126],"baseline":4981.7,"sigma_enu":[0.004,0.005,0.011],"datum":"NZGD2000"}}
```

RTK's position is its last epoch solved (the base's come once a second, a second or so late) carried on to `t`: kinematic, by the antenna's own carrier phase since (time differenced: mm); still, only once that's moved past its own noise (three sigma: about 5 mm across; one that's just started moving is still until the next epoch's solved); static, where it was. `age` grows with it. With no solution in the last 8 s (5 until 3 December), or the carrier phase unable to say, `rtk` is as it was (its `t` older, `age` its age now, `current` false): the fix's is the position then.

### log

Each message the receiver prints (`t` is the last snapshot's).

```json
{"type":"log","t":21.30,"text":"G07 ephemeris IODE 48 toe Sun 21:59:44"}
```

### pong

The answer to `ping`.

```json
{"type":"pong"}
```

## Client → receiver

| command | what it does |
|---|---|
| `{"cmd":"stop"}` | stops the receiver as Ctrl-C does: it finishes, prints its summary and exits |
| `{"cmd":"ping"}` | the receiver answers `pong` |

Commands to change settings while running come with the GUI's settings window.
