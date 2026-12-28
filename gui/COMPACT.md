# The compact correction stream (version 1)

Our base station's RTCM 3 corrections, compact and lossless, for slow one-way radio links: LoRa modules that show up as USB serial ports and broadcast whatever is written to them to every module listening. There's no return channel and no acknowledgement; whole radio packets are lost now and then.

- **Lossless.** A rover gets back exactly the integers the base sent in its MSM4 or MSM7 messages: code, phase, lock time, half-cycle flag, C/N0, and MSM7's rates. When every packet arrives, the rebuilt MSM messages are byte for byte the base's. Nothing is thinned or rounded.
- **One stream:** our own base station as Settings, Base station configures it (the SDR base or the LC29H base): the same data as the caster's own mount point; or (`--compact-from corrections`, below) the corrections the receiver is connected to, LINZ's AUCK00NZL0 say.
- Code: `src/gnss/compact.{h,cpp}` (the format), `src/gnss/compact_link.{h,cpp}` (serial, TCP, UDP and file links, pacing), `src/gnss/compact_tables.cpp` (the coder's trained tables), `src/tools/gnss_compact.cpp` (encode, decode, measure, train).

## Using it

**Base:** `gnss_receiver ... --compact-out serial:PORT[@BAUD] --compact-rate R`
- `PORT`: `/dev/ttyUSB0` or `COM5`; `BAUD` is the module's UART speed (9600 if not given), not its air rate.
- `R`: the link's capacity in bytes a second, or a preset: `air-0.3k`, `air-1.2k`, `air-2.4k`, `air-4.8k`, `air-9.6k`, `air-19.2k` (Ebyte-style modules' air rates), `sf12-125` ... `sf7-125` (LoRa at 125 kHz). A preset is taken as 70% of the air rate over 8 (each radio packet's preamble, header and gaps).
- `--compact-packet B` (bytes a packet at most, 48..261; default about 3 s of the link, 64..200), `--compact-every N` (an epoch every N s; default the fewest that fit), `--compact-eph on|off` (the ephemerides, at the lowest priority; default on), `--compact-whole` (every epoch sent whole, every N s the fewest that fit: for a link that loses many packets; see Losses below).
- For tests: `tcp::PORT` (listen, every client gets it), `tcp:HOST:PORT`, `udp:HOST:PORT`, `file:PATH`.

**Rover:** `gnss_receiver ... --compact-in serial:PORT[@BAUD]` (or `tcp:HOST:PORT`, `udp::PORT`, `file:PATH`). The decoded RTCM goes into the same path as an NTRIP caster's (RtcmToBase), so RTK is unchanged, and to an LC29H module's own RTK too. A rover epoch with no base epoch at its time (a base every N s, or a lost packet) is paired with the base's last epoch up to 30 s older. That hold is only on with `--compact-in`.

**The corrections it's connected to** (11 December; `--compact-from corrections`): the NTRIP client's stream (`--ntrip-client`, LINZ's AUCK00NZL0 say) goes to the radio instead of our own base's, with RTK here or without it (`--ntrip-relay-only`: the PC only passes them on), and no base of its own (`--ntrip-caster`, `--base`) needed. `src/gnss/compact_upstream.cpp` (CompactUpstream) makes it ready for the encoder:
- the caster's MSM4 or MSM7 of GPS, Galileo, QZSS and BeiDou: each epoch's messages put together (its multiple message bit, or the next epoch's time: LINZ splits BeiDou over two) and written again by `compact_write_msm`, each system split so no message has more than 64 cells. Every cell kept is exactly the caster's integers, and the encoder's own check rebuilds every epoch byte for byte (0 fallbacks on kin1's 20 minutes);
- `--compact-signals rover` (the default): each satellite's best of each kind our RTK reads (RtcmEpochs' ranks: GPS and QZSS L1 C/A, L1C and L5, Galileo E1 and E5a, BeiDou B1I, B1C and B2a, so an SDR rover or an LC29H); `all`: every signal;
- GLONASS (108x, 1020, 1230), 1013, other MSMs and any other message left out; 1005/1006, 1033 and the ephemerides 1019, 1042, 1044, 1046 (with `--compact-eph on`) as they came; the station ID the caster's;
- the datum: the caster's own 1029 "datum NAME" if it sends one, else the relay's rule (NZGD2000 for a linz.govt.nz caster, else `--base-datum`'s), a 1029 with the caster's station every 30 s. LINZ sends none, so its rovers are told NZGD2000.

The stream is the caster's data: its terms of use apply. Not with `--ntrip-gga` (a network's virtual station is made for one receiver's position). The log says where it comes from ("compact corrections (lossless) from the NTRIP client's AUCK00NZL0 (rover signals) to serial:/dev/ttyUSB0@57600 ..."), and after 10 epochs which signals go and which are left out; the status's `radio_out` has `"source":"corrections"`, `"from"` and `"signals"`.

Measured on a LINZ station's stream (kin1, 20 minutes, MSM4, 75 cells an epoch of 143 outside GLONASS for the rover's signals; `gnss_compact measure --relay rover|all`; 0 wrong values in every run):

| link | rover signals | all signals |
|---|---|---|
| unlimited / 4.8 kbit/s and up | 226.1 B/s, 1 s | 390.9 B/s, 1 s |
| air-2.4k (210 B/s) | 164.4 B/s, every 2 s | 193.4 B/s, whole every 6 s |
| air-1.2k (105 B/s) | 97.5 B/s, whole every 6 s | 103.7 B/s, whole every 12 s |
| 100 B/s (a SiK radio at about 2 kbit/s over the air) | 91.8 B/s, whole every 10 s | 95.4 B/s, whole every 15 s |

For comparison, the station's own RTCM: 1395 B/s. Joins 8-12 s mean, 20 s at worst. kin1's RTK (the gate's gnss_postproc command) against the rover's signals decoded: at 1 Hz the CSV is byte-identical to the original kin1.rtcm's (64.4% fixed, first fix 422 s); at air-2.4k (with `--base-hold 30 --base-latency 2`) 64.8%, 418 s; at 100 B/s (latency 4 s) 63.4%, 435 s; the fixed positions within 2 mm of the original's.

GUI: Settings, Base station, Radio, Send: "This receiver's measurements (our base station)" or "The corrections it's connected to: AUCK00NZL0" (Settings, Corrections' caster, its login; with RTK off the receiver connects for the radio alone), and "All the caster's signals" for `--compact-signals all`.

**GUI:** Settings, Base station: Radio, "Send corrections to a radio (compact, lossless)": the serial port (Find devices lists the ports, only when clicked), the baud rate, the link's capacity (a preset or bytes a second), the ephemerides, "Every epoch whole" (`--compact-whole`), and a line with what this base needs against what the link carries. Settings, Corrections: "From our base's radio (compact)", its port and baud rate. The RTK tab's top line says what's sent and what's heard (`radio_out`, `radio_in` in PROTOCOL.md).

## What it costs (measured, MSM4 unless said)

`gnss_compact measure` on recordings that the tables weren't trained on: kin1 (our SDR receiver's 20 minutes as our SDR base would send them, 30 cells an epoch) and roof1 (our LC29H base, 30 minutes, 62 cells). 0 wrong values in every run.

| link | SDR base | LC29H base | SDR, MSM7 | LC29H, MSM7 |
|---|---|---|---|---|
| unlimited / 4.8 kbit/s and up | 118.5 B/s, 1 s | 226.6 B/s, 1 s | 227.0 B/s, 1 s | 446.2 B/s, 1 s |
| air-2.4k (210 B/s) | 118.5 B/s, 1 s | 153.1 B/s, whole every 3 s | 156.3, whole every 3 s | 164.6, whole every 5 s |
| sf9-125 (154 B/s) | 118.8, 1 s | 118.1, whole every 4 s | 125.1, whole every 4 s | 136.4, whole every 6 s |
| air-1.2k (105 B/s) | 91.8, whole every 3 s | 95.5, whole every 5 s | 93.4, whole every 6 s | 89.8, whole every 10 s |
| sf10-125 (85 B/s) | 72.9, whole every 4 s | 78.8, whole every 6 s | 73.1, whole every 10 s | 79.2, whole every 10 s |
| sf11-125 (47 B/s) | 41.9, whole every 10 s | 43.1, whole every 12 s | 44.1, whole every 12 s | 45.4, whole every 20 s |
| air-0.3k (26 B/s) | 24.8, whole every 15 s | 24.2, whole every 30 s | 23.7, whole every 30 s | doesn't fit |

For comparison, the same base's RTCM: SDR 385 B/s (MSM 358), LC29H 606 B/s (MSM 566).

- **Join** (a rover switched on mid-stream, until it has the base's position and a whole epoch): 9-10 s mean, 12 s at worst at 1 Hz; about one epoch interval plus 5-20 s on slower links: 34 s mean, 61 s at worst at 300 bit/s (SDR, every 15 s); 33 / 41 s (LC29H, every 30 s).
- **Losses.** Whole epochs (slow links): a lost packet costs its own part of its epoch, nothing more. At 5% of radio packets lost, 95% of cells come through, every cell back at the next epoch. At 1 Hz the chain of differences means a lost packet costs its cells until each satellite's refresh (within 10 s); with the decoder giving out only epochs with 90% of their cells and the rover holding the last one, kin1's RTK at 5% loss was as without loss.
- **Losses, with garbage and bytes in pieces** (`gnss_compact measure --loss P --garbage 0.05 --split --min-cells 0.9`; epochs given out, cells of those sent, a cell's gap mean and worst, joins; 0 wrong values in every run):

| base, link | 1% lost | 5% | 10% | 20% |
|---|---|---|---|---|
| SDR, 1 s (chained) | 95% epochs, gap 9 / 11 s | 70%, 11 / 23 s | 45%, 14 / 56 s | 20%, 23 / 103 s |
| SDR, air-1.2k (whole every 3 s) | 100%, 3 / 3 s | 99%, 3 / 6 s | 98%, 3 / 6 s | 91%, 4 / 9 s |
| SDR, air-0.3k (whole every 15 s) | 100%, 15 / 15 s | 100%, 16 / 30 s | 100%, 15 / 30 s | 98%, 17 / 48 s |
| LC29H, 1 s (chained) | 94%, 7 / 9 s | 68%, 9 / 24 s | 49%, 11 / 37 s | 21%, 22 / 101 s |
| LC29H, air-1.2k (whole every 5 s) | 100%, 5 / 5 s | 100%, 5 / 5 s | 100%, 5 / 10 s | 97%, 6 / 25 s |
| LC29H, air-0.3k (whole every 30 s) | 100%, 30 / 30 s | 98%, 31 / 60 s | 100%, 32 / 120 s | 100%, 32 / 60 s |

  Joins (mean / worst): SDR 9 / 10 s at 1 s with 1% lost, 14 / 25 s at 5%, 41 / 74 s at 20%; whole every 3 s 6-11 s; every 15 s 42-64 s (144 s worst at 20%). LC29H 9 / 9 s at 1 s, whole every 5 s 9-13 s, every 30 s 30-131 s.

  Chained epochs a second suit a link that seldom loses; one that often does is better set to whole epochs (`--compact-whole`, Every epoch whole), which on a fast link costs about twice the bytes.
- **RTK, kin1** (the gate's gnss_postproc command), LINZ's stream thinned to the SDR rover's set, then through the compact stream:
  - 1 Hz, no loss: the RTK CSV is **byte-identical** to the original kin1.rtcm's (64.4% fixed, first fix 422 s).
  - 1 Hz, 5% of packets lost, the hold (15 s): 65.7% fixed, first fix 420 s, within 1 mm.
  - 1.2 kbit/s (whole epochs every ~3-4 s), 5% lost, the hold: 63.0% fixed, first fix 423 s.
  - 300 bit/s (whole epochs every 15 s), the hold: 63.9% fixed, first fix 434 s, within 1 mm; with 5% lost, 64.0%, 433 s. With 20% lost: 54.8%, 501 s, within 10 mm.
  - 1 Hz with 20% lost: 65.0% of the epochs it could solve, but the first fix 573 s: chained 1 Hz is weak at heavy loss. A link that loses much should be set slower (whole epochs).
- **RTK with the link's latency** (`gnss_postproc --base-hold 30 --base-latency L`: each rover epoch paired with the base's last epoch L s or more before it, L the link's queue measured above):
  - 1 Hz, L 1 s: 64.5% fixed, first fix 421 s (64.4%, 422 s with none);
  - 1.2 kbit/s, L 2 or 4 s: 64.9%, 417 s; with 5% lost and L 3 s: 62.8%, 417 s;
  - 300 bit/s (whole every 15 s), L 8 s (the median): 51.5%, first fix 140 s; L 17 s (95%): 45.2%, 656 s; with 5% lost and L 8 s: 66.3%, 140 s. The fixed positions (their medians) within 2 mm of the full stream's horizontally and 6 mm vertically.
  At 300 bit/s the base's epochs are 8-32 s old when used: fewer fixes, as RTK holds a base epoch 30 s at most.
- **RTK, the LC29H rover** (the gate's 4-minute replay, cold) against LINZ thinned to its two bands, read by gnss_receiver itself (`--compact-in file:`): 232 epochs, 85.3% fixed, against 233 and 85.0% for the same RTCM: the same fixes. (Its first try, before the slow lane sent the ephemerides in packets of their own on a fast link, had 79.7%: a cold LC29H rover wants them early, as the research found.)
- **The live path**, two gnss_receiver processes (our LC29H base and a rover, the same recording at real time, a zero baseline):
  - over TCP at air-2.4k: whole epochs every 2 s, 0 lost, 100% of cells, joined; the rover's RTK 222 epochs, 91.4% fixed, first fix 40 s, at the base's position;
  - through two pseudo terminals (`serial:`), bridged with 5% of the base's writes lost, at air-1.2k: whole epochs every 4 s, 9 packets of 162 lost, 0 bad CRC, joined; the rover's RTK 220 epochs, 91.4% fixed, first fix 42 s, the base's epochs 0-14 s old when used.
- **Latency** (the link's queue, `gnss_compact measure` with a capacity): a packet goes out 2-3 s after it's made at 1.2 kbit/s (5-10 s at worst), 8-11 s at 300 bit/s (17-23 s for 95%, an epoch being 10-19 s of air there): at 300 bit/s a rover's base epoch is up to about 30 s old, the most it holds. An LC29H base at 300 bit/s (whole every 30 s) is past that much of the time: sf11 (47 B/s) or better suits it.

## The format

### Framing (a byte stream that loses bytes)

A packet: `0xC3`, the body's length `L` (1 byte, 2..255), the body (`L` bytes), and a CRC-24Q (RTCM's, 3 bytes, most significant first) of the length byte and the body. `0xC3` is version 1's sync byte: a later version gets another.

The decoder looks for `0xC3`, reads the length, checks the CRC; on a mismatch it goes on from the byte after the sync byte, so garbage, splices and lost bytes cost only the packets they touch.

The body's first byte is the coder's table id (2 bits, the high ones: 0 flat, 1 the trained table) and a sequence number (6 bits, each packet one more: the losses counted). The rest is range coded.

### The coder

LZMA's binary range coder: 11-bit probabilities, each moved 1/32 of the way after each bit; each packet starts from the table's probabilities, so a lost packet never upsets another's coding. The encoder leaves off its output's first byte (always 0) and its last zero bytes; the decoder reads zeros past the end.

A value `v` (field `f`, context `c`): zigzagged (`u = 2v` or `-2v-1`), its bit length `t` (0..64) sent in unary (bit `i` "longer than `i`" with probability `[f][c][min(i,65)]`), then if `t>1` the bit under the leading one with probability `m[f][c][t]` and the `t-2` bits below it direct (probability ½). A flag: one bit with probability `g[f][c]`. Raw bits: direct.

The tables (`compact_tables.cpp`): triples of a probability's index and value, the rest ½. Index `((f*8+c)*66+i)` for the unary bits, `32*8*66` plus that for the top bits, `2*32*8*66 + f*8+c` for the flags. Fields and flags are numbered as `compact.cpp`'s `Field` and `Flag`. Table 1 was trained (`gnss_compact train`) on kin2 (our SDR receiver, 2 h), rtk1 (a LINZ station's stream, 1 h, thinned to the SDR set and the LC29H set) and roof2 (our LC29H base, 37 min), MSM4 and MSM7, at 1 s, 5 s and whole every 15 s; never on the recordings measured above. A table changes the size only: decoding is exact with any table.

### The payload

In order (`code_packet` in compact.cpp):

1. flag *has an epoch part*.
2. If so, its header: MSM7 (1 raw bit); the stream's tag (8 raw bits: random at the base's start, changed with its configuration); the roster's generation (8 raw bits); the epoch's GPS time of week, seconds (20 raw bits) and milliseconds (value); the time since the epoch before it in the stream, seconds and milliseconds (values; 0: none, nothing may refer back).
3. **The slow lane:** a count of fragments, then each: its object type (0 configuration, 1 roster, 2 an RTCM message, 3 an epoch's MSMs sent as they came); for type 2, the message type (12 raw bits) and a key (its satellite for an ephemeris, else 0); flag *whole*; if not whole, a version (16 raw bits, the CRC-16/CCITT of the object), the object's length and this fragment's offset; its length; its bytes (8 raw bits each). An object in parts is put together and used once complete with its CRC-16 right.
4. If there's an epoch part:
   - flag *the whole epoch in this packet*; flag *every satellite refreshed* (an epoch sent whole); if not the whole epoch: the part's index, the parts' count less one, its first roster satellite and how many;
   - flag *the roster's change*: if so, the generation it's against (8 raw bits), the count of changes, each a satellite (system 2 raw bits, satellite number less one 6 raw bits) and its signals (a count, then each signal number less one, 5 raw bits; none: gone);
   - the common term (the base's clock in the phases' third differences);
   - each roster satellite in the part: flag *there*; if so, flag *refreshed* (unless every satellite is); if the roster has more than one signal for it, a flag *there* for each; then each cell (below); then its rough range against its first code's (`round(P/2^k)`), or 18 raw bits if no cell has a code; for MSM7, its extended information and its rough rate against its first rate's (`round(D/10000)`), or a flag and 14 raw bits.

A cell: its validity (code, phase, rate there: bits against all there); unless refreshed and if it has a phase, its *kind*; side information; code and phase in the kind's order; the rate (MSM7).

| kind | phase predicted from | code | side information (lock, half, C/N0) |
|---|---|---|---|
| F3 | `3F1 - 3F2 + F3 + common` (its last three epochs, each `dt` apart) | after the phase: its mode, then (chained) `P1 + round((F-F1)/k)`, k 32 MSM4 / 4 MSM7 | changes from the last epoch (MSM7's lock against its time moved on by `dt`) |
| F2 | `2F1 - F2` | as F3 | changes |
| F1 | `F1 + k(P - P1)` | first: its mode, then `P - P1` | changes |
| new | `kP` (a new arc) | first: its mode (its satellite's first code, raw, or `P - P1`) | whole |
| no phase | | its mode | whole |
| refreshed | `kP`, then its history: how many steps (0..2), the last step `F - F1` and the one before (`F - 2F1 + F2`), against its satellite's first cell's | the satellite's first: against the previous refreshed satellite's code in the packet, else 33 or 38 raw bits; others against the first | whole (C/N0 against the previous whole one in the packet) |

`P` is the code with its satellite's rough range (`rough*2^14 + fine` MSM4, `*2^19` MSM7), `F` the phase likewise (`*2^19`, `*2^21`), `D` MSM7's rate in 0.0001 m/s (`rough*10000 + fine`). A rate is predicted from the phase (`(3F - 4F1 + F2)/(2 dt)` in integers), from its last epoch's, or sent whole. Every choice is said in the packet, so **every packet parses without any history**. A value that needs history the decoder hasn't got (a lost packet) isn't rebuilt: that cell is left out until its satellite is refreshed. The decoder checks the history's times: it never uses the wrong one.

### Objects

- **Configuration** (bits): the tag (8), then for GPS, Galileo, QZSS and BeiDou the MSM header fields: station (12), IODS (3), reserved (7), clock steering (2), external clock (2), smoothing (1), smoothing interval (3).
- **Roster** (bits): its generation (8), then each system: its satellites' count (6); if any, the signals it has (32-bit mask), then each satellite (its number less one, 6) and, with more than one signal, a bit for each.
- **RTCM messages:** as the base sent them (unframed): 1005/1006 (every 10 s), 1033 (30 s), 1029 and others (30 s), ephemerides 1019/1042/1044/1046 (when new and every 300 s, the lowest priority; `--compact-eph off`: none).
- **An epoch's MSMs as they came:** only if the encoder's own check (below) finds an epoch wouldn't come back byte for byte.

The slow lane goes by priority (the roster, then the configuration and position, then the antenna and datum, then ephemerides), each object at most once a packet, one begun finished before others of its kind. The configuration and roster go whatever the slow lane's budget when they're new: a rover needs them to read the epochs.

### The roster

Which satellites and signals the epochs are coded against. A satellite seen is added at once (a new generation); one gone a minute, or a signal new to a satellite, changes it at most every 3 s. Each packet names its roster's generation and, until the roster has been sent whole since, carries its change from the last one sent whole. A rover keeps the last six rosters it knows; packets that came before their roster are kept (up to 64) and read once it comes.

### The encoder

- Each epoch is checked by decoding its own packets as a rover that missed nothing would: if the MSMs rebuilt aren't the base's byte for byte, that epoch's MSMs are sent as they came and every cell starts again. (0 such epochs on every recording of our bases; LINZ's, whose BeiDou is split across two MSMs its own way, had some.)
- **Parts:** an epoch too big for a packet is split by roster satellites, each part decodable on its own; the first leaves room for a new roster and configuration.
- **The rolling refresh:** each epoch a few satellites' whole state (the most overdue first; a new satellite at once), so each is refreshed within the refresh period: 10 s when the link has room.
- **Pacing:** never more than the link's capacity on average (a token bucket at the writer: `rate` B/s, a packet deep). The epoch interval and the refresh are chosen every minute (and changed when two looks agree) from what the epochs cost: the fewest seconds `N` (1, 2, 3, 4, 5, 6, 10, 12, 15; then 20, 30) for which, after the slow lane's share (12% of the link, at least 2.5 B/s), either chained epochs plus a refresh within `max(10 s, 5N)` fit, or whole epochs do; at the same `N`, whole epochs (a loss costs one epoch, a rover joins at once). `--compact-every` fixes `N`.
- If what's gone out runs well over the link's capacity (the estimates were short), the interval is made longer at once, whole epochs at the next interval they fit; and the link drops a packet that has waited 30 s for it (a rover holds the base's last epoch that long at most).
- Packets: about 3 s of the link each (64..200 B: 76 B at 300 bit/s), so a lost radio packet loses about one of ours.

### The decoder

- Gives out each epoch's MSMs (the cells it could rebuild) once all its parts are in or a later epoch starts, and the other RTCM messages as they complete. In gnss_receiver an epoch is given out only with 90% of its cells or more; the rover holds the last one instead.
- **Joined:** the configuration, the roster, the position (1005/1006) and a whole epoch.
- A new tag (the base started again, or its configuration changed): every history and roster is dropped.

### Versions

Version 1: sync byte `0xC3`, table ids 0 (flat) and 1 (trained, 10 December 2026). A later format gets another sync byte; new tables get new ids, and a decoder without a table says so (its packets counted, not read).
