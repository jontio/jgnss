//gnss_receiver: GPS L1 C/A and Galileo E1 receiver for SDR IQ recordings and
//live IQ streams. C++ port of the Octave receiver in octave/gps and octave/gal
//(Jonti 2020).

#include "build_info.h"
#include "coords.h"
#include "datums.h"
#include "gps_time.h"
#include "receiver.h"
#include "sim.h"
#include "stream_receiver.h"
#include "bias_fetch.h"
#include "geoid.h"
#include "sdrplay_source.h"
#include "rtlsdr_source.h"
#include "status_server.h"
#include "nmea_server.h"
#include "ntrip_base.h"
#include "ntrip_client.h"
#include "ntrip_relay.h"
#include "lc29h.h"
#include "rtk_base.h"
#include "rtk_lc29h.h"
#include "rtk_sdr.h"
#include "sbas.h"

#include <atomic>
#include <chrono>
#include <functional>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <thread>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <regex>
#include <string>
#include <vector>
#if defined(__GLIBC__)
#include <malloc.h>
#endif

using namespace gnss;

static std::atomic<bool> stop_requested{false};

static void on_signal(int)
{
    stop_requested=true;
}

static void usage()
{
    printf(
        "usage: gnss_receiver INPUT [what to track] [options]\n"
        "       gnss_receiver --version    (when it was built, and its git commit)\n"
        "\n"
        "input (one of)\n"
        "  --file NAME              16 bit stereo IQ wav (SDRuno's, SDRconnect's or gnss_recorder's;\n"
        "                           RF64 too, and recordings that were never finished)\n"
        "  --raw NAME               raw interleaved IQ from a file, or - for stdin\n"
        "  --tcp HOST:PORT          raw interleaved IQ from a TCP server\n"
        "  --lc29h PORT             a Quectel LC29H (DA) GNSS module on a serial port (/dev/ttyUSB0,\n"
        "                           COM5): its raw measurements (L1 and L5) through this receiver's\n"
        "                           fixes and RTK, its own position (its own RTK, with the same\n"
        "                           corrections sent to it) alongside. No SDR, no --search\n"
        "    --lc29h-baud N         its baud rate (default 115200; others are tried if it says nothing)\n"
        "    --lc29h-record FILE    every byte it sends kept (appended), to play back with --lc29h-replay\n"
        "    --lc29h-start HOW      the module restarted first: cold (its time, position, almanacs and\n"
        "                           ephemerides forgotten), warm (its ephemerides) or hot\n"
        "  --lc29h-replay FILE      an LC29H recording played back (as fast as it goes; --realtime:\n"
        "                           at real time)\n"
        "  --list-serial            the serial ports there are, and exit\n"
        "  --sdrplay                an SDRplay RSP (the RSP1A) through SDRplay's API, live at 8 MS/s\n"
        "                           (gnss_recorder records it, set up the same, to a wav file)\n"
        "    --rf HZ                its centre frequency (default 1575.92e6: L1 is 500 kHz below,\n"
        "                           away from the DC spike); sets the tuner offset\n"
        "    --bias-t               power an active antenna through the RSP's antenna socket\n"
        "    --lna N                LNA state, 0 (most gain) to 8 at L1 (default 3)\n"
        "    --gr DB                fixed IF gain reduction, 20 to 59 dB (default the RSP's AGC,\n"
        "                           at --agc-dbfs, default -30)\n"
        "    --bandwidth KHZ        IF filter: 5000, 6000, 7000 or 8000 (default 8000, or the rate's)\n"
        "    --sdrplay-rate HZ      its sample rate, 4e6 to 10e6 (default 8e6): 4e6 takes about half\n"
        "                           the CPU, for slower computers; the IF filter narrowed to suit\n"
        "                           (5 MHz at 4 MS/s)\n"
        "    --sdrplay-serial S     which RSP, if there's more than one\n"
        "    --isoch                isochronous USB transfers rather than bulk (not through WSL's\n"
        "                           USB passthrough: it delivered 12%% and left the RSP needing a\n"
        "                           reset)\n"
        "  --rtlsdr                 an RTL-SDR dongle (R820T/R828D) through librtlsdr, live at\n"
        "                           2.4 MS/s, 8 bit, interpolated x3 (--upsample) for the\n"
        "                           tracking; its own state folder (~/.gnss_receiver/rtlsdr\n"
        "                           unless --state)\n"
        "    --rf HZ                its centre frequency (default 1575.42e6, L1); the tuner offset\n"
        "                           is the true centre, after the tuner's synthesizer's rounding\n"
        "    --bias-t               power an active antenna (an RTL-SDR Blog V3/V4's bias-T)\n"
        "    --rtl-gain DB          the tuner's gain (default chosen at the start for about 23\n"
        "                           LSB rms in 8 bits)\n"
        "    --rtl-rate HZ          its sample rate (default 2400000, the most without losing\n"
        "                           samples)\n"
        "    --rtl-index N, --rtl-serial S   which dongle, if there's more than one\n"
        "  --sim                    the simulator's standard scenario (gnss_sim), 6 GPS and\n"
        "                           4 Galileo satellites over Auckland with full nav data\n"
        "  --sim-duration S         seconds to simulate (default 40)\n"
        "  --format s16|u8|f32      raw/tcp sample format (default s16)\n"
        "  --rate HZ                raw/tcp sample rate (needed), e.g. 8e6\n"
        "  --realtime               go no faster than real time (try out live use with a file)\n"
        "  --seconds S              amount of the input to use (default all)\n"
        "  --offset S               where to start in a wav file (default 0)\n"
        "  --upsample N             interpolate the input N times first (default 1: as it is).\n"
        "                           3 for an SDR at 2.4 MS/s (an RTL-SDR's u8): its samples are\n"
        "                           0.43 chip apart, too far for the BOC signals' code loops\n"
        "\n"
        "what to track (at least one)\n"
        "  --svs G12,G6,E11,C25     satellites to track, G for GPS, E for Galileo, C for BeiDou\n"
        "  --search gps|gal|bds|all  search for satellites and track them (a list too: gps,bds).\n"
        "                           all is GPS, Galileo and BeiDou B1C (BDS-3, C19..C58). live\n"
        "                           inputs keep searching every --search-interval seconds\n"
        "                           (default 30, at least 60 once there's a fix)\n"
        "  --search-ms GPS[,GAL[,BDS]]  signal the search adds each satellite's correlation up over\n"
        "                           (default 240,96,240): GPS's finds satellites to about 28 dB-Hz,\n"
        "                           longer finds weaker ones but takes longer\n"
        "  --search-hz HZ           its frequency window about the tuner offset: the satellites'\n"
        "                           Doppler and the SDR oscillator's error (default 20000). The\n"
        "                           first search measures the oscillator's offset (the satellites\n"
        "                           it finds agree on it; the saved state's is where it looks\n"
        "                           first) and the windows are then about that\n"
        "  --osc-ppm PPM            how far out the SDR's oscillator can be (default 100: 158 kHz\n"
        "                           at L1). When nothing the first search finds agrees on its\n"
        "                           offset it looks further out, --search-hz at a time\n"
        "  --narrow-channel-search on|off  once the oscillator's offset is measured, known or\n"
        "                           bounded by the first search, each channel's own searches\n"
        "                           cover only where its satellite can be (the satellite\n"
        "                           search's window), not +-20 kHz: a cold start's CPU about\n"
        "                           halves (default off)\n"
        "  --max-speed M/S          how fast the receiver can be moving when it starts (default\n"
        "                           350): switched on moving (a car, a plane) the satellites\n"
        "                           don't agree on the oscillator's offset alone, and the first\n"
        "                           search measures the velocity with it\n"
        "  --learn-after S          what it learns about the receiver (its Galileo, BeiDou and\n"
        "                           QZSS offsets from GPS) only from fixes S seconds or more\n"
        "                           after the first (default 300: the filters settle), starting\n"
        "                           from the state's as if that were 10 minutes of fixes\n"
        "  --no-lo-code-aiding      leave the SDR's LO offset from its sample clock (measured\n"
        "                           from code minus carrier, and kept in the state) in the\n"
        "                           carrier the codes are aided from\n"
        "  --dc-block DBHZ          take a DC offset out of the input when it's over DBHZ as a\n"
        "                           line (default 40, where it starts to look like a weak\n"
        "                           satellite to a channel; 0 never)\n"
        "  --search-only            just search, don't track (with --exact)\n"
        "\n"
        "tracking\n"
        "  --tuner-offset HZ        the frequency the SDR was tuned to minus L1 (1575.42 MHz), for\n"
        "                           the searches and carrier aiding. Default from the wav file's\n"
        "                           name (SDRuno ..._1575409kHz.wav, SDRconnect ..._1572000000HZ.wav),\n"
        "                           else -11000 (SDRuno at 1575.409 MHz)\n"
        "  --no-carrier-aiding      track the PRN with the EL loop only\n"
        "  --gal-data               with --exact: track Galileo on the data (E1-B) rather than\n"
        "                           the pilot (E1-C), like gal_test.m with gal_use_pilot=false.\n"
        "                           (the realtime receiver always tracks the pilot and gets the\n"
        "                           data from a second correlator)\n"
        "  --gal-coherent-ms MS     coherent integration of the Galileo pilot PLL once CS25\n"
        "                           is found (4 to 100, default 20)\n"
        "  --bds-coherent-ms MS     and of BeiDou B1C's pilot PLL (10 to 100, default by --dynamics:\n"
        "                           static 100, walk 40, car 20)\n"
        "  --fixed-loops            fixed bandwidth PLLs (set by --dynamics) under 33 dB-Hz\n"
        "                           rather than Kalman filter ones whose bandwidth follows\n"
        "                           the C/N0 (strong signals have a fixed 20 Hz loop anyway)\n"
        "  --no-vector              don't use the fix to help the channels (vector tracking:\n"
        "                           each satellite's predicted Doppler for its carrier NCO,\n"
        "                           the predicted time for satellites too weak to read their\n"
        "                           own, and searches close to the prediction)\n"
        "  --no-rough-time          BeiDou: don't take a satellite's time from the start's rough time\n"
        "                           (--time, the recording's start or the system clock) and its\n"
        "                           secondary code before the first fix, but wait for its B-CNAV1\n"
        "                           frames (18-36 s). The rough time has to be right to 9 s; a\n"
        "                           first fix from those alone needs 5 satellites that fit\n"
        "  --octave-loops           pull in and track the carrier with the Octave's Costas\n"
        "                           loop and FLL straight from the search, rather than finding\n"
        "                           the frequency (and CS25) first and then a PLL on whole GPS\n"
        "                           bits or the Galileo pilot (which works down to about 22\n"
        "                           dB-Hz but takes a second or so longer to read the data)\n"
        "  --no-bit-prediction      don't predict the GPS bits a satellite sends again. Once its\n"
        "                           words have been read, the ones it repeats (subframes 1 to 3\n"
        "                           every 30 s, the TLM and HOW every 6 s) are wiped off so the\n"
        "                           PLL is a full arctangent with no squaring loss, and under 33\n"
        "                           dB-Hz its sums can be longer than a bit\n"
        "  --gps-known-ms MS        those sums: 20 to 100 ms (default by --dynamics: static 100,\n"
        "                           walk 40, car 20)\n"
        "  --ca-half-reset          GPS/QZSS C/A: after its PLL loses the phase (a fade it\n"
        "                           waits out, a restart, a false lock put right) its carrier's\n"
        "                           half cycle isn't known (RINEX LLI 2, kept out of RTK) until\n"
        "                           a subframe all from after it's back, or its L1C pilot,\n"
        "                           says. By default the last subframe's stands, wrong about\n"
        "                           half the time until the next one\n"
        "  --ca-half-bits N         GPS/QZSS C/A: its half cycle from N predicted bits in a\n"
        "                           row (20 to 40; under 20 is taken as 20) that came out as\n"
        "                           predicted, their SNR what its C/N0 makes it, after its first\n"
        "                           lock and each time its PLL takes the phase again: about a\n"
        "                           second once its pages are known, rather than 6 to 12 s for\n"
        "                           a subframe. The next subframe all from after checks it, and\n"
        "                           a predicted bit the other way up before then takes it back\n"
        "                           (default 0: from the subframes alone)\n"
        "  --ca-vote-after-wait     GPS/QZSS C/A: after its PLL loses the phase, the predicted\n"
        "                           bits' polarity is voted once the signal's back, not on the\n"
        "                           noise of the wait (there a coin toss: a signal back on the\n"
        "                           other half can wait 13 s or more to be taken as back)\n"
        "  --ca-half-tlm            GPS/QZSS C/A: a predicted bit of a TLM word's preamble\n"
        "                           (always sent the same way up) and the next bit checked that\n"
        "                           came out the other way up, at a bit SNR of 25 dB-Hz or more\n"
        "                           (just after a gap of up to a subframe in the predicted bits,\n"
        "                           the SNR before it), are a half cycle slip: a new carrier arc,\n"
        "                           its half not known until a subframe (or --ca-half-bits) says\n"
        "                           (default off: taken for a stale prediction and forgotten, or\n"
        "                           the loop pulled back half a cycle, the arc going on)\n"
        "  --pll-fade-freeze        pilots (Galileo E1-C, BeiDou B1C, L1C) followed by vector\n"
        "                           tracking: a sum 10 dB under the locked signal's at once (a\n"
        "                           blockage) doesn't move the PLL or the code loop, which go on\n"
        "                           with the prediction until a sum's back (or the frozen sums\n"
        "                           add up: a weaker signal, followed again). On the noise the\n"
        "                           PLL's frequency walks off (26 Hz rms on B1C and L1C's 10 ms\n"
        "                           sums before the loss is called): past 30 Hz the channel's\n"
        "                           dropped as not the satellite and searched for again, and\n"
        "                           under that the wait is held to where it walked. Only on\n"
        "                           signals strong enough for a sum to tell (from about 29\n"
        "                           dB-Hz with 20 ms sums, 27 with 40 ms) (default: every sum\n"
        "                           moves them)\n"
        "  --pilot-restart-predicted  pilots (Galileo E1-C, BeiDou B1C, L1C) whose lock's dropped\n"
        "                           are given the receiver's prediction of their time (as C/A\n"
        "                           is), and wait up to 0.3 s (--epoch-interval plus 0.2 s if\n"
        "                           that's longer) for it to restart from rather than search at\n"
        "                           once, on the blockage's noise as often as not (a\n"
        "                           wrong code costs 2.4 s (E1) or 4.8 s (B1C, L1C) of carrier\n"
        "                           search). B1C and L1C started without a prediction (all 1800\n"
        "                           secondary code phases, decided from 2.4 s) decide from 0.6 s\n"
        "                           once one comes (default: they keep their own time and\n"
        "                           search, and the 2.4 s stands)\n"
        "  --gal-data-pll           Galileo: E1-B (the data) in the carrier loop with E1-C (the\n"
        "                           pilot), each symbol the way up it is, weighted by how often\n"
        "                           that's right: up to 3 dB more signal for the loop, from 30\n"
        "                           dB-Hz (the pilot's; under it the pilot alone). The half\n"
        "                           cycle, the lock test and the C/N0 (RTK's 35 dB-Hz) are still\n"
        "                           the pilot's alone (default: the pilot alone in the loop)\n"
        "  --joint-l1c              GPS/QZSS L1C: the pilot's carrier loop also takes its L1C-D\n"
        "                           symbols before CNAV-2's decoded ones are (each the way up\n"
        "                           its own prompt is, weighted by the C/N0) and its C/A's\n"
        "                           prompts (correlated on the same samples, its bits wiped\n"
        "                           the same way, a quarter cycle round): up to 0.9 of the\n"
        "                           pilot's amplitude more in the loop's discriminator. The\n"
        "                           half cycle, the lock test and C/N0 stay the pilot's alone\n"
        "                           (default off since 9 Dec: on GPS it gave more breaks and\n"
        "                           unflagged phase jumps; --joint-l1c-off: off, as default)\n"
        "  --joint-bds              BeiDou B1C: its data and pilot in one carrier loop the\n"
        "                           same way, before B-CNAV1's decoded symbols are used\n"
        "                           (default off since 9 Dec; --joint-bds-off: off, as default)\n"
        "  --keep-repeats           don't blank stretches of the input that are copies of the\n"
        "                           samples just before them. An SDR program that loses a USB\n"
        "                           buffer can fill its place with another one (SDRconnect put\n"
        "                           the next 50 ms there): every satellite is then 50 ms out\n"
        "                           for that long. By default the copy that has the signal where\n"
        "                           the strong satellites expect it is kept (else none) and the\n"
        "                           channels coast over the rest\n"
        "  --numbering-test SPEC    (a test) hand a file's samples over as an SDRplay RSP's API\n"
        "                           does, numbered, through the live input's sample numbering,\n"
        "                           with faults: e.g. mislabel=12.5/30,jump=4128768 numbers a\n"
        "                           callback 516 ms ahead at 12.5 s and 30 s; stall=T:S, lose=T:MS,\n"
        "                           persist=1, span=N, n=1344, burst=96 (sample_source.h)\n"
        "  --threads N              threads for the channels (default all the cores)\n"
        "  --exact                  use the phase 1 code that gives exactly the Octave's numbers\n"
        "                           (wav files only, slower)\n"
        "\n"
        "position solutions (GPS, Galileo or both)\n"
        "  --nav FILE               RINEX 2.11, 3 or 4 nav file (not needed: ephemerides are decoded\n"
        "                           from the signal, but with one the positions come sooner)\n"
        "  --no-decode              don't use the nav data from the signal\n"
        "  --epoch-interval S       seconds between epochs for positions and observables\n"
        "                           (default 0.1, 0.015 for every GPS block)\n"
        "  --fix-rate HZ            positions given out (the NMEA, JGNSS's) this many times a\n"
        "                           second: 1 (default), 2, 4, 5, 10 or 20; with RTK too, its last\n"
        "                           solution (the base's come once a second) carried on to each\n"
        "                           by the antenna's own carrier phase when it's moving, and where\n"
        "                           it was while it's still (so one new position a second then);\n"
        "                           JGNSS's snapshots (satellites, sky, plots, the RTK\n"
        "                           solution's mode, ratio and accuracy) stay once a second\n"
        "  --elevation-mask DEG     satellites join the positions at this elevation (default 5)\n"
        "  --elevation-hysteresis DEG  and stay until they're this far below it (default 2)\n"
        "  --cn0-mask DBHZ          satellites join the positions at this C/N0 (default 20;\n"
        "                           Galileo's is the pilot's, 3 dB under the total)\n"
        "  --cn0-hysteresis DB      and stay until it's this far below it (default 2). The\n"
        "                           --obs file has every satellite whatever the masks\n"
        "  --dynamics static|walk|car  how the antenna moves, for the navigation (Kalman) filter\n"
        "                           that gives the positions: static for one that doesn't move\n"
        "                           (the steadiest positions), walk (default) or car. It also\n"
        "                           sets the carrier PLLs' process noise (the oscillator and\n"
        "                           the motion), or with --fixed-loops their bandwidth: 7, 10\n"
        "                           or 15 Hz (narrower holds weaker signals, wider follows\n"
        "                           acceleration)\n"
        "  --graphic                positions from the code and carrier phase together (GRAPHIC):\n"
        "                           the ionosphere drops out as the satellites move across the\n"
        "                           sky and the code's multipath and noise halve. Cycle slips\n"
        "                           are found from each carrier against the others and mended,\n"
        "                           or start a new arc. Takes 20-30 minutes to settle\n"
        "  --no-kalman              least squares positions each epoch instead of the filter\n"
        "  --iono auto|klobuchar|nequick|bdgim  the ionosphere model, for every satellite: auto\n"
        "                           (default) is BeiDou's BDGIM once its coefficients are decoded\n"
        "                           (B-CNAV1, within a minute or so of tracking BeiDou), else\n"
        "                           NeQuick G once Galileo's are (or in the nav file), else GPS's\n"
        "                           Klobuchar, else default Klobuchar coefficients. Against ESA's\n"
        "                           global ionosphere maps for 2026-11-26 (60S..60N, every 2 hours,\n"
        "                           the broadcast coefficients) BDGIM took out 73%% of the delay,\n"
        "                           NeQuick G 69%% and Klobuchar 63%%; around New Zealand 81%%, 71%%\n"
        "                           and 75%% (BDGIM's error 0.9 m rms on L1, slant)\n"
        "                           dual (--lc29h): measured from its two bands where a satellite has\n"
        "                           both and its own delay between them is known (--biases; without\n"
        "                           it Galileo's alone, from their broadcast BGDs), auto's model for\n"
        "                           the others. The module's own delay comes off with the model's\n"
        "                           level, each clock's (GPS and QZSS, Galileo, BeiDou) median.\n"
        "                           A satellite's measured once its carriers have levelled it over\n"
        "                           --iono-dual-min epochs (600) of one arc, and its range is then\n"
        "                           from its second band's code (the module's cleaner) made an L1\n"
        "                           range (--iono-dual-l1: from its L1 code)\n"
        "  --biases FILE            the satellites' code delays between their signals, a Bias-SINEX\n"
        "                           file (uncompressed .BIA), for --iono dual or auto: CAS's daily\n"
        "                           DCB file, ftp://igs.gnsswhu.cn/pub/gps/products/mgex/dcb/YYYY/\n"
        "                           CAS0OPSRAP_YYYYDDD0000_01D_01D_DCB.BIA.gz (a week or two old\n"
        "                           does). Without it an LC29H's receiver fetches one itself: a\n"
        "                           cached file in the state directory if at most 14 days old, else\n"
        "                           downloaded in the background\n"
        "  --no-bias-download       with no --biases, don't download the satellites' delays: use\n"
        "                           only a cached file in the state directory\n"
        "  --bias-url TEMPLATE      where that download comes from: a URL or a local path with\n"
        "                           {yyyy} and {file} (default: the Wuhan DCB area above)\n"
        "  --smoothing S            carrier smooth the pseudoranges for the positions over up\n"
        "                           to S seconds (Hatch filter, default 100, 0 for none; the\n"
        "                           --obs file always has the raw ones). A satellite whose code\n"
        "                           moves against its carrier and stays there (more than 4 m\n"
        "                           over 5 s) is smoothed over 5 s from then, so it follows\n"
        "  --cn0-deficit            weight down satellites whose C/N0 is more than 6 dB under\n"
        "                           what their elevation should give (by their system's others):\n"
        "                           the direct signal blocked, so the pseudorange can be metres\n"
        "                           out. Helps with buildings or trees about the antenna, hurts\n"
        "                           where weak satellites are just weak\n"
        "  --l1c auto|off           GPS's and QZSS's L1C (GPS III's satellites, and every QZSS\n"
        "                           one): auto tracks it too where a satellite sends it, started\n"
        "                           from the fix's prediction, decodes its CNAV-2 (ephemerides\n"
        "                           kept in the state and RINEX 4) and uses its range in the fixes\n"
        "                           instead of C/A's once it can be matched to C/A's (the\n"
        "                           receiver's L1C delay learned and kept in the state), and QZSS\n"
        "                           satellites with L1C alone (the default); off: C/A only\n"
        "  --l1c-aiding on|off      with L1C, a satellite's C/A carrier follows its L1C pilot's\n"
        "                           once the two have agreed for 5 s: no half cycle slips, and\n"
        "                           its bits read against the pilot's phase (default on)\n"
        "  --sbas auto|off|LIST     SBAS corrections: auto (default) tracks the SBAS satellites the\n"
        "                           GPS searches find and uses whichever covers you and corrects\n"
        "                           the most satellites in view; off; or only these: SBASs and\n"
        "                           PRNs with commas between, e.g. WAAS or 122,124. The SBASs and\n"
        "                           their PRNs (gps.gov's L1 C/A list of January 2026): SouthPAN\n"
        "                           122,124; WAAS 131,133,135,138; EGNOS 121,123,136,150; MSAS\n"
        "                           129,137,139; GAGAN 127,128,132; KASS 134,142; SDCM 125,140,141;\n"
        "                           BDSBAS 130,143,144; Pak-SBAS 145; ANGA 120,147; A-SBAS 148;\n"
        "                           UK SBAS 158 (names in any case: waas, uk-sbas)\n"
        "  --sbas-service-area on|off  with --sbas auto, an SBAS satellite whose own grid (MT18)\n"
        "                           leaves this position (the receiver's fix) out of its service\n"
        "                           area stops being tracked: its corrections can't be used here\n"
        "                           (WAAS's and MSAS's seen from New Zealand), and each is a whole\n"
        "                           correlator. Looked at again after 30 minutes (default on)\n"
        "  --no-gps, --no-galileo, --no-beidou   leave that system out whatever --search says:\n"
        "                           not searched for, not added from the fix's predictions, not in\n"
        "                           the fixes (--search all --no-gps is Galileo and BeiDou). --no-gps\n"
        "                           leaves out SBAS and QZSS too (L1 C/A, found by GPS's search)\n"
        "  --fix-systems LIST       the systems the positions are from: gps, gal, bds or all (a\n"
        "                           list too: gal,bds). Default all. Every satellite is still\n"
        "                           tracked and goes in the --obs file\n"
        "  --no-qzss                don't use the QZSS satellites the GPS search finds (Japan's,\n"
        "                           seen across Asia and Oceania: J01..J10, PRNs 193..202)\n"
        "  --multipath-window S     measure each satellite's multipath from its code minus\n"
        "                           carrier over the last S seconds (default 600, 0 for not)\n"
        "                           and weight it by that in the positions, once there are\n"
        "                           2 minutes of it\n"
        "  --week W                 GPS week (default from the recording's date, the system\n"
        "                           clock for live input, or the nav file)\n"
        "  --ref LAT,LON,H          known location to compare the solutions with. H is above the\n"
        "                           WGS84 ellipsoid, as GNSS heights are; H with msl after it\n"
        "                           (e.g. 21msl) is above sea level and has the EGM96 geoid's\n"
        "                           height there added (34 m in Auckland)\n"
        "  --no-clock --no-rel --no-tgd --no-sagnac --no-iono --no-tropo   turn corrections off\n"
        "                           (the realtime receiver's positions are weighted by elevation and\n"
        "                           C/N0, leave out measurements that disagree with the rest, and use\n"
        "                           default Klobuchar coefficients until GPS's are decoded)\n"
        "\n"
        "warm start (satellites in view and their Doppler are predicted so the searches\n"
        "are quick; with --search it tracks those rather than searching for everything)\n"
        "  --state DIR              nav data, almanacs, the last fix and the oscillator offset are\n"
        "                           loaded from here and saved at the end (default ~/.gnss_receiver,\n"
        "                           none for --sim)\n"
        "  --no-state               don't load or save the state\n"
        "  --state-every S          live, also save it every S seconds (default 600, 0 only at the end)\n"
        "  --approx LAT,LON,H       approximate position (default the last fix; H as --ref)\n"
        "  --time YYYY-MM-DDTHH:MM:SS  approximate UTC time of the start (default the recording's\n"
        "                           start: gnss_recorder's comment in the file, else its name;\n"
        "                           or the system clock for live input)\n"
        "  --almanac FILE           a YUMA almanac (GPS, from navcen.uscg.gov)\n"
        "  --cold                   don't use a prediction\n"
        "\n"
        "output\n"
        "  --obs FILE               RINEX 3 observations: pseudorange, carrier phase, Doppler, C/N0\n"
        "  --obs-interval S         seconds between epochs in the --obs file (default 1); the daily\n"
        "                           files' too when it's given (else they're 30 s)\n"
        "  --obs-daily DIR          RINEX 3.05 daily files in DIR: one a GPS day, named IGS's long\n"
        "                           way (SSSSMRCCC_R_yyyyddd0000_01D_30S_MO.rnx), 30 s by default\n"
        "                           (--obs-daily-interval S for another; --obs-interval is the --obs\n"
        "                           file's alone); the header's marker, antenna and\n"
        "                           receiver from the options below. An LC29H's has both bands and\n"
        "                           its loss-of-lock and half-cycle flags; the raw stream is kept\n"
        "                           as well. Started again during a day, the day's file is\n"
        "                           appended to (the first epoch flagged 1, a restart) when its\n"
        "                           header is this run's; else it's kept as NAME.part1 (.part2...)\n"
        "                           and a new one started\n"
        "  --marker NAME            the marker's name: 4 characters [A-Z0-9] (default GNSS), the\n"
        "                           long name's SSSS\n"
        "  --marker-number N        its number 0-9: change it when the antenna moves (blank in the\n"
        "                           header when not given)\n"
        "  --receiver-number N      this receiver's number 0-9 in the long name's R (default 0 for\n"
        "                           an LC29H, 1 for the SDR)\n"
        "  --country CCC            the 3-character country code [A-Z0-9] in the long name; XXX by\n"
        "                           default (a name Windows can take)\n"
        "  --antenna TYPE           the antenna's IGS type for ANT # / TYPE (unknown when not given)\n"
        "  --antenna-delta H,E,N    its deltas from the marker (m; default 0,0,0)\n"
        "  --receiver TYPE          the receiver's type for REC # / TYPE / VERS\n"
        "  --nav-out FILE           RINEX nav file of the ephemerides at the end\n"
        "  --nav-out-version 3|4    its RINEX version: 3 (3.04, the default: BeiDou's B1C\n"
        "                           ephemerides in B1I's form, fitted) or 4 (4.02: each as it\n"
        "                           was sent, with BeiDou's BDGIM and time offsets)\n"
        "  --nmea FILE              NMEA GGA and RMC at --fix-rate (once a second by default), - for\n"
        "                           stdout\n"
        "  --nmea-tcp [ADDR:]PORT   NMEA 4.11 to TCP clients, a phone's GIS app (QField 2.6 and\n"
        "                           later: a TCP receiver at this computer's address and PORT;\n"
        "                           10110 is NMEA's): at --fix-rate GGA, RMC, GST (the sigmas and\n"
        "                           error ellipse) and VTG, and once a second GSA and GSV (the\n"
        "                           satellites used and in view), GN for more than one system.\n"
        "                           On 127.0.0.1 (this computer only) unless ADDR says: an\n"
        "                           address of this computer's (that network only), * for every\n"
        "                           address, [::1] for an IPv6 one. No password: anyone who can\n"
        "                           reach it gets the positions. At most 8 clients at once; one\n"
        "                           that falls 64 kB behind or takes nothing for 30 s is dropped\n"
        "  --nmea-extra             the --nmea file gets --nmea-tcp's sentences (NMEA 4.11: GNGGA,\n"
        "                           GNRMC, GSA, GSV, GST, VTG), not GPGGA and GPRMC alone\n"
        "  --sbas-log FILE          every SBAS message decoded, appended to FILE in EMS (the EGNOS\n"
        "                           Message Server's format): for gnss_postproc --sbas\n"
        "  --out DIR                write CSV files for plotting (src/tools/plot_results.m; with RTK,\n"
        "                           rtk.csv: each epoch's mode, 4 fixed, 5 float, 2 code only)\n"
        "  --status S               seconds of signal between status lines (default 1, 0 for none)\n"
        "  --stop-file FILE         stops as Ctrl-C does when FILE appears (JGNSS on Windows,\n"
        "                           which has no signals to send; one there at the start is removed)\n"
        "  --gui-port PORT          send what the receiver is doing to JGNSS (or anything else)\n"
        "                           that connects to this TCP port: a JSON message a line, the fix\n"
        "                           and every satellite each second, and the messages printed here\n"
        "                           (gui/PROTOCOL.md). It takes commands back (stop)\n"
        "  --gui-listen ADDR        the address --gui-port listens on (default 127.0.0.1, this\n"
        "                           computer only; 0.0.0.0 for any, as it takes commands, only on a\n"
        "                           network you trust)\n"
        "\n"
        "an RTCM 3 base station (MSM4 or MSM7 for GPS, Galileo, QZSS and BeiDou: an SDR's L1\n"
        "signals, an LC29H's both bands, L1 C/A and L5, E1 and E5a, B1I and B2a; 1006 the\n"
        "station's position; 1033; 1019, 1044, 1046 and if wanted 1042 ephemerides)\n"
        "  --ntrip-caster [HOST:]PORT  serve it as an NTRIP caster (1 and 2; port 2101 is NTRIP's)\n"
        "                           on every address unless HOST is given (127.0.0.1: this\n"
        "                           computer only; an address of this computer's: that network\n"
        "                           only; [::1] for an IPv6 one). At most 32 connections at once;\n"
        "                           a wrong password's answer is held back (1 s, doubling to 30 s)\n"
        "  --ntrip-mount NAME       its mountpoint (default GNSS)\n"
        "  --ntrip-user USER        clients must give this user and the password in the\n"
        "                           environment's GNSS_NTRIP_CASTER_PASSWORD (USER:PASSWORD works\n"
        "                           too, but ps shows it). Without one, anyone who can reach the\n"
        "                           port takes the stream and the antenna's exact position (1006)\n"
        "  --ntrip-require-password the caster doesn't start without --ntrip-user's password\n"
        "  --ntrip-relay-mount NAME the caster also passes on --ntrip-client's corrections (LINZ's\n"
        "                           PositioNZ-RT, say) at mountpoint NAME, to any number of\n"
        "                           clients: one login to that caster for several rovers. Whole\n"
        "                           RTCM 3 frames as they come; each client first gets the\n"
        "                           station's last 1005/1006, 1033 and 1029, so it starts on a\n"
        "                           frame with the station's position. Its datum (LINZ's\n"
        "                           NZGD2000, else --base-datum's) goes to each client first as\n"
        "                           an RTCM 1029 \"datum NAME\", unless that caster sends its own.\n"
        "                           Clients give this caster's user and password (--ntrip-user);\n"
        "                           the upstream's login is never passed on or shown. Single base\n"
        "                           casters only: a client's GGA isn't passed up (and not with\n"
        "                           --ntrip-gga). The sourcetable lists both mountpoints, the\n"
        "                           relay's line the upstream's (else made from its 1005/1006).\n"
        "                           The stream is the upstream's data: its terms of use apply\n"
        "  --ntrip-relay-only       --ntrip-client's corrections only passed on (a base station\n"
        "                           relaying them beside its own, or to the radio: --compact-from\n"
        "                           corrections): not used for RTK here\n"
        "  --rtcm FILE              write it to a file too (- for stdout)\n"
        "  --rtcm-msm 4|7           MSM4 (default, as LINZ's PositioNZ-RT) or MSM7 (finer, with\n"
        "                           Dopplers)\n"
        "  --rtcm-station ID        the reference station ID, 0..4095 (default 0)\n"
        "  --rtcm-eph LIST          ephemerides to send: gps,qzss,gal (the default), bds (1042: an\n"
        "                           SDR's B1C ones fitted to B1I's form, TGD1 B1C's and TGD2 0; an\n"
        "                           LC29H's own B1I ones), all or none\n"
        "  --compact-out LINK       the same stream, compact and lossless (gui/COMPACT.md), to a\n"
        "                           one-way radio: serial:PORT[@BAUD] (a LoRa module's USB serial\n"
        "                           port, /dev/ttyUSB0@9600 or COM5@9600; 9600 if not given), or\n"
        "                           for tests tcp::PORT (listen), tcp:HOST:PORT, udp:HOST:PORT or\n"
        "                           file:PATH. Every rover listening decodes exactly the integers\n"
        "                           of these MSMs; the base's position, antenna, datum and (at the\n"
        "                           lowest priority) ephemerides go in the spare capacity\n"
        "  --compact-rate R         the link's capacity: bytes a second, or an air rate preset\n"
        "                           (air-0.3k air-1.2k air-2.4k air-4.8k air-9.6k air-19.2k, or\n"
        "                           sf12-125 ... sf7-125: LoRa at 125 kHz), about 70%% of the air\n"
        "                           rate. Never sent faster; if an epoch won't fit each second,\n"
        "                           whole epochs every N s (N the fewest that fit). 0: no limit\n"
        "  --compact-packet B       bytes a packet at most (64..255; default: about 3 s of the\n"
        "                           link, 64..200: under a module's radio packet)\n"
        "  --compact-every N        an epoch every N s (default: the fewest that fit the rate)\n"
        "  --compact-eph on|off     the ephemerides, slowly (default on: a cold rover fixes sooner)\n"
        "  --compact-whole          every epoch sent whole, every N s (the fewest that fit): for a\n"
        "                           link that loses many packets (a loss costs only its epoch;\n"
        "                           about twice the bytes of an epoch a second chained)\n"
        "  --compact-from base|corrections  what goes to the radio: base (the default), this\n"
        "                           receiver's own base station's measurements (the caster's own\n"
        "                           mountpoint's); corrections, --ntrip-client's (LINZ's\n"
        "                           AUCK00NZL0, say), with RTK here or without (--ntrip-relay-only),\n"
        "                           no base of its own needed: its GPS, Galileo, QZSS and BeiDou\n"
        "                           MSMs exactly as sent (no GLONASS, 1013 or 1230), its station's\n"
        "                           ID, 1005/1006 and 1033, the ephemerides, and its datum (its own\n"
        "                           1029, else LINZ's NZGD2000 or --base-datum's). Not with\n"
        "                           --ntrip-gga. The stream is the upstream's data: its terms of use\n"
        "                           apply\n"
        "  --compact-signals rover|all  (corrections) rover, the default: each satellite's best of\n"
        "                           the signals our RTK reads (GPS and QZSS L1 C/A, L1C and L5,\n"
        "                           Galileo E1 and E5a, BeiDou B1I, B1C and B2a: an SDR rover's or an\n"
        "                           LC29H's); all: every signal (LINZ's: about 206 B an epoch, more\n"
        "                           than a 2.4 kbit/s link carries each second)\n"
        "  --base LAT,LON,H         the antenna's position (H as --ref); else the state's last one\n"
        "                           if the fixes agree with it, else surveyed and saved there\n"
        "  --base-survey S          seconds of fixes the survey takes the median of (default 600)\n"
        "  --base-datum-out NAME    the datum --base is in, said to the rovers: an RTCM 1029\n"
        "                           \"datum NAME\" every 30 s and to each caster client as it\n"
        "                           connects (NZGD2000, ITRF2020, WGS84 ...: gnss_datum --list\n"
        "                           names them). Our rovers take it as --base-datum (one given\n"
        "                           there wins). Without it: WGS84 for a surveyed position (no\n"
        "                           --base: its own fixes'), nothing with --base alone\n"
        "\n"
        "RTK: corrections from a base station (RTCM 3 MSM; GPS and QZSS L1 C/A, Galileo E1,\n"
        "BeiDou B1C if it has it), single frequency (an LC29H's L1 and L5), fixed only within\n"
        "10 km of the base (15 km on two bands: --rtk-max-km), float beyond. The NMEA's GGA\n"
        "then has quality 4 (fixed), 5 (float) or 2 (code only), its age and station\n"
        "  --ntrip-client HOST[:PORT]/MOUNT  from an NTRIP caster (LINZ's PositioNZ-RT:\n"
        "                           positionz-rt.linz.govt.nz:2101/AUCK00NZL0)\n"
        "  --ntrip-login FILE       its user (the first line) and password (the second); else\n"
        "                           the environment's GNSS_NTRIP_USER and GNSS_NTRIP_PASSWORD.\n"
        "                           (Never on the command line: it's seen by ps and in the logs)\n"
        "  --ntrip-gga              send it where the receiver is every 10 s (a network's virtual\n"
        "                           stations need it; single stations don't)\n"
        "  --ntrip-record FILE      keep the RTCM stream (appended), to replay with --base-rtcm\n"
        "  --base-rtcm FILE         a recorded base: an RTCM 3 file\n"
        "  --compact-in LINK        from our base's compact stream (--compact-out): a radio's\n"
        "                           serial:PORT[@BAUD], or tcp:HOST:PORT, udp::PORT, file:PATH (a\n"
        "                           recording). A rover epoch with no base epoch at its time (a\n"
        "                           base sending every N s, or a packet lost) is paired with the\n"
        "                           base's last one up to 30 s older. Kinematic, between its\n"
        "                           epochs, RTK's position is carried on by the carrier phase,\n"
        "                           or where that can't (a weak sky) by the Doppler for up to 3 s\n"
        "                           (--rtk-set carry_doppler=S; 0: the fix's given out then)\n"
        "  --base-obs FILE          or RINEX 3 obs files (as many as needed, one after another)\n"
        "  --base-pos X,Y,Z         the base's antenna (ECEF, m; else 1006's antenna reference\n"
        "                           point, or the RINEX header's mark plus its delta H)\n"
        "  --base-datum NAME        the datum the base's positions are in, for the GUI and the\n"
        "                           survey points (LINZ's casters: NZGD2000 unless given; else\n"
        "                           what the base says, its RTCM 1029 \"datum NAME\", as our\n"
        "                           --base-datum-out sends)\n"
        "  --antex FILE             ANTEX (igs20.atx, the PPP products cache's antex/igs20.atx):\n"
        "                           the base antenna's phase centre offset and variation, by the\n"
        "                           type its RTCM 1033 (or RINEX header) names, taken off its\n"
        "                           observations (LINZ's TRM57971.00: heights 64 mm higher);\n"
        "                           without it they aren't. The rover's own isn't known: its\n"
        "                           positions are its antenna's phase centre's\n"
        "  --rtk static|kinematic   the antenna doesn't move (positions over time), or does (each\n"
        "                           epoch's own); default by --dynamics\n"
        "  --rtk-no-hold            fixes aren't held as constraints\n"
        "  --rtk-float-only         the float solution only: the ambiguities are never fixed\n"
        "                           nor held, and every epoch is Float (the float filter's own\n"
        "                           position, as with every fix turned down); for a base too\n"
        "                           far to fix against, or a check of the float\n"
        "  --rtk-max-km KM[,KM2]    fix only while the base is within KM km on one band (the SDR's\n"
        "                           L1, or a base without a second band) and KM2 on two (an LC29H\n"
        "                           against a base that sends both); one number sets both\n"
        "                           (default 10,15; 30 at most: there's no off). Checked every\n"
        "                           epoch: beyond, RTK is float only (GGA quality 5, tenths of a metre;\n"
        "                           no BIE either) and a fix held as the limit is crossed is\n"
        "                           dropped; it fixes again 1 km back inside. Measured 7 December\n"
        "                           against GeoNet bases 20 to 50 km away: one band fixed wrong by\n"
        "                           up to 3.4 m (14 to 54%% of fixed epochs), two bands 1 to 8\n"
        "                           wrong first fixes a set (up to 3.2 m); near one none. Any\n"
        "                           limit from 5 to 20 km blocks every wrong fix measured; 10 and\n"
        "                           15 rest on GeoNet's station pairs (geodetic receivers on one\n"
        "                           band: right to 20 km, wrong over 25 km) and the double\n"
        "                           differences' atmosphere, not on this receiver's antenna or\n"
        "                           site. Raising them risks wrong fixes\n"
        "  --rtk-bie on|off         while RTK is float, the position given out is the best\n"
        "                           integer equivariant one (BIE): the integer candidates' places\n"
        "                           weighed by how likely each is, where they have nearly all the\n"
        "                           weight between them, else the float's own; still Float (GGA\n"
        "                           quality 5), and fixing is as without it (default on)\n"
        "  --rtk-l1c on|off         a GPS III or QZSS satellite's L1C pilot's code and carrier\n"
        "                           phase in RTK instead of its C/A's, where the base sends its L1C\n"
        "                           too (LINZ's do): quieter code, no half cycle (default on;\n"
        "                           not an LC29H's)\n"
        "  --rtk-arc-gap S          a satellite missing from RTK's epochs for up to S s (whole s)\n"
        "                           keeps its carrier phase arc (its ambiguity) if it's back on the\n"
        "                           same channel and lock id and half cycle flag with no loss of\n"
        "                           lock while the fix is held (default 0: a new arc)\n"
        "  --rtk-arc-gap-cn0 DBHZ   and only if its C/N0 was at least this before (default 0: any)\n"
        "  --rtk-sdr-next           the SDR's candidate settings too, all at once (gnss/rtk_sdr.h;\n"
        "                           not an LC29H's), to try against its settings as they are;\n"
        "                           --rtk-arc-gap 1 --rtk-arc-gap-cn0 38 too where not given (the\n"
        "                           tracking's options aren't in it)\n"
        "  --rtk-late S             RTK's epochs (and the --obs file's) used S s late (up to 2, up\n"
        "                           to a whole number of --epoch-interval; the base's come about\n"
        "                           1 s late anyway), and a satellite whose\n"
        "                           channel loses its lock in that time has a loss of lock at the\n"
        "                           epoch: its phase there was on noise (default 0: as they come)\n"
        "  --rtk-known LAT,LON,H|saved  where the antenna is known to be (H as --ref): the first\n"
        "                           fix held there, static or still, once its own phases agree with\n"
        "                           it (rtk.h's known_*). One 80 mm or more out across or 100 mm up or\n"
        "                           down is turned down; 30 to 50 mm can be taken.\n"
        "                           saved: the place a static hold of 10 minutes was at, one the\n"
        "                           shadow filter agreed with if it was a known place's, which the\n"
        "                           receiver keeps in the state folder's rtk_known.txt (not with\n"
        "                           --no-state); checked so every start\n"
        "  --rtk-set NAME=VALUE     a setting (gnss/rtk.h): ratio, phase_cn0, amb_q, iono_ppm, ...\n"
        "  --verbose                print everything the Octave printed\n"
        "  --gal-bits               print the Galileo bits in 25 bit blocks like gal_test.m\n"
        "  --quiet                  no status lines\n");
}

//a height argument: above the ellipsoid, or above sea level with "msl"
//after it (EGM96's geoid height added)
static double height_arg(const std::string &v,double lat,double lon)
{
    const bool msl=(v.size()>3)&&(v.compare(v.size()-3,3,"msl")==0);
    const double h=atof(v.c_str());
    return msl?h+gnss::geoid_height_egm96(lat,lon):h;
}

static std::vector<std::string> split(const std::string &s,char c)
{
    std::vector<std::string> out;
    std::stringstream ss(s);
    std::string item;
    while(std::getline(ss,item,c))if(!item.empty())out.push_back(item);
    return out;
}

static std::string fmt_tuner(double hz)
{
    char buf[64];
    snprintf(buf,sizeof(buf)," (tuner offset %.0f Hz)",hz);
    return buf;
}

int main(int argc,char *argv[])
{
#if defined(__GLIBC__)
    //(live for hours: the 7.7 MB chunks of samples and the searches' buffers
    //are made and freed on many threads, and glibc kept what each thread's
    //heap had had: on the mini PC the receiver went from 0.8 to 1.1 GB in an
    //hour and kept climbing. Two heaps, and blocks of 1 MB or more mapped
    //and given back when freed: it stayed at 0.45-0.5 GB, with less CPU)
    mallopt(M_ARENA_MAX,2);
    mallopt(M_MMAP_THRESHOLD,1<<20);
#endif
    StreamConfig sc;
    //(the joint carrier tracking, the L1C pilot's PLL with its C/A's and
    //L1C-D's prompts and B1C's pilot with its data's, was the receiver's
    //default from 6 to 9 December. Off again since the live RSP1A A/B of 9
    //Dec (17 pairs, 15-minute blocks): RTK no better (first fix median 99 s
    //on, 69 s off; fixed 80% against 85%; no wrong fix either way), QZSS's
    //breaks a third, but GPS's L1C satellites' C/A breaks ~4x and their
    //unflagged phase jumps 2.6-5x: --joint-l1c and --joint-bds turn them on.
    //The library's StreamConfig default is off too)
    sc.joint_l1c_pll=false;
    sc.joint_bds_pll=false;
    //(RTK on a GPS III or QZSS satellite's L1C pilot where both receivers
    //have it: the SDR's default since 4 December, --rtk-l1c off to go back;
    //an LC29H's RTK doesn't use it)
    sc.rtk_l1c=true;
    std::string state_dir;
    bool no_state=false;
    bool use_sim=false;
    bool use_sdrplay=false;
    SdrplaySettings rsp;
    bool use_rtlsdr=false;
    RtlSdrSettings rtls;
    std::string lc29h_port,lc29h_replay,lc29h_record,lc29h_kept;
    int lc29h_baud=115200;
    bool gal_data=false;
    bool tuner_given=false;
    bool upsample_given=false;
    double sim_duration=40;
    bool exact=false;
    bool search_only=false;
    bool have_what=false;
    bool quiet=false;
    int gui_port=0;
    std::string stop_file;
    NtripBase::Settings ntrip;
    bool caster_needs_password=false;
    std::string gui_listen="127.0.0.1";
    //(--nmea-tcp: its server, on 127.0.0.1 unless told)
    bool nmea_tcp=false;
    NmeaServer::Settings nmea_tcp_set;
    //RTK
    std::string client_target,client_login,client_record,base_rtcm,rtk_mode;
    std::string compact_in;
    //(--compact-from: what --compact-out sends, our own base's measurements
    //("base") or --ntrip-client's corrections ("corrections"); and of
    //those, --compact-signals: the rover's ("rover", "" not given) or all)
    std::string compact_from="base",compact_signals;
    std::vector<std::string> base_obs;
    bool client_gga=false;
    //(--ntrip-relay-mount: the caster's mountpoint passing on --ntrip-client's
    //corrections; --ntrip-relay-only: and they're for that alone, not RTK here)
    std::string relay_mount;
    bool relay_only=false;
    bool have_base_pos=false;
    std::string base_datum;
    std::string antex_file;   //(--antex: the base antenna's calibration)
    double base_pos[3]={0,0,0};
    double rtk_known[3]={NAN,NAN,NAN};
    bool rtk_hold=true;
    bool rtk_float_only=false;
    double rtk_max_km[2]={NAN,NAN};//(--rtk-max-km: one band's, two bands'; NAN: the defaults)
    std::string rtk_bie;      //(--rtk-bie on|off; empty: the input's own, on)
    bool rtk_sdr_next=false;
    bool rtk_arc_gap_given=false,rtk_arc_gap_cn0_given=false;
    std::vector<std::pair<std::string,double>> rtk_sets;
    bool obs_interval_given=false;
    for(int i=1;i<argc;i++)
    {
        std::string a=argv[i];
        auto next=[&](const char *what)->std::string
        {
            if(i+1>=argc)
            {
                fprintf(stderr,"%s needs a value\n",what);
                exit(1);
            }
            return argv[++i];
        };
        if((a=="-h")||(a=="--help"))
        {
            usage();
            return 0;
        }
        else if(a=="--version")
        {
            //(the first line for programs, jgnss's About: its UTC build time and git commit)
            printf("gnss_receiver %s %s\n%s\n",build_time_utc,build_git,build_summary().c_str());
            return 0;
        }
        else if(a=="--file")sc.wav_filename=next("--file");
        else if(a=="--raw")sc.raw_filename=next("--raw");
        else if(a=="--tcp")sc.tcp=next("--tcp");
        else if(a=="--sim")use_sim=true;
        else if(a=="--sdrplay")use_sdrplay=true;
        else if(a=="--lc29h")lc29h_port=next("--lc29h");
        else if(a=="--lc29h-baud")lc29h_baud=atoi(next("--lc29h-baud").c_str());
        else if(a=="--lc29h-replay")lc29h_replay=next("--lc29h-replay");
        else if(a=="--lc29h-record")lc29h_record=next("--lc29h-record");
        else if(a=="--lc29h-start")
        {
            sc.lc29h_start=next("--lc29h-start");
            if((sc.lc29h_start!="cold")&&(sc.lc29h_start!="warm")&&(sc.lc29h_start!="hot"))
            {
                fprintf(stderr,"--lc29h-start is cold, warm or hot\n");
                return 1;
            }
        }
        else if(a=="--list-serial")
        {
            //(one a line: the name to open, a tab, what it is)
            for(const SerialPort::Info &x:SerialPort::list())printf("%s\t%s\n",x.name.c_str(),x.description.c_str());
            return 0;
        }
        else if(a=="--rf")
        {
            rsp.rf_hz=atof(next("--rf").c_str());
            rtls.rf_hz=rsp.rf_hz;
        }
        else if(a=="--bias-t")
        {
            rsp.bias_t=true;
            rtls.bias_t=true;
        }
        else if(a=="--rtlsdr")use_rtlsdr=true;
        else if(a=="--rtl-gain")rtls.gain_db=atof(next("--rtl-gain").c_str());
        else if(a=="--rtl-rate")rtls.fs=atof(next("--rtl-rate").c_str());
        else if(a=="--rtl-index")rtls.index=atoi(next("--rtl-index").c_str());
        else if(a=="--rtl-serial")rtls.serial=next("--rtl-serial");
        else if(a=="--lna")rsp.lna_state=atoi(next("--lna").c_str());
        else if(a=="--gr")rsp.gain_reduction_db=atoi(next("--gr").c_str());
        else if(a=="--agc-dbfs")rsp.agc_setpoint_dbfs=atoi(next("--agc-dbfs").c_str());
        else if(a=="--bandwidth")rsp.bandwidth_khz=atoi(next("--bandwidth").c_str());
        else if(a=="--sdrplay-rate")rsp.fs=atof(next("--sdrplay-rate").c_str());
        else if(a=="--sdrplay-serial")rsp.serial=next("--sdrplay-serial");
        else if(a=="--isoch")rsp.bulk=false;
        else if(a=="--sim-duration")sim_duration=atof(next("--sim-duration").c_str());
        else if(a=="--gal-coherent-ms")sc.galileo_coherent_ms=atoi(next("--gal-coherent-ms").c_str());
        else if(a=="--octave-loops")sc.fine_acquisition=false;
        else if(a=="--no-vector")sc.vector_tracking=false;
        else if(a=="--no-rough-time")sc.rough_time=false;
        else if(a=="--keep-repeats")sc.blank_repeats=false;
        else if(a=="--numbering-test")sc.numbering_test=next("--numbering-test");
        else if(a=="--no-bit-prediction")sc.predict_bits=false;
        else if(a=="--gps-known-ms")sc.gps_known_coherent_ms=atoi(next("--gps-known-ms").c_str());
        else if(a=="--ca-half-reset")sc.ca_half_reset=true;
        else if(a=="--ca-half-bits")
        {
            //(fewer than 20 is little more than the polarity's vote)
            const int n=atoi(next("--ca-half-bits").c_str());
            sc.ca_half_bits=(n>0)?std::max(20,n):0;
        }
        else if(a=="--ca-vote-after-wait")sc.ca_vote_after_wait=true;
        else if(a=="--ca-half-tlm")sc.ca_half_tlm=true;
        else if(a=="--pll-fade-freeze")sc.pll_fade_freeze=true;
        else if(a=="--pilot-restart-predicted")sc.restart_predicted=true;
        else if(a=="--gal-data-pll")sc.gal_data_pll=true;
        else if(a=="--joint-l1c")sc.joint_l1c_pll=true;
        else if(a=="--joint-l1c-off")sc.joint_l1c_pll=false;
        else if(a=="--joint-bds")sc.joint_bds_pll=true;
        else if(a=="--joint-bds-off")sc.joint_bds_pll=false;
        else if(a=="--bds-coherent-ms")sc.beidou_coherent_ms=atoi(next("--bds-coherent-ms").c_str());
        else if(a=="--fixed-loops")sc.carrier_kf=false;
        else if(a=="--no-decode")sc.decode_nav=false;
        else if(a=="--epoch-interval")sc.epoch_interval=atof(next("--epoch-interval").c_str());
        else if(a=="--fix-rate")
        {
            sc.fix_rate=atof(next("--fix-rate").c_str());
            if(!(sc.fix_rate>=1)||!(sc.fix_rate<=20)||(std::abs(1/sc.fix_rate*20-std::round(1/sc.fix_rate*20))>1e-6))
            {
                fprintf(stderr,"--fix-rate: 1, 2, 4, 5, 10 or 20 (a whole number of 1/20 s apart)\n");
                return 1;
            }
        }
        else if(a=="--elevation-mask")sc.elevation_mask=atof(next("--elevation-mask").c_str());
        else if(a=="--elevation-hysteresis")sc.elevation_hysteresis=atof(next("--elevation-hysteresis").c_str());
        else if(a=="--cn0-mask")sc.cn0_mask=atof(next("--cn0-mask").c_str());
        else if(a=="--cn0-hysteresis")sc.cn0_hysteresis=atof(next("--cn0-hysteresis").c_str());
        else if(a=="--smoothing")sc.smoothing=atof(next("--smoothing").c_str());
        else if(a=="--multipath-window")sc.multipath_window=atof(next("--multipath-window").c_str());
        else if(a=="--l1c")
        {
            sc.l1c=next("--l1c");
            if((sc.l1c!="auto")&&(sc.l1c!="off"))
            {
                fprintf(stderr,"--l1c is auto or off\n");
                return 1;
            }
        }
        else if(a=="--l1c-aiding")
        {
            const std::string v=next("--l1c-aiding");
            if((v!="on")&&(v!="off"))
            {
                fprintf(stderr,"--l1c-aiding is on or off\n");
                return 1;
            }
            sc.l1c_aiding=(v=="on");
        }
        else if(a=="--narrow-channel-search")
        {
            const std::string v=next("--narrow-channel-search");
            if((v!="on")&&(v!="off"))
            {
                fprintf(stderr,"--narrow-channel-search is on or off\n");
                return 1;
            }
            sc.narrow_channel_search=(v=="on");
        }
        else if(a=="--sbas-service-area")
        {
            const std::string v=next("--sbas-service-area");
            if((v!="on")&&(v!="off"))
            {
                fprintf(stderr,"--sbas-service-area is on or off\n");
                return 1;
            }
            sc.sbas_service_area=(v=="on");
        }
        else if(a=="--sbas")
        {
            sc.sbas=next("--sbas");
            bool on;
            std::vector<int> prns;
            std::string why;
            if(!sbas_parse_setting(sc.sbas,on,prns,why))
            {
                fprintf(stderr,"%s\n",why.c_str());
                return 1;
            }
        }
        else if(a=="--no-qzss")sc.qzss=false;
        else if(a=="--no-beidou")sc.beidou=false;
        else if(a=="--cn0-deficit")sc.cn0_deficit=true;
        else if(a=="--gui-port")gui_port=atoi(next("--gui-port").c_str());
        else if(a=="--stop-file")stop_file=next("--stop-file");
        else if(a=="--ntrip-caster")
        {
            std::string v=next("--ntrip-caster");
            const size_t c=v.rfind(':');
            if(c!=std::string::npos)
            {
                ntrip.caster_settings.host=v.substr(0,c);
                v=v.substr(c+1);
            }
            ntrip.caster_settings.port=atoi(v.c_str());
            if(ntrip.caster_settings.port<=0)
            {
                fprintf(stderr,"--ntrip-caster needs a port\n");
                return 1;
            }
            ntrip.caster=true;
        }
        else if(a=="--ntrip-mount")ntrip.caster_settings.mount=next("--ntrip-mount");
        else if(a=="--ntrip-relay-mount")relay_mount=next("--ntrip-relay-mount");
        else if(a=="--ntrip-relay-only")relay_only=true;
        else if(a=="--ntrip-require-password")caster_needs_password=true;
        else if(a=="--ntrip-user")
        {
            //(USER, the password from the environment's
            //GNSS_NTRIP_CASTER_PASSWORD, or USER:PASSWORD as before)
            const std::string v=next("--ntrip-user");
            const size_t c=v.find(':');
            if(c==std::string::npos)
            {
                const char *pw=getenv("GNSS_NTRIP_CASTER_PASSWORD");
                if(!pw||!*pw)
                {
                    fprintf(stderr,"--ntrip-user USER needs the password in GNSS_NTRIP_CASTER_PASSWORD (or USER:PASSWORD)\n");
                    return 1;
                }
                ntrip.caster_settings.user=v;
                ntrip.caster_settings.password=pw;
            }
            else
            {
                ntrip.caster_settings.user=v.substr(0,c);
                ntrip.caster_settings.password=v.substr(c+1);
            }
        }
        else if(a=="--ntrip-client")client_target=next("--ntrip-client");
        else if(a=="--ntrip-login")client_login=next("--ntrip-login");
        else if(a=="--ntrip-gga")client_gga=true;
        else if(a=="--ntrip-record")client_record=next("--ntrip-record");
        else if(a=="--base-rtcm")base_rtcm=next("--base-rtcm");
        else if(a=="--compact-in")compact_in=next("--compact-in");
        else if(a=="--compact-out")ntrip.compact_out=next("--compact-out");
        else if(a=="--compact-rate")
        {
            const std::string v=next("--compact-rate");
            if(!compact_parse_rate(v,ntrip.compact.rate))
            {
                fprintf(stderr,"--compact-rate is bytes a second or a preset (air-0.3k ... air-19.2k, sf12-125 ... sf7-125)\n");
                return 1;
            }
        }
        else if(a=="--compact-packet")
        {
            ntrip.compact.max_packet=atoi(next("--compact-packet").c_str());
            if((ntrip.compact.max_packet<compact_min_packet)||(ntrip.compact.max_packet>compact_max_packet_limit))
            {
                fprintf(stderr,"--compact-packet is %d..%d bytes\n",compact_min_packet,compact_max_packet_limit);
                return 1;
            }
        }
        else if(a=="--compact-every")
        {
            ntrip.compact.every=atoi(next("--compact-every").c_str());
            if((ntrip.compact.every<1)||(ntrip.compact.every>30))
            {
                fprintf(stderr,"--compact-every is 1..30 s\n");
                return 1;
            }
        }
        else if(a=="--compact-whole")ntrip.compact.whole=true;
        else if(a=="--compact-from")
        {
            compact_from=next("--compact-from");
            if((compact_from!="base")&&(compact_from!="corrections")){fprintf(stderr,"--compact-from is base or corrections\n");return 1;}
        }
        else if(a=="--compact-signals")
        {
            compact_signals=next("--compact-signals");
            if((compact_signals!="rover")&&(compact_signals!="all")){fprintf(stderr,"--compact-signals is rover or all\n");return 1;}
        }
        else if(a=="--compact-eph")
        {
            const std::string v=next("--compact-eph");
            if((v!="on")&&(v!="off")){fprintf(stderr,"--compact-eph is on or off\n");return 1;}
            ntrip.compact.ephemerides=(v=="on");
        }
        else if(a=="--antex")antex_file=next("--antex");
        else if(a=="--base-obs")base_obs.push_back(next("--base-obs"));
        else if(a=="--base-datum")base_datum=next("--base-datum");
        else if(a=="--base-pos")
        {
            if(sscanf(next("--base-pos").c_str(),"%lf,%lf,%lf",&base_pos[0],&base_pos[1],&base_pos[2])!=3)
            {
                fprintf(stderr,"--base-pos needs X,Y,Z (ECEF, m)\n");
                return 1;
            }
            have_base_pos=true;
        }
        else if(a=="--rtk")
        {
            rtk_mode=next("--rtk");
            if((rtk_mode!="static")&&(rtk_mode!="kinematic"))
            {
                fprintf(stderr,"--rtk is static or kinematic\n");
                return 1;
            }
        }
        else if(a=="--rtk-no-hold")rtk_hold=false;
        else if(a=="--rtk-float-only")rtk_float_only=true;
        else if(a=="--rtk-max-km")
        {
            if(!rtk_max_km_parse(next("--rtk-max-km"),rtk_max_km))
            {
                fprintf(stderr,"--rtk-max-km needs KM or KM,KM2: km above 0 and %g at most (one band's, two bands'; default 10,15)\n",rtk_max_km_limit);
                return 1;
            }
        }
        else if(a=="--rtk-bie")
        {
            rtk_bie=next("--rtk-bie");
            if((rtk_bie!="on")&&(rtk_bie!="off"))
            {
                fprintf(stderr,"--rtk-bie is on or off\n");
                return 1;
            }
        }
        else if(a=="--rtk-l1c")
        {
            const std::string v=next("--rtk-l1c");
            if((v!="on")&&(v!="off"))
            {
                fprintf(stderr,"--rtk-l1c is on or off\n");
                return 1;
            }
            sc.rtk_l1c=(v=="on");
        }
        else if(a=="--rtk-arc-gap")
        {
            sc.rtk_arc_gap=atof(next("--rtk-arc-gap").c_str());
            rtk_arc_gap_given=true;
            if(!(sc.rtk_arc_gap>=0)||!(sc.rtk_arc_gap<=10)||(sc.rtk_arc_gap!=std::floor(sc.rtk_arc_gap)))
            {
                fprintf(stderr,"--rtk-arc-gap: whole s, 0 to 10\n");
                return 1;
            }
        }
        else if(a=="--rtk-arc-gap-cn0")
        {
            sc.rtk_arc_gap_cn0=atof(next("--rtk-arc-gap-cn0").c_str());
            rtk_arc_gap_cn0_given=true;
            if(!(sc.rtk_arc_gap_cn0>=0)||!(sc.rtk_arc_gap_cn0<=60))
            {
                fprintf(stderr,"--rtk-arc-gap-cn0: 0 to 60 dB-Hz\n");
                return 1;
            }
        }
        else if(a=="--rtk-sdr-next")rtk_sdr_next=true;
        else if(a=="--rtk-late")
        {
            sc.rtk_late=atof(next("--rtk-late").c_str());
            if(!(sc.rtk_late>=0)||!(sc.rtk_late<=2))
            {
                fprintf(stderr,"--rtk-late: 0 to 2 s\n");
                return 1;
            }
        }
        else if(a=="--rtk-known")
        {
            const std::string v=next("--rtk-known");
            if(v=="saved")sc.rtk_known_saved=true;
            else
            {
                std::vector<std::string> w=split(v,',');
                if(w.size()!=3)
                {
                    fprintf(stderr,"--rtk-known needs lat,lon,height or saved\n");
                    return 1;
                }
                for(int j=0;j<3;j++)rtk_known[j]=atof(w[j].c_str());
                rtk_known[2]=height_arg(w[2],rtk_known[0],rtk_known[1]);
            }
        }
        else if(a=="--rtk-set")
        {
            const std::string v=next("--rtk-set");
            const size_t e=v.find('=');
            RtkSettings probe;
            if((e==std::string::npos)||!rtk_set(probe,v.substr(0,e),0))
            {
                fprintf(stderr,"--rtk-set needs NAME=VALUE, NAME one of RtkSettings's (gnss/rtk.h)\n");
                return 1;
            }
            rtk_sets.push_back({v.substr(0,e),atof(v.substr(e+1).c_str())});
        }
        else if(a=="--rtcm")ntrip.rtcm_filename=next("--rtcm");
        else if(a=="--rtcm-msm")
        {
            ntrip.msm=atoi(next("--rtcm-msm").c_str());
            if((ntrip.msm!=4)&&(ntrip.msm!=7))
            {
                fprintf(stderr,"--rtcm-msm is 4 or 7\n");
                return 1;
            }
        }
        else if(a=="--rtcm-station")ntrip.station=atoi(next("--rtcm-station").c_str())&4095;
        else if(a=="--rtcm-eph")
        {
            ntrip.eph_gps=ntrip.eph_qzss=ntrip.eph_galileo=ntrip.eph_beidou=false;
            for(const std::string &x:split(next("--rtcm-eph"),','))
            {
                if(x=="gps")ntrip.eph_gps=true;
                else if(x=="qzss")ntrip.eph_qzss=true;
                else if(x=="gal")ntrip.eph_galileo=true;
                else if(x=="bds")ntrip.eph_beidou=true;
                else if(x=="all")ntrip.eph_gps=ntrip.eph_qzss=ntrip.eph_galileo=ntrip.eph_beidou=true;
                else if(x!="none")
                {
                    fprintf(stderr,"--rtcm-eph is a list of gps, qzss, gal and bds, or all or none\n");
                    return 1;
                }
            }
        }
        else if(a=="--base")
        {
            std::vector<std::string> v=split(next("--base"),',');
            if(v.size()!=3)
            {
                fprintf(stderr,"--base needs lat,lon,height\n");
                return 1;
            }
            for(int j=0;j<3;j++)ntrip.lla[j]=atof(v[j].c_str());
            ntrip.lla[2]=height_arg(v[2],ntrip.lla[0],ntrip.lla[1]);
            ntrip.have_position=true;
        }
        else if(a=="--base-survey")ntrip.survey_s=atof(next("--base-survey").c_str());
        else if(a=="--base-datum-out")
        {
            const std::string v=next("--base-datum-out");
            const DatumDef *d=datum_find(v);
            if(!d)
            {
                fprintf(stderr,"--base-datum-out: no datum %s (gnss_datum --list names them)\n",v.c_str());
                return 1;
            }
            ntrip.datum_out=d->name;
        }
        else if(a=="--gui-listen")gui_listen=next("--gui-listen");
        else if(a=="--no-gps")sc.gps=false;
        else if(a=="--no-galileo")sc.galileo=false;
        else if(a=="--dynamics")sc.dynamics=next("--dynamics");
        else if(a=="--graphic")sc.graphic=true;
        else if(a=="--no-kalman")sc.kalman=false;
        else if(a=="--iono")
        {
            sc.iono_model=next("--iono");
            if((sc.iono_model!="auto")&&(sc.iono_model!="klobuchar")&&(sc.iono_model!="nequick")&&(sc.iono_model!="bdgim")&&(sc.iono_model!="dual"))
            {
                fprintf(stderr,"--iono is auto, klobuchar, nequick, bdgim or dual (an LC29H's)\n");
                return 1;
            }
        }
        else if(a=="--biases")sc.biases_file=next("--biases");
        else if(a=="--no-bias-download")sc.no_bias_download=true;
        else if(a=="--bias-url")bias_set_url_template(next("--bias-url"));
        else if(a=="--iono-dual-min")sc.iono_dual_min=atoi(next("--iono-dual-min").c_str());
        else if(a=="--iono-dual-l5")sc.iono_dual_l5=true;
        else if(a=="--iono-dual-l1")sc.iono_dual_l5=false;
        else if(a=="--obs")sc.obs_filename=next("--obs");
        else if(a=="--obs-interval")
        {
            sc.obs_interval=atof(next("--obs-interval").c_str());
            obs_interval_given=true;
        }
        else if(a=="--obs-daily")sc.obs_daily_dir=next("--obs-daily");
        else if(a=="--obs-daily-interval")sc.obs_daily_interval=atof(next("--obs-daily-interval").c_str());
        else if(a=="--marker")sc.marker_name=next("--marker");
        else if(a=="--marker-number")sc.marker_number=atoi(next("--marker-number").c_str());
        else if(a=="--receiver-number")sc.receiver_number=atoi(next("--receiver-number").c_str());
        else if(a=="--country")sc.country=next("--country");
        else if(a=="--antenna")sc.antenna_type=next("--antenna");
        else if(a=="--antenna-delta")
        {
            const std::string v=next("--antenna-delta");
            if(sscanf(v.c_str(),"%lf,%lf,%lf",&sc.antenna_delta[0],&sc.antenna_delta[1],&sc.antenna_delta[2])!=3)
            {
                fprintf(stderr,"--antenna-delta is H,E,N in metres, e.g. 0.055,0,0\n");
                return 1;
            }
        }
        else if(a=="--receiver")sc.receiver_type=next("--receiver");
        else if(a=="--nav-out")sc.nav_out_filename=next("--nav-out");
        else if(a=="--sbas-log")sc.sbas_log_filename=next("--sbas-log");
        else if(a=="--nav-out-version")
        {
            sc.nav_out_version=atoi(next("--nav-out-version").c_str());
            if((sc.nav_out_version!=3)&&(sc.nav_out_version!=4))
            {
                fprintf(stderr,"--nav-out-version is 3 or 4\n");
                return 1;
            }
        }
        else if(a=="--state")state_dir=next("--state");
        else if(a=="--no-state")no_state=true;
        else if(a=="--state-every")sc.state_every_s=atof(next("--state-every").c_str());
        else if(a=="--almanac")sc.almanac_filename=next("--almanac");
        else if(a=="--cold")sc.warm_start=false;
        else if(a=="--approx")
        {
            std::vector<std::string> v=split(next("--approx"),',');
            if(v.size()!=3)
            {
                fprintf(stderr,"--approx needs lat,lon,height\n");
                return 1;
            }
            for(int j=0;j<3;j++)sc.approx_lla[j]=atof(v[j].c_str());
            sc.approx_lla[2]=height_arg(v[2],sc.approx_lla[0],sc.approx_lla[1]);
            sc.have_approx=true;
        }
        else if(a=="--time")
        {
            std::string t=next("--time");
            int y,mo,d,h,mi;
            double sec;
            if(sscanf(t.c_str(),"%d-%d-%dT%d:%d:%lf",&y,&mo,&d,&h,&mi,&sec)!=6)
            {
                fprintf(stderr,"--time needs YYYY-MM-DDTHH:MM:SS (UTC)\n");
                return 1;
            }
            gps_time_from_calendar(y,mo,d,h,mi,sec+sc.leap_seconds,sc.approx_week,sc.approx_tow);
        }
        else if(a=="--format")
        {
            if(!parse_sample_format(next("--format"),sc.format))
            {
                fprintf(stderr,"--format needs s16, u8 or f32\n");
                return 1;
            }
        }
        else if(a=="--rate")sc.sample_rate=atof(next("--rate").c_str());
        else if(a=="--realtime")sc.realtime=true;
        else if(a=="--seconds")sc.seconds=atof(next("--seconds").c_str());
        else if(a=="--offset")sc.offset_seconds=atof(next("--offset").c_str());
        else if(a=="--upsample")
        {
            upsample_given=true;
            sc.upsample=atoi(next("--upsample").c_str());
            if((sc.upsample<1)||(sc.upsample>8))
            {
                fprintf(stderr,"--upsample is 1 to 8\n");
                return 1;
            }
        }
        else if(a=="--svs")
        {
            for(const std::string &s:split(next("--svs"),','))
            {
                SatId id;
                if(!SatId::parse(s,id))
                {
                    fprintf(stderr,"bad satellite \"%s\". use G12 for GPS or E11 for Galileo\n",s.c_str());
                    return 1;
                }
                sc.svs.push_back(id);
            }
            have_what=true;
        }
        else if(a=="--search")
        {
            //a comma separated list: gps, gal, bds, all
            std::string v=next("--search");
            size_t p=0;
            while(p<=v.size())
            {
                size_t c=v.find(',',p);
                if(c==std::string::npos)c=v.size();
                const std::string w=v.substr(p,c-p);
                p=c+1;
                if((w=="gps")||(w=="all"))sc.search_gps=true;
                if((w=="gal")||(w=="galileo")||(w=="all"))sc.search_galileo=true;
                if((w=="bds")||(w=="beidou")||(w=="all"))sc.search_beidou=true;
                if((w!="gps")&&(w!="gal")&&(w!="galileo")&&(w!="bds")&&(w!="beidou")&&(w!="all"))
                {
                    fprintf(stderr,"--search takes gps, gal, bds or all (or a list: gps,bds)\n");
                    return 1;
                }
            }
            have_what=true;
        }
        else if(a=="--fix-systems")
        {
            std::string v=next("--fix-systems");
            sc.fix_gps=sc.fix_galileo=sc.fix_beidou=false;
            size_t p=0;
            while(p<=v.size())
            {
                size_t c=v.find(',',p);
                if(c==std::string::npos)c=v.size();
                const std::string w=v.substr(p,c-p);
                p=c+1;
                if((w=="gps")||(w=="all"))sc.fix_gps=true;
                else if((w=="gal")||(w=="galileo"))sc.fix_galileo=true;
                else if((w=="bds")||(w=="beidou"))sc.fix_beidou=true;
                if(w=="all")sc.fix_galileo=sc.fix_beidou=true;
                if((w!="gps")&&(w!="gal")&&(w!="galileo")&&(w!="bds")&&(w!="beidou")&&(w!="all"))
                {
                    fprintf(stderr,"--fix-systems takes gps, gal, bds or all (or a list: gal,bds)\n");
                    return 1;
                }
            }
        }
        else if(a=="--search-interval")sc.search_interval=atof(next("--search-interval").c_str());
        else if(a=="--search-ms")
        {
            std::string v=next("--search-ms");
            size_t c=v.find(',');
            sc.search_gps_ms=atof(v.substr(0,c).c_str());
            if(c!=std::string::npos)
            {
                const std::string rest=v.substr(c+1);
                const size_t c2=rest.find(',');
                sc.search_gal_ms=atof(rest.substr(0,c2).c_str());
                if(c2!=std::string::npos)sc.search_bds_ms=atof(rest.substr(c2+1).c_str());
            }
            if(!(sc.search_gps_ms>=10)||!(sc.search_gal_ms>=4)||!(sc.search_bds_ms>=10))
            {
                fprintf(stderr,"--search-ms needs at least 10 ms for GPS, 4 for Galileo and 10 for BeiDou\n");
                return 1;
            }
        }
        else if(a=="--search-hz")sc.search_max_hz=atof(next("--search-hz").c_str());
        else if(a=="--osc-ppm")sc.osc_ppm=atof(next("--osc-ppm").c_str());
        else if(a=="--max-speed")sc.max_speed=atof(next("--max-speed").c_str());
        else if(a=="--learn-after")sc.learn_settle_s=atof(next("--learn-after").c_str());
        else if(a=="--no-lo-code-aiding")sc.lo_to_code_aiding=false;
        else if(a=="--dc-block")sc.dc_block_dbhz=atof(next("--dc-block").c_str());
        else if(a=="--search-only")search_only=true;
        else if(a=="--tuner-offset")
        {
            sc.tuner_frequency_offset_for_carrier_aiding=atof(next("--tuner-offset").c_str());
            tuner_given=true;
        }
        else if(a=="--no-carrier-aiding")sc.use_carrier_aiding=false;
        else if(a=="--gal-data")gal_data=true;
        else if(a=="--gal-bits")sc.print_galileo_bits=true;
        else if(a=="--threads")sc.threads=atoi(next("--threads").c_str());
        else if(a=="--exact")exact=true;
        else if(a=="--nav")sc.nav_filename=next("--nav");
        else if(a=="--week")sc.gps_week=atoi(next("--week").c_str());
        else if(a=="--ref")
        {
            std::vector<std::string> v=split(next("--ref"),',');
            if(v.size()!=3)
            {
                fprintf(stderr,"--ref needs lat,lon,height\n");
                return 1;
            }
            for(int j=0;j<3;j++)sc.reference_lla[j]=atof(v[j].c_str());
            sc.reference_lla[2]=height_arg(v[2],sc.reference_lla[0],sc.reference_lla[1]);
            sc.have_reference=true;
        }
        else if(a=="--no-clock")sc.corrections.use_clock_correction=false;
        else if(a=="--no-rel")sc.corrections.use_relativistic_correction=false;
        else if(a=="--no-tgd")sc.corrections.use_tgd_correction=false;
        else if(a=="--no-sagnac")sc.corrections.use_sagnac_correction=false;
        else if(a=="--no-iono")sc.corrections.use_ionospheric_correction=false;
        else if(a=="--no-tropo")sc.corrections.use_tropospheric_correction=false;
        else if(a=="--nmea")sc.nmea_filename=next("--nmea");
        else if(a=="--nmea-tcp")
        {
            //([ADDR:]PORT: an IPv6 address in brackets, [::1]:10110)
            std::string v=next("--nmea-tcp");
            const size_t c=v.rfind(':');
            if(c!=std::string::npos)
            {
                nmea_tcp_set.host=v.substr(0,c);
                v=v.substr(c+1);
            }
            const std::string &h=nmea_tcp_set.host;
            const bool port_ok=!v.empty()&&(v.size()<=5)&&(v.find_first_not_of("0123456789")==std::string::npos)&&(atoi(v.c_str())<=65535);
            const bool host_ok=!h.empty()&&((h.find(':')==std::string::npos)||((h.front()=='[')&&(h.back()==']')));
            if(!port_ok||!host_ok)
            {
                fprintf(stderr,"--nmea-tcp is [ADDRESS:]PORT: 10110, 192.168.1.10:10110, *:10110 (every address), [::1]:10110\n");
                return 1;
            }
            nmea_tcp_set.port=atoi(v.c_str());
            nmea_tcp=true;
        }
        else if(a=="--nmea-extra")sc.nmea_extra=true;
        else if(a=="--out")sc.out_dir=next("--out");
        else if(a=="--status")sc.status_interval=atof(next("--status").c_str());
        else if(a=="--verbose")sc.verbose=true;
        else if(a=="--quiet")quiet=true;
        else
        {
            fprintf(stderr,"unknown option %s\n\n",a.c_str());
            usage();
            return 1;
        }
    }
    //(the daily files: 30 s unless --obs-daily-interval says otherwise; not
    //the --obs file's interval, which the GUI sets for that file alone)
    (void)obs_interval_given;
    const bool use_lc29h=!lc29h_port.empty()||!lc29h_replay.empty();
    //(--rtk-sdr-next: its --rtk-arc-gap and --rtk-arc-gap-cn0 where not given)
    if(!use_lc29h)rtk_sdr_arc_gap(rtk_sdr_next,sc.rtk_arc_gap,sc.rtk_arc_gap_cn0,rtk_arc_gap_given,rtk_arc_gap_cn0_given);
    if((sc.rtk_arc_gap_cn0>0)&&!(sc.rtk_arc_gap>0))
    {
        fprintf(stderr,"--rtk-arc-gap-cn0: with --rtk-arc-gap only\n");
        return 1;
    }
    if((sc.iono_model=="dual")&&!use_lc29h)
    {
        fprintf(stderr,"--iono dual is for a module with two bands (--lc29h)\n");
        return 1;
    }
    if(rtk_sdr_next&&use_lc29h)
    {
        fprintf(stderr,"--rtk-sdr-next is for the SDR, not --lc29h\n");
        return 1;
    }
    if(rtk_sdr_next&&client_target.empty()&&base_rtcm.empty()&&base_obs.empty())
    {
        fprintf(stderr,"--rtk-sdr-next is for RTK: a base (--ntrip-client, --base-rtcm or --base-obs)\n");
        return 1;
    }
    if(rtk_float_only&&client_target.empty()&&base_rtcm.empty()&&base_obs.empty())
    {
        fprintf(stderr,"--rtk-float-only is for RTK: a base (--ntrip-client, --base-rtcm or --base-obs)\n");
        return 1;
    }
    if(std::isfinite(rtk_max_km[0])&&client_target.empty()&&base_rtcm.empty()&&base_obs.empty())
    {
        fprintf(stderr,"--rtk-max-km is for RTK: a base (--ntrip-client, --base-rtcm or --base-obs)\n");
        return 1;
    }
    const bool rtk_known_on=sc.rtk_known_saved||std::isfinite(rtk_known[0]);
    if(rtk_known_on&&use_lc29h)
    {
        fprintf(stderr,"--rtk-known is for the SDR, not --lc29h\n");
        return 1;
    }
    if(rtk_known_on&&client_target.empty()&&base_rtcm.empty()&&base_obs.empty())
    {
        fprintf(stderr,"--rtk-known is for RTK: a base (--ntrip-client, --base-rtcm or --base-obs)\n");
        return 1;
    }
    //(--ntrip-relay-mount: the caster's, of --ntrip-client's stream; a single
    //base's only, so never with a GGA sent up)
    //(--compact-from corrections: --ntrip-client's stream to the radio, not
    //our base's: its own sender below (compact_corr_out), our base's none.
    //A single base's stream, as the relay's)
    const bool compact_corr=(compact_from=="corrections");
    std::string compact_corr_out;
    if(compact_corr)
    {
        const char *why=ntrip.compact_out.empty()?"sends --ntrip-client's corrections to --compact-out's link: there's no --compact-out":
                        (client_target.empty()?"sends --ntrip-client's corrections: there's no --ntrip-client":
                        (client_gga?"sends a single base's stream: not with --ntrip-gga (a network's virtual station is made for one rover's position)":nullptr));
        if(why)
        {
            fprintf(stderr,"--compact-from corrections %s\n",why);
            return 1;
        }
        compact_corr_out=ntrip.compact_out;
        ntrip.compact_out.clear();
    }
    else if(!compact_signals.empty())
    {
        fprintf(stderr,"--compact-signals is with --compact-from corrections (our own base sends the signals it measures)\n");
        return 1;
    }
    if(relay_only&&relay_mount.empty()&&!compact_corr)
    {
        fprintf(stderr,"--ntrip-relay-only is with --ntrip-relay-mount NAME or --compact-from corrections\n");
        return 1;
    }
    if(!relay_mount.empty())
    {
        const char *why=!ntrip.caster?"needs the caster it's a mountpoint of (--ntrip-caster)":
                        (client_target.empty()?"passes on --ntrip-client's corrections: there's no --ntrip-client":
                        (client_gga?"passes on a single base's stream: not with --ntrip-gga (a network's virtual station is made for one rover's position)":
                        ((relay_mount==ntrip.caster_settings.mount)?"must differ from the caster's own mountpoint (--ntrip-mount)":nullptr)));
        if(why)
        {
            fprintf(stderr,"--ntrip-relay-mount %s %s\n",relay_mount.c_str(),why);
            return 1;
        }
    }
    if(relay_only&&(rtk_sdr_next||rtk_float_only||std::isfinite(rtk_max_km[0])||rtk_known_on))
    {
        fprintf(stderr,"--ntrip-relay-only: --ntrip-client's corrections are passed on, not used for RTK here: no --rtk-... options\n");
        return 1;
    }
    int inputs=(!sc.wav_filename.empty())+(!sc.raw_filename.empty())+(!sc.tcp.empty())+use_sim+use_sdrplay+use_rtlsdr+(!lc29h_port.empty())+(!lc29h_replay.empty());
    if((inputs!=1)||(!have_what&&!use_lc29h))
    {
        usage();
        return 1;
    }
    //(something left to track once the systems turned off are out)
    if(!use_lc29h)
    {
        bool any=(sc.search_gps&&sc.gps)||(sc.search_galileo&&sc.galileo)||(sc.search_beidou&&sc.beidou);
        for(const SatId &x:sc.svs)any|=((x.system==System::GPS)&&sc.gps)||((x.system==System::Galileo)&&sc.galileo)||((x.system==System::BeiDou)&&sc.beidou);
        if(!any)
        {
            fprintf(stderr,"nothing to track: the systems searched for or given with --svs are all turned off\n");
            return 1;
        }
    }
    if(!no_state)
    {
        if(!state_dir.empty())sc.state_dir=state_dir;
        else if(!use_sim)
        {
            const char *home=getenv("HOME");
            if(!home)home=getenv("USERPROFILE");
            if(home)sc.state_dir=std::string(home)+"/.gnss_receiver";
            //(an RTL-SDR's oscillator offset and delays aren't the RSP's: a
            //folder of its own, as the GUI keeps one for each input)
            if(home&&use_rtlsdr)
            {
                sc.state_dir+="/rtlsdr";
                std::error_code ec;
                std::filesystem::create_directories(sc.state_dir,ec);
            }
        }
    }
    if(sc.rtk_known_saved&&sc.state_dir.empty())
    {
        fprintf(stderr,"--rtk-known saved needs a state folder (--state; not --no-state)\n");
        return 1;
    }
    std::unique_ptr<SimSource> sim;
    if(use_sim)
    {
        SimScenario scenario=SimScenario::standard();
        scenario.duration=sim_duration;
        sim=std::make_unique<SimSource>(scenario,sc.threads);
        sc.source=sim.get();
        if(exact)
        {
            fprintf(stderr,"--exact only works with --file\n");
            return 1;
        }
    }
    SdrplaySource sdrplay;
    if(use_sdrplay)
    {
        if(exact)
        {
            fprintf(stderr,"--exact only works with --file\n");
            return 1;
        }
        if((rsp.lna_state<0)||(rsp.lna_state>8)||((rsp.gain_reduction_db>=0)&&((rsp.gain_reduction_db<20)||(rsp.gain_reduction_db>59))))
        {
            fprintf(stderr,"--lna is 0 to 8 and --gr 20 to 59\n");
            return 1;
        }
        if(!(rsp.fs>=4e6)||(rsp.fs>10e6)||(std::fmod(rsp.fs,1000)!=0))
        {
            fprintf(stderr,"--sdrplay-rate is 4e6 to 10e6 (a whole number of kHz)\n");
            return 1;
        }
        //(the IF filter no wider than the rate's band, by a MHz: 5 MHz at
        //4 MS/s, else the noise outside folds in)
        {
            const int most=std::max(5000,(int)(rsp.fs/1e6)*1000);
            if(rsp.bandwidth_khz>most)
            {
                if(rsp.bandwidth_khz!=8000)fprintf(stderr,"--bandwidth %d is wider than %g MS/s takes: %d kHz\n",rsp.bandwidth_khz,rsp.fs/1e6,most);
                rsp.bandwidth_khz=most;
            }
        }
        if(!sdrplay.open(rsp))
        {
            fprintf(stderr,"%s\n",sdrplay.error().c_str());
            return 1;
        }
        sc.source=&sdrplay;
        if(!tuner_given)sc.tuner_frequency_offset_for_carrier_aiding=rsp.rf_hz-1575.42e6;
        //(the API says which samples it lost, and they come as zeros: no
        //copies to look for, and no 0.37 s held back for them)
        sc.blank_repeats=false;
    }
    RtlSdrSource rtlsdr;
    if(use_rtlsdr)
    {
        if(exact)
        {
            fprintf(stderr,"--exact only works with --file\n");
            return 1;
        }
        if(!rtlsdr.open(rtls))
        {
            fprintf(stderr,"%s\n",rtlsdr.error().c_str());
            return 1;
        }
        sc.source=&rtlsdr;
        //(the true centre: its tuner's synthesizer rounds the LO)
        if(!tuner_given)sc.tuner_frequency_offset_for_carrier_aiding=rtlsdr.centre_hz()-1575.42e6;
        //(lost samples are just missing, not copies; and its 2.4 MS/s
        //interpolated x3 for the tracking)
        sc.blank_repeats=false;
        if(!upsample_given)sc.upsample=3;
    }
    //an LC29H: opened now (a wrong port is said at once), its thread started
    //just before the receiver runs
    std::shared_ptr<Lc29hLink> lc29h;
    if(use_lc29h)
    {
        if(exact||search_only)
        {
            fprintf(stderr,"--exact and --search-only only work with --file\n");
            return 1;
        }
        //(an obs file asked for: none is written from an LC29H yet, so what
        //the run needs to be played back is kept beside it instead, named
        //after it and the time now: everything the module sends, and the
        //caster's stream. 3 December: a run saved with the obs file ticked
        //kept nothing that could be played back)
        if(lc29h_replay.empty()&&!sc.obs_filename.empty()&&(sc.obs_filename!="-"))
        {
            char stamp[32];
            const std::time_t now=std::time(nullptr);
            std::tm u;
#ifdef _WIN32
            gmtime_s(&u,&now);
#else
            gmtime_r(&now,&u);
#endif
            strftime(stamp,sizeof(stamp),"%Y%m%d_%H%M%S",&u);
            if(lc29h_record.empty())
            {
                lc29h_record=sc.obs_filename+"."+stamp+".lc29h.bin";
                lc29h_kept=lc29h_record;
            }
            if(client_record.empty()&&!client_target.empty())
            {
                client_record=sc.obs_filename+"."+stamp+".base.rtcm";
                lc29h_kept+=(lc29h_kept.empty()?"":" and ")+client_record;
            }
        }
        lc29h=std::make_shared<Lc29hLink>();
        std::string err;
        const bool opened=lc29h_replay.empty()?lc29h->open_port(lc29h_port,lc29h_baud,err):lc29h->open_replay(lc29h_replay,err);
        if(!opened||(!lc29h_record.empty()&&!lc29h->record(lc29h_record,err)))
        {
            fprintf(stderr,"%s\n",err.c_str());
            if(lc29h_replay.empty())
            {
                const std::vector<SerialPort::Info> ports=SerialPort::list();
                fprintf(stderr,"serial ports there are:%s\n",ports.empty()?" none":"");
                for(const SerialPort::Info &x:ports)fprintf(stderr,"  %s  %s\n",x.name.c_str(),x.description.c_str());
            }
            return 1;
        }
        sc.lc29h=lc29h;
    }
    if(quiet)sc.status_interval=0;
    if(gal_data&&!exact&&!search_only)
    {
        fprintf(stderr,"--gal-data only works with --exact (the realtime receiver always tracks the Galileo pilot, E1-C,\n"
                       "and decodes the data, E1-B, from a second correlator)\n");
        return 1;
    }

    //if NMEA goes to stdout everything else goes to stderr
    std::ostream &out=((sc.nmea_filename=="-")||(ntrip.rtcm_filename=="-"))?std::cerr:std::cout;
    if((sc.nmea_filename=="-")&&(ntrip.rtcm_filename=="-"))
    {
        fprintf(stderr,"NMEA and RTCM can't both go to stdout\n");
        return 1;
    }
    std::function<void(const std::string&)> log=[&out](const std::string &s){out<<s<<"\n";out.flush();};

    //--nmea-tcp's server (started below, after the caster): what it has to
    //say for the log, from the receiver's thread, and how it is for the GUI
    NmeaServer nmea_server;
    auto nmea_notes=[&]
    {
        const std::string notes=nmea_server.take_notes();
        size_t a=0;
        while(a<notes.size())
        {
            size_t b=notes.find('\n',a);
            if(b==std::string::npos)b=notes.size();
            log(notes.substr(a,b-a));
            a=b+1;
        }
    };
    auto nmea_status=[&]
    {
        NmeaTcpStatus st;
        if(!nmea_server.running())return st;
        st.clients=nmea_server.clients();
        st.listen=nmea_tcp_set.host;
        st.port=nmea_server.port();
        st.served=nmea_server.served();
        st.dropped=nmea_server.dropped();
        return st;
    };
    //(--ntrip-caster's mountpoints and their clients: set once the caster
    //and the relay are going)
    std::function<CasterStatus()> caster_status;
    std::function<CompactStatus()> compact_status;

    //--gui-port: the snapshots and messages to whoever connects
    StatusServer gui;
    std::atomic<double> gui_t{0};
    if(gui_port>0)
    {
        std::string err;
        if(!gui.start(gui_listen,gui_port,err))
        {
            fprintf(stderr,"--gui-port: %s\n",err.c_str());
            return 1;
        }
        //(no password in it: --ntrip-user USER:PASSWORD's is left out)
        std::string args;
        for(int i=1;i<argc;i++)
        {
            std::string v=argv[i];
            if((i>1)&&(std::string(argv[i-1])=="--ntrip-user")&&(v.find(':')!=std::string::npos))v=v.substr(0,v.find(':'))+":...";
            args+=std::string((i>1)?" ":"")+v;
        }
        std::string input=lc29h?lc29h->description():(use_sdrplay?sdrplay.description():(use_rtlsdr?rtlsdr.description():(use_sim?std::string("simulator"):(!sc.wav_filename.empty()?"wav file "+sc.wav_filename:
                         (!sc.raw_filename.empty()?"raw "+sc.raw_filename:"TCP "+sc.tcp)))));
        gui.set_hello(hello_json(input,use_sdrplay?rsp.fs:(use_rtlsdr?rtlsdr.sample_rate():sc.sample_rate),args));
        gui.on_command=[&](const std::string &line)
        {
            //{"cmd":"stop"}
            if(line.find("\"cmd\"")==std::string::npos)return;
            if(line.find("\"stop\"")!=std::string::npos)
            {
                gui.send(log_json(gui_t,"stopping (asked to by a client)"));
                stop_requested=true;
            }
            else if(line.find("\"ping\"")!=std::string::npos)gui.send("{\"type\":\"pong\"}");
        };
        sc.on_snapshot=[&](const ReceiverSnapshot &sn)
        {
            gui_t=sn.t;
            //(--nmea-tcp's: its clients come and gone said each second)
            if(nmea_server.running())nmea_notes();
            gui.send(snapshot_json(sn,use_sdrplay?sdrplay.lost_samples():(use_rtlsdr?rtlsdr.lost_samples():-1),use_sdrplay?sdrplay.behind_samples():(use_rtlsdr?rtlsdr.behind_samples():-1),
                                   nmea_status(),caster_status?caster_status():CasterStatus(),compact_status?compact_status():CompactStatus()));
        };
        //(the positions in between, faster than the snapshots: --fix-rate)
        if(sc.fix_rate>1)sc.on_fix=[&](const ReceiverSnapshot &fx){gui.send(fix_json(fx));};
        log=[&out,&gui,&gui_t](const std::string &s)
        {
            out<<s<<"\n";
            out.flush();
            gui.send(log_json(gui_t,s));
        };
        char buf[160];
        snprintf(buf,sizeof(buf),"sending to JGNSS on %s:%d",gui_listen.c_str(),gui.port());
        log(buf);
    }

    //(which build this is, first in the log)
    log("gnss_receiver "+build_summary());

    //--ntrip-caster, --rtcm: an RTCM base station
    NtripBase ntrip_base;
    const bool caster_open=ntrip.caster&&ntrip.caster_settings.user.empty()&&ntrip.caster_settings.password.empty();
    if(ntrip.caster&&caster_needs_password&&ntrip.caster_settings.password.empty())
    {
        fprintf(stderr,"--ntrip-require-password: the NTRIP caster has no password (--ntrip-user USER, the password "
                       "in GNSS_NTRIP_CASTER_PASSWORD; the GUI's Settings, Base station)\n");
        return 1;
    }
    if(ntrip.caster||!ntrip.rtcm_filename.empty()||!ntrip.compact_out.empty())
    {
        ntrip.state_dir=sc.state_dir;
        ntrip_base.log=log;
        std::string err;
        if(!ntrip_base.start(ntrip,err))
        {
            fprintf(stderr,"%s\n",err.c_str());
            return 1;
        }
        sc.on_obs=[&](int w,double t,const std::vector<ObsValue> &o){ntrip_base.obs(w,t,o);};
        //(an LC29H's: both its bands, each signal by its code)
        sc.on_signals=[&](int w,double t,const std::vector<ObsSignal> &o){ntrip_base.signals(w,t,o);};
        sc.on_nav=[&](const std::vector<Ephemeris> &e){ntrip_base.nav(e);};
        auto prev=sc.on_snapshot;
        sc.on_snapshot=[&ntrip_base,prev](const ReceiverSnapshot &sn)
        {
            if(prev)prev(sn);
            ntrip_base.snapshot(sn);
        };
        if(ntrip.caster)
        {
            char buf[200];
            snprintf(buf,sizeof(buf),"NTRIP caster on %s:%d, mountpoint %s%s",ntrip.caster_settings.host.empty()?"every address":ntrip.caster_settings.host.c_str(),
                     ntrip_base.caster.port(),ntrip.caster_settings.mount.c_str(),ntrip.caster_settings.user.empty()?"":" (with a user and password)");
            log(buf);
            //(no password: said plainly, every start)
            if(caster_open)
            {
                const std::string where=ntrip.caster_settings.host.empty()?
                    "on every address: the local network, a VPN's (Tailscale's), and the internet if the port is forwarded":
                    "on "+ntrip.caster_settings.host;
                log("WARNING: the NTRIP caster has NO PASSWORD: anyone who can reach port "+std::to_string(ntrip_base.caster.port())+" ("+where+
                    ") can take the stream, and with it this antenna's exact position (RTCM 1006). Set a user and password "
                    "(Settings, Base station; --ntrip-user), or listen on this computer only (127.0.0.1)");
            }
        }
        if(!ntrip.have_position)
        {
            char buf[160];
            snprintf(buf,sizeof(buf),"RTCM base position: the state's if the fixes agree with it, else surveyed over %.0f s (no 1006 until then)",ntrip.survey_s);
            log(buf);
        }
        if(!ntrip.compact_out.empty())
        {
            char buf[300];
            snprintf(buf,sizeof(buf),"compact corrections (lossless) to %s: the link's capacity %s, packets of at most %s, an epoch %s; the position, antenna and datum%s in the spare capacity",
                     ntrip.compact_out.c_str(),(ntrip.compact.rate>0)?(std::to_string((int)std::lround(ntrip.compact.rate))+" B/s").c_str():"not limited",
                     (ntrip.compact.max_packet>0)?(std::to_string(ntrip.compact.max_packet)+" B").c_str():"about 3 s of it",
                     (ntrip.compact.every>0)?("every "+std::to_string(ntrip.compact.every)+" s").c_str():"as often as fits",
                     ntrip.compact.ephemerides?", then the ephemerides,":"");
            log(buf);
        }
    }
    else if(!ntrip.datum_out.empty())log("--base-datum-out "+ntrip.datum_out+": no base to say it in (--ntrip-caster, --rtcm or --compact-out): nothing sent");

    //--nmea-tcp: the positions as NMEA 4.11 to TCP clients (a phone's QField)
    if(nmea_tcp)
    {
        std::string err;
        if(!nmea_server.start(nmea_tcp_set,err))
        {
            fprintf(stderr,"--nmea-tcp: %s\n",err.c_str());
            return 1;
        }
        //(from the processing thread: queued, never waiting on a client)
        sc.on_nmea=[&](const std::string &x)
        {
            nmea_server.send(x);
            nmea_notes();
        };
        const std::string &h=nmea_tcp_set.host;
        const bool here=(h=="127.0.0.1")||(h=="[::1]")||(h=="localhost");
        const std::string where=here?"this computer only":((h=="*")?"every address":"that address's network only");
        char buf[160];
        snprintf(buf,sizeof(buf),"NMEA over TCP on %s:%d (%s): NMEA 4.11 GGA, RMC, GST, VTG, and GSA and GSV once a second, at most %d clients at once",
                 h.c_str(),nmea_server.port(),where.c_str(),nmea_tcp_set.max_clients);
        log(buf);
        //(no password: said plainly, every start)
        if(!here)
            log("WARNING: NMEA over TCP has no password: anyone who can reach port "+std::to_string(nmea_server.port())+
                ((h=="*")?" (the local network, a VPN's (Tailscale's), and the internet if the port is forwarded)":" on "+h)+
                " gets this antenna's positions. Listen on this computer only (127.0.0.1) unless you need the network");
    }

    //--ntrip-client's caster, mount point, user and password (a file, else
    //the environment)
    NtripClient::Settings cs;
    if(!client_target.empty())
    {
        if(!NtripClient::parse_target(client_target,cs.host,cs.port,cs.mount))
        {
            fprintf(stderr,"--ntrip-client needs HOST[:PORT]/MOUNT\n");
            return 1;
        }
        if(!client_login.empty())
        {
            std::ifstream lf(client_login);
            if(!lf)
            {
                fprintf(stderr,"--ntrip-login: can't read %s\n",client_login.c_str());
                return 1;
            }
            auto trim=[](std::string v){while(!v.empty()&&((v.back()=='\n')||(v.back()=='\r')||(v.back()==' ')))v.pop_back();return v;};
            std::string l1,l2;
            std::getline(lf,l1);
            std::getline(lf,l2);
            cs.user=trim(l1);
            cs.password=trim(l2);
        }
        else
        {
            const char *u=getenv("GNSS_NTRIP_USER");
            const char *pw=getenv("GNSS_NTRIP_PASSWORD");
            if(u)cs.user=u;
            if(pw)cs.password=pw;
        }
        cs.send_gga=client_gga;
        cs.record_file=client_record;
    }
    const bool linz_caster=cs.host.find("linz.govt.nz")!=std::string::npos;

    //--ntrip-relay-mount: the caster's other mountpoint, the corrections
    //passed on as they come. (Before the client: it's destroyed after the
    //client, whose thread pushes into it, has stopped)
    std::unique_ptr<NtripRelay> relay;
    if(!relay_mount.empty())
    {
        NtripRelay::Settings rs;
        rs.mount=relay_mount;
        rs.host=cs.host;
        rs.port=cs.port;
        rs.upstream_mount=cs.mount;
        //(its datum as this receiver knows it: --base-datum's, else LINZ's
        //NZGD2000, as RTK here takes it; a name the catalogue knows)
        const std::string dn=!base_datum.empty()?base_datum:(linz_caster?std::string("NZGD2000"):std::string());
        const DatumDef *dd=dn.empty()?nullptr:datum_find(dn);
        if(dd)rs.datum=dd->name;
        relay.reset(new NtripRelay(ntrip_base.caster));
        relay->log=log;
        std::string err;
        if(!relay->start(rs,err))
        {
            fprintf(stderr,"%s\n",err.c_str());
            return 1;
        }
        log("NTRIP caster: mountpoint "+relay_mount+" passes on the corrections from "+cs.host+":"+std::to_string(cs.port)+"/"+cs.mount+
            " as they come (whole RTCM 3 frames; each client first gets the station's last position, 1005/1006, its antenna, 1033, and its datum, 1029), "
            "to any number of clients with the caster's own user and password. The upstream's login is never passed on, nor a client's GGA "
            "(a single base's stream only). The stream is the upstream's data: its terms of use apply");
        if(!rs.datum.empty())
            log("NTRIP relay "+relay_mount+": its datum, "+rs.datum+(base_datum.empty()?std::string(" (LINZ's)"):std::string(" (--base-datum)"))+
                ", said to each client first in an RTCM 1029 \""+rtcm_datum_text(rs.datum)+"\", unless the caster sends its own");
        else if(!dn.empty())
            log("NTRIP relay "+relay_mount+": --base-datum "+dn+" isn't a datum the catalogue knows (gnss_datum --list names them): no 1029 added, "
                "its clients aren't told one unless the caster says its own");
        else log("NTRIP relay "+relay_mount+": the caster's datum isn't known here (--base-datum NAME says it): no 1029 added, its clients aren't "
                 "told one unless the caster says its own");
    }

    //--compact-from corrections: --ntrip-client's corrections, compact, to
    //--compact-out's radio rather than our own base's: GLONASS, 1013 and
    //1230 left out, the rover's signals (or all), the station's datum added
    //as the relay's is (CompactUpstream). (Before the client: destroyed
    //after it, whose thread pushes into them, has stopped)
    std::unique_ptr<CompactUpstream> compact_up;
    std::unique_ptr<CompactSender> compact_corr_tx;
    std::function<void(const uint8_t*,size_t)> compact_corr_push;
    const bool compact_all=(compact_signals=="all");
    if(compact_corr)
    {
        compact_up.reset(new CompactUpstream);
        compact_up->all_signals=compact_all;
        const std::string dn=!base_datum.empty()?base_datum:(linz_caster?std::string("NZGD2000"):std::string());
        const DatumDef *dd=dn.empty()?nullptr:datum_find(dn);
        if(dd)compact_up->datum=dd->name;
        CompactLinkSpec ls;
        std::string err;
        if(!compact_link_parse(compact_corr_out,ls,err))
        {
            fprintf(stderr,"%s\n",err.c_str());
            return 1;
        }
        compact_corr_tx.reset(new CompactSender);
        compact_corr_tx->set=ntrip.compact;
        compact_corr_tx->log=log;
        if(!compact_corr_tx->start(ls,err))
        {
            fprintf(stderr,"--compact-out %s: %s\n",compact_corr_out.c_str(),err.c_str());
            return 1;
        }
        char buf[400];
        snprintf(buf,sizeof(buf),"compact corrections (lossless) from the NTRIP client's %s (%s) to %s: the link's capacity %s, packets of at most %s, an epoch %s; "
                 "the station's position and antenna%s in the spare capacity",
                 cs.mount.c_str(),compact_all?"all signals":"rover signals",compact_corr_out.c_str(),
                 (ntrip.compact.rate>0)?(std::to_string((int)std::lround(ntrip.compact.rate))+" B/s").c_str():"not limited",
                 (ntrip.compact.max_packet>0)?(std::to_string(ntrip.compact.max_packet)+" B").c_str():"about 3 s of it",
                 (ntrip.compact.every>0)?("every "+std::to_string(ntrip.compact.every)+" s").c_str():"as often as fits",
                 ntrip.compact.ephemerides?", its datum, then the ephemerides,":" and its datum");
        log(buf);
        log(std::string("compact corrections: ")+(compact_all?"every GPS, Galileo, QZSS and BeiDou signal the caster sends":
            "the signals our rovers' RTK reads, each satellite's best of each: GPS and QZSS L1 C/A, L1C and L5, Galileo E1 and E5a, BeiDou B1I, B1C and B2a (an SDR's or an LC29H's)")+
            ", exactly as the caster sent them; no GLONASS, 1013 or 1230. "+(compact_up->datum.empty()?std::string("Its datum isn't known here (--base-datum NAME says it): none said unless the caster says its own"):
            "Its datum, "+compact_up->datum+(base_datum.empty()?std::string(" (LINZ's)"):std::string(" (--base-datum)"))+", said in an RTCM 1029 \""+rtcm_datum_text(compact_up->datum)+"\" unless the caster sends its own")+
            ". The stream is the upstream's data: its terms of use apply");
        CompactUpstream *cu=compact_up.get();
        CompactSender *ct=compact_corr_tx.get();
        auto said=std::make_shared<int>(0);
        const std::string mount=cs.mount;
        compact_corr_push=[cu,ct,said,mount,&log](const uint8_t *d,size_t n)
        {
            const std::vector<uint8_t> f=cu->push(d,n);
            if(!f.empty())ct->push(f.data(),f.size());
            //(what's sent and left out, once its first 10 epochs are in; the
            //caster's MSMs if none can be)
            if(*said)return;
            const CompactUpstreamStats s=cu->stats();
            if(s.epochs>=10)
            {
                *said=1;
                log("compact corrections: "+mount+"'s signals sent (MSM"+std::to_string(s.msm)+", station "+std::to_string(s.station)+"): "+s.kept+
                    (s.dropped_signals.empty()?std::string():"; left out: "+s.dropped_signals)+((s.msm_other>s.msm_unread)?std::string("; and GLONASS's (or another system's) MSMs"):std::string())+
                    (s.their_datum.empty()?std::string():"; its datum its own, "+s.their_datum));
            }
            else if((s.epochs==0)&&(s.msm_unread>=10))
            {
                *said=1;
                log("warning: compact corrections: "+mount+"'s MSMs aren't MSM4 or MSM7 (MSM1-3, 5 or 6): nothing of its observations can go by radio");
            }
        };
    }

    //RTK: the base's epochs from a caster (--ntrip-client) or a recording
    //(--base-rtcm, --base-obs). Not --ntrip-relay-only's: those corrections
    //are passed on alone
    std::shared_ptr<BaseFeed> base_feed;
    //(rtcm_to_base first: it's destroyed after the client, whose thread
    //pushes into it, has stopped; on an early return too)
    std::unique_ptr<RtcmToBase> rtcm_to_base;
    std::unique_ptr<NtripClient> ntrip_client;
    std::unique_ptr<CompactReceiver> compact_rx;
    std::string compact_tmp;
    const bool rtk_client=!client_target.empty()&&!relay_only;
    CompactLinkSpec compact_spec;
    if(!compact_in.empty())
    {
        std::string err;
        if(!compact_link_parse(compact_in,compact_spec,err))
        {
            fprintf(stderr,"--compact-in: %s\n",err.c_str());
            return 1;
        }
        //(a recording: decoded whole, a recorded base as --base-rtcm's)
        if(compact_spec.kind=="file")
        {
            CompactReceiver rd;
            std::vector<uint8_t> all;
            rd.on_rtcm=[&all](const std::vector<uint8_t> &f){all.insert(all.end(),f.begin(),f.end());};
            if(!rd.start(compact_spec,err))
            {
                fprintf(stderr,"--compact-in: %s\n",err.c_str());
                return 1;
            }
            std::error_code ec;
            compact_tmp=(std::filesystem::temp_directory_path(ec)/("gnss_compact_"+std::to_string((long long)std::chrono::steady_clock::now().time_since_epoch().count())+".rtcm")).string();
            FILE *tf=fopen(compact_tmp.c_str(),"wb");
            if(!tf)
            {
                fprintf(stderr,"--compact-in: can't write %s\n",compact_tmp.c_str());
                return 1;
            }
            fwrite(all.data(),1,all.size(),tf);
            fclose(tf);
            const CompactReceiver::Status st=rd.status();
            log("compact corrections from "+compact_spec.path+": "+std::to_string(st.packets)+" packets, "+std::to_string(st.epochs)+" epochs ("+
                std::to_string(st.partial)+" with cells missing), "+std::to_string(st.lost)+" packets lost, "+std::to_string(st.bad_crc)+" bad CRC");
            base_rtcm=compact_tmp;
        }
    }
    const bool rtk_compact=!compact_in.empty()&&(compact_spec.kind!="file");
    if(rtk_client||rtk_compact||!base_rtcm.empty()||!base_obs.empty())
    {
        if(rtk_client+rtk_compact+(!base_rtcm.empty()&&compact_tmp.empty())+!base_obs.empty()+!compact_tmp.empty()>1)
        {
            fprintf(stderr,"one base: --ntrip-client, --compact-in, --base-rtcm or --base-obs\n");
            return 1;
        }
        base_feed=std::make_shared<BaseFeed>();
        base_feed->set_datum(base_datum);
        base_feed->antex=antex_file;
        sc.base_feed=base_feed;
        sc.rtk.kinematic=rtk_mode.empty()?(sc.dynamics!="static"):(rtk_mode=="kinematic");
        sc.rtk.hold=rtk_hold;
        sc.rtk.float_only=rtk_float_only;
        //(the distance guard's limits: the defaults, 10 and 15 km, unless given)
        if(std::isfinite(rtk_max_km[0]))
        {
            sc.rtk.max_km=rtk_max_km[0];
            sc.rtk.max_km2=rtk_max_km[1];
        }
        //(an LC29H's: gnss/rtk_lc29h.h, gnss_postproc's --rtk-lc29h too)
        if(use_lc29h)rtk_lc29h_settings(sc.rtk);
        //(the SDR's: gnss_postproc's too, gnss/rtk_sdr.h)
        else rtk_sdr_settings(sc.rtk,rtk_sdr_next);
        //(--rtk-bie: either input's; the SDR's worked out apart from its
        //tries to fix, rtk_sdr.h's bie_apart, an LC29H's in its weights' pass)
        if(!rtk_bie.empty())sc.rtk.bie=(rtk_bie=="on");
        //(the compact radio link's base, held and solved at once each second:
        //between, moving and the carrier phase unable to say (a weak sky's),
        //RTK's carried on by the Doppler for up to 3 s, not the fix's, which
        //every second went from one to the other, metres apart (11 December).
        //--rtk-set carry_doppler=0 to go back, or =3 for any other base)
        if(!compact_in.empty())sc.rtk.carry_doppler=3;
        for(const auto &kv:rtk_sets)rtk_set(sc.rtk,kv.first,kv.second);
        if(std::isfinite(rtk_known[0]))lla_to_ecef(rtk_known[0],rtk_known[1],rtk_known[2],sc.rtk.known_pos[0],sc.rtk.known_pos[1],sc.rtk.known_pos[2]);
        if(sc.rtk.kinematic)log("RTK kinematic ("+(rtk_mode.empty()?"as --dynamics "+sc.dynamics:std::string("--rtk kinematic"))+"): its position carried on from one second to the next by its own carrier phase. "
                                "Still, it fixes as a still antenna does (a minute to a few); moving, its first fix needs a ratio of "+std::to_string((int)sc.rtk.kinematic_first_ratio)+
                                " (much longer). Once fixed and held it can move and stay fixed while the satellites stay in view: stand still to start");
        if(sc.rtk.float_only)log("RTK: the float solution only (--rtk-float-only): the ambiguities are never fixed nor held, every epoch is Float");
        else
        {
            log(rtk_limits_words(sc.rtk));
            if(sc.rtk.bie)log("RTK: while float, the position given out is the integer candidates' places weighed (best integer equivariant, BIE), "
                              "where they have nearly all the weight between them; still Float. --rtk-bie off: the float's own");
        }
        //(a base every N s, the compact link's: a rover epoch paired with its
        //last up to 30 s older)
        if(!compact_in.empty())base_feed->set_hold(30,0);
        if(rtk_compact)
        {
            rtcm_to_base.reset(new RtcmToBase(base_feed,"radio",have_base_pos?base_pos:nullptr,log));
            rtcm_to_base->set_bds_b1i(use_lc29h);
            rtcm_to_base->set_l1c(sc.rtk_l1c&&!use_lc29h);
            compact_rx.reset(new CompactReceiver);
            RtcmToBase *rb=rtcm_to_base.get();
            Lc29hLink *lc=(lc29h&&!lc29h->replay())?lc29h.get():nullptr;
            CompactReceiver *cr=compact_rx.get();
            std::shared_ptr<BaseFeed> bf=base_feed;
            compact_rx->on_rtcm=[rb,lc](const std::vector<uint8_t> &f)
            {
                rb->push(f.data(),f.size());
                if(lc)lc->write_rtcm(f.data(),f.size());
            };
            //(the base's epoch interval as it comes: a rover epoch it won't
            //send one at is paired at once)
            compact_rx->on_every=[bf](int every){bf->set_hold(30,every);};
            base_feed->status=[cr](bool &c,long long &b,std::string &st)
            {
                const CompactReceiver::Status s=cr->status();
                c=s.connected&&(s.age_s>=0)&&(s.age_s<60);
                b=s.bytes;
                st=s.state;
            };
            std::string err;
            if(!compact_rx->start(compact_spec,err))
            {
                fprintf(stderr,"--compact-in: %s\n",err.c_str());
                return 1;
            }
            log("RTK: compact corrections from "+compact_in+" (our base's radio link, one way): a rover epoch with no base epoch at its time is paired with the base's last one up to 30 s older"+
                (sc.rtk.kinematic?std::string(" (kinematic)"):std::string(" (static)")));
        }
        else if(rtk_client)
        {
            rtcm_to_base.reset(new RtcmToBase(base_feed,cs.mount,have_base_pos?base_pos:nullptr,log));
            //(an LC29H's BeiDou is B1I: the base's too; and the corrections
            //go to it as they come, for its own RTK)
            rtcm_to_base->set_bds_b1i(use_lc29h);
            rtcm_to_base->set_l1c(sc.rtk_l1c&&!use_lc29h);
            ntrip_client.reset(new NtripClient(cs,log));
            RtcmToBase *rb=rtcm_to_base.get();
            Lc29hLink *lc=(lc29h&&!lc29h->replay())?lc29h.get():nullptr;
            //(and --ntrip-relay-mount's clients, and --compact-from
            //corrections' radio)
            NtripRelay *ry=relay.get();
            const auto cp=compact_corr_push;
            ntrip_client->on_data=[rb,lc,ry,cp](const uint8_t *d,size_t n)
            {
                rb->push(d,n);
                if(lc)lc->write_rtcm(d,n);
                if(ry)ry->push(d,n);
                if(cp)cp(d,n);
            };
            NtripClient *nc=ntrip_client.get();
            base_feed->status=[nc](bool &c,long long &b,std::string &st)
            {
                c=nc->connected();
                b=nc->bytes();
                st=nc->state();
            };
            if(client_gga)
            {
                auto prev=sc.on_snapshot;
                sc.on_snapshot=[nc,prev](const ReceiverSnapshot &sn)
                {
                    if(prev)prev(sn);
                    if(sn.fix)nc->set_position(sn.lat,sn.lon,sn.height);
                };
            }
            log("RTK: corrections from the NTRIP caster "+cs.host+":"+std::to_string(cs.port)+", mount point "+cs.mount+(cs.user.empty()?" (no user)":", user "+cs.user)+
                (sc.rtk.kinematic?" (kinematic)":" (static)"));
            //(the positions are in the base's datum: LINZ's PositioNZ-RT's
            //stations are in NZGD2000, about a metre from WGS84 now)
            if((cs.host.find("linz.govt.nz")!=std::string::npos)&&base_datum.empty())base_feed->set_datum("NZGD2000");
            if(cs.host.find("linz.govt.nz")!=std::string::npos)log("RTK: the positions are in the base's datum, LINZ's NZGD2000: about a metre from the fixes' (WGS84 now, as the plate has moved since 2000)");
            ntrip_client->start();
        }
        else
        {
            std::string err;
            if(!load_base_files(base_obs,base_rtcm,*base_feed,have_base_pos?base_pos:nullptr,err,log,use_lc29h,sc.rtk_l1c&&!use_lc29h))
            {
                fprintf(stderr,"%s\n",err.c_str());
                return 1;
            }
            base_feed->set_caster(true,0,"recorded");
            log(std::string("RTK against the recorded base")+(sc.rtk.kinematic?" (kinematic)":" (static)"));
        }
    }
    //(--ntrip-relay-only: a base passing a caster's corrections on, the
    //client opened for that alone: no RTK here, nothing to an LC29H)
    if(relay_only)
    {
        ntrip_client.reset(new NtripClient(cs,log));
        NtripRelay *ry=relay.get();
        const auto cp=compact_corr_push;
        ntrip_client->on_data=[ry,cp](const uint8_t *d,size_t n)
        {
            if(ry)ry->push(d,n);
            if(cp)cp(d,n);
        };
        if(!cp)log("NTRIP relay "+relay_mount+": corrections from the NTRIP caster "+cs.host+":"+std::to_string(cs.port)+", mount point "+cs.mount+
                   (cs.user.empty()?" (no user)":", user "+cs.user)+", passed on only (--ntrip-relay-only): not used for RTK here");
        else log((ry?"NTRIP relay "+relay_mount:std::string("NTRIP client"))+": corrections from the NTRIP caster "+cs.host+":"+std::to_string(cs.port)+", mount point "+cs.mount+
                 (cs.user.empty()?" (no user)":", user "+cs.user)+", passed on only (--ntrip-relay-only), to "+(ry?"the caster's mountpoint "+relay_mount+" and ":std::string())+
                 "the radio (--compact-from corrections): not used for RTK here");
        ntrip_client->start();
    }
    if(ntrip_base.compact()||compact_rx||compact_corr_tx)
        compact_status=[&ntrip_base,&compact_rx,&compact_corr_tx,&cs,compact_all]
        {
            CompactStatus st;
            if(const CompactSender *cx=ntrip_base.compact()){st.out=true;st.tx=cx->status();}
            //(--compact-from corrections': the NTRIP client's stream)
            if(compact_corr_tx)
            {
                st.out=true;
                st.tx=compact_corr_tx->status();
                st.source="corrections";
                st.from=cs.mount;
                st.signals=compact_all?"all":"rover";
            }
            if(compact_rx){st.in=true;st.rx=compact_rx->status();}
            return st;
        };
    if(ntrip.caster)
        caster_status=[&ntrip_base,&relay,&ntrip_client,&cs]
        {
            CasterStatus st;
            st.port=ntrip_base.caster.port();
            const std::vector<std::string> names=ntrip_base.caster.mounts();
            for(size_t k=0;k<names.size();k++)
            {
                CasterStatus::Mount m;
                m.name=names[k];
                m.clients=ntrip_base.caster.clients((int)k);
                m.served=ntrip_base.caster.served((int)k);
                m.relay=relay&&((int)k==relay->mount());
                st.mounts.push_back(m);
            }
            if(relay)
            {
                st.upstream=cs.host+":"+std::to_string(cs.port)+"/"+cs.mount;
                st.relay_frames=relay->frames();
                if(ntrip_client)
                {
                    st.upstream_connected=ntrip_client->connected();
                    st.upstream_bytes=ntrip_client->bytes();
                    st.upstream_state=ntrip_client->state();
                }
            }
            return st;
        };

    //the tuner offset from the recording's centre frequency (its comment, or
    //its name)
    if(!tuner_given&&!sc.wav_filename.empty())
    {
        double f=0;
        std::string from;
        if(centre_of_recording(sc.wav_filename,f,from)&&(f>1.5e9)&&(f<1.65e9))
        {
            sc.tuner_frequency_offset_for_carrier_aiding=f-1575.42e6;
            char buf[160];
            snprintf(buf,sizeof(buf),"tuner offset %.0f Hz (%s says the centre frequency was %.6f MHz)",sc.tuner_frequency_offset_for_carrier_aiding,from.c_str(),f/1e6);
            log(buf);
        }
    }
    //(an 8 bit recording under 4 MS/s, an RTL-SDR's: interpolated x3 unless
    //--upsample says otherwise. 16 bit ones are left as they are)
    if(!upsample_given&&!sc.wav_filename.empty())
    {
        WavIqReader probe;
        if(probe.open(sc.wav_filename)&&(probe.bits()==8)&&(probe.sample_rate()<4e6))
        {
            sc.upsample=3;
            char buf[160];
            snprintf(buf,sizeof(buf),"an 8 bit recording at %.4g MS/s (an RTL-SDR's): upsampled x3 for the tracking (--upsample 1 to leave it)",probe.sample_rate()/1e6);
            log(buf);
        }
    }

    std::string error;
    ReceiverResult result;
    bool ok;
    if(exact||search_only)
    {
        if(sc.wav_filename.empty())
        {
            fprintf(stderr,"--exact and --search-only only work with --file\n");
            return 1;
        }
        ReceiverConfig config;
        config.filename=sc.wav_filename;
        config.seconds=sc.seconds;
        config.offset_seconds=sc.offset_seconds;
        config.svs=sc.svs;
        config.search_gps=sc.search_gps;
        config.search_galileo=sc.search_galileo;
        config.stop_after_search=search_only;
        config.tuner_frequency_offset_for_carrier_aiding=sc.tuner_frequency_offset_for_carrier_aiding;
        config.use_carrier_aiding=sc.use_carrier_aiding;
        config.galileo_use_pilot=!gal_data;
        config.print_galileo_bits=sc.print_galileo_bits;
        config.nav_filename=sc.nav_filename;
        config.gps_week=sc.gps_week;
        config.have_reference=sc.have_reference;
        for(int j=0;j<3;j++)config.reference_lla[j]=sc.reference_lla[j];
        config.corrections=sc.corrections;
        config.out_dir=sc.out_dir;
        config.verbose=!quiet;
        ok=run_receiver(config,result,error,log);
    }
    else
    {
        std::signal(SIGINT,on_signal);
        std::signal(SIGTERM,on_signal);
        //(--stop-file: looked for three times a second)
        std::atomic<bool> watch_done{false};
        std::thread stop_watch;
        if(!stop_file.empty())
        {
            std::remove(stop_file.c_str());
            stop_watch=std::thread([&]
            {
                while(!watch_done)
                {
                    if(FILE *f=fopen(stop_file.c_str(),"rb"))
                    {
                        fclose(f);
                        stop_requested=true;
                        break;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(300));
                }
            });
        }
        struct StopWatchEnd
        {
            std::atomic<bool> &done;
            std::thread &t;
            const std::string &file;
            ~StopWatchEnd()
            {
                done=true;
                if(t.joinable())t.join();
                if(!file.empty())std::remove(file.c_str());
            }
        } stop_watch_end{watch_done,stop_watch,stop_file};
        if(use_sdrplay)log(sdrplay.description()+fmt_tuner(sc.tuner_frequency_offset_for_carrier_aiding));
        if(use_rtlsdr)log(rtlsdr.description()+fmt_tuner(sc.tuner_frequency_offset_for_carrier_aiding));
        if(lc29h)
        {
            if(!lc29h_kept.empty())log("LC29H: no RINEX obs file is written from it yet (its signals aren't the SDR's): what it sends and the caster's stream are kept instead, to play the run back (--lc29h-replay, --base-rtcm): "+lc29h_kept);
            lc29h->start();
            ok=run_lc29h_receiver(sc,result,error,log,&stop_requested);
            lc29h->stop();
        }
        else ok=run_stream_receiver(sc,result,error,log,&stop_requested);
        if(use_rtlsdr)
        {
            const long long lost=rtlsdr.lost_samples(),behind=rtlsdr.behind_samples();
            const double fs=rtlsdr.sample_rate();
            char buf[300];
            snprintf(buf,sizeof(buf),"the RTL-SDR lost about %lld samples (%.1f ms, by the wall clock: they're not numbered), and %lld (%.1f ms) were dropped as the receiver fell behind: those were zeros, so the time stayed right",
                     lost,1000.0*lost/fs,behind,1000.0*behind/fs);
            log(std::string((lost||behind)?buf:"the RTL-SDR lost no samples (by the wall clock), and none were dropped")+" ("+rtlsdr.reading()+")");
            rtlsdr.close();
        }
        if(use_sdrplay)
        {
            const long long lost=sdrplay.lost_samples(),behind=sdrplay.behind_samples();
            char buf[300];
            snprintf(buf,sizeof(buf),"the RSP lost %lld samples (%.1f ms) %lld times, and %lld (%.1f ms) were dropped as the receiver fell behind: they were zeros, so the time stayed right",
                     lost,1000.0*lost/rsp.fs,sdrplay.lost_times(),behind,1000.0*behind/rsp.fs);
            log((lost||behind)?buf:"the RSP lost no samples");
            if(sdrplay.renumbered_times()>0)
            {
                snprintf(buf,sizeof(buf),"its sample numbers also jumped %lld times (%.1f ms in all) with no time lost (they went back, or the host's clock said so): the API's numbering, not samples lost, so not put back as zeros. The first:",
                         sdrplay.renumbered_times(),1000.0*sdrplay.renumbered_samples()/rsp.fs);
                log(buf);
                std::string first=sdrplay.renumbered_first();
                while(!first.empty()&&(first.back()=='\n'))first.pop_back();
                log(first);
            }
            sdrplay.close();
        }
    }
    if(ntrip_client)
    {
        char buf[200];
        if(rtcm_to_base)snprintf(buf,sizeof(buf),"NTRIP client: %lld bytes, %lld base epochs",ntrip_client->bytes(),rtcm_to_base->epochs());
        else snprintf(buf,sizeof(buf),"NTRIP client: %lld bytes",ntrip_client->bytes());
        log(buf);
        ntrip_client->stop();
    }
    if(relay)
    {
        relay->stop();
        log("NTRIP relay "+relay_mount+": "+std::to_string(relay->frames())+" RTCM frames passed on ("+std::to_string(relay->skipped())+" bytes that weren't one left), "+
            std::to_string(ntrip_base.caster.served(relay->mount()))+" streams served");
    }
    if(compact_corr_tx)
    {
        //(the epoch held goes first, then what's gone)
        const std::vector<uint8_t> f=compact_up->flush();
        if(!f.empty())compact_corr_tx->push(f.data(),f.size());
        const CompactSender::Status s=compact_corr_tx->status();
        const CompactUpstreamStats u=compact_up->stats();
        compact_corr_tx->stop();
        char buf[500];
        snprintf(buf,sizeof(buf),"compact corrections from %s to %s: %lld bytes in %lld packets (%.1f B/s lately), %lld of %lld epochs sent (every %d s now%s, every satellite refreshed within %.0f s); "
                 "%lld of the caster's %lld cells (%s), %lld bytes of its RTCM in",
                 cs.mount.c_str(),s.link.c_str(),s.bytes,s.packets,s.bytes_per_s,s.epochs_sent,s.epochs_in,s.every,s.whole?", each whole":"",s.refresh_s,
                 u.cells_kept,u.cells_in,compact_all?"all signals":"rover signals",u.bytes_in);
        log(buf);
    }
    if(compact_rx)
    {
        const CompactReceiver::Status s=compact_rx->status();
        compact_rx->stop();
        char buf[300];
        snprintf(buf,sizeof(buf),"compact corrections: %lld bytes, %lld packets, %lld lost, %lld bad CRC; %lld epochs (%lld with cells missing), %.1f%% of cells decoded; %s",
                 s.bytes,s.packets,s.lost,s.bad_crc,s.epochs,s.partial,s.cells_pct,s.joined?"joined":"never joined (no position, or no whole epoch)");
        log(buf);
    }
    if(!compact_tmp.empty())
    {
        std::error_code ec;
        std::filesystem::remove(compact_tmp,ec);
    }
    if(ntrip.caster||!ntrip.rtcm_filename.empty()||!ntrip.compact_out.empty())
    {
        if(const CompactSender *cx=ntrip_base.compact())
        {
            const CompactSender::Status s=cx->status();
            char buf[300];
            snprintf(buf,sizeof(buf),"compact corrections to %s: %lld bytes in %lld packets (%.1f B/s lately), %lld of %lld epochs sent (every %d s now%s, every satellite refreshed within %.0f s)",
                     s.link.c_str(),s.bytes,s.packets,s.bytes_per_s,s.epochs_sent,s.epochs_in,s.every,s.whole?", each whole":"",s.refresh_s);
            log(buf);
        }
        char buf[200];
        snprintf(buf,sizeof(buf),"RTCM: %lld bytes%s",ntrip_base.bytes,ntrip.caster?"":"");
        std::string s=buf;
        if(ntrip.caster)s+=", "+std::to_string(ntrip_base.caster.served())+" NTRIP streams served";
        log(s);
        ntrip_base.stop();
    }
    if(nmea_server.running())
    {
        nmea_notes();
        log("NMEA over TCP: "+std::to_string(nmea_server.served())+" clients served, "+std::to_string(nmea_server.dropped())+" dropped for falling behind, "+
            std::to_string(nmea_server.turned_away())+" turned away for room");
        nmea_server.stop();
    }
    if(!ok)
    {
        fprintf(stderr,"error: %s\n",error.c_str());
        return 1;
    }
    return 0;
}
