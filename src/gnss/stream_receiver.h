#ifndef GNSS_STREAM_RECEIVER_H
#define GNSS_STREAM_RECEIVER_H

#include "receiver.h"
#include "rtk.h"
#include "sample_source.h"

#include <atomic>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace gnss {

struct ReceiverSnapshot;
class Lc29hLink;

//settings for the realtime (streaming) receiver
struct StreamConfig
{
    //input. one of these
    SampleSource *source=nullptr;//not owned (the simulator, tests)
    std::string wav_filename;
    std::string raw_filename;//"-" for stdin
    std::string tcp;         //host:port
    SampleFormat format=SampleFormat::S16;//raw and tcp
    double sample_rate=0;                 //raw and tcp
    bool realtime=false;    //pace a file at real time speed as if it were live
    double seconds=std::numeric_limits<double>::infinity();
    double offset_seconds=0;//wav only
    //interpolate the input by this whole factor first (UpsampleSource): for
    //an SDR at 2.4 MS/s (an RTL-SDR), 3 so the tracking works as at 8 MS/s.
    //1 (the default) leaves the input as it is
    int upsample=1;
    //take a DC offset out of the input when it's over this (dB-Hz as a
    //line: DcBlockSource), 0 never
    double dc_block_dbhz=40;
    //(a test) the input handed over as an SDRplay RSP's API hands its
    //samples over, with these faults (NumberingTestSource's SPEC; empty:
    //as it is)
    std::string numbering_test;

    //what to track
    std::vector<SatId> svs;
    //the systems used: searched for, added from the fix's predictions (those
    //with an ephemeris: a nav file's, the state folder's, then their own)
    //and in the fixes. gps, galileo and beidou false turn one off whatever
    //the search says (GPS off: SBAS and QZSS too)
    bool search_gps=false;
    bool search_galileo=false;
    bool search_beidou=false;//BeiDou B1C (BDS-3: C19..C58)
    bool gps=true,galileo=true,beidou=true;
    //the systems the positions are from (all tracked satellites are still
    //tracked, and in the obs file)
    bool fix_gps=true,fix_galileo=true,fix_beidou=true;
    double search_interval=30;//seconds between searches for new satellites when live (at least 60 once there's a fix)
    //the satellite search (NoncoherentSearch): the signal each PRN's
    //correlations are added up over (GPS in 10 ms blocks, Galileo in 4 ms
    //ones of E1-B and E1-C), and the frequency window about the tuner offset
    //(the satellites' Doppler and the SDR oscillator's error) until the
    //offset is known or the GPS satellites found bound it
    double search_gps_ms=240;
    double search_gal_ms=96;
    double search_bds_ms=240;  //BeiDou B1C: 10 ms blocks (pilot and data codes), this long
    double search_max_hz=20000;
    //how far out the oscillator can be (ppm of L1: 100 is 157.5 kHz). When
    //nothing the first searches find agrees on its offset (+-search_max_hz
    //about the tuner offset), they look further out, search_max_hz either
    //side of more and more of it, up to this
    double osc_ppm=100;
    //how fast the receiver can be moving when it starts (m/s; 350, faster
    //than an airliner): the first search measures its velocity with the
    //oscillator's offset when the satellites don't agree on the offset alone
    double max_speed=350;
    //what's learnt about the receiver (its Galileo, BeiDou and QZSS offsets
    //from GPS) only from fixes this long after the first: the filters'
    //first minutes are a little out
    double learn_settle_s=300;

    double tuner_frequency_offset_for_carrier_aiding=-11000;
    bool use_carrier_aiding=true;
    //the SDR's LO against its sample clock (measured from code minus carrier,
    //as for the carrier smoothing) taken out of the carrier the code is aided
    //from, too: an RTL-SDR's tuner can be 200 Hz out, which would drag the
    //code tens of metres (and an RSP1A recording's was 3.9 Hz: 0.7 m/s).
    //The state keeps it with its tuning, for the next start
    bool lo_to_code_aiding=true;
    int galileo_coherent_ms=20;//pilot PLL coherent integration once CS25 is found
    //the weak signal carrier pull in and loops (ChannelSettings::fine_acquisition);
    //false: the Octave's Costas loop and FLL from the search
    bool fine_acquisition=true;
    //vector tracking: after each fix every channel is told the Doppler its
    //satellite should have (its carrier NCO follows it, FastChannel::set_aiding),
    //a satellite that's tracked but too weak to read its own time gets the
    //predicted transmission time, and unlocked ones search within
    //aided_window_hz of the prediction
    bool vector_tracking=true;
    //BeiDou before the first fix: the start's rough time (--time, a wav
    //file's name, or the system clock live) puts each channel's secondary
    //code in its 18 s frame, so a BeiDou fix needn't wait for B-CNAV1's time
    //(FastChannel::set_rough_time). A first fix from those alone needs 5
    //satellites and residuals under 30 m, else they wait for B-CNAV1
    bool rough_time=true;
    //the PLLs' loop filter is a Kalman filter (ChannelSettings::carrier_kf)
    //with the process noise for `dynamics`; false: fixed bandwidths
    bool carrier_kf=true;
    //GPS: the bits a satellite sends again (words read before) are predicted
    //and wiped off, the PLL then a full arctangent on gps_known_coherent_ms
    //sums (ChannelSettings::predict_bits)
    bool predict_bits=true;
    //GPS and QZSS C/A: after the bit PLL loses its phase its half cycle isn't
    //known until a subframe from after it's back (ChannelSettings::ca_half_reset)
    bool ca_half_reset=false;
    //and its half cycle from that many predicted bits in a row that came out
    //as predicted, 0 not (ChannelSettings::ca_half_bits)
    int ca_half_bits=0;
    //and the predicted bits' polarity voted after the wait for the signal
    //(ChannelSettings::ca_vote_after_wait)
    bool ca_vote_after_wait=false;
    //and a TLM word or HOW whose predicted bits came out the other way up
    //taken as a half cycle slip (ChannelSettings::ca_half_tlm)
    bool ca_half_tlm=false;
    //pilots following the prediction: a sum 10 dB down at once doesn't move
    //the PLL (ChannelSettings::pll_fade_freeze)
    bool pll_fade_freeze=false;
    //pilots whose lock's dropped restart from the prediction, not a search
    //(ChannelSettings::restart_predicted)
    bool restart_predicted=false;
    //Galileo's E1-B in its carrier loop with E1-C (ChannelSettings::gal_data_pll)
    bool gal_data_pll=false;
    //GPS's and QZSS's L1C pilot's carrier loop with its L1C-D and its C/A
    //each channel's own searches only where its satellite can be once the
    //oscillator's offset is measured, known (the state's) or bounded by the
    //first search: the satellite search's own window, about the offset,
    //its uncertainty (measured 150 Hz, the state's 1 kHz, or half the
    //bound) + the system's largest Doppler + the dynamics + the measured
    //motion, rather than +-max_freq_offset_to_try_in_hz (20 kHz) about it.
    //No satellite that search can find is outside it; a B1C or L1C
    //channel's search is 4 to 5 times cheaper (a cold start's CPU about
    //halves). Off: +-20 kHz as before
    bool narrow_channel_search=false;
    //(ChannelSettings::joint_l1c_pll), and BeiDou B1C's data with its pilot
    //(ChannelSettings::joint_bds_pll)
    bool joint_l1c_pll=false;
    bool joint_bds_pll=false;
    int gps_known_coherent_ms=0;//0: by dynamics (static 100, walk 40, car 20)
    //BeiDou B1C's pilot PLL coherent integration (10..100 ms): its pilot has
    //no data, just the secondary code, so like GPS with its bits known,
    //0: by dynamics (static 100, walk 40, car 20)
    int beidou_coherent_ms=0;
    double aided_window_hz=150;
    //blank (zero) stretches of input that are copies of the samples a little
    //before them (RepeatFinder: an SDR program's fill for a lost USB buffer),
    //both copies. The channels coast over them
    bool blank_repeats=true;

    //positions. ephemerides come from the signal, and nav_filename if given
    std::string nav_filename;
    bool decode_nav=true;       //use the ephemerides etc decoded from the signal
    double epoch_interval=0.1;  //s between epochs (positions and observables)
    double live_queue_s=4;        //live: seconds of samples that can wait for the processing before they're dropped
    //which satellites go into the positions as they rise and set and their
    //signals come and go: a satellite joins at elevation_mask (degrees) and
    //C/N0 cn0_mask (dB-Hz; Galileo's is the pilot's, as RINEX's S1C) and
    //stays until it's hysteresis below them. The obs file has every satellite
    double elevation_mask=5;
    double elevation_hysteresis=2;
    double cn0_mask=20;
    double cn0_hysteresis=2;
    std::string iono_model="auto";//auto (BDGIM once BeiDou's coefficients are decoded, else NeQuick G once Galileo's are, else Klobuchar), klobuchar, nequick or bdgim
    //(an LC29H's --iono dual or auto: a Bias-SINEX file of the satellites'
    //delays between their signals, CAS's daily DCB file say; without one only
    //Galileo's are known, from their broadcast BGDs)
    std::string biases_file;
    //(and without one the receiver fetches it itself: a cached CAS file in
    //the state directory if at most 14 days old, else downloaded in the
    //background; this keeps it to the cache)
    bool no_bias_download=false;
    //(and a satellite's measured once its carriers have levelled its two
    //codes' difference over this many epochs, 1 a second, of one arc)
    int iono_dual_min=600;
    //(auto's: measured from this many epochs, as dual's. The module's two
    //codes' difference is about 2 m an epoch and slow, so a few minutes'
    //level is a metre out (5 December's 2-4 minute pieces were); 60, the
    //old value, put those unlevelled values into the fit and the ranking.
    //BDGIM from the state let go when older)
    int iono_auto_min=600;
    double bdgim_max_age=86400;
    //(and a measured satellite's range from its second band's code, the
    //module's cleaner, as an L1 range with the measured ionosphere. On the
    //10 long roof recordings of 3-4 December, after their first 10 minutes,
    //every system measured: height rms 1.60 m (1.72 from L1's code, 1.78 the
    //Klobuchar model's), east-west sd 0.42 (0.59); --iono-dual-l1 for L1's)
    bool iono_dual_l5=true;
    bool cn0_deficit=false;       //PvtSettings::cn0_deficit
    bool kalman=true;           //positions from the navigation filter (nav_filter.h), else least squares each epoch
    std::string dynamics="walk";//the filter's motion: static, walk or car
    //positions from the code and carrier phase together (graphic.h: the
    //ionosphere drops out as the satellites move, and the code's multipath
    //and noise halve) rather than the carrier smoothed code
    bool graphic=false;
    double smoothing_shift_m=4; //m: a code that moves this far against its carrier over 5 s is smoothed over 5 s from then (HatchFilter; 0 for not)
    double smoothing=100;       //s: pseudoranges for the positions are carrier smoothed
                                //(Hatch filter) over up to this long, 0 for none. The
                                //obs file has the raw ones
    //each satellite's multipath and noise is measured from its code minus
    //carrier, smoothed as the pseudoranges are, over this long (s, 0: not) for
    //its weight in the positions (smoothing.h CmcMonitor). Used once it spans
    //multipath_min s
    //SBAS (sbas.h): "auto" tracks the SBAS satellites the GPS searches find
    //and uses the corrections of the one with corrections for the most
    //satellites in view, "off", or the PRNs to use (e.g. "122")
    std::string sbas="auto";
    //with "auto", an SBAS satellite whose own grid's mask (MT18) leaves the
    //receiver's position (its own fix) out of its service area isn't tracked
    //any more: its corrections can't be used here (sbas_choose never picks
    //it), and each one is a whole C/A correlator (WAAS's and MSAS's seen
    //from New Zealand). Looked at again after half an hour, from a fresh mask
    bool sbas_service_area=true;
    //GPS's and QZSS's L1C (GPS III, every QZSS satellite): "auto" tracks it
    //too where a satellite sends it, each started from the fix's prediction
    //once there is one, its CNAV-2 decoded, and its range in the fixes
    //instead of C/A's once it can be matched to C/A's (see do_epoch); "off" not
    std::string l1c="auto";
    //(with L1C) a GPS or QZSS satellite's C/A carrier follows its L1C pilot's
    //(FastChannel::set_pilot_ref) once the two have agreed for 5 s
    bool l1c_aiding=true;
    //QZSS (Japan's, seen across Asia and Oceania): satellites the GPS
    //searches find are tracked and used like GPS ones
    bool qzss=true;
    double multipath_window=600;
    double multipath_min=120;
    bool smoothing_iono=true;   //the smoothing follows the ionosphere model's change (else it
                                //lags by twice the ionosphere's rate times the smoothing time)
    int gps_week=0;//0: from the settings, the wav filename date, the system clock if live, or the nav file
    bool have_reference=false;
    double reference_lla[3]={0,0,0};
    SolverSettings corrections;
    int leap_seconds=18;//GPS-UTC for NMEA

    //warm start: with an approximate position and time and the ephemerides
    //or almanac the satellites in view and their Doppler are predicted, and
    //searched for in a narrow window rather than everywhere
    std::string state_dir;        //nav data and the last fix are loaded from here and saved at the end ("" none)
    double state_every_s=600;     //and live, saved this often too (s; 0 only at the end)
    std::string almanac_filename; //a YUMA almanac (GPS, as navcen publishes)
    bool have_approx=false;       //approximate position (else the last fix in state_dir)
    double approx_lla[3]={0,0,0};
    int approx_week=0;            //approximate GPS time of the first sample (else the wav filename
    double approx_tow=-1;         //date, or the system clock for live input). tow -1 not known
    double warm_window_hz=2000;   //+- this about the predicted Doppler until the oscillator offset is known
    double warm_window_known_hz=300;//and once it is
    bool warm_start=true;         //use the prediction when there is one

    //output
    std::string obs_filename;     //RINEX 3 observations (C1C L1C D1C S1C)
    double obs_interval=1;        //s between epochs in the obs file (a multiple of epoch_interval)
    //(--obs-daily DIR: RINEX 3.05 daily files in DIR at obs_interval (30 s
    //for a day's file at 30 s), one a GPS day, named IGS's long way
    //SSSSMRCCC_R_yyyyddd0000_01D_30S_MO.rnx: the header's marker (4
    //characters, default GNSS), its monument digit (changes when the antenna
    //moves), this receiver's digit (0 the LC29H, 1 the SDR), the country
    //code, the antenna's IGS type (unknown when empty) and its deltas H/E/N,
    //and the receiver's type. The raw stream is kept as well)
    std::string obs_daily_dir;
    //(its own interval: 30 s by default, the design's day's file; --obs-
    //interval sets it too when given, and the --obs file keeps its own)
    double obs_daily_interval=30;
    std::string marker_name="GNSS";
    int marker_number=-1;   //(-1: not given: MARKER NUMBER blank, the name's M 0)
    int receiver_number=-1; //(-1: the receiver's own: 0 the LC29H, 1 the SDR)
    std::string country="XXX";//(the long name's CCC: [A-Z0-9] only, Windows-safe)
    std::string antenna_type;
    double antenna_delta[3]={0,0,0};
    std::string receiver_type="gnss_receiver";
    std::string nav_out_filename; //RINEX nav file of the ephemerides at the end
    int nav_out_version=3;        //its version: 3 (3.04, BeiDou's in B1I's form, fitted) or 4 (4.02, as they were)
    bool keep_observables=false;  //put every epoch's observables in the result
    std::string out_dir;      //CSV files
    std::string nmea_filename;//"-" for stdout
    //every position given out (fix_rate), its NMEA 4.11 sentences (gnss/
    //nmea.h's nmea_sentences): GNGGA and GNRMC, once a second a GNGSA for
    //each system in it and each system's GSV (the satellites in view, their
    //C/N0), then GNGST (its sigmas and error ellipse, when it has them) and
    //GNVTG. For gnss_receiver --nmea-tcp; from the processing thread
    std::function<void(const std::string &sentences)> on_nmea;
    //(--nmea-extra) the NMEA file gets those sentences too, in place of
    //GPGGA and GPRMC alone
    bool nmea_extra=false;
    std::string sbas_log_filename;//every SBAS message decoded, appended as EMS lines (sbas.h)
    double status_interval=1; //seconds of signal between status lines. 0 for none
    bool verbose=false;       //everything the Octave printed
    //called every snapshot_interval seconds of signal (from the processing
    //thread: it should be quick) with what the receiver is doing
    std::function<void(const ReceiverSnapshot&)> on_snapshot;
    double snapshot_interval=1;
    //positions given out (the NMEA, on_fix, the snapshots' RTK position)
    //this many times a second, on the receiver clock's whole 1/fix_rate s
    //(epoch_interval goes down to it if it's longer). Each is RTK's, if
    //there's an RTK solution within its carry_max s (the last one's moved
    //on by the rover's carrier phase to now, kinematic and moving: the base
    //comes once a second, a second or so late), else the fix's
    double fix_rate=1;
    //every one of those: the fix's fields of a snapshot (t, the time, fix,
    //lat ... used_*, sbas_prn) and, with a base, its rtk's (mode, t, age,
    //ratio ... lat, lon, height, enu, baseline, sigma_enu; still, holding,
    //held_dd ... dropped):
    //the rest left empty. From the processing thread
    std::function<void(const ReceiverSnapshot&)> on_fix;
    //every obs epoch (each obs_interval s, whether or not an obs file is
    //written), its observables as the obs file's (LLI since the last), at the
    //GPS week and time of week of the receiver's clock: for an RTCM base
    //(gnss_receiver --ntrip-caster). From the processing thread
    std::function<void(int week,double tow,const std::vector<ObsValue> &obs)> on_obs;
    //(an LC29H's, run_lc29h_receiver) every epoch of its measurements, each
    //signal of both its bands on its own (ObsSignal: GPS's and QZSS's 1C
    //and 5Q, Galileo's 1C and 5Q, BeiDou's 2I and 5P; its GEOs left out, as
    //its fixes and RTK leave them), at the module's time: a carrier phase
    //only while its own RTK would take it (its slips and noise found here,
    //lc29h_receiver's arcs), LLI bit 0 where its arc started again, bit 1
    //its half cycle unknown. For an RTCM base (gnss_receiver --ntrip-caster,
    //--rtcm: NtripBase::signals). From the processing thread
    std::function<void(int week,double tow,const std::vector<ObsSignal> &obs)> on_signals;
    //RTK (rtk.h): a base's epochs, pushed by another thread (an NTRIP
    //client, a recorded stream). Each whole second's epoch is solved
    //against the base's at the same time when it comes (a second or so
    //later), and the positions given out (fix_rate) are from the last one
    //(GGA quality 4 fixed, 5 float, 2 DGNSS) carried on to their time.
    //Static RTK with dynamics static, kinematic else. null: none
    std::shared_ptr<BaseFeed> base_feed;
    RtkSettings rtk;
    //(RTK, with l1c) a GPS or QZSS satellite's L1C pilot's code and phase
    //in C/A's place where the base has its L1C too (RtkL1c; the base feed's
    //epochs with theirs, rtk_epoch_of's l1c)
    bool rtk_l1c=false;
    //(RTK) a satellite missing from its epochs for up to this many s (a
    //fade over a whole second) keeps its carrier phase arc, its ambiguity,
    //if it's back on the same channel with the same lock id and half cycle
    //flag and no loss of lock between, while RTK's fix is held
    //(RtkArcs::gap). Whole s, 0: a new arc. And only if its C/N0 was at
    //least rtk_arc_gap_cn0 dB-Hz before (a weak one missing has often slipped)
    double rtk_arc_gap=0;
    double rtk_arc_gap_cn0=0;
    //(RTK and the obs file) their epochs used this many s late (up to 2, up
    //to a whole number of epoch_interval), and a satellite whose channel lost its lock in that time has a loss of
    //lock at the epoch: its carrier phase there a new arc's. Usable ends
    //about 0.25 s after a signal goes but the loss is said 0.4-1.3 s in, so
    //an epoch between had the loop's phase on noise in the old arc. The
    //base's come a second or so late anyway. 0: as they come
    double rtk_late=0;
    //(gnss_receiver --rtk-known saved) rtk.known_pos from state_dir's
    //rtk_known.txt: the place a static (or still) hold that lasted
    //rtk_known_save_s s was at (a known place's from when the shadow filter
    //fixed with it), which is kept there (at the state's saves)
    bool rtk_known_saved=false;
    double rtk_known_save_s=600;
    //(for the tests: RtkFilter::debug_wrong_hold, the first hold's integers
    //a point this far (ECEF, m) from its fix's; NaN: none)
    double rtk_debug_wrong_hold[3]={NAN,NAN,NAN};
    //every nav_every_s, the ephemeris nearest now of each satellite tracked
    //(if it's within 2 hours of now; an LC29H's, of each satellite in its
    //epoch, its own B1I ones for BeiDou)
    std::function<void(const std::vector<Ephemeris> &eph)> on_nav;
    double nav_every_s=30;
    bool print_galileo_bits=false;
    int threads=0;            //0 for all the cores
    //input from an LC29H instead (lc29h.h; run_lc29h_receiver): its raw
    //measurements, opened and started by the caller (corrections are
    //written to it by the caller too)
    std::shared_ptr<Lc29hLink> lc29h;
    std::string lc29h_start;//("cold", "warm", "hot": the module restarted so first; "" not)
};

//what the receiver is doing, every StreamConfig::snapshot_interval (its
//on_snapshot): the fix and every satellite, for a display. gnss_receiver
//--gui-port sends it on as JSON (gui/PROTOCOL.md)
struct ReceiverSnapshot
{
    double t=0;                //seconds of signal
    int gps_week=0;            //GPS week and time of week now (0 and NAN until known)
    double gps_tow=NAN;
    int leap_seconds=18;       //GPS - UTC
    //the fix (fix false: none in the last 2 s)
    bool fix=false;
    double lat=NAN,lon=NAN;    //degrees
    double height=NAN;         //m above the WGS84 ellipsoid
    double height_msl=NAN;     //m above sea level (EGM96)
    double vel_enu[3]={NAN,NAN,NAN};//m/s
    double hdop=NAN,vdop=NAN;
    double sigma_enu[3]={NAN,NAN,NAN};//m, the navigation filter's
    int used_gps=0,used_galileo=0,used_beidou=0,used_qzss=0;//satellites in the fix
    int sbas_prn=0;            //the SBAS satellite whose corrections are in it, 0 for none
    std::string solver;        //"filter static" (or walk, car), "least squares", "graphic"
    std::string iono;          //"BDGIM", "NeQuick G", "Klobuchar", "Klobuchar (default)", "none"
    double first_fix=NAN;      //seconds of signal to the first fix
    double clock_bias=NAN;     //m (c times the receiver clock against GPS time)
    double clock_drift=NAN;    //m/s
    //the input
    std::string input;
    double fs=0;
    struct Sat
    {
        SatId sat;
        int state=0;           //0 searching, 1 pulling in, 2 tracking (no transmission time yet), 3 with its time
        double cn0=NAN;        //dB-Hz
        double el=NAN,az=NAN;  //degrees (with an ephemeris or almanac and a position)
        bool used=false;       //in the last fix
        bool excluded=false;   //left out of it as an outlier
        bool masked=false;     //below the elevation or C/N0 mask
        double doppler=NAN;    //Hz
        double locked_s=NAN;   //seconds since it locked
        double pseudorange=NAN;//m, raw, the last epoch's
        double carrier=NAN;    //cycles (RINEX's L)
        double residual=NAN;   //m, in the last fix
        double multipath=NAN;  //m rms, from its code minus carrier (after 2 minutes)
        double iono=NAN,tropo=NAN;//m, its corrections
        std::string loop;      //the carrier loop: "search", "hold", "bits", "pilot" (a pilot's PLL; GPS/QZSS C/A: its carrier on its L1C pilot's), "costas"
        bool aided=false;      //its carrier follows the receiver's prediction (vector tracking)
        bool time_from_rx=false;//its transmission time came from the receiver's fix
        int nav=0;             //nav data decoded: GPS subframes, Galileo I/NAV pages, BeiDou B-CNAV1 frames
        std::string eph;       //where its ephemeris is from: "decoded", "nav file", "state", "" for none
        int iod=-1;            //its IODE (GPS), IODnav (Galileo), IODE (BeiDou)
        double eph_age=NAN;    //s since its toe
        int health=0;
        bool healthy=true;     //its signal healthy as the receiver takes it (Ephemeris::healthy_e1: QZSS's L6 bit and Galileo's E5 ones aside, CNAV-2's L1C one)
        //L1C (GPS III's and QZSS's, --l1c auto): its L1C channel's state (as
        //state, -1 none) and C/N0; the satellite's range in the last fix was
        //its L1C's (on_l1c); a satellite with L1C alone (l1c_only, QZS-1R: the
        //rest of the row is its L1C channel's)
        int l1c_state=-1;
        double l1c_cn0=NAN;
        bool on_l1c=false,l1c_only=false;
        //(with a C/A beside it: its L1C channel's own values, as pseudorange,
        //carrier, doppler, locked_s, multipath, loop, aided and nav (CNAV-2
        //frames) above, for the GUI's row of its own; NAN, "" or 0 without)
        double l1c_pr=NAN,l1c_carrier=NAN,l1c_doppler=NAN,l1c_locked_s=NAN,l1c_multipath=NAN;
        std::string l1c_loop;
        bool l1c_aided=false;
        int l1c_nav=0;
        //(a module's input, an LC29H's) its L1-band signal ("" for the
        //SDR's), and its second band's: its name (L5, E5a, B2a), C/N0,
        //pseudorange (m), carrier phase (cycles), Doppler (Hz) and how long
        //its phase has been continuous (s)
        std::string sig;
        std::string sig2;
        double cn0_2=NAN;
        double pr2=NAN,carrier2=NAN,doppler2=NAN,locked2_s=NAN;
    };
    std::vector<Sat> sats;
    struct Sbas
    {
        int prn=0;
        double cn0=NAN;
        bool used=false;       //its corrections are in the fix
        bool locked=false;     //its PLL locked (its messages decoding)
        bool holding=false;    //in a dip, its loops held
        double el=NAN,az=NAN;  //degrees: from where it says it is (MT9), or was last run
        std::string pos;       //where that's from: "MT9", "state", "" not known
        double doppler=NAN;    //Hz
        double seconds=0;      //tracked for
        int messages=0;        //decoded
    };
    std::vector<Sbas> sbas;
    //what it keeps for its next run (StreamConfig::state_dir, "" none): the
    //values it learns about this receiver, as the state had them or as this
    //run has worked them out, and the satellites' data it holds (the GUI's
    //State tab)
    struct Learned
    {
        std::string key;       //as in the state's last_fix.txt: oscillator_offset_hz, galileo_minus_gps_m, beidou_minus_gps_m, qzss_minus_gps_m, l1c_minus_ca_m;
                               //and lo_minus_sample_clock_hz (kept with its tuning)
        double value=NAN;
        bool this_run=false;   //worked out this run (else the state's)
        int week=0;            //when it was last measured: GPS week and seconds (0 and NAN: not known)
        double tow=NAN;
        int n=0;               //from how many fixes (the oscillator's: satellites)
        //(the delays) what the filters have now, while it isn't learnt this
        //run yet: they work it out from the first fix, and it's learnt from
        //5 minutes after (StreamConfig::learn_settle_s). NAN otherwise
        double now=NAN;
    };
    std::string state_dir;
    std::vector<Learned> learned;
    struct Held
    {
        char sys='G';          //G, E, C or J
        int ephemerides=0;     //satellites with an ephemeris held
        double eph_age=NAN;    //s since the newest one's toe
        int almanacs=0;        //satellites with an almanac
        double alm_age=NAN;    //s since the newest one's toa
    };
    std::vector<Held> held;
    //RTK against a base (StreamConfig::base_feed), on: one's set
    struct Rtk
    {
        bool on=false;
        int mode=0;            //RtkResult::Mode of the last epoch solved (0 none yet)
        double t=NAN;          //that epoch: seconds of signal
        double age=NAN;        //s: its age of the base's
        //its position is the one given out now (the NMEA's, on_fix's): a
        //solution within carry_max s, carried on. False: the fix's is (the
        //corrections stopped, or the carrier phase can't carry it on), and
        //this is the last one, as it was
        bool current=false;
        double ratio=NAN;
        double need=NAN;       //the ratio a fix needs now (RtkFilter::ratio_needed)
        bool kinematic=false;  //RTK kinematic (else static)
        bool still=false;      //(kinematic) the antenna still now (its own carrier phase says)
        bool holding=false;    //fixes held: kinematic can move and stay fixed
        bool float_only=false; //(RtkSettings::float_only) never fixed: every epoch Float
        //(the distance guard, RtkSettings::max_km: the last epoch's) the
        //base's distance it went by (km), the limit in force (km) and on how
        //many bands, where fixing starts again (km), and float only for it now
        double base_km=NAN,max_km=NAN,resume_km=NAN;
        int bands=1;
        bool too_far=false;
        //(the SDR's RTK, since 5 December; held_dd -1: not said, an LC29H's,
        //and these are left out of the JSON) the DDs held now (0: none;
        //counted whether or not there are min_fix of them, which holding
        //says) and since when holding (seconds of signal), the last epoch
        //solved (seconds of signal: t is the position's, carried on from
        //it), none solved for over 2.5 s (the mode and the rest that one's,
        //carried on: up to carry_max s), a held fix found wrong and dropped
        //(check_hold) with none held since, those dropped this run, and
        //(--rtk-known) what's held is the known place's, which the shadow
        //filter hasn't fixed with yet (RtkFilter::known_unconfirmed)
        int held_dd=-1;
        double held_since=NAN;
        double solved=NAN;
        bool carried=false;
        bool rechecking=false;
        long long dropped=0;
        bool known_unchecked=false;
        int sats=0,dd=0,fixed_dd=0;
        //(display only, a Float's: the best-ratio candidate tried, of the
        //phase DDs there were (cand_na of cand_of), its phases' coherence and
        //why it didn't fix (RtkCandWhy). -1: this receiver doesn't have them
        //(an LC29H's path leaves them so, its JSON unchanged))
        int cand_na=-1,cand_of=0;
        double cand_coh=NAN;
        int cand_why=-1;
        //(display only, a Float's: its position is the best integer
        //equivariant estimate (RtkSettings::bie: the integer candidates'
        //places weighed), 1; the float's own, 0; -1 not said, and left out
        //of the JSON)
        int bie=-1;
        //(display only, an LC29H's: the test its first fixes go by, the
        //candidates' weights (RtkSettings::post): the chance its best
        //candidate's integers are wrong, the largest set tried this epoch's
        //(NAN: not tried), the most a fix takes (post_need; NAN: a receiver
        //whose RTK doesn't fix so, the SDR's, its JSON unchanged), and the
        //ambiguities a set needs for it (post_n))
        double post_fail=NAN,post_need=NAN;
        int post_n=0;
        double lat=NAN,lon=NAN,height=NAN;//the RTK position
        double enu[3]={NAN,NAN,NAN};//from the base, m
        double baseline=NAN;   //m
        double sigma_enu[3]={NAN,NAN,NAN};
        std::string base_name; //its mount point, say
        int base_id=-1;
        std::string base_antenna;
        double base_lat=NAN,base_lon=NAN,base_height=NAN;
        bool connected=false;  //the caster
        long long bytes=0;
        std::string caster_state;
        std::string datum;     //the base's datum (empty: not known)
        long long epochs=0,fixed=0,floated=0;//this run's
        double first_fix=NAN;  //seconds of signal to the first fix
    } rtk;
    //the input module's own position (an LC29H's, with the same corrections
    //as this receiver's RTK: its own RTK), on: there is a module
    struct Ext
    {
        bool on=false;
        std::string name;      //"LC29H"
        std::string firmware;
        double t=NAN;          //its last position's time (seconds of signal)
        int quality=0;         //GGA's: 0 none, 1 single, 2 DGNSS, 4 RTK fixed, 5 RTK float
        double lat=NAN,lon=NAN,height=NAN;//degrees, m (ellipsoidal: its height above sea level plus its geoid's)
        double height_msl=NAN;
        int sats=0;
        double hdop=NAN;
        double age=NAN;        //s, its corrections'
        int station=-1;
        double epe[3]={NAN,NAN,NAN};//its own error estimate north, east, down (m)
        //from this receiver's RTK position at the same time (both have one): m
        double d_h=NAN,d_v=NAN;
        long long epochs=0,fixed=0,floated=0;//this run's
        double first_fix=NAN;  //seconds of signal to its first RTK fix
    } ext;
};

//the receiver's RTK carrier phase arcs (StreamConfig::base_feed): each
//satellite's (and its L1C's, apart) goes on while it's in every RTK epoch
//from the same channel, with the same lock id and half cycle flag and no
//loss of lock between. The channel by its serial: its address moves when
//others are let go (live) or more are added. Until 4 December by its
//address, so one let go gave every satellite after it a new arc, new
//ambiguities. How often each cause started one again, for the log
struct RtkArcs
{
    enum Why {Missed1,Missed,Channel,Lock,Half,Lli,N_why};//(Missed1: one epoch missed, Missed: more)
    long long started=0;        //first arcs (a satellite new to RTK)
    long long again[N_why]={};  //started again, by the first cause of these
    long long missed_new=0;     //of those missed, back on a new channel too
    long long moved=0;          //kept, its channel's address moved (a new arc by the address)
    //(StreamConfig::rtk_arc_gap) a satellite missing from RTK epochs for up
    //to this many s keeps its arc if nothing else says it's new, its C/N0
    //was at least gap_cn0 dB-Hz before and RTK's fix is held (holding, set
    //before each epoch: before a hold the float's sigmas are too wide for a
    //half cycle slip across the gap to be gated); how often one was kept
    //so, and those back in time not kept, by the first cause of these
    enum GapNo {GapChannel,GapLock,GapHalf,GapLli,GapWeak,GapUnheld,N_gap};
    double gap=0;
    double gap_cn0=0;
    bool holding=false;
    long long bridged=0;
    long long refused[N_gap]={};
    //an RTK epoch's satellite: its arc (lli: a loss of lock since the last;
    //cn0: dB-Hz, for gap_cn0)
    long long epoch(const SatId &sat,bool l1c,double t,long long serial,const void *at,int lock,bool half,bool lli,double cn0=NAN);
    //after all of an epoch's
    void done(double t){prev2_t=prev_t;prev_t=t;}
    //between RTK epochs: the arc it'd go on in, -1 if none
    long long carry(const SatId &sat,bool l1c,long long serial,int lock,bool half,bool lli) const;
    //(StreamConfig::rtk_late) an epoch's satellite in arc whose channel lost
    //its lock just after: its arc there a new one of its own, and the next
    //epoch's a loss of lock if it's still in that arc (counted in late)
    long long lose(const SatId &sat,bool l1c,long long arc);
    long long late=0;

private:
    struct Arc
    {
        long long arc=0;
        double t=NAN;        //(the RTK epoch it was last in)
        long long serial=0;
        const void *at=nullptr;
        int lock=-1;
        bool half=false;
        double cn0=NAN;
        bool lost=false;     //(lose)
    };
    std::map<SatId,Arc> arcs,arcs_l1c;
    long long next=1;
    double prev_t=NAN,prev2_t=NAN;//(the last RTK epoch, the one before)
};

//runs the realtime receiver until the input ends, cfg.seconds have been
//processed or stop is set. results as for run_receiver (for live input the
//channel histories aren't kept)
bool run_stream_receiver(const StreamConfig &cfg,ReceiverResult &result,std::string &error,const std::function<void(const std::string&)> &log,const std::atomic<bool> *stop=nullptr);

//the same, from an LC29H (cfg.lc29h) instead of an SDR: its measurements
//through this receiver's fixes and RTK, its own position alongside (lc29h.h)
bool run_lc29h_receiver(const StreamConfig &cfg,ReceiverResult &result,std::string &error,const std::function<void(const std::string&)> &log,const std::atomic<bool> *stop=nullptr);

//writes the CSV files for a result (as gnss_receiver --out)
bool write_receiver_csvs(const std::string &dir,const ReceiverResult &r,std::string &error);

//the GPS time of a wav recording's first sample: from gnss_recorder's
//comment in the file (UTC), else from its name (SDRconnect's and
//gnss_recorder's ..._IQ_YYYYMMDD_HHMMSS_... in local time, or any
//..._YYYYMMDD_HHMMSSZ in UTC). how says which
bool time_of_recording(const std::string &filename,int leap_seconds,int &week,double &tow,std::string &how);
//and its centre frequency (Hz): from gnss_recorder's comment, else from its
//name (SDRconnect's and gnss_recorder's _<Hz>HZ, SDRuno's _<kHz>kHz)
bool centre_of_recording(const std::string &filename,double &hz,std::string &how);

}

#endif
