#ifndef GNSS_FAST_CHANNEL_H
#define GNSS_FAST_CHANNEL_H

#include "agc.h"
#include "bit_sync.h"
#include "carrier_kf.h"
#include "carrier_tracker.h"
#include "channel.h"
#include "correlator.h"
#include "fast_search.h"
#include "galileo_inav.h"
#include "beidou_bcnav1.h"
#include "gps_cnav2.h"
#include "galileo_secondary_sync.h"
#include "gps_lnav_decoder.h"
#include "jfft.h"
#include "lnav_predict.h"
#include "position_solver.h"
#include "signal_def.h"
#include "types.h"

#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

namespace gnss {

//the latest numbers from a channel for showing what's going on
struct ChannelStatus
{
    bool locked=false;
    bool searching=false;
    double freq_offset=0;
    double cn0=0;        //dB-Hz estimate from the last second of prompt points
    double agc=0;
    double tsv=NAN;      //last transmission time, NAN until the ambiguity is resolved
    int subframes=0;
    int lock_losses=0;
    double seconds_locked=0;
    bool pilot=false;    //Galileo: tracking the pilot with a PLL (CS25 found)
    double doppler=NAN;  //Hz
    bool code_ok=false;  //locked and (Galileo) the side peak check has passed
    int side_peak_jumps=0;//Galileo: times it was found on a BOC side peak and moved
    double side_ratio=NAN;//Galileo: the bigger of very early and very late over the prompt at the last check
    double lock_stat=NAN;//the lock test's statistic (ChannelSettings::lock_window_s), NAN until its window is full
    const char *carrier="";//what the carrier is doing: "search", "hold" (GPS: waiting for the bit sync), "bits" (GPS PLL), "pilot" (Galileo PLL) or "costas"
    bool aided=false;    //the carrier NCO follows the receiver's prediction (vector tracking)
    double pll_bandwidth=NAN;//Hz: the PLL's noise bandwidth now (the Kalman filter's follows the C/N0)
    bool time_from_rx=false;//its transmission time came from the receiver's prediction, not its own data
    bool pilot_aided=false;//(C/A) its carrier is its satellite's L1C pilot's (set_pilot_ref)
    bool pll_ok=false;   //the PLL's recent sums are locked (its measurements' lock_ok)
    int pilot_polarity_errors=0;//(C/A) subframes read the other way up from what its pilot's phase puts them: not its satellite's pilot
    int tlm_slips=0;     //(C/A, ChannelSettings::ca_half_tlm) half cycle slips from a TLM or HOW the other way up
};

//The realtime version of Channel. Same algorithm and loops (AGC, FLL/PLL, bit
//sync, nav decoding, ambiguity resolution, early/late PRN tracking with
//carrier aiding) but each block of samples goes through BlockCorrelator
//(float, vectorized) instead of a sin, cos, floor and mod for every sample.
//The 2D search is done on a decimated signal.
//
//Searches can be done straight away (deterministic, for files) or handed to
//another thread with request_search; the result is then moved on to the
//current block when it comes back.
//
//Galileo is always tracked on the pilot (E1-C), with a second correlator on
//E1-B for the I/NAV symbols. Tracking on E1-B itself (the Octave's
//gal_use_pilot=false, ChannelSettings::use_pilot) is only in Channel.
class FastChannel
{
public:
    //first_sample is the (1 based) sample number of the first sample that will
    //be pushed. if skip_first_block the first block is skipped like the Octave
    FastChannel(const SatId &sat,const ChannelSettings &settings,long long first_sample,bool skip_first_block=true);
    //the same on one of the satellite's signals (the one above: its
    //system's default_signal)
    FastChannel(const SatId &sat,Signal signal,const ChannelSettings &settings,long long first_sample,bool skip_first_block=true);

    void push(const cf *samples,size_t n);

    //samples that were lost (the input couldn't keep up). the channel moves
    //on by n samples and searches again. true if it was locked (it says
    //so itself unless quiet)
    bool skip_samples(size_t n,bool quiet=false);

    //sample number of the end of the last block that was locked (-1 if never)
    long long last_locked_sample() const {return last_locked;}
    long long first_sample_number() const {return first_sample+(long long)spc;}

    //async searching. if set this is called (from the thread calling push)
    //when the channel needs a search; something must then call
    //run_pending_search() on another thread
    std::function<void(FastChannel*)> request_search;
    void run_pending_search();

    //search +-half_width Hz about a predicted frequency offset (warm start)
    //rather than the whole range
    void set_search_window(double center_freq_offset_hz,double half_width_hz);
    //(a search result more than ChannelSettings::max_search_age_s old isn't
    //used as it is: the block it starts tracking on is searched again close
    //to its frequency, as the code phase carried forward could be a chip out)

    //start from a search that was already done (e.g. the satellite search)
    //on a block starting at sample block_start rather than searching again.
    //sensitive: from the satellite search's many blocks (NoncoherentSearch),
    //so not searched again on one block when it's a little old (a weak
    //satellite it finds can't be found in one): the code phase is carried
    //forward up to ChannelSettings::max_sensitive_age_s
    void set_initial_search_result(double frequency_offset_in_hz,int chip_offset_in_samples,double correlation,long long block_start,bool sensitive=false);

    //keep logs and prn points (for files). for live use turn off so memory
    //doesn't grow
    bool keep_history=true;

    const SatId &sat() const {return id;}
    const SignalDef &signal() const {return sig;}
    int block_len() const {return spc;}
    long long next_block_start() const;//sample number the next block starts at
    ChannelStatus status() const;

    //results (as Channel)
    std::vector<Measurement> measurements;
    std::vector<double> tows;
    std::vector<cd> prn_points;
    ChannelLogs logs;
    GalileoBits galileo_bits() const;
    int galileo_pages_ok() const {return inav.pages_ok;}

    //take and clear the measurements so far (for streaming)
    std::vector<Measurement> take_measurements();

    std::function<void(const std::string&)> log;

    //nav data as it's decoded (called from push)
    //GPS: every subframe with a good TLM and HOW (words as GpsLnavDecoder)
    std::function<void(const uint32_t words[10],const bool word_ok[10])> on_gps_subframe;
    //Galileo: every I/NAV page that passes its CRC. page_gst is the GST time
    //of week of the start of the page, or -1 until a page with the time has
    //been seen
    std::function<void(const GalileoWord &word,double page_gst)> on_galileo_page;
    //BeiDou: a B-CNAV1 frame's subframes 2 and 3 (CRC good: ok2, ok3) and
    //subframe 1's seconds of the hour in 18 s steps (-1 not decoded)
    std::function<void(const std::vector<uint8_t> &sf2,bool ok2,const std::vector<uint8_t> &sf3,bool ok3,int soh)> on_beidou_frame;
    //GPS's and QZSS's L1C: a CNAV-2 frame's subframes 2 and 3 (CRC good: ok2,
    //ok3) and subframe 1's TOI (-1 not decoded)
    std::function<void(const std::vector<uint8_t> &sf2,bool ok2,const std::vector<uint8_t> &sf3,bool ok3,int toi)> on_cnav2_frame;
    int cnav2_frames_ok() const {return cnav2.frames_ok;}
    int cnav2_frames_bad() const {return cnav2.frames_bad;}
    int beidou_frames_ok() const {return bcnav.frames_ok;}
    int beidou_frames_bad() const {return bcnav.frames_bad;}
    int beidou_frames_added() const {return bcnav.frames_added;}

    //Galileo pilot tracking: once the CS25 secondary code is found the
    //pilot's carrier is tracked with a PLL integrating this many ms
    //coherently (4..100, a multiple of 4, or 0 for no PLL: the Costas loop
    //all the time)
    void set_galileo_coherent_ms(int ms);
    //(the sample the receiver started at: the times in the log lines are
    //from it, not from this channel's start, so a channel added later says
    //the same times as the rest)
    void set_signal_start(long long sample){log_offset_s=(double)(first_sample-sample)/cfg.Fs;}

    //---- vector tracking: what the receiver's fix says this satellite should be
    //Its Doppler (Hz, as ChannelStatus::doppler) and the rate that changes at
    //(Hz/s) at a sample. The carrier NCO follows it and the loops only track
    //what's left, so they can be narrower (ChannelSettings::aided_bandwidth_hz);
    //when the signal goes the NCO (and the code, through carrier aiding) keeps
    //following it, so the channel waits for it (aided_coast_s) rather than
    //searching again; and searches are close to it. Called between pushes
    void set_aiding(double doppler_hz,double rate_hz_s,long long sample);
    void clear_aiding();
    //Hz the SDR's LO is from where its sample clock puts it (measured from
    //code minus carrier): taken out of the carrier before the code is aided
    //from it, since it moves the carrier and not the code. 0 (as it is
    //unless StreamConfig::lo_to_code_aiding) changes nothing
    void set_code_lo_hz(double hz) {code_lo_hz=hz;}
    //where its frequency offset is measured from for the lock's limit
    //(ChannelSettings::max_freq_offset_to_try_in_hz), and its search's
    //window is centred unless set_search_window says: the tuner offset
    //until this (the receiver's: the tuner offset less the oscillator's
    //offset once it's measured, so a crystal far out is tracked). Called
    //between pushes
    void set_limit_center(double freq_offset_hz,double search_half_hz=NAN);
    //(the receiver) lose the lock and search again over this window: what it
    //tracks isn't where its satellite is (with the oscillator's offset
    //measured). Called between pushes
    void search_again(double center_freq_offset_hz,double half_width_hz,const std::string &why);
    //Its transmission time (s, as Measurement::tsv) at a sample and the
    //pseudorange's rate (m/s). A satellite that's tracked but hasn't read its
    //time from its own data (too weak) takes it from this: the prediction is
    //good to microseconds and the ambiguity left is a whole ms (GPS: the bits
    //too, so it doesn't need the bit sync) or a 4 ms prn (Galileo, which must
    //agree with CS25). Called between pushes
    void set_time_hint(double tsv,double prr,long long sample);
    //BeiDou: a rough transmission time (BDT time of week at sample, to well
    //under 9 s: the receiver's start time from the system clock or a wav
    //file's name) puts the secondary code's frame, so its time needn't wait
    //for a B-CNAV1 frame; taken as the receiver's, which its frames check.
    //gen is which try of the rough time it is (its measurements carry it).
    //forget_rough_time drops it again (it was found to be a frame out)
    void set_rough_time(double tsv,long long sample,int gen);
    void forget_rough_time(){forget_rough=true;}
    bool has_time() const;

    //---- pilot aiding (GPS's and QZSS's C/A from the satellite's L1C pilot,
    //which has no half cycle and is tracked with longer sums). The pilot's
    //carrier phase, as its channel's Measurement::carrier (cycles), at sample
    //numbers over (and just before) the samples about to be pushed, all one
    //lock of it. While the bit PLL runs and they cover a block, the carrier
    //is the pilot's a quarter cycle round (IS-GPS-800J 3.2.1.6.1: L1C in
    //phase with P(Y), C/A in quadrature; on real satellites L1C's measured a
    //quarter cycle less than C/A's to 0.002-0.012 cycles): the NCO runs at
    //the pilot's frequency and each point is turned by the pilot's phase, so
    //this channel's carrier can't slip apart from it, its half cycle is
    //known, and the bits are read against the pilot's phase. Its own
    //discriminator only says how well its signal agrees (status().pll_ok).
    //Between pushes; clear_pilot_ref to stop (also when they don't cover)
    void set_pilot_ref(const std::vector<std::pair<long long,double>> &pts);
    void clear_pilot_ref();

    //---- joint carrier tracking (ChannelSettings::joint_l1c_pll). The C/A
    //channel's code NCO, to run C/A's correlation here: its code phase at a
    //sample (chips, 0..1022), its rate (chips a second), its C/N0, and the
    //shape of its 20 ms bits (bit_place: the 1 ms point at the sample is
    //this one of a bit, 0..19). Called between pushes (stream_receiver, each
    //chunk, from the C/A channel); clear_joint_ca to stop. The C/A prompts
    //are wiped with this channel's carrier NCO, so they're in this pilot's
    //phase frame a quarter cycle round (IS-GPS-800J 3.2.1.6.1), and added
    //to the pilot's PLL sums by their bits' own signs, weighted by the two
    //C/N0s.
    void set_joint_ca(long long sample,double phase_chips,double rate_chips_s,double cn0,int bit_place);
    void clear_joint_ca();
    //(a C/A channel: its state for the satellite's L1C channel's
    //set_joint_ca. False until it's locked, its code checked and its bits'
    //timing known)
    bool joint_ca_state(long long &sample,double &phase_chips,double &rate_chips_s,double &cn0,int &bit_place) const;

    //GPS: the data symbol (+1 for a 0 bit, -1 for a 1 bit) the satellite
    //sends at transmission time tsv (s of the GPS week, the middle of a bit),
    //or 0 if it isn't known. Called from push. See
    //ChannelSettings::gps_known_coherent_ms
    std::function<int(double tsv)> predict_bit;
    //GPS: the TLM word and HOW flags (bits 18 and 19) another satellite has
    //sent, for predicting this one's until it has read its own. Between pushes
    void set_shared_lnav(uint32_t tlm_word,uint32_t how_flags){lnav_predict.set_shared(tlm_word,how_flags);}

    //---- copies in the input (RepeatFinder): which copy has the signal where
    //this channel expects it. True if it's locked on a strong signal (33
    //dB-Hz or more) with its code checked, and then the mean power of the 1 or
    //4 ms prompt sums of n samples from sample number first (at or after
    //next_block_start) with the code and carrier NCOs carried on to there
    bool strong_lock() const;
    double prompt_power(const cf *x,int n,long long first) const;

private:
    SatId id;
    const SignalDef &sig;
    ChannelSettings cfg;
    long long first_sample;
    double log_offset_s=0;

    int samples_per_prn;
    int spc;
    double number_of_samples_per_chip;
    std::vector<double> prn;
    int prn_len;

    FastSearch search_engine;
    int search_len;//samples searched at the start of a block
    Agc agc;
    CarrierTracker carrier_tracker;
    CarrierTracker carrier_tracker_fast_points;
    BitSync bit_sync;
    GpsLnavDecoder nav_decoder;

    //carrier
    double freq_offset=0;
    double carrier_freq_phase_remainder=0;
    double code_lo_hz=0;//(set_code_lo_hz)
    double limit_center=NAN;//(set_limit_center: NAN the tuner offset)
    bool win_set=false;//(set_search_window called)

    //prn nco
    double phase=0;      //chips, like prn_nco.phase
    double frequency=0;  //chips per ms
    bool have_last=false;
    double last_end_mod=0;//phase mod prn_len of the last sample of the last block
    float code_last=0;    //code at the last sample of the last block
    float code_last_data=0;
    //a code period that ended on the last block's last sample is dumped at
    //the start of the next block (the correlator doesn't count a period
    //starting at sample 0): until then prn_count and the bits' prn numbers
    //are a period behind the code NCO, which is in the next one. 1 then,
    //else 0: the same test the next block makes. Every time worked out from
    //them adds it (a channel's first subframe, page or frame had its time
    //one code period early: 1 ms, 4 ms or 10 ms, 300 km or more of range,
    //until two more agreed about 12 s later)
    int nco_prn_ahead() const;

    //integrate and dump (prompt, early, late, and the same for the Galileo
    //data) of the prn so far
    BlockCorrelator corr;
    BlockCorrelator::Sums running;
    double running_count=0;
    long long last_crossing=-(1LL<<60);

    bool is_locked=false;
    bool ambi_resolved=false;
    double sv_tx_int_tow_counter=0;

    //a search from somewhere else to start with
    bool have_initial=false;
    double initial_freq=0;
    int initial_chip=1;
    double initial_corr=1;
    long long initial_block_start=0;
    bool initial_sensitive=false;

    //async search
    std::mutex search_mutex;
    bool search_pending=false;   //waiting for a result
    bool search_done=false;      //result ready
    std::vector<cf> search_block;
    long long search_block_start=0;
    double search_freq=0;
    int search_chip=0;
    double search_corr=1;

    long long m=0;
    long long skip=0;
    std::vector<cf> buffer;//a part block (size spc)
    size_t buffer_fill=0;

    //backing off from searching when locks keep failing
    int failed_locks=0;
    long long next_search_sample=0;
    long long last_locked=-1;

    //the lock test: I^2-Q^2 and I^2+Q^2 of the last lock_window_s of points
    //(1 or 4 ms prns with the Costas loop, the PLLs' coherent sums otherwise)
    std::vector<std::pair<double,double>> lock_ring;
    size_t lock_pos=0,lock_n=0;
    double lock_sd=0,lock_sp=0;
    double lock_fail=0;  //seconds the test has failed, less the seconds it has passed (not below 0)
    bool lock_ok=false;  //the window is full and the test passes
    double lock_unit_s=0.001;//seconds each point or sum is
    void reset_lock_test(double unit_seconds);
    bool carrier_narrow=false;//the carrier loops have narrowed (ChannelSettings::carrier_narrow_after_s)
    void set_carrier_loops(bool narrow);
    void update_lock_test(const std::vector<cd> &points,bool &unlocked_now);

    //---- the carrier pull in and loops (ChannelSettings::fine_acquisition)
    enum class Carrier {Costas,Acquire,Hold,BitPll,Pilot};
    Carrier mode=Carrier::Costas;
    double mode_start=0;          //s (block time) it started
    //Acquire, GPS: 5 ms sums with the NCO held (and the 1 ms points not in one yet)
    std::vector<cd> acq_units,acq_pending;
    //Acquire, Galileo: the 4 ms pilot points with the NCO held, and each
    //CS25 phase and frequency's power summed over 100 ms segments
    std::vector<cd> acq_points;
    long long acq_first_index=-1; //prn index of acq_points[0]
    std::vector<double> acq_power;//25 x 64
    std::vector<cd> acq_last;     //the last segment's (25 x 64)
    long long acq_last_index=0;   //prn index the last segment starts at
    int acq_segments=0;
    int acq_try=0;
    JFFT acq_fft;
    int acq_fft_size=0;
    //Hold, GPS: an FLL on 5 ms sums keeps the frequency while the bit sync settles
    cd hold_prev=0;
    bool hold_have_prev=false;
    double hold_since=0;          //s: the lock fails after hold_timeout_s with no bit PLL
    int hold_n=128;               //5 ms sums each frequency check is over (as many as the search needed, at least 128)
    //BitPll, GPS (pll_phase, pll_acc and pll_n are shared with the pilot PLL)
    cd bit_acc=0;                 //the rotated points of this bit
    int bit_cnt=0;
    bool bit_started=false;
    bool pll_phase_set=false;
    double bit_pll_since=0;
    //a Costas PLL on 20 ms sums also sits still 25 Hz out (half a cycle a
    //bit): the two halves of each bit are then a quarter cycle apart, which
    //this (their product, averaged over about a second of bits) shows
    //predicted bits (predict_bit): the transmission time at the start of
    //this block, the symbol of the bit now, the sign of the wiped sums (0
    //until it's been seen), and whether the sum so far is all wiped
    double block_start_tsv=NAN,next_block_tsv=NAN;
    LnavPredictor lnav_predict;//(ChannelSettings::predict_bits) from the subframes read
    double bit_tsv=NAN;//the middle of the bit now
    //a word's wiped bits that came out the wrong way up: the prediction was
    //wrong (a new ephemeris) and is forgotten
    long long wd_index=-1;
    int wd_bits=0,wd_bad=0;
    //(the word whose wiped bits have come out the wrong way up: the rest of
    //it isn't wiped, on a signal strong enough that one wrong is the
    //prediction's, not noise)
    long long wd_distrust=-1;
    //(ChannelSettings::ca_half_tlm: the TLM's and HOW's predicted bits in a
    //row that came out the other way up past noise)
    int tlm_wrong=0;
    //(the wiped bits' sums: their mean and mean square over about the last
    //100 predicted bits, so their SNR. A wrong prediction's bit comes out the
    //other way up at full size, noise's near nothing, and how far out noise
    //goes is from this, not the C/N0 estimate: from 1 ms points that read 30
    //dB-Hz now and then on a 19 dB-Hz signal)
    double wd_m1=0,wd_m2=0;
    int wd_n=0;
    double wd_last_tsv=NAN;//(the last bit in them: after a gap they start again)
    double bit_snr() const;//(A^2/sigma^2 of a 20 ms bit; NAN until 50 bits)
    //(ChannelSettings::ca_half_tlm: their SNR and mean before the last gap,
    //and the gap's length, s; and whether word word_now of its subframe is
    //the TLM or HOW just after a gap of a subframe or less, with the SNR
    //before it known: those are judged on it, the SNR now not known yet)
    double wd_gap_rho=NAN,wd_gap_m1=NAN,wd_gap_len=INFINITY;
    bool tlm_gap_ref(int word_now) const {return cfg.ca_half_tlm&&!predict_bit&&(word_now<2)&&std::isfinite(wd_gap_rho)&&(wd_gap_len<=6.5);}
    int bit_sym=0,wipe_pol=0,pol_n=0;
    double pol_acc=0;
    //(ChannelSettings::ca_half_bits) predicted bits in a row that came out,
    //wiped, as predicted since the phase was last taken again, and whether
    //they've had a word's D25 (a stale D30 turns D1-D24 over, not it), and
    //their wiped sums' sum and sum of squares;
    //whether they're still to say its half cycle since then; and whether
    //the half's theirs with no subframe all from after to say it yet
    int hb_n=0;
    double hb_s1=0,hb_s2=0;
    bool hb_par=false,hb_check=false,hb_prov=false;
    bool sum_known=true;
    cd fl_h1=0,fl_h2=0,fl_x=0;
    double fl_mag=0;//(the products' magnitudes, the same way: how coherent they are)
    int fl_bits=0;
    bool fl_verified=false;//the check has passed since the bit PLL started (the measurements wait for it)
    long long last_bit_prn=-1;//prn index of the last bit given to the LNAV decoder (a gap resets it)
    //either PLL: short sums and a wider loop while the signal is strong
    //(ChannelSettings::pll_fast_cn0): it follows the antenna's motion and the
    //oscillator closely
    bool pll_fast=false;
    double pll_fast_since=-1e9;
    bool pll_choose_fast(double t);   //true if it changed
    void pll_keep_recent(double unit_seconds);
    //either PLL: coherent sums whose phase error was over 45 degrees (GPS)
    //or 90 (Galileo) over the last 2 s
    std::vector<uint8_t> pll_bad;
    size_t pll_bad_pos=0;
    int pll_bad_count=0,pll_bad_n=0;
    //and over the last half second, which says if the measurements are
    //usable: a PLL at 20 dB-Hz has about 10% bad, with no signal it's half
    std::vector<uint8_t> pll_recent;
    size_t pll_recent_pos=0;
    int pll_recent_count=0,pll_recent_n=0;
    double pll_recent_max=0.25;
    void pll_bad_reset(double unit_seconds);
    bool pll_bad_add(bool bad,double fraction);//true when too many are bad
    bool pll_recent_ok() const;
    double hold_limit=8;          //s: hold_timeout_s for a new lock, less when the bit PLL lost its phase
    //the coherent sums finished this block (for the lock test and C/N0)
    std::vector<cd> units;
    double unit_s=0.001;
    double cn0_unit_s=0;

    //pilot aiding (set_pilot_ref)
    std::vector<std::pair<long long,double>> pref;//(sample, the pilot's carrier phase in cycles), by sample
    bool pref_block=false;   //this block's carrier is the pilot's
    bool pref_was=false;     //the last block's was
    bool pref_enter=false;   //the first block on it (gps_bit_pll turns its open sums to it)
    double pref_k=0;         //whole cycles its carrier is from the pilot's (its own count carried on, from when it went on it)
    double pref_on_t=-1e9;   //when it went on it (s): a subframe that started before isn't one way up
    double pref_N0=0;        //the NCO phase at this block's start (cycles)
    double pref_f=0;         //and its frequency (Hz, as freq_offset)
    long long pref_s0=0;     //this block's first sample
    std::vector<long long> pt_mid;//each point's middle sample (this block)
    bool pref_at(long long s,double &c) const;//the pilot's carrier at sample s (interpolated, or 15 ms on from the ends)
    double pref_pll_phase(long long s) const;//pll_phase that puts the carrier at s on the pilot's

    //vector tracking
    bool aid_have=false;     //a prediction to follow
    double aid_d0=0,aid_rate=0;
    long long aid_sample=0;
    bool aid_active=false;   //the NCO follows it
    bool aid_snap=false;     //a new lock: take the prediction's frequency rather than the search's (if they agree)
    double loop_freq=0;      //the loops' frequency on top of the prediction (Hz, as freq_offset)
    bool hint_have=false;
    bool hint_rough=false;   //(set_rough_time)
    bool forget_rough=false;
    bool rough_time=false;   //(its time is from a rough time, not yet from its B-CNAV1)
    int hint_rough_gen=0,rough_gen=0;//(which try of the rough time: Measurement::rough_gen)
    double hint_tsv=0,hint_prr=0;
    long long hint_sample=0;
    bool time_from_rx=false;
    int frame_off_said=0;//(its frames' time not the channel's: said)
    double lost_at=-1;       //s: when the PLL lost its phase (waiting for the signal from then)
    int hint_misses=0;       //time hints in a row the code didn't agree with
    long long drop_wait_from=-1;//(restart_predicted) a pilot's lock dropped at this sample: waiting for the prediction
    bool pll_resnap=false;   //the pilot PLL takes its next sum's phase as it is (after losing it, following the prediction)
    //waiting for a lost signal with the prediction driving the NCO. The
    //Kalman filter expects the signal as it was while locked (good_cn0): the
    //C/N0 estimate reads nothing for a second after it comes back (a window
    //of noise then signal), which would leave the gains tiny and the phase
    //hanging half a cycle out
    bool coasting=false;
    double good_cn0=NAN;
    double coast_freq=NAN;   //the prediction's frequency (as freq_offset) with good_loop_freq: the code NCO's while the code loop waits
    //the PLLs' Kalman filter (ChannelSettings::carrier_kf), and the rate
    //(Hz/s, as the points turn) it has the NCO's frequency change at
    CarrierKF kf;
    double nco_rate=0;
    void kf_start(double sd_phase,double sd_freq);
    double good_loop_freq=0; //loop_freq while the PLL was last locked (smoothed): back to it when the signal goes
    bool good_loop_freq_set=false;
    //(ChannelSettings::pll_fade_freeze) the pilot PLL's sums' amplitude a
    //point before the AGC while locked (smoothed), how long it's been learnt
    //(s: none frozen until half a second), and how long the sums have been
    //frozen in a row (s: a second of that with the loss not called is the
    //signal weaker, learnt again), with their sum, sum of powers and points
    //(adding up: the signal's there, weaker)
    double fz_amp=0,fz_t=0,fz_gone_t=0,fz_pow=0,fz_pts=0;
    cd fz_acc=0,fz_coh=0;//(fz_acc: the sum before the AGC)
    std::vector<std::pair<cd,int>> fz_run;//(the frozen sums and their points)
    std::vector<double> fz_gain;//(the block's points' AGC gains)
    bool fz_now=false;//(the last sum was the noise's: the code loop waits too)
    void use_time_hint(long long block_end_sample);
    void drop_lock(const std::string &why);
    void drop_time();//(restart_predicted)

    void start_acquire(double t);
    void enter_hold(double t,bool fresh);
    void enter_bit_pll(double t);
    void forget_half(double t);
    void acquire_gps(const std::vector<cd> &points,double t,double &freq_step,bool &failed);
    void acquire_galileo(const std::vector<cd> &points,long long first_index,double t,double &freq_step,bool &failed);
    //the pilot's secondary code (Galileo CS25, BeiDou B1C's 1800 chips): each
    //chip's sign on the composite carrier, and the sign of prn idx when its
    //chip 0 is at prn c0
    std::vector<double> sec_tab;
    int sec_len=25;
    double sec_w(long long idx,long long c0) const {const long long L=sec_len;return sec_tab[(size_t)((((idx-c0)%L)+L)%L)];}
    //BeiDou: the secondary code phase (as cs_chip0) the receiver's prediction
    //puts the prn in progress at sample S in (false without one)
    bool hint_sec_phase(long long S,long long &c0) const;
    long long acq_c0_pred=-1;  //(for the acquisition, -1 not known)
    long long cur_block_end=0; //sample number at the end of the block being processed
    void hold_gps(const std::vector<cd> &points,double t,double &freq_step,bool &failed);
    void gps_bit_pll(std::vector<cd> &points,std::vector<cd> &nav_bits,double t,double &freq_step);

    //status
    ChannelStatus st;
    std::vector<cd> recent_points,recent_units;
    double cn0_points=NAN,cn0_units=NAN;
    long long locked_blocks=0;

    //Galileo data (E1-B) correlator, on the same carrier and code as the pilot
    GalileoInavDecoder inav;
    BcnavDecoder bcnav;   //BeiDou B-CNAV1
    Cnav2Decoder cnav2;   //GPS's and QZSS's L1C CNAV-2
    //the predicted sign of a data symbol (B-CNAV1's, CNAV-2's) in prn idx, as
    //its decoder's add gets it (the data after the pilot PLL's turn, times
    //data_turn: B1C's -Im, L1C's Re), 0 if not known
    float frame_predicted(long long idx) const
    {
        const long long L=sec_len;
        const long long rel=idx-cs_chip0;
        const long long frame=(rel>=0)?rel/L:-((-rel+L-1)/L);
        return (sig.nav==NavKind::CNAV2)?cnav2.predicted(frame,(int)(rel-frame*L)):bcnav.predicted(frame,(int)(rel-frame*L));
    }
    //(the frame decoders that predict symbols)
    bool frames_predict() const {return (sig.nav==NavKind::BCNAV1)||(sig.nav==NavKind::CNAV2);}
    //(a decoded frame's start: the prn index and its BDT, for the time)
    bool bds_anchor_pending=false;
    long long bds_anchor_idx=0;
    double bds_anchor_tow=0;
    std::vector<GalileoInavDecoder::Page> new_pages;
    long long prn_count=0;//prn dumps since tracking started (Galileo symbol index)

    //Galileo CS25 sync and the pilot PLL
    std::vector<std::pair<long long,cd>> cs_hist;//index and value of the latest pilot points
    long long cs_chip0=0;//a prn index that's chip 0 of CS25
    bool pilot=false;
    double pll_phase=0;  //cycles
    cd pll_acc=0;
    cd pll_dacc=0;       //(gal_data_pll) E1-B's sum, each symbol the way up it is
    //(joint_l1c_pll, joint_bds_pll: the data and C/A prompts this sum, each
    //by its weight and sign: only in the loop's discriminator, not the lock
    //test, C/N0 or the freeze)
    cd pll_jacc=0;
    //(joint_l1c_pll: the C/A channel's code NCO and what its prompts gave
    //this block, per pilot point: the sum over the biggest run of 1 ms
    //prompts inside one of its bits, and that run's seconds)
    BlockCorrelator ca_corr;
    bool ca_ref=false;
    long long ca_ref_sample=0;
    double ca_ref_phase=0,ca_ref_rate=0,ca_ref_cn0=NAN;
    int ca_ref_place=-1;
    std::vector<double> ca_prn;
    std::vector<cd> joint_ca_points;
    std::vector<double> joint_ca_seconds;
    //(whether this block's pilot PLL, over points points, can take C/A's
    //prompts at all: the joint pass is only run then)
    bool joint_ca_wanted(size_t points) const;
    //(gal_data_pll) the pilot's latest points before the AGC (dd_pts, the
    //last 32 of the dd_pts_n since the ring was last reset: losing the
    //phase, or a new acquisition, so a sum never spans a jump of it), the
    //amplitude of their sums while E1-B's in the loop (smoothed), how long
    //that's been learnt (s) and how long the sums have been too weak for it
    //in a row (s)
    cd dd_pts[32]={};
    long long dd_pts_n=0;
    double dd_amp=0,dd_t=0,dd_weak_t=0;
    int pll_n=0;
    int coherent_points=5;
    int pll_warmup=0;    //points left at the start of pilot mode with 4 ms and an FLL to pull in
    cd pll_prev=0;
    std::vector<uint8_t> pilot_neg;//1 if a wiped pilot point was negative (the last second)
    size_t pilot_neg_pos=0;
    int pilot_neg_count=0;

    //Galileo transmission time from the I/NAV pages
    bool gal_anchored=false;
    double gal_seconds=0;
    long long gal_anchor_index=0;
    double gal_anchor_tow=0;

    //raw observables
    double nco_whole=0;  //whole carrier NCO cycles (with carrier_freq_phase_remainder the NCO phase at the block start)
    int lock_id=0;
    int gps_inverted=-1; //from the last subframe: 1 inverted, 0 not, -1 not known
    double half_from=-1e9;//(ChannelSettings::ca_half_reset, ca_half_bits) when its phase was last taken again (s): a subframe that started before doesn't say its half cycle
    //a subframe whose time didn't follow on from the channel's (s: its time
    //less the channel's), NAN none: believed only if the next agrees
    double tow_shift_pending=NAN;
    long long gal_shift_index=0;//(Galileo: the page that said tow_shift_pending)
    long long subframes_rejected=0;

    //search window (set_search_window, else the whole range)
    double win_center=0,win_half=0;
    bool win_dirty=false;//(set_search_window can come while a search runs on another thread: it's put on the engine before the next one, under search_mutex)
    bool fresh_search(const cf *block,long long since,double &f,int &chip,double &corr);

    //code checks: BOC side peaks (Galileo) and settling after a lock or a jump
    int very_samples=0;     //very early/late this many samples either side of the prompt (0: no check)
    int sp_window_blocks=25;//blocks a check is over (0.2 s)
    double sp_p=0,sp_ve=0,sp_vl=0;
    cd sp_pc=0,sp_vec=0,sp_vlc=0;//(fine_acquisition) the same added up coherently: the carrier phase is locked
    int sp_blocks=0;
    double last_side_ratio=NAN;
    int sp_suspect=0;  //(a weak signal's check said side peak once: +1 early, -1 late)
    int sp_extend=0;   //(windows the check has been made longer by, unclear)
    bool code_verified=true;//no side peak (a check has passed since the lock or the last jump)
    long long code_blocks=0;//blocks since the lock or the last jump

    void process_block(const cf *a_org);
    void galileo_after_tracking(std::vector<cd> &points,std::vector<cd> &data,long long first_index,bool &unlocked_now);
    void galileo_pilot_pll(std::vector<cd> &points,std::vector<cd> &data,long long first_index,double &freq_step);
    void fill_observables(Measurement &meas,double block_freq,long long sample) const;
    void start_tracking(double f,int chip,double corr,long long blocks_since);
    void say(const std::string &s);
    void update_cn0(const std::vector<cd> &points,const std::vector<cd> &sums,double sum_seconds);
};

}

#endif
