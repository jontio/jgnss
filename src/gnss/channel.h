#ifndef GNSS_CHANNEL_H
#define GNSS_CHANNEL_H

#include "agc.h"
#include "bit_sync.h"
#include "carrier_tracker.h"
#include "galileo_secondary_sync.h"
#include "gps_lnav_decoder.h"
#include "integrate_and_dump.h"
#include "position_solver.h"
#include "prn_block_nco.h"
#include "search_2d.h"
#include "signal_def.h"
#include "types.h"

#include <functional>
#include <string>
#include <vector>

namespace gnss {

struct ChannelSettings
{
    double Fs=8000000;
    int prns_per_correlation=15;//prns per block. GPS 15, GAL 2
    double max_freq_offset_to_try_in_hz=20000;

    //carrier aiding is less noisy for the prn tracking
    bool use_carrier_aiding=true;
    double tuner_frequency_offset_for_carrier_aiding=-11000;//set in sdruno

    //gains for EL prn_nco freq and phase update
    double chip_tracking_error_phase_gain=0.25/2;
    double chip_tracking_error_freq_gain=(1.0/2000)*2;
    //FastChannel only: each prn's early and late wiped of the data bit or
    //CS25 chip (and the Galileo data's added) before they're summed over the
    //block, and the DLL gain times dll_narrow_factor after dll_narrow_after_s
    //of lock
    bool dll_wipe=true;
    double dll_narrow_factor=0.25;
    double dll_narrow_after_s=2;
    //FastChannel only: a search result older than this isn't used as it is:
    //the block is searched again close to its frequency
    double max_search_age_s=0.25;
    //but one from the sensitive satellite search (its frequency to 20 or
    //30 Hz, which moves the code 0.15 samples a second) is carried forward
    //up to this
    double max_sensitive_age_s=2;
    //FastChannel only, Galileo: check for BOC side peaks with very early and
    //late replicas half a chip either side, and jump when one of them is
    //side_peak_ratio times the prompt or more (about 0.5 on the main peak, 2
    //on a side peak)
    bool side_peak_check=true;
    double side_peak_ratio=1.0;
    //FastChannel only: measurements are marked usable this long after a lock
    //or a code jump (and for Galileo once a side peak check has passed)
    double settle_s=0.5;
    //FastChannel only: the lock test. Its statistic is
    //sum(I^2-Q^2)/sum(I^2+Q^2) of the carrier-corrected prompt points over
    //lock_window_s: with the carrier locked the signal is on the I axis so
    //it's about s/(1+s) (s=C/N0*T, the SNR of a point; 0.5 at 30 dB-Hz for
    //GPS), and 0 +- 1/sqrt(points) for noise. The test fails below
    //lock_threshold (about 26 dB-Hz for GPS), and once it has failed for
    //lock_fail_s more than it has passed the channel is unlocked.
    //Measurements are only usable while it passes
    double lock_window_s=0.5;
    double lock_threshold=0.25;
    double lock_fail_s=0.5;

    //carrier tracking
    double carrier_phase_error_gain=0.18/2;
    double frequency_offset_gain=0.25*2;
    //FastChannel only: the carrier loops (the Costas phase loop, the FLL and
    //for Galileo the fast points' filter) narrow to these
    //carrier_narrow_after_s after a lock, once the FLL has pulled in the
    //search's frequency error (up to half a bin: 33 Hz GPS, 125 Hz Galileo).
    //Wide they jitter tens of Hz with weak signals and the Costas loop slips
    //half cycles (once a second at 33 dB-Hz for GPS, against none narrow),
    //which spoils the nav bits and the carrier phase. 0 gains: don't narrow
    double carrier_narrow_after_s=0.2;
    double carrier_phase_error_gain_narrow=0.03;
    double frequency_offset_gain_narrow=0.05;
    double fast_points_lpf_3db_freq_narrow=30;
    //FastChannel only: the FLL's discriminator is cross*sign(dot)
    //(CarrierTracker::fll_cross_dot) rather than the Octave's
    bool fll_cross_dot=true;

    //FastChannel only: the carrier pull in and loops for weak signals.
    //Rather than a Costas loop and FLL from the search's frequency (up to
    //half a bin out: 33 Hz GPS, 125 Hz Galileo), the NCO is held at it while
    //the prompt points show where the signal is (the code loop waits too):
    // - GPS: an FFT of the squares of 5 ms sums gives the frequency to a
    //   fraction of a Hz. Then an FLL holds it while the maximum likelihood
    //   bit sync (BitSync::ml) finds where the bits start, then a PLL with
    //   an arctangent (Costas) discriminator on gps_coherent_ms sums within
    //   the bits (whole 20 ms bits by default) takes over
    // - Galileo: a search over the 25 phases of CS25 and the frequency,
    //   coherent over CS25's 100 ms, gives both and the carrier phase. Then
    //   the pilot PLL
    //Each search is tried on more and more points (GPS 0.3 to 2.6 s, Galileo
    //0.3 to 2.4 s) and the lock fails if nothing is clear by then, as it
    //does if the bit sync takes more than hold_timeout_s (it takes about 25
    //bits when strong and several hundred at 20 dB-Hz)
    bool fine_acquisition=true;
    double pll_bandwidth_hz=10;//GPS bit PLL and the Galileo pilot PLL (--dynamics: static 7, walk 10, car 15)
    int gps_coherent_ms=20;    //5, 10 or 20
    //while the C/N0 is at least pll_fast_cn0 (the pilot's for Galileo) the
    //PLLs use 5 ms (GPS) or 4 ms (Galileo) sums and at least
    //pll_fast_bandwidth_hz, back below pll_fast_cn0-3 (at most every 2 s):
    //strong signals don't need 20 ms sums, and the wider loop follows the
    //antenna's motion and the oscillator closely
    double pll_fast_cn0=33;
    double pll_fast_bandwidth_hz=20;
    //vector tracking (FastChannel::set_aiding): the PLLs' bandwidth while the
    //NCO follows the receiver's prediction (not with strong signals, which
    //use the fast loops), how long a channel whose signal has gone waits for
    //it following the prediction, and the oldest prediction it follows
    double aided_bandwidth_hz=10;//(--dynamics static: 3)
    double aided_coast_s=15;
    double aid_max_age_s=2;
    double aided_window_hz=150;//searches within this of the prediction
    //the PLLs' loop filter on the 20 ms sums (under pll_fast_cn0) is a Kalman
    //filter (CarrierKF) whose gains follow the C/N0 and this process noise:
    //the oscillator's white and random walk frequency noise (cycles^2/s,
    //cycles^2/s^3) and the antenna's jerk (cycles^2/s^5). --dynamics: static
    //0.01 0.03 0, walk 0.05 0.3 20, car 0.1 1 1000. false: the fixed
    //bandwidths above. Strong signals keep the fixed fast loop: the filter's
    //would be 45 to 70 Hz there, which made the carrier phase noisier on the
    //simulator
    bool carrier_kf=true;
    double kf_q_phase=0.05,kf_q_freq=0.3,kf_q_jerk=20;
    //FastChannel only, GPS: with the data bits predicted
    //(FastChannel::predict_bit) they're wiped off, the PLL's discriminator is
    //a full arctangent (no squaring loss, and it can't sit half a cycle out)
    //and under pll_fast_cn0 its sums are this long (20 to 100 ms, whole bits)
    int gps_known_coherent_ms=20;
    //FastChannel only, GPS: once a satellite's words have been read the bits
    //it sends again are predicted (LnavPredictor) and wiped off as above
    bool predict_bits=true;
    //FastChannel only, GPS: when the bit PLL loses its phase (and waits for
    //the signal, or starts again) or is moved off a false lock, its phase is
    //taken again modulo half a cycle: its half cycle (the bits' polarity) is
    //then not known until a subframe all from after the signal's back says
    //(or its L1C pilot's carrier). false: the last subframe's stands until
    //the next one's
    bool ca_half_reset=false;
    //FastChannel only, GPS: the half cycle from this many predicted bits in a
    //row that come out, wiped, as predicted (the bit PLL's sums with its
    //signal): once after each time its phase is taken again. A subframe all
    //from after then checks it (one the other way up starts another carrier
    //arc); a predicted bit the other way up before that takes it back. 0:
    //from the subframes alone
    int ca_half_bits=0;
    //FastChannel only, GPS: the predicted bits' polarity (wipe_pol) voted
    //once the signal's back, not on the noise of the wait for it (Costas
    //until then). false: voted in the wait, a coin toss
    bool ca_vote_after_wait=false;
    //FastChannel only, GPS: a predicted bit of a TLM word's preamble (sent
    //the same way up always: word 10's bits 23 and 24 make its D30 0) that
    //came out the other way up past noise, at a bit SNR of 25 dB-Hz or
    //more, and the next bit checked (the HOW's first) the same, are the
    //carrier half a cycle out: a slip, a new carrier arc with its half not
    //known, and the wipe turned over to it. false: taken for a prediction
    //gone stale and forgotten, the arc going on, and the loop pulled back
    //half a cycle once the bits' SNR started again
    bool ca_half_tlm=false;
    //FastChannel only, pilots (Galileo E1-C, BeiDou B1C, L1C) following the
    //receiver's prediction: a sum under 0.3 of the locked signal's amplitude
    //(10 dB down at once: a blockage) doesn't move the PLL (its Kalman
    //filter only predicts) or the code loop until one's over 0.6 of it, or
    //the frozen sums add up (the signal weaker, not gone). On the noise the
    //PLL's frequency walks off until the loss is called, and past 30 Hz is
    //dropped as not the satellite. Only where the locked signal's sums are
    //strong enough not to do that themselves (from about 29 dB-Hz with 20
    //ms sums, 27 with 40 ms). false: every sum moves them
    bool pll_fade_freeze=false;
    //FastChannel only, pilots (Galileo E1-C, BeiDou B1C, L1C): one whose
    //lock's dropped has no time of its own until it's found again, so the
    //receiver gives it the prediction's (as C/A, whose time goes with its
    //lock), and it waits up to restart_wait_s for that to restart from
    //rather than search at once (on the blockage's noise as often as not: a
    //wrong code costs 2.4 s (E1) or 4.8 s (B1C, L1C) of carrier search before
    //the next try). And B1C's and L1C's secondary code, searched over all 1800 phases
    //(decided from 2.4 s) until a prediction comes, is decided from 0.6 s
    //once it has (as when it's there from the start). false: it keeps its
    //time and is searched for at once, and the 1800's 2.4 s stands
    bool restart_predicted=false;
    //(restart_predicted) s: the prediction comes with the next epoch after
    //the 0.12 s chunk the lock dropped in, so the epochs' interval plus 0.2 s
    double restart_wait_s=0.3;
    //FastChannel only, Galileo: E1-B (data) in the E1 carrier loop with
    //E1-C (the pilot), each symbol the way up it is (a Costas loop's, as
    //I/NAV's symbols aren't predicted), weighted by how often that's right:
    //up to 3 dB more for the loop, while E1-C's C/N0's 30 dB-Hz or more and
    //this sum's not suddenly weaker. Only in the loop's discriminator: the
    //half cycle, the lock test and C/N0 are the pilot's as before. false:
    //the pilot alone
    bool gal_data_pll=false;
    //FastChannel only, GPS's and QZSS's L1C: the pilot's carrier loop also
    //takes its L1C-D symbols (till CNAV-2's decoded ones are used: decided
    //from their own prompts, weighted by the C/N0) and its C/A's prompts
    //(FastChannel::set_joint_ca: the C/A channel's code NCO run here, a
    //quarter cycle round, its bits decided the same way). Both only in the
    //loop's discriminator, up to 0.9 of the pilot's amplitude together: the
    //half cycle, the lock test and C/N0 stay the pilot's. false: the pilot
    //alone (with CNAV-2's decoded symbols as before)
    bool joint_l1c_pll=false;
    //FastChannel only, BeiDou B1C: its data and pilot in one carrier loop
    //the same way (the data till B-CNAV1's decoded symbols are used)
    bool joint_bds_pll=false;
    double hold_timeout_s=20;

    //Galileo. the 4ms prns give a narrow +-125Hz so each prn is split into
    //sub_sample_factor points for a faster frequency tracker
    bool use_pilot=true;
    int sub_sample_factor=1;
    double fast_points_phase_error_gain=0.18/4;
    double fast_points_lpf_3db_freq=125;

    bool verbose=true;

    //the settings from track_sv.m (GPS) and gal_test.m (GAL)
    static ChannelSettings defaults(System system,double Fs);
    //for one of a satellite's signals (the above: its system's default_signal)
    static ChannelSettings defaults(Signal signal,double Fs);
};

//per block logs for plotting
struct ChannelLogs
{
    std::vector<double> time;//s since the start of the processed signal, end of block
    std::vector<double> freq_offset;
    std::vector<double> agc;
    std::vector<double> chip_tracking_error;
    std::vector<double> carrier_phase_error_signal;
    std::vector<double> prn_frequency;
};

//Searches for, tracks and decodes one satellite. Samples are pushed in as they
//come; the channel processes a block whenever it has a whole one.
//Port of track_sv.m (GPS) and the gal_test.m tracking loop (Galileo).
class Channel
{
public:
    //first_sample is the (1 based) wav sample number of the first sample that
    //will be pushed. like the Octave the first block is skipped.
    Channel(const SatId &sat,const ChannelSettings &settings,long long first_sample);

    void push(const cd *samples,size_t n);

    //use this instead of the first 2D search (for comparing with Octave)
    void set_initial_search_result(double frequency_offset_in_hz,int chip_offset_in_samples,double correlation);

    const SatId &sat() const {return id;}
    const SignalDef &signal() const {return sig;}
    const ChannelSettings &settings() const {return cfg;}
    int block_len() const {return spc;}

    //results
    std::vector<Measurement> measurements;//GPS transmission times once the ambiguity is resolved
    std::vector<double> tows;             //TOWs of the GPS subframes found
    std::vector<cd> prn_points;           //output of the carrier tracker, one per prn
    ChannelLogs logs;
    int blocks_processed() const {return m;}
    bool locked() const {return is_locked;}

    //Galileo bits (aligned to CS25 if using the pilot) from all the prn points
    GalileoBits galileo_bits() const;

    std::function<void(const std::string&)> log;

private:
    SatId id;
    const SignalDef &sig;
    ChannelSettings cfg;
    long long first_sample;

    int samples_per_prn;
    int spc;//samples per correlation (block)
    double number_of_samples_per_chip;

    PrnBlockNco prn_nco;
    Search2D search_2d;
    IntegrateAndDump integrate_and_dump;
    Agc agc;
    CarrierTracker carrier_tracker;
    CarrierTracker carrier_tracker_fast_points;
    BitSync bit_sync;
    GpsLnavDecoder nav_decoder;

    //for carrier freq that has no class for it
    double freq_offset=0;
    double carrier_freq_phase_remainder=0;
    double carrier_freq_phase_count=0;

    bool is_locked=false;
    bool ambi_resolved=false;
    double sv_tx_int_tow_counter=0;

    bool have_initial_search=false;
    double initial_freq=0;
    int initial_chip=0;
    double initial_corr=1;

    int m=0;//blocks processed
    long long skip=0;//samples still to skip
    std::vector<cd> buffer;
    std::vector<cd> a_slow_spinning;
    std::vector<cd> correlated;
    std::vector<cd> fast_points;

    void process_block(const std::vector<cd> &a_org);
    void say(const std::string &s);
};

}

#endif
