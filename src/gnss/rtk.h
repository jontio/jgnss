#ifndef GNSS_RTK_H
#define GNSS_RTK_H

//RTK: the rover's position from double differences (DD) of its carrier
//phase and code against a base station's, single frequency (GPS's and
//QZSS's L1 C/A, Galileo's E1, BeiDou's B1C if the base has it), at a few km.
//
//Each satellite's geometry is worked out at each receiver's own time from
//its own pseudorange (the transmission time is the receiver's time less the
//pseudorange over c, whatever its clock), so the rover's free running clock
//and an epoch a millisecond off the base's don't matter: the DD take both
//receivers' clocks out. Systems are differenced apart (a reference
//satellite each: GPS, Galileo, QZSS, BeiDou), so a system's phase offset
//between the two receivers' signals (Galileo's 1X at the base, its pilot
//here) and its code bias cancel too.
//
//The float filter (an EKF): the rover's position, and a single difference
//(rover less base) ambiguity per satellite in cycles; the DD are formed in
//the measurement model, so the reference satellite can change from one
//epoch to the next. Static (the position held) or kinematic (the position
//started again each epoch from the rover's own fix). An ambiguity starts
//again when either receiver's carrier phase isn't continuous (its arc), or
//its DD is far outside what the filter expects.
//
//The DD ambiguities are fixed to integers with LAMBDA when the best is 3
//times (the ratio test) better than the next and the fixed solution's
//phase residuals are all small; when not, without the lowest satellites one
//at a time. Held fixes (after 5 epochs in a row) go back into the float
//filter as constraints.

#include "antex.h"
#include "ephemeris.h"
#include "pvt.h"
#include "types.h"

#include <array>
#include <cmath>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace gnss {

//one satellite's L1-band observables at a receiver
struct RtkObs
{
    SatId sat;
    double C=NAN;          //pseudorange, m
    double L=NAN;          //carrier phase, cycles (RINEX's sign)
    double S=NAN;          //C/N0, dB-Hz
    double D=NAN;          //Doppler, Hz (RINEX's sign: positive coming closer); the rover's, for kinematic
    double freq=1575.42e6; //Hz
    bool half=false;       //its half cycle isn't known (no phase then)
    long long arc=-1;      //the same while its carrier phase is continuous
    //(a rover's) its phase is new: in the float filter, its ambiguity
    //started, but not yet in a set to fix nor counted where the phases'
    //agreement is looked at (an LC29H's until its steps have been checked
    //good_n times: the ambiguity's min_lock_s runs meanwhile, not after)
    bool young=false;
    //(a base's) km its ionosphere and troposphere are as good as at, for the
    //DD's ionosphere left (iono_ppm): a virtual base's (VrsNetwork) say how
    //good the network's corrections are. NAN: the baseline's length
    double atmo_km=NAN;
    //(GPS's and QZSS's) its L1C pilot's code and phase, not its C/A's
    //(RtkL1c): its code DD against an L1C reference (RtkSettings::l1c_apart)
    bool l1c=false;
    //(an L1C's, RtkL1c) its C/A's code less its own at this receiver, the
    //last epoch with both: its ambiguity started from C/A's code, its phase
    //DD being against C/A's (the receivers' L1C less C/A codes differ)
    double ca_dC=NAN;
    //(the producer's, where it knows the signal: rtk_data_channel) its
    //carrier is a data channel's, with no pilot: its half cycle comes from
    //the data bits, so a slip can be half a cycle (BeiDou's B1I's is 0.096
    //m, under the pilots' 0.15 m gate). A phase DD with one in it (rover's
    //or base's) gets phase_gate_ca, and rejoin waits rejoin_ca_s for it, as
    //GPS's and QZSS's always do
    bool data=false;
};
//(a signal by its RINEX code, "1C", "2I", "5Q"...: true where its carrier is
//a data channel's with no pilot (GPS's and QZSS's C/A, BeiDou's B1I, and the
//data halves: L1C-D, L2C-M, L5-I, E1-B, E5a-I, B1C-D, B2a-D), so a slip can
//be half a cycle; false for a pilot, for pilot and data together (X: the
//pilot's tracked) and for a code not known)
bool rtk_data_channel(System system,const std::string &code);
//(RTK) a satellite's second band (an LC29H's L5, E5a, B2a) as a satellite of
//its own in an RtkEpoch: the same orbit, its own ambiguities, double
//differenced against its system's reference on that band
inline SatId rtk_band2(const SatId &s){return SatId{s.system,s.prn+1000};}
inline bool rtk_is_band2(const SatId &s){return s.prn>=1000;}
inline SatId rtk_real(const SatId &s){return rtk_is_band2(s)?SatId{s.system,s.prn-1000}:s;}
//(a satellite's system and band, for which bands a base sends: GPS 0,
//Galileo 1, QZSS 2, BeiDou 3, and 4 more on the second band (rtk_band2); -1
//for any other, SBAS's)
inline int rtk_sig_index(const SatId &s)
{
    const SatId r=rtk_real(s);
    int k=-1;
    if(r.system==System::Galileo)k=1;
    else if(r.system==System::BeiDou)k=3;
    else if(r.qzss())k=2;
    else if((r.prn>=1)&&(r.prn<=63))k=0;
    return (k<0)?-1:(k+(rtk_is_band2(s)?4:0));
}

struct RtkEpoch
{
    int week=0;
    double t=0;            //the receiver's clock: GPS time of week, s
    std::vector<RtkObs> obs;
    //(a base's, BaseFeed::push) the station's generation it came under: an
    //epoch from before the base changed station (or moved) is never solved
    //with the next one's position
    int gen=0;
};

//GPS's and QZSS's L1C pilot in RTK (gnss_receiver's and gnss_postproc's
//--rtk-l1c): a satellite's L1C code and carrier phase in place of its C/A's
//where the rover has its pilot's phase and the base its L1C's (LINZ's 1X:
//GPS III's and QZSS's), each L1C's arc checked against its C/A's at an
//epoch with both (the base's whole cycles from it, aligned as RINEX has it;
//the rover's whole or half, a C/A half a cycle out; not a quarter, a pilot
//on C/A's signal leaking into its channel), else its C/A's as before
//(until 4 December's review only the base's was checked, where it had
//both). Never both: they're one
//carrier, its errors the same. The pilot's phase has no half cycle to wait
//for, and its code's quieter (rover less base, code less carrier, on 4
//recordings against a LINZ station: 0.42 to 0.99 of C/A's rms, J07's least).
//Its signal changing is a new arc, the rover's and the base's, unless each
//receiver's L1C less C/A was whole cycles (within 0.05) at an epoch with both
//and neither's arc new since: then it goes on in the other, its phase moved
//by those whole cycles (an L1C found after the C/A, as it is from a start,
//costs no new ambiguity)
class RtkL1c
{
public:
    //an epoch's rover and base observations (a GPS or QZSS satellite's C/A
    //and its L1C, RtkObs::l1c): one left each satellite, the same signal in
    //both, the arcs numbered again
    void pick(RtkEpoch &rover,RtkEpoch &base);
    //(RtkFilter::carry's rover epoch, between them) each satellite's signal
    //the last pick's, its arc that one's while the one given goes on
    void carry(RtkEpoch &rover) const;
    std::map<SatId,long long> epochs;//(each satellite's epochs picked on L1C)
    //(and of those, in a phase DD and in a code DD: the masks', the gates'
    //and the references' say, rtk_l1c_used)
    std::map<SatId,long long> phase_dd,code_dd;
    long long links=0;               //(arcs gone on from one signal to the other)
private:
    struct Sat
    {
        bool l1c=false;
        long long r_in=-1,b_in=-1;//(the arcs given, the rover's and the base's)
        long long r=-1,b=-1;      //(and given out)
        //(whole cycles taken off its C/A's and its L1C's phase, the rover's
        //and the base's: an arc gone on from one to the other)
        double kc[2]={0,0},kl[2]={0,0};
        //(the last epoch with both signals' phases at both: L1C less C/A,
        //whole cycles, and the arcs then)
        bool both=false;
        double d[2]={0,0};
        long long both_c[2]={-1,-1},both_l[2]={-1,-1};
        //(the L1C arcs checked against C/A's, the rover's and the base's;
        //C/A's code less L1C's, the last epoch with both: RtkObs::ca_dC)
        long long ok[2]={-1,-1};
        double dc[2]={NAN,NAN};
    };
    std::map<SatId,Sat> sats;
    long long next_arc=1;
};

//LAMBDA (de Jonge and Tiberius 1996): the m best integer vectors for float
//ambiguities a (n) with covariance Q (n x n, row major): F (n x m, column j
//the j-th best, row major) and their squared distances s (m, ascending).
//False if Q isn't positive definite
bool lambda(int n,int m,const std::vector<double> &a,const std::vector<double> &Q,std::vector<double> &F,std::vector<double> &s);
//the chance (0 to 1) that the integers rounded after decorrelation are all
//right (bootstrapping's success rate), from Q (n x n, row major)
double lambda_success(int n,const std::vector<double> &Q);

//(RtkSettings::max_km and max_km2, the distance guard: the most either
//limit can be, km. A larger one is taken as this: raising a limit at all
//risks wrong fixes (none measured from 20 km up was safe), and there's no
//"off". The GUI's Settings say the same)
constexpr double rtk_max_km_limit=30;

struct RtkSettings
{
    bool kinematic=false;    //else the antenna doesn't move
    //a second band's (rtk_band2's: an LC29H's L5) phases and codes too,
    //where the rover and the base both have it
    bool band2=true;
    double elevation_mask=15;//degrees
    double cn0_mask=0;       //dB-Hz
    double phase_cn0=35;     //dB-Hz: the rover's carrier phase only from this up (an SDR's weaker ones slip unseen)
    //(code_cn0_mask; 0: none) the rover's code only from this up, its
    //phase as phase_cn0 says: under it no code DD, and above phase_cn0 the
    //phase and its arc go on, a new ambiguity started without that code
    //(190 m). At or under phase_cn0 a satellite under it has neither and is
    //left out, just as by cn0_mask: its ambiguity is kept, as the arcs are
    //the input's and it goes only after 60 s unseen. The RSP1A's code DDs
    //at its old place (6 recordings, 361653 fixed epochs' rows, 4.42 m
    //rms): under 35 dB-Hz, 16% of them, 78.5% of their mean square, and
    //none with a phase in. Taking the whole satellite's lines out under 35
    //instead (the RINEX's, so its arcs ended) held a wrong fix on kin1
    //(0.71 m west). 35 tried on 6 starts of four recordings (rtk1, kin1
    //and kin2 kinematic and static, run6): none wrong, the first fix 17 s
    //sooner on run6 but 33 s later on kin1 static, the float across before
    //it worse at 60 and 120 s on 4 (kin1's and kin2's), better on run6, as
    //it was on rtk1. Not in --rtk-sdr-next until a night's paired runs say
    //otherwise
    double code_cn0_mask=0;
    //a new ambiguity's variance, cycles^2: amb_var0, or (amb_var_code > 0)
    //its code's variance (the code row's and code_tau's states'; not
    //code_bias_sd's shared one nor iono_tau's) times that, where larger.
    //It starts as phase less code: 100 is 1.9 m, surer than that code
    //below about 50 degrees (1.5 m over sin(el): 3 m at 30, 5.8 at 15) and
    //not tied to it, so the same error counted twice
    //(amb_var_code 1 tried on the RSP1A's recordings, 4 starts: the float
    //across nearer on kin2, but run6 +0 kinematic held a wrong full set of
    //13, 0.76 m east, for 640 s; off until it's understood)
    double amb_var0=100,amb_var_code=0;
    //(static) the code's slow multipath isn't the noise of independent
    //epochs: past this many epochs its weight falls as they go on, so it
    //never says more about the position than this many would
    double code_epochs=30;
    //the rover's code error as a state each satellite (code_tau > 0; else
    //code_epochs' rule): a part with a memory of code_tau s (moving,
    //code_tau_moving: the multipath changes as it goes), code_white of its
    //sigma new every epoch, and (code_slow_sd > 0) a slower offset of that
    //many m with a memory of code_slow_tau s. Measured on 2 December's runs
    //(the code DD residuals of fixed epochs): their correlation 0.85 to 0.91
    //at 1 s, 0.6 to 0.7 at 10 s, 0.32 to 0.37 at 30 s, near 0 by 60 to 120
    //s, at every C/N0 (a 30 s memory, a tenth of it new each second); each
    //satellite pair's mean over 10 minutes or more 1.0 to 1.4 m rms, twice
    //what that alone would leave (a slower offset, the multipath changing
    //as the satellite moves). code_epochs' rule takes it as one epoch's
    //worth after 30, however long the antenna's still
    double code_tau=30,code_white=0.3,code_tau_moving=30;
    double code_slow_sd=0,code_slow_tau=1800;
    //and the carrier phase's (phase_tau > 0): a state each satellite with
    //a memory of phase_tau s (moving, phase_tau_moving), phase_white of its
    //sigma (phase_sd's) new every epoch. Measured as the code's: its DD
    //residuals 10 to 16 mm rms, their correlation 0.9 at 1 s, 0.5 to 0.6 at
    //60 s, 0.4 to 0.5 at 120 s, 0.2 to 0.3 at 300 s (multipath). Taken as
    //new each epoch, the float ambiguities' sigmas said 5 to 10 times too
    //little (the best integers 20 to 90 of them away, squared, a DD)
    //(moving, phase_tau_moving 0: as before, new each epoch, the states left
    //out: with them the position, free from one epoch to the next, traded
    //off against them, and held fixes sat 5 to 8 cm out for minutes)
    double phase_tau=120,phase_white=0.3,phase_tau_moving=0;
    //(phase_reopen; off: tried on an LC29H's data, see below; another
    //session measured it 72 s sooner on the RSP1A's L1 recordings,
    //kinematic, 4 December) as the antenna comes to be still, each phase's error
    //state taken up at its whole sigma, and its ambiguity as unsure by that
    //much (the two together as sure as they were): while it wasn't taken to
    //be still its phases counted as new each epoch, and a still antenna's
    //aren't (its first five epochs, before it's known to be still; five
    //more after each noisy step), so the ambiguity came out of them sure to
    //0.03 of a cycle with the multipath of those seconds, 0.05 to 0.1, in
    //it for good: the right integers then 8 times as far from the float,
    //squared, as its covariance allowed (an LC29H's cold starts on a roof,
    //4 December), and every ratio low for it. Not those held. (It made the
    //float as sure as it should be, the best's distance from it 3 times
    //the ambiguities where it was 8, but no first fix sooner, and with
    //post one hard start 70 s later)
    bool phase_reopen=false;
    double phase_sd=0.005;   //m, each receiver's, at the zenith (over sin(el))
    //m, the rover's (the base's: base_code_sd). 1.5: the RSP1A's code DD
    //residuals (2 December, 4 still antenna runs) are 0.9 m a single
    //difference at 46-48 dB-Hz but 1.6 at 42-44, 2.4 at 38-40 and 5 at
    //34-36, where 1 m over sin(el) said too little. With 1.5 every run fixed
    //sooner and more (the first fix 547, 415, 157, 694 s at 1.0; 539, 392,
    //120, 472 at 1.5), none wrong; at 2.0 sooner still, but 32 wrong in height
    double code_sd=1.5;
    double base_code_sd=0.3;
    //the rover's code by its C/N0 (0: by its elevation only, code_sd over
    //sin(el)): code_sd at code_cn0 dB-Hz, ten times it code_cn0_db lower.
    //Its DD residuals on the 4 still antenna runs (2 December): 0.9 m a
    //single difference at 46-48 dB-Hz, 1.6 at 42-44, 2.4 at 38-40, 5 at
    //34-36, 7.8 under 32: ten times in 17 dB
    double code_cn0=0;
    double code_cn0_db=17;
    //the rover's code's sigma goes as 1 over sin(el) to this power (1: as
    //above)
    double code_el_pow=1;
    //(code_robust > 0) each epoch the code double differences are looked at
    //on their own first: a position (and an offset each reference
    //satellite) fitted to them, the far ones weighing less (Huber), and a
    //code further from that fit than code_robust times the others' spread
    //(by its own sigma) and code_robust_m metres has its variance for this
    //epoch raised by its distance squared: it stops pulling. (An LC29H on a
    //roof, 3 December: its codes' errors over a minute are 0.5 m rms but for
    //three or four signals of 46 with 5 to 13 m (E10 +8.9, E21 -8.1, E36's
    //E5a +13.0), other ones from one start to the next. Those put the float
    //1 to 2.5 m out, 2 to 4 of its own sigmas, and the first fix came at
    //87 to 100 s after a cold start, not 31 to 50.)
    double code_robust=0;
    double code_robust_m=2.0;
    //(code_bias_sd > 0) the rover's codes' error that they share: three
    //states, a position's worth (m, ECEF), that every code double difference
    //sees as it sees the position, and no phase does: where the codes put
    //the antenna, less where it is. Its sigma code_bias_sd a direction, its
    //memory code_bias_tau s; code_bias_sd0 (if more) as the filter starts.
    //(An LC29H on a roof, 4 December: its codes together put the antenna
    //1.3 m too high, hour after hour, on L1 and on L5 (a patch antenna's
    //group delay with elevation, the roof under it), wandering 0.4 to 0.8 m
    //across and 0.8 to 1.3 m in height about that with a memory of 30 to
    //100 s; in the minute after a restart 4 to 6 m. Each satellite's own
    //error left after it: 1.4 m on L1, 0.7 m on L5. Without these states
    //the float is where the codes are, 2 to 4 of its own sigmas from the
    //antenna, and the right integers far from it by its own covariance.)
    double code_bias_sd=0,code_bias_tau=100,code_bias_sd0=0;
    double iono_ppm=1.0;     //the DD ionosphere left, sigma per km of baseline (mm), at the zenith
    //(iono_tau > 0) that ionosphere left as a state each satellite with a
    //memory of iono_tau s, iono_white of its sigma new every epoch: it lasts
    //(the far base's ionosphere, a virtual base's interpolation's error, both
    //change over tens of minutes), and taken as new each epoch the filter
    //averaged it away, its float sure of itself and wrong by centimetres, so
    //the first fix waited (half an hour on 29 November's run 3 against a
    //virtual base). 0: new each epoch, as before. It enters the code and the
    //phase with opposite signs
    double iono_tau=0,iono_white=0.3;
    //(long_km > 0: two bands, an LC29H against a base that sends its second
    //band) beyond long_km km from the base the atmosphere left after the
    //models is the filter's to estimate, not taken as known (the
    //ionosphere-weighted model):
    // - the ionosphere: one state each satellite, shared by its two bands:
    //   rover less base, the slant delay at L1's frequency (m), entering each
    //   signal with (1575.42 / its MHz)^2 (L5's, E5a's, B2a's 1.79 times, B1I's
    //   1.02): the phase advanced, the code delayed. Its sigma iono_ppm mm a
    //   km of baseline over sin(el), a Gauss-Markov state with a memory of
    //   long_iono_tau s, long_iono_white of it new each epoch. Per band
    //   (iono_tau's states, keyed by the band's own satellite) the two bands
    //   couldn't tell the ionosphere from their ambiguities: on 7 December's
    //   far bases it fixed less and as wrong.
    //   It takes iono_tau's place while it's on
    // - the troposphere left at the zenith (x[3]): as unsure as
    //   long_tropo_sd at most, a Gauss-Markov state with a memory of
    //   long_tropo_tau s, not tropo_sd's 2 mm wandering 1 cm an hour
    // - fixes by the float's own covariance only: not by the phases'
    //   coherence alone (coherent, coherent_rivals) nor the whole-cycle search
    //   (search), which take whole cycles at the antenna's place for granted
    //   (the far bases' DDs were 0.1 to 0.2 of a cycle out on a quiet night:
    //   9 of the search's 27 first fixes from 40 km up, and 5 of the
    //   coherence's 77, were wrong); every set a small one's (few_set: held
    //   after hold_after_small in a row, confirmed first_confirm_small epochs,
    //   its coherence over every phase); the weights' sets post_n_short.
    //   Where the weights' test (post_coh) and the residuals' look at the
    //   phases, it's after the candidate's own atmosphere: the troposphere
    //   and each satellite's ionosphere as its integers put them (at over 20 km
    //   the phases' coherence at the antenna's place was 0.5 to 0.7 with the
    //   atmosphere left in, 0.86 to 0.97 after it)
    //On from long_km (the rover's and the base's second band's phases in this
    //epoch), off again 1 km inside it. 0: never (as before 8 December)
    double long_km=0;
    double long_iono_tau=1800,long_iono_white=0.1;
    double long_tropo_sd=0.02,long_tropo_tau=3600;
    //(long_km, the far model on: a candidate the rules take, each of its
    //DDs' ionosphere as its integers put it (the filter's states conditioned
    //on them, rover less base, at L1's frequency) against the model's own
    //prior for it, the two satellites' iono_ppm by the baseline over sin(el),
    //the variance the filter uses. A DD past long_iono_k of that sigma: the
    //worst one's satellite pair (both bands) is left out and the rest tried
    //again, as drop_offender's. What it's for: one band's integers off with
    //the other's in the ratio of the frequencies squared, (3,4) on L1/L5 (the
    //wide lane one off), puts the place 6 mm away and that DD's ionosphere
    //0.565 m away, which no place's check sees (8 December, two
    //GeoNet stations about 20 km apart with wl_mw's early, looser wide lanes: 3 of 24
    //windows, z 6.0 to 6.8; every right candidate there, and the far model
    //alone's on 72 windows, at most 2.5). 5: under the model a DD past it is
    //a 6e-7 chance, so tens of DDs an epoch for hours lose nothing to it,
    //and the real ionosphere may be twice what the measured nights' worst
    //was before a right one's turned away; 0.565 m is past it wherever the
    //DD's sigma is under about 10 cm (to some 30 km at middle elevations).
    //0: no check (as before 8 December)
    double long_iono_k=5;
    double ratio=3;         //the ratio test
    int min_fix=5;           //DD ambiguities at least, to fix
    double max_age=30;       //s: the base's epoch can be this much older
    double gate=5;           //sigmas: a DD further out than this is left out
    double phase_gate=0.15;  //m: and a phase DD only past this (a slip is a cycle, 0.19 m)
    //m: and with a GPS or QZSS satellite in it (C/A's carrier from its data
    //bits: a slip can be half a cycle, 0.095 m, which went under 0.15 and
    //could be fixed and held, a few cm out; Galileo's and BeiDou's are from
    //their pilots, whole cycles), or any data channel's (RtkObs::data, by
    //the signal, not the system: since 7 December the LC29H's BeiDou B1I,
    //whose half-cycle slip is 0.096 m, and its base's)
    double phase_gate_ca=0.07;
    //cycles: a fix's phase DD residuals this at most, whatever their sigmas
    double fix_res_max=0.45;
    //s: an ambiguity is fixed once both its satellites' have been continuous
    //this long. 15: after a slip or a gap fixed again sooner (one 2 hour
    //run 94.3% fixed against 91.7% at 30), the others the same, none wrong
    double min_lock_s=15;
    //s: and while fixes are held (min_fix held DDs in: the position pinned
    //to mm by them), a satellite coming back (after trees, say) this long:
    //its integer's then all but given by where the antenna is. 0: min_lock_s
    double min_lock_held_s=5;
    //(ref_age) each system's phase reference among the satellites whose
    //ambiguity is old enough to fix (min_lock_s, holding min_lock_held_s),
    //those held first, and last epoch's kept while it's one of those,
    //ref_keep_el deg up or more and no more than ref_keep_dl lower than the
    //highest of them; else (off) the highest with phase, chosen each epoch
    //whatever its ambiguity's age. rtk1 (the SDR, 4 December): GPS's
    //reference back after 3 s out was the reference again with a new
    //ambiguity, none of the 7 GPS DD tried for 5 s (9 to 11 fixed against
    //15 to 18); half the sky out 5 s, two references back new, 4 DD left
    //and Float 5 s. Off by default; for the SDR 1
    bool ref_age=false;
    double ref_keep_el=30,ref_keep_dl=15;
    //(rejoin_n > 0) while rejoin_n or more held DDs have their phases in,
    //against rejoin_groups references or more, a satellite back (or new)
    //whose ambiguity isn't min_lock_held_s old yet (but rejoin_min_s is)
    //joins the set to fix sooner, against a reference held and old enough:
    //its DD's phase where the held fixes pin the position (not its
    //ambiguity's float: see rtk.cpp), within rejoin_frac of a whole cycle
    //(its sigma, the phases' and the position's, rejoin_sd or less) the
    //same integer rejoin_epochs epochs running, and that integer the set's;
    //held only once rejoin_hold_n fixes have had it. GPS's and QZSS's
    //(C/A's) only rejoin_ca_s old: their half cycle from the data bits is
    //stale after a coasted loss, wrong half the time until the subframes
    //turn it 6 to 12 s on (a new arc), and a stale one 0.35 out or more
    //(multipath, low) would pass rejoin_frac. Nothing says when it's
    //settled, so 12 (min_lock_held_s or more): pilots only (Galileo's,
    //BeiDou's, and GPS's and QZSS's L1C pilot's, --rtk-l1c). Never at a place carried on by the Doppler, or across a
    //gap (those joined and held kept). rejoin_bad or more off a whole
    //cycle (and 3 sigma) as many epochs running, rejoin_bad_el deg up or
    //more (a pilot's: a C/A's may be its half cycle) is against what's
    //held: said, a check_float_n epoch against, and rejoin_alarm of them in
    //rejoin_alarm_s s (0: none) drop it, as check_hold drops (rtk1, held
    //right: E27 at 16 deg 0.33 to 0.49 off, E32 at 22 deg 0.40). A wrong
    //hold's are mostly less off than that (its float's place part way
    //back): a pilot that high not joined in rejoin_epochs+1 epochs is only
    //counted (rejoin_slow). rtk1 (the SDR, 4 December): those back joined
    //the fixed set 5 s after on 26 of 27 arcs. Off (0) by default; for the
    //SDR 8 (rejoin_min_s 2 live, until recordings of real fades say less)
    int rejoin_n=0;
    double rejoin_frac=0.15,rejoin_sd=0.2,rejoin_bad=0.25,rejoin_bad_el=25;
    int rejoin_epochs=2,rejoin_groups=2,rejoin_hold_n=3;
    double rejoin_ca_s=12,rejoin_min_s=0;
    int rejoin_alarm=2;
    double rejoin_alarm_s=60;
    bool hold=true;          //fixes held (after hold_after in a row) as constraints
    //(float_only) the float solution only: the integer search and fixing
    //aren't tried at all, nothing is fixed nor held, and every epoch is
    //Float. The position, sigma and all, is the float filter's own, each
    //epoch, exactly as with every fix turned down; the TDCP and the
    //kinematic position are unchanged (gnss_receiver's --rtk-float-only,
    //the GUI's Corrections tab). For a base too far to fix against, or a
    //check of the float
    bool float_only=false;
    //(the distance guard) fixes only while the base is near enough: max_km
    //km on one band (the SDR's L1; an LC29H against a base without a second
    //band), max_km2 on two (rtk_band2's: an LC29H against a base that sends
    //both, the second band's phases at both receivers). Each epoch the base's
    //distance from the filter's own position (the rover's fix before it has
    //one); beyond the limit the epoch is as float_only's: no integers tried,
    //nothing fixed nor held, every epoch Float, and a fix held as the limit is
    //crossed (a rover driving away) is dropped, the filter carrying on from
    //its shadow's float, which never held (check_hold; without one, started
    //again). Fixing again only once it's max_km_back km inside the limit, so a
    //rover along the edge doesn't flip. Measured on 7 December
    //(about 4000 replays) against
    //GeoNet bases tens of km away: the SDR's one band fixed wrong
    //by up to 3.4 m (19 of its 50 first fixes in 600 s starts, 14 to 54% of
    //its fixed epochs), the LC29H's two bands 1 to 8 wrong first fixes a set
    //(up to 3.2 m, one 1.8 m out held); against one a few km away, none
    //wrong. Any limit from 5 to 20 km blocks every wrong fix measured and
    //turns down none a few km away; 10 and 15 are put inside that band by GeoNet's
    //station pairs (geodetic receivers on one band, this engine: none wrong
    //up to about 20 km, day and night, the first wrong over 25 km at night) and the
    //double differences' atmosphere (at 10 km about 0.01 cycle more than the
    //floor, at 20 km about 0.03), not fitted to the user's receiver,
    //antenna or site. Both are held to rtk_max_km_limit at most: there's no
    //"off"
    double max_km=10,max_km2=15;
    double max_km_back=1;
    //partial fixes leave out those not held before those held (else the
    //lowest first, held or not: a held set could go with the new satellites
    //not yet sure, and the epoch be float). On the 4 still antenna runs one
    //92.5% fixed against 91.0% (moving from the start 91.1 against 89.7),
    //the others the same, none wrong
    bool held_first=true;
    int hold_after=5;
    //(hold_after_n > 0: hold_after only for a fixed set of that many
    //ambiguities or more; a set under it holds after hold_after_small
    //(0: hold_after) fixes in a row, as hold_after does for all. A small
    //set is less sure: on the RSP1A's one-band base (10 to 14 DDs) 5
    //fixed 193 seconds where 1 fixed 384, and 92 of the 193 were 4 to 8 cm
    //out where 283 of the 384 were; the half-sky roofs' 8 to 10 DD sets
    //held a place 2.2 m up at 1. 0: hold_after for every set)
    int hold_after_n=0;
    int hold_after_small=0;
    //(base_band_gate: a one-band base's sets are kept slow and safe, as if
    //hold_after_n had no size to go by: hold_after_small and no coh_trim,
    //whatever their size (an L1-only base on four systems can give 18+ DDs;
    //detected from the base's own observations, a second band's). Off: the
    //size condition alone)
    bool base_band_gate=false;
    //kinematic: single frequency with an SDR's code, a wrong set of integers
    //can pass the ratio test at 3 to 6 (the float carried on by the TDCP,
    //below; without it, at 3 to 7 and none at all at 10), which holding then
    //locks in (a ratio 3.0 first fix, 0.8 m out, held for 400 s). So the
    //first fixes need kinematic_first_ratio; once held (min_fix DD of them,
    //each still continuous), kinematic_ratio: the held integers make the
    //rest sure. On the 2 December runs of a still antenna worked as
    //kinematic: 0 wrong at 10, the fixed share 31%, 6%, 32% unheld at 10,
    //and 90% or so held
    double kinematic_ratio=5;
    double kinematic_first_ratio=8;
    bool kinematic_hold=true;
    //kinematic: the rover's move from one epoch to the next from its own
    //carrier phase, time differenced (TDCP: mm, whatever the dynamics), its
    //sigma at least tdcp_sd a direction; the position carried on by it, with
    //what the filter knows of it and the ambiguities, rather than started
    //again from the rover's fix each epoch (its code: metres). Without it
    //(too few satellites continuous, a step that doesn't hang together),
    //started again as before
    bool kinematic_tdcp=true;
    double tdcp_sd=0.01;
    //s: the TDCP across a gap in the base's epochs this long at most (the
    //phone's data gone a while; the rover's own phases go on): its arcs
    //continuous, at least tdcp_gap_min satellites in it past 10 s, its sigma
    //tdcp_gap_drift m/s more a direction (the ionosphere's and the
    //satellites' changes over the gap). The held fixes then go on, fixed as
    //the corrections come back. Until 3 December 10 s: a longer gap started
    //the position again, and moving, what was fixed with it
    double tdcp_max_gap=60;
    int tdcp_gap_min=7;
    double tdcp_gap_drift=0.002;
    //the troposphere left at the rover's zenith (the model's at each
    //station's height off): its sigma at first, and how fast it wanders,
    //m^2/s (1 cm an hour)
    double tropo_sd=0.1;
    double tropo_q=0.01*0.01/3600;
    //kinematic, the antenna still (each TDCP step under still_move and three
    //sigma, still_epochs in a row): its position held where it is, wandering
    //still_q m^2/s (static's: on the still antenna's runs worked as
    //kinematic, the same fixes as static, 95.6%, 90.6%, 91.4%; at 1e-6, 94%,
    //90%, 85%), and its fixes as static's (first_ratio, then each with the
    //others: cluster_h, cluster_v), until it moves. A pole swaying a cm or
    //two is noise to it; creeping along under still_move a second isn't seen
    int still_epochs=5;
    double still_move=0.03;
    double still_q=1e-8;
    //(still_q_held > still_q) while fixes are held and it's still: this
    //instead. With its integers held the position each second is its
    //phases' to a cm whatever the filter remembers, and a creep too slow
    //for the moves' checks (under 4 cm in 10 s: 10 cm over a minute on the
    //ladder's recording, the antenna slid by hand) left the fix 8.6 cm
    //behind where 4e-6 (2 mm in a second) follows it
    double still_q_held=0;
    //(creep_h > 0; tried, off) or, the filter left as stiff as it is: each
    //second the held integers' phases alone say where the antenna is, and
    //when that's creep_h across or creep_v in height from the filter's
    //place creep_n epochs running, the same way each time, the filter's
    //place is moved there. On the roof it followed the creeps and a still
    //antenna stayed between the two (0.7, 0.5 and 1.5 cm sd, 7 steps in 40
    //minutes that weren't moves); on the ladder's recording a creep of 60 cm
    //over ten minutes lost the fix half way, which still_q_held keeps
    double creep_h=0,creep_v=0.03;
    int creep_n=5;
    //(still_sum_move > 0) and a slow move: while still, each satellite's
    //rover less base carrier phase now against still_sum_epochs s ago (the
    //same arcs at both), solved for the antenna's move since and the
    //receivers' clocks' change: still_sum_move m of it or more (the fit within
    //1.5 cm rms) and it has moved: that taken, and not still. 0: not looked
    //for (a pole swaying). The rover less the base's, not the rover's own
    //time difference: that one drifts mm a second (the satellites' clocks
    //and orbits), 2.5 cm in 10 s on a still antenna every 15 s or so. 3
    //December, an LC29H's antenna moved 7 cm by hand: one step of 3.7 cm
    //was taken, the rest (under 3 cm a second) weren't, and the held fix,
    //3 cm from where the antenna now was, went. (still_sum_move is across;
    //up or down, two and a half times it: the height of that fit is 1 cm
    //of noise on a still antenna there, 3.5 cm one time in twenty.) And
    //where a step ends its being still, the move since still_sum_epochs s
    //before is what's taken, not the one step: what came before it, under
    //still_move, with it; and if that's no move (under the two limits) the
    //step was noise: put back, still as it was (the rover's own steps are
    //over 3 cm a few times in 10 minutes there, each one five epochs not
    //still and the search's epochs gone)
    double still_sum_move=0;
    int still_sum_epochs=10;
    //(still, then a gap of up to still_gap s with no step to be had: still,
    //where it was with still_gap_sd m of give; no fix in still_gap_try s
    //once its carrier phases could be fixed (min_lock_s), it had moved:
    //started again)
    double still_gap=120;
    double still_gap_sd=0.02;
    double still_gap_try=30;
    //(gap_carry > 0) moving, more than 2 s and up to gap_carry s since the
    //last epoch, and no step from the carrier phase (a total loss: every arc
    //new): carried on by the Doppler, the average of the speed then (last
    //epoch's Doppler, else the carrier phase's last) and now, if the two are
    //within a walk's change of each other (1.5 m/s a second, and 0.5), with
    //the speeds' noise and gap_carry_acc*dt^2/4 m a direction of give
    //(gap_carry_acc m/s^2 the most the speed could have changed by in it: the
    //trapezium's worst; the two speeds' difference over dt if more; 5 cm at
    //least); no integers tried at that epoch (nor wide lanes) unless held.
    //Live, which makes empty epochs in a loss's first 2 s, only with
    //keep_prev_phase (else they start it again). Else (off) past 2 s at the last speed with 4 m/s^2's give
    //(18 m at 3 s), and from 3 s started again from the rover's own fix at
    //30 m. rtk1 worked as never still (4 December): every satellite out 2 s,
    //1.08 m out after and 118 s to fix again; 3 s, 0.73 m and 131 s. With it
    //at 1 m/s^2 (a walk's), 1.01 m and 118 s, 0.72 m and 131 s: its give no
    //better than the code's; at 0.1 (a still antenna's), 0.17 m and 19 s,
    //0.28 m and 19 s. Off by default; for the SDR 6 (a 5 s loss)
    double gap_carry=0;
    double gap_carry_acc=1;
    //(keep_prev_phase) an epoch with fewer than six rover carrier phases to
    //keep (live makes them for 2 s after its last fix: a total loss, few
    //or no observations): the last ones kept for the next epoch's step, if
    //more, moved by what this epoch's update moved the position (its step
    //from the time update they replace), that time update's covariance
    //added to the step from them, and the Doppler's step from this epoch;
    //not after a restart from the rover's own fix. One with too little for
    //an update at all, moving or still: its step undone, as a replay, which
    //has no epoch there, would have it (then gap_carry's across them, or
    //still the still gap's bridge). A Doppler step over more than a second
    //(a gap, or live's epoch undone) with gap_carry_acc's give (see
    //gap_carry), not 5 cm: the speeds either end are a stride's. Else (off) none kept, and the next epoch, moving,
    //started again from the rover's own fix at 30 m (still: the still
    //gap's bridge). rtk1 never still, every satellite out 1 s with live's
    //epoch in it (gnss_postproc --rtk-live 2.5): 0.94 m out after and 119 s
    //to fix again; with it as the replay without that epoch: 0.71 m and 25 s
    //(gap_carry_acc 1, then float again 88 s), 0.18 m and 19 s (0.25); 4 cm
    //and 19 s with the Doppler step's 5 cm, a still antenna's. Still, every
    //satellite out 3 s: as the replay, the still gap's bridge. Off by
    //default; for the SDR 1
    bool keep_prev_phase=false;
    double near_float=25;    //the best's distance from the float (s[0]) at most this per DD ambiguity
    //cycles^2/s each ambiguity wanders: the carrier phase's slow multipath
    //(2 cm at the user's antenna, 0.1 cycle) isn't independent epochs' noise,
    //and without this the float ambiguities claimed 0.003 cycles
    double amb_q=1e-6;
    //(static) the first fixes need a ratio of first_ratio; once cluster_n are
    //together, a fix is only taken within cluster_h horizontally and
    //cluster_v vertically of their median (cluster_reset in a row that
    //agree with each other and not with it start it again): an early wrong
    //fix (ratio 3.0 to 3.6 on 10 DD, live, where good ones were 21) doesn't
    //stand, nor does it hold the right one out. 8: on 2 December's 2 hour
    //live run a wrong set (0.5 m east, 0.8 m down, 16 DD) passed at 5.02,
    //was held 5 s later, and its integers in the filter kept it float (1.4%
    //fixed) for 2 hours; unheld it reached 6.88. Right first fixes on the
    //other runs came at 5.0 to 5.5. At 8: none wrong, 77.5% fixed, the
    //others' first fixes 16 to 218 s later. 5 again since the code's and
    //phase's errors are modelled as they are (code_tau, phase_tau: the
    //float's covariance honest), with first_confirm: none wrong on the five
    //runs, the first fixes sooner (136 -> 68 s, 1096 -> 364 s static)
    double first_ratio=5;
    //(first_share_min > 0) until fixes are held, no fix from a set of under
    //this share of the epoch's phase double differences (M: every phase's
    //but its reference's, the young left out, as coh_at counts them), at any
    //ratio: what's left when the low ones have gone. 31 replays of the
    //RSP1A's five recordings (29 November to 1 December): of the passes
    //before a first fix, under half 17 of 29 wrong (4 starts), half or more
    //0 of 132 (12 starts).
    //0: none (0.5 the SDR's, to be tried)
    double first_share_min=0;
    //(first_share_more_n > 0, with first_share_min) and while M is under
    //this, a set of half of M or less as well: what the share floor's
    //"under half" lets through at M 10 or 11 (5 of 10), where
    //coherent_veto_small doesn't look (it needs 12 to tell by). The overnight
    //wide set (78 kinematic starts, 5 December), the passes before a first
    //fix: sets of exactly half with M under 12, 31 of 32 wrong (4 of 4
    //starts with phase_reopen; 1 of 2 without); exactly half with M 12 or
    //more, 1 of 126 wrong. 0: off
    int first_share_more_n=0;
    //(first_min_na > 0: until fixes are held, a first fix is taken only from
    //a set of this many DDs at least, whatever the share floor says. A held
    //fix's set may be smaller (the hold's own minimum is min_fix). Night 5-6
    //December: the SDR's one true wrong-integer first fix (run6 +4200) was
    //6-7 DDs at ratio 5.1-5.4, five of them a cycle out; an 8-DD floor
    //refuses it. 0: off)
    int first_min_na=0;
    //(share_hi > 0) static, or kinematic while it's still, until fixes are
    //first held and from share_after s after the float (re)started (or it
    //was last moving, or a gap ended; after a wrong hold's dropped, not until
    //the float starts again): a first fix from a set of share_hi of M or
    //more, share_n DDs at least, at a ratio of share_ratio (ratio's at
    //least), not first_ratio. A loosening, untried live: on those
    //starts, sets of 3/4 at a ratio of 3 five epochs running fixed none
    //wrong (static 11 of 13, kinematic 10 of 13), but a set of 8 of 11 to
    //12 sat wrong at 3.2 to 4.4 on one, just under it. Not the shadow's
    double share_hi=0;
    double share_ratio=3;
    int share_n=8;
    double share_after=60;
    //(two bands) the wide lanes first: each satellite's L1 less its second
    //band's DD integer (a 75 cm wavelength, L1 and L5), by LAMBDA with a
    //ratio of wl_ratio, the lowest left out until they pass; the float then
    //taken with them as known for the L1 and L5 integers' search, which,
    //the position now a few cm where it was tens, they pass at once
    bool wide_lane=false;
    double wl_ratio=3;
    //(wl_float_success > 0: wide_lane's sets only while the far model is on
    //(long_km), and only those whose bootstrapped success rate by the float's
    //own covariance (lambda_success) is that much at least, besides the
    //ratio: the cascade with its wide lanes from the ionosphere-weighted
    //float, not the MW (wl_mw). 0: wide_lane as before, the ratio alone)
    double wl_float_success=0;
    //(wl_mw, with long_km: the long-baseline cascade, its wide lanes from the
    //Melbourne-Wubbena combination, off by default) each satellite with both
    //bands' code and phase at both receivers (L1 and L5, E1 and E5a, B1I and
    //B2a where the base has them: GeoNet's RINEX has no B2a), its rover less
    //base MW in wide-lane cycles (0.751 m on L1/L5), kept over the arc (both
    //receivers' both bands continuous). It is free of the geometry, the
    //clocks, the troposphere and the ionosphere, so it's the same at any
    //distance; what's left is the codes' noise and multipath, which the
    //LC29H's are, metres and correlated for minutes. Each system's double
    //differences against the highest of the satellites whose arcs are four
    //fifths of the longest's, at the epochs both have: their mean over
    //completed batches of wl_batch s (a batch counts if its epochs cover half
    //of it), and its variance from the data, not a constant: those batches'
    //scatter, drawn towards the run's pooled scatter of every DD by
    //wl_prior_dof batches' worth (never below its own) and widened by the
    //batches' own lag-one correlation, pooled ((1 + rho) / (1 - rho)); and
    //never less than the run's pooled scatter of blocks of 2, 4, 8 ... batches
    //allows at each scale up to half the arc (a k-batch block's variance
    //times k over nb: once the errors stop averaging down, what's left). A DD
    //with wl_min_batches batches or more is fixed to its nearest integer when
    //the set fixed together at that epoch has a chance wl_success of being
    //right (the product of each one's rounding chance, 2 Phi(0.5 / sigma) - 1:
    //a lower bound on the joint chance by Sidak's inequality, and on
    //bootstrapping's), and its mean within 3 sigma and wl_frac_max of that
    //integer. A fixed one whose mean moves wl_drop_z sigmas (and a quarter of
    //a cycle) from it is unfixed. Geostationary satellites are left out
    //(rtk_geo): their multipath doesn't average out. While the far model is
    //on (long_km), the integer search's float is the filter's with those wide
    //lanes as known (each DD's L1 less its second band's integer, to 0.02 of
    //a cycle: the narrow lane then the search's to find, the ionosphere
    //weighted by the far model's states); never nearer the base than
    //long_km, so near a base nothing changes.
    //(Measured 8 December, the truth each epoch's fixed L1 and L5 integers
    //a few km from the base: the LC29H's MW on the roof is off by its codes' errors,
    //rms 1.0 cycle over arcs of 20 minutes or more, 0.74 for satellites above
    //50 degrees, 1.0 to 3 cycles for tens of minutes on some; no wide lane was
    //ever fixed on its 780 starts, near a base or far. On
    //GeoNet's geodetic pairs (60 hours of 1 h windows, 5 pairs) wide lanes
    //fixed from 10 to 15 minutes, 551 right and 1 wrong (with 4 batches and
    //no fraction cap: 501 and 12; QZS-3, a GEO, 1.1 cycles off for hours))
    //(wl_frac_max: PPP's usual quarter of a cycle)
    bool wl_mw=false;
    double wl_batch=60;
    int wl_min_batches=10;
    double wl_success=0.999;
    double wl_prior_dof=2;
    double wl_drop_z=4;
    double wl_frac_max=0.25;
    //(coherent > 0) a fix at the ratio test's least ratio (ratio), not
    //first_ratio, where the phases say they're clean: with the candidate's
    //integers the position's worked out, and every double differenced phase
    //there (those in the set or not, both bands) is looked at for how near a
    //whole cycle it is: the mean of cos(2 pi fraction) over them, coherent
    //at least, over coherent_n of them or more. On a roof (38 to 43 dB-Hz)
    //that's 0.9 and over at the antenna's place; on a ladder by a garage
    //(29 to 36 dB-Hz, half the phases a few tenths of a cycle out) 0.6 to
    //0.75 there and anywhere, so first_ratio stays what's needed. (3
    //December, an LC29H: on the roof's first 5 minutes, 4644 candidates of
    //12 ambiguities or more at a ratio of 3 with 0.8, the first 3 s after
    //the first try, every one at the antenna's place; the ratio alone, 59
    //elsewhere, up to 0.8 m. On the ladder's three recordings none passed
    //with 0.8; the ratio alone, 82, 22 and 159, all but four elsewhere.)
    //coherent_n: that many ambiguities in the set too (or, where there are
    //fewer double differences to be had, 55% of them, 12 at least)
    double coherent=0;
    int coherent_n=12;
    //(coherent_reduce: with between coherent_n and coherent_n /
    //coherent_reduce phases to be had, that share of them in the set is
    //enough, coherent_reduce_n at least. 0: coherent_n always)
    double coherent_reduce=0.55;
    int coherent_reduce_n=12;
    //(coherent_evidence > 0) and at less than the ratio test's ratio, the
    //more ambiguities the less: 1 + coherent_evidence / the set's size (not
    //under coherent_ratio_min). The ratio is the second best candidate's
    //distance from the float over the best's, and a few phases a few cm out
    //(a low satellite's multipath) put every candidate far from the float
    //by the float's own sigmas, the right one too: with 26 ambiguities the
    //right one 400 from it and the next 985 is a ratio of 2.4, though 585
    //apart. What the test should ask is how far apart they are for how many
    //there are: (second - best) / (best / n) = n (ratio - 1), which is 36 at
    //a ratio of 3 with 18 ambiguities, the same evidence a ratio of 2.2 is
    //with 30. (3 December, the roof, cold starts: the right candidate was
    //the best, its phases coherent, from 45 s after the restart, and the
    //ratio 1.9 to 2.9 until 87 s.)
    double coherent_evidence=0;
    double coherent_ratio_min=1.5;
    //(coherent_veto > 0) no fix by the ratio alone where the phases at its
    //place are less coherent than this (12 double differences at least to
    //tell by). The roof's candidates at a ratio of 10 or more: under 0.5,
    //44 elsewhere and 1 at the antenna's place (sets of 5 to 9 ambiguities,
    //what's left when the low satellites have gone: a live cold start, 3
    //December, fixed 10 s in the wrong place on 5 of them at a ratio of
    //165); from 0.6 up, 28876 and every one right.
    //(and a set of under half the phases there are needs coherent itself:
    //with the east half of the roof's sky left out of a recording, 5
    //ambiguities of 28 phases at a ratio of 13.6 put the first fix 7 cm
    //across and 19 cm high)
    double coherent_veto=0;
    //(with 5 to 11 double differences to tell by, a one-band base's, the
    //least is coherent_veto_few if that's more: an LC29H against an RSP1A
    //base, 4 December, fixed 1.7 m out for 95 s on 7 ambiguities at a ratio
    //of 13 to 18, their coherence there 0.47 to 0.57; at the antenna's place
    //it's 0.71 to 0.95. The module's own RTK with that base was metres out
    //on 2 of its 6 fixes)
    double coherent_veto_few=0;
    //(coherent_veto_small > 0) only that last rule, at this coherence: a set
    //of under half the phases there are (12 at least to tell by) fixes by
    //the ratio alone only where they're this coherent (0: coherent_veto's
    //rule, at coherent). An RSP1A, live, 4 December: the whole set's best
    //candidate was at the antenna's place 20 s in, 0.86 coherent, at a
    //ratio of 1.6; the sets left as the lowest satellites went, 5 to 7 of
    //15, fixed 2.5 m south at ratios of 6 to 14, 0.03 to 0.50 coherent
    //there, and it was held. On the RSP1A's older recordings the phases at
    //the antenna's place are often under 0.5 coherent (median 0.33 to 0.47
    //on two of them), so the general veto turned right fixes down: nine in
    //ten of those were sets of half the phases or more. With 0.5 on the five
    //RSP1A recordings (30 starts of 15 minutes, kinematic and static): fixed
    //seconds off the antenna's place 1246 -> 25, the first fix wrong on 4 ->
    //2 (1 and 7 s of them), every right fix kept; the live run 74 -> 0 and
    //its first fix right at 109 s. On for the SDR; an LC29H has the veto
    //above (0 there: its rule at coherent, 0.7)
    double coherent_veto_small=0.5;
    //(ratio_success_min > 0) a fix the ratio test alone takes (not the
    //phases' coherence, not the candidates' weights) from a set of fewer
    //than coherent_n ambiguities is refused unless its float's own
    //covariance gives the integers that chance of being right
    //(lambda_success: bootstrapping's, after decorrelation). Below
    //coherent_n the phases cannot verify the place: the sky simulation
    //(afbox.py, Night 5-6 December) of the search's own box put a wrong
    //place 10 cm or more away ahead of the antenna's in 97 to 100% of 100
    //skies at 5 phases and 8 to 55% at 9, falling to 0 to 4% at 15 and 0 to
    //1% at 18 (the night's coherent_n); so the ratio is all the evidence
    //there, and the fixed-failure-rate test's tolerance of 0.001 is the
    //usual bar. On the half-sky roof the 10.8 cm wrong fix from 5 of 12
    //phases was 0.94, and the ladder's right 9-DD fix 1.00. 0: off
    double ratio_success_min=0;
    //(coherent_near > near_float) the coherent fixes' candidates may be
    //this far from the float a DD, not near_float: the LC29H's codes
    //together sit 1 to 2.5 m from the antenna for minutes at a time (after
    //a restart; the first four minutes of a recording, 4 December, begun as
    //its corrections changed from one base to another), the float with
    //them 3 of its own sigmas out, and the right candidate 30 a DD from it
    double coherent_near=0;
    //(coherent_rivals > 1) where the ratio's short of that: the best
    //coherent_rivals candidates are looked at for whether the others are
    //rivals at all. A candidate whose place is within rival_m of the best's
    //is the same answer (a cycle more or less on a satellite that says
    //little about the place); one further is a rival, and the best passes
    //if its coherence is coherent_margin over every rival's and the nearest
    //rival is coherent_ratio_min times as far from the float. (After a cold
    //start the LC29H's codes together sit 1 to 2.5 m from the antenna for
    //half a minute and more, its own float solution with them, and so
    //ours; it fixes regardless 33 to 45 s after the restart. The float
    //that far out, every candidate is far from it and the ratio stays
    //under 3 for a minute though the best is right and its phases agree.)
    int coherent_rivals=0;
    double coherent_margin=0.2;
    double rival_m=0.03;
    //(a candidate further than rival_m that differs from the best on
    //rival_variant satellites or fewer (either band's ambiguity, or both)
    //isn't another place either: it's
    //the best's with a cycle more or less on a satellite or two that the
    //rest don't pin (a single band's, a low one's), mostly a few cm of
    //height. Those ambiguities are what's unsure: they're left out and the
    //rest tried again the same epoch, every candidate then agreeing on what
    //is fixed)
    int rival_variant=2;
    //(rival_epochs > 0) and where one epoch doesn't tell them apart, the
    //last rival_epochs epochs (rival_span s at most, the antenna still) do:
    //each one's double differenced phases kept, and how coherent they are
    //at the best's place and at each rival's, all those epochs together.
    //The best passes if that's coherent and rival_margin over every
    //rival's. (After a cold start the rivals' places are 0.05 to 0.15 less
    //coherent than the antenna's, an epoch's noise as much: the margin of
    //0.2 waited for more satellites.)
    int rival_epochs=0;
    double rival_span=30,rival_margin=0.1;
    //(coherent_res > 0) the coherence is also worked out free of each
    //reference satellite's own phase error: a group's phases (the
    //reference's among them, at none) as arrows round a circle, and how long
    //their sum is for how many there are. That one less coherent_res counts
    //where it's more than the plain mean. (A reference a fifth of a cycle
    //out, as G26 was on the roof for hours, 4 December, puts every double
    //difference against it a fifth out: on one cold start the plain mean
    //at the antenna's place was 0.48 to 0.79 for a minute and this 0.84 to
    //0.92. Roof, 7400 s of candidates of 18 ambiguities or more: with 0.8
    //of it and a ratio of 1.5, a pass in 95% of the seconds, none
    //elsewhere; the ladder's three recordings, 3 s, one of them elsewhere.)
    double coherent_res=0;
    //(ref_bias > 0, with coherent; tried, off) a reference satellite found
    //out by its group: where the best candidate's phases are looked at, a
    //group whose double differences agree with each other on being ref_bias
    //of a cycle or more from whole says its reference is that much out;
    //ref_bias_n epochs of that in 2 ref_bias_n s, and another satellite is
    //the group's reference for ref_bias_s. On the roof's recordings (4
    //December) it found one after another (G16, E06, E04, C26, 0.13 to 0.19
    //of a cycle) in a start's first minute, where the height and the
    //troposphere not yet settled look the same (every other satellite is
    //lower than the reference), and no start was sooner for it: at the
    //fixed solution the phases' offsets from their groups are 0.02 to 0.06
    //with no satellite standing out
    double ref_bias=0;
    int ref_bias_n=5;
    double ref_bias_s=600;
    //(coherent_few > 0) with fewer phase double differences than that needs
    //(a base with one band only: an LC29H against an RSP1A base has 10,
    //GPS's and Galileo's L1) a fix at the ratio test's ratio where their
    //coherence is coherent_few and all but two of them (coherent_few_n at
    //least) are in the set. (4 December, the roof, 6 recordings of that
    //pair: a ratio of 3 with 0.85 first passed 117 to 193 s in, never
    //elsewhere in 509 s; the ratio of 10 it needed until then came once in
    //the six, 286 s in; a ratio of 3 alone, 216 candidates elsewhere. The
    //module's own RTK with that base fixed at 66 to 144 s.)
    double coherent_few=0;
    int coherent_few_n=8;
    //(and at a ratio of coherent_few_ratio, if that's more than the ratio
    //test's. Fifteen recordings of that pair, their candidates with all but
    //two of the phases in: at a ratio of 3 with 0.85, 19 elsewhere (0.90:
    //4); at 4 with 0.85, none in 429 s, first passing 140 to 203 s in on
    //five of them)
    double coherent_few_ratio=4;
    //(post > 0) a fix by how sure the best candidate is among LAMBDA's
    //post_k best, whatever the ratio: each candidate's weight from its
    //distance from the float, the float's covariance taken to be right up
    //to a scale that isn't known ((its distance over the best's) to the
    //power of minus half the number of ambiguities: Student's t, as best
    //integer equivariant estimation weighs them; post_dof > 0: that many
    //degrees of freedom's worth of trust in the covariance's own scale, and
    //with a great many it's exp(-(the difference of the distances) / 2)).
    //The best's weight of them all (and as many again as far as the last of
    //them, for those not looked at) is the chance its integers are right if
    //the float's errors are what the filter takes them to be; it's taken
    //when all the others' together are under post (the failure rate
    //allowed: 0.001). A candidate that differs from the best on
    //rival_variant satellites or fewer and has a weight worth counting
    //isn't held against it: those ambiguities are left out and the rest
    //tried again, as coherent_rivals does. With 30 ambiguities that's a
    //ratio of 1.6 against one rival, with 18 2.2, with 10 4, with 5 16: the
    //ratio test's threshold by the number of ambiguities, for a failure
    //rate that's fixed (Verhagen and Teunissen 2013), without its table.
    //post_n: ambiguities in the set at least. post_near: the best's
    //distance from the float a DD at most (0: coherent_near's or
    //near_float's). post_confirm > 0: that many epochs in a row for the
    //first fixes, not first_confirm
    //post_lock_s >= 0 (and less than min_lock_s): a try of its own first,
    //this way only, with every phase whose ambiguity is that old, the young
    //ones too (an LC29H's, its steps not yet all checked); only until
    //fixes are held. A phase that's out is what the weights and
    //drop_outlier are there to see: it puts the best far from the float
    //post_share: and the set must have that share of all the phase double
    //differences there are, post_coh: its phases that coherent at its
    //place (as coherent's). The weights are only as good as the filter's
    //picture of the errors, and a set that passes after a fifth of the
    //phases have been left out, the ones that fitted its best candidate
    //worst, has been chosen for passing. (62 cold starts of an LC29H, 4
    //December, every try looked at: 10404 epochs passed by the weights
    //alone, 249 of them not at the antenna's place (10 to 30 cm from it,
    //two hard starts; on one the module's own fix was 3 m out); with the
    //phases 0.7 coherent, 101; with nine tenths of the phases in the set
    //too, 8693 epochs and none elsewhere.)
    //(post_sum > 0; tried, off: the same first fixes as post_confirm's 2
    //epochs on 21 cold starts) the first fixes' epochs added up, not counted: each
    //epoch a candidate passes with the same integers adds the tenfold
    //powers of its chance of being wrong (a chance of 0.001: 3), post_cap
    //at most an epoch, and an epoch counts from post_loose (0.01) already;
    //fixed once they come to post_sum (6: the chances multiplied, one in a
    //million: two epochs at 0.001, or three at 0.01, never one alone).
    //The epochs aren't independent, so it isn't that chance; it's what
    //first_confirm's epochs in a row are for, with the evidence each one
    //brings counted. 0: post_confirm (or first_confirm) epochs at post
    double post_sum=0,post_loose=0.01,post_cap=4.5;
    double post=0;
    double post_share=0.9,post_coh=0.7;
    double post_lock_s=-1;
    int post_k=16;
    double post_dof=0;
    int post_n=8;
    //(post_n_short > post_n: while the base lacks a band the rover tracks
    //(RtkFilter::base_short: a system whose phases the rover has on a band
    //the base sends none of, while the base sends that system's other band;
    //GeoNet's RINEX has BeiDou's B1I but not its B2a, a one-band base every
    //system's second band), the weights' sets need this many ambiguities, not
    //post_n. 0: post_n whatever the base)
    int post_n_short=0;
    double post_near=0;
    int post_confirm=0;
    //(coh_trim: the coherence at a candidate's place of the phases in the
    //set it's from, not every phase double difference there is: a slipped
    //satellite's phase that drop_outlier left out (its lock times didn't
    //say), or one young or held out, no longer holds post_coh, coherent,
    //bie_coh or the veto down with it. On 5 December's live run the
    //coherence was 0.59 to 0.70 untrimmed and 0.78 to 0.84 trimmed at the
    //refused epochs; with this the first fix came 46 s in (the module's
    //own 45, 173 before) and 89.4% of epochs fixed (53.4% before), no fix
    //over 1.1 cm from the median. 0: every phase there is (the SDR's, as
    //before); 1: the set's phases only. The LC29H turns it on.)
    bool coh_trim=false;
    //(coh_trim_n > 0: coh_trim only for a candidate's set of that many
    //ambiguities or more; a set under it counts every phase there is, as
    //coh_trim off does (a wrong place's phases the set leaves out show in
    //it: the half-sky roofs' 8 to 10 DD sets fixed 2.2 m up with the trim).
    //0: coh_trim for every set)
    int coh_trim_n=0;
    //(bie) while it isn't fixed, the position given out is the best integer
    //equivariant estimate (Teunissen 2003; Odolinski and Teunissen 2020 for
    //receivers like these): each of those candidates' places weighed so,
    //not the float's. Where one candidate has nearly all the weight it's
    //that one's place, to cm, before any test would take it; where many
    //share it, near the float's. Only where the candidates looked at have
    //all but bie_tail of the weight between them: else the float's
    //(bie_n: with that many ambiguities in the epoch's first set at least)
    //bie_coh: and only where the phases at the best's place are that
    //coherent (as coherent's): by a garage, its phases a few tenths of a
    //cycle out, the weights mean little, and the worst 5% of the positions
    //given out were 2.4 m across where the float's were 1.0)
    //bie_gate: nor where it's more than that many of the float's sigmas
    //from the float (its 3 directions together): there the best candidate
    //is far from the float by the float's own covariance, which can't be
    //right, and the weights with it (by the garage: 3 m across, where the
    //float was 0.3 to 0.8 m from the antenna)
    bool bie=false;
    double bie_tail=0.05;
    int bie_n=8;
    double bie_coh=0.7;
    double bie_gate=4;
    //(bie_apart, with bie) the same estimate worked out apart from the tries
    //to fix: from the ordinary try's largest set (bie_n ambiguities at least,
    //near the float as its tries must be), once they're done and only where
    //none fixed. The SDR's, which has no weights' pass (post 0): there the
    //set would be let into the tries' own tests, their counters and display
    //with it; apart, the tries go exactly as they would without it, and a
    //Fixed epoch is byte for byte as before. Not while what was held is in
    //the filter (constrained): its float is the held integers' then, and the
    //check against the shadow's fixes by position goes by the position given
    //out. Off: the weights' pass's, as the LC29H's
    bool bie_apart=false;
    //(bie_after > 0, bie_apart's) and only from bie_after s after the float
    //(re)started (float_since): at first the float is the codes', and the
    //candidates' weights by its covariance mislead there
    //(bie_best > 0) and only where one candidate stands out: the best's
    //weight that much at least (0.8: four times the rest together), so the
    //position given out is nearly its place, never a blend of places
    double bie_after=0,bie_best=0;
    //(and BIE, apart or not, the SDR's or an LC29H's, only within the
    //distance guard's limit, max_km on one band and max_km2 on two: beyond
    //it update_one does no integer work at all, and so no BIE either. One
    //notion of too far, its distance and its hysteresis. Further out the
    //atmosphere left in the double differences pulls the best candidate to
    //wrong integers: 8 December, a base over 20 km away, the wide set's 78
    //starts: given out on 6.3% of the Floats, 9 to 12% of those over 10 cm
    //worse than the float, up to 0.9 m across and 1.5 m up, their 95th
    //percentile worse. Until 8 December sdr-bie's own bie_km, 10 km, the
    //SDR's apart only: the same one-band limit, from the same report)
    //(confirm_gap) first_confirm's epochs in a row may have this many
    //between them where no candidate passed (one that passes with other
    //integers starts the count again)
    int confirm_gap=0;
    //(drop_differing > 0) a set that doesn't pass: the ambiguities the best
    //and the second best candidates differ in (drop_differing of them at
    //most) are what's left out for the next try, not the lowest satellite.
    //With 40 ambiguities the ratio is the weakest one's: on the roof the
    //whole set's best candidate was at the antenna's place to mm second
    //after second at a ratio of 1.2 to 1.9, the second best one cycle away
    //on one weak satellite, and leaving out the lowest never reached it
    int drop_differing=0;
    //(drop_misfit > 0) or the one that fits worst: with the candidate's
    //integers the position's worked out, and the ambiguity whose own phase
    //double difference is furthest from its integer there, if that's over
    //drop_misfit of a cycle, is what's left out for the next try. A
    //satellite half a cycle out (an LC29H's after a cold start: Galileo's
    //E31 sat at +-0.5 on E1 for minutes, its half cycle not flagged) holds
    //the whole set's ratio at 1.2 to 1.9, and leaving out the lowest comes
    //to it late or never
    double drop_misfit=0;
    //(drop_outlier > 0) a set that doesn't pass and whose best integers
    //are further from the float than its covariance allows (their distance
    //over the number of ambiguities more than 1 by three of its sigmas):
    //the ambiguity that's out, by the test for one outlier among them (its
    //share of the distance: w = (Q^-1 r)_k / sqrt((Q^-1)_kk), r the float
    //less the integers), if that's drop_outlier or more, is what's left out
    //for the next try, not the lowest satellite; drop_outlier_n of them an
    //epoch at most. (An LC29H's cold starts, 4 December, the float's
    //covariance now honest: 22 ambiguities 158 from the float, 18 of them
    //83, 17 of them 21 with a ratio of 6: one phase a third of a cycle out
    //was most of it, four satellites below it left out to reach it.)
    double drop_outlier=0;
    int drop_outlier_n=6;
    //(drop_offender > 0) a set that passes everything but the residual
    //check, on drop_offender of its phases at most: those are left out and
    //the rest tried again the same epoch (the lowest satellites aren't the
    //ones to drop then). The roof, 4 December: E31's E5a sat 0.3 to 0.38 of
    //a cycle out for minutes, at 46 degrees, and every candidate with it in
    //was turned down while the sets shrank from the low end
    int drop_offender=0;
    //(drop_held_offender > 0) while fixes are held, a set that passes
    //everything but the residual check, on one held DD alone, min_fix held
    //DDs left without it: it's left out, its satellite's ambiguity started
    //again (the hold is in the filter: out of held, its integer would stay),
    //the rest tried again the same epoch. One an epoch; two held failing in
    //a set, none that epoch, and a second satellite within 30 s of another's,
    //none for 60 s (a wrong hold's look: check_hold's); one left out a
    //second time within 60 s, out of the sets 60 s (else held again half a
    //cycle out, every few seconds). Needs no held_first. Held DDs go first
    //and the set shrinks from its other end, so one held low satellite
    //failing turns down every set:
    //rtk1 with half the sky out 5 s, kinematic while still, E36 (17
    //degrees, held, never out) at -0.45 to -0.52 of a cycle threw out the
    //nine back one by one, Float 17 of 19 epochs. Never before a hold: kin2
    //kinematic from 1810 s, a wrong set of 6 was stopped by one DD's
    //residual alone. Not drop_offender, the LC29H's, before a hold too.
    //0: none, 1: on (the SDR's, to be tried)
    int drop_held_offender=0;
    //the whole-cycle search (the ambiguity function; static, or kinematic
    //and still), for where the ratio test can't pass: a module's phases by
    //a building, a good part of them reflected or bent round an edge,
    //steadily a few tenths of a cycle out, and slipping all the time. Over
    //a box of positions about the float (search_h m east and north of it,
    //search_v up and down), how well the double differenced phases'
    //fractions agree with whole cycles there: the mean of cos(2 pi
    //fraction) over them all, both bands, epochs search_every s apart kept
    //for up to search_span s (search_epochs of them at most, thinned as
    //they come). No ambiguities in it, so a slip costs nothing, and the
    //ones that are out only lower the peak. Its best place is taken once
    //it's search_peak at least, search_margin more than the best over
    //search_far m from it, and the last search_confirm searches' bests are
    //within 3 cm of it (or, search_sum > 0, the searches' bests staying
    //within 3 cm of each other, once their margins add up to search_sum,
    //this one's search_sum_margin at least: the same place for minutes,
    //never far ahead; on one recording a place a metre from the antenna's
    //led so for 100 s after it was moved, its sum 0.51); the double
    //differences within search_inlier of a cycle there
    //are then held at those integers (the rest left float), and while
    //search_held_min of them are still held an epoch the ratio test
    //doesn't pass is fixed all the same: they pin the position.
    //3 December, the LC29H on a ladder by a garage, every signal 10 to
    //15 dB down: on that afternoon's 10 minutes 9 of 9 searches over 3
    //minutes found the same place (2 cm from the module's own fixes across,
    //7 to 10 below), margins 0.05 to 0.15; the ratio test never passed
    //(The box: 1 m across and 3 m up and down. The float there is 2 to 4 m
    //high in its first minute and a half and still about 1 m after five,
    //its own sigma 0.2 to 0.6 m: with 1.5 m up and down the antenna's place
    //was outside the box for the first minutes, and on one recording a
    //rival place 1.3 m from it, nothing better in the box, was taken with
    //a margin of 0.14. A point every 3 cm, the search_top best of them each
    //climbed to its peak. And what the search held is checked by it from
    //then on: another place over search_drop m from the held one, well
    //ahead (search_margin, search_confirm searches), and the hold was
    //wrong: dropped.)
    //(And nothing taken or dropped until its epochs spread over
    //search_min_span s: L1 and L5 are near 3 to 4, so the pattern all but
    //repeats every 0.76 m of path, about 2.2 m of height: over a minute or
    //two one of those places can lead the antenna's by 0.11, three searches
    //running (it dropped a right fix so, and would have taken a wrong one);
    //the satellites' move over minutes is what tells them apart.)
    //(So, as it stands: a place is taken from the small box about the
    //float (search_h, search_v), which the float's own rough height keeps
    //those places out of, but not before the float is search_after s old
    //(its height is 2 to 4 m out at first, about 1 m by then). And what was
    //taken is checked from then on over the big box (search_check_h,
    //search_check_v), epochs spread over search_min_span s at least:
    //another place there, search_drop m or more from the held one and well
    //ahead, and the hold's dropped. A place taken can still be one of
    //those: it did on one of six replays before search_after was there.)
    bool search=false;
    double search_h=0.75,search_v=1.5,search_step=0.03;
    double search_check_h=1.0,search_check_v=3.0;
    int search_top=30;
    double search_drop=0.10;
    double search_min_span=300;
    double search_after=240;
    double search_every=10,search_span=600;
    int search_epochs=16,search_min_epochs=8,search_confirm=3;
    double search_peak=0.5,search_margin=0.09,search_far=0.15,search_inlier=0.2;
    //(search_n_small > 0: a set of fewer double differences than this has
    //to stand out more before a place is taken. The margin required with
    //none at all is search_margin_small, falling in a straight line to
    //search_margin at search_n_small. Both 0: search_margin as it is. From
    //the noise-free sky simulation of the search's own box (0.75 m east and
    //north, 1.5 m up and down): with phase noise 0.05 to 0.08 cycle a wrong
    //place's peak was never more than 0.15 behind the antenna's at 12
    //phases in 100 skies, and the wrong places' margins over the next best
    //were under 0.09 almost always; at 9 phases the wrong best was within
    //0.03 of the antenna's on the median sky. So 12 phases asks 0.15 and
    //9 asks 0.18, where the search's own 0.09 would take them.)
    double search_margin_small=0;
    int search_n_small=0;
    //(search_min_n > 0: and a place is not taken at all from a set of fewer
    //double differences than this, whatever its margin. The sky simulation
    //of the search's box: with phase noise 0.05 to 0.08 cycle, a wrong
    //place's peak reached 0.85 in 4 to 8% of 100 skies at 15 phases, 0 to
    //13% at 18, and was ahead of the antenna's on 1% of them at 18; below
    //12 it reached 0.85 in 17 to 99% and was ahead in up to 55%. 18 is the
    //night's coherent_n too)
    int search_min_n=0;
    //(search_early_after > 0) a place that stands out is taken before
    //search_after: from search_early_after s of float, its peak
    //search_early_peak or more and search_early_margin over the best
    //elsewhere, search_confirm searches running
    double search_early_after=0,search_early_peak=0.7,search_early_margin=0.12;
    //(search_early_n: and that many of an epoch's double differences on
    //the second band, on average: two bands' peaks elsewhere are fewer and
    //lower than one band's dozen's, which reach 0.8 at wrong places)
    int search_early_n=5;
    double search_sum=0.5,search_sum_margin=0.03;
    int search_min_inliers=8,search_held_min=6;
    //known_pos (ECEF; NAN none): where the antenna's known to be (gnss_receiver's
    //and gnss_postproc's --rtk-known), taken only if its own phases say so.
    //Not fixed yet, static or still: known_n or more phase double differences
    //continuous min_lock_s, their coherence there (the mean of cos 2 pi their
    //fraction, the troposphere the model's) known_coh or more; the float
    //within known_gate sigma of it (its covariance, known_sd more each way);
    //and the coherence's peak in a box known_box m each way about it within
    //known_peak m of it across and known_peak_v up and down. So
    //known_confirm epochs in a row: its integers held as the search holds
    //its place's (those within search_inlier there), and from then on
    //checked as the search checks what it holds (with search off too). A
    //first fix only, never moving. The danger is a place some cm out across:
    //10 cm puts a DD up to 0.7 of a cycle out, and a wrong integer can be
    //held (that needs 0.8, search_inlier; the RSP1A's antenna was moved 8.7
    //cm east on 2 December). Up and down a DD moves half as much. The RSP1A's
    //L1 at the true place, 5 starts of rtk1 and kin2 (an epoch in 3 from 15
    //to 240 s): its coherence a median 0.41 to 0.89 (not 0.9: the low ones'
    //multipath), its peak 2 to 7 cm from it (most of it in height, the
    //troposphere's), held there for minutes, so 3 cm out can't be told from
    //it. At these values the true place passes 33% to 100% of those epochs,
    //5 cm across 0% to 27%, 8.7 cm east and 10 or 20 cm across none, 8.7 cm
    //up or down 0% to 6%. Replays (300 s, kinematic, walk) from the true
    //place, before the wide box below: the first fix 19 to 23 s on 3
    //starts, 74 s on kin2 +1800 (as they are: 106, 595, 763 s, none in
    //600 s), none wrong. Out 3 cm: taken 4 of 4; 5 cm, 2 of 7; 6 and 8.7 cm
    //down, 2 of 3; 8.7 cm east, 10 and 20 cm, 0 of 10. None of those taken
    //was held where it was given: its fixes within 2.5 cm across of the true
    //place, none wrong, but rtk1's 3 cm up start's heights 3.3 cm lower for
    //minutes. With the box: 23, 206, 96 and 19 s; 0.5 m east and four
    //peaks elsewhere (0.27 to 1.6 m out) turned down, none wrong. The gate's
    //against metres: at 20 s the float's sigma is decimetres to a metre)
    //(And its peak the best in a box known_wide_h m across and known_wide_v
    //up and down about it (as the search's about the float), known_margin
    //ahead of the best over search_far from it (known_wide_h 0: not looked
    //at); and known_share of those continuous min_lock_s within
    //search_inlier there when it's held. One band's peaks elsewhere reach
    //0.6 to 0.8: on rtk1 a place 0.73 m out (E -0.49 N -0.53 U +0.10)
    //was such a peak 5 epochs running, coherence 0.66 to 0.68, the float
    //0.8 to 1 sigma from it (the true place's 1.7: the gate tells nothing
    //of decimetres this early), and was held, 124 s of wrong fixes until
    //the shadow dropped it; in the box the true place's peak was ahead.
    //Offline on the 5 starts' DDs at the true place (every epoch, 15 to
    //240 s), each peak elsewhere in the box that would pass were it given:
    //on rtk1 and kin2 +3600 none 5 epochs running at a margin of 0.02 or
    //more, the true place's first hold as without the box; on kin2 +0 and
    //+1800 (the low ones' multipath) others led for minutes, 20 and 11
    //epochs running at 0.02, 3 and 2 at 0.05, and there the true place
    //waits until it leads, 201 s and 73 s (14 and 69 without). Epochs
    //spread 20 to 60 s apart, added up, didn't end those leads: those
    //places move with the satellites over minutes, as the search found)
    double known_pos[3]={NAN,NAN,NAN};
    double known_coh=0.6,known_gate=4,known_sd=0.05,known_box=0.15,known_peak=0.035,known_peak_v=0.05;
    int known_n=12,known_confirm=5;
    double known_wide_h=0.75,known_wide_v=1.5,known_margin=0.05,known_share=0.8;
    //(first_confirm > 1: until fixes are held (and static's agree), a fix
    //only once its integers have come out first_confirm epochs in a row. 5:
    //at 3 a wrong set (0.4 m across, 1 m up) came out 3 in a row 77 s into
    //a run worked as kinematic; at 5, none on the five runs, the first fixes
    //a second or two later)
    int first_confirm=5;
    //(first_confirm_small > 0, with fewer than first_confirm_n ambiguities in
    //the set: first_confirm_small epochs the same, not first_confirm. A
    //small set is less sure: on the RSP1A's one-band base (10 to 14 DDs),
    //5 December, 2 for every set fixed 287 of 388 fixed seconds 4 to 8 cm
    //out, 4 more than 3 (283 of 384, the defaults'); the sets under 18
    //with 3 there are the defaults' to the second. 0: first_confirm for
    //every set)
    int first_confirm_small=0;
    int first_confirm_n=18;
    //(fix_success > 0: a set fixes at the ratio test's least ratio, past
    //first_ratio and kinematic's, if its float's covariance gives it that
    //chance of being right (bootstrapping's, after decorrelation): with the
    //code and phase as they are (code_tau, phase_tau), it says how sure)
    double fix_success=0;
    int cluster_n=30;
    double cluster_h=0.05,cluster_v=0.10;
    int cluster_reset=120;
    //a wrong set of integers held, found: a shadow filter runs beside this
    //one on the same epochs, the same but never held, each of its fixes on
    //its own (check_ratio at least, no help from the others). Once this one
    //has held a fix, check_n of the shadow's fixes against it, none for it
    //in between: what was held was wrong, and this one starts again from the
    //shadow's (its float, its fixes). Against it: an integer of the shadow's
    //not the one held for those two satellites (a DD's integer is the
    //data's, whichever filter has it); or, none of them held, its position
    //check_h or check_v from this one's (for it: within cluster_h and
    //cluster_v). By position alone, a held fix with more DD than the
    //shadow's (it needs less of a ratio) was 12 cm from it in height, and the
    //better of the two. A wrong set held puts its integers into the filter, which then
    //holds the position where they put it, the other ambiguities and the
    //troposphere taking the rest, ever more sure of it: on 2 December's 2
    //hour live run at first_ratio 5, 0.5 m east and 0.8 m down, float the
    //whole 2 hours (its ambiguities 0.4 cycles off integers, sigma 0.01);
    //its residuals were smaller than a right fix's
    bool check_hold=true;
    double check_ratio=8;
    int check_n=10;
    double check_h=0.2,check_v=0.3;
    //(check_ratio_only; off: for evaluation, 7 December, --rtk-set
    //check_ratio_only=1) the shadow's fixes by the ratio test alone: none by
    //the candidates' weights (post), the phases' coherence (coherent,
    //coherent_few, coherent_evidence), the rivals (coherent_rivals,
    //rival_epochs) nor the float's success rate (fix_success), so its
    //agreeing with what's held is evidence of its own; its vetoes stay. The
    //LC29H's shadow otherwise fixes by the same rules as what it checks, and
    //a wrong hold that came in by them is its own best candidate too
    bool check_ratio_only=false;
    //(check_float_n > 0, and check_hold's shadow: against the shadow's
    //float too, which its fixes alone hardly ever are (ratio 8): while this
    //one holds, static or (kinematic) still check_float_still epochs, the
    //shadow's largest set this epoch holding check_float_share of the
    //phase DD (those not young, the references left out) at
    //check_float_ratio or more; against what's held if check_float_differ
    //(1 at least) of the DD both have aren't the integers held, for it if
    //none is. check_float_n against, none for it in between and none more
    //than check_float_gap s after the one before: dropped, as check_hold
    //drops. kin2 from 1800 s (1 December, the SDR) fixed 0.98 m south on
    //its 6 highest at ratio 5.8 and held it to the end, the shadow's few
    //fixes agreeing with it, as before the hold its float was this one's;
    //with nothing held, its largest set was last wrong at 153 s, and sets
    //of 3/4 at 3 right from 269 s; held at 2ef823a's first-fix rules less
    //coherent_veto_small, 15 against it in 20 s, at most 5 s apart. Off (0)
    //by default; for the SDR 15)
    int check_float_n=0;
    double check_float_share=0.75,check_float_ratio=3;
    int check_float_differ=1;
    int check_float_still=15;
    double check_float_gap=10;
    //the carrier phase's DD across the systems on L1 (GPS, QZSS, Galileo,
    //BeiDou B1C: one reference satellite, the highest), each system's phase
    //less isb_* cycles (rover less base, against GPS); the code's still
    //within each system. Measured on the 5 still antenna runs (2 December,
    //the base's RINEX and its RTCM): Galileo half a cycle (+0.47 to +0.50 or
    //-0.48), QZSS 0 (-0.03 to +0.14), BeiDou -0.25 (-0.22 to -0.28; its code
    //-4.3 m, Galileo's and QZSS's 0 within 0.8): the RINEX 3 alignments
    //(Table A23: Galileo's pilot +1/2 to E1B's, BeiDou's B1C pilot 1/4 to
    //its data's), which the base's had and this receiver's didn't. Since 2
    //December the receiver aligns them as the base does, so 0; recordings
    //from before it (their SYS / PHASE SHIFT 0 for E L1C and C L1P) need
    //isb_gal 0.5, isb_bds -0.25. A system whose isb_ is NAN kept apart. Off: an integer between two systems is
    //almost a clock between them, which only the height sees, so mm of bias
    //left in a system (BeiDou -0.17 to -0.29 over 10 minutes) and a wrong one
    //passes at 8, 20 cm out in height. All four: 130 and 6 wrong (20 minutes
    //and 1 hour); BeiDou apart: the first fix sooner on some runs (never
    //still, 2170 s -> 1243; 136 -> 100), but 55 wrong in height on the 2 hour
    //run, and one run's 94% -> 88% (GPS and Galileo alone the same)
    bool inter_system=false;
    double isb_gal=0,isb_qzss=0,isb_bds=0;
    //(RtkObs::l1c, GPS's and QZSS's L1C pilot: RtkL1c) its code DD against
    //an L1C reference each system: the two receivers' L1C less C/A codes
    //differ, the SDR's less a LINZ station's -1.6 to -2.5 m (20 satellites' runs
    //on 4 recordings, 1 December, each the same). Its phase DD with C/A's:
    //aligned on both sides (RINEX's Table A23, +1/4), the same there within
    //0.005 cycle (0.023 once). l1c_apart: its phase's against an L1C
    //reference too (a base whose isn't aligned)
    bool l1c_apart=false;
    //(inter_system: the systems whose phases join GPS's, by bit: 1 Galileo,
    //2 QZSS, 4 BeiDou; one left out against its own reference, as its isb_
    //NAN would. 7, all of them, as before. The SDR's to try, 3: GPS, Galileo
    //and QZSS on one, their offsets the conventions (0 since 2 December;
    //QZSS's measured -0.07 of a cycle), BeiDou's B1C apart as it wanders.
    //On the engine of 4 December, C/A phases (before L1C in RTK), 6 starts
    //of the RSP1A's recordings (isb_gal 0.5, as they're from before): none
    //wrong (kin2 +1800 still's wrong first fix gone), the first fix sooner
    //on 4 (rtk1 106 -> 38 s, kin2 709 -> 329, 763 -> 454), 13 s later on
    //run6; the fixed heights within 4 cm of before. align's 2 the same. The
    //whole 2 h kin2: none wrong, the first fix from its start no sooner)
    int inter_system_mask=7;
    //(carry: s from the last epoch solved that a position can be carried on
    //from it, between the base's epochs. 8, as long as a rover epoch waits
    //for its base's (the receiver): until 3 December 5, and corrections 5
    //to 8 s late (a congested mobile network) were solved, fixed, and never
    //given out)
    double carry_max=8;
    //(carry, kinematic and still: the carrier phase's move only once it's
    //past its own noise, its chi-square (3 directions) past this: 14.2,
    //99.7%, "three sigma" (about 5 mm across, more up); its noise left out,
    //and one starting off followed)
    double carry_still=14.2;
    //(carry, kinematic, the carrier phase unable to say and not still: s
    //from the last epoch solved that its position is moved on by the rover's
    //Doppler velocity (a weak sky's few phases in arc); 0, the default: none,
    //the receiver gives out its own fix then. gnss_receiver's --compact-in
    //sets 3: its base held and solved at once each second, without it the
    //positions went from RTK's to the fix's and back every second)
    double carry_doppler=0;
    //(the base's antenna: ANTEX's calibration of the type its RTCM 1033 or
    //RINEX header names; null: none, as before 7 December) each band's phase
    //centre offset and variation taken off the base's code and phase, so
    //they're its reference point's, where its 1006 (or the RINEX header's
    //mark plus delta H) puts it. Without it every height came out the base
    //antenna's offset low: a TRM57971.00 NONE is 64.24 mm up on
    //L1, 59.66 on L5. The rover's own antenna isn't known (a patch): its
    //position is its phase centre's
    std::shared_ptr<const AntexEntry> base_antenna;
};

//(an antenna's range correction, m, for a signal (its system and frequency)
//seen at elevation el and azimuth az (degrees): what its phase centre's
//offset and variation add to the range from its reference point, -PCO.los +
//PCV (ANTEX's "observed distance = geometric distance to the mean phase
//center + phase center variations"). The band by the signal: G01, E01, J01,
//C01 (B1C), C02 (B1I), G05, E05, J05, C05, else GPS's of the same band (G01
//or G05), else G01's; NAN if it hasn't even that)
double rtk_antenna_range(const AntexEntry &a,const SatId &sat,double freq,double el,double az);
//(the band rtk_antenna_range takes for a signal, "" if none)
std::string rtk_antenna_band(const AntexEntry &a,const SatId &sat,double freq);

//a setting by its name (amb_q, phase_sd, code_sd, code_epochs, near_float,
//ratio, phase_cn0, min_lock_s, elevation_mask, hold_after, first_ratio,
//max_age, kinematic_ratio, kinematic_hold, check_hold, check_ratio,
//check_n, ...): false if there's none
bool rtk_set(RtkSettings &s,const std::string &name,double v);

//(RtkResult::cand_why: why the best-ratio candidate tried didn't fix. Display
//only, never used by the fix)
enum RtkCandWhy {RtkCandNone=0,RtkCandRatio=1,RtkCandShare=2,RtkCandCoherence=3,RtkCandResiduals=4,RtkCandConfirm=5,RtkCandOther=6};

struct RtkResult
{
    enum Mode {None=0,Single=1,Dgnss=2,Fixed=4,Float=5};//(as NMEA's GGA quality)
    int mode=None;
    double x[3]={0,0,0};     //the rover, ECEF m
    double sigma_enu[3]={NAN,NAN,NAN};
    double cov_en=NAN;       //m^2: east's and north's covariance (NMEA's GST, its error ellipse)
    double ratio=0;          //the ratio test's (second best over the best)
    int n_dd=0;              //phase DD used
    int n_fixed=0;           //DD ambiguities fixed
    //(display only, a Float's: the best-ratio candidate tried this epoch, of
    //the phase DDs there were (cand_na of cand_of), its phases' coherence,
    //and why it didn't fix (RtkCandWhy). Fixed's: cleared. Never feeds the fix)
    int cand_na=0,cand_of=0;
    double cand_coh=NAN;
    int cand_why=RtkCandNone;
    int n_wl=0;              //(two bands) wide lanes fixed, for the search
    //(RtkSettings::search) fixed by the whole-cycle search this epoch: its
    //peak, its margin over the best elsewhere, and the double differences
    //held of those looked at
    bool searched=false;
    double search_peak=NAN,search_margin=NAN;
    int search_in=0,search_of=0;
    //(RtkSettings::coherent) fixed this epoch by its phases' coherence (the
    //ratio short of what the ratio test alone needs): the coherence there,
    //of how many double differences
    double coherence=NAN;
    int coherence_n=0;
    //(RtkSettings::post) the chance the best candidate's integers are wrong,
    //as the float's covariance has it (the largest set tried this epoch),
    //and fixed by it this epoch
    double post_fail=NAN;
    bool by_post=false;
    //(RtkSettings::bie) not fixed, and the position is the best integer
    //equivariant estimate, the best candidate's weight in it bie_w
    bool bie=false;
    double bie_w=NAN;
    int n_sats=0;            //satellites in the DD (references too)
    double age=NAN;          //s: the rover's epoch less the base's
    double enu[3]={NAN,NAN,NAN};//the rover from the base, m
    double baseline=NAN;     //m
    //(kinematic) the antenna's still (fixes come as static's), and fixes are
    //held (it can move: they stay while the satellites' carriers do)
    bool still=false,holding=false;
    //what was held was found wrong this epoch (check_hold), and the filter
    //started again from the shadow's: this epoch's is the shadow's
    bool dropped_hold=false;
    bool by_float=false;     //(and by the shadow's float: check_float_n)
    bool by_rejoin=false;    //(and by satellites back off whole cycles: rejoin_alarm)
    int rejoin_off=0;        //(rejoin_n: pilots back off whole cycles this epoch where what's held puts it)
    //(RtkSettings::long_km) the far model was on this epoch: the ionosphere
    //a state each satellite, the troposphere estimated, fixes by the float's
    //covariance only; and the base's distance it went by (km)
    bool long_model=false;
    double long_base_km=NAN;
    //(the distance guard, RtkSettings::max_km) the base's distance it went by
    //(km; NAN: no position to tell by), the limit in force (km) and on how
    //many bands (1 or 2), the distance at which fixing starts again, and
    //whether this epoch was float only for it (too far, or not yet back
    //inside); too_far_dropped: a fix held was dropped this epoch as the limit
    //was crossed (not found wrong: dropped_hold stays false)
    double base_km=NAN,max_km=NAN,resume_km=NAN;
    int bands=1;
    bool too_far=false,too_far_dropped=false;
    std::vector<SatId> sats;
};
//(long_km's words for the log, as the far model comes on (r.long_model) and
//goes: "RTK: the base 25.0 km away on two bands: ...")
std::string rtk_long_words(const RtkResult &r);

//(the distance guard's words for the log, as it starts (r.too_far): "RTK:
//float only: the base 25.0 km away, limit 10 km on one band (fixing again
//within 9 km)", the fix held dropped if it was; and as it ends: "RTK: fixing
//again: the base 8.9 km away, within the 10 km limit on one band")
std::string rtk_far_words(const RtkResult &r);
//(the limits, for a program's start: "RTK fixes only within 10 km of the
//base on one band, 15 km on two (beyond: float only)")
std::string rtk_limits_words(const RtkSettings &s);
//(gnss_receiver's and gnss_postproc's --rtk-max-km KM[,KM2]: one band's
//limit and two bands', km; one number sets both. Each above 0 and
//rtk_max_km_limit at most, else false and v as it was: there's no "off")
bool rtk_max_km_parse(const std::string &s,double v[2]);

//a base station's epochs for the receiver's RTK (StreamConfig::base_feed),
//pushed from another thread (an NTRIP client, a file), and its position and
//the caster's state for the snapshots
class BaseFeed
{
public:
    size_t max_queue=600;    //epochs kept untaken at most (the oldest go)
    void push(const RtkEpoch &e);
    //the epochs since the last take
    std::vector<RtkEpoch> take();
    //the base's antenna (its phase centre, ECEF), its station ID and name;
    //(gen: the station's generation, RtkEpoch::gen: an epoch pushed under
    //another is the last station's, or from before it moved, and isn't
    //solved with this position)
    void set_station(const double xyz[3],int id,const std::string &name,const std::string &antenna);
    bool station(double xyz[3],int &id,std::string &name,std::string &antenna,int *gen=nullptr) const;
    //(a live base whose observations come from another station now, their
    //MSMs' station ID changed: the position known is the last station's.
    //None until the next 1005/1006, and the epochs pushed from now on a new
    //generation: until 7 December the old coordinates stayed until that
    //1006, up to 10 s at LINZ, and an LC29H can fix in 7)
    void clear_station();
    //(set before the base starts) ANTEX's file, igs20.atx (the products
    //cache's, PPP's), for the base antenna's calibration by the type its
    //1033 or RINEX header names; empty: none looked up, and its phase centre
    //offset isn't applied, as before 7 December
    std::string antex;
    //(the base antenna's calibration for the type set_station was given,
    //looked up once a type; null: none (no file, a type it hasn't, or none
    //named). note: for the status and the log: "phase centre applied (L1
    //+64.2 mm up)", "not in igs20.atx: phase centre not applied", ...)
    std::shared_ptr<const AntexEntry> antenna_model(std::string *note=nullptr) const;
    //the caster: as set, or status's if it's given (an NTRIP client's own)
    void set_caster(bool connected,long long bytes,const std::string &state);
    void caster(bool &connected,long long &bytes,std::string &state) const;
    std::function<void(bool&,long long&,std::string&)> status;
    //the datum its positions are in, if it's known: set_datum's (before the
    //receiver starts: --base-datum's, or LINZ's stations' NZGD2000), else
    //what the base itself says (its RTCM 1029, "datum NAME": said_datum),
    //else "" (not known). Until 9 December set_datum's alone, a field
    void set_datum(const std::string &d);
    std::string datum() const;
    //(the base's own word, a datum's name, from the stream's thread: taken
    //unless set_datum gave one. 1 taken, and not what it said before; 0
    //taken, the same; -1 not taken: set_datum's stands)
    int said_datum(const std::string &d);
    //the satellites' ephemerides its stream carries (RTCM 1019, 1042, 1044,
    //1046: LINZ's sends every satellite's each two minutes), each with when
    //it came (GPS seconds, week * 604800 + time of week; a file's: its last
    //epoch's before it), for a rover with none of its own yet (an LC29H
    //after a cold start takes them so: a position 12 s in, where its own
    //from the sky take 35). Those from..to are taken, older ones dropped
    void push_ephemeris(const Ephemeris &e,double t);
    std::vector<Ephemeris> take_ephemerides(double from,double to);
    //(set before the rover starts) a recorded base's (load_base_files):
    //every epoch and ephemeris is here before the rover's first epoch, on
    //the recording's own time (RTCM 1013's, else its first epoch's week from
    //the system clock; on through the weeks from one epoch to the next).
    //Until 7 December a recording's epochs and the times its ephemerides
    //were filed under all had the PC's week, so a replay after the week it
    //was made in never took the base's ephemerides (the rover's time was a
    //week before them), and its epochs were matched by time of week alone.
    //A live base's (RtcmToBase: the system clock's) isn't
    bool recorded=false;
    //(a recorded base's, at the rover's first epoch, t its GPS seconds:
    //week * 604800 + time of week) its epochs and its ephemerides' times
    //moved by the whole weeks that put its epoch nearest the rover's
    //nearest it, once: the rover's clock is what they're matched and taken
    //by. Those weeks (0 for a live base, or once done)
    int align(double t_rover);
    //(a base sending every N s, the compact radio link: a rover epoch with
    //no base epoch at its time paired with the base's last one up to hold_s
    //older, as gnss_postproc's --base-hold. 0 (the default): never, every
    //rover epoch waits for the base's at its own time, as before. every:
    //the base's epoch interval as it comes (s, 0 not known): a rover epoch
    //the base won't send one at is paired at once)
    void set_hold(double hold_s,int every);
    void hold(double &hold_s,int &every) const;
private:
    mutable std::mutex m;
    double hold_s_=0;
    int hold_every_=0;
    std::vector<RtkEpoch> q;
    std::vector<std::pair<double,Ephemeris>> eq;
    bool aligned=false;
    int gen_=0;
    bool cleared_=false;
    //(the antenna looked up, its calibration and what's said of it)
    std::string model_type_;
    bool model_done_=false;
    std::shared_ptr<const AntexEntry> model_;
    std::string model_note_;
    bool have_station=false;
    double xyz_[3]={0,0,0};
    int id_=-1;
    std::string name_,antenna_;
    //(set_datum's, and the base's own: said_datum's)
    std::string datum_,said_;
    bool connected_=false;
    long long bytes_=0;
    std::string state_;
};

class RtkFilter
{
public:
    RtkSettings settings;
    //the rover's epoch and the base's (on GPS time, the same week or next to
    //it), the base's antenna (its phase centre, ECEF), the ephemerides and
    //the models (PvtSettings's corrections and ionosphere; its gps_week the
    //rover's), and where the rover is roughly (its own fix): the RTK
    //solution then
    RtkResult update(const RtkEpoch &rover,const RtkEpoch &base,const double base_xyz[3],const EphemerisStore &store,const PvtSettings &ps,const double rover_approx[3]);
    //the rover now, between the base's epochs (faster than they come, or
    //before the base's for this one has): the last update's solution
    //(its mode, ratio, satellites; its age on by the time since), its
    //position moved on by the rover's carrier phase since (time differenced:
    //mm), kinematic (still or not: one that's just started moving is still
    //until the next epoch's solved); static, where it was. False if there's
    //no last solution within carry_max s, or the carrier phase can't say
    //and it's moving (still: where it was). The filter isn't changed
    bool carry(const RtkEpoch &rover,const EphemerisStore &store,const PvtSettings &ps,RtkResult &out) const;
    void reset();
    //(check_hold: the shadow's fixes, those against this one's since it
    //held and those for it, and the times what was held was dropped)
    long long shadow_fixed=0,shadow_away=0,shadow_with=0,dropped_holds=0;
    //(holds whose filter update failed, its innovations' covariance not
    //positive definite: not taken as held)
    long long hold_fails=0;
    //(check_float_n: the epochs the shadow's float was against what was
    //held and for it, and the holds it dropped)
    long long float_away=0,float_with=0,float_drops=0;
    //(the distance guard, RtkSettings::max_km: float only now for the base's
    //distance; the epochs it was, the holds it dropped as the limit was
    //crossed, and the times it started and ended)
    bool too_far() const {return dist_on;}
    long long far_epochs=0,far_drops=0,far_starts=0,far_ends=0;
    //(the limit, km, on one band or two: max_km or max_km2, at most
    //rtk_max_km_limit, 0 if it isn't a number above 0)
    double max_km_for(bool two) const;
    //(does the last epoch's guard go by two bands: the rover's and the base's
    //second band, RtkSettings::band2)
    bool two_bands() const {return settings.band2&&dist_r2&&dist_b2;}
    //(rejoin_n: DDs fixed sooner than min_lock_held_s (an arc each), arcs
    //off whole cycles (pilots', against what's held; C/A's, only said), a
    //rejoining DD whose fix's integer wasn't the one it showed, and the
    //holds rejoin_alarm dropped; pilots rejoin_bad_el up not joined in
    //rejoin_epochs+1 epochs, only counted)
    long long rejoins=0,rejoin_fails=0,rejoin_fails_ca=0,rejoin_differ=0,rejoin_drops=0,rejoin_slow=0;
    RtkResult last_shadow;   //(the shadow's this epoch)
    //the ratio test a fix needs now: kinematic's; static, first_ratio until
    //cluster_n fixes are together, then ratio
    double ratio_needed() const;
    long long epochs=0,fixed=0,floated=0;
    double first_fix_t=NAN;//(rover time of the first fix)
    double known_t=NAN;    //(known_pos: rover time it was held)
    long long known_tries=0,known_no[5]={0,0,0,0,0};//(epochs it was looked at; turned down: too few or not coherent, the float away, the peak elsewhere, not held, a place as good near)
    //(what's held is known_pos's, and the shadow (check_hold) hasn't fixed
    //for it since: its own word only)
    bool known_unconfirmed() const {return known_held&&(shadow_with<=known_with);}
    //(counts: ambiguities started (again), phase and code DD left out by the
    //gate, fixes the residual check turned down)
    long long inits=0,gated_phase=0,gated_code=0,rejected=0,away=0,restarts=0,unconfirmed=0;
    long long code_downweighted=0;//(code_robust: codes far from the others' fit, an epoch each)
    long long crept=0;//(kinematic, still, held: fixes away from the earlier ones taken as a creep)
    long long creeps=0;//(creep_h: the filter's place moved to the phases')
    std::vector<std::array<double,3>> creep_hist;
    double creep_t=NAN;
    long long ref_biased=0;//(ref_bias: references found out)
    std::map<SatId,double> ref_avoid;//(ref_bias: not a phase reference until then)
    std::map<SatId,std::vector<double>> ref_bias_seen;
    double ref_bias_t=NAN;
    long long offenders_dropped=0;//(drop_offender: sets tried again without the one or two that failed the residual check)
    long long held_dropped=0;//(drop_held_offender: held satellites left out and started again)
    long long rebased=0,ref_slips=0;//(held DDs put against another reference; a reference's slip found)
    //(the last epoch's DD residuals after the update, m: satellite, its
    //reference, residual, elevations and the rover's C/N0 (dB-Hz), phase or
    //code; for looking into it. last_gated's: el is the gate's sigma)
    struct Res
    {
        SatId sat,ref;
        double v=0,el=0;
        double cn0=NAN,ref_el=NAN,ref_cn0=NAN;
        bool phase=true;
    };
    std::vector<Res> last_res;
    std::vector<Res> last_gated;
    //(the last epoch's DD ambiguities tried: satellite, reference, float
    //value (cycles) and its sigma, the best integer; and the ratio and the
    //best's distance)
    struct Ar
    {
        SatId sat,ref;
        double a=0,sd=0,z=0;
    };
    std::vector<Ar> last_ar;
    double tropo_left() const {return (x.size()>3)?x[3]:NAN;}
    //(for looking into it: set debug_pos to a rover position, and each epoch
    //last_raw has each satellite's rover less base phase and code (m) with
    //the geometry and models there taken off)
    double debug_pos[3]={NAN,NAN,NAN};
    bool debug_hold_pos=false;//(the position held at debug_pos)
    struct Raw
    {
        SatId sat;
        double phase=NAN,code=NAN,el=0,az=0;
        long long rover_arc=0,base_arc=0;
        double rate=NAN;//(m/s: the rover's range rate, -lambda * its Doppler)
    };
    std::vector<Raw> last_raw;
    //(for the tests: the first hold's integers are those of a point this far
    //(ECEF, m) from its fix, a wrong set that hangs together, as one that
    //passed the ratio test would)
    double debug_wrong_hold[3]={NAN,NAN,NAN};
    double last_s0=NAN,last_ratio=NAN;//(and the phase DD the gate left out, before the update: v its innovation, el its sqrt(S))

private:
    std::vector<double> x;   //position (3), the rover's zenith troposphere left by the model (m), then ambiguities (cycles)
    std::vector<double> P;   //row major
    bool have_pos=false;
    int cb=-1;               //(code_bias_sd: the first of its three states, or none)
    double last_t=NAN;
    struct Amb
    {
        int i=-1;            //its state
        long long rover_arc=-2,base_arc=-2;
        double last_t=-1e18;
        double start_t=0;    //(rover time it started)
        double lambda=0;
    };
    std::map<SatId,Amb> amb;
    //(code_tau: each satellite's code error states, its fast part's and its
    //slow one's (-1: none); the fast part's sigma, as it was last)
    struct Mp
    {
        int i=-1,j=-1;
        double sd=0;
        int p=-1;            //(phase_tau: its phase error state)
        double psd=0;
        int a=-1;            //(iono_tau: its ionosphere error state)
        double asd=0;
        double last_t=-1e18;
        bool l1c=false;      //(its signal's: RtkObs::l1c)
    };
    std::map<SatId,Mp> mp;
    //(long_km: each satellite's ionosphere state, both bands' (keyed by its
    //band 1 SatId), its sigma as it was last, and when it was last seen; and
    //whether the far model is on)
    struct Ion
    {
        int i=-1;
        double sd=0;
        double last_t=-1e18;
    };
    std::map<SatId,Ion> ion;
    bool long_on=false;
    //(wl_mw: each satellite's MW, rover less base, wide-lane cycles, and its
    //epochs (the rover's, through the weeks), over its arc: the rover's and
    //the base's arcs on both bands (keyed by its band 1 SatId); each
    //system's reference (its group), and the wide lanes fixed against it
    //(the satellite's integer, its arc and the reference's as they were))
    struct MwArc
    {
        long long arcs[4]={-2,-2,-2,-2};
        int group=0;
        std::vector<double> t,v;
        double last_t=-1e18,el=0;
    };
    std::map<SatId,MwArc> mw;
    std::map<int,SatId> wl_ref;
    std::map<SatId,int> wl_n;
public:
    //(one satellite's input to wl_epoch: its MW, rover less base, cycles,
    //the wide lane's wavelength, its system (its group), elevation, and its
    //arcs (rover band 1, band 2, base band 1, band 2); for the log, the
    //geometry-free phase and code, rover less base, m)
    struct MwIn
    {
        SatId sat;
        int group=0;
        double el=0,v=0,lw=0,gfp=NAN,gfc=NAN;
        long long arcs[4]={-2,-2,-2,-2};
    };
private:
    //(wl_mw: this epoch's MW in, the wide lanes fixed and unfixed: wl_n)
    void wl_epoch(const std::vector<MwIn> &in,double tw);
    bool is_shadow=false;   //(check_hold's shadow: says nothing to the MW log)
    //(first_confirm: the last epoch's integers and how many in a row, and
    //that epoch's time and the one before this one's)
    std::map<std::pair<SatId,SatId>,double> confirm_ints;
    int confirm_n=0;
    double post_acc=0;       //(post_sum: what the epochs so far come to)
    double confirm_t=NAN,last_confirm_epoch=NAN;
    std::map<int,SatId> pref_last;//(ref_age: last epoch's phase reference, each phase group)
    int fixed_run=0;         //fixed epochs in a row
    //(the base's observations so far had a second band (rtk_band2): a
    //two-band base. A one-band base's sets are kept slow and safe (the
    //LC29H's hold_after_small and no coh_trim): on the RSP1A's one-band
    //base its fixes held at 1 were 283 of 384 fixed seconds 4 to 8 cm out,
    //where 5 held 92 of 193 and no trim)
    bool base_band2=false;
    int base_band2_lost=0;   //(base epochs in a row without a second band: 30 unlatches it, a base switched under it)
    //(the distance guard: float only for the distance now, hysteresis and
    //all; this epoch's update_one (the shadow's too) does no integer work;
    //the rover's and the base's epochs have had a second band's phases,
    //each unlatched after 30 epochs in a row without, as base_band2 is.
    //reset() and adopt() keep them all)
    bool dist_on=false,dist_now=false;
    bool dist_r2=false,dist_b2=false;
    int dist_r2_lost=0,dist_b2_lost=0;
    //(each system's bands at the base, rtk_sig_index's: carrier phases seen,
    //latched as base_band2 is; and those the base lacks while the rover
    //tracks them and the base sends that system's other band, this epoch:
    //a bit each, base_short)
    bool base_sig[8]={false,false,false,false,false,false,false,false};
    int base_sig_lost[8]={0,0,0,0,0,0,0,0};
    int base_short_now=0;
    std::vector<std::array<double,3>> fixes;//(static) the fixes taken, ECEF
    //(kinematic, TDCP: each satellite's rover carrier phase last epoch, the
    //satellite clock off, and its range from the position then)
    struct PrevPhase
    {
        long long arc=-1;
        double phi=0,g=0,tropo=0,iono=0;
        double e[3]={0,0,0};//(keep_prev_phase: its unit vector then, for moving g with the position)
    };
    std::map<SatId,PrevPhase> prev_phase;
    double prev_phase_t=NAN;
    double x_t=NAN;          //(kinematic: the time x is the position at; keep_prev_phase's Doppler step from it)
    double kept_cov[9]={0,0,0,0,0,0,0,0,0};//(keep_prev_phase: the time updates' covariance since the kept phases', theirs to add to the step from them)
    bool gap_carried=false;  //(gap_carry: this epoch's position carried on across a gap by the Doppler)
    double prev_vel[3]={NAN,NAN,NAN},prev_vel_var=NAN;//(the Doppler velocity last epoch, ECEF m/s, and its variance a direction)
    double last_vel[3]={NAN,NAN,NAN};//(the carrier phase's, its last step over its time)
    double last_vel_t=NAN;   //(when it was measured: carried on without one 3 s at most)
    int still_n=0;
    double gap_try_until=NAN;
    //(the whole-cycle search: each kept epoch's double differences, their
    //phases' fractions at search_p0 and their change a metre east, north
    //and up of it)
    struct SearchTerm
    {
        float f,de,dn,du;
    };
    struct SearchEp
    {
        double t=0;
        std::vector<SearchTerm> terms;
        int n2=0;//(those of them on the second band)
    };
    std::deque<SearchEp> search_eps;
    //(rival_epochs: each kept epoch's phase double differences: their
    //fraction of a cycle at p0, its change a metre each way (ECEF), and
    //their group (reference and band))
    struct RivTerm
    {
        double f,g[3];
        int grp;
    };
    struct RivEp
    {
        double t=0,p0[3]={0,0,0};
        std::vector<RivTerm> terms;
    };
    std::deque<RivEp> riv_eps;
    double search_p0[3]={NAN,NAN,NAN};
    double search_next_t=NAN;
    std::vector<std::array<double,3>> search_bests;//(the last searches' best places, ECEF)
    double search_run_sum=0; //(the margins of those in a row at one place, added up)
    bool search_held=false;  //(what's held is the search's)
    bool search_wrong=false; //(the search says what it held was wrong: update() drops it)
    bool known_held=false;   //(what the search holds is known_pos's)
    int known_run=0;         //(epochs in a row known_pos has passed)
    long long known_with=0;  //(shadow_with when it was held)
    double float_since=NAN;  //(when the float started (again): search_after)
    double share_since=NAN;  //(share_hi: share_after from here: the float's
                             //(re)start, a still's start, a gap's end; none
                             //once a hold's put in, until the float starts again)
    double still_cand[3]={NAN,NAN,NAN};//(still_sum_move: the move the last epoch's fit said, to be said again)
    double search_disp[3]={0,0,0};//(kinematic: the steps taken since the search's epochs were kept)
    double step_taken[3]={0,0,0};//(kinematic: this epoch's step, if the position was moved by it)
    //(still_sum_move: the last epochs' rover less base phases, each
    //satellite's with the range and models at p taken off, and its unit
    //vector)
    struct StillPh
    {
        double sd=0,e[3]={0,0,0};
        long long ra=0,ba=0;
        int group=0;
        double el=0;
    };
    struct StillEp
    {
        double t=0,p[3]={0,0,0};
        std::map<SatId,StillPh> ph;
    };
    std::deque<StillEp> still_hist;
    bool still_ended=false;  //(this epoch's step ended its being still)
    std::vector<std::array<double,3>> still_fixes,still_others;//(what that took away, to put back if it wasn't a move)
    int still_n_before=0;
public:
    long long searches=0,search_fixes=0,search_drops=0;
    long long slow_moves=0;  //(still_sum_move: slow moves found)
    double search_cost_s=0;  //(the last one's time)
    //(the last search: its best's value, its margin, where (m east, north,
    //up of the float then), and the terms in it)
    double last_search[5]={NAN,NAN,NAN,NAN,NAN};
    int last_search_terms=0;
    long long tdcp_ok=0,tdcp_fail=0;//(kinematic: epochs moved on by the TDCP, and started again)
    long long doppler_steps=0;//(of tdcp_ok, by the Doppler: the carrier phase not continuous enough)
    long long gap_carries=0,phases_kept=0;//(gap_carry: of them, across a gap; keep_prev_phase: epochs whose phases were last epoch's)
    mutable long long doppler_carries=0;//(carry_doppler: positions given out carried on by the Doppler)
    long long gaps_bridged=0,gaps_moved=0;//(still across a gap: kept where it was; and of them, not fixed so, started again)
    //(kinematic: the position so far from where the code says that most of
    //the code DDs were left out, far_epochs in a row: started again from the
    //rover's own fix. far_n the epochs in a row now)
    double others_t=NAN;     //(the epoch others was last added to)
    long long far_resets=0;
    int far_n=0;
    bool far_reset_due=false;
    long long still_epochs_n=0,still_ends=0;//(and those it was still, and times it stopped being)
    //kinematic: the antenna's still now (TDCP), and fixes are held (the
    //later ones need only kinematic_ratio): for the user, keep still / can move
    bool still() const {return settings.kinematic&&(still_n>=settings.still_epochs);}
    bool holding() const {return held_now>=settings.min_fix;}
    int held_dd() const {return held_now;}//(for the user: the DDs held now)
    //(a set for the small-set rules: a one-band base's, whatever its size
    //(an L1-only base on four systems can give 18+ DDs), or a two-band
    //base's under n ambiguities; and every set while the base is far
    //(long_km))
    bool few_set(int na,int n) const
    {
        if(settings.base_band_gate&&!base_band2)return true;
        if(long_on)return true;
        return (n>0)&&(na<n);
    }
    //(long_km: the far model on, its ionosphere states and the troposphere's
    //bound, this epoch; the epochs it was, and the times it came on and went)
    bool long_model() const {return long_on;}
    long long long_epochs=0,long_starts=0,long_ends=0;
    //(long_iono_k: the DD pairs left out of candidates for their ionosphere, and the candidates)
    long long long_iono_drops=0,long_iono_sets=0;
    //(wl_mw: the wide lanes fixed and unfixed, the epochs the search's float
    //had some as known, and the rover time of the first fixed)
    long long wl_fixes=0,wl_unfixes=0,wl_epochs=0;
    double wl_first_t=NAN;
    //(wl_mw: the wide lanes fixed now; and one's integer and the reference
    //it's against (its system's): false if it isn't fixed)
    int wl_fixed_now() const {return (int)wl_n.size();}
    bool wl_fixed(const SatId &s,SatId &ref,int &n) const;
    //(the bands the base lacks that the rover tracks, the last epoch: a bit
    //each, rtk_sig_index's (GPS 0, Galileo 1, QZSS 2, BeiDou 3; their second
    //bands 4 more). 0: none, or the base has every one)
    int base_short() const {return base_short_now;}
    //(the ambiguities a set needs for a fix by the candidates' weights now:
    //post_n, or post_n_short while the base lacks a band the rover tracks)
    int post_n_need() const
    {
        return ((settings.post_n_short>settings.post_n)&&(base_short_now||long_on))?settings.post_n_short:settings.post_n;
    }
    //(the fixes to hold one after another for a set of this many
    //ambiguities: a small set's are hold_after_small, as hold_after was
    //before holding at once)
    int hold_after_for(int na) const
    {
        return ((few_set(na,settings.hold_after_n)&&(settings.hold_after_small>0))?settings.hold_after_small:settings.hold_after);
    }
private:
    std::vector<std::array<double,3>> others;//(and those turned down for being away from them, in a row)
    long long code_n=0;      //(static) epochs with code since the position started
    std::map<std::pair<SatId,SatId>,double> held;//(DD, ref) -> its integer, held
    int held_now=0;          //(those held whose satellites both have phases now)
    void add_state(double v,double var);
    //(check_hold: the shadow, never held; this one's state has had held
    //integers put in since it started; the shadow's fixes away from it since
    //the last with it)
    std::unique_ptr<RtkFilter> shadow;
    std::map<std::pair<SatId,SatId>,double> fix_ints;//(this epoch's fix: (DD, ref) -> its integer)
    bool constrained=false;
    int doubt_n=0;
    //(check_float_n: this epoch's largest set as it wants, (DD, ref) -> its
    //integer, its ratio and of how many phase DD; none if it had none. And
    //this one's epochs against what's held since the last for it, and the
    //last's time. float_check: the shadow's, it keeps them)
    std::map<std::pair<SatId,SatId>,double> float_ints;
    double float_ratio=NAN;
    int float_m=0;
    int float_doubt_n=0;
    double float_doubt_t=NAN;
    bool float_check=false;
    //(rejoin_n: each satellite's young ambiguity, the one tried (its start),
    //against which reference, the integer it showed, the epochs running
    //on it and off whole cycles, the last tried; said once; the epochs
    //tried pinned (rejoin_slow's) and the fixes that had it. This epoch's
    //pilots off, and the times of those since the hold, for rejoin_alarm)
    struct Rejoin
    {
        double start_t=NAN,t=NAN,n=0;
        SatId ref;
        int run=0,bad=0,tries=0,fixes=0;
        bool said=false,joined=false,slow=false;
    };
    std::map<SatId,Rejoin> rejoin;
    int rejoin_bad_now=0;
    std::deque<double> rejoin_bad_t;
    SatId held_drop_sat;     //(drop_held_offender: the last one left out, when,
    double held_drop_t=NAN;  //and none until then after two)
    double held_drop_pause=NAN;
    std::map<SatId,double> held_drop_last,held_out;//(each one's last left out; out of the sets until)
    RtkResult update_one(const RtkEpoch &rover,const RtkEpoch &base,const double base_xyz[3],const EphemerisStore &store,const PvtSettings &ps,const double rover_approx[3]);
    //(starts again from o's state: its float, its fixes, nothing held)
    void adopt(const RtkFilter &o);
    //(kinematic: the rover's move since last epoch from its time
    //differenced carrier phase, and its covariance; false if it can't be had)
    //(by_doppler: the carrier phase couldn't say, too few satellites
    //continuous: the average of the Doppler velocity then and now instead)
    bool tdcp(const RtkEpoch &rover,const EphemerisStore &store,const PvtSettings &ps,double step[3],double cov[9],bool &by_doppler);
    //(the carrier phase's step since prev_phase's epoch, dt s, to the rover's
    //satellites sv now (worked out at the position then); its covariance)
    bool phase_step(const RtkEpoch &rover,const std::vector<PvtSat> &sv,double dt,double step[3],double cov[9],double *fit_cov=nullptr) const;
    //(carry's result's ENU and baseline from its position)
    bool finish_carry(RtkResult &out) const;
    //(the last update's result, its time (the rover's, through the weeks)
    //and the base's antenna then, for carry)
    RtkResult last_out;
    double last_out_t=NAN;
    double last_bx[3]={0,0,0};
    void remove_state(int i);
    void remove_states(std::vector<int> v);//(several, the highest first)
};

//(RtkL1c::phase_dd and code_dd) the rover epoch the filter was last updated
//with, after its pick, and that update's result: its L1C satellites in a DD
void rtk_l1c_used(RtkL1c &p,const RtkEpoch &rover,const RtkFilter &f,const RtkResult &r);

}

#endif
