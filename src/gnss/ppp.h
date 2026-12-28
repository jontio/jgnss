#ifndef GNSS_PPP_H
#define GNSS_PPP_H

//Daily batch float PPP: undifferenced ionosphere-free code and phase for
//each satellite with both bands, a constant station position, a receiver
//clock each epoch (eliminated), one float ambiguity per arc, an hourly
//piecewise-linear zenith wet delay, six-hourly north and east gradients and
//one inter-system bias per constellation besides GPS (design "PPP in ITRF"
//3.1 and 3.2). GPS (QZSS with it) and Galileo share L1/E1 with L5/E5a;
//BeiDou-3 has B1I with B2a, its own pair, so the ionosphere-free weights
//are per constellation and B1I's own phase carries its own wind-up scale. The satellite orbits and clocks come
//from SP3 (the clock from the RINEX clock file, its 30 s samples being the
//product of record, else the SP3's own column), the satellite
//and receiver antenna phase centre offsets and variations from ANTEX, the
//station's displacement by the solid Earth and pole tides from tides.h (the
//ERP gives the pole; without one the pole tide and UT1-UTC are left out),
//the carrier phase wind-up from windup.h with the satellites' nominal yaw-
//steering attitude, and the hydrostatic delay and mapping functions from
//GPT3 (gpt3.h) when one is given, else UNB3m with Niell's mapping. The
//products' code biases (OSB) go on the ionosphere-free code; with
//PppOpts::ar the code and phase OSBs go on each band and the ambiguities are
//fixed (ppp_ar.h). Not here yet: satellite attitude from ORBEX (without one
//the satellites through the noon and midnight turns and the Earth's shadow
//are dropped, and the satellite PCO is turned into ECEF with the nominal
//nadir/orbit-normal frame).

#include "ppp_ar.h"
#include "types.h"

#include <string>
#include <vector>

namespace gnss {

class Sp3Reader;
class RinexClockReader;
class AntexReader;
class ErpReader;
class Gpt3Model;
class SignalBiases;
struct BlqEntry;

struct PppOpts
{
    //the two bands' frequencies (Hz): L1+E5a/L5 for GPS, QZSS and Galileo,
    //L1+L2 by default. The reader's band2_l5 follows f2 (L5 below L2)
    double f1=1575.42e6,f2=1227.60e6;
    //BeiDou-3's pair (B1I, B2a): its own, whatever f1 and f2 are. bds_f1 0
    //leaves BeiDou out (the P1 runs are GPS, QZSS and Galileo as set by
    //f1 and f2); the design's P2 set has f1 1575.42e6, f2 1176.45e6 and
    //bds_f1 1561.098e6
    double bds_f1=0,bds_f2=1176.45e6;
    //BeiDou-2 (PRNs 1 to 18 or so) is left out: its GEO and IGSO attitudes
    //and its orbit quality are another problem. The design's P2 is
    //BeiDou-3
    int bds_min_prn=19;
    //a satellite whose ANTEX entry lacks either band's calibration is left
    //out: the Block IIF satellites have no L5 calibration in igs20.atx (the
    //header lists only their L1 and L2), and without it the modelled range
    //takes the L1 phase center's projection alone, metres out in the
    //nadir direction (the design left Block IIF's L5 out for this reason)
    bool antenna_bands_required=true;
    //with an antenna file given, a satellite it has no entry for at the time
    //is left out (PppResult::left_out_no_antex says which): its phase centre
    //isn't known. Off only for the harness's experiments
    bool antenna_required=true;
    //an arc whose satellite came back from a window of doubtful attitude
    //(the noon and midnight turns, the shadow: drop_attitude's) goes on as a
    //new arc with its own ambiguity: across a turn near beta 0 the nominal
    //yaw swings by nearly 180 degrees, the wind-up by nearly half a cycle,
    //and which way it went is a coin toss a whole cycle (10.7 cm on the
    //ionosphere-free phase) can't be told from
    bool split_at_turns=true;
    double elevation_mask=10.0;    //deg
    double code_sigma=1.0;         //m, at the zenith (scaled by 1/sin el)
    double phase_sigma=0.01;       //m
    int iterations=3;
    double outlier_sigma=6.0;      //(normalized; after the first iteration)
    bool gradients=true;           //the north and east wet gradients
    double wet_interval=3600.0;    //s between the wet delay's knots
    double gradient_interval=6*3600.0;
    bool relativity=true;          //the satellites' -2 r.v/c^2 clock term
    bool shapiro=true;             //the path's 2GM/c^2 ln(...) term
    //the station's solid Earth and pole tides (ppp_model.h; the pole tide
    //only when ppp_batch was given the ERP)
    bool tides=true;
    //the carrier phase wind-up (windup.h, nominal yaw steering), and the
    //satellites dropped where the nominal attitude is in doubt: the noon
    //and midnight turns at max_yaw_rate_deg and the Earth's shadow, with
    //attitude_margin seconds added to both ends
    bool windup=true;
    bool drop_attitude=true;
    double max_yaw_rate_deg=0.10;  //(GPS IIR 0.20, IIA 0.10-0.13, IIF 0.11)
    double attitude_margin=120.0;  //s (Block IIA's post-shadow needs 1800)
    //the shortest phase arc the estimator keeps (s): shorter ones are
    //dropped by ppp_read_day, their ambiguities told apart from the wet
    //delay and the clock badly
    double min_arc_seconds=900.0;
    //the receiver antenna's type as ANTEX writes it ("TRM57971.00 NONE"),
    //looked up there for its PCO and PCV; empty for none
    std::string receiver_antenna;
    //the weights from the day's own post-fit residuals (design 3.1): per
    //constellation, code or phase, and elevation bin, replacing the a
    //priori 1 m, 1 cm and 1/sin(el). Off by default, the P1 line's GPS
    //L1/L2 keeping its a priori weights: there they hardly matter (30 days
    //of IGS finals at two GeoNet stations: heights -1.5 and +0.4 mm, the scatter
    //unchanged). The 12 to 22 mm lift first put down to them was the
    //receiver PCV's sign fix of the same evening (08876b8): flipping that
    //sign back drops one GeoNet station 15.4 mm and another 5.4 mm on the days it was
    //measured on. The multi-constellation work turns this on
    bool empirical_weights=false;
    //(for the validation harness's experiments on those weights; the
    //defaults are the design's: both observation types, by elevation bin.
    //empirical_by_elevation false keeps the a priori 1/sin(el) shape and
    //scales it by one factor per constellation and type from the
    //residuals' normalized rms (variance components))
    bool empirical_code=true;
    bool empirical_phase=true;
    bool empirical_by_elevation=true;
    //the a priori sigmas' elevation shape, sigma/sin(el)^elevation_power
    //(1: the 1/sin(el) above; 0 equal weights)
    double elevation_power=1.0;
    //Galileo on E1+E5a whatever f2 is: a geodetic receiver's GPS L1/L2
    //with its Galileo E1/E5a, each constellation with its own pair (off:
    //Galileo only when f2 is E5a's, as before)
    bool galileo_e5a=false;
    //ambiguity resolution (ppp_ar.h; design "PPP AR"). On, the products'
    //code and phase OSBs are taken off each band by the observation's own
    //attributes (code and phase alike, from the Bias-SINEX file given to
    //ppp_batch), arcs are split where their float residuals step, and the
    //result is the fixed solution when the fixing passes its tests
    PppArOpts ar;
    //the missed slips in the float without AR, as AR's float has them: an
    //arc whose post-fit phase residuals step (ar.max_step between adjacent
    //5-minute windows above ar.fix_mask) is split there and the float run
    //again, at most ar.max_splits times. The result keeps the unsplit
    //float's position beside (PppResult::unsplit_xyz)
    bool slip_check=false;
    //...and only where the step stands out of the arc's own noise: more
    //than this many times the robust spread of the step statistic along the
    //arc (0: the size alone, as AR's float)
    double slip_check_z=4.0;
    //the covariance as the residuals say it is: the batch weights its 30 s
    //epochs as independent, but their post-fit phase residuals are
    //correlated over minutes, so the formal covariance (sigma0^2 N^-1) is
    //too small by about their integrated autocorrelation time, k = 1 +
    //2 sum rho (in epochs). With it on, cov_xyz is the formal one times
    //the day's own k from the final solution's residuals (the fixed
    //solution's own for a fixed result); off, the formal one
    bool realistic_sigma=false;
    //the longest lag (epochs) k sums the residuals' autocorrelation to
    int sigma_max_lag=120;
    //k's autocorrelation about zero, the residuals' expectation, rather than
    //each arc's own mean: a fixed arc's offset then counts (ppp_ar_tau0).
    //Measured on two GeoNet stations, 30 days: the fixed solutions' quoted sigma
    //comes 10-12% nearer their day-to-day scatter, the floats' the same
    bool sigma_about_zero=true;
    //the covariance from the residuals' own effect on the position in
    //blocks of this many seconds of the GPS day: a cluster-robust
    //("sandwich") estimate, the jackknife over the blocks (CR3): each
    //block's leave-it-out change of the solution, (N - M_b)^-1 s_b with s_b
    //its observations' sum of w v a and M_b their sum of w a a^T, squared
    //and summed, times (B-1)/B for B blocks. An error correlated within a
    //block counts as the residuals show it: along an arc (what k measures)
    //and across the satellites of an epoch (a troposphere or antenna error
    //they share, which k, one arc at a time, can't see); the leave-it-out
    //change undoes what the block's own ambiguities and wet knots took out
    //of its residuals, which the plain sum of the blocks' residual effects
    //(CR1, kept beside for comparison) leaves out: on simulated days with
    //errors shared by the satellites, the plain sum was 1.2-1.6 times too
    //small. An error correlated over longer than a block, or the same every
    //day (the products' own), is outside one day's residuals and so outside
    //this too. 0 off: cov_xyz is then the k-scaled (realistic_sigma) or the
    //formal one. On, cov_xyz is this when the session has
    //ppp_min_sigma_blocks blocks or more, else the larger of it and the
    //k-scaled one, east, north and up each; the formal one and the k-scaled
    //one stay in the result beside it, and the positions are the same
    //whichever it is
    double sigma_block=0;
};

//(one satellite's ionosphere-free observation at an epoch, m)
struct PppObs
{
    SatId sat;
    double code=NAN;
    double phase=NAN;
    int arc=-1;      //(the ambiguity's arc: one per continuous phase track)
    //(the two bands' own observations, for ambiguity resolution: the
    //carrier phases in cycles and the codes in m, NAN where the file has
    //none; and the RINEX attributes they are of, e.g. "C1C" "L1C" "C2W"
    //"L2W", by which the products' OSBs are looked up)
    double l1=NAN,l2=NAN,c1=NAN,c2=NAN;
    char sc1[4]={0,0,0,0},sl1[4]={0,0,0,0},sc2[4]={0,0,0,0},sl2[4]={0,0,0,0};
    bool half_cycle=false;   //(LLI bit 1 on either band: a half-cycle ambiguity)
    bool settling=false;     //(within five minutes of a receiver restart: the codes left out)
};

struct PppEpoch
{
    int week=0;
    double tow=0;
    bool restart=false;      //(RINEX epoch flag 1: the receiver restarted)
    std::vector<PppObs> obs;
};

//(a day's ionosphere-free observations from a RINEX 3 observation file:
//both bands, GPS and QZSS with L1+L2 (or L5 when opts.f2 is L5), Galileo
//with E1+E5a and BeiDou with B1I+B2a when the options' frequencies are
//theirs. The phase arcs restart at the receiver's loss of lock (LLI bit
//0), a gap, or a slip ppp_slips finds (geometry-free and
//Melbourne-Wubbena), and the ones under opts.min_arc_seconds are dropped.)
bool ppp_read_day(const std::string &filename,const PppOpts &opts,
                  std::vector<PppEpoch> &epochs,std::string &err);

//(the block covariance's comparison lengths, s: PppResult's
//cov_blocks_lens and PppArResult's float_cov_blocks_lens are at these)
extern const double ppp_sigma_block_lens[3];

//(the fewest blocks the block covariance is used with alone (cov_xyz,
//sigma_kind 2); with fewer, cov_xyz is the larger, in each of east, north
//and up, of it and the formal one times the residual k (sigma_kind 3), the
//block one beside. The jackknife's variance over B blocks has about B-1
//degrees of freedom: with 7 it comes out under a quarter of the truth (its
//sigma under half) 2.8% of the time and under a ninth 0.2%; with 5 (6
//blocks), 6% and 1%. One block has nothing to leave out: every parameter is
//its alone, so its leave-it-out change is the residuals' gradient, nought at
//the solution, and a session inside one clock hour had a block sigma of 0 mm
//against a real 0.1-0.8 m (8 Dec review). The formal one times k alone is
//1.2-2.1 times too small at 2-7 blocks on test_ppp_ar's days, the larger of
//the two 0.43-0.92 (GNSS_PPP_SIGMA_STUDY))
extern const int ppp_min_sigma_blocks;

struct PppResult
{
    double xyz[3]={0,0,0};          //(m, ECEF: the antenna reference point
                                     //when the receiver antenna was applied)
    double cov_xyz[3][3]={{0}};     //(m^2: the formal covariance (times the
                                     //variance factor), times cov_scale with
                                     //realistic_sigma, or the block one with
                                     //sigma_block: sigma_kind says which)
    //(what cov_xyz is: 0 the formal covariance, 1 the formal one times the
    //residual k (opts.realistic_sigma), 2 the block one (opts.sigma_block), 3
    //the larger, in each of east, north and up, of the block one and the
    //formal one times k (opts.sigma_block with fewer than
    //ppp_min_sigma_blocks blocks; their correlations left out))
    int sigma_kind=0;
    //(the covariances beside it, whichever cov_xyz is: the formal one,
    //sigma0^2 N^-1; the block one (the jackknife over the blocks: each
    //block's leave-it-out change of the solution, PppOpts::sigma_block) at
    //opts.sigma_block's length (an hour's when that is 0), with the number
    //of blocks and those that took the plain sum instead (their
    //leave-it-out system singular); the block one at ppp_sigma_block_lens'
    //30, 60 and 120 minutes, and the plain sum over the blocks (CR1: each
    //block's residuals through the rows of N^-1, without its leverage
    //undone) beside it, for comparison; and the day's mean zenith wet
    //delay's sigma, formal and by blocks (m))
    double cov_formal_xyz[3][3]={{0}};
    double cov_blocks_xyz[3][3]={{0}};
    double cov_blocks_cr1_xyz[3][3]={{0}};
    int n_blocks=0,n_blocks_plain=0;
    double cov_blocks_lens[3][3][3]={{{0}}};
    double cov_blocks_cr1_lens[3][3][3]={{{0}}};
    int n_blocks_lens[3]={0,0,0};
    double wet_sigma_formal=0,wet_sigma_blocks=0;
    double sigma0=1;                //(the variance factor's square root)
    //(k, the final solution's post-fit phase residuals' integrated
    //autocorrelation time in epochs (the median over arcs with 60 or more),
    //at least 1; cov_xyz is the formal covariance times cov_scale when
    //opts.realistic_sigma is on, else cov_scale is 1 and residual_k says
    //what it would be)
    double cov_scale=1;
    double residual_k=1;
    //(the same k to 30, 120 and 480 epochs' lags, for comparison: the
    //sums stop at the first lag whose correlation is under 0.05)
    double residual_k_lags[3]={1,1,1};
    double residual_k0_lags[3]={1,1,1};   //(about zero)
    //(the slip check's account, opts.slip_check: arcs split at post-fit
    //steps, and the float's position and covariance before any split)
    int slips_split=0;
    bool have_unsplit=false;
    double unsplit_xyz[3]={0,0,0};
    double unsplit_cov_xyz[3][3]={{0}};
    double wet=0;                   //(the day's mean zenith wet delay, m)
    double grad_n=0,grad_e=0;       //(the day's mean gradients, m)
    double isb_galileo=0;           //(the day's Galileo clock less GPS's, m)
    double isb_beidou=0;            //(and BeiDou's)
    double isb_qzss=0;              //(and QZSS's: its codes are other signals)
    //(how the position started: the header's approximate position, or, when
    //it has none that can be one (RINEX lets it be 0 0 0, and the LC29H's
    //own daily writer leaves it so until its first fix), a position from the
    //day's codes)
    bool approx_from_codes=false;
    double approx_xyz[3]={0,0,0};
    //(the satellites left out, by name ("G13"): no antenna entry at the
    //time, no calibration of one of their bands, an orbit or clock no
    //satellite has)
    std::vector<std::string> left_out_no_antex,left_out_no_band,left_out_bad_orbit;
    //(arcs begun anew after an attitude window (split_at_turns), and arcs
    //whose phases were left out because their ambiguity made the normal
    //equations singular)
    int turn_splits=0;
    int dropped_arcs=0;
    double rms_code=0,rms_phase=0;  //(the final residuals, m)
    long n_code=0,n_phase=0;        //(used in the final adjustment)
    //(the final adjustment's used observations per system, from
    //weight_system's order: 0 GPS (QZSS with it), 1 Galileo, 2 BeiDou-3.
    //Code and phase each count one, so their sum is n_code+n_phase; the
    //satellites are those of the system with at least one of them)
    long n_obs_sys[3]={0,0,0};
    long n_sats_sys[3]={0,0,0};
    long n_epochs=0,n_arcs=0;       //(arcs in the observations)
    long n_arcs_used=0;             //(arcs with observations in the fit)
    long n_rejected=0;              //(observations left out after the first)
    int iterations=0;
    std::vector<double> wet_t,wet_z;//(the wet knots: absolute GPS s, m)
    //(the day's own weights the last pass used, when empirical_weights is
    //on: sigma (m) per constellation (weight_system's order), code then
    //phase, and elevation bin (10-15, 15-25, 25-35, 35-50, 50-70, 70-90
    //deg): 36 values, 0 where the cell kept the a priori sigma. With
    //empirical_by_elevation off, bin 0 holds the factor on the a priori
    //sigma instead. Empty when the weights are off)
    std::vector<double> weight_cells;
    //(ambiguity resolution's account, when opts.ar.on: with ar.fixed the
    //solution above is the fixed one and the float's is in ar)
    PppArResult ar;
};

//(the ANTEX frequency name a satellite's band is calibrated under: "G01",
//"E05", "C02", and QZSS's own "J01", "J02", "J05"; nullptr for a band
//ANTEX has no name for here)
const char *ppp_antex_band(const SatId &sat,double f);

//(the day's batch adjustment. approx (m, ECEF) starts the position; antex
//may be empty (no antenna corrections); clk may be empty when the SP3 has
//the satellites' clocks; erp (for UT1-UTC and the pole tide) and gpt3 (for
//the troposphere, else UNB3m and Niell) may be null; osb, the products'
//Bias-SINEX file from the clocks' own centre, applies the satellites' code
//biases to the ionosphere-free code, alpha*OSB1 - beta*OSB2 of each band's
//signal (the phase biases are in the float ambiguities' gift), and may be
//null. With opts.ar.on, the code and phase OSBs of each band's own
//attribute, and the ambiguities are fixed where the products allow it)
bool ppp_batch(const std::vector<PppEpoch> &epochs,const Sp3Reader &sp3,
               const RinexClockReader &clk,const AntexReader &antex,
               const ErpReader *erp,const Gpt3Model *gpt3,const SignalBiases *osb,
               const BlqEntry *ocean,const PppOpts &opts,const double approx[3],
               PppResult &result,std::string &err);

//(the codes' own position (m, ECEF): the median of up to 40 single-epoch
//ionosphere-free code fixes on the products' orbits and clocks, what
//ppp_batch starts from when the RINEX header has no position. False when
//too few epochs have four satellites; gnss_ppp's divergence guard compares
//the day's solution with it)
bool ppp_code_position(const std::vector<PppEpoch> &epochs,const Sp3Reader &sp3,const RinexClockReader &clk,
                       const PppOpts &opts,double xyz[3],std::string &err);

}

#endif
