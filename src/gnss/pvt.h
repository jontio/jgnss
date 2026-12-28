#ifndef GNSS_PVT_H
#define GNSS_PVT_H

//Position from GPS and Galileo pseudoranges at one epoch. With both systems
//(and at least 5 satellites with one of each) the Galileo receiver clock is
//its own unknown (the inter-system bias, which is mostly GST-GPS), otherwise
//4 unknowns. The ionosphere is NeQuick G from Galileo's coefficients, else
//Klobuchar (for both systems: E1 = L1), with default coefficients until any
//are decoded. The troposphere is UNB3m with Niell's
//mapping functions. The least squares is weighted by elevation and C/N0, and
//a satellite whose residual is too big is left out (one at a time, the one
//that leaves the others fitting best). With Dopplers there's a velocity too.
//
//The satellite positions, clocks and corrections are also used by the
//navigation filter (nav_filter.h).

#include "ephemeris.h"
#include "nequick.h"
#include "sbas.h"
#include "position_solver.h"
#include "types.h"

#include <string>
#include <vector>

namespace gnss {

struct PvtObs
{
    SatId sat;
    double tsv=0;          //the sv's uncorrected transmission time (GPS TOW for GPS, GST TOW for Galileo, BDT TOW for BeiDou)
    double cn0=NAN;
    double doppler=NAN;    //Hz, positive coming closer (D1C), NAN if none
    double doppler_sigma=NAN;//Hz, NAN for the default (0.2 Hz)
    double elevation_mask=NAN;//degrees: this satellite's, rather than PvtSettings::elevation_mask (the stream receiver's hysteresis)
    //the pseudorange's multipath and noise as measured from its code minus
    //carrier (m^2, smoothing.h CmcMonitor), NAN if it hasn't been, and how
    //many independent looks at it that was (its weight against the model's)
    double mp_var=NAN;
    double mp_dof=0;
    //the raw pseudorange's noise (m^2), from its code minus carrier's change
    //over 2 s (the DLL's) and over 30 s (that and quick multipath)
    //(CmcMonitor::fast_variance, slow_variance), NAN if it hasn't been
    //measured: for the carrier phase filter, which uses the raw code every epoch
    double code_var=NAN,code_var_slow=NAN;
    //for the carrier phase filter (graphic.h): the raw transmission time (not
    //carrier smoothed, NAN for tsv), the carrier phase (cycles, growing with
    //the range as RINEX's L1C) and its continuity: arc is the same number for
    //as long as the carrier phase hasn't jumped (the PLL kept lock and the
    //half cycle is known), -1 if it can't be used
    double tsv_raw=NAN;
    double carrier=NAN;
    long long arc=-1;
    //m: its ionosphere's delay on L1 as measured (from two bands: an
    //LC29H's L1 and L5), used instead of the model's; NAN: the model's
    double iono_measured=NAN;
    //(m^2: that measurement's own variance, NAN if not known: then it's
    //used as it is; known, an LC29H's auto blends it with the model's by
    //their variances, IonoChooser)
    double iono_measured_var=NAN;
};

//An LC29H's auto ionosphere: the best for each satellite at each moment.
//Which broadcast model (Klobuchar, NeQuick G, BDGIM: whichever have
//coefficients) agrees best with the ionosphere measured from the module's
//two bands, over the last minutes: each model's delays less the measured,
//each clock's median off (the module's own delay between its bands, and the
//model's level, which the clock takes), their mean square over the measured
//satellites (weighted by 1/variance), smoothed over tau s. The best is the
//model for every satellite; a measured one's then blended with it by their
//variances, the model's from that mean square less the measurements' own
//(at night a model's often the better; in the day the measured)
struct IonoChooser
{
    double tau=600;          //s, the smoothing
    int min_sats=5;          //measured satellites an epoch for it to count
    double switch_ratio=0.8; //another model takes over below this times the one in use's
    double ms[3]={NAN,NAN,NAN};//smoothed mean squares (m^2): Klobuchar, NeQuick G, BDGIM
    double meas_var=NAN;     //smoothed mean of the measurements' own variances (m^2)
    double t_last=NAN;
    double t_seen[3]={NAN,NAN,NAN};//(when each model last had a mean square)
    int epochs=0,min_epochs=60;//(epochs ranked; one's chosen from min_epochs on)
    int best=-1;             //0 Klobuchar, 1 NeQuick G, 2 BDGIM; -1 none yet (auto's order)
    //(the last epoch's, for saying)
    int n_measured=0,n_model=0;
    double weight=NAN;       //the measured's mean weight in the blend
    void update(const double ms_epoch[3],double var_epoch,double t);
    double model_var() const;//(m^2, the model in use's pattern error; NAN if not known)
    static const char *name(int m);
};

struct PvtSettings
{
    SolverSettings corrections;  //gps_week is the GPS week of the epoch
    double elevation_mask=5;     //degrees, once the position is known
    //seconds from toe an ephemeris can be used for positions: GPS's is
    //fitted over 4 hours centred on its toe, so 2 hours either side (the
    //Octave's, SatPosCalculator's own, is 4). While tracking a newer one
    //comes every 2 hours or sooner (Galileo's every 10 minutes, BeiDou's every
    //hour); only a start from the state finds older ones, and waits for
    //new ones (about 30 s) rather than using them
    double max_age=2*60*60;
    bool weighted=true;          //sigma^2 = 0.3^2 + (0.3/sin el)^2 + 0.5^2*10^((45-C/N0)/10) m^2
    //a satellite whose C/N0 is more than 6 dB under what its elevation
    //should give (its system's satellites' median of C/N0 + 10 dB*(1-sin
    //el)): its direct signal blocked, so its multipath and noise variance is
    //made that much bigger. Off by default: it helps where the weak
    //satellites are reflections (an antenna with buildings or trees about)
    //and hurts where they're just weak
    bool cn0_deficit=false;
    double outlier_threshold=10; //m: a residual bigger than this is an outlier (0 to keep every satellite)
    int max_outliers=2;          //most satellites left out
    //the ionosphere, one model for every satellite: "auto" is BeiDou's BDGIM
    //once its coefficients are decoded, else NeQuick G once there are
    //Galileo coefficients (and nequick is set), else Klobuchar (GPS's, else
    //defaults). "klobuchar", "nequick" (with the default 63.7 sfu until
    //there are coefficients) or "bdgim" (its background model alone until
    //there are coefficients)
    std::string iono_model="auto";
    NeQuickDelays *nequick=nullptr;
    //(an LC29H's auto, from the 14 roof recordings of 3-5 December: instead
    //of the measured values satellite by satellite, the model plus a smooth
    //elevation-only fit of measured less model, for the measured satellites:
    //the per-satellite values carry the L1 code's multipath, which follows
    //the sky and not the ionosphere. On the 10 long recordings after 600 s,
    //0.70 m horizontal and 1.45 m height rms against the measured's 1.24 and
    //1.45, Klobuchar's 1.50 and 1.78)
    bool iono_fit=false;
    //(auto's model order. 0: BDGIM once decoded, else NeQuick G, else
    //Klobuchar (the SDR's). 1 (an LC29H's): NeQuick G with real coefficients,
    //then Klobuchar with real ones, then BDGIM under a day old, then
    //Klobuchar's defaults. The 14 recordings of 3-5 December chose it:
    //NeQuick G best over the 10 long (0.70 m horizontal, 1.50 m height;
    //Klobuchar 1.50 and 1.78), and the 5 December evening pieces' fresh BDGIM
    //the worst. Not a device constant: no number is fitted in it)
    int auto_order=0;
    //(research, off: chooses the model by how well each agrees with the
    //measured and blends each measured one. The roof's code multipath steers
    //its ranking: on long_023207 it takes Klobuchar (1.09 m against NeQuick
    //G's 1.11 by its own measure) and the position loses 0.3 m horizontally
    //and 1 m in height. GNSS_IONO_CHOOSER in the LC29H's receiver brings it
    //back)
    IonoChooser *chooser=nullptr;
    //m: the receiver's own delay on Galileo against GPS, added to
    //-c*(GST-GPS) where that's used as the Galileo clock offset (with both
    //systems but too few satellites to work it out). Real front ends delay
    //BOC(1,1) and BPSK(1) differently (an RSP1A: about 3 m)
    double isb_hardware=0;
    //and on BeiDou B1C, added to -c*(BDT-GPS) as broadcast (B-CNAV1's BGTO);
    //with no BGTO, BeiDou's whole clock offset from GPS's if it's known
    //(learnt this run), else NAN
    double isb_bds_hardware=0;
    double isb_bds_fallback=NAN;
    //m: QZSS's clock offset from GPS's in its pseudoranges (as they put it,
    //m added to the GPS clock): its broadcast clocks' datum (QZSST is steered
    //to GPST, within 6.67 ns (95%), and its GGTO is fixed at 0). On 29
    //November QZSS's satellites were 0.6-1.4 m short of GPS's at six IGS
    //stations in New Zealand, Japan and Korea, different receivers (J02, J03
    //and J07, high and low): about -1.1 m. The filters work it out as an
    //offset of its own (from this to start with); solve_pvt takes it off
    //QZSS's pseudoranges. 0 if not known
    double qzss_offset=0;
    //SBAS corrections to use (sbas.h): the GPS satellites' clocks and orbits
    //it has corrections for, and the ionosphere from its grid for both
    //systems where the grid covers the pierce point
    const SbasCorrections *sbas=nullptr;
};

struct PvtResult
{
    bool ok=false;
    //x[3] is c*(receiver clock - GPS time) in m. A fix with no GPS
    //satellites works out Galileo's or BeiDou's clock and takes off its
    //known offset from GPS's (pvt_known_isbs), if there is one (else it's
    //that system's time). sol.vel too if there were Dopplers
    Solution sol;
    double isb=NAN;          //m: the Galileo clock minus the GPS clock (both systems)
    //m: the BeiDou clock (BDT + 14 s) minus the GPS clock, with BeiDou
    //satellites: worked out (isb_bds_solved) or the known one used
    double isb_bds=NAN;
    bool isb_bds_solved=false;
    double isb_qzss=NAN;     //m: QZSS's clock minus GPS's (PvtSettings::qzss_offset), with QZSS satellites
    //(the filters': each one's standard deviation, m, as the filter has it)
    double isb_sigma=NAN,isb_bds_sigma=NAN,isb_qzss_sigma=NAN;
    int n_gps=0,n_gal=0,n_bds=0;
    double residual_rms=NAN; //m
    std::vector<double> elevation;//degrees, for sol.sats
    std::vector<double> residual; //m, for sol.sats
    std::vector<SatId> excluded;  //left out as outliers
    bool default_iono=false; //the ionosphere is from default Klobuchar coefficients (none decoded yet)
    bool nequick=false;      //the ionosphere is from NeQuick G
    bool bdgim=false;        //the ionosphere is from BeiDou's BDGIM
    int sbas_corrected=0;    //satellites used with SBAS clock and orbit corrections
    std::vector<SatId> sbas_left_out;//GPS satellites SBAS says not to use, left out (pvt_sbas_rules)
    int sbas_iono=0;         //and with the SBAS grid's ionosphere
    std::string why;         //if not ok
};

//Klobuchar coefficients used until the broadcast ones are known (moderate
//solar activity; about half the delay is still better than none)
extern const IonoParams DEFAULT_KLOBUCHAR;

//the Galileo and BeiDou clock offsets from GPS's (m) that are known
//without working them out: -c*(GST-GPS) and -c*(BDT-GPS) as broadcast and
//the receiver's own delays (PvtSettings), NAN if not known
void pvt_known_isbs(const EphemerisStore &store,const PvtSettings &settings,int week,double t_rx,double &isb,double &isb_bds);

//t_rx is the receiver clock's GPS time of week at the epoch. approx (ECEF,
//can be null) is a starting position
PvtResult solve_pvt(const std::vector<PvtObs> &obs,double t_rx,const EphemerisStore &store,const PvtSettings &settings,const double *approx=nullptr);

//---- the pieces, for the navigation filter

//a satellite at an epoch
struct PvtSat
{
    SatId sat;
    bool gal=false;
    bool bds=false;       //BeiDou (its clock offset is its own unknown)
    double S[3]={0,0,0};  //ECEF at transmission (the earth's frame then), m
    double V[3]={0,0,0};  //its velocity, m/s
    double rho=0;         //pseudorange corrected for the satellite clock, m
    double rate=NAN;      //-lambda*Doppler corrected for the satellite clock drift, m/s (NAN: no Doppler)
    double rate_var=NAN;  //its variance, m^2/s^2
    double tsv=0,cn0=NAN;
    double el_mask=NAN;   //PvtObs::elevation_mask
    double mp_var=NAN,mp_dof=0;//PvtObs::mp_var and mp_dof
    double code_var=NAN,code_var_slow=NAN;//PvtObs::code_var, code_var_slow
    double iono_measured=NAN;//PvtObs::iono_measured
    double iono_model=NAN;   //(the model's, where it's measured: pvt_corrections)
    double iono_measured_var=NAN;//PvtObs::iono_measured_var
    bool sbas=false;      //SBAS corrected (clock, orbit, fast correction)
    double sbas_var=NAN;  //its variance (UDRE, m^2)
    bool sbas_iono=false; //the ionosphere is the SBAS grid's
    double sbas_clk=0;    //the SBAS corrections in rho (m: clock and fast correction)
    double sbas_dpos[3]={0,0,0};//and in S (m)
    //for a receiver position (pvt_corrections)
    double iono=0,tropo=0;//m
    double iono_rate=0;   //m/s the ionosphere model's delay is changing at (for the carrier smoothing)
    double el=90,az=0;    //degrees
    double var=1;         //pseudorange variance for the weights, m^2
    double iono_var=0;    //the part of it that's the ionosphere model's error, m^2
    double noise_var=1;   //and the multipath, noise and troposphere (var less the orbit, clock and ionosphere), m^2
    //the least squares
    double w=1;
    double res=0;
    bool use=true;
};

//the satellites with ephemerides (healthy ones) at the epoch
std::vector<PvtSat> pvt_satellites(const std::vector<PvtObs> &obs,double t_rx,const EphemerisStore &store,const PvtSettings &settings);

//elevations, azimuths, ionosphere, troposphere and pseudorange variances
//for a receiver at x (ECEF). default_iono is set if the default Klobuchar
//coefficients were used. t_gps is the GPS time of week (for the troposphere's
//day of the year with gps_week)
//nequick is set if NeQuick G was used, bdgim if BDGIM was. iono_key (if not
//null) is a number that changes when the ionosphere model or its coefficients do
void pvt_corrections(std::vector<PvtSat> &sv,const double x[3],const EphemerisStore &store,const PvtSettings &settings,bool &default_iono,bool *nequick=nullptr,double *iono_key=nullptr,bool *bdgim=nullptr);

//With SBAS corrections (PvtSettings::sbas), GPS satellites it says not to
//use (UDREI 15: it has found them wrong) are left out: which. The others it
//doesn't correct (not monitored, an IODE it hasn't caught up with, a fast
//correction that hasn't come: often, with a weak SBAS satellite) stay, on
//its network time (SbasCorrections::network_time added to their
//pseudoranges, as its clock corrections put the others there: SouthPAN's
//0.0 m, WAAS's about 0.6). Leaving them all out, as DO-229's receivers do,
//cost the mini PC 2 or 3 GPS satellites at a time with SouthPAN's weak signal.
//QZSS's stay as they are: no L1 SBAS corrects them, and their clock offset
//is their own (PvtSettings::qzss_offset)
std::vector<SatId> pvt_sbas_rules(std::vector<PvtSat> &sv,const PvtSettings &settings,double t_rx);

//the satellite position and velocity turned for the earth's rotation while
//the signal travelled to x (if sagnac)
void pvt_rotated(const PvtSat &s,const double x[3],bool sagnac,double S[3],double V[3]);

//---- predicting what a satellite's measurements should be, from a fix (for
//the channels: vector tracking)
struct SatPrediction
{
    double tsv=NAN;         //transmission time (as PvtObs::tsv) at the receiver time
    double doppler=NAN;     //Hz (as PvtObs::doppler, positive coming closer)
    double doppler_rate=NAN;//Hz/s
    double el=NAN,az=NAN;   //degrees
};
//for a receiver at pos (ECEF, m) moving at vel (m/s) whose clock is b m
//ahead of GPS time (Galileo: b+isb) and drifting at d m/s, at receiver time
//t_rx (as solve_pvt). false if there's no (healthy) ephemeris
bool predict_satellite(const SatId &sat,double t_rx,const EphemerisStore &store,const PvtSettings &settings,
                       const double pos[3],const double vel[3],double b,double d,double isb,SatPrediction &out,double isb_bds=0);

}

#endif
