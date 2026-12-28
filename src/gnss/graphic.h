#ifndef GNSS_GRAPHIC_H
#define GNSS_GRAPHIC_H

//Positions from the carrier phase as well as the code: single frequency
//precise point positioning, with the broadcast orbits and clocks. The
//ionosphere delays the code by I and advances the carrier phase by I, so
//their average (GRAPHIC, Yunck 1993) has no ionosphere at all, and half the
//code's noise and multipath, but an unknown constant per satellite (half
//the carrier's unknown whole cycles, as a float) that lasts as long as its
//carrier phase is continuous. Here each satellite's code and carrier are
//used separately, with its ionosphere as a state: the model's delay plus an
//error that starts at the model's uncertainty and wanders. That's the same
//as using the code and GRAPHIC together with the code's ionosphere held
//to the model, loosely. At first the positions are much like the code's
//(with the ionosphere model's errors); as the satellites move across the
//sky their constants are worked out from the changing geometry and the
//ionosphere's errors drop out.
//
//The state: position, velocity, the receiver clock's bias and drift, the
//Galileo clock offset, the carrier's clock against the code's (its offset
//and rate: an SDR's LO needn't be exactly where its sample clock puts it),
//and for each satellite its carrier's constant and its ionosphere's error.
//
//Cycle slips. An arc (PvtObs::arc) ends when the channel loses lock or the
//half cycle isn't known. Within one, every epoch the change in each
//satellite's carrier phase since the last is checked against the change in
//its range, with the receiver's movement and clock change fitted to them
//all (what's left is millimetres, and a half cycle is 95 mm). A carrier that
//jumped by a whole number of half cycles is mended; any other jump starts a
//new arc, whose constant is quickly worked out again from the satellite's
//ionosphere state, which carries on. A carrier phase far from the filter's
//prediction starts a new arc too.

#include "nav_filter.h"
#include "pvt.h"

#include <map>
#include <vector>

namespace gnss {

struct GraphicSettings
{
    //the raw code's errors (the DLL's noise, multipath) last about this long
    //(s): each epoch's code is weighted as its share of one look this long
    double code_corr=10;
    //each satellite's code multipath as a state of its own (a Gauss-Markov
    //process: the model's multipath, PvtSat::noise_var less the DLL's noise,
    //decorrelating over mp_tau s), so a carrier's constant isn't pulled to
    //what the multipath was when it started: code_corr is then the DLL
    //noise's alone. Slow multipath of metres (periods of minutes, as a
    //static antenna sees) otherwise made the fix several times worse than
    //the code filter's (tests/test_gnss.cpp test_graphic_multipath)
    bool mp_states=true;
    double mp_tau=300;
    double mp_code_corr=2;
    //and the code's errors that last longer, but not as long as the
    //multipath state's (a reflection fading in and out every half minute: G03
    //on the mini PC, 36 to 23 dB-Hz and back, its code minus carrier moving 2.6 m
    //over 2 s, 6.7 m over 10 s, 12 m over 60 s): what more its code minus
    //carrier moves over 30 s than over 2 s (PvtSat::code_var_slow less
    //code_var) is weighted as one look this long (s). Over an hour at the mini PC
    //60 s did better than 30 (horizontally 1.84 m 95% against 2.11)
    double slow_code_corr=60;
    //the carrier phase's noise, m (at 45 dB-Hz, more below)
    double carrier_sigma=0.003;
    //each satellite's ionosphere error: its prior sigma is the model's
    //(PvtSat::iono_var), at least iono_frac of the model's delay, and it
    //wanders by iono_q (m^2/s)
    double iono_frac=0.5;
    double iono_q=1e-3;
    //the carriers' constants wander by this (m^2/s, ~0 is constant)
    double ambiguity_q=1e-9;
    //the carrier's clock against the code's: offset (m^2/s) and rate (m^2/s^3) random walks
    double carrier_clock_q=1e-6;
    double carrier_rate_q=1e-10;
    //a carrier phase change this far (m) from the others' fit is a cycle slip
    double slip_threshold=0.03;
    //a satellite's states are dropped after it's been missing this long (s)
    double sat_timeout=60;
    //a pseudorange this far (m) from the prediction is left out altogether
    //(a wrong transmission time: its satellite position is wrong too)
    double gross=1000;
};

class GraphicFilter
{
public:
    NavFilterSettings settings;//dynamics, clock, the code's gate and when to start again: as the navigation filter
    GraphicSettings carrier;
    //m/s: the carrier phase's clock rate against the code's to start from:
    //minus the stream receiver's code minus carrier rate for its raw carrier
    //phase, 0 for an obs file's L1C (which has it taken out)
    double carrier_rate=0;

    //one epoch (as NavFilter::update), with PvtObs::tsv_raw, carrier and arc
    //(the code is the raw one; tsv, carrier smoothed, is only for the least
    //squares fix it starts from)
    PvtResult update(const std::vector<PvtObs> &obs,double t_rx,double t,const EphemerisStore &store,const PvtSettings &ps,const double *approx=nullptr);

    //the receiver clock was set dt seconds later (its bias moves by c*dt; the carrier phase doesn't)
    void clock_moved(double dt);

    void reset();
    bool is_running() const {return running;}
    int restarts=0;
    double sigma_east=NAN,sigma_north=NAN,sigma_up=NAN;//m, from the covariance after the last update

    //what it's done
    struct Counts
    {
        long long arcs=0;        //carrier arcs started
        long long mended=0;      //cycle slips mended (whole half cycles)
        long long slips=0;       //slips that started a new arc
        long long gated=0;       //carriers too far from the prediction (new arc)
        long long unchecked=0;   //epochs with too few satellites to check for slips
    } counts;
    int carriers=0;              //satellites whose carrier phase was used in the last update
    double carrier_rms=NAN;      //m, their residuals
    double carrier_rate_now() const {return running?x[10]:NAN;}

private:
    static const int NC=13;   //x y z vx vy vz b d isb, carrier clock offset and rate, BeiDou's clock offset, QZSS's
    int n=0;
    std::vector<double> x,P;
    double &p(int i,int j){return P[(size_t)i*n+j];}
    struct Sat
    {
        int idx=-1;              //its states: idx the carrier's constant, idx+1 the ionosphere error, idx+2 the code's multipath
        double mp_var=1;         //the multipath state's steady variance (m^2)
        long long arc=-1;        //the arc its constant is for (-1 none)
        double t_seen=0;
        //the last epoch, for the slip check and the model's jumps
        bool have_last=false;
        long long last_arc=-1;
        double last_t=0;
        double last_Lc=0;        //m: carrier phase with the satellite clock taken out
        double last_R=0;         //m: range from the filter's position then
        double last_T=0,last_I=0,last_I_rate=0;
        double last_sbas_clk=0,last_sbas_dpos[3]={0,0,0};
        long long epochs=0;      //in this arc
    };
    std::map<SatId,Sat> sats;
    bool running=false;
    bool started_once=false;
    double t_last=0;
    double t_prev=NAN;       //the last epoch measured (for the slip check)
    double epoch_dt=1;       //s between the last two epochs
    bool want_restart=false;
    int bad=0;

    PvtResult start(const std::vector<PvtObs> &obs,double t_rx,double t,const EphemerisStore &store,const PvtSettings &ps,const double *approx);
    void predict(double dt);
    PvtResult measure(const std::vector<PvtObs> &obs,double t_rx,double t,double dt,const EphemerisStore &store,const PvtSettings &ps);
    int add_states(int k,const double *var);
    void remove_states(int idx,int k);
    void restart_arc(int idx,double value,double var);
};

}

#endif
