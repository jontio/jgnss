#ifndef GNSS_NAV_FILTER_H
#define GNSS_NAV_FILTER_H

//A Kalman filter for the position. The state is the position and velocity
//(ECEF), the receiver clock's bias and drift (m and m/s, against GPS time)
//and the Galileo clock offset (the inter-system bias, m). Each epoch it's
//moved on with a constant velocity model (white noise acceleration, more
//horizontally than vertically, set by NavFilterSettings::dynamics) and
//updated with every satellite's pseudorange (carrier smoothed by the
//stream receiver) and Doppler, with the same satellite positions, clocks,
//ionosphere, troposphere and weights as solve_pvt.
//
//A measurement whose innovation is more than `gate` sigmas is left out (a
//bad satellite: a side peak, a cycle slip, multipath). If most are left out
//for a few epochs in a row, or there's a long gap, the filter starts again
//from a least squares fix. So it does if those left out would make the
//geometry much better (at most every 30 s): a filter started from a few
//satellites with poor geometry can be well out and leave out the ones that
//come later. It starts from one (solve_pvt, with its outlier check) in the
//first place.

#include "pvt.h"

#include <map>
#include <string>

namespace gnss {

struct NavFilterSettings
{
    //white noise acceleration, m^2/s^3, horizontal and vertical
    double accel_h=0.5,accel_v=0.05;
    //receiver clock: random walks of the bias (m^2/s) and the drift (m^2/s^3)
    double clock_bias_q=0.1,clock_drift_q=0.1;
    //Galileo clock offset random walk, m^2/s
    double isb_q=1e-6;
    //innovations over this many sigmas are left out
    double gate=5;
    //start again after this long (s) without an update, or this many epochs
    //in a row with most measurements left out
    double max_gap=5;
    int bad_epochs=3;

    //the acceleration noise for "static" (an antenna that doesn't move),
    //"walk" (the default) or "car". false if the name isn't one of them
    static bool dynamics(const std::string &name,NavFilterSettings &s);
};

class NavFilter
{
public:
    NavFilterSettings settings;

    //one epoch. t_rx is the receiver clock (GPS time of week) as for
    //solve_pvt, t a continuous time in seconds for the steps between epochs
    //(e.g. the sample number / Fs). The first epoch (and any after it starts
    //again) is solve_pvt's least squares fix
    PvtResult update(const std::vector<PvtObs> &obs,double t_rx,double t,const EphemerisStore &store,const PvtSettings &ps,const double *approx=nullptr);

    //the receiver clock was set dt seconds later (its bias moves by c*dt)
    void clock_moved(double dt);

    void reset(){running=false;bad=0;}
    bool is_running() const {return running;}
    int restarts=0;          //times it started again (not counting the first)
    double sigma_east=NAN,sigma_north=NAN,sigma_up=NAN;//m, from the covariance after the last update
    double cov_en=NAN;       //m^2: east's and north's covariance then (NMEA's GST, its error ellipse)

private:
    static const int N=11;   //x y z vx vy vz b d isb isb_bds isb_qzss
    double x[N]={0};
    double P[N][N]={{0}};
    bool running=false;
    bool started_once=false;
    //the ionosphere model the last epoch used: when it changes (the GPS
    //coefficients arrive and replace the defaults, or are updated) every
    //pseudorange's correction jumps, and the filter would take a while to
    //forget the epochs before, so the position and clock are let go
    double iono_key=NAN;
    //each satellite's SBAS corrections at the last epoch (1 clock and orbit,
    //2 ionosphere): a satellite's starting or stopping moves its pseudorange
    //by metres, which the filter would likewise take a while to believe
    std::map<SatId,int> corr_state;
    double t_last=0;
    int bad=0;
    //epochs in a row whose satellites left out would make the geometry much
    //better, and when that last started the filter again (t)
    int poor_geometry=0;
    double last_geometry_start=-1e9;

    PvtResult start(const std::vector<PvtObs> &obs,double t_rx,double t,const EphemerisStore &store,const PvtSettings &ps,const double *approx);
    void predict(double dt);
};

}

#endif
