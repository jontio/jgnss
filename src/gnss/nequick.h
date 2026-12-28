#ifndef GNSS_NEQUICK_H
#define GNSS_NEQUICK_H

//NeQuick G: the ionospheric correction for Galileo single frequency users,
//from the European GNSS (Galileo) Open Service "Ionospheric Correction
//Algorithm for Galileo Single Frequency Users", Issue 1.2, September 2016.
//
//The three coefficients Galileo broadcasts (ai0, ai1, ai2, I/NAV word type 5)
//give the Effective Ionisation Level (a solar flux) at the receiver's MODIP
//(modified dip latitude). That drives NeQuick, a model of the electron
//density in 3D (E, F1 and F2 layers from the ITU-R maps of foF2 and
//M(3000)F2 for the month, the time of day and where), which is integrated
//along the signal's path (Gauss-Kronrod) to the slant total electron content.
//It's meant to correct 70% or more of the ionospheric delay, against
//Klobuchar's 50% or so, and works for GPS L1 too.

#include "types.h"

#include <map>

namespace gnss {

struct NeQuickInput
{
    double ai[3]={0,0,0};  //broadcast coefficients (all 0: the default 63.7 sfu is used)
    int month=1;           //1..12
    double ut=0;           //UT hours, 0..24
    double rx_lat=0,rx_lon=0,rx_h=0;   //receiver: geodetic degrees, ellipsoidal height in m
    double sat_lat=0,sat_lon=0,sat_h=0;//satellite
};

//slant total electron content along the ray, TECU (1e16 electrons/m^2).
//NAN if the ray is below the earth
double nequick_stec(const NeQuickInput &in);

//modified dip latitude (degrees) from the MODIP grid
double nequick_modip(double lat_deg,double lon_deg);

//the effective ionisation level (sfu) at the receiver
double nequick_az(const double ai[3],double modip_deg);

//ionospheric code delay (m) of a slant TEC (TECU) at a frequency (Hz)
inline double stec_to_delay_m(double stec_tecu,double freq_hz){return 40.3e16*stec_tecu/(freq_hz*freq_hz);}

//NeQuick G delays on L1/E1 for one receiver, worked out for each satellite
//every `interval` seconds (the ICA document suggests 30 s for static and
//walking users: the ionosphere changes slowly) and again when the receiver
//moves more than about a km or the coefficients change. A ray takes about
//0.2 ms. With the satellite's velocity a second ray rate_step seconds on gives
//the delay's rate of change, and the delay in between is moved on at it
//rather than staying put for the interval (a step of a few cm every 30 s,
//which the carrier smoothing would turn into a sawtooth)
class NeQuickDelays
{
public:
    double interval=30;
    double rate_step=10;
    //sat_ecef (m) seen from rx_lla (degrees, degrees, m) at GPS week and time
    //of week. With sat_vel (m/s, ECEF) the rate (m/s) too
    double delay(const SatId &sat,const double ai[3],int week,double tow,const double rx_lla[3],const double sat_ecef[3],
                 const double sat_vel[3]=nullptr,double *rate=nullptr);
    int rays=0;//worked out so far
private:
    struct Entry
    {
        double t=0;
        double rx[3]={0,0,0};
        double ai[3]={0,0,0};
        double d=0;
        double rate=0;
        bool have_rate=false;
    };
    std::map<SatId,Entry> cache;
};

}

#endif
