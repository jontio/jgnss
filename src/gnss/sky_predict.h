#ifndef GNSS_SKY_PREDICT_H
#define GNSS_SKY_PREDICT_H

//Which satellites are up and their Doppler, from an approximate position and
//time and the ephemerides (best) or the almanac, for a warm start

#include "almanac.h"
#include "ephemeris.h"
#include "types.h"

#include <string>
#include <vector>

namespace gnss {

struct PredictedSat
{
    SatId sat;
    double elevation=0,azimuth=0;//degrees
    double doppler=0;            //Hz for a still receiver (positive coming closer)
    bool from_ephemeris=false;   //else from the almanac
};

//satellites above elevation_mask (degrees) at GPS week,tow seen from
//rx_ecef, highest first. Unhealthy ones are left out (unless unhealthy_too). Ephemerides are used
//within 4 hours of toe, the almanac within 2 weeks of toa
//(unhealthy_too: with the satellites whose ephemeris says they're unhealthy,
//as the GUI's sky shows them: QZS-7's L1C, then)
std::vector<PredictedSat> predict_sky(const EphemerisStore &eph,const AlmanacStore &alm,int week,double tow,const double rx_ecef[3],double elevation_mask,bool unhealthy_too=false);

//"9 above 5 deg: G07 +2311 E11 -1340 ..."
std::string predicted_sky_str(const std::vector<PredictedSat> &sky,double elevation_mask);

}

#endif
