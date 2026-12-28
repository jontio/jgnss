#ifndef GNSS_BDGIM_H
#define GNSS_BDGIM_H

//BeiDou's global broadcast ionospheric delay correction model (BDGIM),
//BDS-SIS-ICD-B1C-1.0 7.8, the single frequency model of B1C (B-CNAV1 page
//type 1). The vertical TEC at the pierce point of a single layer 400 km up
//is a spherical harmonic expansion in a solar-fixed geomagnetic frame: 9
//broadcast coefficients (degrees 0..2) on top of a background (17 terms of
//degrees 3..5) whose coefficients are fixed periodic functions of the time
//(ICD Table 7-12: periods from 8 hours to the 11 year solar cycle).

namespace gnss {

//the slant delay (m) on frequency freq (Hz) for a receiver at lat, lon
//(degrees) and a satellite at elevation el and azimuth az (degrees), at
//mjd (Modified Julian Date in days: GPS time, BDT or UTC, the seconds
//between them don't matter). alpha: the 9 broadcast coefficients (TECu).
//vtec (if not null): the vertical TEC at the pierce point (TECu). A
//negative vertical TEC (the expansion can dip under 0 at night) is taken as 0
double bdgim_delay(const double alpha[9],double mjd,double lat,double lon,double el,double az,double freq,double *vtec=nullptr);

//the pierce point (degrees) for the same, in geographic coordinates
void bdgim_pierce_point(double lat,double lon,double el,double az,double &ipp_lat,double &ipp_lon);

//Modified Julian Date of a GPS week and time of week
inline double mjd_of_gps(int gps_week,double tow){return 44244.0+7.0*gps_week+tow/86400.0;}

}

#endif
