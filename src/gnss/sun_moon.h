#ifndef GNSS_SUN_MOON_H
#define GNSS_SUN_MOON_H

//Low-precision Sun and Moon positions for the tide models (and anything else
//that needs a direction to them, such as a satellite's nominal attitude)

namespace gnss {

//GPS-UTC in seconds (the leap seconds since GPS time began: 18 from
//2017-01-01) at a GPS time given as a Modified Julian Date (mjd_of_gps() in
//bdgim.h). the table ends at the last leap second announced, 2017-01-01
int gps_utc_leap_seconds(double mjd_gps);

//Sun's and Moon's positions in ECEF (m) at a GPS time given as a Modified
//Julian Date (mjd_of_gps(week,tow)). Montenbruck and Gill's series (Satellite
//Orbits 2000, 3.3.2: mean J2000 ecliptic, TT = GPS time + 51.184 s), IAU 1976
//precession to the mean equator and equinox of date, then the Earth's rotation
//by IAU 1982 GMST from UT1 = GPS time - leap seconds + ut1_utc. ut1_utc (s) is
//the ERP's UT1-UTC (0 when there isn't one costs at most 0.9 s of rotation,
//7e-5 rad). left out as below the series' own accuracy: nutation (8e-5 rad)
//and polar motion (2e-6 rad, so it isn't an input). checked in test_gnss.cpp
//(test_ppp_tides) against the DE positions in DEHANTTIDEINEL's test cases:
//direction to 0.05 deg and range to 0.1% for both. those test-case positions
//are in fact inertial, not ECEF as their header says (their longitudes are
//right ascensions), so the check rotates them into ECEF by GMST first
void sun_moon_ecef(double mjd_gps,double ut1_utc,double sun[3],double moon[3]);

}

#endif
