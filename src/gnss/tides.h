#ifndef GNSS_TIDES_H
#define GNSS_TIDES_H

//Station displacements by tides, to add to a station's ITRF position to get
//where it is at the time (IERS Conventions 2010 chapter 7). metres, ECEF.
//ocean loading is still to come

namespace gnss {

//solid Earth tide (IERS Conventions 2010 section 7.1.1, as the IERS software
//DEHANTTIDEINEL computes it): step 1, the degree 2 and 3 in-phase terms with
//the latitude dependence of h2 and l2, the out-of-phase diurnal and
//semidiurnal terms and the l^(1) terms; step 2, the frequency-dependent
//corrections of 31 diurnal and 5 long-period tides.
//rx station (m, ECEF), sun and moon (m, ECEF, as sun_moon_ecef gives them),
//mjd_gps the GPS time as a Modified Julian Date (mjd_of_gps(week,tow)); UTC
//(for step 2's hour angle) is GPS time less gps_utc_leap_seconds().
//CONVENTION: the permanent part is NOT taken out (DEHANTTIDEINEL's step 3 is
//left out), which is the IGS's and ITRF's "conventional tide free" system:
//the position this displacement is added to is in the same frame as the IGS
//products and ITRF2020. permanent_tide() gives that part (about -12 cm up at
//the poles, +6 cm at the equator; -5 mm up and +2.4 cm north at 37 S)
void solid_earth_tide(const double rx[3],const double sun[3],const double moon[3],double mjd_gps,double disp[3]);

//the permanent (time average) part of solid_earth_tide's displacement at rx
//(DEHANTTIDEINEL's commented-out step 3; IERS 2010 eq 7.14a,b): about -12 cm
//up at the poles and +6 cm at the equator, and +2.4 cm north and -5 mm up at
//37 S. a "mean tide" position is the conventional tide-free one plus this
void permanent_tide(const double rx[3],double disp[3]);

//pole tide (IERS Conventions 2010 section 7.1.4, eq 7.26) with the 2018
//update's secular mean pole xs=55.0+1.677(t-2000), ys=320.5+3.460(t-2000) mas
//(t in years; mjd in any time scale). xp_arcsec,yp_arcsec the pole's position
//(arcseconds) from the ERP at the time. up to 25 mm up and 7 mm across.
//disp in ECEF; enu (if given) east, north and up (m) at rx's geocentric
//latitude and longitude
void pole_tide(const double rx[3],double mjd,double xp_arcsec,double yp_arcsec,double disp[3],double enu[3]=nullptr);

}

#endif
