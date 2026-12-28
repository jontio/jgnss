#ifndef GNSS_OCEAN_TIDE_H
#define GNSS_OCEAN_TIDE_H

//Ocean tide loading (IERS Conventions 2010 section 7.1.2): the station
//displacement the weight of the ocean tide causes, from a site's harmonic
//coefficients in Scherneck's BLQ format (the Bos-Scherneck ocean loading
//service; the tables of models such as FES2004, CSR4.0 and TPXO).
//
//A BLQ entry is 11 constituents, in the order M2 S2 N2 K2 K1 O1 P1 Q1 MF MM
//SSA, as three amplitudes (m) and three Greenwich phase lags (degrees,
//positive: the tide lags) for the radial, tangential EW and tangential NS
//displacements. The directions are the file's own: radial positive up,
//tangential EW positive WEST and tangential NS positive SOUTH. ocean_tide()
//converts them to east, north and up.
//
//The evaluation follows the IERS Conventions' HARDISP program: the argument
//of each constituent is the Doodson astronomical argument V(t) of its
//software TDFRPH.F (tau, s, h, p, N' and ps from the Delaunay arguments,
//TT = UTC + 32.184 s + TAI-UTC, the leap seconds of Bulletin C), plus the
//equilibrium tide's phase shift as HARDISP's ADMINT.F makes it: 180 deg for
//the long-period species and 90 for the diurnal, and 180 more where the
//tide-generating potential's amplitude is negative (O1, P1, Q1, MF, MM,
//SSA), which nets to K1 +90, O1 P1 Q1 -90 and 0 for the rest, the IERS
//ARG.f's +-0.25 cycle; and the nodal correction u, with the amplitude
//multiplied by the nodal factor f. The 8 groups of f and u are the standard
//Schureman (1958) / Doodson and Warburg (1941) ones, from the longitude of
//the Moon's ascending node. This is IERS 2010 equation (16).
//
//Simplification, as the design intends: HARDISP expands the 11 BLQ
//constituents to 342 through the tidal admittance, so it also carries the
//minor tides; here the 11 are summed directly. Against HARDISP.F's published
//test cases the two agree to 0.5 mm worst / 0.2 mm rms at Onsala and 3.3 mm
//worst / 1.3 mm rms at Reykjavik over a day (Reykjavik's larger tides carry
//larger omitted minor ones). Until 7 December 2026 six constituents were
//180 degrees out (4.0 and 5.9 mm worst) and gnss_ppp's caller evaluated the
//loading 18 days early (it took the leap seconds off the MJD as days).
//
//Convention: the displacement is added to a station's conventional tide-free
//ITRF position to get where it is at the time. No permanent part is involved
//(the ocean loading has no such part). The BLQ radial direction is taken as
//the WGS84 ellipsoidal up and EW/NS as the local east/north, from the
//station's geodetic latitude and longitude; using geocentric directions
//instead moves the ECEF vector by under 0.2 mm. Nothing applies this
//implicitly: the caller reads the BLQ and decides when to add it (for now
//only a validation caller does).

#include <map>
#include <string>

namespace gnss {

//one station's BLQ coefficients
struct BlqEntry
{
    double amp[3][11]={};    //(m: radial/up, tangential EW/west, tangential NS/south)
    double phase[3][11]={};  //(degrees, Greenwich phase lag, lags positive)
    //(the header's site coordinates when it prints them, as "lon/lat:" does;
    //degrees, degrees, m. informational: ocean_tide() uses its rx argument)
    bool has_position=false;
    double lon=0,lat=0,height=0;
};

//a multi-station BLQ collection. Each station is a line with its name (the
//four-letter lower-case name, or a numeric code), then six numeric lines;
//"$$" lines are comments. A station may also be named only by its
//"$$ name, RADI TANG lon/lat: ..." header line.
class BlqFile
{
public:
    //(read the file; false with err set when it can't be opened or has no
    //station in it. lines that don't fit the format are skipped)
    bool load(const std::string &path,std::string &err);
    //(a station by name, case-insensitive; false when it isn't there)
    bool find(const std::string &name_lowercase,BlqEntry &out) const;
    int size() const {return (int)stations.size();}
private:
    std::map<std::string,BlqEntry> stations;
};

//the ocean tide loading displacement (m, ECEF) at a station: rx is the
//station's position (m, ECEF), the date and seconds_of_day_utc are UTC, and
//blq its BLQ coefficients. disp_ecef is the displacement to add to rx.
//returns false (and disp_ecef all zero) when rx is at the geocentre, where
//there is no local east, north and up
bool ocean_tide(const double rx[3],int year,int month,int day,double seconds_of_day_utc,
                const BlqEntry &blq,double disp_ecef[3]);

//(the same with the time as a Modified Julian Date in UTC: UTC MJD is GPS MJD
//less GPS-UTC's leap seconds in days, mjd_of_gps(week,tow) -
//gps_utc_leap_seconds()/86400.0 (the leap seconds are seconds))
bool ocean_tide(const double rx[3],double mjd_utc,const BlqEntry &blq,double disp_ecef[3]);

}

#endif
