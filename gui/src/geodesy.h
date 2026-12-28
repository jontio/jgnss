#ifndef GNSS_GUI_GEODESY_H
#define GNSS_GUI_GEODESY_H

//Distances on the ellipsoid (WGS84's; GRS80, NZGD2000's, differs by 0.1 mm
//in its minor axis), for the tape measure and the survey points; and WGS84's
//ECEF conversions (the receiver's coords.h's, copied so the GUI stays its
//own project: same formulas and constants, to the last bit).

namespace geodesy {

//(degrees and metres: the ellipsoid's latitude, longitude and height above it)
void lla_to_ecef(double lat,double lon,double h,double &x,double &y,double &z);
void ecef_to_lla(double x,double y,double z,double &lat,double &lon,double &h);
//(east, north and up at lat0, lon0, h0, from an ECEF difference)
void ecef_to_enu(double x,double y,double z,double lat0,double lon0,double h0,
                 double &east,double &north,double &up);
//(and back: the ECEF position EAST, NORTH and UP from lat0, lon0, h0)
void enu_to_ecef(double east,double north,double up,double lat0,double lon0,double h0,
                 double &x,double &y,double &z);

//from one place to another (degrees): the distance along the ellipsoid, m,
//and the direction it starts in, degrees from north. Vincenty's inverse
//(to 0.1 mm), or a sphere's for places nearly opposite each other, where
//it doesn't converge
void inverse(double lat1,double lon1,double lat2,double lon2,double &dist,double &azimuth);

}

#endif
