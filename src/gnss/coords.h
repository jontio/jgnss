#ifndef GNSS_COORDS_H
#define GNSS_COORDS_H

namespace gnss {

//WGS84 conversions. ports of lla_to_ecef.m, ecef_to_lla.m, ecef_to_enu.m and
//ecef_to_aer.m. angles in degrees, distances in meters
void lla_to_ecef(double lat,double lon,double h,double &x,double &y,double &z);
void ecef_to_lla(double x,double y,double z,double &lat,double &lon,double &h);
void ecef_to_enu(double x,double y,double z,double lat0,double lon0,double h0,double &east,double &north,double &up);
void ecef_to_aer(double x,double y,double z,double lat0,double lon0,double h0,double &azimuth,double &elev,double &range);

}

#endif
