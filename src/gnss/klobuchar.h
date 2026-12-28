#ifndef GNSS_KLOBUCHAR_H
#define GNSS_KLOBUCHAR_H

namespace gnss {

//L1 ionospheric delay in meters from the broadcast Klobuchar model.
//fi,lambda receiver latitude and longitude (degrees), elev,azimuth of the
//satellite (degrees), tow GPS time of week (s). port of klobuchar.m
double klobuchar(double fi,double lambda,double elev,double azimuth,double tow,const double alfa[4],const double beta[4]);

}

#endif
