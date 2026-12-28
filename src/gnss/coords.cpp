#include "coords.h"
#include "octave_compat.h"
#include "types.h"

#include <cmath>

namespace gnss {

static const double WGS84_A=6378137;
static const double WGS84_F=1/298.257223563;
static const double WGS84_E2=WGS84_F*(2-WGS84_F);

void lla_to_ecef(double lat,double lon,double h,double &x,double &y,double &z)
{
    lat=lat*PI/180;
    lon=lon*PI/180;
    double N=WGS84_A/std::sqrt(1-WGS84_E2*std::sin(lat)*std::sin(lat));
    x=(N+h)*std::cos(lat)*std::cos(lon);
    y=(N+h)*std::cos(lat)*std::sin(lon);
    z=(N*(1-WGS84_E2)+h)*std::sin(lat);
}

void ecef_to_lla(double x,double y,double z,double &lat,double &lon,double &h)
{
    lon=std::atan2(y,x);
    double p=std::sqrt(x*x+y*y);
    lat=std::atan2(z,p*(1-WGS84_E2));
    double N;
    for(int k=0;k<10;k++)
    {
        N=WGS84_A/std::sqrt(1-WGS84_E2*std::sin(lat)*std::sin(lat));
        h=p/std::cos(lat)-N;
        lat=std::atan2(z,p*(1-WGS84_E2*N/(N+h)));
    }
    N=WGS84_A/std::sqrt(1-WGS84_E2*std::sin(lat)*std::sin(lat));
    h=p/std::cos(lat)-N;
    lat=lat*180/PI;
    lon=lon*180/PI;
}

void ecef_to_enu(double x,double y,double z,double lat0,double lon0,double h0,double &east,double &north,double &up)
{
    double x0,y0,z0;
    lla_to_ecef(lat0,lon0,h0,x0,y0,z0);
    double dx=x-x0;
    double dy=y-y0;
    double dz=z-z0;
    lat0=lat0*PI/180;
    lon0=lon0*PI/180;
    east=-std::sin(lon0)*dx+std::cos(lon0)*dy;
    north=-std::sin(lat0)*std::cos(lon0)*dx-std::sin(lat0)*std::sin(lon0)*dy+std::cos(lat0)*dz;
    up=std::cos(lat0)*std::cos(lon0)*dx+std::cos(lat0)*std::sin(lon0)*dy+std::sin(lat0)*dz;
}

void ecef_to_aer(double x,double y,double z,double lat0,double lon0,double h0,double &azimuth,double &elev,double &range)
{
    double east,north,up;
    ecef_to_enu(x,y,z,lat0,lon0,h0,east,north,up);
    range=std::sqrt(east*east+north*north+up*up);
    elev=std::asin(up/range)*180/PI;
    azimuth=octave_mod(std::atan2(east,north)*180/PI,360);
}

}
