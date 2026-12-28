#include "geodesy.h"

#include <cmath>

namespace geodesy {

static constexpr double a=6378137.0,f=1/298.257223563,b=a*(1-f);
static constexpr double pi=3.14159265358979323846,rad=pi/180;

//(the receiver's coords.cpp, the same formulas and constants)
static constexpr double e2=f*(2-f);

void lla_to_ecef(double lat,double lon,double h,double &x,double &y,double &z)
{
    lat=lat*rad;
    lon=lon*rad;
    const double N=a/std::sqrt(1-e2*std::sin(lat)*std::sin(lat));
    x=(N+h)*std::cos(lat)*std::cos(lon);
    y=(N+h)*std::cos(lat)*std::sin(lon);
    z=(N*(1-e2)+h)*std::sin(lat);
}

void ecef_to_lla(double x,double y,double z,double &lat,double &lon,double &h)
{
    lon=std::atan2(y,x);
    const double p=std::sqrt(x*x+y*y);
    lat=std::atan2(z,p*(1-e2));
    double N=0;
    for(int k=0;k<10;k++)
    {
        N=a/std::sqrt(1-e2*std::sin(lat)*std::sin(lat));
        h=p/std::cos(lat)-N;
        lat=std::atan2(z,p*(1-e2*N/(N+h)));
    }
    N=a/std::sqrt(1-e2*std::sin(lat)*std::sin(lat));
    h=p/std::cos(lat)-N;
    lat=lat*180/pi;
    lon=lon*180/pi;
}

void ecef_to_enu(double x,double y,double z,double lat0,double lon0,double h0,
                 double &east,double &north,double &up)
{
    double x0=0,y0=0,z0=0;
    lla_to_ecef(lat0,lon0,h0,x0,y0,z0);
    const double dx=x-x0,dy=y-y0,dz=z-z0;
    lat0=lat0*rad;
    lon0=lon0*rad;
    east=-std::sin(lon0)*dx+std::cos(lon0)*dy;
    north=-std::sin(lat0)*std::cos(lon0)*dx-std::sin(lat0)*std::sin(lon0)*dy+std::cos(lat0)*dz;
    up=std::cos(lat0)*std::cos(lon0)*dx+std::cos(lat0)*std::sin(lon0)*dy+std::sin(lat0)*dz;
}

void enu_to_ecef(double east,double north,double up,double lat0,double lon0,double h0,
                 double &x,double &y,double &z)
{
    double x0=0,y0=0,z0=0;
    lla_to_ecef(lat0,lon0,h0,x0,y0,z0);
    lat0=lat0*rad;
    lon0=lon0*rad;
    //(the transpose of ecef_to_enu's rotation)
    x=x0-std::sin(lon0)*east-std::sin(lat0)*std::cos(lon0)*north+std::cos(lat0)*std::cos(lon0)*up;
    y=y0+std::cos(lon0)*east-std::sin(lat0)*std::sin(lon0)*north+std::cos(lat0)*std::sin(lon0)*up;
    z=z0+std::cos(lat0)*north+std::sin(lat0)*up;
}

void inverse(double lat1,double lon1,double lat2,double lon2,double &dist,double &azimuth)
{
    const double L=std::remainder((lon2-lon1)*rad,2*pi);
    const double U1=std::atan((1-f)*std::tan(lat1*rad)),U2=std::atan((1-f)*std::tan(lat2*rad));
    const double sU1=std::sin(U1),cU1=std::cos(U1),sU2=std::sin(U2),cU2=std::cos(U2);
    double lam=L,sl=0,cl=1,ss=0,cs=1,sigma=0,ca2=1,c2sm=0;
    bool converged=false;
    for(int i=0;i<200;i++)
    {
        sl=std::sin(lam);
        cl=std::cos(lam);
        ss=std::hypot(cU2*sl,cU1*sU2-sU1*cU2*cl);
        if(ss==0)
        {
            //(the same place)
            dist=0;
            azimuth=0;
            return;
        }
        cs=sU1*sU2+cU1*cU2*cl;
        sigma=std::atan2(ss,cs);
        const double sa=cU1*cU2*sl/ss;
        ca2=1-sa*sa;
        c2sm=(ca2!=0)?cs-2*sU1*sU2/ca2:0;//(along the equator)
        const double C=f/16*ca2*(4+f*(4-3*ca2));
        const double prev=lam;
        lam=L+(1-C)*f*sa*(sigma+C*ss*(c2sm+C*cs*(-1+2*c2sm*c2sm)));
        if(std::fabs(lam-prev)<1e-12)
        {
            converged=true;
            break;
        }
    }
    if(!converged)
    {
        //(nearly opposite sides of the earth: a sphere's, which is near enough there)
        const double p1=lat1*rad,p2=lat2*rad,dl=(lon2-lon1)*rad;
        const double h=std::pow(std::sin((p2-p1)/2),2)+std::cos(p1)*std::cos(p2)*std::pow(std::sin(dl/2),2);
        dist=2*6371008.8*std::asin(std::sqrt(std::fmin(1.0,h)));
        azimuth=std::fmod(std::atan2(std::sin(dl)*std::cos(p2),std::cos(p1)*std::sin(p2)-std::sin(p1)*std::cos(p2)*std::cos(dl))/rad+360,360);
        return;
    }
    const double u2=ca2*(a*a-b*b)/(b*b);
    const double A=1+u2/16384*(4096+u2*(-768+u2*(320-175*u2)));
    const double B=u2/1024*(256+u2*(-128+u2*(74-47*u2)));
    const double ds=B*ss*(c2sm+B/4*(cs*(-1+2*c2sm*c2sm)-B/6*c2sm*(-3+4*ss*ss)*(-3+4*c2sm*c2sm)));
    dist=b*A*(sigma-ds);
    azimuth=std::fmod(std::atan2(cU2*sl,cU1*sU2-sU1*cU2*cl)/rad+360,360);
}

}
