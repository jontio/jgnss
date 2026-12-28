#include "geoid.h"

#include <cmath>

namespace gnss {

extern const short EGM96_CM[361][720];

//(cubic convolution, a=-1/2: the weights of the points at -1, 0, 1, 2 for a
//point t of the way from 0 to 1)
static void weights(double t,double w[4])
{
    const double t2=t*t,t3=t2*t;
    w[0]=0.5*(-t+2*t2-t3);
    w[1]=0.5*(2-5*t2+3*t3);
    w[2]=0.5*(t+4*t2-3*t3);
    w[3]=0.5*(-t2+t3);
}

double geoid_height_egm96(double lat,double lon)
{
    if(!std::isfinite(lat)||!std::isfinite(lon))return 0;
    if(lat>90)lat=90;
    if(lat<-90)lat=-90;
    lon=std::fmod(lon,360.0);
    if(lon<0)lon+=360;
    const double y=(90-lat)*2,x=lon*2;//(rows from 90N, 2 a degree)
    int iy=(int)std::floor(y),ix=(int)std::floor(x);
    if(iy>359)iy=359;
    double wy[4],wx[4];
    weights(y-iy,wy);
    weights(x-ix,wx);
    double h=0;
    for(int a=0;a<4;a++)
    {
        int r=iy-1+a,shift=0;
        //(past a pole is the other side of it, 180 degrees round)
        if(r<0)
        {
            r=-r;
            shift=360;
        }
        if(r>360)
        {
            r=720-r;
            shift=360;
        }
        double row=0;
        for(int b=0;b<4;b++)row+=wx[b]*EGM96_CM[r][(ix-1+b+shift+720)%720];
        h+=wy[a]*row;
    }
    return h/100;
}

}
