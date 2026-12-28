#include "klobuchar.h"
#include "octave_compat.h"
#include "types.h"

#include <algorithm>
#include <cmath>

namespace gnss {

double klobuchar(double fi,double lambda,double elev,double azimuth,double tow,const double alfa[4],const double beta[4])
{
    const double c=2.99792458e8;

    //everything in semicircles as per IS-GPS-200 20.3.3.5.2.5
    double phi_u=fi/180;
    double lambda_u=lambda/180;
    double E=elev/180;
    double A=azimuth*PI/180;

    //earth centred angle
    double psi=0.0137/(E+0.11)-0.022;

    //latitude of the ionospheric pierce point
    double phi_i=phi_u+psi*std::cos(A);
    phi_i=std::min(std::max(phi_i,-0.416),0.416);

    //longitude of the ionospheric pierce point
    double lambda_i=lambda_u+psi*std::sin(A)/std::cos(phi_i*PI);

    //geomagnetic latitude of the pierce point
    double phi_m=phi_i+0.064*std::cos((lambda_i-1.617)*PI);

    //local time at the pierce point
    double t=4.32e4*lambda_i+tow;
    t=octave_mod(t,86400);

    //obliquity factor
    double F=1+16*std::pow(0.53-E,3);

    //period and amplitude of the cosine
    double PER=0,AMP=0;
    for(int n=0;n<4;n++)
    {
        PER+=beta[n]*std::pow(phi_m,n);
        AMP+=alfa[n]*std::pow(phi_m,n);
    }
    if(PER<72000)PER=72000;
    if(AMP<0)AMP=0;

    double x=2*PI*(t-50400)/PER;
    double T_iono;
    if(std::abs(x)<1.57)T_iono=F*(5e-9+AMP*(1-x*x/2+std::pow(x,4)/24));
    else T_iono=F*5e-9;

    return c*T_iono;
}

}
