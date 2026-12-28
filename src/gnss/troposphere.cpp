#include "troposphere.h"
#include "types.h"

#include <algorithm>
#include <cmath>

namespace gnss {

void tropo_zenith_standard(double lat_deg,double h_m,double &zhd,double &zwd)
{
    //the standard atmosphere only goes so far: clamp rather than give nonsense
    double h=std::max(-500.0,std::min(h_m,10000.0));
    double pressure=1013.25*std::pow(1.0-2.2557e-5*h,5.2568);   //hPa
    double temp=15.0-6.5e-3*h+273.16;                            //K
    double humidity=0.7;
    double e=6.108*humidity*std::exp((17.15*temp-4684.0)/(temp-38.45));//water vapour pressure, hPa
    double lat=lat_deg*PI/180;
    zhd=0.0022768*pressure/(1.0-0.00266*std::cos(2*lat)-0.00028*h/1000);
    zwd=0.002277*(1255.0/temp+0.05)*e;
}

double tropo_delay(double lat_deg,double h_m,double elevation_deg)
{
    if(elevation_deg<=0)return 0;
    double zhd,zwd;
    tropo_zenith_standard(lat_deg,h_m,zhd,zwd);
    double s=std::sin(elevation_deg*PI/180);
    return (zhd+zwd)*1.001/std::sqrt(0.002001+s*s);
}

double chao_dry_mapping(double elevation_deg)
{
    double e=std::max(elevation_deg,1.0)*PI/180;
    return 1.0/(std::sin(e)+0.00143/(std::tan(e)+0.0445));
}

double chao_wet_mapping(double elevation_deg)
{
    double e=std::max(elevation_deg,1.0)*PI/180;
    return 1.0/(std::sin(e)+0.00035/(std::tan(e)+0.017));
}

}

namespace gnss {

//latitude (degrees, 15..75 every 15) interpolation of a row of 5
static double interp_lat(const double row[5],double lat_deg)
{
    double a=std::abs(lat_deg);
    if(a<=15)return row[0];
    if(a>=75)return row[4];
    int i=(int)((a-15)/15);
    double f=(a-15-15*i)/15;
    return row[i]+(row[i+1]-row[i])*f;
}

//cos of the season: day 28 is the middle of winter in the north, and the
//south is half a year on
static double season(double lat_deg,double doy)
{
    double y=(doy-28)/365.25+((lat_deg<0)?0.5:0);
    return std::cos(2*PI*y);
}

void tropo_zenith_unb3m(double lat_deg,double h_m,double doy,double &zhd,double &zwd)
{
    //averages and seasonal amplitudes at 15, 30, 45, 60 and 75 degrees
    static const double P_avg[5]={1013.25,1017.25,1015.75,1011.75,1013.00};//hPa
    static const double T_avg[5]={299.65,294.15,283.15,272.15,263.65};    //K
    static const double RH_avg[5]={75.0,80.0,76.0,77.5,82.5};             //%
    static const double B_avg[5]={6.30e-3,6.05e-3,5.58e-3,5.39e-3,4.53e-3};//K/m
    static const double L_avg[5]={2.77,3.15,2.57,1.81,1.55};
    static const double P_amp[5]={0.00,-3.75,-2.25,-1.75,-0.50};
    static const double T_amp[5]={0.00,7.00,11.00,15.00,14.50};
    static const double RH_amp[5]={0.0,0.0,-1.0,-2.5,2.5};
    static const double B_amp[5]={0.00e-3,0.25e-3,0.32e-3,0.81e-3,0.62e-3};
    static const double L_amp[5]={0.00,0.33,0.46,0.74,0.30};
    const double k1=77.604,k2=16.6,k3=377600;//K/hPa, K/hPa, K^2/hPa
    const double Rd=287.054,g=9.80665;

    const double cs=season(lat_deg,doy);
    const double P0=interp_lat(P_avg,lat_deg)-interp_lat(P_amp,lat_deg)*cs;
    const double T0=interp_lat(T_avg,lat_deg)-interp_lat(T_amp,lat_deg)*cs;
    const double RH=interp_lat(RH_avg,lat_deg)-interp_lat(RH_amp,lat_deg)*cs;
    const double beta=interp_lat(B_avg,lat_deg)-interp_lat(B_amp,lat_deg)*cs;
    const double lambda=interp_lat(L_avg,lat_deg)-interp_lat(L_amp,lat_deg)*cs;

    //water vapour pressure at sea level from the humidity
    double es=0.01*std::exp(1.2378847e-5*T0*T0-1.9121316e-2*T0+33.93711047-6.3431645e3/T0);
    double fw=1.00062+3.14e-6*P0+5.6e-7*(T0-273.15)*(T0-273.15);
    double e0=RH/100*es*fw;

    //up to the height
    double h=std::max(-500.0,std::min(h_m,10000.0));
    double T=T0-beta*h;
    double ep=g/(Rd*beta);
    double P=P0*std::pow(T/T0,ep);
    double e=e0*std::pow(T/T0,ep*(lambda+1));

    double lat=lat_deg*PI/180;
    double gm=9.784*(1-2.66e-3*std::cos(2*lat)-2.8e-7*h);
    zhd=1e-6*k1*Rd*P/gm;
    double Tm=T*(1-beta*Rd/(gm*(lambda+1)));
    zwd=1e-6*(Tm*k2+k3)*Rd/(gm*(lambda+1)-beta*Rd)*e/T;
}

//continued fraction form
static double marini(double sin_el,double a,double b,double c)
{
    return (1+a/(1+b/(1+c)))/(sin_el+a/(sin_el+b/(sin_el+c)));
}

void niell_mapping(double lat_deg,double h_m,double doy,double elevation_deg,double &mh,double &mw)
{
    //hydrostatic averages (a,b,c) and amplitudes, then wet, at 15..75 degrees
    static const double ha[5]={1.2769934e-3,1.2683230e-3,1.2465397e-3,1.2196049e-3,1.2045996e-3};
    static const double hb[5]={2.9153695e-3,2.9152299e-3,2.9288445e-3,2.9022565e-3,2.9024912e-3};
    static const double hc[5]={62.610505e-3,62.837393e-3,63.721774e-3,63.824265e-3,64.258455e-3};
    static const double ha_amp[5]={0.0,1.2709626e-5,2.6523662e-5,3.4000452e-5,4.1202191e-5};
    static const double hb_amp[5]={0.0,2.1414979e-5,3.0160779e-5,7.2562722e-5,11.723375e-5};
    static const double hc_amp[5]={0.0,9.0128400e-5,4.3497037e-5,84.795348e-5,170.37206e-5};
    static const double wa[5]={5.8021897e-4,5.6794847e-4,5.8118019e-4,5.9727542e-4,6.1641693e-4};
    static const double wb[5]={1.4275268e-3,1.5138625e-3,1.4572752e-3,1.5007428e-3,1.7599082e-3};
    static const double wc[5]={4.3472961e-2,4.6729510e-2,4.3908931e-2,4.4626982e-2,5.4736038e-2};
    const double a_ht=2.53e-5,b_ht=5.49e-3,c_ht=1.14e-3;

    double el=std::max(elevation_deg,1.0)*PI/180;
    double s=std::sin(el);
    double cs=season(lat_deg,doy);
    double a=interp_lat(ha,lat_deg)-interp_lat(ha_amp,lat_deg)*cs;
    double b=interp_lat(hb,lat_deg)-interp_lat(hb_amp,lat_deg)*cs;
    double c=interp_lat(hc,lat_deg)-interp_lat(hc_amp,lat_deg)*cs;
    //the height correction is for the hydrostatic part, height in km
    double h_km=std::max(h_m,0.0)/1000;
    mh=marini(s,a,b,c)+(1/s-marini(s,a_ht,b_ht,c_ht))*h_km;
    mw=marini(s,interp_lat(wa,lat_deg),interp_lat(wb,lat_deg),interp_lat(wc,lat_deg));
}

double tropo_delay_unb3m(double lat_deg,double h_m,double doy,double elevation_deg)
{
    if(elevation_deg<=0)return 0;
    double zhd,zwd,mh,mw;
    tropo_zenith_unb3m(lat_deg,h_m,doy,zhd,zwd);
    niell_mapping(lat_deg,h_m,doy,elevation_deg,mh,mw);
    return zhd*mh+zwd*mw;
}

}
