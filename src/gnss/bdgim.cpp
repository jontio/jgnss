#include "bdgim.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace gnss {

namespace {

const double PI_ICD=3.1415926535898;
const double RE=6378.0,HION=400.0;     //km
const double PHI_M=80.27*PI_ICD/180;   //the north magnetic pole
const double LAMBDA_M=-72.58*PI_ICD/180;

struct Nm
{
    int n,m;
};
//ICD Table 7-11 (the broadcast terms) and Table 7-12's columns (the background)
const Nm BROADCAST[9]={{0,0},{1,0},{1,1},{1,-1},{2,0},{2,1},{2,-1},{2,2},{2,-2}};
const Nm BACKGROUND[17]={{3,0},{3,1},{3,-1},{3,2},{3,-2},{3,3},{3,-3},{4,0},{4,1},{4,-1},{4,2},{4,-2},{5,0},{5,1},{5,-1},{5,2},{5,-2}};
//Table 7-12: the periods (days) and a(k,j), b(k,j) in TECu (b(0,j) unused)
const double PERIOD[13]={0,1,0.5,0.33,14.6,27.0,121.6,182.51,365.25,4028.71,2014.35,1342.90,1007.18};
const double TA[13][17]={
    {-0.61,-1.31,-2.00,-0.03, 0.15,-0.48,-0.40, 2.28,-0.16,-0.21,-0.10,-0.13, 0.21, 0.68, 1.06, 0.00,-0.12},
    {-0.51,-0.43, 0.34,-0.01, 0.17, 0.02,-0.06, 0.30, 0.44,-0.28,-0.31,-0.17, 0.04, 0.39,-0.12, 0.12, 0.00},
    {-0.06,-0.05, 0.06, 0.17, 0.15, 0.00, 0.11,-0.05,-0.16, 0.02, 0.11, 0.04, 0.12, 0.07, 0.02,-0.14,-0.14},
    { 0.01,-0.03, 0.01,-0.01, 0.05,-0.03, 0.05,-0.03,-0.01, 0.00,-0.08,-0.04, 0.00,-0.02,-0.03, 0.00,-0.03},
    {-0.01, 0.00, 0.01, 0.00, 0.01, 0.00,-0.01,-0.01, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00},
    { 0.00, 0.00, 0.03, 0.01, 0.02, 0.01, 0.00,-0.02, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00},
    {-0.19,-0.02, 0.12,-0.10, 0.06, 0.00,-0.02,-0.08,-0.02,-0.07, 0.01, 0.03, 0.15, 0.06,-0.05,-0.03,-0.10},
    {-0.18, 0.06,-0.55,-0.02, 0.09,-0.08, 0.00, 0.86,-0.18,-0.05,-0.07, 0.04, 0.14,-0.03, 0.37,-0.11,-0.12},
    { 1.09,-0.14,-0.21, 0.52, 0.27, 0.00, 0.11, 0.17, 0.23, 0.35,-0.05, 0.02,-0.60, 0.02, 0.01, 0.27, 0.32},
    {-0.34,-0.09,-1.22, 0.05, 0.15,-0.29,-0.17, 1.58,-0.06,-0.15, 0.00, 0.13, 0.28,-0.08, 0.62,-0.01,-0.04},
    {-0.13, 0.07,-0.37, 0.05, 0.06,-0.11,-0.07, 0.46, 0.00,-0.04, 0.01, 0.07, 0.09,-0.05, 0.15,-0.01, 0.01},
    {-0.06, 0.13,-0.07, 0.03, 0.02,-0.05,-0.05, 0.01, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00},
    {-0.03, 0.08,-0.01, 0.04, 0.01,-0.02,-0.02,-0.04, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00}};
const double TB[13][17]={
    { 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00},
    { 0.23,-0.20,-0.31, 0.16,-0.03, 0.02, 0.04, 0.18, 0.34, 0.45, 0.19,-0.25,-0.12, 0.18, 0.40,-0.09, 0.21},
    { 0.02,-0.08,-0.06,-0.11, 0.15,-0.14, 0.01, 0.01, 0.04,-0.14,-0.05, 0.08, 0.08,-0.01, 0.01, 0.11,-0.12},
    { 0.00,-0.02,-0.03,-0.05,-0.01,-0.07,-0.03,-0.01, 0.02,-0.01, 0.03,-0.10, 0.01, 0.05,-0.01, 0.04, 0.00},
    { 0.00,-0.02, 0.01, 0.00,-0.01, 0.01, 0.00,-0.02, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00},
    { 0.01, 0.00, 0.00, 0.01, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00},
    {-0.09, 0.07, 0.03, 0.06, 0.09, 0.01, 0.02, 0.00,-0.04,-0.02,-0.01, 0.01,-0.10, 0.00,-0.01, 0.02, 0.05},
    { 0.15,-0.31, 0.13, 0.05,-0.09,-0.03, 0.06,-0.36, 0.08, 0.05, 0.06,-0.02,-0.05, 0.06,-0.20, 0.04, 0.07},
    { 0.50,-0.08,-0.38, 0.36, 0.14, 0.04, 0.00, 0.25, 0.17, 0.27,-0.03,-0.03,-0.32,-0.10, 0.20, 0.10, 0.30},
    { 0.00,-0.11,-0.22, 0.01, 0.02,-0.03,-0.01, 0.49,-0.03,-0.02, 0.01, 0.02, 0.04,-0.04, 0.16,-0.02,-0.01},
    { 0.05, 0.03, 0.07, 0.02,-0.01, 0.03, 0.02,-0.04,-0.01,-0.01, 0.02, 0.03, 0.02,-0.04,-0.04,-0.01, 0.00},
    { 0.03,-0.02, 0.04,-0.01,-0.03, 0.02, 0.01, 0.04, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00},
    { 0.04,-0.02,-0.04, 0.00,-0.01, 0.00, 0.01, 0.07, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00}};

//the normalized associated Legendre function of x = sin(latitude), ICD
//(7-12) and (7-13): no Condon-Shortley phase, m >= 0
double legendre(int n,int m,double x)
{
    double pmm=1;//P(m,m) = (2m-1)!! (1-x^2)^(m/2)
    for(int k=1;k<=m;k++)pmm*=2*k-1;
    pmm*=std::pow(std::max(0.0,1-x*x),0.5*m);
    double p=pmm;
    if(n>m)
    {
        double a=pmm,b=x*(2*m+1)*pmm;//P(m,m), P(m+1,m)
        for(int k=m+2;k<=n;k++)
        {
            const double c=((2*k-1)*x*b-(k+m-1)*a)/(k-m);
            a=b;
            b=c;
        }
        p=b;
    }
    double f=1;//(n+m)!/(n-m)!
    for(int k=n-m+1;k<=n+m;k++)f*=k;
    return std::sqrt((2*n+1)*((m==0)?1.0:2.0)/f)*p;
}

//one term: (7-11) and (7-14)
double term(const Nm &t,double sin_phi,double lambda)
{
    const double p=legendre(t.n,std::abs(t.m),sin_phi);
    return (t.m>=0)?p*std::cos(t.m*lambda):p*std::sin(-t.m*lambda);
}

//the pierce point (radians): (7-7) and (7-8)
void pierce(double pu,double lu,double E,double A,double &pg,double &lg)
{
    const double psi=PI_ICD/2-E-std::asin(RE/(RE+HION)*std::cos(E));
    pg=std::asin(std::sin(pu)*std::cos(psi)+std::cos(pu)*std::sin(psi)*std::cos(A));
    //(the ICD writes arctan: atan2 is the same where its denominator is
    //positive, as it is unless the pierce point is near a pole)
    lg=lu+std::atan2(std::sin(psi)*std::sin(A)*std::cos(pu),std::cos(psi)-std::sin(pu)*std::sin(pg));
}

}

void bdgim_pierce_point(double lat,double lon,double el,double az,double &ipp_lat,double &ipp_lon)
{
    double pg,lg;
    pierce(lat*PI_ICD/180,lon*PI_ICD/180,el*PI_ICD/180,az*PI_ICD/180,pg,lg);
    ipp_lat=pg*180/PI_ICD;
    ipp_lon=lg*180/PI_ICD;
    if(ipp_lon>180)ipp_lon-=360;
    else if(ipp_lon<=-180)ipp_lon+=360;
}

double bdgim_delay(const double alpha[9],double mjd,double lat,double lon,double el,double az,double freq,double *vtec)
{
    const double E=std::max(el,0.0)*PI_ICD/180;
    double pg,lg;
    pierce(lat*PI_ICD/180,lon*PI_ICD/180,E,az*PI_ICD/180,pg,lg);
    //(7-9): geomagnetic latitude and longitude, earth fixed. The
    //longitude's numerator and denominator are its sine and cosine (times
    //cos PHI_M), so atan2 gives it in the right quadrant. Its denominator
    //is negative in much of the southern hemisphere (New Zealand: about
    //-0.06), where a plain arctan would put the longitude 180 degrees out
    const double pm=std::asin(std::sin(PHI_M)*std::sin(pg)+std::cos(PHI_M)*std::cos(pg)*std::cos(lg-LAMBDA_M));
    const double lm=std::atan2(std::cos(pg)*std::sin(lg-LAMBDA_M)*std::cos(PHI_M),std::sin(PHI_M)*std::sin(pm)-std::sin(pg));
    //(7-10): solar fixed, from the sun's mean longitude (the subsolar
    //point's geomagnetic longitude, by the same formula, taken off)
    const double slon=PI_ICD*(1-2*(mjd-std::floor(mjd)));
    const double ls=lm-std::atan2(std::sin(slon-LAMBDA_M),std::sin(PHI_M)*std::cos(slon-LAMBDA_M));
    const double sp=std::sin(pm);
    //(7-14), (7-15): the background's coefficients at the odd hour of the
    //day nearest the epoch
    const double day=std::floor(mjd);
    const double hour=(mjd-day)*24;
    const double tp=day+(2*std::floor(hour/2)+1)/24.0;
    double A0=0;
    for(int j=0;j<17;j++)
    {
        double beta=TA[0][j];
        for(int k=1;k<=12;k++)
        {
            const double w=2*PI_ICD/PERIOD[k];
            beta+=TA[k][j]*std::cos(w*tp)+TB[k][j]*std::sin(w*tp);
        }
        A0+=beta*term(BACKGROUND[j],sp,ls);
    }
    //(7-16)
    double v=A0;
    for(int i=0;i<9;i++)v+=alpha[i]*term(BROADCAST[i],sp,ls);
    v=std::max(v,0.0);
    if(vtec)*vtec=v;
    //(7-17) and (7-6)
    const double ce=RE/(RE+HION)*std::cos(E);
    const double mf=1/std::sqrt(1-ce*ce);
    return mf*40.28e16/(freq*freq)*v;
}

}
