#include "tides.h"
#include "sun_moon.h"
#include "types.h"

#include <cmath>

//Written from IERS Conventions (2010), IERS Technical Note 36, chapter 7
//(equations and tables 7.3a and 7.3b), following the IERS Conventions
//software DEHANTTIDEINEL (V. Dehant, P. M. Mathews, J. Gipson; version of
//2016-12-19) term by term so that it reproduces that routine's test cases.
//This is not IERS software and isn't distributed or endorsed by the IERS
//Conventions Center. How it differs from DEHANTTIDEINEL: one C++ function
//instead of the subroutines ST1IDIU, ST1ISEM, ST1L1, STEP2DIU and STEP2LON;
//the time is GPS time (TT = GPS + 51.184 s, UTC from a leap second table)
//instead of a UTC calendar date; and the step 1 corrections are summed as
//up, north and east before they are turned into ECEF

namespace gnss {

static const double DEG=PI/180;

namespace {

//a station's geocentric latitude and longitude as sines and cosines
struct Geocentric
{
    double r,sinphi,cosphi,sinla,cosla;
    explicit Geocentric(const double x[3])
    {
        r=std::sqrt(x[0]*x[0]+x[1]*x[1]+x[2]*x[2]);
        double p=std::sqrt(x[0]*x[0]+x[1]*x[1]);
        sinphi=x[2]/r;
        cosphi=p/r;
        if(p>0){sinla=x[1]/p;cosla=x[0]/p;}
        else{sinla=0;cosla=1;}//at a pole the longitude is undefined; the
                               //displacement is the same whichever is used
    }
    //add a displacement given as up, north and east to an ECEF one
    void add(double up,double north,double east,double d[3]) const
    {
        d[0]+=up*cosla*cosphi-east*sinla-north*sinphi*cosla;
        d[1]+=up*sinla*cosphi+east*cosla-north*sinphi*sinla;
        d[2]+=up*sinphi+north*cosphi;
    }
};

}

//nominal degree 2 Love and Shida numbers (IERS 2010 section 7.1.1)
static const double H20=0.6078,L20=0.0847;

//latitude dependent h2 and l2 (IERS 2010 eq 7.2): P2(sin phi)=1-3/2 cos^2 phi
static void love_numbers(const Geocentric &g,double &h2,double &l2)
{
    double p2=1-1.5*g.cosphi*g.cosphi;
    h2=H20-0.0006*p2;
    l2=L20+0.0002*p2;
}

void solid_earth_tide(const double rx[3],const double sun[3],const double moon[3],double mjd_gps,double disp[3])
{
    Geocentric g(rx);
    double h2,l2;
    love_numbers(g,h2,l2);
    const double h3=0.292,l3=0.015;
    //GM of the Sun and of the Moon over the Earth's, and the Earth's
    //equatorial radius (IAU current best estimates, as DEHANTTIDEINEL)
    const double mass_ratio[2]={332946.0482,0.0123000371};
    const double RE=6378136.6;
    const double *body[2]={sun,moon};

    double sin2la=2*g.cosla*g.sinla;
    double cos2la=g.cosla*g.cosla-g.sinla*g.sinla;
    double cos2phi=g.cosphi*g.cosphi-g.sinphi*g.sinphi;

    for(int i=0;i<3;i++)disp[i]=0;
    double dr=0,dn=0,de=0;//step 1's corrections, up, north and east
    for(int k=0;k<2;k++)
    {
        const double *b=body[k];
        double R=std::sqrt(b[0]*b[0]+b[1]*b[1]+b[2]*b[2]);
        double c=(rx[0]*b[0]+rx[1]*b[1]+rx[2]*b[2])/(g.r*R);//cos of the angle station-centre-body
        double q=RE/R;
        double fac2=mass_ratio[k]*RE*q*q*q;
        double fac3=fac2*q;

        //step 1, in phase, degree 2 and 3 (eq 7.5 and 7.6)
        double p2=3*(h2/2-l2)*c*c-h2/2;
        double p3=2.5*(h3-3*l3)*c*c*c+1.5*(l3-h3)*c;
        double x2=3*l2*c;
        double x3=1.5*l3*(5*c*c-1);
        for(int i=0;i<3;i++)
            disp[i]+=fac2*(x2*b[i]/R+p2*rx[i]/g.r)+fac3*(x3*b[i]/R+p3*rx[i]/g.r);

        //step 1, out of phase (eq 7.10 diurnal: h^I=-0.0025, l^I=-0.0007; eq
        //7.11 semidiurnal: h^I=-0.0022, l^I=-0.0007)
        double f=fac2/(R*R);
        double zd=b[2]*(b[0]*g.sinla-b[1]*g.cosla);//diurnal: sin, cos of the hour angle
        double zc=b[2]*(b[0]*g.cosla+b[1]*g.sinla);
        double sa=(b[0]*b[0]-b[1]*b[1])*sin2la-2*b[0]*b[1]*cos2la;//semidiurnal
        double sc=(b[0]*b[0]-b[1]*b[1])*cos2la+2*b[0]*b[1]*sin2la;
        dr+=-3*(-0.0025)*g.sinphi*g.cosphi*f*zd;
        dn+=-3*(-0.0007)*cos2phi*f*zd;
        de+=-3*(-0.0007)*g.sinphi*f*zc;
        dr+=-0.75*(-0.0022)*g.cosphi*g.cosphi*f*sa;
        dn+=1.5*(-0.0007)*g.sinphi*g.cosphi*f*sa;
        de+=-1.5*(-0.0007)*g.cosphi*f*sc;

        //step 1, the latitude dependence l^(1) (eq 7.12 diurnal 0.0012, eq
        //7.13 semidiurnal 0.0024)
        const double l1d=0.0012,l1sd=0.0024;
        dn+=3*(-l1d*g.sinphi*g.sinphi*f*zc);
        de+=3*(l1d*g.sinphi*cos2phi*f*zd);
        dn+=3*(-l1sd/2*g.sinphi*g.cosphi*f*sc);
        de+=3*(-l1sd/2*g.sinphi*g.sinphi*g.cosphi*f*sa);
    }
    g.add(dr,dn,de,disp);

    //step 2: TT in Julian centuries from J2000, and the hour of the day in UTC
    double T=(mjd_gps+51.184/86400-51544.5)/36525;
    double sod=(mjd_gps-std::floor(mjd_gps))*86400-gps_utc_leap_seconds(mjd_gps);
    if(sod<0)sod+=86400;
    double fhr=sod/3600;

    //the fundamental arguments in degrees (as STEP2DIU and STEP2LON): the
    //Moon's mean longitude s, Greenwich hour angle of the mean Moon tau, the
    //Sun's mean longitude h, lunar perigee p, the Moon's node N'=-N and
    //perihelion ps
    double s=218.31664563+(481267.88194+(-0.0014663889+0.00000185139*T)*T)*T;
    double tau=fhr*15+280.4606184+(36000.7700536+(0.00038793-0.0000000258*T)*T)*T-s;
    double pr=(1.396971278+(0.000308889+(0.000000021+0.000000007*T)*T)*T)*T;
    s+=pr;
    double h=280.46645+(36000.7697489+(0.00030322222+(0.000000020-0.00000000654*T)*T)*T)*T;
    double p=83.35324312+(4069.01363525+(-0.01032172222+(-0.0000124991+0.00000005263*T)*T)*T)*T;
    double zns=234.95544499+(1934.13626197+(-0.00207561111+(-0.00000213944+0.00000001650*T)*T)*T)*T;
    double ps=282.93734098+(1.71945766667+(0.00045688889+(-0.00000001778-0.00000000334*T)*T)*T)*T;
    s=std::fmod(s,360.0);
    tau=std::fmod(tau,360.0);
    h=std::fmod(h,360.0);
    p=std::fmod(p,360.0);
    zns=std::fmod(zns,360.0);
    ps=std::fmod(ps,360.0);

    //Table 7.3a, the diurnal band, as DEHANTTIDEINEL has it: multipliers of
    //s, h, p, N' and ps added to tau; radial in and out of phase, transverse
    //in and out of phase (mm)
    static const double diurnal[31][9]={
        {-3, 0, 2, 0, 0,-0.01, 0, 0, 0},
        {-3, 2, 0, 0, 0,-0.01, 0, 0, 0},
        {-2, 0, 1,-1, 0,-0.02, 0, 0, 0},
        {-2, 0, 1, 0, 0,-0.08, 0,-0.01, 0.01},
        {-2, 2,-1, 0, 0,-0.02, 0, 0, 0},
        {-1, 0, 0,-1, 0,-0.10, 0, 0, 0},
        {-1, 0, 0, 0, 0,-0.51, 0,-0.02, 0.03},
        {-1, 2, 0, 0, 0, 0.01, 0, 0, 0},
        { 0,-2, 1, 0, 0, 0.01, 0, 0, 0},
        { 0, 0,-1, 0, 0, 0.02, 0, 0, 0},
        { 0, 0, 1, 0, 0, 0.06, 0, 0, 0},
        { 0, 0, 1, 1, 0, 0.01, 0, 0, 0},
        { 0, 2,-1, 0, 0, 0.01, 0, 0, 0},
        { 1,-3, 0, 0, 1,-0.06, 0, 0, 0},
        { 1,-2, 0,-1, 0, 0.01, 0, 0, 0},
        { 1,-2, 0, 0, 0,-1.23,-0.07, 0.06, 0.01},
        { 1,-1, 0, 0,-1, 0.02, 0, 0, 0},
        { 1,-1, 0, 0, 1, 0.04, 0, 0, 0},
        { 1, 0, 0,-1, 0,-0.22, 0.01, 0.01, 0},
        { 1, 0, 0, 0, 0,12.00,-0.80,-0.67,-0.03},
        { 1, 0, 0, 1, 0, 1.73,-0.12,-0.10, 0},
        { 1, 0, 0, 2, 0,-0.04, 0, 0, 0},
        { 1, 1, 0, 0,-1,-0.50,-0.01, 0.03, 0},
        { 1, 1, 0, 0, 1, 0.01, 0, 0, 0},
        { 0, 1, 0, 1,-1,-0.01, 0, 0, 0},
        { 1, 2,-2, 0, 0,-0.01, 0, 0, 0},
        { 1, 2, 0, 0, 0,-0.11, 0.01, 0.01, 0},
        { 2,-2, 1, 0, 0,-0.01, 0, 0, 0},
        { 2, 0,-1, 0, 0,-0.02, 0, 0, 0},
        { 3, 0, 0, 0, 0, 0, 0, 0, 0},
        { 3, 0, 0, 1, 0, 0, 0, 0, 0}};
    double la=std::atan2(rx[1],rx[0]);
    double step2[3]={0,0,0};
    for(int j=0;j<31;j++)
    {
        const double *t=diurnal[j];
        double th=(tau+t[0]*s+t[1]*h+t[2]*p+t[3]*zns+t[4]*ps)*DEG+la;
        double sn=std::sin(th),cs=std::cos(th);
        double up=2*g.sinphi*g.cosphi*(t[5]*sn+t[6]*cs);
        double north=cos2phi*(t[7]*sn+t[8]*cs);
        double east=g.sinphi*(t[7]*cs-t[8]*sn);
        g.add(up,north,east,step2);
    }

    //Table 7.3b, the long-period band: multipliers of s, h, p, N' and ps;
    //radial in phase, transverse in phase, radial and transverse out of
    //phase (mm)
    static const double longperiod[5][9]={
        {0,0, 0,1,0, 0.47, 0.23, 0.16, 0.07},
        {0,2, 0,0,0,-0.20,-0.12,-0.11,-0.05},
        {1,0,-1,0,0,-0.11,-0.08,-0.09,-0.04},
        {2,0, 0,0,0,-0.13,-0.11,-0.15,-0.07},
        {2,0, 0,1,0,-0.05,-0.05,-0.06,-0.03}};
    double p20=(3*g.sinphi*g.sinphi-1)/2;
    for(int j=0;j<5;j++)
    {
        const double *t=longperiod[j];
        double th=(t[0]*s+t[1]*h+t[2]*p+t[3]*zns+t[4]*ps)*DEG;
        double sn=std::sin(th),cs=std::cos(th);
        double up=p20*(t[5]*cs+t[7]*sn);
        double north=2*g.cosphi*g.sinphi*(t[6]*cs+t[8]*sn);
        g.add(up,north,0,step2);
    }
    for(int i=0;i<3;i++)disp[i]+=step2[i]/1000;
}

void permanent_tide(const double rx[3],double disp[3])
{
    Geocentric g(rx);
    double h2,l2;
    love_numbers(g,h2,l2);
    //sqrt(5/(4 pi)) times 0.31460 m, the permanent degree 2 tide's amplitude
    double a=std::sqrt(5/(4*PI))*0.31460;
    double up=-a*h2*(1.5*g.sinphi*g.sinphi-0.5);
    double north=-a*l2*3*g.cosphi*g.sinphi;
    for(int i=0;i<3;i++)disp[i]=0;
    g.add(up,north,0,disp);
}

void pole_tide(const double rx[3],double mjd,double xp_arcsec,double yp_arcsec,double disp[3],double enu[3])
{
    //the secular mean pole of the 2018 update of IERS 2010 section 7.1.4
    double years=(mjd-51544.5)/365.25;
    double xs=(55.0+1.677*years)/1000;//arcsec
    double ys=(320.5+3.460*years)/1000;
    //wobble (eq 7.24): m2 has the sign flipped
    double m1=xp_arcsec-xs;
    double m2=-(yp_arcsec-ys);

    //eq 7.26 with theta the colatitude: S_r up, S_theta south, S_lambda east
    Geocentric g(rx);
    double sin2th=2*g.cosphi*g.sinphi;//sin 2 theta = sin 2 phi
    double cos2th=g.sinphi*g.sinphi-g.cosphi*g.cosphi;//cos 2 theta = -cos 2 phi
    double costh=g.sinphi;
    double a=m1*g.cosla+m2*g.sinla;
    double s_r=-0.033*sin2th*a;
    double s_th=-0.009*cos2th*a;
    double s_la=0.009*costh*(m1*g.sinla-m2*g.cosla);

    for(int i=0;i<3;i++)disp[i]=0;
    g.add(s_r,-s_th,s_la,disp);
    if(enu)
    {
        enu[0]=s_la;
        enu[1]=-s_th;
        enu[2]=s_r;
    }
}

}
