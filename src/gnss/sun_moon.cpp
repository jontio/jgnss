#include "sun_moon.h"
#include "types.h"

#include <cmath>

namespace gnss {

static const double DEG=PI/180;           //degrees to radians
static const double ARCSEC=PI/(180*3600.0);//arcseconds to radians

int gps_utc_leap_seconds(double mjd_gps)
{
    //UTC MJD of each leap second since 1980-01-06 (GPS-UTC went up by one at
    //that midnight): IERS Bulletin C
    static const double steps[]={44786,45151,45516,46247,47161,47892,48257,48804,49169,
                                 49534,50083,50630,51179,53736,54832,56109,57204,57754};
    int n=0;
    for(int i=0;i<(int)(sizeof(steps)/sizeof(steps[0]));i++)
    {
        //in GPS time that midnight is i+1 seconds later
        if(mjd_gps>=steps[i]+(i+1)/86400.0)n=i+1;
    }
    return n;
}

//(x,y,z) rotated about the x axis by -angle (ecliptic to equator: angle is
//the obliquity)
static void ecliptic_to_equator(double eps,const double ecl[3],double eq[3])
{
    double c=std::cos(eps),s=std::sin(eps);
    eq[0]=ecl[0];
    eq[1]=c*ecl[1]-s*ecl[2];
    eq[2]=s*ecl[1]+c*ecl[2];
}

//mean equator and equinox of J2000 to those of date: IAU 1976 precession
//(Lieske et al. 1977; Montenbruck and Gill eq 5.67 and 5.68). T in Julian
//centuries of TT from J2000
static void precess(double T,const double in[3],double out[3])
{
    double zeta=(2306.2181+(0.30188+0.017998*T)*T)*T*ARCSEC;
    double z=(2306.2181+(1.09468+0.018203*T)*T)*T*ARCSEC;
    double theta=(2004.3109-(0.42665+0.041833*T)*T)*T*ARCSEC;
    double cz=std::cos(z),sz=std::sin(z);
    double ct=std::cos(theta),st=std::sin(theta);
    double cs=std::cos(zeta),ss=std::sin(zeta);
    //P=Rz(-z) Ry(theta) Rz(-zeta)
    double P[3][3]={{cz*ct*cs-sz*ss,-cz*ct*ss-sz*cs,-cz*st},
                    {sz*ct*cs+cz*ss,-sz*ct*ss+cz*cs,-sz*st},
                    {st*cs,-st*ss,ct}};
    for(int i=0;i<3;i++)out[i]=P[i][0]*in[0]+P[i][1]*in[1]+P[i][2]*in[2];
}

void sun_moon_ecef(double mjd_gps,double ut1_utc,double sun[3],double moon[3])
{
    //TT = GPS time + 19 s (TAI) + 32.184 s, exactly
    double T=(mjd_gps+51.184/86400-51544.5)/36525;
    //mean obliquity of the J2000 ecliptic
    const double eps=23.43929111*DEG;

    //the Sun (Montenbruck and Gill eq 3.43 and 3.44): mean anomaly, ecliptic
    //longitude and distance, mean ecliptic and equinox of J2000
    double M=(357.5256+35999.049*T)*DEG;
    double lambda_s=282.9400*DEG+M+(6892*std::sin(M)+72*std::sin(2*M))*ARCSEC;
    double r_s=(149.619-2.499*std::cos(M)-0.021*std::cos(2*M))*1e9;
    double ecl_s[3]={r_s*std::cos(lambda_s),r_s*std::sin(lambda_s),0};

    //the Moon (Montenbruck and Gill eq 3.47 to 3.49): mean longitude (less
    //the precession, so J2000), mean anomalies of the Moon (l) and the Sun
    //(lp), the mean argument of latitude F and the mean elongation D
    double L0=(218.31617+481267.88088*T-1.3972*T)*DEG;
    double l=(134.96292+477198.86753*T)*DEG;
    double lp=(357.52543+35999.04944*T)*DEG;
    double F=(93.27283+483202.01873*T)*DEG;
    double D=(297.85027+445267.11135*T)*DEG;
    double lambda_m=L0+(22640*std::sin(l)+769*std::sin(2*l)
                        -4586*std::sin(l-2*D)+2370*std::sin(2*D)
                        -668*std::sin(lp)-412*std::sin(2*F)
                        -212*std::sin(2*l-2*D)-206*std::sin(l+lp-2*D)
                        +192*std::sin(l+2*D)-165*std::sin(lp-2*D)
                        +148*std::sin(l-lp)-125*std::sin(D)
                        -110*std::sin(l+lp)-55*std::sin(2*F-2*D))*ARCSEC;
    double beta_m=(18520*std::sin(F+lambda_m-L0+(412*std::sin(2*F)+541*std::sin(lp))*ARCSEC)
                   -526*std::sin(F-2*D)+44*std::sin(l+F-2*D)-31*std::sin(-l+F-2*D)
                   -25*std::sin(-2*l+F)-23*std::sin(lp+F-2*D)+21*std::sin(-l+F)
                   +11*std::sin(-lp+F-2*D))*ARCSEC;
    double r_m=(385000-20905*std::cos(l)-3699*std::cos(2*D-l)-2956*std::cos(2*D)
                -570*std::cos(2*l)+246*std::cos(2*l-2*D)-205*std::cos(lp-2*D)
                -171*std::cos(l+2*D)-152*std::cos(l+lp-2*D))*1e3;
    double ecl_m[3]={r_m*std::cos(lambda_m)*std::cos(beta_m),
                     r_m*std::sin(lambda_m)*std::cos(beta_m),
                     r_m*std::sin(beta_m)};

    //Earth's rotation: GMST (IAU 1982, as Vallado eq 3-47 writes it) from UT1
    double d_ut1=mjd_gps+(ut1_utc-gps_utc_leap_seconds(mjd_gps))/86400-51544.5;
    double T_ut1=d_ut1/36525;
    double gmst=std::fmod(280.46061837+360.98564736629*d_ut1
                          +(0.000387933-T_ut1/38710000)*T_ut1*T_ut1,360.0)*DEG;
    double cg=std::cos(gmst),sg=std::sin(gmst);

    const double *ecl[2]={ecl_s,ecl_m};
    double *out[2]={sun,moon};
    for(int k=0;k<2;k++)
    {
        double eq[3],date[3];
        ecliptic_to_equator(eps,ecl[k],eq);
        precess(T,eq,date);
        out[k][0]=cg*date[0]+sg*date[1];
        out[k][1]=-sg*date[0]+cg*date[1];
        out[k][2]=date[2];
    }
}

}
