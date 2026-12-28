//NeQuick G, from the Galileo "Ionospheric Correction Algorithm for Galileo
//Single Frequency Users" (Issue 1.2, 2016), sections 2.5 and Annex F. The
//equation numbers are the document's. Checked against its validation data
//(Annex E, the JRC implementation's benchmark files) in the tests.

#include "nequick.h"
#include "coords.h"
#include "gps_time.h"
#include "types.h"

#include <algorithm>
#include <cmath>

namespace gnss {

extern const double NEQUICK_CCIR[12][2858];
extern const double NEQUICK_MODIP[39][39];

namespace {

const double DR=PI/180.0;
const double RD=180.0/PI;
const double RE=6371.2;//km

//exp clipped to what NeQuick allows (NeqClipExp)
double nexp(double x)
{
    if(x>80)return 5.5406e34;
    if(x<-80)return 1.8049e-35;
    return std::exp(x);
}

//NeqJoin: f1 when alpha*x is large, f2 when it's very negative, smoothly between
double join(double f1,double f2,double alpha,double x)
{
    double e=nexp(alpha*x);
    return (f1*e+f2)/(e+1);
}

//third order interpolation between z[1] (x=0) and z[2] (x=1) (2.5.7.1)
double interp3(const double z[4],double x)
{
    if(std::abs(x)<5e-11)return z[1];
    const double s12=z[2]+z[1],g21=z[2]-z[1];
    const double s30=z[3]+z[0],g30=(z[3]-z[0])/3.0;
    const double a0=9*s12-s30,a1=9*g21-g30,a2=s30-s12,a3=g30-g21;
    const double d=2*x-1;
    return (((a3*d+a2)*d+a1)*d+a0)/16.0;
}

double wrap360(double lon)
{
    double l=std::fmod(lon,360.0);
    if(l<0)l+=360;
    return l;
}

//MODIP from the 39x39 grid (90S..90N every 5 degrees and 180W..180E every
//10, with a row and column more each side to wrap round) (2.5.4.3)
double modip_at(double lat,double lon)
{
    if(lat<=-90)return -90;
    if(lat>=90)return 90;
    const double xl=(wrap360(lon)+180)/10;
    const double fl=std::floor(xl);
    const double ol=xl-fl;
    int il=(int)fl;
    if(il>=36)il-=36;
    const double xa=(lat+90)/5;
    const int ia=(int)std::floor(xa-1e-6);
    const double oa=xa-ia;
    double z[4];
    for(int k=0;k<4;k++)
    {
        double zl[4];
        for(int j=0;j<4;j++)zl[j]=NEQUICK_MODIP[ia+j][il+k];
        z[k]=interp3(zl,oa);
    }
    return interp3(z,ol);
}

double az_from(const double ai[3],double modip)
{
    bool zero=true;
    for(int k=0;k<3;k++)if(std::abs(ai[k])>=1e-7)zero=false;
    if(zero)return 63.7;//Eq. 17 (and 3.1)
    double az=ai[0]+ai[1]*modip+ai[2]*modip*modip;//Eq. 18
    return std::max(0.0,std::min(400.0,az));//3.3
}

//the things that are the same all along a ray
struct RayConst
{
    int month=1;
    double ut=0;
    double az=0,azr=0;      //effective ionisation level and sunspot number
    double sin_dec=0,cos_dec=1;
    double cf2[76],cm3[49]; //Fourier series of foF2 and M(3000)F2 for the time (Eqs. 47-51)
};

void ray_const(RayConst &c,int month,double ut,double az)
{
    c.month=month;
    c.ut=ut;
    c.az=az;
    c.azr=std::sqrt(167273.0+(az-63.7)*1123.6)-408.99;//Eq. 19
    //solar declination (Eqs. 20-25)
    {
        double t=30.5*month-15.0+(18.0-ut)/24.0;
        double am=(0.9856*t-3.289)*DR;
        double al=am+282.634*DR+1.916*DR*std::sin(am)+0.02*DR*std::sin(2*am);
        c.sin_dec=0.39782*std::sin(al);
        c.cos_dec=std::sqrt(1-c.sin_dec*c.sin_dec);
    }
    //ITU-R coefficients for the sunspot number (Eqs. 43-46) and their time series
    const double *F2=NEQUICK_CCIR[month-1];
    const double *Fm3=F2+2*76*13;
    const double w=c.azr/100.0;
    double s[6],co[6];
    {
        const double T=(15.0*ut-180.0)*DR;
        s[0]=std::sin(T);
        co[0]=std::cos(T);
        for(int i=1;i<6;i++)
        {
            s[i]=s[i-1]*co[0]+co[i-1]*s[0];
            co[i]=co[i-1]*co[0]-s[i-1]*s[0];
        }
    }
    for(int i=0;i<76;i++)
    {
        auto a=[&](int k){return F2[i*13+k]*(1-w)+F2[76*13+i*13+k]*w;};
        double v=a(0);
        for(int j=0;j<6;j++)v+=s[j]*a(2*j+1)+co[j]*a(2*j+2);
        c.cf2[i]=v;
    }
    for(int i=0;i<49;i++)
    {
        auto a=[&](int k){return Fm3[i*9+k]*(1-w)+Fm3[49*9+i*9+k]*w;};
        double v=a(0);
        for(int j=0;j<4;j++)v+=s[j]*a(2*j+1)+co[j]*a(2*j+2);
        c.cm3[i]=v;
    }
}

//the Legendre expansion in MODIP, latitude and longitude (Eqs. 52-60)
double legendre(const double *C,const int *grades,int orders,const double mp[12],const double ls[8],const double lc[8],double cos_lat)
{
    double v=0;
    int idx=0;
    for(;idx<grades[0];idx++)v+=C[idx]*mp[idx];
    double lat_coeff=cos_lat;
    for(int i=1;i<orders;i++)
    {
        for(int j=0;j<grades[i];j++)
        {
            v+=mp[j]*lat_coeff*(C[idx]*lc[i-1]+C[idx+1]*ls[i-1]);
            idx+=2;
        }
        lat_coeff*=cos_lat;
    }
    return v;
}

//a vertical profile: the three layers' peaks, thicknesses and amplitudes
struct Profile
{
    double hmE=120,BEtop=0,BEbot=5,AE=0;
    double hmF1=0,B1top=0,B1bot=0,AF1=0;
    double hmF2=0,B2bot=0,H0=0,AF2=0;
    double NmF2=NAN;//electron density (m^-3) at the F2 peak, worked out when the topside needs it
};

//Epstein layer at h times 4 (the amplitude form)
double epstein4(double A,double hm,double Bbot,double Btop,double h)
{
    double e=nexp((h-hm)/((hm>h)?Bbot:Btop));
    return 4*(A*e/((e+1)*(e+1)));
}

void profile_at(Profile &p,const RayConst &c,double lat_deg,double sin_lat,double cos_lat,double lon_deg)
{
    //E layer (2.5.5.1)
    double foE;
    {
        double seas=0;
        switch(c.month)
        {
        case 1:case 2:case 11:case 12:seas=-1;break;
        case 5:case 6:case 7:case 8:seas=1;break;
        default:seas=0;
        }
        double ee=nexp(0.3*lat_deg);
        double seasp=seas*(ee-1)/(ee+1);
        //effective solar zenith angle (2.5.4.7, 2.5.4.8)
        double lt=c.ut+wrap360(lon_deg)/15.0;
        if(lt<0)lt+=24;
        else if(lt>=24)lt-=24;
        double cosx=sin_lat*c.sin_dec+cos_lat*c.cos_dec*std::cos(PI*(12-lt)/12);
        double sinx=std::sqrt(std::max(0.0,1-cosx*cosx));
        double chi=std::atan2(sinx,cosx)*RD;
        double chieff=join(90-0.24*nexp(20-0.2*chi),chi,12,chi-86.23292796211615);
        double cf=(1.112-0.019*seasp)*std::sqrt(std::sqrt(c.az));
        cf*=nexp(std::log(std::cos(chieff*DR))*0.3);
        foE=std::sqrt(cf*cf+0.49);
    }
    const double NmE=0.124*foE*foE;

    //F2 layer: foF2 and M(3000)F2 from the ITU-R maps (2.5.5.3)
    double foF2,M3000;
    {
        double mp[12];
        mp[0]=1;
        mp[1]=std::sin(modip_at(lat_deg,lon_deg)*DR);
        for(int i=2;i<12;i++)
        {
            double t=mp[i-1]*mp[1];
            mp[i]=(std::abs(t)<=1e-30)?0:t;
        }
        double ls[8],lc[8];
        const double lr=wrap360(lon_deg)*DR;
        ls[0]=std::sin(lr);
        lc[0]=std::cos(lr);
        double nl=2*lr;
        for(int i=1;i<8;i++)
        {
            ls[i]=std::sin(nl);
            lc[i]=std::cos(nl);
            nl+=lr;
        }
        static const int gf2[9]={12,12,9,5,2,1,1,1,1};
        static const int gm3[7]={7,8,6,3,2,1,1};
        foF2=legendre(c.cf2,gf2,9,mp,ls,lc,cos_lat);
        M3000=std::max(1.0,legendre(c.cm3,gm3,7,mp,ls,lc,cos_lat));
    }
    const double NmF2=0.124*foF2*foF2;

    //F1 layer (2.5.5.2 with the joins of Annex F)
    double foF1=join(1.4*foE,0,1000,foE-2);
    foF1=join(0,foF1,1000,foE-foF1);
    foF1=join(foF1,0.85*foF1,60,0.85*foF2-foF1);
    if(foF1<1e-6)foF1=0;
    const double NmF1=0.124*foF1*foF1;

    //peak heights (2.5.5.4)
    {
        double num=1490.0*M3000*std::sqrt((0.0196*M3000*M3000+1)/(1.2967*M3000*M3000-1));
        double den=M3000-0.012;
        if(foE>=1e-30)
        {
            double r=foF2/foE;
            r=join(r,1.75,20,r-1.75);
            den+=0.253/(r-1.215);
        }
        p.hmF2=num/den-176.0;
    }
    p.hmE=120;
    p.hmF1=(p.hmE+p.hmF2)/2;

    //thicknesses (2.5.5.5)
    p.B2bot=0.385*NmF2/(0.01*std::exp(-3.467+0.857*std::log(foF2*foF2)+2.02*std::log(M3000)));
    p.B1top=0.3*(p.hmF2-p.hmF1);
    p.B1bot=0.5*(p.hmF1-p.hmE);
    p.BEtop=std::max(p.B1bot,7.0);
    p.BEbot=5;

    //amplitudes (2.5.5.6)
    p.AF2=4*NmF2;
    const double inf=INFINITY;
    const double E_minus_F2=4*NmE-epstein4(p.AF2,p.hmF2,p.B2bot,inf,p.hmE);
    if(foF1>=0.5)
    {
        const double F1_minus_F2=4*NmF1-epstein4(p.AF2,p.hmF2,p.B2bot,inf,p.hmF1);
        p.AE=4*NmE;
        for(int i=0;i<5;i++)
        {
            p.AF1=F1_minus_F2-epstein4(p.AE,p.hmE,p.BEbot,p.BEtop,p.hmF1);
            p.AF1=join(p.AF1,0.8*NmF1,1,p.AF1-0.8*NmF1);
            p.AE=E_minus_F2-epstein4(p.AF1,p.hmF1,p.B1bot,p.B1top,p.hmE);
        }
    }
    else
    {
        p.AF1=0;
        p.AE=E_minus_F2;
    }
    p.AE=join(p.AE,0.05,60,p.AE-0.005);

    //topside thickness with the exosphere adjustment (2.5.5.7)
    {
        double k;
        if((c.month>3)&&(c.month<10))k=6.705-0.014*c.azr-0.008*p.hmF2;
        else k=-7.77+0.097*(p.hmF2/p.B2bot)*(p.hmF2/p.B2bot)+0.153*NmF2;
        k=join(k,2,1,k-2);
        k=join(8,k,1,k-8);
        double H=k*p.B2bot;
        double x=(H-150.0)/100.0;
        double v=(0.041163*x-0.183981)*x+1.424472;
        p.H0=H/v;
    }
    p.NmF2=NAN;
}

//electron density (m^-3) below the F2 peak (2.5.6.1)
double bottomside(const Profile &p,double h)
{
    const double BF2=p.B2bot;
    const double BF1=(h>p.hmF1)?p.B1top:p.B1bot;
    const double BE=(h>p.hmE)?p.BEtop:p.BEbot;
    const double hh=std::max(100.0,h);
    const double dF2=hh-p.hmF2;
    double a[3]={dF2/BF2,(hh-p.hmF1)/BF1,(hh-p.hmE)/BE};
    const double t=std::exp(10.0/(std::abs(dF2)+1.0));
    a[1]*=t;
    a[2]*=t;
    const double A[3]={p.AF2,p.AF1,p.AE};
    const double B[3]={BF2,BF1,BE};
    double s[3],e[3];
    bool big[3];
    double sum=0;
    for(int i=0;i<3;i++)
    {
        big[i]=std::abs(a[i])>25;
        e[i]=std::exp(a[i]);
        s[i]=big[i]?0:A[i]*e[i]/((e[i]+1)*(e[i]+1));
        sum+=s[i];
    }
    if(h>=100)return sum*1e11;
    //below 100 km: a corrected exponential decay
    double sds=0;
    for(int i=0;i<3;i++)if(!big[i])sds+=s[i]*((1-e[i])/(1+e[i]))/B[i];
    const double BC=1-10.0*sds/sum;
    const double z=(h-100.0)/10.0;
    return sum*nexp(1-(BC*z+nexp(-z)))*1e11;
}

//above the F2 peak (2.5.6.2)
double topside(Profile &p,double h)
{
    const double dh=h-p.hmF2;
    const double g=0.125*dh;
    const double r=100.0;
    double ea=nexp(dh/(p.H0*(1+r*g/(r*p.H0+g))));
    ea=(ea>1e11)?1/ea:ea/((1+ea)*(1+ea));
    if(std::isnan(p.NmF2))p.NmF2=bottomside(p,p.hmF2);
    return 4*ea*p.NmF2;
}

double density(Profile &p,double h)
{
    return (h>p.hmF2)?topside(p,h):bottomside(p,h);
}

//the ray from the receiver to the satellite (F.2.5)
struct Ray
{
    bool vertical=false;
    double rp=0;                 //perigee radius, km
    double sin_lat_p=0,cos_lat_p=1,lon_p=0;//perigee latitude and longitude (rad)
    double sin_az=0,cos_az=1;    //azimuth from the perigee to the satellite
    double s_rx=0,s_sat=0;       //distances along the ray from the perigee, km
    double rx_lat=0,rx_lon=0;    //degrees, for a vertical ray
};

bool make_ray(Ray &ray,const NeQuickInput &in)
{
    const double rr=RE+in.rx_h/1000.0,rs=RE+in.sat_h/1000.0;
    const double lonr=wrap360(in.rx_lon),lons=wrap360(in.sat_lon);
    ray.rx_lat=in.rx_lat;
    ray.rx_lon=lonr;
    if((std::abs(in.sat_lat-in.rx_lat)<1e-5)&&(std::abs(lons-lonr)<1e-5))
    {
        ray.vertical=true;
        return true;
    }
    const double sfr=std::sin(in.rx_lat*DR),cfr=std::cos(in.rx_lat*DR);
    const double sfs=std::sin(in.sat_lat*DR),cfs=std::cos(in.sat_lat*DR);
    const double dl=(lons-lonr)*DR;
    const double cd=sfr*sfs+cfr*cfs*std::cos(dl);
    const double sd=std::sqrt(std::max(0.0,1-cd*cd));
    const double zeta=std::atan2(sd,cd-rr/rs);
    ray.rp=rr*std::sin(zeta);
    if((std::abs(zeta)>PI/2)&&(ray.rp<RE))return false;//below the horizon
    ray.vertical=ray.rp<0.1;
    const double ss=std::sin(dl)*cfs/sd;
    const double cs=((sfs-cd*sfr)/sd)/cfr;
    const double dp=PI/2-zeta;
    const double sdp=std::sin(dp),cdp=std::cos(dp);
    ray.sin_lat_p=sfr*cdp-cfr*sdp*cs;
    ray.cos_lat_p=std::sqrt(std::max(0.0,1-ray.sin_lat_p*ray.sin_lat_p));
    const double slp=-ss*sdp/ray.cos_lat_p;
    const double clp=((cdp-sfr*ray.sin_lat_p)/cfr)/ray.cos_lat_p;
    ray.lon_p=std::atan2(slp,clp)+lonr*DR;
    if(ray.vertical)return true;
    const double lat_p_deg=std::atan2(ray.sin_lat_p,ray.cos_lat_p)*RD;
    if(std::abs(std::abs(lat_p_deg)-90)<1e-10)
    {
        ray.sin_az=0;
        ray.cos_az=(lat_p_deg>0)?-1:1;
    }
    else
    {
        const double d=lons*DR-ray.lon_p;
        const double cpsi=ray.sin_lat_p*sfs+ray.cos_lat_p*cfs*std::cos(d);
        const double spsi=std::sqrt(std::max(0.0,1-cpsi*cpsi));
        ray.sin_az=cfs*std::sin(d)/spsi;
        ray.cos_az=(sfs-ray.sin_lat_p*cpsi)/(spsi*ray.cos_lat_p);
    }
    ray.s_rx=std::sqrt(std::abs(rr*rr-ray.rp*ray.rp));
    ray.s_sat=std::sqrt(std::abs(rs*rs-ray.rp*ray.rp));
    return true;
}

struct Integrator
{
    const RayConst &c;
    const Ray &ray;
    Profile vertical_profile;
    int level=0;
    double tol=0.001;
    Integrator(const RayConst &c,const Ray &ray):c(c),ray(ray){}

    //electron density at a point: a height (vertical ray) or a distance
    //along the ray from the perigee (slant)
    double ne(double x)
    {
        if(ray.vertical)return density(vertical_profile,x);
        const double r=std::sqrt(x*x+ray.rp*ray.rp);
        const double h=std::max(0.0,r-RE);
        const double td=x/ray.rp;
        const double cd=1.0/std::sqrt(1+td*td);
        const double sd=td*cd;
        const double sl=ray.sin_lat_p*cd+ray.cos_lat_p*sd*ray.cos_az;
        const double cl=std::sqrt(std::max(0.0,1-sl*sl));
        const double dlam=std::atan2(sd*ray.sin_az*ray.cos_lat_p,cd-ray.sin_lat_p*sl);
        const double lon=(dlam+ray.lon_p)*RD;
        const double lat=std::atan2(sl,cl)*RD;
        Profile p;
        profile_at(p,c,lat,sl,cl,lon);
        return density(p,h);
    }

    //adaptive Gauss-Kronrod G7-K15 (F.2.6)
    double gk(double a,double b)
    {
        static const double xk[8]={0.991455371120812639206854697526329,0.949107912342758524526189684047851,
                                   0.864864423359769072789712788640926,0.741531185599394439863864773280788,
                                   0.586087235467691130294144838258730,0.405845151377397166906606412076961,
                                   0.207784955007898467600689403773245,0.0};
        static const double wk[8]={0.022935322010529224963732008058970,0.063092092629978553290700663189204,
                                   0.104790010322250183839876322541518,0.140653259715525918745189590510238,
                                   0.169004726639267902826583426598550,0.190350578064785409913256402421014,
                                   0.204432940075298892414161999234649,0.209482141084727828012999174891714};
        static const double wg[4]={0.129484966168869693270611432679082,0.279705391489276667901467771423780,
                                   0.381830050505118944950369775488975,0.417959183673469387755102040816327};
        const double mid=(a+b)/2,half=(b-a)/2;
        double k15=0,g7=0;
        //points in the order -x7..0..x7 like the reference
        for(int i=0;i<15;i++)
        {
            const int j=(i<8)?i:14-i;
            const double x=(i<7)?-xk[j]:((i==7)?0.0:xk[j]);
            const double f=ne(mid+half*x);
            k15+=f*wk[j];
            if(i%2==1)g7+=f*wg[(i<8)?(i-1)/2:(13-i)/2];
        }
        k15*=half;
        g7*=half;
        if((std::abs((k15-g7)/k15)<=tol)||(std::abs(k15-g7)<=tol)||(level==50))return k15;
        level++;
        double v=gk(a,a+half);
        v+=gk(a+half,b);
        level--;
        return v;
    }
};

}

double nequick_modip(double lat_deg,double lon_deg)
{
    return modip_at(lat_deg,lon_deg);
}

double nequick_az(const double ai[3],double modip_deg)
{
    return az_from(ai,modip_deg);
}

double nequick_stec(const NeQuickInput &in)
{
    Ray ray;
    if(!make_ray(ray,in))return NAN;
    RayConst c;
    ray_const(c,in.month,in.ut,az_from(in.ai,modip_at(in.rx_lat,in.rx_lon)));
    Integrator I(c,ray);
    if(ray.vertical)profile_at(I.vertical_profile,c,in.rx_lat,std::sin(in.rx_lat*DR),std::cos(in.rx_lat*DR),ray.rx_lon);

    const double hr=in.rx_h/1000.0,hs=in.sat_h/1000.0;
    //a height as where to integrate: the height itself on a vertical ray, else
    //the distance along the ray
    auto point=[&](double h){return ray.vertical?h:std::sqrt(std::abs((RE+h)*(RE+h)-ray.rp*ray.rp));};
    const double p0=point(std::max(0.0,hr));
    const double p1=ray.vertical?hr:ray.s_rx;
    const double p2=ray.vertical?hs:ray.s_sat;
    //split at 1000 and 2000 km, tolerance 0.001 below 1000 km and 0.01 above (F.2.3.3)
    double tec=0;
    if(hs<=1000)
    {
        I.tol=0.001;
        tec=I.gk(p0,p2);
    }
    else if(hs<=2000)
    {
        if(hr>=1000)
        {
            I.tol=0.001;
            tec=I.gk(p1,p2);
        }
        else
        {
            I.tol=0.001;
            tec=I.gk(p0,point(1000));
            I.tol=0.01;
            tec+=I.gk(point(1000),p2);
        }
    }
    else if(hr>=2000)
    {
        I.tol=0.01;
        tec=I.gk(p1,p2);
    }
    else if(hr>=1000)
    {
        I.tol=0.01;
        tec=I.gk(p1,point(2000));
        tec+=I.gk(point(2000),p2);
    }
    else
    {
        I.tol=0.001;
        tec=I.gk(p0,point(1000));
        I.tol=0.01;
        tec+=I.gk(point(1000),point(2000));
        tec+=I.gk(point(2000),p2);
    }
    //integrated in km with m^-3: *1000 to electrons/m^2, /1e16 to TECU
    return tec/1e13;
}

double NeQuickDelays::delay(const SatId &sat,const double ai[3],int week,double tow,const double rx_lla[3],const double sat_ecef[3],
                            const double sat_vel[3],double *rate)
{
    const double t=week*604800.0+tow;
    auto it=cache.find(sat);
    if(it!=cache.end())
    {
        const Entry &e=it->second;
        bool same=(std::abs(t-e.t)<interval)&&(std::abs(rx_lla[0]-e.rx[0])<0.01)&&(std::abs(rx_lla[1]-e.rx[1])<0.01)&&(std::abs(rx_lla[2]-e.rx[2])<1000);
        for(int k=0;k<3;k++)same&=(ai[k]==e.ai[k]);
        //(one worked out without the velocity is worked out again for the rate)
        same&=e.have_rate||!sat_vel;
        if(same)
        {
            if(rate)*rate=e.have_rate?e.rate:0;
            return e.d+(e.have_rate?e.rate*(t-e.t):0);
        }
    }
    //UTC month and hours (the leap seconds don't matter here)
    auto ray=[&](double tw,const double S[3])
    {
        int Y,M,D,h,m;
        double s;
        calendar_from_gps_time(week,tw-18,Y,M,D,h,m,s);
        NeQuickInput in;
        for(int k=0;k<3;k++)in.ai[k]=ai[k];
        in.month=M;
        in.ut=h+m/60.0+s/3600.0;
        in.rx_lat=rx_lla[0];
        in.rx_lon=rx_lla[1];
        in.rx_h=rx_lla[2];
        ecef_to_lla(S[0],S[1],S[2],in.sat_lat,in.sat_lon,in.sat_h);
        double stec=nequick_stec(in);
        rays++;
        return std::isfinite(stec)?stec_to_delay_m(stec,1575.42e6):NAN;
    };
    Entry e;
    e.t=t;
    for(int k=0;k<3;k++)
    {
        e.rx[k]=rx_lla[k];
        e.ai[k]=ai[k];
    }
    const double d=ray(tow,sat_ecef);
    e.d=std::isfinite(d)?d:0;
    if(sat_vel&&std::isfinite(d))
    {
        const double S1[3]={sat_ecef[0]+sat_vel[0]*rate_step,sat_ecef[1]+sat_vel[1]*rate_step,sat_ecef[2]+sat_vel[2]*rate_step};
        const double d1=ray(tow+rate_step,S1);
        if(std::isfinite(d1))
        {
            e.rate=(d1-d)/rate_step;
            e.have_rate=true;
        }
    }
    cache[sat]=e;
    if(rate)*rate=e.rate;
    return e.d;
}

}
