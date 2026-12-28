#include "sim.h"
#include "bdgim.h"
#include "beidou_bcnav1.h"
#include "coords.h"
#include "galileo_inav.h"
#include "gps_lnav.h"
#include "gps_cnav2.h"
#include "gps_l1c_codes.h"
#include "klobuchar.h"
#include "nequick.h"
#include "gps_time.h"
#include "troposphere.h"
#include "satpos.h"
#include "sbas.h"
#include "signal_def.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <random>
#include <stdexcept>
#include <thread>

namespace gnss {

static const double F_L1=1575.42e6;
static const double OMEGAE_DOT=7.2921151467e-5;
static const double GAL_CS25_SIGN[25]={1,1,-1,-1,-1,1,1,1,1,1,1,1,-1,1,-1,1,-1,-1,1,-1,-1,1,1,-1,1};//1-2*"0011100000001010110110010"
static const double DEG=PI/180;

//---- scenario

//the sv's clock offset at system time t (IS-GPS-200 20.3.3.3.3.1, the
//Galileo ICD 5.1.4 and BDS-SIS-ICD-B1C 7.7), what the receiver takes off:
//af0..af2 about toc, relativity, and TGD (GPS), BGD(E1,E5b) (Galileo) or
//B1C's pilot's TGD (BeiDou)
static double sv_clock(const Ephemeris &e,double t)
{
    const bool gal=e.sat.system==System::Galileo,bds=e.sat.system==System::BeiDou;
    const double GM=(gal||bds)?3.986004418e14:3.986005e14;
    double tc=t-e.toc;
    if(tc>302400)tc-=604800;
    else if(tc<-302400)tc+=604800;
    double tk=t-e.toe;
    if(tk>302400)tk-=604800;
    else if(tk<-302400)tk+=604800;
    double a=e.sqrtA*e.sqrtA;
    double M=e.m0+(std::sqrt(GM/(a*a*a))+e.dn)*tk;
    double E=M;
    for(int i=0;i<30;i++)E=M+e.e*std::sin(E);
    double F=-2*std::sqrt(GM)/(SPEED_OF_LIGHT*SPEED_OF_LIGHT);
    const double tgd=gal?e.bgd_e1e5b:((bds&&std::isfinite(e.tgd_b1cp))?e.tgd_b1cp:e.tgd);
    return e.af0+e.af1*tc+e.af2*tc*tc+F*e.e*e.sqrtA*std::sin(E)-tgd;
}

//the writeup's SV7 (octave/gps/test/writeup_sv7.20n)
static Ephemeris writeup_sv7()
{
    Ephemeris e;
    e.sat={System::GPS,7};
    e.af0=-4.009623080492e-04;e.af1=-7.844391802792e-12;e.af2=0;
    e.iode=48;e.crs=4.618750000000e+01;e.dn=5.119141804232e-09;e.m0=1.141822219307e+00;
    e.cuc=2.570450305939e-06;e.e=1.422125415411e-02;e.cus=6.934627890587e-06;e.sqrtA=5.153633096695e+03;
    e.toe=7.918400000000e+04;e.cic=-1.117587089539e-07;e.omg0=-2.819485670004e+00;e.cis=2.086162567139e-07;
    e.i0=9.528126446312e-01;e.crc=2.453437500000e+02;e.w=-2.361589094236e+00;e.odot=-8.528569534868e-09;
    e.idot=7.000291590243e-11;e.week=2129;
    e.ura=2;e.health=0;e.tgd=-1.117587089539e-08;e.iodc=48;
    e.toc=e.toe;
    e.source="sim";
    return e;
}

static void sat_aer(const Ephemeris &e,int week,double tow,const double lla[3],double &az,double &el)
{
    double S[3],b;
    SatPosOptions opt;
    satellite_position(e,week,tow,false,opt,S,b);
    double r;
    ecef_to_aer(S[0],S[1],S[2],lla[0],lla[1],lla[2],az,el,r);
}

//picks omg0 and m0 so the satellite is at azimuth az and elevation el at tow
static void place_satellite(Ephemeris &e,int week,double tow,const double lla[3],double az,double el)
{
    auto miss=[&](double omg0,double m0)
    {
        Ephemeris t=e;
        t.omg0=omg0;
        t.m0=m0;
        double a,l;
        sat_aer(t,week,tow,lla,a,l);
        //angle between the two directions
        double ux=std::cos(l*DEG)*std::sin(a*DEG),uy=std::cos(l*DEG)*std::cos(a*DEG),uz=std::sin(l*DEG);
        double vx=std::cos(el*DEG)*std::sin(az*DEG),vy=std::cos(el*DEG)*std::cos(az*DEG),vz=std::sin(el*DEG);
        return std::acos(std::max(-1.0,std::min(1.0,ux*vx+uy*vy+uz*vz)));
    };
    double best=1e9,bo=0,bm=0;
    for(int i=0;i<72;i++)for(int j=0;j<72;j++)
    {
        double o=-PI+i*5*DEG,m=-PI+j*5*DEG;
        double d=miss(o,m);
        if(d<best){best=d;bo=o;bm=m;}
    }
    for(double step:{1.0,0.2,0.04})
    {
        double co=bo,cm=bm;
        for(int i=-6;i<=6;i++)for(int j=-6;j<=6;j++)
        {
            double o=co+i*step*DEG,m=cm+j*step*DEG;
            double d=miss(o,m);
            if(d<best){best=d;bo=o;bm=m;}
        }
    }
    e.omg0=std::remainder(bo,2*PI);
    e.m0=std::remainder(bm,2*PI);
}

void SimScenario::add_qzss(int prn,double cn0,bool l1c,bool l1c_only)
{
    //(as test_qzss: an inclined geosynchronous orbit, the node and mean
    //anomaly that put it highest over the receiver at t0)
    Ephemeris q=sats.empty()?standard().sats[0].eph:sats[0].eph;
    q.sat.system=System::GPS;
    q.sat.prn=prn;
    q.sqrtA=std::sqrt(42164.17e3);
    q.e=0.075;
    q.i0=43*PI/180;
    q.w=-PI/2;
    q.idot=0;
    q.dn=0;
    q.adot=0;
    q.dndot=0;
    q.cuc=q.cus=q.crc=q.crs=q.cic=q.cis=0;
    q.toe=q.toc=79200;
    q.iode=37;
    q.iodc=37;
    q.health=0;
    q.isc_l1ca=0;//(QZSS's ISCs are from L1C/A)
    double rx[3];
    receiver_ecef(rx);
    double best=-90,bo=0,bm=0;
    SatPosOptions opt;
    //(and 20 degrees from the QZSS satellites already there, seen from the receiver)
    std::vector<std::array<double,3>> others;
    for(const SimSat &x:sats)if(x.eph.sat.qzss())
    {
        double p[3],b;
        satellite_position(x.eph,week,t0,false,opt,p,b);
        const double d=std::sqrt((p[0]-rx[0])*(p[0]-rx[0])+(p[1]-rx[1])*(p[1]-rx[1])+(p[2]-rx[2])*(p[2]-rx[2]));
        others.push_back({(p[0]-rx[0])/d,(p[1]-rx[1])/d,(p[2]-rx[2])/d});
    }
    for(int a=0;a<72;a++)for(int m=0;m<72;m++)
    {
        q.omg0=-PI+a*PI/36;
        q.m0=-PI+m*PI/36;
        double p[3],b,az,el,r;
        satellite_position(q,week,t0,false,opt,p,b);
        ecef_to_aer(p[0],p[1],p[2],rx_lla[0],rx_lla[1],rx_lla[2],az,el,r);
        bool apart=true;
        for(const auto &o:others)apart&=((o[0]*(p[0]-rx[0])+o[1]*(p[1]-rx[1])+o[2]*(p[2]-rx[2]))/r<std::cos(20*PI/180));
        if(apart&&(el>best))
        {
            best=el;
            bo=q.omg0;
            bm=q.m0;
        }
    }
    q.omg0=bo;
    q.m0=bm;
    SimSat j;
    j.eph=q;
    j.cn0=cn0;
    j.l1c=l1c;
    j.l1c_only=l1c_only;
    sats.push_back(j);
}

SimScenario SimScenario::standard()
{
    SimScenario s;
    //t0 is 3 s before frame 2717 (2717 mod 25 = 17 so its subframe 4 is page 18)
    s.t0=30.0*2717-3;

    s.iono.alpha[0]=1.2107e-08;s.iono.alpha[1]=0;s.iono.alpha[2]=-1.1921e-07;s.iono.alpha[3]=0;
    s.iono.beta[0]=9.4208e+04;s.iono.beta[1]=0;s.iono.beta[2]=-1.9661e+05;s.iono.beta[3]=0;
    s.iono.valid=true;
    s.utc.A0=0;s.utc.A1=6.217248937901e-15;s.utc.tot=147456;s.utc.wnt=2129;
    s.utc.dt_ls=18;s.utc.wn_lsf=2185;s.utc.dn=7;s.utc.dt_lsf=18;s.utc.valid=true;

    //GPS: the writeup's SV7 with its orbit moved round as make_test_signal.m
    //(PRNs 19 and 18 instead of 1 and 21 so the first two frames' subframe 5
    //pages are their almanacs)
    //                    prn   dM0   dOMEGA0  af0           af1          TGD          C/N0
    const double gps[6][7]={{ 7,  0.0,  0.0, -4.009623e-4, -7.844e-12, -1.117587e-8, 48},
                            { 8, -0.3, -0.9,  2.1e-4,       3.2e-12,    5.1e-9,      44},
                            {28,  0.6, -0.9, -6.5e-5,      -1.1e-12,   -8.4e-9,      47},
                            {30,  0.9, -0.3,  5.3e-4,       6.0e-12,    2.3e-9,      43},
                            {19,  0.3,  0.6,  8.133919e-4, -2.728e-12,  5.122e-9,    45},
                            {18, -0.6,  0.9, -2.2e-4,      -4.0e-12,   -1.4e-8,      46}};
    Ephemeris base=writeup_sv7();
    for(auto &g:gps)
    {
        SimSat ss;
        ss.eph=base;
        ss.eph.sat.prn=(int)g[0];
        ss.eph.m0=base.m0+g[1];
        ss.eph.omg0=base.omg0+g[2];
        ss.eph.af0=g[3];
        ss.eph.af1=g[4];
        ss.eph.af2=0;
        ss.eph.tgd=g[5];
        ss.cn0=g[6];
        s.sats.push_back(ss);
    }

    //Galileo: made up orbits (nominal size and inclination) put where we
    //want them in the sky half way through
    //                    prn  az   el   af0          af1        BGD E1E5a  BGD E1E5b  C/N0
    const double gal[4][8]={{11,  40, 62, -5.21e-4,    1.3e-12,  -1.02e-8,  -1.12e-8,  47},
                            {12, 150, 38,  3.07e-4,   -2.1e-12,   2.3e-9,    2.6e-9,   45},
                            {24, 250, 50,  1.15e-3,    4.0e-13,  -4.4e-9,   -4.9e-9,   46},
                            {25, 320, 28, -8.8e-5,    -6.5e-12,   6.1e-9,    6.8e-9,   44}};
    for(int k=0;k<4;k++)
    {
        const double *g=gal[k];
        SimSat ss;
        Ephemeris &e=ss.eph;
        e.sat={System::Galileo,(int)g[0]};
        e.sqrtA=5440.61+0.013*k;
        e.e=0.00021+0.00017*k;
        e.i0=(56.0+0.4*k-0.6)*DEG;
        e.w=-0.7+0.9*k;
        e.dn=3.1e-9-0.2e-9*k;
        e.odot=-5.62e-9+0.03e-9*k;
        e.idot=1.6e-10-0.9e-10*k;
        e.cuc=-2.6e-6+1.1e-6*k;e.cus=7.3e-6-1.9e-6*k;
        e.crc=181.5+17*k;e.crs=-58.25+31*k;
        e.cic=1.9e-8+3e-8*k;e.cis=-4.1e-8+2e-8*k;
        e.toe=79200;//a multiple of 60
        e.toc=e.toe;
        e.week=s.week;
        e.iode=31+k;
        e.ura=107;
        e.health=0;
        e.af0=g[3];e.af1=g[4];e.af2=0;
        e.bgd_e1e5a=g[5];e.bgd_e1e5b=g[6];
        e.source="sim";
        place_satellite(e,s.week,s.t0+s.duration/2,s.rx_lla,g[1],g[2]);
        ss.cn0=g[7];
        s.sats.push_back(ss);
    }

    s.gal_ai[0]=55.75;s.gal_ai[1]=0.2734375;s.gal_ai[2]=0.003814697265625;
    s.gal_utc.A0=-2.7939677238e-9;s.gal_utc.A1=-8.881784197e-16;s.gal_utc.dt_ls=18;
    s.gal_utc.tot=86400;s.gal_utc.wnt=s.week-1024;s.gal_utc.wn_lsf=s.week-1024+56;s.gal_utc.dn=7;s.gal_utc.dt_lsf=18;
    s.gal_utc.valid=true;
    s.ggto.A0G=20e-9;s.ggto.A1G=2.2e-15;s.ggto.t0G=79200;s.ggto.wn0G=s.week-1024;s.ggto.valid=true;

    //almanacs from the ephemerides
    for(const SimSat &ss:s.sats)
    {
        if(ss.eph.sat.system==System::GPS)s.gps_almanac.push_back(almanac_from_ephemeris(ss.eph,20*4096,s.week));
        else s.gal_almanac.push_back(almanac_from_ephemeris(ss.eph,136*600,s.week));
    }

    s.quantize();
    return s;
}

SimScenario SimScenario::with_beidou(int n_bds,bool gps_gal)
{
    SimScenario s=standard();
    s.duration=60;
    if(!gps_gal)
    {
        s.sats.clear();
        s.gps_almanac.clear();
        s.gal_almanac.clear();
    }
    //BDT-GPS (less its 14 s), BDT-UTC and BDGIM's coefficients (those
    //broadcast on 2026-11-26), which everyone's ionosphere is from
    s.bgto.A0=25e-9;
    s.bgto.A1=1.5e-15;
    s.bgto.A2=0;
    s.bgto.wn0=s.week-1356;
    s.bgto.t0=(int)(std::floor((s.t0-14)/16)*16);
    s.bgto.valid=true;
    s.bds_utc.A0=-1.9e-9;
    s.bds_utc.A1=0;
    s.bds_utc.dt_ls=4;
    s.bds_utc.tot=57600;
    s.bds_utc.wnt=s.week;
    s.bds_utc.wn_lsf=s.week+20;
    s.bds_utc.dn=7;
    s.bds_utc.dt_lsf=4;
    s.bds_utc.valid=true;
    const double alpha[9]={20.0,-3.5,7.625,4.625,-7.25,0.25,-0.5,1.875,0.625};
    for(int k=0;k<9;k++)s.bds_iono.alpha[k]=alpha[k];
    s.bds_iono.valid=true;
    s.iono_model="bdgim";
    //BDS-3 MEOs put where we want them in the sky half way through. B1C's
    //TGDs as big as the real ones (tens of ns), both signs
    //                     prn   az   el  af0        af1        TGD B1Cp   C/N0
    const double bds[8][7]={{21,  35,  64,  4.21e-4,  1.1e-12,   1.49e-8,  46},
                            {22, 115,  41, -2.77e-4, -3.0e-12,   1.74e-8,  45},
                            {26, 205,  52,  6.80e-4,  2.2e-12,   1.7e-10,  47},
                            {36, 285,  33, -9.10e-4, -1.8e-12,  -1.77e-8,  44},
                            {39, 345,  27,  1.53e-4,  4.0e-13,   2.66e-8,  43},
                            {42, 165,  72, -3.33e-4,  2.9e-12,  -2.72e-8,  46},
                            {24, 250,  18,  7.70e-5, -6.0e-13,   5.0e-9,   41},
                            {33,  80,  22, -6.0e-4,   1.4e-12,  -9.0e-9,   42}};
    const double bdt_mid=s.t0+s.duration/2-14;
    for(int k=0;k<std::min(n_bds,8);k++)
    {
        const double *b=bds[k];
        SimSat ss;
        Ephemeris &e=ss.eph;
        e.sat={System::BeiDou,(int)b[0]};
        e.sqrtA=5282.62+0.011*k;
        e.e=0.00048+0.00019*k;
        e.i0=(55.1+0.35*k-1.2)*DEG;
        e.w=-0.4+0.8*k;
        e.dn=3.6e-9-0.15e-9*k;
        e.odot=-6.6e-9+0.04e-9*k;
        e.idot=-1.2e-10+0.6e-10*k;
        e.cuc=-1.9e-6+0.8e-6*k;e.cus=8.1e-6-1.7e-6*k;
        e.crc=172.0+11*k;e.crs=-41.5+23*k;
        e.cic=2.3e-8-1.1e-8*k;e.cis=-3.2e-8+1.7e-8*k;
        //(B-CNAV1's rates of the semi-major axis and of the mean motion's correction)
        e.adot=0.0031-0.0011*k;
        e.dndot=(2.1-0.7*k)*1e-14;
        e.toe=std::floor(bdt_mid/3600)*3600;//BDT, a multiple of 300
        e.toc=e.toe;
        e.week=s.week;//(BDT's week, GPS's numbering)
        e.iode=17+k;
        e.iodc=(int)e.iode+256;
        e.health=0;
        e.af0=b[3];e.af1=b[4];e.af2=0;
        e.tgd_b1cp=b[5];
        e.tgd=e.tgd_b1cp;
        e.tgd2=b[5]*0.4;
        e.source="sim";
        place_satellite(e,s.week,bdt_mid,s.rx_lla,b[1],b[2]);
        ss.cn0=b[6];
        s.sats.push_back(ss);
        s.bds_almanac.push_back(almanac_from_ephemeris(e,std::floor(bdt_mid/4096)*4096,s.week));
    }
    s.quantize();
    return s;
}

//B-CNAV1 subframe 3 of frame number frame (counting 18 s of BDT from the
//start of BDT's week sc.week-1356): SimScenario::bds_pages, from the first
//frame that starts in the scenario
static BcnavSf3 bds_page_of(const SimScenario &sc,long long frame_abs,int health)
{
    BcnavSf3 p;
    const long long n=(long long)sc.bds_pages.size();
    const long long frame=frame_abs-(long long)std::ceil((sc.t0-14)/18);
    p.page=(n>0)?sc.bds_pages[(size_t)(((frame%n)+n)%n)]:1;
    p.hs=health?1:0;
    p.sismai=0;
    const long long round=(n>0)?((frame-((frame%n)+n)%n)/n):frame;//(the times round the schedule so far)
    if(p.page==1)
    {
        p.iono=sc.bds_iono;
        p.have_iono=sc.bds_iono.valid;
        p.utc=sc.bds_utc;
        p.have_utc=sc.bds_utc.valid;
    }
    else if(p.page==3)
    {
        p.gnss_id=sc.bgto.valid?1:0;
        p.bgto=sc.bgto;
        p.have_bgto=sc.bgto.valid;
    }
    else if(!sc.bds_almanac.empty())
    {
        //(page type 2: the next 4, page type 4: the next one)
        const long long m=(long long)sc.bds_almanac.size();
        const int per=(p.page==2)?4:1;
        for(int j=0;j<std::min<long long>(per,m);j++)p.almanacs.push_back(sc.bds_almanac[(size_t)(((round*per+j)%m+m)%m)]);
    }
    return p;
}

static GalileoIono gal_iono_of(const SimScenario &s)
{
    GalileoIono g;
    g.ai0=s.gal_ai[0];g.ai1=s.gal_ai[1];g.ai2=s.gal_ai[2];
    g.valid=true;
    return g;
}

static GalileoUtc gal_utc_of(const SimScenario &s)
{
    GalileoUtc u;
    u.A0=s.gal_utc.A0;u.A1=s.gal_utc.A1;u.dt_ls=s.gal_utc.dt_ls;u.t0t=s.gal_utc.tot;
    u.wn0t=s.gal_utc.wnt;u.wn_lsf=s.gal_utc.wn_lsf;u.dn=s.gal_utc.dn;u.dt_lsf=s.gal_utc.dt_lsf;
    u.valid=true;
    return u;
}

static GalileoGgto gal_ggto_of(const SimScenario &s)
{
    GalileoGgto g;
    g.A0G=s.ggto.A0G;g.A1G=s.ggto.A1G;g.t0G=s.ggto.t0G;g.wn0G=s.ggto.wn0G;
    g.valid=true;
    return g;
}

void SimScenario::quantize()
{
    const bool all_ok[10]={true,true,true,true,true,true,true,true,true,true};
    int how_tow=(int)(t0/6)+1;
    const int gst_week=week-1024;
    std::map<int,Almanac> gps_alm_out;
    bool gps_iono_done=false;
    for(SimSat &ss:sats)
    {
        Ephemeris &e=ss.eph;
        if(e.sat.system==System::GPS)
        {
            e.iodc=(int)e.iode;
            GpsLnavParser p(e.sat.prn);
            p.approx_week=week;
            Ephemeris got;
            bool have=false;
            p.on_ephemeris=[&](const Ephemeris &x){got=x;have=true;};
            p.on_iono_utc=[&](const IonoParams &io,const UtcParams &u){iono=io;utc=u;};
            p.on_almanac=[&](const Almanac &a){gps_alm_out[a.sat.prn]=a;};
            uint32_t w[10];
            for(int sf=1;sf<=3;sf++)
            {
                gps_lnav_build_subframe(sf,how_tow,0,e,gps_almanac,iono,utc,week,w);
                p.add_subframe(w,all_ok);
            }
            if(!have)throw std::runtime_error("SimScenario::quantize: GPS ephemeris didn't round trip for "+e.sat.str());
            got.source="sim";
            //(the ISCs, which LNAV doesn't carry: L1C's CNAV-2 does)
            got.isc_l1cp=e.isc_l1cp;
            got.isc_l1cd=e.isc_l1cd;
            got.isc_l1ca=e.isc_l1ca;
            got.isc_l2c=e.isc_l2c;
            got.isc_l5i5=e.isc_l5i5;
            got.isc_l5q5=e.isc_l5q5;
            e=got;
            if(!gps_iono_done)
            {
                //page 18 and all the almanac pages
                for(int frame=0;frame<25;frame++)
                {
                    for(int sf=4;sf<=5;sf++)
                    {
                        gps_lnav_build_subframe(sf,how_tow,frame,e,gps_almanac,iono,utc,week,w);
                        p.add_subframe(w,all_ok);
                    }
                }
                gps_iono_done=true;
            }
        }
        else if(e.sat.system==System::BeiDou)
        {
            //(subframe 2 of a frame in the hour of toe)
            Ephemeris got;
            int wn,how;
            const int bdt_week=e.week-1356;
            if(!bcnav1_parse_sf2(bcnav1_make_sf2(e,bdt_week,(int)(e.toe/3600),3),e.sat.prn,got,wn,how))
                throw std::runtime_error("SimScenario::quantize: BeiDou ephemeris didn't round trip for "+e.sat.str());
            got.week=e.week;
            got.health=e.health;
            got.source="sim";
            e=got;
        }
        else
        {
            GalileoEphemerisBuilder b;
            int tow=(int)t0|1;
            for(int t=1;t<=4;t++)b.add(galileo_make_wt(t,e,gst_week,tow,gal_iono_of(*this),gal_utc_of(*this),gal_ggto_of(*this)));
            if(!b.complete())throw std::runtime_error("SimScenario::quantize: Galileo ephemeris didn't round trip for "+e.sat.str());
            Ephemeris got=b.make(e.sat.prn);
            GalileoIono io;
            int hs,wn,tw;
            galileo_parse_wt5(galileo_make_wt(5,e,gst_week,tow,gal_iono_of(*this),gal_utc_of(*this),gal_ggto_of(*this)),io,got.bgd_e1e5a,got.bgd_e1e5b,hs,wn,tw);
            got.week=e.week;
            got.health=e.health;
            got.source="sim";
            e=got;
            gal_ai[0]=io.ai0;gal_ai[1]=io.ai1;gal_ai[2]=io.ai2;
            GalileoUtc u;
            if(galileo_parse_wt6(galileo_make_wt(6,e,gst_week,tow,io,gal_utc_of(*this),gal_ggto_of(*this)),u,tw))
            {
                gal_utc.A0=u.A0;
                gal_utc.A1=u.A1;
            }
            GalileoGgto g;
            if(galileo_parse_wt10_ggto(galileo_make_wt(10,e,gst_week,tow,io,gal_utc_of(*this),gal_ggto_of(*this)),g))
            {
                ggto.A0G=g.A0G;
                ggto.A1G=g.A1G;
            }
        }
    }
    //BeiDou's subframe 3 pages: the ionosphere and UTC, BGTO, the midi almanacs
    if(bds_iono.valid||bds_utc.valid)
    {
        BcnavSf3 p,got;
        p.page=1;
        p.iono=bds_iono;
        p.utc=bds_utc;
        if(!bcnav1_parse_sf3(bcnav1_make_sf3(p),got))throw std::runtime_error("SimScenario::quantize: BeiDou page type 1 didn't round trip");
        if(bds_iono.valid)bds_iono=got.iono;
        if(bds_utc.valid)bds_utc=got.utc;
    }
    if(bgto.valid)
    {
        BcnavSf3 p,got;
        p.page=3;
        p.gnss_id=1;
        p.bgto=bgto;
        if(!bcnav1_parse_sf3(bcnav1_make_sf3(p),got)||!got.have_bgto)throw std::runtime_error("SimScenario::quantize: BeiDou BGTO didn't round trip");
        bgto=got.bgto;
    }
    for(Almanac &a:bds_almanac)
    {
        BcnavSf3 p,got;
        p.page=4;
        p.almanacs.push_back(a);
        if(!bcnav1_parse_sf3(bcnav1_make_sf3(p),got)||(got.almanacs.size()!=1))throw std::runtime_error("SimScenario::quantize: BeiDou almanac didn't round trip for "+a.sat.str());
        a=got.almanacs[0];
    }
    if(!gps_almanac.empty())
    {
        std::vector<Almanac> out;
        for(const Almanac &a:gps_almanac)
        {
            auto it=gps_alm_out.find(a.sat.prn);
            if(it==gps_alm_out.end())throw std::runtime_error("SimScenario::quantize: GPS almanac didn't round trip for "+a.sat.str());
            out.push_back(it->second);
        }
        gps_almanac=out;
    }
    if(!gal_almanac.empty())
    {
        std::map<int,Almanac> got;
        GalileoAlmanacAssembler as;
        as.on_almanac=[&](const Almanac &a){got[a.sat.prn]=a;};
        for(size_t k=0;k<gal_almanac.size();k+=3)
        {
            std::vector<Almanac> three(gal_almanac.begin()+k,gal_almanac.begin()+std::min(k+3,gal_almanac.size()));
            Almanac empty;
            empty.sat={System::Galileo,0};
            while(three.size()<3)three.push_back(empty);
            int wna=(three[0].week-1024)&3;
            for(const GalileoWord &w:galileo_make_almanac_words(three,gal_ioda,wna,(int)three[0].toa,gal_ggto_of(*this)))as.add(w,gst_week);
        }
        std::vector<Almanac> out;
        for(const Almanac &a:gal_almanac)
        {
            auto it=got.find(a.sat.prn);
            if(it==got.end())throw std::runtime_error("SimScenario::quantize: Galileo almanac didn't round trip for "+a.sat.str());
            out.push_back(it->second);
        }
        gal_almanac=out;
    }
}

void SimScenario::shift_time(double dt)
{
    auto move=[&](double &t,int &w)
    {
        t+=dt;
        while(t>=604800)
        {
            t-=604800;
            w++;
        }
        while(t<0)
        {
            t+=604800;
            w--;
        }
    };
    move(t0,week);
    for(SimSat &ss:sats)
    {
        Ephemeris &e=ss.eph;
        int wc=e.week;
        double toc=e.toc;
        move(toc,wc);
        move(e.toe,e.week);
        e.toc=toc;
        //(the node is from the week's start in an earth fixed frame: it
        //turns with the earth's rate, the system's own)
        const double we=(e.sat.system==System::BeiDou)?7.2921150e-5:OMEGAE_DOT;
        e.omg0=std::remainder(e.omg0+we*dt,2*PI);
    }
    //the almanacs again, for the new time
    const double toa_gps=std::floor(t0/4096)*4096,toa_gal=std::floor(t0/600)*600;
    gps_almanac.clear();
    gal_almanac.clear();
    bds_almanac.clear();
    for(const SimSat &ss:sats)
    {
        if(ss.eph.sat.system==System::GPS)gps_almanac.push_back(almanac_from_ephemeris(ss.eph,toa_gps,week));
        else if(ss.eph.sat.system==System::Galileo)gal_almanac.push_back(almanac_from_ephemeris(ss.eph,toa_gal,week));
        else bds_almanac.push_back(almanac_from_ephemeris(ss.eph,toa_gps,week));
    }
    if(bgto.valid)
    {
        bgto.t0=(int)(std::floor((t0-14)/16)*16);
        bgto.wn0=week-1356;
    }
    ggto.t0G=std::floor(t0/3600)*3600;
    ggto.wn0G=week-1024;
    quantize();
}

EphemerisStore SimScenario::store() const
{
    EphemerisStore st;
    for(const SimSat &ss:sats)st.add(ss.eph);
    st.gps_iono=iono;
    for(int k=0;k<3;k++)st.gal_iono.ai[k]=gal_ai[k];
    st.gal_iono.valid=true;
    st.gps_utc=utc;
    st.gal_utc=gal_utc;
    st.ggto=ggto;
    st.bds_iono=bds_iono;
    st.bds_utc=bds_utc;
    st.bgto_gps=bgto;
    return st;
}

void SimScenario::receiver_ecef(double xyz[3]) const
{
    lla_to_ecef(rx_lla[0],rx_lla[1],rx_lla[2],xyz[0],xyz[1],xyz[2]);
}

void SimScenario::receiver_ecef_at(double t,double xyz[3],double vel[3]) const
{
    receiver_ecef(xyz);
    const double w=(rx_swing_period>0)?2*PI/rx_swing_period:0;
    const bool moving=t>rx_move_after;
    t=std::max(0.0,t-rx_move_after);
    //(rx_ramp: the speed s times its own, s going from 0 to 1 as half a
    //cosine, so the acceleration has no step; pt the distance's time)
    double s=1,sd=0,pt=t;
    if(rx_ramp>0)
    {
        if(t<rx_ramp)
        {
            s=0.5*(1-std::cos(PI*t/rx_ramp));
            sd=0.5*PI/rx_ramp*std::sin(PI*t/rx_ramp);
            pt=0.5*t-0.5*rx_ramp/PI*std::sin(PI*t/rx_ramp);
        }
        else pt=t-0.5*rx_ramp;
    }
    double enu[3]={rx_vel_enu[0]*pt+rx_swing*s*std::sin(w*t),rx_vel_enu[1]*pt,rx_vel_enu[2]*pt};
    double venu[3]={rx_vel_enu[0]*s+rx_swing*(sd*std::sin(w*t)+s*w*std::cos(w*t)),rx_vel_enu[1]*s,rx_vel_enu[2]*s};
    if(!moving)for(int j=0;j<3;j++)venu[j]=0;
    double la=rx_lla[0]*PI/180,lo=rx_lla[1]*PI/180;
    //columns of the ENU to ECEF rotation
    const double E[3]={-std::sin(lo),std::cos(lo),0};
    const double N[3]={-std::sin(la)*std::cos(lo),-std::sin(la)*std::sin(lo),std::cos(la)};
    const double U[3]={std::cos(la)*std::cos(lo),std::cos(la)*std::sin(lo),std::sin(la)};
    for(int j=0;j<3;j++)
    {
        xyz[j]+=E[j]*enu[0]+N[j]*enu[1]+U[j]*enu[2];
        if(vel)vel[j]=E[j]*venu[0]+N[j]*venu[1]+U[j]*venu[2];
    }
}

double SimScenario::elevation(size_t sat_index,double tow) const
{
    const Ephemeris &e=sats.at(sat_index).eph;
    double t=tow;
    if(e.sat.system==System::Galileo)t+=ggto.offset(week,tow);
    else if(e.sat.system==System::BeiDou)t+=-14+bgto.offset(week,tow);
    double az,el;
    sat_aer(e,week,t,rx_lla,az,el);
    return el;
}

//---- the signal

struct SimSource::SatData
{
    int src=-1;               //its satellite in sc.sats
    bool gal=false;
    bool bds=false;
    bool l1c=false;           //the satellite's L1C (GPS or QZSS), after the C/A ones
    bool silent=false;        //(C/A not sent: an L1C only satellite)
    double l1c_phase=0;       //(L1C: SimSat::l1c_phase, from l1c_phase_from)
    double l1c_phase_from=0,l1c_phase_ramp=0;
    std::vector<float> sec;   //BeiDou: the pilot's secondary code (1800, +-1)
    double amp=0;
    double off_from=-1,off_to=-1;//s: blocked
    double cn0=0,fade_from=-1,fade_rate=0,fade_to=0;
    std::vector<SimDip> dips;
    std::vector<double> flips;//(SimSat::flips: C/A's alone)
    double mp_amp=0,mp_delay=0,mp_rate=0;//multipath (SimSat)
    std::vector<float> code_b;//GPS: the C/A code, Galileo: E1-B, BeiDou: B1C's data
    std::vector<float> code_c;//Galileo E1-C, BeiDou: B1C's pilot
    int code_len=0;
    double chip_rate=0;
    double sym_t0=0;          //system time of symbol 0 (and code epoch 0)
    int epochs_per_symbol=1;
    std::vector<int8_t> sym;  //+-1
    //delay grid
    std::vector<double> tau,iono,tropo,dtsv,ggto,d_code,d_carr,el,az;
    std::vector<double> sx,sy,sz;
};

static const double GRID_T0=-0.1;
static const double GRID_H=0.01;

static uint64_t splitmix64(uint64_t x)
{
    x+=0x9E3779B97F4A7C15ull;
    x=(x^(x>>30))*0xBF58476D1CE4E5B9ull;
    x=(x^(x>>27))*0x94D049BB133111EBull;
    return x^(x>>31);
}

static const int GAUSS_BITS=18;

//the SBAS message of slot m, sent at GPS time of week t (SimScenario::sbas_prn):
//the PRN mask every 30 s, fast corrections every 6 s, and in between, round
//and round, the long term corrections, the grid's masks and its vertical
//delays near the receiver. The clock errors (and its network time) are 0.6
//long term and 0.4 fast
static std::vector<uint8_t> sbas_message_of(const SimScenario &sc,int m,double t)
{
    std::vector<const SimSat*> gps;
    for(const SimSat &x:sc.sats)if((x.eph.sat.system==System::GPS)&&!x.eph.sat.qzss())gps.push_back(&x);
    std::sort(gps.begin(),gps.end(),[](const SimSat *a,const SimSat *b){return a->eph.sat.prn<b->eph.sat.prn;});
    if(gps.size()>12)gps.resize(12);
    std::vector<int> mask;
    for(const SimSat *x:gps)mask.push_back(x->eph.sat.prn);
    mask.push_back(sc.sbas_prn);
    //the grid points within 20 degrees of latitude and 30 of longitude
    struct BandMask
    {
        int band;
        std::vector<int> bits;
        std::vector<std::pair<int,int>> pts;
    };
    std::vector<BandMask> bm;
    const double g_lat=std::isfinite(sc.sbas_grid_lat)?sc.sbas_grid_lat:sc.rx_lla[0];
    const double g_lon=std::isfinite(sc.sbas_grid_lon)?sc.sbas_grid_lon:sc.rx_lla[1];
    for(int band=0;band<=8;band++)
    {
        BandMask b;
        b.band=band;
        b.bits.assign(201,0);
        for(int i=1;i<=SbasCorrections::igp_bits(band);i++)
        {
            int la,lo;
            if(!SbasCorrections::igp_of(band,i,la,lo))continue;
            const double dlon=std::remainder(lo-g_lon,360.0);
            if((std::abs(la-g_lat)<=20)&&(std::abs(dlon)<=30))
            {
                b.bits[(size_t)(i-1)]=1;
                b.pts.push_back({la,lo});
            }
        }
        if(!b.pts.empty())bm.push_back(b);
    }
    std::vector<std::pair<int,int>> list;
    for(int i=0;i<(int)(gps.size()+3)/4;i++)list.push_back({25,i});
    for(int i=0;i<(int)bm.size();i++)list.push_back({18,i});
    for(int i=0;i<(int)bm.size();i++)for(int k=0;k<(int)(bm[(size_t)i].pts.size()+14)/15;k++)list.push_back({26,100*i+k});
    int type=2,idx=0;
    if(m%6==0)type=2;
    else if(m%30==1)type=1;
    else
    {
        int k=0;
        for(int j=0;j<m;j++)if(!((j%6==0)||(j%30==1)))k++;
        type=list[(size_t)(k%(int)list.size())].first;
        idx=list[(size_t)(k%(int)list.size())].second;
    }
    std::vector<uint8_t> data;
    if(type==1)data=sbas_make::mt1(mask,0);
    else if(type==2)
    {
        std::vector<double> prc(13,0);
        std::vector<int> udrei(13,15);
        for(size_t i=0;i<gps.size();i++)
        {
            prc[i]=0.4*(gps[i]->clock_error+sc.sbas_network_time);
            udrei[i]=4;
        }
        data=sbas_make::mt2_5((m/6)%3,0,prc,udrei);
    }
    else if(type==25)
    {
        sbas_make::LongTerm lt[4];
        for(int j=0;j<4;j++)
        {
            const size_t i=(size_t)(4*idx+j);
            if(i>=gps.size())continue;
            lt[j].entry=(int)i+1;
            lt[j].iode=(int)std::lround(gps[i]->eph.iode);
            for(int a=0;a<3;a++)lt[j].dpos[a]=gps[i]->orbit_error[a];
            lt[j].daf0=0.6*(gps[i]->clock_error+sc.sbas_network_time)/SPEED_OF_LIGHT;
        }
        data=sbas_make::mt25(lt,0);
    }
    else if(type==18)data=sbas_make::mt18((int)bm.size(),bm[(size_t)idx].band,0,bm[(size_t)idx].bits);
    else
    {
        const BandMask &b=bm[(size_t)(idx/100)];
        const int block=idx%100;
        std::vector<double> givd;
        std::vector<int> givei;
        for(int i=0;i<15;i++)
        {
            const size_t j=(size_t)(15*block+i);
            if(j>=b.pts.size())break;
            const int la=b.pts[j].first,lo=b.pts[j].second;
            double v=0;
            if(sc.iono_delay&&(sc.iono_model=="klobuchar"))v=klobuchar(la,lo,90,0,t,sc.iono.alpha,sc.iono.beta);
            else if(sc.iono_delay)
            {
                int Y,M,D,hh,mm;
                double ss;
                calendar_from_gps_time(sc.week,t-18,Y,M,D,hh,mm,ss);
                NeQuickInput q;
                for(int k=0;k<3;k++)q.ai[k]=sc.gal_ai[k];
                q.month=M;
                q.ut=hh+mm/60.0+ss/3600.0;
                q.rx_lat=la;
                q.rx_lon=lo;
                q.rx_h=0;
                q.sat_lat=la;
                q.sat_lon=lo;
                q.sat_h=20200e3;
                const double stec=nequick_stec(q);
                v=std::isfinite(stec)?stec_to_delay_m(stec,1575.42e6):0;
            }
            givd.push_back(v*sc.iono_scale);
            givei.push_back(4);
        }
        data=sbas_make::mt26(b.band,block,0,givd,givei);
    }
    return sbas_frame(m%3,type,data);
}

SimSource::SimSource(const SimScenario &scenario,int threads):sc(scenario)
{
    total=std::llround(sc.duration*sc.Fs);
    if(threads<=0)threads=std::max(1,(int)std::thread::hardware_concurrency());
    pool.reset(new ParallelFor(threads));

    //noise table: complex noise of unit power
    gauss.resize((size_t)1<<GAUSS_BITS);
    std::mt19937 rng(sc.seed);
    std::normal_distribution<float> nd(0.0f,(float)std::sqrt(0.5));
    for(float &g:gauss)g=nd(rng);

    //(the true time the last sample is at, a little later with a slow crystal)
    const double t_last=std::max(sc.duration,sc.true_t(sc.duration));
    int ng=(int)std::ceil((t_last-2*GRID_T0)/GRID_H)+2;
    for(const SimSat &ss:sc.sats)
    {
        std::unique_ptr<SatData> d(new SatData);
        const Ephemeris &e=ss.eph;
        d->src=(int)sat.size();
        d->silent=ss.l1c_only;
        d->gal=e.sat.system==System::Galileo;
        d->bds=e.sat.system==System::BeiDou;
        const SignalDef &sd=signal_for(e.sat.system);
        std::vector<double> c=sd.code(e.sat.prn,false);
        d->code_b.assign(c.begin(),c.end());
        if(d->gal||d->bds)
        {
            c=sd.code(e.sat.prn,true);
            d->code_c.assign(c.begin(),c.end());
        }
        if(d->bds)
        {
            const std::vector<double> sec=beidou_b1c_secondary(e.sat.prn);
            d->sec.assign(sec.begin(),sec.end());
        }
        d->code_len=sd.prn_len;
        d->chip_rate=sd.chips_per_ms*1000;
        d->epochs_per_symbol=(d->gal||d->bds)?1:20;
        d->amp=std::sqrt(std::pow(10.0,ss.cn0/10)/sc.Fs);
        d->off_from=ss.off_from;
        d->off_to=ss.off_to;
        d->cn0=ss.cn0;
        d->mp_amp=ss.mp_amp;
        d->mp_delay=ss.mp_delay;
        d->mp_rate=ss.mp_rate;
        d->fade_from=ss.fade_from;
        d->fade_rate=ss.fade_rate;
        d->fade_to=ss.fade_to;
        d->dips=ss.dips;
        d->flips=ss.flips;
        sat.push_back(std::move(d));
    }
    //each satellite's L1C, after them (from the same satellite: src). Its
    //pilot and data scale amp (C/A's) in the sample loop
    for(size_t k=0;k<sc.sats.size();k++)
    {
        const SimSat &ss=sc.sats[k];
        if(!(ss.l1c||ss.l1c_only))continue;
        if((ss.eph.sat.system!=System::GPS)||!l1c_prn_ok(ss.eph.sat.prn))throw std::invalid_argument("SimSource: L1C is GPS's and QZSS's");
        std::unique_ptr<SatData> d(new SatData);
        d->src=(int)k;
        d->l1c=true;
        d->l1c_phase=ss.l1c_phase;
        d->l1c_phase_from=ss.l1c_phase_from;
        d->l1c_phase_ramp=ss.l1c_phase_ramp;
        const SignalDef &sd=gps_l1c();
        std::vector<double> c=sd.code(ss.eph.sat.prn,false);
        d->code_b.assign(c.begin(),c.end());
        c=sd.code(ss.eph.sat.prn,true);
        d->code_c.assign(c.begin(),c.end());
        const std::vector<double> ov=l1c_overlay(ss.eph.sat.prn);
        d->sec.assign(ov.begin(),ov.end());
        d->code_len=sd.prn_len;
        d->chip_rate=sd.chips_per_ms*1000;
        d->epochs_per_symbol=1;
        d->amp=std::sqrt(std::pow(10.0,ss.cn0/10)/sc.Fs);
        d->off_from=ss.off_from;
        d->off_to=ss.off_to;
        d->cn0=ss.cn0;
        d->mp_amp=ss.mp_amp;
        d->mp_delay=ss.mp_delay;
        d->mp_rate=ss.mp_rate;
        d->fade_from=ss.fade_from;
        d->fade_rate=ss.fade_rate;
        d->fade_to=ss.fade_to;
        d->dips=ss.dips;
        sat.push_back(std::move(d));
    }

    //delays on a grid (in parallel over the satellites)
    pool->run((int)sat.size(),[&](int k)
    {
        SatData &d=*sat[k];
        const Ephemeris &e=sc.sats[d.src].eph;
        SatPosOptions opt;
        for(auto *v:{&d.tau,&d.iono,&d.tropo,&d.dtsv,&d.ggto,&d.d_code,&d.d_carr,&d.el,&d.az,&d.sx,&d.sy,&d.sz})v->resize(ng);
        double zhd=0,zwd=0;
        tropo_zenith_standard(sc.rx_lla[0],sc.rx_lla[2],zhd,zwd);
        zwd=sc.tropo_zenith_wet;
        for(int g=0;g<ng;g++)
        {
            double t_rx=sc.t0+GRID_T0+g*GRID_H;
            double rx[3];
            sc.receiver_ecef_at(GRID_T0+g*GRID_H,rx);
            double tau=0.075;
            double S[3]={0,0,0},b,t_sys=0;
            for(int it=0;it<5;it++)
            {
                double t_tx=t_rx-tau;
                //(the satellite's system time: GST, or BDT, 14 s behind GPS time)
                if(d.gal)t_sys=t_tx+sc.ggto.offset(sc.week,t_tx);
                else if(d.bds)t_sys=t_tx-14+sc.bgto.offset(sc.week,t_tx);
                else t_sys=t_tx;
                double P[3];
                satellite_position(e,sc.week,t_sys,false,opt,P,b);
                for(int j=0;j<3;j++)P[j]+=sc.sats[d.src].orbit_error[j];
                double gamma=OMEGAE_DOT*tau;
                S[0]=std::cos(gamma)*P[0]+std::sin(gamma)*P[1];
                S[1]=-std::sin(gamma)*P[0]+std::cos(gamma)*P[1];
                S[2]=P[2];
                tau=std::sqrt((S[0]-rx[0])*(S[0]-rx[0])+(S[1]-rx[1])*(S[1]-rx[1])+(S[2]-rx[2])*(S[2]-rx[2]))/SPEED_OF_LIGHT;
            }
            double az,el,r;
            ecef_to_aer(S[0],S[1],S[2],sc.rx_lla[0],sc.rx_lla[1],sc.rx_lla[2],az,el,r);
            double iono=(sc.iono_delay&&(sc.iono_model=="klobuchar"))?klobuchar(sc.rx_lla[0],sc.rx_lla[1],el,az,t_rx,sc.iono.alpha,sc.iono.beta)/SPEED_OF_LIGHT:0;
            if(sc.iono_delay&&(sc.iono_model=="bdgim")&&(el>0))
            {
                double lat,lon,h;
                ecef_to_lla(rx[0],rx[1],rx[2],lat,lon,h);
                iono=bdgim_delay(sc.bds_iono.alpha,mjd_of_gps(sc.week,t_rx-tau),lat,lon,el,az,F_L1)/SPEED_OF_LIGHT;
            }
            double tropo=(sc.tropo_delay&&(el>0))?(zhd*chao_dry_mapping(el)+zwd*chao_wet_mapping(el))/SPEED_OF_LIGHT:0;
            double dtsv=sv_clock(e,t_sys);
            //(the system time's offset from GPS time: GST-GPS, BDT-GPS less 14 s)
            double ggto=d.gal?sc.ggto.offset(sc.week,t_rx-tau):(d.bds?sc.bgto.offset(sc.week,t_rx-tau):0);
            iono*=sc.iono_scale;
            //(the clock really is clock_error/c ahead of the broadcast one)
            const double dtsv_true=dtsv+sc.sats[d.src].clock_error/SPEED_OF_LIGHT;
            d.tau[g]=tau;
            d.iono[g]=iono;
            d.tropo[g]=tropo;
            d.dtsv[g]=dtsv;
            d.ggto[g]=ggto;
            d.d_code[g]=tau+iono+tropo-dtsv_true-ggto;
            d.d_carr[g]=tau-iono+tropo-dtsv_true-ggto;
            //(each signal's code on its own clock: C/A's t_SV-TGD+ISC_L1CA,
            //IS-GPS-200 30.3.3.3.1.1.1, ISC_L1CA left out by LNAV users,
            //and L1C's t_SV-TGD+ISC_L1CP, IS-GPS-800J 3.5.3.9.1; the
            //receiver's L1C later than its C/A)
            if(d.l1c)d.d_code[g]+=-(std::isfinite(e.isc_l1cp)?e.isc_l1cp:0.0)+sc.l1c_rx_delay;
            else if((e.sat.system==System::GPS)&&std::isfinite(e.isc_l1ca))d.d_code[g]-=e.isc_l1ca;
            d.el[g]=el;
            d.az[g]=az;
            d.sx[g]=S[0];d.sy[g]=S[1];d.sz[g]=S[2];
        }
        //NeQuick G: a ray every second (100 grid points), interpolated
        if(sc.iono_delay&&(sc.iono_model=="nequick"))
        {
            const int step=100;
            std::vector<double> coarse;
            for(int g=0;g<ng+step;g+=step)
            {
                const int gg=std::min(g,ng-1);
                const double t_rx=sc.t0+GRID_T0+gg*GRID_H;
                double rx[3],lat,lon,h;
                sc.receiver_ecef_at(GRID_T0+gg*GRID_H,rx);
                ecef_to_lla(rx[0],rx[1],rx[2],lat,lon,h);
                int Y,M,D,hh,mm;
                double ss;
                calendar_from_gps_time(sc.week,t_rx-18,Y,M,D,hh,mm,ss);
                NeQuickInput q;
                for(int k=0;k<3;k++)q.ai[k]=sc.gal_ai[k];
                q.month=M;
                q.ut=hh+mm/60.0+ss/3600.0;
                q.rx_lat=lat;
                q.rx_lon=lon;
                q.rx_h=h;
                ecef_to_lla(d.sx[gg],d.sy[gg],d.sz[gg],q.sat_lat,q.sat_lon,q.sat_h);
                double stec=nequick_stec(q);
                coarse.push_back(std::isfinite(stec)?sc.iono_scale*stec_to_delay_m(stec,1575.42e6)/SPEED_OF_LIGHT:0);
            }
            for(int g=0;g<ng;g++)
            {
                const int i=g/step;
                const double f=(double)(g-i*step)/step;
                const double v=coarse[i]+(coarse[std::min(i+1,(int)coarse.size()-1)]-coarse[i])*f;
                d.iono[g]=v;
                d.d_code[g]+=v;
                d.d_carr[g]-=v;
            }
        }
    });

    //nav symbols
    const GalileoIono gi=gal_iono_of(sc);
    const GalileoUtc gu=gal_utc_of(sc);
    const GalileoGgto gg=gal_ggto_of(sc);
    for(size_t k=0;k<sat.size();k++)
    {
        SatData &d=*sat[k];
        const Ephemeris &e=sc.sats[d.src].eph;
        double tsv_min=sc.t0-0.3,tsv_max=sc.t0+sc.duration+0.3;
        if(d.l1c)
        {
            //CNAV-2 frames on multiples of 18 s of GPS time, the overlay code
            //starting with each. A frame's TOI is the next frame's place in
            //its 2 hour ITOW epoch; subframe 3 page 1 (UTC and ionosphere),
            //every third frame page 6 (text)
            const long long f0=(long long)std::floor(tsv_min/18),f1=(long long)std::floor(tsv_max/18);
            d.sym_t0=18.0*f0;
            for(long long f=f0;f<=f1;f++)
            {
                const long long T=18*f;//GPS seconds from the start of week sc.week
                const long long wk=(long long)std::floor(T/604800.0);
                const long long sow=T-wk*604800;
                const int itow=(int)(sow/7200);
                const int toi=(int)((((sow+18)%604800)%7200)/18);
                Ephemeris ce=e;
                ce.week=sc.week+(int)wk;
                if(sc.sats[d.src].cnav2_standin)
                {
                    //(a stand-in: every field 0, the reference orbit)
                    Ephemeris z;
                    z.sat=e.sat;
                    z.week=0;
                    z.toe=z.toc=0;
                    z.sqrtA=std::sqrt(26559710.0);
                    z.odot=-2.6e-9*PI;
                    z.isc_l1cp=z.isc_l1cd=0;
                    ce=z;
                }
                const std::vector<uint8_t> sf2=cnav2_with_crc(cnav2_build_sf2(ce,itow));
                const std::vector<uint8_t> sf3=cnav2_with_crc(((f%3)==2)?cnav2_build_sf3_page6(e.sat.prn,(int)(f%16),"SIMULATED L1C CNAV-2"):
                                                                          cnav2_build_sf3_page1(e.sat.prn,sc.utc,sc.iono,e.isc_l1ca));
                const std::vector<uint8_t> fr=cnav2_make_frame(toi,sf2,sf3);
                for(uint8_t b:fr)d.sym.push_back((int8_t)(1-2*b));
            }
            continue;
        }
        if(d.bds)
        {
            //frames start on multiples of 18 s of BDT, 14 s behind GPS time
            //(sym_t0 is GPS's numbering of the first's start, as the code
            //phase's time is: the BDT-GPS offset is in the delays)
            const long long f0=(long long)std::floor((tsv_min-14)/18),f1=(long long)std::floor((tsv_max-14)/18);
            d.sym_t0=18.0*f0+14;
            for(long long f=f0;f<=f1;f++)
            {
                const long long T=18*f;//BDT seconds from the start of BDT week sc.week-1356
                const long long wk=(long long)std::floor(T/604800.0);
                const long long sow=T-wk*604800;
                const int bdt_week=sc.week-1356+(int)wk;
                const int how=(int)(sow/3600),soh=(int)((sow%3600)/18);
                const std::vector<uint8_t> fr=bcnav1_make_frame(e.sat.prn,soh,bcnav1_make_sf2(e,bdt_week,how,3),bcnav1_make_sf3(bds_page_of(sc,f,e.health)));
                for(uint8_t b:fr)d.sym.push_back((int8_t)(1-2*b));
            }
        }
        else if(!d.gal)
        {
            //subframes start on multiples of 6s of sv time
            long long sf0=(long long)std::floor(tsv_min/6);
            long long sf1=(long long)std::floor(tsv_max/6);
            d.sym_t0=6.0*sf0;
            int D29=0,D30=0;
            for(long long s=sf0;s<=sf1;s++)
            {
                //s counts 6 s from the start of week sc.week
                int wk=sc.week+(int)std::floor(s/100800.0);
                long long in_week=s-(long long)(wk-sc.week)*100800;
                int how_tow=(int)((in_week+1)%100800);
                int sf_id=(int)(in_week%5)+1;
                long long frame=in_week/5;
                uint32_t w[10];
                //(the new ephemeris from the subframe starting then on)
                const SimSat &x=sc.sats[d.src];
                const bool new_eph=(x.eph_new_from>=0)&&(6.0*(double)s>=sc.t0+x.eph_new_from);
                gps_lnav_build_subframe(sf_id,how_tow,frame,new_eph?x.eph_new:e,sc.gps_almanac,sc.iono,sc.utc,wk,w);
                uint8_t bits[300];
                gps_lnav_encode_subframe(w,D29,D30,bits);
                for(int i=0;i<300;i++)d.sym.push_back((int8_t)(1-2*bits[i]));
            }
        }
        else
        {
            //pages start on odd seconds of GST
            long long p0=(long long)std::floor(tsv_min);
            if(!(p0&1))p0--;
            d.sym_t0=(double)p0;
            for(long long P=p0;P<=(long long)std::ceil(tsv_max);P+=2)
            {
                int gst_week=sc.week-1024+(int)std::floor(P/604800.0);
                int tow=(int)(((P%604800)+604800)%604800);
                int T0=tow%30;
                int type=0;
                int alm=-1;//0..3 for word types 7..10
                switch(T0)
                {
                case 1:type=2;break;
                case 3:type=4;break;
                case 5:type=6;break;
                case 7:alm=((tow/30)%2&&!sc.gal_almanac_fast)?2:0;break;
                case 9:alm=((tow/30)%2&&!sc.gal_almanac_fast)?3:1;break;
                case 11:if(sc.gal_almanac_fast)alm=2;break;
                case 13:if(sc.gal_almanac_fast)alm=3;break;
                case 21:type=1;break;
                case 23:type=3;break;
                case 25:type=5;break;
                default:type=0;break;
                }
                GalileoWord word;
                if((alm>=0)&&!sc.gal_almanac.empty())
                {
                    //3 almanacs per 60 s pair of sub-frames, going round them all
                    long long group=P/60;
                    std::vector<Almanac> three;
                    size_t n=sc.gal_almanac.size();
                    for(int j=0;j<3;j++)
                    {
                        if((size_t)j<n)three.push_back(sc.gal_almanac[(size_t)((3*group+j)%(long long)n)]);
                    }
                    Almanac empty;
                    empty.sat={System::Galileo,0};
                    while(three.size()<3)three.push_back(empty);
                    int wna=(three[0].week-1024)&3;
                    word=galileo_make_almanac_words(three,sc.gal_ioda,wna,(int)three[0].toa,gg)[alm];
                }
                else
                {
                    if(alm>=0)type=0;
                    word=galileo_make_wt(type,e,gst_week,tow,gi,gu,gg);
                }
                std::vector<uint8_t> even,odd;
                int ssp=(int)(((P-1)/2)%3);
                galileo_inav_encode_page(word.bits,ssp,even,odd);
                for(uint8_t s:even)d.sym.push_back((int8_t)(1-2*s));
                for(uint8_t s:odd)d.sym.push_back((int8_t)(1-2*s));
            }
        }
    }

    //---- the SBAS satellite
    if(sc.sbas_prn>=120)
    {
        geo.reset(new SatData);
        SatData &d=*geo;
        const std::vector<int> c=cacode(sc.sbas_prn);
        d.code_b.resize(c.size());
        for(size_t i=0;i<c.size();i++)d.code_b[i]=(float)(2.0*(c[i]-0.5));
        d.code_len=1023;
        d.chip_rate=1.023e6;
        d.epochs_per_symbol=2;
        d.cn0=sc.sbas_cn0;
        d.amp=std::sqrt(std::pow(10.0,sc.sbas_cn0/10)/sc.Fs);
        d.dips=sc.sbas_dips;
        //over the equator, fixed in the earth's frame
        const double R=42164.17e3,lo=sc.sbas_lon*PI/180;
        const double S[3]={R*std::cos(lo),R*std::sin(lo),0};
        for(auto *v:{&d.tau,&d.iono,&d.tropo,&d.dtsv,&d.ggto,&d.d_code,&d.d_carr,&d.el,&d.az,&d.sx,&d.sy,&d.sz})v->assign((size_t)ng,0.0);
        for(int g=0;g<ng;g++)
        {
            double rx[3];
            sc.receiver_ecef_at(GRID_T0+g*GRID_H,rx);
            const double tau=std::sqrt((S[0]-rx[0])*(S[0]-rx[0])+(S[1]-rx[1])*(S[1]-rx[1])+(S[2]-rx[2])*(S[2]-rx[2]))/SPEED_OF_LIGHT;
            d.tau[(size_t)g]=d.d_code[(size_t)g]=d.d_carr[(size_t)g]=tau;
            d.sx[(size_t)g]=S[0];
            d.sy[(size_t)g]=S[1];
            d.sz[(size_t)g]=S[2];
        }
        //a message a second (symbols 500 a second), from a second before the first sample
        d.sym_t0=std::floor(sc.t0)-1;
        const int n=(int)std::ceil(sc.duration)+3;
        SbasEncoder enc;
        for(int m=0;m<n;m++)for(uint8_t s:enc.encode(sbas_message_of(sc,m,d.sym_t0+m)))d.sym.push_back((int8_t)(1-2*s));
    }
    for(const auto &p:sat)if(!p->silent)gen.push_back(p.get());
    if(geo)gen.push_back(geo.get());

    //a narrow front end: the same scenario made at 3 Fs, unquantised, and a
    //zero delay low pass passing band_limit_hz with its stopband from
    //Fs-band_limit_hz (Kaiser, 60 dB), every third sample of it kept
    if((sc.band_limit_hz>0)&&(sc.band_limit_hz<0.5*sc.Fs))
    {
        SimScenario f=sc;
        f.Fs=3*sc.Fs;
        f.band_limit_hz=0;
        f.u8=false;
        f.repeat_at.clear();
        fine.reset(new SimSource(f,threads));
        fine->raw_out=true;
        const double fs3=3*sc.Fs,width=sc.Fs-2*sc.band_limit_hz;
        const double A=60,beta=0.1102*(A-8.7),dw=2*M_PI*width/fs3;
        blm=(int)std::ceil(0.5*(A-8)/(2.285*dw));
        auto i0=[](double x)
        {
            double s=1,t=1;
            for(int k=1;k<100;k++)
            {
                t*=(0.5*x/k)*(0.5*x/k);
                s+=t;
                if(t<1e-16*s)break;
            }
            return s;
        };
        //(the cutoff half way, at Fs/2: sinc((i-M)/3)/3)
        blh.resize((size_t)(2*blm+1));
        double sum=0;
        for(int i=-blm;i<=blm;i++)
        {
            const double x=i/3.0;
            const double s=(i==0)?1.0:std::sin(M_PI*x)/(M_PI*x);
            const double r=(double)i/blm;
            const double v=s*i0(beta*std::sqrt(std::max(0.0,1-r*r)))/i0(beta)/3;
            blh[(size_t)(i+blm)]=(float)v;
            sum+=v;
        }
        bl_noise=0;
        for(float &v:blh)
        {
            v=(float)(v/sum);
            bl_noise+=(double)v*v;
        }
    }
}

SimSource::~SimSource()=default;

size_t SimSource::read(cf *out,size_t n)
{
    if(next>=total)return 0;
    n=(size_t)std::min<long long>((long long)n,total-next);
    generate(next,n,out);
    //(the copies of a lost buffer's replacement are exact, as an SDR
    //program's are: generate's can differ in the last bit as its rotors start
    //where each piece does)
    if(!sc.repeat_at.empty())
    {
        const long long L=(long long)std::llround(sc.repeat_len*sc.Fs);
        std::vector<long long> slots;
        for(double t:sc.repeat_at)slots.push_back((long long)std::llround(t*sc.Fs));
        auto lost=[&](long long s){for(long long a:slots)if((s>=a)&&(s<a+L))return true;return false;};
        const long long dir=sc.repeat_previous?-L:L;
        for(long long a:slots)
        {
            long long src=a+dir;
            while(lost(src))src+=dir;
            std::vector<cf> &c=copy_cache[src];
            if(c.empty())
            {
                c.resize((size_t)L);
                generate_plain(src,(size_t)L,c.data());
            }
            for(long long b:{a,src})
            {
                const long long x0=std::max(b,next),x1=std::min(b+L,next+(long long)n);
                for(long long i=x0;i<x1;i++)out[i-next]=c[(size_t)(i-b)];
            }
        }
    }
    next+=(long long)n;
    return n;
}

void SimSource::generate(long long first,size_t n,cf *out) const
{
    //(lost buffers filled with the next one that isn't lost, or the one
    //before: those samples come from a whole number of repeat_len later or
    //earlier)
    if(!sc.repeat_at.empty())
    {
        const long long L=(long long)std::llround(sc.repeat_len*sc.Fs);
        auto slot=[&](long long s)->long long
        {
            for(double t:sc.repeat_at)
            {
                const long long a=(long long)std::llround(t*sc.Fs);
                if((s>=a)&&(s<a+L))return a;
            }
            return -1;
        };
        long long s=first;
        const long long end=first+(long long)n;
        while(s<end)
        {
            long long run_end=end,shift=0;
            const long long a=slot(s);
            if(a>=0)
            {
                const long long dir=sc.repeat_previous?-L:L;
                run_end=std::min(run_end,a+L);
                shift=dir;
                while(slot(a+shift)>=0)shift+=dir;
            }
            else
            {
                for(double t:sc.repeat_at)
                {
                    const long long b=(long long)std::llround(t*sc.Fs);
                    if(b>s)run_end=std::min(run_end,b);
                }
            }
            generate_plain(s+shift,(size_t)(run_end-s),out+(s-first));
            s=run_end;
        }
        return;
    }
    generate_plain(first,n,out);
}

void SimSource::generate_plain(long long first,size_t n,cf *out) const
{
    if(fine)
    {
        if(!n)return;
        //(band-limited: fine's samples 3(first+k)-blm .. 3(first+k)+blm for
        //each, those before the first sample zero)
        const long long g0=3*first-blm;
        const size_t gn=3*(n-1)+2*(size_t)blm+1;
        std::vector<cf> g(gn,cf(0,0));
        const long long a=std::max(0LL,g0);
        if(a<g0+(long long)gn)fine->generate(a,(size_t)(g0+(long long)gn-a),g.data()+(a-g0));
        const size_t piece=1<<14;
        const int pieces=(int)((n+piece-1)/piece);
        const size_t taps=blh.size();
        pool->run(pieces,[&](int p)
        {
            const size_t k0=(size_t)p*piece,k1=std::min(n,k0+piece);
            for(size_t k=k0;k<k1;k++)
            {
                const cf *x=&g[3*k];
                float re=0,im=0;
                for(size_t i=0;i<taps;i++)
                {
                    re+=blh[i]*x[i].real();
                    im+=blh[i]*x[i].imag();
                }
                out[k]=cf(re,im);
            }
        });
        quantize(out,n,bl_noise);
        return;
    }
    const size_t piece=1<<16;
    int pieces=(int)((n+piece-1)/piece);
    if(pieces<=1)
    {
        generate_piece(first,n,out);
        return;
    }
    pool->run(pieces,[&](int i)
    {
        size_t a=(size_t)i*piece;
        size_t m=std::min(piece,n-a);
        generate_piece(first+(long long)a,m,out+a);
    });
}

void SimSource::generate_piece(long long first,size_t n,cf *out) const
{
    const uint64_t mask=((uint64_t)1<<GAUSS_BITS)-1;
    const uint64_t seed_mix=splitmix64(sc.seed*0x9E3779B97F4A7C15ull+12345);
    for(size_t j=0;j<n;j++)
    {
        if(sc.noise)
        {
            uint64_t h=splitmix64((uint64_t)(first+(long long)j)^seed_mix);
            out[j]=cf(gauss[h&mask],gauss[(h>>32)&mask]);
        }
        else out[j]=cf(0,0);
    }

    const double inv_fs=1.0/sc.Fs;
    //a CW line (SimScenario::cw_hz), on the samples' clock
    if(std::isfinite(sc.cw_dbhz))
    {
        const double a=std::sqrt(std::pow(10.0,sc.cw_dbhz/10)/sc.Fs);
        for(size_t j=0;j<n;j++)
        {
            double ph=sc.cw_hz*((double)(first+(long long)j)*inv_fs);
            ph-=std::floor(ph);
            out[j]+=cf((float)(a*std::cos(2*PI*ph)),(float)(a*std::sin(2*PI*ph)));
        }
    }
    const int ng=sat.empty()?0:(int)sat[0]->d_code.size();
    for(const SatData *dp:gen)
    for(int path=0;path<((dp->mp_amp>0)?2:1);path++)
    {
        const SatData &d=*dp;
        const double len=d.code_len;
        const int nsym=(int)d.sym.size();
        //the reflection (SimSat::mp_amp): code and carrier both later by its
        //extra path
        const double ex0=(path==1)?d.mp_delay/SPEED_OF_LIGHT:0;
        const double ex_rate=(path==1)?d.mp_rate/SPEED_OF_LIGHT:0;
        const double path_amp=(path==1)?d.mp_amp:1;
        size_t j=0;
        while(j<n)
        {
            long long s=first+(long long)j;
            //(u the samples' clock, trel true time: the same without a
            //crystal error, SimScenario::ppm, and r=dtrel/du 1)
            const double u=s*inv_fs;
            double trel=sc.true_t(u);
            const double r=sc.clock_rate(u);
            int k=(int)std::floor((trel-GRID_T0)/GRID_H);
            if((k<0)||(k+1>=ng))break;
            //last sample of this grid interval
            double t_end=GRID_T0+(k+1)*GRID_H;
            long long s_end=(long long)std::ceil(sc.sample_t(t_end)*sc.Fs);//first sample of the next interval
            if(s_end<=s)s_end=s+1;
            size_t j_end=(size_t)std::min<long long>((long long)n,s_end-first);
            //linear in this interval
            double frac=(trel-(GRID_T0+k*GRID_H))/GRID_H;
            double sc_d=(d.d_code[k+1]-d.d_code[k])/GRID_H+ex_rate;
            double sc_p=(d.d_carr[k+1]-d.d_carr[k])/GRID_H+ex_rate;
            const double ex=ex0+ex_rate*(GRID_T0+k*GRID_H);
            double dc=d.d_code[k]+sc_d*frac*GRID_H+ex;
            double dpc=d.d_carr[k]+sc_p*frac*GRID_H+ex;
            double tsv_rel=(sc.t0-d.sym_t0)+trel-dc;
            double X=tsv_rel*d.chip_rate;
            long long epoch=(long long)std::floor(X/len);
            double x=X-epoch*len;
            double dx=d.chip_rate*inv_fs*r*(1-sc_d);
            const double l1c_ph=(trel<d.l1c_phase_from)?0.0:((d.l1c_phase_ramp>0)?d.l1c_phase*std::min(1.0,(trel-d.l1c_phase_from)/d.l1c_phase_ramp):d.l1c_phase);
            //(the LO on the samples' clock: L1's own phase at true time
            //less the LO's, L1+tuner_offset, on the samples' clock)
            double ph=-F_L1*dpc+F_L1*sc.clock_offset(u)-(sc.tuner_offset+sc.lo_error)*u+l1c_ph;
            double dph=(-F_L1*sc_p*r+F_L1*(r-1)-sc.tuner_offset-sc.lo_error)*inv_fs;
            ph-=std::floor(ph);
            double rr=std::cos(2*PI*ph),ri=std::sin(2*PI*ph);
            const double sr=std::cos(2*PI*dph),si=std::sin(2*PI*dph);
            double amp=((trel>=d.off_from)&&(trel<d.off_to))?0:d.amp*path_amp;//(blocked, in 10 ms steps)
            if((d.fade_from>=0)&&(trel>d.fade_from))amp*=std::pow(10.0,(std::max(d.fade_to,d.cn0-std::abs(d.fade_rate)*(trel-d.fade_from))-d.cn0)/20);
            for(const SimDip &dp:d.dips)if((trel>=dp.from)&&(trel<dp.to))amp*=std::pow(10.0,-dp.db/20);
            for(const double tf:d.flips)if(trel>=tf)amp=-amp;
            auto symbol_of=[&](long long ep)->double
            {
                long long i=ep/d.epochs_per_symbol;
                if((ep<0)||(i>=nsym))return 1;
                return d.sym[(size_t)i];
            };
            if(d.l1c)
            {
                //L1C: j*(pilot*overlay chip + data), a quarter cycle from
                //C/A (in phase with P(Y)) the way real satellites have it (the
                //26 November recording's G01, G28 and J03, against the
                //receiver's C/A); the pilot 0.25 dB over C/A, the data 4.5 dB
                //under (IS-GPS-800J table 3.2-1)
                const double ad=amp*std::pow(10.0,-4.5/20),ap=amp*std::pow(10.0,0.25/20);
                auto sec_of=[&](long long ep){return (double)d.sec[(size_t)(((ep%1800)+1800)%1800)];};
                double symb=symbol_of(epoch)*ad;
                double sp=sec_of(epoch)*ap;
                const float *cd=d.code_b.data(),*cp=d.code_c.data();
                for(;j<j_end;j++)
                {
                    int ci=(int)x;
                    if(ci>=d.code_len)ci=d.code_len-1;
                    const double vi=cd[ci]*symb+cp[ci]*sp;
                    out[j]+=cf((float)(-vi*ri),(float)(vi*rr));
                    double t=rr*sr-ri*si;
                    ri=rr*si+ri*sr;
                    rr=t;
                    x+=dx;
                    if(x>=len)
                    {
                        x-=len;
                        epoch++;
                        symb=symbol_of(epoch)*ad;
                        sp=sec_of(epoch)*ap;
                    }
                }
            }
            else if(d.bds)
            {
                //data/2 + j*sqrt(3)/2*pilot*secondary chip (the secondary
                //code starts with each frame, on symbol 0's epoch)
                const double ad=amp*0.5,ap=amp*std::sqrt(0.75);
                auto sec_of=[&](long long ep){return (double)d.sec[(size_t)(((ep%1800)+1800)%1800)];};
                double symb=symbol_of(epoch)*ad;
                double sp=sec_of(epoch)*ap;
                const float *cd=d.code_b.data(),*cp=d.code_c.data();
                for(;j<j_end;j++)
                {
                    int ci=(int)x;
                    if(ci>=d.code_len)ci=d.code_len-1;
                    const double vr=cd[ci]*symb,vi=cp[ci]*sp;
                    out[j]+=cf((float)(vr*rr-vi*ri),(float)(vr*ri+vi*rr));
                    double t=rr*sr-ri*si;
                    ri=rr*si+ri*sr;
                    rr=t;
                    x+=dx;
                    if(x>=len)
                    {
                        x-=len;
                        epoch++;
                        symb=symbol_of(epoch)*ad;
                        sp=sec_of(epoch)*ap;
                    }
                }
            }
            else if(!d.gal)
            {
                double sym=symbol_of(epoch)*amp;
                const float *code=d.code_b.data();
                for(;j<j_end;j++)
                {
                    int ci=(int)x;
                    if(ci>=d.code_len)ci=d.code_len-1;
                    double v=code[ci]*sym;
                    out[j]+=cf((float)(v*rr),(float)(v*ri));
                    double t=rr*sr-ri*si;
                    ri=rr*si+ri*sr;
                    rr=t;
                    x+=dx;
                    if(x>=len)
                    {
                        x-=len;
                        epoch++;
                        sym=symbol_of(epoch)*amp;
                    }
                }
            }
            else
            {
                const double a2=amp/std::sqrt(2.0);
                double symb=symbol_of(epoch)*a2;
                double cs=GAL_CS25_SIGN[((epoch%25)+25)%25]*a2;
                const float *cb=d.code_b.data(),*cc=d.code_c.data();
                for(;j<j_end;j++)
                {
                    int ci=(int)x;
                    if(ci>=d.code_len)ci=d.code_len-1;
                    double v=cb[ci]*symb-cc[ci]*cs;
                    out[j]+=cf((float)(v*rr),(float)(v*ri));
                    double t=rr*sr-ri*si;
                    ri=rr*si+ri*sr;
                    rr=t;
                    x+=dx;
                    if(x>=len)
                    {
                        x-=len;
                        epoch++;
                        symb=symbol_of(epoch)*a2;
                        cs=GAL_CS25_SIGN[epoch%25]*a2;
                    }
                }
            }
        }
    }

    quantize(out,n,1.0);
}

void SimSource::quantize(cf *out,size_t n,double noise_power) const
{
    if(raw_out)return;
    //(a DC offset, SimScenario::dc_offset, in the noise's rms on each of I and Q)
    if((sc.dc_offset[0]!=0)||(sc.dc_offset[1]!=0))
    {
        const double rms=std::sqrt(0.5*noise_power);
        const cf dc((float)(sc.dc_offset[0]*rms),(float)(sc.dc_offset[1]*rms));
        for(size_t j=0;j<n;j++)out[j]+=dc;
    }
    if(sc.u8)
    {
        //an RTL-SDR's unsigned 8 bit samples: the noise at u8_rms LSB in each
        //of I and Q, the level (b-127.5)/128 nearest
        const float s=(float)(sc.u8_rms/std::sqrt(0.5*noise_power));
        for(size_t j=0;j<n;j++)
        {
            const float re=std::max(0.0f,std::min(255.0f,std::floor(128.0f+s*out[j].real())));
            const float im=std::max(0.0f,std::min(255.0f,std::floor(128.0f+s*out[j].imag())));
            out[j]=cf((re-127.5f)/128.0f,(im-127.5f)/128.0f);
        }
        return;
    }
    //quantize like a 16 bit recording
    for(size_t j=0;j<n;j++)
    {
        float re=std::max(-32768.0f,std::min(32767.0f,std::round((float)sc.scale*out[j].real())));
        float im=std::max(-32768.0f,std::min(32767.0f,std::round((float)sc.scale*out[j].imag())));
        out[j]=cf(re/32768.0f,im/32768.0f);
    }
}

int SimSource::true_symbol(size_t sat_index,double tsv) const
{
    const SatData &d=*sat.at(sat_index);
    if(d.bds)tsv+=14;//(sym_t0 is in GPS's numbering)
    const double sym_len=d.epochs_per_symbol*d.code_len/d.chip_rate;
    const long long i=(long long)std::floor((tsv-d.sym_t0)/sym_len);
    if((i<0)||(i>=(long long)d.sym.size()))return 0;
    return d.sym[(size_t)i];
}

long long SimSource::l1c_signal(size_t sat_index) const
{
    for(size_t i=0;i<sat.size();i++)if(sat[i]->l1c&&(sat[i]->src==(int)sat_index))return (long long)i;
    return -1;
}

SimTruth SimSource::truth(size_t sat_index,long long sample) const
{
    const SatData &d=*sat.at(sat_index);
    //(true time at the sample, on a crystal SimScenario::ppm out)
    const double us=(sample-1)/sc.Fs;
    double trel=sc.true_t(us);
    const double rate=sc.clock_rate(us);
    int ng=(int)d.d_code.size();
    double u=(trel-GRID_T0)/GRID_H;
    int k=std::max(0,std::min(ng-2,(int)std::floor(u)));
    double f=u-k;
    auto lin=[&](const std::vector<double> &v){return v[k]+(v[k+1]-v[k])*f;};
    SimTruth t;
    t.tau=lin(d.tau);
    t.iono=lin(d.iono);
    t.tropo=lin(d.tropo);
    t.dtsv=lin(d.dtsv);
    t.ggto=lin(d.ggto);
    t.tsv=sc.t0+trel-lin(d.d_code);
    if(d.bds)
    {
        //(BDT: 14 s behind)
        t.tsv-=14;
        if(t.tsv<0)t.tsv+=604800;
    }
    t.phase=F_L1*lin(d.d_carr);
    for(const double tf:d.flips)if(trel>=tf)t.phase+=0.5;
    //Doppler from the slopes either side, interpolated
    auto slope=[&](int i){i=std::max(0,std::min(ng-2,i));return (d.d_carr[i+1]-d.d_carr[i])/GRID_H;};
    double fm=u-std::floor(u);
    double s0=slope(k-1),s1=slope(k),s2=slope(k+1);
    double sl=(fm<0.5)?(s0+(s1-s0)*(fm+0.5)):(s1+(s2-s1)*(fm-0.5));
    t.doppler=-F_L1*sl;
    //(on the samples' clock: the carrier's d/du is (-F_L1 sl) r + F_L1 (r-1))
    t.rx_doppler=t.doppler*rate-F_L1*(1-rate);
    t.rx_clock=-sc.clock_offset(us);
    t.sat_ecef[0]=lin(d.sx);t.sat_ecef[1]=lin(d.sy);t.sat_ecef[2]=lin(d.sz);
    t.elevation=lin(d.el);
    t.azimuth=lin(d.az);
    return t;
}

}
