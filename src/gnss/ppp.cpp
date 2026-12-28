#include "ppp.h"
#include "antex.h"
#include "bdgim.h"
#include "coords.h"
#include "erp.h"
#include "gps_time.h"
#include "sun_moon.h"
#include "gpt3.h"
#include "ppp_model.h"
#include "ppp_slips.h"
#include "rinex_clk.h"
#include "rinex_obs.h"
#include "signal_biases.h"
#include "sp3.h"
#include "troposphere.h"
#include "windup.h"
#include "ocean_tide.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

namespace gnss {

const double ppp_sigma_block_lens[3]={1800.0,3600.0,7200.0};
const int ppp_min_sigma_blocks=8;

namespace {

const double CLIGHT=299792458.0;
const double GM_EARTH=3.986004418e14;
const double OMEGA_EARTH=7.2921151467e-5;
const double PIE=3.14159265358979323846;

bool near_freq(double a,double b){return std::fabs(a-b)<1.0e6;}

//(the band pair a satellite's ionosphere-free observation is formed from:
//BeiDou-3 its own B1I and B2a, the rest the options' f1 and f2)
bool if_frequencies(const SatId &sat,const PppOpts &o,double &f1,double &f2)
{
    if(sat.system==System::BeiDou){f1=o.bds_f1;f2=o.bds_f2;}
    else if((sat.system==System::Galileo)&&o.galileo_e5a){f1=1575.42e6;f2=1176.45e6;}
    else{f1=o.f1;f2=o.f2;}
    return (f1>f2)&&(f2>0);
}

//(the ionosphere-free weights: alpha = f1^2/(f1^2-f2^2), beta likewise for
//f2; kappa carries a cycle of wind-up into that combination's metres)
void if_weights(double f1,double f2,double &alpha,double &beta,double &kappa)
{
    alpha=f1*f1/(f1*f1-f2*f2);
    beta=f2*f2/(f1*f1-f2*f2);
    kappa=alpha*299792458.0/f1-beta*299792458.0/f2;
}

//the ANTEX frequency's name ("G01", "E05", "C02") for one of the bands
const char *antex_band(const SatId &sat,double f)
{
    if(sat.system==System::Galileo)
    {
        if(near_freq(f,1575.42e6))return "E01";
        if(near_freq(f,1176.45e6))return "E05";
        if(near_freq(f,1278.75e6))return "E06";
        return nullptr;
    }
    if(sat.system==System::BeiDou)
    {
        if(near_freq(f,1561.098e6))return "C02";
        if(near_freq(f,1176.45e6))return "C05";
        return nullptr;
    }
    //(QZSS's own: igs20.atx gives its satellites J01, J02 and J05. Until
    //7 December 2026 they were asked for by GPS's names, which no QZSS entry
    //has, and every QZSS satellite was left out for want of its bands)
    if(sat.qzss())
    {
        if(near_freq(f,1575.42e6))return "J01";
        if(near_freq(f,1227.60e6))return "J02";
        if(near_freq(f,1176.45e6))return "J05";
        return nullptr;
    }
    if(near_freq(f,1575.42e6))return "G01";
    if(near_freq(f,1227.60e6))return "G02";
    if(near_freq(f,1176.45e6))return "G05";
    return nullptr;
}

//(the RINEX code attributes a system's two bands carry, for the products'
//code biases: the pairs the reader itself picks from GeoNet's files (C1C
//and C2W for GPS, C2X for QZSS's L2C, which has no P(Y)), with
//SignalBiases' own fallbacks through the sibling attributes where the
//file hasn't one
const char *code_signal(const SatId &sat,double f)
{
    if(sat.qzss()&&near_freq(f,1227.60e6))return "C2X";
    if(sat.system==System::Galileo)
    {
        if(near_freq(f,1575.42e6))return "C1C";
        if(near_freq(f,1176.45e6))return "C5X";
        if(near_freq(f,1278.75e6))return "C6C";
        return nullptr;
    }
    if(sat.system==System::BeiDou)
    {
        if(near_freq(f,1561.098e6))return "C2I";
        if(near_freq(f,1176.45e6))return "C5P";
        return nullptr;
    }
    if(near_freq(f,1575.42e6))return "C1C";
    if(near_freq(f,1227.60e6))return "C2W";
    if(near_freq(f,1176.45e6))return "C5X";
    return nullptr;
}

//(the reader gives each system its first band and a second: GPS's and
//QZSS's L2 or L5, Galileo's E5a, BeiDou's B2a. Keep the systems whose two
//frequencies the options' f1 and f2 are.)
bool dual_band_system(const SatId &sat,const PppOpts &o)
{
    if(sat.system==System::GPS)
        return near_freq(o.f1,1575.42e6)&&(near_freq(o.f2,1227.60e6)||near_freq(o.f2,1176.45e6));
    if(sat.system==System::Galileo)
        return o.galileo_e5a||(near_freq(o.f1,1575.42e6)&&near_freq(o.f2,1176.45e6));
    if(sat.system==System::BeiDou)
        return (o.bds_f1>0)&&(sat.prn>=o.bds_min_prn)&&
               near_freq(o.bds_f1,1561.098e6)&&near_freq(o.bds_f2,1176.45e6);
    return false;
}

int day_of_year(int year,int month,int day)
{
    static const int mdays[12]={31,28,31,30,31,30,31,31,30,31,30,31};
    int doy=day;
    for(int m=0;m<month-1;m++)doy+=mdays[m];
    if((month>2)&&(((year%4==0)&&(year%100!=0))||(year%400==0)))doy++;
    return doy;
}

void split_time(double t,int &week,double &tow)
{
    week=(int)std::floor(t/604800.0);
    tow=t-(double)week*604800.0;
}

inline double dot(const double a[3],const double b[3]){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}

inline double norm(const double a[3]){return std::sqrt(dot(a,a));}

void cross(const double a[3],const double b[3],double c[3])
{
    c[0]=a[1]*b[2]-a[2]*b[1];
    c[1]=a[2]*b[0]-a[0]*b[2];
    c[2]=a[0]*b[1]-a[1]*b[0];
}

//(a piecewise-linear function on a regular knot grid: the wet delay or a
//gradient through the day)
struct LinearKnots
{
    double t0=0,dt=1;
    int n=0;
    void setup(double first,double last,double spacing)
    {
        dt=(spacing>1)?spacing:1;
        t0=std::floor(first/dt)*dt;
        n=(int)std::floor((last-t0)/dt)+2;
        if(n<2)n=2;
    }
    int index(double t,double &f) const
    {
        const double u=(t-t0)/dt;
        int i=(int)std::floor(u);
        if(i<0)i=0;
        if(i>n-2)i=n-2;
        f=u-(double)i;
        if(f<0)f=0;
        if(f>1)f=1;
        return i;
    }
    double value(const std::vector<double> &v,int base,double t) const
    {
        double f;
        const int i=index(t,f);
        return v[base+i]+(v[base+i+1]-v[base+i])*f;
    }
};

struct Term
{
    int i;
    double a;
};

void add_knot_terms(std::vector<Term> &a,const LinearKnots &k,double t,int base,double scale)
{
    if(std::fabs(scale)<1e-15)return;
    double f;
    const int i=k.index(t,f);
    if(f<1e-12)a.push_back({base+i,scale});
    else if(1-f<1e-12)a.push_back({base+i+1,scale});
    else
    {
        a.push_back({base+i,scale*(1-f)});
        a.push_back({base+i+1,scale*f});
    }
}

struct SatEval
{
    double base=0;   //(m: range, Shapiro, dry delay, antennas, satellite clock)
    double code_bias=0;//(m: the satellite's ionosphere-free code bias)
    double mw=0;     //(Niell's wet mapping)
    double el=0,az=0;
    double e[3]={0,0,0};   //(receiver to satellite, ECEF unit)
    double cot=0;
    //(ambiguity resolution's, with opts.ar.on: the ionosphere-free phase
    //bias alpha*B(L1) - beta*B(L2) the modelled phase gains; false
    //phase_ok when the satellite's phase OSB series doesn't reach the
    //epoch (the phase is left out, rather than jump by the bias); bias_ok
    //when both bands' code and phase OSBs are at the epoch with no gap
    //bridged; each band's antenna terms on the modelled range and its OSBs,
    //m, for Melbourne-Wubbena)
    double phase_bias=0;
    bool phase_ok=true;
    bool bias_ok=false;
    double ant1=0,ant2=0;
    double cb1=NAN,cb2=NAN,pb1=NAN,pb2=NAN;
    //(the bands whose phase OSB the products have no record of at all for
    //this satellite: 1 the first, 2 the second; for AR's plain words)
    int phase_missing=0;
};

struct Item
{
    int epoch=0;
    int ob=0;
    bool phase=false;
    double obs=0,y=0,w=0;
    double el=0;     //(for the weights' elevation bins)
    std::vector<Term> a;
};

//(the empirical weights of design 3.1: each day's own post-fit residuals,
//per constellation, code or phase, and elevation bin. The bins are the
//mask's 10 degrees upward in steps that hold enough observations at the
//horizon and still resolve the mapping's shape. A cell with too few
//observations, or before the first pass has residuals, keeps the a priori
//sigma (1 m code, 1 cm phase, both 1/sin el): the design's rule that the
//weights are not fixed per device)
struct WeightCell
{
    double sum2=0;
    long n=0;
    double sigma=0;   //(m, 0 until the first pass fills it)
};
int weight_bin(double el)
{
    if(el<15)return 0;
    if(el<25)return 1;
    if(el<35)return 2;
    if(el<50)return 3;
    if(el<70)return 4;
    return 5;
}
int weight_system(const SatId &sat)
{
    if(sat.system==System::Galileo)return 1;
    if(sat.system==System::BeiDou)return 2;
    return 0;
}

struct EpochWork
{
    double t=0;
    double S=0,Sy=0;
    std::vector<int> idx;
    std::vector<double> s;
    std::vector<Item> item;
};

bool cholesky(std::vector<double> &A,int n,std::string &err,int *fail_at=nullptr)
{
    for(int j=0;j<n;j++)
    {
        double d=A[(size_t)j*n+j];
        for(int k=0;k<j;k++)d-=A[(size_t)j*n+k]*A[(size_t)j*n+k];
        if(!(d>0))
        {
            err="are not positive definite (parameter "+std::to_string(j)+", diagonal "+std::to_string(d)+")";
            if(fail_at)*fail_at=j;
            return false;
        }
        d=std::sqrt(d);
        A[(size_t)j*n+j]=d;
        for(int i=j+1;i<n;i++)
        {
            double s=A[(size_t)i*n+j];
            for(int k=0;k<j;k++)s-=A[(size_t)i*n+k]*A[(size_t)j*n+k];
            A[(size_t)i*n+j]=s/d;
        }
    }
    return true;
}

//(L from cholesky: solves L L^T x = b)
void chol_solve(const std::vector<double> &L,int n,const std::vector<double> &b,std::vector<double> &x)
{
    std::vector<double> z(n);
    for(int i=0;i<n;i++)
    {
        double s=b[i];
        for(int k=0;k<i;k++)s-=L[(size_t)i*n+k]*z[k];
        z[i]=s/L[(size_t)i*n+i];
    }
    x.assign(n,0);
    for(int i=n-1;i>=0;i--)
    {
        double s=z[i];
        for(int k=i+1;k<n;k++)s-=L[(size_t)k*n+i]*x[k];
        x[i]=s/L[(size_t)i*n+i];
    }
}

//(K x = b for a general n x n K (row major), by Gaussian elimination with
//partial pivoting: b becomes x. False when a pivot is nothing against K's
//largest element: a singular K)
bool lu_solve(std::vector<double> K,int n,std::vector<double> &b)
{
    double big=0;
    for(double v:K)big=std::max(big,std::fabs(v));
    if(!(big>0))return false;
    for(int c=0;c<n;c++)
    {
        int piv=c;
        for(int r=c+1;r<n;r++)
            if(std::fabs(K[(size_t)r*n+c])>std::fabs(K[(size_t)piv*n+c]))piv=r;
        if(!(std::fabs(K[(size_t)piv*n+c])>1e-12*big))return false;
        if(piv!=c)
        {
            for(int j=0;j<n;j++)std::swap(K[(size_t)c*n+j],K[(size_t)piv*n+j]);
            std::swap(b[(size_t)c],b[(size_t)piv]);
        }
        for(int r=c+1;r<n;r++)
        {
            const double f=K[(size_t)r*n+c]/K[(size_t)c*n+c];
            if(f==0)continue;
            for(int j=c;j<n;j++)K[(size_t)r*n+j]-=f*K[(size_t)c*n+j];
            b[(size_t)r]-=f*b[(size_t)c];
        }
    }
    for(int r=n-1;r>=0;r--)
    {
        double v=b[(size_t)r];
        for(int j=r+1;j<n;j++)v-=K[(size_t)r*n+j]*b[(size_t)j];
        b[(size_t)r]=v/K[(size_t)r*n+r];
    }
    for(int r=0;r<n;r++)if(!std::isfinite(b[(size_t)r]))return false;
    return true;
}

void chol_inverse(const std::vector<double> &L,int n,std::vector<double> &inv)
{
    inv.assign((size_t)n*n,0);
    std::vector<double> e(n),x;
    for(int j=0;j<n;j++)
    {
        std::fill(e.begin(),e.end(),0.0);
        e[j]=1;
        chol_solve(L,n,e,x);
        for(int i=0;i<n;i++)inv[(size_t)i*n+j]=x[i];
    }
}

//(the observation models of one adjustment: the SP3 orbit and clock, the
//satellite and receiver antennas, the dry troposphere)
struct Batch
{
    const Sp3Reader &sp3;
    const RinexClockReader &clk;
    const AntexReader &antex;
    const SignalBiases *osb;
    const PppOpts &opts;
    PppWindup windup;   //(the arcs' wind-up, advanced in time order)
    //(the satellites left out, for the result's account: no antenna entry at
    //the time, no calibration of one of their bands, an orbit or clock no
    //satellite has)
    std::set<SatId> no_antex,no_band,bad_orbit;

    Batch(const Sp3Reader &s,const RinexClockReader &c,const AntexReader &a,
          const SignalBiases *b,const PppOpts &o):
        sp3(s),clk(c),antex(a),osb(b),opts(o)
    {
    }

    bool sp3_at(const SatId &sat,double t,double p[3],double &c) const
    {
        int wk;
        double tw;
        split_time(t,wk,tw);
        return sp3.at(sat,wk,tw,p,c);
    }

    //(the satellite antenna's ionosphere-free range correction (m): its
    //PCO turned into ECEF by the satellite body's axes (x,y,z: the
    //nominal yaw-steering attitude with z to the earth's centre; the x and
    //y offsets of the older blocks reach a few decimetres, so the frame is
    //not a detail), its PCV at the line of sight, and the receiver
    //antenna's PCO/PCV when its type was given)
    double antenna(const PppObs &o,
                   const double xhat[3],const double yhat[3],const double zhat[3],
                   const double e[3],const double enu[3],double el,double az,
                   int week,double tow) const
    {
        double corr=0;
        //(the satellite's own band pair and its weights: BeiDou-3's B1I/B2a
        //differ from GPS's and Galileo's L1/E1 and L5/E5a)
        double f1=0,f2=0,alpha=0,beta=0,kappa=0;
        if(!if_frequencies(o.sat,opts,f1,f2))return 0;
        if_weights(f1,f2,alpha,beta,kappa);
        const char *bn1=antex_band(o.sat,f1);
        const char *bn2=antex_band(o.sat,f2);
        if(const AntexEntry *ae=antex.satellite(o.sat,week,tow))
        {
            auto it1=(bn1?ae->band.find(bn1):ae->band.end());
            auto it2=(bn2?ae->band.find(bn2):ae->band.end());
            if((it1!=ae->band.end())||(it2!=ae->band.end()))
            {
                double pco[3]={0,0,0};
                if(it1!=ae->band.end())
                    for(int j=0;j<3;j++)pco[j]+=alpha*it1->second.pco[j];
                if(it2!=ae->band.end())
                    for(int j=0;j<3;j++)pco[j]-=beta*it2->second.pco[j];
                double body[3];
                for(int j=0;j<3;j++)body[j]=pco[0]*xhat[j]+pco[1]*yhat[j]+pco[2]*zhat[j];
                corr+=dot(e,body);
                const double los[3]={-e[0],-e[1],-e[2]};
                const double cz=std::max(-1.0,std::min(1.0,dot(los,zhat)));
                const double zen=std::acos(cz)*180/PIE;
                //(ANTEX's satellite azimuth: from +y toward +x. Until 7
                //December this was from +x toward +y, 90 degrees less the
                //right one, so Galileo's azimuth-dependent igs20 patterns
                //were read at the wrong azimuth; the fix lowers the LC29H
                //set's heights 0.7 mm at two GeoNet stations over 4 WUM days.
                //GPS's patterns have no azimuth)
                const double saz=antex_satellite_azimuth(los,xhat,yhat);
                double pcv=0;
                if(it1!=ae->band.end())pcv+=alpha*ae->pcv(bn1,zen,saz);
                if(it2!=ae->band.end())pcv-=beta*ae->pcv(bn2,zen,saz);
                //(the products' satellite PCVs are a correction to add to
                //the modelled range: taking them off instead put two GeoNet
                //stations' heights about 56 mm low on day 318)
                corr+=pcv;
            }
        }
        if(!opts.receiver_antenna.empty())
        {
            if(const AntexEntry *re=receiver_entry())
            {
                //(both bands' calibrations, each its own or the IGS
                //convention's substitute (AntexReader::receiver_band): an
                //antenna with L1 alone for an L1/L5 pair took alpha*PCO(L1),
                //2.26 times L1's, for the combination's offset and put a GeoNet station's
                //height 62 mm low. Neither half is applied alone)
                const std::string rb1=bn1?AntexReader::receiver_band(*re,bn1):std::string();
                const std::string rb2=bn2?AntexReader::receiver_band(*re,bn2):std::string();
                if(!rb1.empty()&&!rb2.empty())
                {
                    const AntexBand &b1=re->band.at(rb1),&b2=re->band.at(rb2);
                    double pco[3]={0,0,0};
                    for(int j=0;j<3;j++)pco[j]=alpha*b1.pco[j]-beta*b2.pco[j];
                    //(enu is east, north, up; the PCO north, east, up)
                    corr-=enu[1]*pco[0]+enu[0]*pco[1]+enu[2]*pco[2];
                    const double zen=90.0-el;
                    const double raz=(az<0)?az+360:az;
                    //(the ANTEX 1.4 text: "observed distance = geometric
                    //distance to the mean phase center + phase center
                    //variations", for the receiver and the satellite
                    //alike, so both go on the modelled range with a plus)
                    corr+=alpha*re->pcv(rb1,zen,raz)-beta*re->pcv(rb2,zen,raz);
                }
            }
        }
        return corr;
    }

    //(the receiver antenna's entry, looked up once rather than through the
    //whole file for every observation)
    const AntexEntry *receiver_entry() const
    {
        if(!rx_looked)
        {
            rx_entry=opts.receiver_antenna.empty()?nullptr:antex.receiver(opts.receiver_antenna);
            rx_looked=true;
        }
        return rx_entry;
    }
    mutable const AntexEntry *rx_entry=nullptr;
    mutable bool rx_looked=false;

    //(the same antenna terms band by band, m on each band's modelled range,
    //for ambiguity resolution's Melbourne-Wubbena: the products' antenna
    //model applies to code and phase alike (WUM: "ANTEX phase center model
    //has been applied to both code and phase biases"), and igs20's PCOs
    //differ between the bands by decimetres (Block IIIA G01 z 1185.75 and
    //681.61 mm on L1 and L2), which in MW is tenths of a cycle between
    //blocks. a1 and a2 stay 0 for a band the ANTEX hasn't)
    void antenna_bands(const PppObs &o,
                       const double xhat[3],const double yhat[3],const double zhat[3],
                       const double e[3],const double enu[3],double el,double az,
                       int week,double tow,double &a1,double &a2) const
    {
        a1=a2=0;
        double f1=0,f2=0;
        if(!if_frequencies(o.sat,opts,f1,f2))return;
        const char *bn[2]={antex_band(o.sat,f1),antex_band(o.sat,f2)};
        double *out[2]={&a1,&a2};
        if(const AntexEntry *ae=antex.satellite(o.sat,week,tow))
        {
            const double los[3]={-e[0],-e[1],-e[2]};
            const double cz=std::max(-1.0,std::min(1.0,dot(los,zhat)));
            const double zen=std::acos(cz)*180/PIE;
            //(ANTEX's satellite azimuth, from +y toward +x, as antenna()'s)
            const double saz=antex_satellite_azimuth(los,xhat,yhat);
            for(int k=0;k<2;k++)
            {
                if(!bn[k])continue;
                auto it=ae->band.find(bn[k]);
                if(it==ae->band.end())continue;
                double body[3];
                for(int j=0;j<3;j++)
                    body[j]=it->second.pco[0]*xhat[j]+it->second.pco[1]*yhat[j]+it->second.pco[2]*zhat[j];
                *out[k]+=dot(e,body)+ae->pcv(bn[k],zen,saz);
            }
        }
        if(!opts.receiver_antenna.empty())
        {
            if(const AntexEntry *re=receiver_entry())
            {
                const double zen=90.0-el;
                const double raz=(az<0)?az+360:az;
                //(each band's own calibration or its substitute, both or
                //neither, as antenna() takes them)
                const std::string rb[2]={bn[0]?AntexReader::receiver_band(*re,bn[0]):std::string(),
                                         bn[1]?AntexReader::receiver_band(*re,bn[1]):std::string()};
                if(!rb[0].empty()&&!rb[1].empty())
                    for(int k=0;k<2;k++)
                    {
                        const double *p=re->band.at(rb[k]).pco;
                        *out[k]+=-(enu[1]*p[0]+enu[0]*p[1]+enu[2]*p[2])+re->pcv(rb[k],zen,raz);
                    }
            }
        }
    }

    //(a satellite's OSB series for its observations' four attributes,
    //looked up once: the attributes are the file's, the same every epoch)
    struct SeriesCache
    {
        std::string sig[4];
        const std::vector<BiasRecord> *s[4]={nullptr,nullptr,nullptr,nullptr};
    };
    std::map<SatId,SeriesCache> series_cache;
    const SeriesCache &series_of(const PppObs &o)
    {
        const char *sig[4]={o.sc1,o.sc2,o.sl1,o.sl2};
        auto it=series_cache.find(o.sat);
        if(it!=series_cache.end())
        {
            bool same=true;
            for(int k=0;k<4;k++)same=same&&(it->second.sig[k]==sig[k]);
            if(same)return it->second;
        }
        SeriesCache c;
        for(int k=0;k<4;k++)
        {
            c.sig[k]=sig[k];
            c.s[k]=(osb&&(c.sig[k].size()==3))?osb->series(o.sat,c.sig[k]):nullptr;
        }
        return series_cache[o.sat]=c;
    }

    //(ambiguity resolution's biases at the epoch: each band's code OSB by
    //its own attribute (through dsb()'s links where the file has no record
    //of it), each band's phase OSB (any tracking of the band), on the
    //ionosphere-free code and phase. Where no record's interval holds the
    //epoch, the float takes the nearest record's value, however far: a
    //near-real-time run's daily records end at the run's own hour (the
    //339 14:00 run's at 340 14:00) while a day's file goes on, and leaving
    //those phases out cost the LC29H's day-340 file 2926 of its 13014; the
    //epoch then leaves the fixing (bias_ok false), as design 2.3 has it)
    void band_biases(const PppObs &o,double t,SatEval &sm)
    {
        sm.code_bias=0;
        sm.phase_bias=0;
        sm.phase_ok=true;
        sm.bias_ok=false;
        if(!osb)return;
        double f1=0,f2=0,a1=0,b1=0,k1=0;
        if(!if_frequencies(o.sat,opts,f1,f2))return;
        if_weights(f1,f2,a1,b1,k1);
        const double lam1=CLIGHT/f1,lam2=CLIGHT/f2;
        const SeriesCache &c=series_of(o);
        bool cg1=false,cg2=false;
        auto code_osb=[&](int k,double lam,bool &gap)
        {
            gap=false;
            if(c.s[k])return osb->bias_m(*c.s[k],t,lam,1e30,&gap);
            return (c.sig[k].size()==3)?osb->osb(o.sat,c.sig[k]):NAN;
        };
        sm.cb1=code_osb(0,lam1,cg1);
        sm.cb2=code_osb(1,lam2,cg2);
        const bool code_ok=std::isfinite(sm.cb1)&&std::isfinite(sm.cb2);
        if(code_ok)sm.code_bias=a1*sm.cb1-b1*sm.cb2;
        sm.phase_missing=(c.s[2]?0:1)|(c.s[3]?0:2);
        if(c.s[2]&&c.s[3])
        {
            bool g1=false,g2=false;
            sm.pb1=osb->bias_m(*c.s[2],t,lam1,1e30,&g1);
            sm.pb2=osb->bias_m(*c.s[3],t,lam2,1e30,&g2);
            if(std::isfinite(sm.pb1)&&std::isfinite(sm.pb2))
            {
                sm.phase_bias=a1*sm.pb1-b1*sm.pb2;
                sm.bias_ok=code_ok&&!cg1&&!cg2&&!g1&&!g2;
            }
            else sm.phase_ok=false;
        }
    }

    //(one satellite's modelled range terms at an epoch: the geometric
    //range from the station at Xr (the estimate plus the tides; transmit
    //time iterated, earth rotation during the transit), Shapiro, the
    //satellite clock with its relativistic term, the antennas, the dry
    //troposphere, and the phase wind-up. false when the observation is to
    //be left out: below the mask, or the nominal attitude in doubt through
    //a noon or midnight turn or the shadow)
    bool satellite(const PppObs &o,int week,double tow,double trx,const double Xr[3],
                   const PppEpochEnv &env,const Gpt3Site *site,double zhd_fallback,
                   double lat,double lon,double h,int doy,SatEval &sm)
    {
        double tau=0.075,p[3]={0,0,0},q0[3]={0,0,0},clk_sv=0,tt=trx;
        bool got=false;
        for(int k=0;k<5;k++)
        {
            tt=trx-tau;
            double q[3],c=NAN;
            if(!sp3_at(o.sat,tt,q,c))break;
            q0[0]=q[0];
            q0[1]=q[1];
            q0[2]=q[2];
            //(the earth's rotation during the transit)
            const double th=OMEGA_EARTH*tau;
            const double ct=std::cos(th),st=std::sin(th);
            p[0]=ct*q[0]+st*q[1];
            p[1]=-st*q[0]+ct*q[1];
            p[2]=q[2];
            const double d[3]={p[0]-Xr[0],p[1]-Xr[1],p[2]-Xr[2]};
            tau=norm(d)/CLIGHT;
            clk_sv=c;
            got=true;
        }
        if(!got)return false;
        //(an orbit no GNSS satellite has (a record the reader let through,
        //or an interpolation across what it didn't) is no orbit: the
        //observation goes, not the day)
        {
            const double rq=norm(q0);
            if(!std::isfinite(rq)||(rq<1.0e7)||(rq>5.0e7))
            {
                bad_orbit.insert(o.sat);
                return false;
            }
        }
        //(the RINEX clock file first: its 30 s samples are the product of
        //record. The SP3's own clock column is coarser (5 minutes for
        //Wuhan's, 15 for the IGS finals' 15M files) and, interpolated
        //linearly, left the phase's rms at 2.3 cm instead of 0.7-1.2 cm and
        //the day-305 height 45 mm out; it is only a fallback where the
        //clock file has none (its SP3 reader already gives none for the
        //products' 999999.999999 us marker)
        {
            int wk;
            double tw;
            split_time(tt,wk,tw);
            double clk_file=NAN;
            if(!clk.at(o.sat,wk,tw,clk_file))
            {
                if(!std::isfinite(clk_sv)||(std::fabs(clk_sv)>1e-2))
                {
                    split_time(trx,wk,tw);
                    if(!clk.at(o.sat,wk,tw,clk_file))return false;
                }
                else clk_file=clk_sv;
            }
            clk_sv=clk_file;
        }
        if(!std::isfinite(clk_sv)||(std::fabs(clk_sv)>=1e-2))
        {
            bad_orbit.insert(o.sat);
            return false;
        }
        //(the satellite's velocity from the SP3 positions, for the
        //relativistic clock term and the attitude)
        double v[3]={0,0,0};
        {
            const double step=0.5;
            double pp[3],pm[3],cc;
            const bool hp=sp3_at(o.sat,tt+step,pp,cc);
            const bool hm=sp3_at(o.sat,tt-step,pm,cc);
            if(hp&&hm)
                for(int j=0;j<3;j++)v[j]=(pp[j]-pm[j])/(2*step);
            else if(hp)
                for(int j=0;j<3;j++)v[j]=(pp[j]-q0[j])/step;
            else if(hm)
                for(int j=0;j<3;j++)v[j]=(q0[j]-pm[j])/step;
        }
        double dtrel=0;
        if(opts.relativity)dtrel=-2.0*dot(q0,v)/(CLIGHT*CLIGHT);
        //(the satellites through the noon and midnight turns and the
        //shadow, where no nominal yaw attitude holds: dropped, as the
        //design does without an ORBEX attitude)
        if(opts.drop_attitude)
        {
            AttitudeTurn turn;
            if(!attitude_turn(q0,v,env.sun,opts.max_yaw_rate_deg*PIE/180.0,opts.attitude_margin,turn))
                return false;
            if(turn.irregular())return false;
        }
        //(the carrier phase wind-up: the cycles come off the observed
        //phase, so the model's range carries kappa of them (see below))
        double wc=0;
        if(opts.windup&&!windup.at(o.sat,o.arc,q0,Xr,env.sun,wc))return false;
        //(the line of sight from the receiver)
        double d[3]={p[0]-Xr[0],p[1]-Xr[1],p[2]-Xr[2]};
        const double rho=norm(d);
        if(!(rho>0))return false;
        double e[3]={d[0]/rho,d[1]/rho,d[2]/rho};
        const double slat=std::sin(lat*PIE/180),clat=std::cos(lat*PIE/180);
        const double slon=std::sin(lon*PIE/180),clon=std::cos(lon*PIE/180);
        double enu[3];
        enu[0]=-slon*e[0]+clon*e[1];
        enu[1]=-slat*clon*e[0]-slat*slon*e[1]+clat*e[2];
        enu[2]=clat*clon*e[0]+clat*slon*e[1]+slat*e[2];
        const double el=std::asin(std::max(-1.0,std::min(1.0,enu[2])))*180/PIE;
        if(el<opts.elevation_mask)return false;
        const double az=std::atan2(enu[0],enu[1])*180/PIE;
        double mh,mw;
        if(site)site->mapping(el,mh,mw);
        else niell_mapping(lat,h,doy,el,mh,mw);
        const double zhd=site?site->zhd_m:zhd_fallback;
        double shapiro=0;
        if(opts.shapiro)
        {
            const double r1=norm(Xr),r2=norm(p);
            const double arg=(r1+r2+rho)/(r1+r2-rho);
            if(arg>0)shapiro=2.0*GM_EARTH/(CLIGHT*CLIGHT)*std::log(arg);
        }
        //(the satellite body's axes at the transmit time: the nominal
        //yaw-steering attitude. where the Sun is on the radial there is
        //none; then the orbit-normal frame, though with drop_attitude on
        //the satellite has already been left out by then)
        double bx[3]={0,0,0},by[3]={0,0,0},bz[3]={0,0,0};
        if(!nominal_attitude(q0,env.sun,bx,by,bz))
        {
            const double rn=norm(q0);
            if(rn>0)for(int j=0;j<3;j++)bz[j]=-q0[j]/rn;
            double hvec[3];
            cross(q0,v,hvec);
            const double hn=norm(hvec);
            if(hn>1e-6)for(int j=0;j<3;j++)by[j]=hvec[j]/hn;
            cross(by,bz,bx);
        }
        //(with an antenna file, a satellite it has no entry for at the time
        //is left out: its phase centre isn't known (a new satellite the
        //cached file predates, or a PRN given to one). Until 7 December 2026
        //it was used with no offset at all: three such satellites moved
        //one day up 4.4 mm and its sigma0 from 0.48 to 0.58, unsaid)
        const AntexEntry *sat_entry=(antex.size()>0)?antex.satellite(o.sat,week,tow):nullptr;
        if(opts.antenna_required&&(antex.size()>0)&&!sat_entry)
        {
            no_antex.insert(o.sat);
            return false;
        }
        //(a satellite without a calibration for both bands is left out)
        if(opts.antenna_bands_required&&sat_entry)
        {
            double bf1=0,bf2=0;
            if(if_frequencies(o.sat,opts,bf1,bf2))
            {
                const char *n1=antex_band(o.sat,bf1),*n2=antex_band(o.sat,bf2);
                if((n1||n2)&&((n1&&sat_entry->band.find(n1)==sat_entry->band.end())||
                              (n2&&sat_entry->band.find(n2)==sat_entry->band.end())))
                {
                    no_band.insert(o.sat);
                    return false;
                }
            }
        }
        const double ant=antenna(o,bx,by,bz,e,enu,el,az,week,tow);
        //(windup_cycles is RTKLIB windupcorr's quantity: the cycles the
        //observed phase has gained, so the model's range gains kappa of
        //them (the other way put the east 16 mm out one day))
        double sf1=0,sf2=0,sa=0,sb=0,kappa=0;
        if(!if_frequencies(o.sat,opts,sf1,sf2))return false;
        if_weights(sf1,sf2,sa,sb,kappa);
        sm.base=rho+shapiro+zhd*mh+ant-CLIGHT*(clk_sv+dtrel)+kappa*wc;
        //(the satellites' code biases: each band's code carries its signal's
        //OSB over the products' reference, so the ionosphere-free code
        //carries alpha*OSB1 - beta*OSB2, which the modelled range gains. The
        //file's datum makes it zero on the clocks' own pair (GPS C1W/C2W at
        //WUM and the IGS), so on C1C/C2W it is alpha times C1C-C1W, a few
        //decimetres; on L1/L5, E1/E5a and B1I/B2a it is metres. Until
        //7 December this was alpha*(OSB1-OSB2), which is alpha*OSB1 -
        //beta*OSB2 less OSB2: on WUM's day 318 that left 3.6 m rms per GPS
        //satellite on L1/L2, 2.3 m on Galileo and 13.5 m on BeiDou-3. Only
        //where both bands' OSBs are known; else none)
        if(opts.ar.on)
        {
            //(ambiguity resolution: each band's code and phase OSB by its own
            //attribute and time, and each band's antenna terms)
            band_biases(o,trx,sm);
            antenna_bands(o,bx,by,bz,e,enu,el,az,week,tow,sm.ant1,sm.ant2);
        }
        else if(osb)
        {
            double f1=0,f2=0,a1=0,b1=0,k1=0;
            const bool have=if_frequencies(o.sat,opts,f1,f2);
            if(have)if_weights(f1,f2,a1,b1,k1);
            const char *s1=have?code_signal(o.sat,f1):nullptr;
            const char *s2=have?code_signal(o.sat,f2):nullptr;
            if(s1&&s2)
            {
                const double o1=osb->osb(o.sat,s1),o2=osb->osb(o.sat,s2);
                if(std::isfinite(o1)&&std::isfinite(o2))sm.code_bias=a1*o1-b1*o2;
            }
        }
        sm.mw=mw;
        sm.el=el;
        sm.az=az;
        sm.e[0]=e[0];
        sm.e[1]=e[1];
        sm.e[2]=e[2];
        sm.cot=std::cos(el*PIE/180)/std::sin(el*PIE/180);
        return true;
    }
};

}

bool ppp_read_day(const std::string &filename,const PppOpts &opts,
                  std::vector<PppEpoch> &epochs,std::string &err)
{
    epochs.clear();
    if(!(opts.f1>opts.f2)||!(opts.f2>0))
    {
        err="ppp: the two bands' frequencies are wrong";
        return false;
    }
    RinexObsReader reader;
    reader.band2_l5=near_freq(opts.f2,1176.45e6);
    //(each kind's best attribute on its own, its bias by that attribute)
    reader.one_signal=false;
    //(BeiDou's band 1 B1I alone, its pair's bds_f1: a file with C2I gives
    //it as before, and one without never gives B1C in its place)
    reader.bds_l1=RinexObsReader::BdsL1::B1I;
    if(!reader.open(filename,err))return false;
    const double interval=(reader.interval>0)?reader.interval:30.0;
    std::vector<ObsValue> obs,band2;
    int week=0,arc_count=0;
    double tow=0;
    std::map<SatId,int> arc_of;
    std::map<SatId,PppSlips> slips;
    //(after an epoch flagged 1 (a receiver restart) the codes are metres
    //out while the receiver settles: no code observations for the next
    //five minutes, as design 3.4 has it. The phases carry on and the slip
    //detector decides their arcs)
    double code_drop_until=-1;
    //(the last restart's time, for the slip detector's Melbourne-Wubbena
    //suspension: the codes settle over the same five minutes)
    double restart_t=NAN;
    //(each system's attributes, the file's for every epoch: "C1C" "C2W"
    //"L1C" "L2W" for GPS, the letter J for QZSS)
    struct Attrs{char c1[4],c2[4],l1[4],l2[4];};
    std::map<char,Attrs> attrs;
    for(char sys:{'G','J','E','C'})
    {
        Attrs a;
        auto put=[&](char *dst,const std::string &s)
        {
            std::memset(dst,0,4);
            if(s.size()==3)std::memcpy(dst,s.data(),3);
        };
        put(a.c1,reader.obs_code(sys,1,'C'));
        put(a.l1,reader.obs_code(sys,1,'L'));
        put(a.c2,reader.obs_code(sys,2,'C'));
        put(a.l2,reader.obs_code(sys,2,'L'));
        attrs[sys]=a;
    }
    while(reader.next(week,tow,obs,&band2))
    {
        PppEpoch e;
        e.week=week;
        e.tow=tow;
        const double t=(double)week*604800.0+tow;
        if(reader.last_flag==1){code_drop_until=t+300.0;restart_t=t;}
        e.restart=(reader.last_flag==1);
        std::map<SatId,const ObsValue*> second;
        for(const ObsValue &v:band2)second[v.sat]=&v;
        for(const ObsValue &v:obs)
        {
            if(v.l1c)continue;
            if(!dual_band_system(v.sat,opts))continue;
            auto it=second.find(v.sat);
            if(it==second.end())continue;
            const ObsValue &b=*it->second;
            if(!std::isfinite(v.C)||!std::isfinite(v.L)||
               !std::isfinite(b.C)||!std::isfinite(b.L))continue;
            //(the slip detector splits the arcs: the receiver's own
            //loss-of-lock flag, a gap, a geometry-free phase jump or a
            //Melbourne-Wubbena jump. The elevation is not known here (no
            //orbit until the batch has one), so its threshold is the base)
            //(the combination's weights and the slip detector's
            //frequencies are the satellite's own pair)
            double f1=0,f2=0,alpha=0,beta=0,kappa=0;
            if(!if_frequencies(v.sat,opts,f1,f2))continue;
            if_weights(f1,f2,alpha,beta,kappa);
            PppSlipInput si;
            si.t=t;
            si.l1=v.L;
            si.l2=b.L;
            si.c1=v.C;
            si.c2=b.C;
            si.f1=f1;
            si.f2=f2;
            si.el_deg=NAN;
            //(and at a restart (an epoch flagged 1: the module's power
            //failure, or the receiver started again on a day's file it
            //appends to) every satellite's arc is new, its ambiguity with it:
            //a short restart's gap isn't one, and the codes' settling turns
            //Melbourne-Wubbena off, so a slip of whole cycles in both bands
            //could pass the geometry-free test alone)
            si.lli=((v.lli&1)!=0)||((b.lli&1)!=0)||e.restart;
            //(LLI bit 1, a half-cycle ambiguity set or cleared: the design's
            //cleaning splits the arc on a change of it; and the time since
            //the last restart, while the codes are set aside and
            //Melbourne-Wubbena cannot be trusted)
            si.half_cycle=((v.lli&2)!=0)||((b.lli&2)!=0);
            si.since_restart=std::isfinite(restart_t)?(t-restart_t):NAN;
            si.interval=interval;
            auto ar=arc_of.find(v.sat);
            if((ar==arc_of.end())||slips[v.sat].at(si))
                arc_of[v.sat]=arc_count++;
            PppObs o;
            o.sat=v.sat;
            o.arc=arc_of[v.sat];
            o.code=(t<code_drop_until)?NAN:(alpha*v.C-beta*b.C);
            o.phase=alpha*(v.L*CLIGHT/f1)-beta*(b.L*CLIGHT/f2);
            //(the bands' own observations and their attributes, for
            //ambiguity resolution)
            o.l1=v.L;
            o.l2=b.L;
            o.c1=v.C;
            o.c2=b.C;
            {
                const char letter=v.sat.qzss()?'J':system_letter(v.sat.system);
                auto at=attrs.find(letter);
                if(at!=attrs.end())
                {
                    std::memcpy(o.sc1,at->second.c1,4);
                    std::memcpy(o.sl1,at->second.l1,4);
                    std::memcpy(o.sc2,at->second.c2,4);
                    std::memcpy(o.sl2,at->second.l2,4);
                }
            }
            o.half_cycle=si.half_cycle;
            o.settling=(t<code_drop_until);
            e.obs.push_back(o);
        }
        if(!e.obs.empty())epochs.push_back(std::move(e));
    }
    reader.close();
    if(epochs.empty())
    {
        err=filename+" has no usable dual-band observations";
        return false;
    }
    //(arcs under min_arc_seconds are dropped: too short for their
    //ambiguity to be told apart from the wet delay and the clock)
    std::map<int,double> first_t,last_t;
    for(const PppEpoch &e:epochs)
    {
        const double t=(double)e.week*604800.0+e.tow;
        for(const PppObs &o:e.obs)
        {
            auto ft=first_t.find(o.arc);
            if(ft==first_t.end())first_t[o.arc]=t;
            last_t[o.arc]=t;
        }
    }
    bool restart_pending=false;
    for(PppEpoch &e:epochs)
    {
        std::vector<PppObs> keep;
        for(const PppObs &o:e.obs)
            if(last_t[o.arc]-first_t[o.arc]>=opts.min_arc_seconds)
                keep.push_back(o);
        e.obs.swap(keep);
        //(a restart whose own epoch goes is the next kept epoch's)
        if(e.restart&&e.obs.empty())restart_pending=true;
        else if(restart_pending&&!e.obs.empty()){e.restart=true;restart_pending=false;}
    }
    epochs.erase(std::remove_if(epochs.begin(),epochs.end(),
                                [](const PppEpoch &e){return e.obs.empty();}),epochs.end());
    if(epochs.empty())
    {
        err=filename+" has no usable dual-band observations";
        return false;
    }
    return true;
}

namespace {

//(what a pass collects per observation for ambiguity resolution)
struct ObsAux
{
    double el=NAN;       //(deg; NAN: the observation wasn't in the pass)
    double mwc=NAN;      //(Melbourne-Wubbena, wide-lane cycles, each band's OSBs and antenna off)
    double vphase=NAN;   //(the post-fit phase residual, m: the fit less the observation)
    bool bias_ok=false;  //(both bands' code and phase OSBs at the epoch)
    int phase_missing=0; //(SatEval's: the bands with no phase OSB record)
};

//(a fixed single difference: arc a's ambiguity less arc b's, m)
struct SdFix
{
    int arc_a=-1,arc_b=-1;
    double value=0;
};

//(what a pass does besides its solve)
struct PassMode
{
    bool init_amb=false;      //(each arc's ambiguity from its first phase: the first pass)
    bool need_cov=false;      //(the normal matrix's full inverse)
    bool update_cells=false;  //(the residuals become the next pass's empirical weights)
    bool outliers=false;      //(the normalized residuals mark the outliers)
    bool blocks=false;        //(the block covariance from the residuals; with need_cov)
    const std::vector<SdFix> *fixes=nullptr;      //(pseudo-observations)
    std::vector<std::vector<ObsAux>> *aux=nullptr;//(per epoch and observation)
};

//(Melbourne-Wubbena in wide-lane cycles with each band's OSBs and antenna
//terms off, code and phase alike: the wide-lane phase less the narrow-lane
//code. NAN where the epoch's biases or observations aren't all there)
double mw_corrected(const PppObs &o,const SatEval &sm,const PppOpts &opts)
{
    if(!sm.bias_ok)return NAN;
    if(!std::isfinite(o.l1)||!std::isfinite(o.l2)||!std::isfinite(o.c1)||!std::isfinite(o.c2))return NAN;
    double f1=0,f2=0;
    if(!if_frequencies(o.sat,opts,f1,f2))return NAN;
    const double lam1=CLIGHT/f1,lam2=CLIGHT/f2,lw=CLIGHT/(f1-f2);
    const double l1=o.l1-(sm.pb1+sm.ant1)/lam1;
    const double l2=o.l2-(sm.pb2+sm.ant2)/lam2;
    const double c1=o.c1-sm.cb1-sm.ant1;
    const double c2=o.c2-sm.cb2-sm.ant2;
    return (l1-l2)-(f1*c1+f2*c2)/((f1+f2)*lw);
}

//(the day's adjustment: its parameters' layout and state, a pass at a time.
//The float is ppp_batch's passes as they always were; ambiguity resolution
//copies it and runs passes with its fixed single differences)
struct Adjustment
{
    const std::vector<PppEpoch> &epochs;
    const ErpReader *erp;
    const Gpt3Model *gpt3;
    const BlqEntry *ocean;
    const PppOpts &opts;
    Batch batch;
    LinearKnots wk,gk;
    int nw=0,ng=0,base_wet=3,base_gn=0,base_ge=0,base_amb=0,namb=0;
    int base_isb=0,i_isb_gal=0,i_isb_bds=0,i_isb_qzs=0,np=0;
    bool has_gal=false,has_bds=false,has_qzs=false;
    std::map<int,int> arc_index;
    std::vector<double> x;
    //(the outliers: code and phase of each observation separately)
    std::vector<std::vector<unsigned char>> reject_code,reject_phase;
    long n_rejected=0;
    double sigma0=1;
    std::vector<double> C;
    long final_nc=0,final_nph=0;
    //(and per system, weight_system's order: GPS (QZSS with it), Galileo,
    //BeiDou-3: the final pass's used observations and its distinct
    //satellites; at least one used observation puts a satellite in)
    long final_obs_sys[3]={0,0,0},final_sats_sys[3]={0,0,0};
    double final_ssc=0,final_ssph=0;
    long n_active_amb=0;
    int done=0;
    //(arcs whose phases were left out for a singular ambiguity)
    int dropped_arcs=0;
    //(the empirical weights' cells: 3 constellations x code/phase x 6 bins)
    std::vector<WeightCell> cells;
    //(the block covariance of the last pass that made one (PassMode::blocks):
    //x, y, z and the day's mean wet delay, m^2, in blocks of
    //opts.sigma_block (an hour when that is 0) [0] and of
    //ppp_sigma_block_lens [1..3], with each one's blocks: the jackknife
    //(blk_cov) and the plain sum beside it (blk_cov1), and the blocks whose
    //jackknife couldn't be had and took the plain sum; and the mean wet
    //delay's formal variance (unscaled, the normal matrix's inverse))
    double blk_cov[4][4][4]={};
    double blk_cov1[4][4][4]={};
    int blk_n[4]={0,0,0,0};
    int blk_fallback[4]={0,0,0,0};
    double wet_var_formal=0;
    //(the normal matrix's diagonal in the pass that made the blocks, its
    //pseudo-observations in: which parameters a block holds alone)
    std::vector<double> ndiag;

    Adjustment(const std::vector<PppEpoch> &ep,const Sp3Reader &sp3,const RinexClockReader &clk,
               const AntexReader &antex,const ErpReader *e,const Gpt3Model *g,const SignalBiases *osb,
               const BlqEntry *oc,const PppOpts &o):
        epochs(ep),erp(e),gpt3(g),ocean(oc),opts(o),batch(sp3,clk,antex,osb,o),cells((size_t)(3*2*6))
    {
    }

    bool setup(const double approx[3],std::string &err)
    {
        double tf=1e300,tl=-1e300;
        for(const PppEpoch &e:epochs)
        {
            const double t=(double)e.week*604800.0+e.tow;
            tf=std::min(tf,t);
            tl=std::max(tl,t);
        }
        wk.setup(tf,tl,opts.wet_interval);
        gk.setup(tf,tl,opts.gradient_interval);
        nw=wk.n;
        ng=opts.gradients?gk.n:0;
        base_wet=3;
        base_gn=base_wet+nw;
        base_ge=base_gn+ng;
        base_amb=base_ge+ng;
        //(which constellations besides GPS are in the day's observations: each
        //gets one inter-system bias, a constant offset of its receiver clock
        //from GPS's, in metres. GPS's own is the epoch clock)
        //(QZSS too: its codes are L1 C/A with L2C or L5, against GPS's
        //P(Y) on L2, so the receiver's delays differ; with GPS's own clock
        //that difference went into its codes' residuals)
        has_gal=has_bds=has_qzs=false;
        for(const PppEpoch &e:epochs)
            for(const PppObs &o:e.obs)
            {
                if(o.sat.system==System::Galileo)has_gal=true;
                else if(o.sat.system==System::BeiDou)has_bds=true;
                else if(o.sat.qzss())has_qzs=true;
            }
        arc_index.clear();
        for(const PppEpoch &e:epochs)
            for(const PppObs &o:e.obs)
            {
                if(o.arc<0)
                {
                    err="ppp: an observation has no arc";
                    return false;
                }
                arc_index.emplace(o.arc,(int)arc_index.size());
            }
        namb=(int)arc_index.size();
        base_isb=base_amb+namb;
        i_isb_gal=base_isb;
        i_isb_bds=base_isb+(has_gal?1:0);
        i_isb_qzs=i_isb_bds+(has_bds?1:0);
        np=base_isb+(has_gal?1:0)+(has_bds?1:0)+(has_qzs?1:0);
        x.assign(np,0.0);
        x[0]=approx[0];
        x[1]=approx[1];
        x[2]=approx[2];
        for(int k=0;k<nw;k++)x[base_wet+k]=0.1;
        reject_code.assign(epochs.size(),std::vector<unsigned char>());
        reject_phase.assign(epochs.size(),std::vector<unsigned char>());
        for(size_t i=0;i<epochs.size();i++)
        {
            reject_code[i].assign(epochs[i].obs.size(),0);
            reject_phase[i].assign(epochs[i].obs.size(),0);
        }
        C.assign((size_t)np*np,0);
        return true;
    }

    //(the a priori sigma: 1 m code and 1 cm phase over sin(el), or another
    //power of it for the harness's experiments)
    double apriori_sigma(bool phase,double el) const
    {
        const double s0=phase?opts.phase_sigma:opts.code_sigma;
        if(opts.elevation_power==1.0)return s0/std::sin(el*PIE/180);
        return s0/std::pow(std::sin(el*PIE/180),opts.elevation_power);
    }
    bool empirical(bool phase) const
    {
        return opts.empirical_weights&&(phase?opts.empirical_phase:opts.empirical_code);
    }
    double weight_sigma(const PppObs &o,bool phase,double el) const
    {
        if(!empirical(phase))return apriori_sigma(phase,el);
        const int bin=opts.empirical_by_elevation?weight_bin(el):0;
        const WeightCell &c=cells[(size_t)((weight_system(o.sat)*2+(phase?1:0))*6+bin)];
        if(c.sigma>0)return opts.empirical_by_elevation?c.sigma:c.sigma*apriori_sigma(phase,el);
        return apriori_sigma(phase,el);
    }

    //(the block covariance from a pass's residuals (work's items hold them by
    //then) and its normal matrix's inverse C. An observation moves the
    //solution by C d w y, d its design centred by its epoch's clock
    //elimination (a - s/S). A block's observations together, s = sum of
    //w v d over them, M = sum of w d d^T:
    //  the plain sum (CR1): its effect on x, y, z and the day's mean wet
    //  delay is the rows of C times s; squared and summed over the B blocks,
    //  times B/(B-1);
    //  the jackknife (CR3): leaving the block out moves the solution by
    //  (N - M)^-1 s = C (I - M C)^-1 s, the block's own leverage undone (the
    //  ambiguities, wet knots and position its observations also set took
    //  part of its errors out of its residuals); squared and summed, times
    //  (B-1)/B. Its parameters it alone holds (an arc inside it, an edge wet
    //  knot: nothing of them in the normal matrix outside it) go first, by
    //  elimination within the block, since leaving it out leaves them out.
    //  A block whose system is singular (two such arcs held to each other by
    //  a fixed single difference) takes its plain sum.
    //Both in m^2 whatever the weights' scale. The blocks are the GPS day's
    //own (absolute time over the length), so a partial day's line up with a
    //whole one's. A fixed pass's N and C have its pseudo-observations in
    //them; they are no block's (their errors are the integers', taken as
    //right))
    void block_scores(const std::vector<EpochWork> &work)
    {
        //(the rows: x, y, z, and the wet knots' mean over the epochs, the
        //day's mean wet delay as fill() reports it)
        std::vector<double> F((size_t)4*np,0.0);
        for(int r=0;r<3;r++)
            for(int p=0;p<np;p++)F[(size_t)r*np+p]=C[(size_t)r*np+p];
        std::vector<double> cw((size_t)nw,0.0);
        long ne=0;
        for(const PppEpoch &e:epochs)
        {
            double f=0;
            const int i=wk.index((double)e.week*604800.0+e.tow,f);
            cw[(size_t)i]+=1-f;
            cw[(size_t)i+1]+=f;
            ne++;
        }
        if(ne>0)for(double &c:cw)c/=(double)ne;
        wet_var_formal=0;
        for(int k=0;k<nw;k++)
        {
            if(cw[(size_t)k]==0)continue;
            for(int p=0;p<np;p++)F[(size_t)3*np+p]+=cw[(size_t)k]*C[(size_t)(base_wet+k)*np+p];
            for(int q=0;q<nw;q++)
                wet_var_formal+=cw[(size_t)k]*cw[(size_t)q]*C[(size_t)(base_wet+k)*np+base_wet+q];
        }
        double lens[4]={(opts.sigma_block>0)?opts.sigma_block:3600.0,0,0,0};
        for(int L=0;L<3;L++)lens[L+1]=ppp_sigma_block_lens[L];
        //(the epochs with observations, in time order as the work is)
        std::vector<int> ew;
        for(size_t k=0;k<work.size();k++)if(!work[k].item.empty())ew.push_back((int)k);
        //(a parameter's place in the block's list, and in its epoch's)
        std::vector<int> pos((size_t)np,-1),epos((size_t)np,-1);
        for(int L=0;L<4;L++)
        {
            double c1[4][4]={},c3[4][4]={};
            int B=0,fallback=0;
            //(one block: its epochs ew[a..b))
            auto block=[&](size_t a,size_t b)
            {
                //(its parameters, and M and s on them)
                std::vector<int> P;
                for(size_t k=a;k<b;k++)P.insert(P.end(),work[(size_t)ew[k]].idx.begin(),work[(size_t)ew[k]].idx.end());
                std::sort(P.begin(),P.end());
                P.erase(std::unique(P.begin(),P.end()),P.end());
                const int p=(int)P.size();
                for(int j=0;j<p;j++)pos[(size_t)P[(size_t)j]]=j;
                std::vector<double> M((size_t)p*p,0.0),s((size_t)p,0.0),d;
                std::vector<int> loc;
                for(size_t k=a;k<b;k++)
                {
                    const EpochWork &w=work[(size_t)ew[k]];
                    const int m=(int)w.idx.size();
                    loc.resize((size_t)m);
                    d.resize((size_t)m);
                    for(int q=0;q<m;q++)
                    {
                        loc[(size_t)q]=pos[(size_t)w.idx[(size_t)q]];
                        epos[(size_t)w.idx[(size_t)q]]=q;
                    }
                    for(const Item &item:w.item)
                    {
                        for(int q=0;q<m;q++)d[(size_t)q]=-w.s[(size_t)q]/w.S;
                        for(const Term &tm:item.a)d[(size_t)epos[(size_t)tm.i]]+=tm.a;
                        const double wv=item.w*item.y;
                        for(int q=0;q<m;q++)
                        {
                            const int jq=loc[(size_t)q];
                            s[(size_t)jq]+=wv*d[(size_t)q];
                            const double wd=item.w*d[(size_t)q];
                            for(int r=0;r<m;r++)M[(size_t)jq*p+loc[(size_t)r]]+=wd*d[(size_t)r];
                        }
                    }
                    for(int q=0;q<m;q++)epos[(size_t)w.idx[(size_t)q]]=-1;
                }
                for(int j=0;j<p;j++)pos[(size_t)P[(size_t)j]]=-1;
                //(the plain sum)
                double S[4]={0,0,0,0};
                for(int r=0;r<4;r++)
                    for(int j=0;j<p;j++)S[r]+=F[(size_t)r*np+P[(size_t)j]]*s[(size_t)j];
                //(the jackknife: the parameters only this block holds, then
                //the rest's C (I - M~ C)^-1 s)
                std::vector<int> R,Lc;
                for(int j=0;j<p;j++)
                {
                    const double nd=((size_t)P[(size_t)j]<ndiag.size())?ndiag[(size_t)P[(size_t)j]]:0.0;
                    if(nd-M[(size_t)j*p+j]<=1e-9*std::fabs(nd))Lc.push_back(j);
                    else R.push_back(j);
                }
                const int nr=(int)R.size(),nl=(int)Lc.size();
                std::vector<double> Mt((size_t)nr*nr);
                for(int i=0;i<nr;i++)
                    for(int j=0;j<nr;j++)Mt[(size_t)i*nr+j]=M[(size_t)R[(size_t)i]*p+R[(size_t)j]];
                bool ok=true;
                if(nl>0)
                {
                    //(M~ = M_RR - M_RL M_LL^-1 M_LR)
                    std::vector<double> Ml((size_t)nl*nl);
                    for(int i=0;i<nl;i++)
                        for(int j=0;j<nl;j++)Ml[(size_t)i*nl+j]=M[(size_t)Lc[(size_t)i]*p+Lc[(size_t)j]];
                    std::string cerr;
                    if(!cholesky(Ml,nl,cerr))ok=false;
                    else
                        for(int j=0;j<nr;j++)
                        {
                            std::vector<double> col((size_t)nl),x;
                            for(int i=0;i<nl;i++)col[(size_t)i]=M[(size_t)Lc[(size_t)i]*p+R[(size_t)j]];
                            chol_solve(Ml,nl,col,x);
                            for(int i=0;i<nr;i++)
                            {
                                double v=0;
                                for(int q=0;q<nl;q++)v+=M[(size_t)R[(size_t)i]*p+Lc[(size_t)q]]*x[(size_t)q];
                                Mt[(size_t)i*nr+j]-=v;
                            }
                        }
                }
                double D[4]={S[0],S[1],S[2],S[3]};
                if(ok&&(nr>0))
                {
                    //(K = I - M~ C_RR, K z = s_R)
                    std::vector<double> K((size_t)nr*nr),z((size_t)nr);
                    for(int i=0;i<nr;i++)
                    {
                        z[(size_t)i]=s[(size_t)R[(size_t)i]];
                        for(int j=0;j<nr;j++)
                        {
                            double v=0;
                            for(int q=0;q<nr;q++)
                                v+=Mt[(size_t)i*nr+q]*C[(size_t)P[(size_t)R[(size_t)q]]*np+P[(size_t)R[(size_t)j]]];
                            K[(size_t)i*nr+j]=((i==j)?1.0:0.0)-v;
                        }
                    }
                    ok=lu_solve(K,nr,z);
                    if(ok)
                        for(int r=0;r<4;r++)
                        {
                            D[r]=0;
                            for(int i=0;i<nr;i++)D[r]+=F[(size_t)r*np+P[(size_t)R[(size_t)i]]]*z[(size_t)i];
                        }
                }
                if(!ok)fallback++;
                for(int r=0;r<4;r++)
                    for(int q=0;q<4;q++)
                    {
                        c1[r][q]+=S[r]*S[q];
                        c3[r][q]+=D[r]*D[q];
                    }
                B++;
            };
            size_t a=0;
            for(size_t k=1;k<=ew.size();k++)
            {
                if((k<ew.size())&&(std::floor(work[(size_t)ew[k]].t/lens[L])==std::floor(work[(size_t)ew[a]].t/lens[L])))continue;
                if(k>a)block(a,k);
                a=k;
            }
            const double f1=(B>1)?(double)B/(double)(B-1):1.0,f3=(B>1)?(double)(B-1)/(double)B:1.0;
            for(int r=0;r<4;r++)
                for(int q=0;q<4;q++)
                {
                    blk_cov1[L][r][q]=f1*c1[r][q];
                    blk_cov[L][r][q]=f3*c3[r][q];
                }
            blk_n[L]=B;
            blk_fallback[L]=fallback;
        }
    }

    bool pass(const PassMode &mode,std::string &err)
    {
        //(the wind-up counts along each arc: this pass starts afresh)
        batch.windup.reset();
        std::vector<double> A((size_t)np*np,0.0),b(np,0.0);
        std::vector<char> used(np,0);
        std::vector<EpochWork> work(epochs.size());
        std::vector<int> pmap(np,-1);
        //(the first pass: each arc's ambiguity starts from its first
        //observation, phase - the model; from zero the ambiguities are
        //~1e7 m and, with short arcs, nearly collinear with the wet delay)
        std::vector<char> amb_set((size_t)namb,0);
        long nused=0;
        if(mode.aux)
        {
            mode.aux->assign(epochs.size(),std::vector<ObsAux>());
            for(size_t i=0;i<epochs.size();i++)(*mode.aux)[i].assign(epochs[i].obs.size(),ObsAux());
        }
        for(size_t ie=0;ie<epochs.size();ie++)
        {
            const PppEpoch &ep=epochs[ie];
            const double trx=(double)ep.week*604800.0+ep.tow;
            EpochWork &w=work[ie];
            w.t=trx;
            double lat,lon,h;
            ecef_to_lla(x[0],x[1],x[2],lat,lon,h);
            //(a position whose latitude isn't a number goes no further: the
            //troposphere's tables were once indexed by (int)NaN from one)
            if(!std::isfinite(lat)||!std::isfinite(lon)||!std::isfinite(h))
            {
                err="ppp: the station's position isn't one (its latitude isn't a number)";
                return false;
            }
            int yy,mo,dd,hh,mi;
            double ss;
            calendar_from_gps_time(ep.week,ep.tow,yy,mo,dd,hh,mi,ss);
            const int doy=day_of_year(yy,mo,dd);
            double zhd,zwd0;
            tropo_zenith_unb3m(lat,h,doy,zhd,zwd0);
            //(the epoch's Sun and Moon, and the station moved by the tides
            //for every range this epoch: the position stays the estimate's)
            PppEpochEnv env;
            env.at(x.data(),ep.week,ep.tow,erp,ocean);
            double Xr[3];
            for(int j=0;j<3;j++)Xr[j]=x[j]+(opts.tides?env.tide[j]:0.0);
            Gpt3Site site;
            const Gpt3Site *sitep=(gpt3&&gpt3->at(lat,lon,h,env.mjd,site))?&site:nullptr;
            const double wetval=wk.value(x,base_wet,trx);
            const double gnv=opts.gradients?gk.value(x,base_gn,trx):0.0;
            const double gev=opts.gradients?gk.value(x,base_ge,trx):0.0;
            std::vector<Item> items;
            for(size_t oi=0;oi<ep.obs.size();oi++)
            {
                const PppObs &o=ep.obs[oi];
                const bool want_code=!reject_code[ie][oi]&&std::isfinite(o.code);
                bool want_phase=!reject_phase[ie][oi];
                if(!want_code&&!want_phase)continue;
                SatEval sm;
                if(!batch.satellite(o,ep.week,ep.tow,trx,Xr,env,sitep,zhd,lat,lon,h,doy,sm))continue;
                //(a phase OSB series that doesn't reach the epoch: its phase
                //is left out rather than jump by the bias)
                if(!sm.phase_ok)want_phase=false;
                if(mode.aux)
                {
                    ObsAux &ax=(*mode.aux)[ie][oi];
                    ax.el=sm.el;
                    ax.bias_ok=sm.bias_ok;
                    ax.phase_missing=sm.phase_missing;
                    ax.mwc=mw_corrected(o,sm,opts);
                }
                if(!want_code&&!want_phase)continue;
                const double saz=sm.az*PIE/180;
                const double wet_slant=sm.mw*(wetval+sm.cot*(gnv*std::cos(saz)+gev*std::sin(saz)));
                const int ai=base_amb+arc_index[o.arc];
                auto add_terms=[&](Item &item)
                {
                    for(int j=0;j<3;j++)item.a.push_back({j,-sm.e[j]});
                    add_knot_terms(item.a,wk,trx,base_wet,sm.mw);
                    if(opts.gradients)
                    {
                        add_knot_terms(item.a,gk,trx,base_gn,sm.mw*sm.cot*std::cos(saz));
                        add_knot_terms(item.a,gk,trx,base_ge,sm.mw*sm.cot*std::sin(saz));
                    }
                    //(the constellation's clock offset from GPS's)
                    if(o.sat.system==System::Galileo)item.a.push_back({i_isb_gal,1.0});
                    else if(o.sat.system==System::BeiDou)item.a.push_back({i_isb_bds,1.0});
                    else if(o.sat.qzss())item.a.push_back({i_isb_qzs,1.0});
                };
                if(want_code)
                {
                    Item item;
                    item.epoch=(int)ie;
                    item.ob=(int)oi;
                    item.el=sm.el;
                    item.phase=false;
                    item.obs=o.code;
                    item.y=o.code-(sm.base+sm.code_bias+wet_slant);
                    item.w=1.0/std::pow(weight_sigma(o,false,sm.el),2);
                    add_terms(item);
                    items.push_back(std::move(item));
                }
                if(want_phase)
                {
                    const int al=arc_index[o.arc];
                    //(the phase OSBs, with ambiguity resolution: 0 otherwise)
                    if(mode.init_amb&&(al>=0)&&!amb_set[(size_t)al])
                    {
                        amb_set[(size_t)al]=1;
                        x[ai]=o.phase-(sm.base+wet_slant+sm.phase_bias);
                    }
                    Item item;
                    item.epoch=(int)ie;
                    item.ob=(int)oi;
                    item.el=sm.el;
                    item.phase=true;
                    item.obs=o.phase;
                    item.y=o.phase-(sm.base+wet_slant+sm.phase_bias)-x[ai];
                    item.w=1.0/std::pow(weight_sigma(o,true,sm.el),2);
                    add_terms(item);
                    item.a.push_back({ai,1.0});
                    items.push_back(std::move(item));
                }
            }
            if(items.empty())continue;
            //(the epoch's parameters: the union of its observations')
            w.idx.clear();
            for(const Item &item:items)
                for(const Term &tm:item.a)w.idx.push_back(tm.i);
            std::sort(w.idx.begin(),w.idx.end());
            w.idx.erase(std::unique(w.idx.begin(),w.idx.end()),w.idx.end());
            const int m=(int)w.idx.size();
            for(int p=0;p<m;p++)
            {
                pmap[w.idx[p]]=p;
                used[w.idx[p]]=1;
            }
            //(the epoch's normal equations with the receiver clock's
            //elimination A_e - s s^T/S. It is accumulated in the centred
            //form w (a-s/S)(a-s/S)^T: the wet delay and the clock are
            //nearly the same column, so subtracting the large outer
            //products directly loses the wet delay to cancellation)
            w.s.assign(m,0);
            w.S=0;
            for(const Item &item:items)
            {
                for(const Term &t1:item.a)w.s[pmap[t1.i]]+=item.w*t1.a;
                w.S+=item.w;
            }
            std::vector<double> dvec(m);
            for(const Item &item:items)
            {
                //(the observation's centred design: a_i - s/S, which is
                //nonzero for every parameter of the epoch, not only the
                //ones this observation has partials for: the clock's
                //elimination couples them all)
                for(int p=0;p<m;p++)dvec[p]=-w.s[p]/w.S;
                for(const Term &tm:item.a)dvec[pmap[tm.i]]+=tm.a;
                for(int p=0;p<m;p++)
                {
                    for(int q=0;q<m;q++)
                        A[(size_t)w.idx[p]*np+w.idx[q]]+=item.w*dvec[p]*dvec[q];
                    b[w.idx[p]]+=item.w*dvec[p]*item.y;
                }
            }
            w.Sy=0;
            for(const Item &item:items)w.Sy+=item.w*item.y;
            for(int p=0;p<m;p++)pmap[w.idx[p]]=-1;
            w.item=std::move(items);
            nused+=(long)w.item.size();
        }
        //(the fixed single differences as pseudo-observations: a's
        //ambiguity less b's held at its value, to constraint_sigma)
        std::vector<std::pair<int,int>> fixp;
        std::vector<double> fixy;
        double fixw=0;
        if(mode.fixes)
        {
            const double sc=opts.ar.constraint_sigma;
            fixw=1.0/(sc*sc);
            for(const SdFix &f:*mode.fixes)
            {
                auto ia=arc_index.find(f.arc_a),ib=arc_index.find(f.arc_b);
                if((ia==arc_index.end())||(ib==arc_index.end()))continue;
                const int pa=base_amb+ia->second,pb=base_amb+ib->second;
                //(both arcs in this pass: a difference with an absent one
                //would hold the other alone)
                if(!used[pa]||!used[pb])continue;
                const double y=f.value-(x[pa]-x[pb]);
                A[(size_t)pa*np+pa]+=fixw;
                A[(size_t)pb*np+pb]+=fixw;
                A[(size_t)pa*np+pb]-=fixw;
                A[(size_t)pb*np+pa]-=fixw;
                b[pa]+=fixw*y;
                b[pb]-=fixw*y;
                fixp.push_back({pa,pb});
                fixy.push_back(y);
            }
        }
        //(the normal matrix's diagonal, for the block covariance: which
        //parameters a block alone holds)
        if(mode.blocks)
        {
            ndiag.assign((size_t)np,0.0);
            for(int i=0;i<np;i++)ndiag[(size_t)i]=A[(size_t)i*np+i];
        }
        //(the observed parameters)
        std::vector<int> act;
        for(int i=0;i<np;i++)if(used[i])act.push_back(i);
        n_active_amb=0;
        //(the ambiguities alone: the inter-system biases sit after them)
        for(int i=base_amb;i<base_isb;i++)if(used[i])n_active_amb++;
        const int na=(int)act.size();
        if(na<3)
        {
            err="ppp: too few observed parameters";
            return false;
        }
        std::vector<double> Ar((size_t)na*na),br(na);
        for(int p=0;p<na;p++)
        {
            for(int q=0;q<na;q++)Ar[(size_t)p*na+q]=A[(size_t)act[p]*np+act[q]];
            br[p]=b[act[p]];
        }
        int fail_at=-1;
        if(!cholesky(Ar,na,err,&fail_at))
        {
            //(an arc's ambiguity the day can't tell: that arc's phases are
            //left out and the pass solved again, rather than the day lost to
            //one arc. Anything else (the position, the troposphere, a
            //system's bias) still fails it)
            const int p=((fail_at>=0)&&(fail_at<na))?act[(size_t)fail_at]:-1;
            if((p>=base_amb)&&(p<base_isb)&&(dropped_arcs<50))
            {
                int arc=-1;
                for(const auto &kv:arc_index)
                    if(base_amb+kv.second==p)arc=kv.first;
                if(arc>=0)
                {
                    for(size_t ie=0;ie<epochs.size();ie++)
                        for(size_t oi=0;oi<epochs[ie].obs.size();oi++)
                            if(epochs[ie].obs[oi].arc==arc)reject_phase[ie][oi]=1;
                    dropped_arcs++;
                    err.clear();
                    return pass(mode,err);
                }
            }
            err="ppp: the normal equations "+err;
            return false;
        }
        std::vector<double> dr;
        chol_solve(Ar,na,br,dr);
        std::vector<double> delta(np,0);
        for(int k=0;k<na;k++)delta[act[k]]=dr[k];
        for(int i=0;i<np;i++)x[i]+=delta[i];
        //(a solution that isn't a number stops here, said, rather than
        //becoming the next pass's latitude)
        if(!std::isfinite(x[0])||!std::isfinite(x[1])||!std::isfinite(x[2]))
        {
            err="ppp: the adjustment gave no position (a number that isn't one)";
            return false;
        }
        if(mode.need_cov)
        {
            std::vector<double> Cr;
            chol_inverse(Ar,na,Cr);
            std::fill(C.begin(),C.end(),0.0);
            for(int p=0;p<na;p++)
                for(int q=0;q<na;q++)C[(size_t)act[p]*np+act[q]]=Cr[(size_t)p*na+q];
        }
        //(the epochs' clocks and the residuals)
        double wss=0;
        long nclock=0,nc=0,nph=0;
        long nc_sys[3]={0,0,0},nph_sys[3]={0,0,0};
        std::set<int> sats_sys[3];
        double ssc=0,ssph=0;
        for(EpochWork &w:work)
        {
            if(w.item.empty())continue;
            nclock++;
            double tclk=w.Sy;
            for(int p=0;p<(int)w.idx.size();p++)tclk-=w.s[p]*delta[w.idx[p]];
            tclk/=w.S;
            for(Item &item:w.item)
            {
                double ad=0;
                for(const Term &tm:item.a)ad+=tm.a*delta[tm.i];
                const double v=ad+tclk-item.y;
                wss+=item.w*v*v;
                if(item.phase){nph++;ssph+=v*v;}
                else{nc++;ssc+=v*v;}
                //(the per-system counts this pass's items, the same ones
                //n_code and n_phase count; the satellite's in once)
                const SatId &sat=epochs[(size_t)item.epoch].obs[(size_t)item.ob].sat;
                const int sk=weight_system(sat);
                if(item.phase)nph_sys[sk]++;
                else nc_sys[sk]++;
                sats_sys[sk].insert(sat.prn);
                if(mode.aux&&item.phase)(*mode.aux)[(size_t)item.epoch][(size_t)item.ob].vphase=v;
                item.y=v;
            }
        }
        for(size_t k=0;k<fixp.size();k++)
        {
            const double v=(delta[fixp[k].first]-delta[fixp[k].second])-fixy[k];
            wss+=fixw*v*v;
        }
        //(the block covariance, from these residuals and this C)
        if(mode.blocks&&mode.need_cov)block_scores(work);
        for(int k=0;k<3;k++)
        {
            final_obs_sys[k]=nc_sys[k]+nph_sys[k];
            final_sats_sys[k]=(long)sats_sys[k].size();
        }
        const double u=(double)na+(double)nclock;
        const double dof=(double)nused+(double)fixp.size()-u;
        sigma0=(dof>1)?std::sqrt(wss/dof):1.0;
        final_nc=nc;
        final_nph=nph;
        final_ssc=ssc;
        final_ssph=ssph;
        //(this pass's residuals become the next pass's weights: the rms in
        //each formation cell, clamped so none can run away or collapse)
        if(mode.update_cells)
        {
            for(WeightCell &c:cells){c.sum2=0;c.n=0;}
            for(const EpochWork &w:work)
                for(const Item &item:w.item)
                {
                    const PppObs &o=epochs[item.epoch].obs[item.ob];
                    //(by elevation bin, the residual itself; else one cell per
                    //constellation and type, the residual over its a priori
                    //sigma)
                    const int bin=opts.empirical_by_elevation?weight_bin(item.el):0;
                    WeightCell &c=cells[(size_t)((weight_system(o.sat)*2+(item.phase?1:0))*6+bin)];
                    const double r=opts.empirical_by_elevation?item.y:item.y/apriori_sigma(item.phase,item.el);
                    c.sum2+=r*r;
                    c.n++;
                }
            for(int k=0;k<3*2*6;k++)
            {
                WeightCell &c=cells[(size_t)k];
                if(c.n<30){c.sigma=0;continue;}
                const bool ph=(((k/6)%2)==1);
                double sg=std::sqrt(c.sum2/(double)c.n);
                if(opts.empirical_by_elevation)sg=std::max(ph?0.002:0.2,std::min(ph?0.10:10.0,sg));
                else sg=std::max(0.1,std::min(10.0,sg));
                c.sigma=sg;
            }
        }
        //(the first pass's normalized residuals mark the outliers)
        if(mode.outliers)
        {
            for(EpochWork &w:work)
            {
                if(w.item.empty())continue;
                const int m=(int)w.idx.size();
                std::vector<int> local(np,-1);
                for(int p=0;p<m;p++)local[w.idx[p]]=p;
                std::vector<double> Cee((size_t)m*m);
                for(int p=0;p<m;p++)
                    for(int q=0;q<m;q++)Cee[(size_t)p*m+q]=C[(size_t)w.idx[p]*np+w.idx[q]];
                for(const Item &item:w.item)
                {
                    std::vector<double> dvec(m);
                    for(int p=0;p<m;p++)dvec[p]=-w.s[p]/w.S;
                    for(const Term &tm:item.a)dvec[local[tm.i]]+=tm.a;
                    double q=0;
                    for(int p=0;p<m;p++)
                        for(int r=0;r<m;r++)q+=dvec[p]*Cee[(size_t)p*m+r]*dvec[r];
                    q+=1.0/w.S;
                    //(the a priori normalized residual: the residual's
                    //variance is sigma^2 - (the fitted value's), so its
                    //redundancy is 1/w - q. The threshold is in the
                    //observation's sigmas)
                    const double red=1.0/item.w-q;
                    const double nres=(red>0)?std::fabs(item.y)/std::sqrt(red):0.0;
                    if(nres>opts.outlier_sigma)
                    {
                        if(item.phase)reject_phase[(size_t)item.epoch][(size_t)item.ob]=1;
                        else reject_code[(size_t)item.epoch][(size_t)item.ob]=1;
                        n_rejected++;
                    }
                }
            }
        }
        return true;
    }

    //(the result from the state)
    void fill(PppResult &result) const
    {
        result= PppResult();
        if(has_gal)result.isb_galileo=x[i_isb_gal];
        if(has_bds)result.isb_beidou=x[i_isb_bds];
        if(has_qzs)result.isb_qzss=x[i_isb_qzs];
        //(the satellites the models left out)
        for(const SatId &s:batch.no_antex)result.left_out_no_antex.push_back(s.str());
        for(const SatId &s:batch.no_band)result.left_out_no_band.push_back(s.str());
        for(const SatId &s:batch.bad_orbit)result.left_out_bad_orbit.push_back(s.str());
        result.dropped_arcs=dropped_arcs;
        result.xyz[0]=x[0];
        result.xyz[1]=x[1];
        result.xyz[2]=x[2];
        for(int i=0;i<3;i++)
            for(int j=0;j<3;j++)
            {
                result.cov_xyz[i][j]=C[(size_t)i*np+j]*sigma0*sigma0;
                result.cov_formal_xyz[i][j]=result.cov_xyz[i][j];
                result.cov_blocks_xyz[i][j]=blk_cov[0][i][j];
                result.cov_blocks_cr1_xyz[i][j]=blk_cov1[0][i][j];
                for(int L=0;L<3;L++)
                {
                    result.cov_blocks_lens[L][i][j]=blk_cov[L+1][i][j];
                    result.cov_blocks_cr1_lens[L][i][j]=blk_cov1[L+1][i][j];
                }
            }
        result.n_blocks=blk_n[0];
        result.n_blocks_plain=blk_fallback[0];
        for(int L=0;L<3;L++)result.n_blocks_lens[L]=blk_n[L+1];
        result.wet_sigma_formal=std::sqrt(std::max(0.0,wet_var_formal))*sigma0;
        result.wet_sigma_blocks=std::sqrt(std::max(0.0,blk_cov[0][3][3]));
        result.sigma0=sigma0;
        result.rms_code=final_nc?std::sqrt(final_ssc/(double)final_nc):0.0;
        result.rms_phase=final_nph?std::sqrt(final_ssph/(double)final_nph):0.0;
        result.n_code=final_nc;
        result.n_phase=final_nph;
        for(int k=0;k<3;k++)
        {
            result.n_obs_sys[k]=final_obs_sys[k];
            result.n_sats_sys[k]=final_sats_sys[k];
        }
        result.n_epochs=(long)epochs.size();
        result.n_arcs=namb;
        result.n_arcs_used=n_active_amb;
        result.n_rejected=n_rejected;
        result.iterations=done;
        if(opts.empirical_weights)
        {
            result.weight_cells.resize(cells.size());
            for(size_t k=0;k<cells.size();k++)result.weight_cells[k]=cells[k].sigma;
        }
        double wsum=0,gsum_n=0,gsum_e=0;
        long ne=0;
        for(const PppEpoch &e:epochs)
        {
            const double t=(double)e.week*604800.0+e.tow;
            wsum+=wk.value(x,base_wet,t);
            if(opts.gradients)
            {
                gsum_n+=gk.value(x,base_gn,t);
                gsum_e+=gk.value(x,base_ge,t);
            }
            ne++;
        }
        result.wet=ne?wsum/(double)ne:0.0;
        result.grad_n=ne?gsum_n/(double)ne:0.0;
        result.grad_e=ne?gsum_e/(double)ne:0.0;
        result.wet_t.resize(nw);
        result.wet_z.resize(nw);
        for(int k=0;k<nw;k++)
        {
            result.wet_t[k]=wk.t0+(double)k*wk.dt;
            result.wet_z[k]=x[base_wet+k];
        }
    }
};

//(the float: opts.iterations passes, the first starting the ambiguities and
//marking the outliers, each but the last updating the empirical weights;
//aux, when given, is filled by the last)
bool float_passes(Adjustment &adj,std::vector<std::vector<ObsAux>> *aux,std::string &err)
{
    const int iterations=(adj.opts.iterations>0)?adj.opts.iterations:1;
    for(int it=0;it<iterations;it++)
    {
        adj.done=it+1;
        PassMode m;
        m.init_amb=(it==0);
        m.need_cov=(it==0)||(it==iterations-1);
        m.update_cells=adj.opts.empirical_weights&&(it<iterations-1);
        m.outliers=(it==0);
        m.blocks=(it==iterations-1);
        if(it==iterations-1)m.aux=aux;
        if(!adj.pass(m,err))return false;
    }
    return true;
}

//(the rotation into east, north and up at an ECEF position)
void enu_rotation(const double xyz[3],double R[3][3])
{
    double lat,lon,h;
    ecef_to_lla(xyz[0],xyz[1],xyz[2],lat,lon,h);
    const double sl=std::sin(lat*PIE/180),cl=std::cos(lat*PIE/180);
    const double so=std::sin(lon*PIE/180),co=std::cos(lon*PIE/180);
    R[0][0]=-so;    R[0][1]=co;     R[0][2]=0;
    R[1][0]=-sl*co; R[1][1]=-sl*so; R[1][2]=cl;
    R[2][0]=cl*co;  R[2][1]=cl*so;  R[2][2]=sl;
}

//(one arc, for ambiguity resolution)
struct ArcAr
{
    int id=-1;
    SatId sat;
    int sys=0;                       //(weight_system's: GPS, Galileo, BeiDou)
    std::string block;               //(its ANTEX block: IIF, III, FOC...)
    double first=1e300,last=-1e300;  //(the arc's span, GPS s)
    double t0=1e300,t1=-1e300;       //(its Melbourne-Wubbena epochs' span, above the mask)
    std::vector<double> mw;          //(wide-lane cycles, time order)
    double el_sum=0;
    int el_n=0;
    bool half=false,bias_missing=false,restart=false;
    int pmiss=0;                     //(the bands with no phase OSB record, ObsAux's)
    bool seen=false;                 //(in the float's passes at all)
    bool eligible=false;
    PppArMw stats;
    long nwl=0;
    double dev=NAN;
    bool wl_fixed=false;
    std::vector<std::pair<int,double>> res;  //(epoch index, post-fit phase residual (m), time order)
    double el_mean() const {return el_n?el_sum/(double)el_n:0.0;}
};

//(one single difference between two arcs of a group, a less b)
struct SdAr
{
    int a=-1,b=-1;
    int sys=0;
    double overlap=0,el=0;
    long dwl=0;               //(the SD wide lane)
    double lnl=0,bl2=0;       //(m: lambda_NL and beta*lambda2)
};

//(the residual series of each arc above an elevation: epoch index ->
//post-fit phase residual. The fixing mask's: the low elevations' own
//offsets at an arc's ends aren't slips, nor the fixing's business)
std::map<int,std::map<int,double>> residual_map(const std::vector<PppEpoch> &E,
                                                const std::vector<std::vector<ObsAux>> &aux,
                                                double el_min)
{
    std::map<int,std::map<int,double>> r;
    for(size_t ie=0;ie<E.size();ie++)
        for(size_t oi=0;oi<E[ie].obs.size();oi++)
            if(std::isfinite(aux[ie][oi].vphase)&&(aux[ie][oi].el>=el_min))
                r[E[ie].obs[oi].arc][(int)ie]=aux[ie][oi].vphase;
    return r;
}

//(the residuals' own k: each arc's post-fit phase residuals in time order,
//their integrated autocorrelation time to max_lag epochs (ppp_ar_tau: the
//sum stops at the first lag under 0.05), the median over the arcs with 60
//or more, at least 1)
double residual_k(const std::vector<PppEpoch> &E,const std::vector<std::vector<ObsAux>> &aux,int max_lag,
                  bool about_zero=false)
{
    std::map<int,std::vector<double>> by_arc;
    for(size_t ie=0;ie<E.size()&&ie<aux.size();ie++)
        for(size_t oi=0;oi<E[ie].obs.size()&&oi<aux[ie].size();oi++)
            if(std::isfinite(aux[ie][oi].vphase))by_arc[E[ie].obs[oi].arc].push_back(aux[ie][oi].vphase);
    std::vector<double> taus;
    for(const auto &kv:by_arc)
        if(kv.second.size()>=60)
            taus.push_back(about_zero?ppp_ar_tau0(kv.second,max_lag):ppp_ar_tau(kv.second,max_lag));
    if(taus.empty())return 1;
    std::nth_element(taus.begin(),taus.begin()+(long)(taus.size()/2),taus.end());
    return std::max(1.0,taus[taus.size()/2]);
}

//(the k's to the three comparison lags, about each arc's mean and about
//zero (k0), and the one realistic_sigma uses)
static const int k_lags[3]={30,120,480};
void residual_ks(const std::vector<PppEpoch> &E,const std::vector<std::vector<ObsAux>> &aux,double out[3],
                 double out0[3]=nullptr)
{
    for(int i=0;i<3;i++)out[i]=residual_k(E,aux,k_lags[i]);
    if(out0)for(int i=0;i<3;i++)out0[i]=residual_k(E,aux,k_lags[i],true);
}

//(the covariance times k)
void scale_cov(double cov[3][3],double k)
{
    for(int i=0;i<3;i++)
        for(int j=0;j<3;j++)cov[i][j]*=k;
}

//(the larger, in each of east, north and up at XYZ, of the block
//covariance B and the formal one F times K: the ENU variances' larger,
//their correlations left out (nothing past the ENU sigmas reads them),
//back in x, y and z)
void larger_cov(const double F[3][3],const double B[3][3],double k,const double xyz[3],double out[3][3])
{
    double R[3][3];
    enu_rotation(xyz,R);
    double v[3];
    for(int i=0;i<3;i++)
    {
        double f=0,b=0;
        for(int p=0;p<3;p++)
            for(int q=0;q<3;q++)
            {
                f+=R[i][p]*F[p][q]*R[i][q];
                b+=R[i][p]*B[p][q]*R[i][q];
            }
        v[i]=std::max(std::fabs(f)*k,std::fabs(b));
    }
    for(int p=0;p<3;p++)
        for(int q=0;q<3;q++)
        {
            double s=0;
            for(int i=0;i<3;i++)s+=R[i][p]*v[i]*R[i][q];
            out[p][q]=s;
        }
}

//(cov_xyz as the options ask, from what fill() left (the formal one, and
//the block one beside it): the block covariance with sigma_block and
//ppp_min_sigma_blocks blocks or more; with sigma_block and fewer, the
//larger, in each of east, north and up, of it and the formal one times the
//residual k; else the formal one times k with realistic_sigma, or the
//formal one)
void choose_cov(PppResult &r,const PppOpts &opts,double k)
{
    if((opts.sigma_block>0)&&(r.n_blocks>=ppp_min_sigma_blocks))
    {
        for(int i=0;i<3;i++)
            for(int j=0;j<3;j++)r.cov_xyz[i][j]=r.cov_blocks_xyz[i][j];
        r.sigma_kind=2;
    }
    else if(opts.sigma_block>0)
    {
        double c[3][3];
        larger_cov(r.cov_xyz,r.cov_blocks_xyz,k,r.xyz,c);
        for(int i=0;i<3;i++)
            for(int j=0;j<3;j++)r.cov_xyz[i][j]=c[i][j];
        r.cov_scale=k;
        r.sigma_kind=3;
    }
    else if(opts.realistic_sigma)
    {
        scale_cov(r.cov_xyz,k);
        r.cov_scale=k;
        r.sigma_kind=1;
    }
}

//(the epochs' spacing's median, s)
double epoch_interval(const std::vector<PppEpoch> &epochs)
{
    double interval=30;
    std::vector<double> d;
    for(size_t i=1;i<epochs.size();i++)
        d.push_back(((double)epochs[i].week*604800.0+epochs[i].tow)-
                    ((double)epochs[i-1].week*604800.0+epochs[i-1].tow));
    if(!d.empty())
    {
        std::nth_element(d.begin(),d.begin()+(long)(d.size()/2),d.end());
        interval=std::max(1.0,d[d.size()/2]);
    }
    return interval;
}

//(the noise of ppp_ar_step's statistic on an arc: the difference of the
//means of window epochs after and before each epoch, its robust spread
//(1.4826 times the median absolute deviation) over the epochs at least two
//windows from the step found at at; 0 when too few are left)
double ppp_step_noise(const std::vector<double> &r,int window,int at)
{
    const int n=(int)r.size();
    if((window<1)||(n<2*window))return 0;
    std::vector<double> S((size_t)n+1,0.0);
    for(int i=0;i<n;i++)S[(size_t)i+1]=S[(size_t)i]+r[(size_t)i];
    std::vector<double> d;
    for(int j=window;j<=n-window;j++)
    {
        if(std::abs(j-at)<2*window)continue;
        d.push_back((S[(size_t)(j+window)]-S[(size_t)j])/(double)window-(S[(size_t)j]-S[(size_t)(j-window)])/(double)window);
    }
    if(d.size()<(size_t)window)return 0;
    std::vector<double> c(d);
    std::nth_element(c.begin(),c.begin()+(long)(c.size()/2),c.end());
    const double med=c[c.size()/2];
    for(double &x:c)x=std::fabs(x-med);
    std::nth_element(c.begin(),c.begin()+(long)(c.size()/2),c.end());
    return 1.4826*c[c.size()/2];
}

//(the float with the slip check: an arc whose post-fit residuals step by
//more than max_step has a slip the detector missed (an equal slip on both
//bands is one narrow-lane cycle, 10.7 cm, and moves the geometry-free phase
//by only 5.4 cm): it is split there and the float run again, at most
//ar.max_splits times. adj holds the last float, on *ep (epochs, or
//split_epochs once anything is split), aux its residuals; unsplit, when
//given, gets the first float's result)
bool float_with_splits(const std::vector<PppEpoch> &epochs,const Sp3Reader &sp3,
                       const RinexClockReader &clk,const AntexReader &antex,
                       const ErpReader *erp,const Gpt3Model *gpt3,const SignalBiases *osb,
                       const BlqEntry *ocean,const PppOpts &opts,const double approx[3],
                       int min_side,std::vector<PppEpoch> &split_epochs,const std::vector<PppEpoch> *&ep,
                       std::unique_ptr<Adjustment> &adj,std::vector<std::vector<ObsAux>> &aux,
                       int &n_split,PppResult *unsplit,double step_z,std::string &err)
{
    const PppArOpts &ao=opts.ar;
    ep=&epochs;
    n_split=0;
    for(int round=0;;round++)
    {
        adj.reset(new Adjustment(*ep,sp3,clk,antex,erp,gpt3,osb,ocean,opts));
        if(!adj->setup(approx,err))return false;
        if(!float_passes(*adj,&aux,err))return false;
        if((round==0)&&unsplit)adj->fill(*unsplit);
        if(round>=ao.max_splits)break;
        const std::map<int,std::map<int,double>> res=residual_map(*ep,aux,ao.fix_mask);
        std::vector<std::pair<int,int>> cut;
        for(const auto &kv:res)
        {
            std::vector<double> v;
            std::vector<int> idx;
            for(const auto &p:kv.second){idx.push_back(p.first);v.push_back(p.second);}
            int at=-1;
            const double s=ppp_ar_step(v,min_side,&at);
            //(the float's own slip check also wants the step to stand out of
            //the arc's own noise: step_z times the robust spread of the same
            //statistic along the arc away from the step. AR's float splits at
            //the size alone, step_z 0)
            const double noise=(step_z>0)&&(at>0)?ppp_step_noise(v,min_side,at):0.0;
            if((at>0)&&(std::fabs(s)>ao.max_step)&&!((step_z>0)&&(std::fabs(s)<=step_z*noise)))
            {
                cut.push_back({kv.first,idx[(size_t)at]});
                if(std::getenv("GNSS_PPP_AR_DEBUG"))
                {
                    const PppEpoch &e=(*ep)[(size_t)idx[(size_t)at]];
                    std::string sat;
                    double el=NAN;
                    for(size_t oi=0;oi<e.obs.size();oi++)
                        if(e.obs[oi].arc==kv.first)
                        {
                            sat=e.obs[oi].sat.str();
                            el=aux[(size_t)idx[(size_t)at]][oi].el;
                        }
                    std::fprintf(stderr,"ar split: arc %d %s at %.0f (%d of %zu residuals) step %+.3f m el %.1f\n",
                                 kv.first,sat.c_str(),e.tow,at,v.size(),s,el);
                }
            }
        }
        if(cut.empty())break;
        if(split_epochs.empty())split_epochs=epochs;
        int next_id=0;
        for(const PppEpoch &e:split_epochs)
            for(const PppObs &o:e.obs)next_id=std::max(next_id,o.arc+1);
        for(const auto &c:cut)
        {
            const int nid=next_id++;
            for(size_t ie=(size_t)c.second;ie<split_epochs.size();ie++)
                for(PppObs &o:split_epochs[ie].obs)if(o.arc==c.first)o.arc=nid;
        }
        n_split+=(int)cut.size();
        ep=&split_epochs;
    }
    return true;
}

//(a band's name by its system and frequency: GPS's L1, L2, L5, Galileo's
//E1, E5a, E5b, E6, BeiDou's B1I, B1C, B2a, B2b, B3I)
std::string ar_band_name(System s,double f)
{
    auto near=[&](double mhz){return std::fabs(f-mhz*1e6)<0.5e6;};
    if(s==System::Galileo)
    {
        if(near(1575.42))return "E1";
        if(near(1176.45))return "E5a";
        if(near(1207.14))return "E5b";
        if(near(1278.75))return "E6";
    }
    else if(s==System::BeiDou)
    {
        if(near(1561.098))return "B1I";
        if(near(1575.42))return "B1C";
        if(near(1176.45))return "B2a";
        if(near(1207.14))return "B2b";
        if(near(1268.52))return "B3I";
    }
    else
    {
        if(near(1575.42))return "L1";
        if(near(1227.60))return "L2";
        if(near(1176.45))return "L5";
    }
    char b[32];
    std::snprintf(b,sizeof b,"%.2f MHz",f/1e6);
    return b;
}

//(why the float stands, in plain words, from the engine's reason and the
//systems' counts: the products' missing phase biases first, then what the
//fixing itself ran into)
std::string ar_plain_why(const PppArResult &R,const std::string &detail)
{
    static const char *names[3]={"GPS","Galileo","BeiDou-3"};
    auto starts=[&](const char *p){return detail.compare(0,std::strlen(p),p)==0;};
    std::vector<std::string> miss;
    for(int s=0;s<3;s++)
    {
        const PppArSystem &S=R.sys[s];
        if((S.arcs<=0)||!S.missing_phase||(S.eligible>0))continue;
        std::string bands;
        if(S.missing_phase&1)bands=S.band1;
        if(S.missing_phase&2)bands+=(bands.empty()?"":"/")+S.band2;
        miss.push_back(std::string(names[s])+" "+bands);
    }
    std::string p;
    for(size_t i=0;i<miss.size();i++)
        p+=(i==0)?"the products have no phase biases for "+miss[i]:((i+1==miss.size())?" or ":", ")+miss[i];
    std::string q;
    if(starts("no Bias-SINEX"))q="the products came without a bias file, so without phase biases";
    else if(starts("the products have no phase biases"))q="the products have no phase biases";
    else if(starts("no arc is eligible"))
        q=p.empty()?"no satellite was seen long enough above 15 degrees without a break":"";
    else if(starts("no single difference"))
    {
        std::string parts;
        for(int s=0;s<3;s++)
        {
            const PppArSystem &S=R.sys[s];
            if(S.eligible<=0)continue;
            char b[96];
            std::snprintf(b,sizeof b,"%s %d of %d",names[s],S.wl_fixed,S.eligible);
            parts+=(parts.empty()?"":", ")+std::string(b);
        }
        q="too few wide lanes were sure enough to fix"+(parts.empty()?std::string():" ("+parts+")");
    }
    else if(starts("no narrow lane is precise enough"))q="no satellite pair's narrow lane was precise enough to fix";
    else if(starts("the narrow lanes failed")||starts("no narrow lane passed"))
        q="the narrow lanes didn't pass the tests that guard against a wrong fix";
    else if(starts("the fixed solution failed its checks"))
    {
        std::string w;
        if(detail.find("fixed-float")!=std::string::npos)w+=(w.empty()?"":", ")+std::string("it moved too far from the float");
        if(detail.find("sigma0 grew")!=std::string::npos)w+=(w.empty()?"":", ")+std::string("its residuals grew");
        if(detail.find("SD's residuals")!=std::string::npos)w+=(w.empty()?"":", ")+std::string("a fixed pair's residuals were off");
        if(detail.find("arc's residuals step")!=std::string::npos)w+=(w.empty()?"":", ")+std::string("a fixed arc's residuals jumped");
        q="the fixed solution didn't pass its checks"+(w.empty()?std::string():" ("+w+")");
    }
    else q=detail;
    if(p.empty())return q;
    if(q.empty())return p;
    return p+"; "+q;
}

//(ppp_batch with ambiguity resolution: the float (its arcs split where
//their post-fit residuals step), then the wide lanes, the narrow lanes and
//the fixed solution with its checks. The result is the float with
//result.ar saying why, or the fixed solution)
bool batch_ar(const std::vector<PppEpoch> &epochs,const Sp3Reader &sp3,
              const RinexClockReader &clk,const AntexReader &antex,
              const ErpReader *erp,const Gpt3Model *gpt3,const SignalBiases *osb,
              const BlqEntry *ocean,const PppOpts &opts,const double approx[3],
              PppResult &result,std::string &err)
{
    const PppArOpts &ao=opts.ar;
    //(the shortest side of a residual step: five minutes of epochs, at
    //least four)
    const int min_side=std::max(4,(int)std::lround(300.0/epoch_interval(epochs)));

    //---- 1. the float, its arcs split at post-fit residual steps
    std::vector<PppEpoch> split_epochs;
    const std::vector<PppEpoch> *ep=&epochs;
    std::unique_ptr<Adjustment> adj;
    std::vector<std::vector<ObsAux>> aux;
    int n_split=0;
    if(!float_with_splits(epochs,sp3,clk,antex,erp,gpt3,osb,ocean,opts,approx,min_side,split_epochs,ep,
                          adj,aux,n_split,nullptr,0.0,err))return false;
    const Adjustment &fl=*adj;
    const std::vector<PppEpoch> &E=*ep;
    fl.fill(result);
    PppArResult R;
    R.split=n_split;
    R.sigma0_float=fl.sigma0;
    R.float_wet=result.wet;
    for(int i=0;i<3;i++)
    {
        R.float_xyz[i]=fl.x[i];
        for(int j=0;j<3;j++)
        {
            R.float_cov_xyz[i][j]=result.cov_xyz[i][j];
            R.float_cov_blocks_xyz[i][j]=result.cov_blocks_xyz[i][j];
            for(int L=0;L<3;L++)
            {
                R.float_cov_blocks_lens[L][i][j]=result.cov_blocks_lens[L][i][j];
                R.float_cov_blocks_cr1_lens[L][i][j]=result.cov_blocks_cr1_lens[L][i][j];
            }
        }
    }
    //(the float's own residual k, and the realistic covariance when the
    //float is the result)
    residual_ks(E,aux,R.k_float_lags,R.k_float0_lags);
    {
        const double kf=residual_k(E,aux,opts.sigma_max_lag,opts.sigma_about_zero);
        R.k_float_sigma=kf;
        result.residual_k=kf;
        for(int i=0;i<3;i++)result.residual_k_lags[i]=R.k_float_lags[i];
        choose_cov(result,opts,kf);
    }
    auto totals=[&]()
    {
        R.arcs=R.eligible=R.wl_fixed=R.sd=R.candidates=R.nl_fixed=0;
        for(int s=0;s<3;s++)
        {
            R.arcs+=R.sys[s].arcs;
            R.eligible+=R.sys[s].eligible;
            R.wl_fixed+=R.sys[s].wl_fixed;
            R.sd+=R.sys[s].sd;
            R.candidates+=R.sys[s].candidates;
            R.nl_fixed+=R.sys[s].nl_fixed;
        }
    };
    auto finish=[&](const std::string &why)
    {
        totals();
        R.detail=why;
        R.why=why.empty()?std::string():ar_plain_why(R,why);
        result.ar=R;
        return true;
    };
    if(!osb)return finish("no Bias-SINEX file, so no phase biases");
    const bool phase_sys[3]={osb->has_phase(System::GPS),osb->has_phase(System::Galileo),
                             osb->has_phase(System::BeiDou)};
    if(!phase_sys[0]&&!phase_sys[1]&&!phase_sys[2])return finish("the products have no phase biases");
    R.attempted=true;

    //---- 2. the arcs: their wide-lane epochs above the mask with every bias
    //there, and what keeps an arc out (a half cycle, a missing bias, a
    //restart inside it, QZSS, too short a time)
    std::map<int,ArcAr> arcs;
    for(size_t ie=0;ie<E.size();ie++)
    {
        const double t=(double)E[ie].week*604800.0+E[ie].tow;
        for(size_t oi=0;oi<E[ie].obs.size();oi++)
        {
            const PppObs &o=E[ie].obs[oi];
            ArcAr &a=arcs[o.arc];
            if(a.id<0)
            {
                a.id=o.arc;
                a.sat=o.sat;
                a.sys=weight_system(o.sat);
            }
            a.first=std::min(a.first,t);
            a.last=std::max(a.last,t);
            if(o.half_cycle)a.half=true;
            const ObsAux &x=aux[ie][oi];
            if(std::isfinite(x.vphase))a.res.push_back({(int)ie,x.vphase});
            //(a band the products have no phase OSB for, at any elevation)
            a.pmiss|=x.phase_missing;
            if(std::isfinite(x.el))a.seen=true;
            if(!std::isfinite(x.el)||(x.el<ao.fix_mask))continue;
            if(!x.bias_ok)
            {
                a.bias_missing=true;
                continue;
            }
            if(o.settling||!std::isfinite(x.mwc))continue;
            a.mw.push_back(x.mwc);
            a.t0=std::min(a.t0,t);
            a.t1=std::max(a.t1,t);
            a.el_sum+=x.el;
            a.el_n++;
        }
    }
    for(size_t ie=0;ie<E.size();ie++)
    {
        if(!E[ie].restart)continue;
        const double tr=(double)E[ie].week*604800.0+E[ie].tow;
        for(auto &kv:arcs)
            if((kv.second.first<tr)&&(tr<=kv.second.last))kv.second.restart=true;
    }
    static const char *const sys_letter[3]={"G","E","C"};
    std::map<std::string,std::vector<int>> groups;
    for(auto &kv:arcs)
    {
        ArcAr &a=kv.second;
        R.sys[a.sys].arcs++;
        const bool sys_on=(a.sys==0)?ao.gps:((a.sys==1)?ao.galileo:ao.beidou);
        auto ix=fl.arc_index.find(a.id);
        const int p=(ix==fl.arc_index.end())?-1:fl.base_amb+ix->second;
        const bool in_fit=(p>=0)&&(fl.C[(size_t)p*fl.np+p]>0);
        a.eligible=sys_on&&!a.sat.qzss()&&phase_sys[a.sys]&&!a.half&&!a.bias_missing&&!a.restart&&
                   in_fit&&(a.mw.size()>=10)&&(a.t1-a.t0>=ao.min_overlap);
        if(!a.eligible)
        {
            if(std::getenv("GNSS_PPP_AR_DEBUG"))
                std::fprintf(stderr,"ar arc %s %d out:%s%s%s%s%s%s%s%s\n",a.sat.str().c_str(),a.id,
                             sys_on?"":" system off",a.sat.qzss()?" QZSS":"",
                             phase_sys[a.sys]?"":" no phase OSB for the system",a.half?" half cycle":"",
                             a.bias_missing?" a bias missing above the mask":"",a.restart?" restart":"",
                             in_fit?"":" not in the fit",
                             ((a.mw.size()>=10)&&(a.t1-a.t0>=ao.min_overlap))?"":" too short above the mask");
            continue;
        }
        R.sys[a.sys].eligible++;
        a.stats=ppp_ar_mw(a.mw,ao.mw_outlier);
        int wk=0;
        double tw=0;
        split_time(a.first,wk,tw);
        if(const AntexEntry *ae=antex.satellite(a.sat,wk,tw))a.block=ppp_ar_block(ae->type);
        std::string g=sys_letter[a.sys];
        if(ao.group_by_block&&!a.block.empty())g+=" "+a.block;
        groups[g].push_back(a.id);
    }
    //(each system's bands, and those the products have no phase OSBs for
    //on at least half its arcs: the plain words of a float)
    {
        int miss[3][2]={{0,0},{0,0},{0,0}},seen[3]={0,0,0};
        for(const auto &kv:arcs)
        {
            const ArcAr &a=kv.second;
            if(!a.seen)continue;
            seen[a.sys]++;
            if(a.pmiss&1)miss[a.sys][0]++;
            if(a.pmiss&2)miss[a.sys][1]++;
            PppArSystem &S=R.sys[a.sys];
            if(S.band1.empty())
            {
                double f1=0,f2=0;
                if(if_frequencies(a.sat,opts,f1,f2))
                {
                    S.band1=ar_band_name(a.sat.system,f1);
                    S.band2=ar_band_name(a.sat.system,f2);
                }
            }
        }
        //(of the arcs in the float's passes: a satellite without the second
        //band (GPS IIR without L5) has none there)
        for(int s=0;s<3;s++)
        {
            const int n=seen[s];
            if(n<=0)continue;
            if(2*miss[s][0]>=n)R.sys[s].missing_phase|=1;
            if(2*miss[s][1]>=n)R.sys[s].missing_phase|=2;
        }
    }
    if(groups.empty())return finish("no arc is eligible (phase biases, half cycles, restarts, time above the mask)");

    //---- 3. the wide lanes: each block group's fraction (the receiver's
    //wide-lane bias as its arcs see it), then a system's groups whose
    //fractions agree within wl_merge joined into one, their integers
    //rounded about the joined fraction. A geodetic receiver's blocks agree
    //(two GeoNet stations, 27 days: GPS III and IIR within 0.02 cycles, IIF 0.08,
    //Galileo IOV and FOC within 0.1), and every group keeps one float
    //reference: five groups cost an hour's piece a quarter of its SDs. The
    //LC29H's 0.4-cycle block offsets keep its groups apart (design 3.4)
    auto group_wl=[&](const std::vector<int> &ids,std::vector<PppArWlArc> &w)
    {
        w.assign(ids.size(),PppArWlArc());
        for(size_t i=0;i<ids.size();i++)
        {
            const ArcAr &a=arcs[ids[i]];
            w[i].mean=a.stats.mean;
            w[i].sigma=a.stats.sigma;
        }
        return ppp_ar_widelanes(w,ao.wl_dev,ao.wl_sigma);
    };
    std::map<std::string,double> block_frac;
    std::map<std::string,int> block_used;
    for(auto &g:groups)
    {
        std::vector<PppArWlArc> w;
        const double frac=group_wl(g.second,w);
        int n_used=0;
        for(int id:g.second)
            if(std::isfinite(arcs[id].stats.sigma)&&(arcs[id].stats.sigma<=ao.wl_sigma))n_used++;
        block_frac[g.first]=frac;
        block_used[g.first]=n_used;
        R.group_name.push_back(g.first);
        R.group_frac.push_back(frac);
        R.group_arcs.push_back(n_used);
    }
    std::vector<std::pair<std::string,std::vector<int>>> joined;
    for(const char *sl:sys_letter)
    {
        std::vector<std::string> names;
        for(auto &g:groups)
            if(g.first.compare(0,1,sl)==0)names.push_back(g.first);
        std::sort(names.begin(),names.end(),[&](const std::string &x,const std::string &y)
                  {return block_used[x]>block_used[y];});
        std::vector<std::pair<double,std::pair<std::string,std::vector<int>>>> cl;
        for(const std::string &nm:names)
        {
            const double f=block_frac[nm];
            bool placed=false;
            if(std::isfinite(f)&&(ao.wl_merge>0))
                for(auto &c:cl)
                {
                    if(!std::isfinite(c.first))continue;
                    double d=f-c.first;
                    d-=std::round(d);
                    if(std::fabs(d)>ao.wl_merge)continue;
                    c.second.first+="+"+((nm.size()>2)?nm.substr(2):nm);
                    c.second.second.insert(c.second.second.end(),groups[nm].begin(),groups[nm].end());
                    std::vector<PppArWlArc> w;
                    c.first=group_wl(c.second.second,w);
                    placed=true;
                    break;
                }
            if(!placed)cl.push_back({f,{nm,groups[nm]}});
        }
        for(auto &c:cl)joined.push_back(c.second);
    }
    for(auto &g:joined)
    {
        std::vector<PppArWlArc> w;
        group_wl(g.second,w);
        for(size_t i=0;i<g.second.size();i++)
        {
            ArcAr &a=arcs[g.second[i]];
            a.nwl=w[i].nwl;
            a.dev=w[i].dev;
            a.wl_fixed=w[i].fixed;
            if(a.wl_fixed)R.sys[a.sys].wl_fixed++;
            if(std::getenv("GNSS_PPP_AR_DEBUG"))
                std::fprintf(stderr,"ar wl %s %s arc %d n %zu span %5.0f s mean %+9.3f sig %.3f dev %+.3f %s\n",
                             a.sat.str().c_str(),g.first.c_str(),a.id,a.mw.size(),a.t1-a.t0,a.stats.mean,
                             a.stats.sigma,a.dev,a.wl_fixed?"fixed":"not fixed");
        }
        R.joined.push_back(g.first);
    }
    {
        double ss[3]={0,0,0};
        int nn[3]={0,0,0};
        for(const auto &kv:arcs)
            if(kv.second.wl_fixed)
            {
                ss[kv.second.sys]+=kv.second.dev*kv.second.dev;
                nn[kv.second.sys]++;
            }
        for(int s=0;s<3;s++)R.wl_dev_rms[s]=nn[s]?std::sqrt(ss[s]/nn[s]):0.0;
    }

    //---- 4. the single differences: a spanning tree per (joined) group
    std::vector<SdAr> sds;
    for(auto &g:joined)
    {
        std::vector<int> ids;
        std::vector<PppArSpan> spans;
        for(int id:g.second)
        {
            const ArcAr &a=arcs[id];
            if(!a.wl_fixed)continue;
            ids.push_back(id);
            PppArSpan s;
            s.t0=a.t0;
            s.t1=a.t1;
            spans.push_back(s);
        }
        for(const PppArEdge &e:ppp_ar_tree(spans,ao.min_overlap))
        {
            SdAr s;
            s.a=ids[(size_t)e.a];
            s.b=ids[(size_t)e.b];
            const ArcAr &aa=arcs[s.a],&ab=arcs[s.b];
            s.sys=aa.sys;
            s.overlap=e.overlap;
            s.el=0.5*(aa.el_mean()+ab.el_mean());
            s.dwl=aa.nwl-ab.nwl;
            double f1=0,f2=0;
            if(!if_frequencies(aa.sat,opts,f1,f2))continue;
            s.lnl=CLIGHT/(f1+f2);
            s.bl2=f2*f2/(f1*f1-f2*f2)*CLIGHT/f2;
            sds.push_back(s);
            R.sys[s.sys].sd++;
        }
    }
    if(sds.empty())return finish("no single difference: no two arcs with fixed wide lanes overlap");

    //---- 5. the narrow lanes' floats and covariance, inflated by k
    double k=1;
    if(ao.inflate)
    {
        std::vector<double> taus;
        for(const auto &kv:arcs)
        {
            if(kv.second.res.size()<60)continue;
            std::vector<double> v;
            for(const auto &p:kv.second.res)v.push_back(p.second);
            taus.push_back(ppp_ar_tau(v));
        }
        if(!taus.empty())
        {
            std::nth_element(taus.begin(),taus.begin()+(long)(taus.size()/2),taus.end());
            k=std::max(1.0,taus[taus.size()/2]);
        }
    }
    R.k=k;
    const int n=(int)sds.size();
    auto pidx=[&](int arc){return fl.base_amb+fl.arc_index.at(arc);};
    auto Cf=[&](int i,int j){return fl.C[(size_t)i*fl.np+j];};
    std::vector<int> pa(n),pb(n);
    PppArNlIn nin;
    nin.a.resize(n);
    nin.Q.assign((size_t)n*n,0.0);
    nin.system.resize(n);
    nin.el.resize(n);
    nin.overlap.resize(n);
    const double s2=k*fl.sigma0*fl.sigma0;
    for(int i=0;i<n;i++)
    {
        pa[i]=pidx(sds[i].a);
        pb[i]=pidx(sds[i].b);
        nin.a[i]=(fl.x[pa[i]]-fl.x[pb[i]]-sds[i].bl2*(double)sds[i].dwl)/sds[i].lnl;
        nin.system[i]=sds[i].sys;
        nin.el[i]=sds[i].el;
        nin.overlap[i]=sds[i].overlap;
    }
    for(int i=0;i<n;i++)
        for(int j=0;j<n;j++)
        {
            const double c=Cf(pa[i],pa[j])-Cf(pa[i],pb[j])-Cf(pb[i],pa[j])+Cf(pb[i],pb[j]);
            nin.Q[(size_t)i*n+j]=s2*c/(sds[i].lnl*sds[j].lnl);
        }
    {
        double ss[3]={0,0,0};
        int nprec[3]={0,0,0};
        for(int i=0;i<n;i++)
        {
            const double q=nin.Q[(size_t)i*n+i];
            if(!((q>0)&&(std::sqrt(q)<=ao.nl_sigma)))continue;
            const double fr=nin.a[i]-std::round(nin.a[i]);
            //(the float fractions' rms over the precise SDs; the candidates
            //those also within nl_dev of their integers)
            ss[sds[i].sys]+=fr*fr;
            nprec[sds[i].sys]++;
            if(!(ao.nl_dev>0)||!(ao.nl_dev<0.5)||(std::fabs(fr)<=ao.nl_dev))R.sys[sds[i].sys].candidates++;
        }
        for(int s=0;s<3;s++)
            R.nl_frac_rms[s]=nprec[s]?std::sqrt(ss[s]/nprec[s]):0.0;
    }
    if(std::getenv("GNSS_PPP_AR_DEBUG"))
    {
        for(int i=0;i<n;i++)
        {
            const ArcAr &aa=arcs[sds[i].a],&ab=arcs[sds[i].b];
            std::fprintf(stderr,"ar sd %3d %s-%s %s/%s ov %5.0f el %4.1f wl %+3ld (dev %+.3f %+.3f sig %.3f %.3f) nl %+.3f sig %.3f\n",
                         i,aa.sat.str().c_str(),ab.sat.str().c_str(),aa.block.c_str(),ab.block.c_str(),
                         sds[i].overlap,sds[i].el,sds[i].dwl,aa.dev,ab.dev,aa.stats.sigma,ab.stats.sigma,
                         nin.a[i]-std::round(nin.a[i]),std::sqrt(nin.Q[(size_t)i*n+i]));
        }
    }
    const PppArNlOut nl=ppp_ar_narrowlanes(nin,ao);
    if(std::getenv("GNSS_PPP_AR_DEBUG"))
    {
        for(size_t q=0;q<nl.index.size();q++)
        {
            const int i=nl.index[q];
            std::fprintf(stderr,"ar fix %3d %s-%s float %+.3f -> %ld (off nearest %+ld) sig %.3f\n",i,
                         arcs[sds[i].a].sat.str().c_str(),arcs[sds[i].b].sat.str().c_str(),nin.a[i],nl.value[q],
                         nl.value[q]-std::lround(nin.a[i]),std::sqrt(nin.Q[(size_t)i*n+i]));
        }
    }
    R.ratio=nl.ratio;
    R.success=nl.success;
    R.dropped=nl.dropped;
    R.rounds=nl.rounds;
    if(!nl.ok)return finish(nl.why);

    //---- 6. the fixed solution: the conditional update of the float, then
    //two passes holding the fixed SDs, and the checks; a failed check drops
    //the worst SD (its mean post-fit residual the largest) and tries again
    std::vector<SdFix> fixes;
    std::vector<int> fix_sd;
    std::vector<long> fix_nl;
    for(size_t q=0;q<nl.index.size();q++)
    {
        const SdAr &s=sds[(size_t)nl.index[q]];
        SdFix f;
        f.arc_a=s.a;
        f.arc_b=s.b;
        f.value=s.lnl*(double)nl.value[q]+s.bl2*(double)s.dwl;
        fixes.push_back(f);
        fix_sd.push_back(nl.index[q]);
        fix_nl.push_back(nl.value[q]);
    }
    double Rf[3][3];
    enu_rotation(R.float_xyz,Rf);
    double sig_f[3];
    for(int i=0;i<3;i++)
    {
        double s=0;
        for(int p=0;p<3;p++)
            for(int q=0;q<3;q++)s+=Rf[i][p]*R.float_cov_xyz[p][q]*Rf[i][q];
        sig_f[i]=std::sqrt(k*std::fabs(s));
    }
    std::string failed;
    for(int round=0;;round++)
    {
        const int nf=(int)fixes.size();
        std::vector<int> fa(nf),fb(nf);
        for(int q=0;q<nf;q++)
        {
            fa[q]=pidx(fixes[q].arc_a);
            fb[q]=pidx(fixes[q].arc_b);
        }
        std::vector<double> M((size_t)nf*nf),r(nf);
        for(int q=0;q<nf;q++)
        {
            r[q]=fl.x[fa[q]]-fl.x[fb[q]]-fixes[q].value;
            for(int s=0;s<nf;s++)
                M[(size_t)q*nf+s]=Cf(fa[q],fa[s])-Cf(fa[q],fb[s])-Cf(fb[q],fa[s])+Cf(fb[q],fb[s]);
        }
        std::string cerr;
        if(!cholesky(M,nf,cerr))return finish("the fixed single differences' covariance isn't positive definite");
        std::vector<double> u;
        chol_solve(M,nf,r,u);
        if(std::getenv("GNSS_PPP_AR_DEBUG")&&(round==0))
        {
            //(each fixed SD's share of the position's change: dx = -G r,
            //G = C D^T M^-1, so SD q moves it by -G[:,q] r_q; east, north,
            //up, the largest east first)
            std::vector<std::pair<double,int>> by_east;
            std::vector<double> cont((size_t)nf*3,0.0);
            for(int p=0;p<3;p++)
            {
                std::vector<double> cd(nf),g;
                for(int q=0;q<nf;q++)cd[q]=Cf(p,fa[q])-Cf(p,fb[q]);
                chol_solve(M,nf,cd,g);
                for(int q=0;q<nf;q++)cont[(size_t)q*3+p]=-g[q]*r[q];
            }
            for(int q=0;q<nf;q++)
            {
                double e=0;
                for(int p=0;p<3;p++)e+=Rf[0][p]*cont[(size_t)q*3+p];
                by_east.push_back({e,q});
            }
            std::sort(by_east.begin(),by_east.end(),[](const std::pair<double,int> &x,const std::pair<double,int> &y)
                      {return std::fabs(x.first)>std::fabs(y.first);});
            for(size_t k=0;k<by_east.size()&&k<8;k++)
            {
                const int q=by_east[k].second;
                double enu3[3];
                for(int i=0;i<3;i++)enu3[i]=Rf[i][0]*cont[(size_t)q*3]+Rf[i][1]*cont[(size_t)q*3+1]+Rf[i][2]*cont[(size_t)q*3+2];
                const SdAr &s=sds[(size_t)fix_sd[q]];
                std::fprintf(stderr,"ar shift %s-%s misfit %+.3f cyc: E %+.2f N %+.2f U %+.2f mm\n",
                             arcs[s.a].sat.str().c_str(),arcs[s.b].sat.str().c_str(),r[q]/s.lnl,
                             enu3[0]*1e3,enu3[1]*1e3,enu3[2]*1e3);
            }
        }
        Adjustment fx(fl);
        for(int p=0;p<fl.np;p++)
        {
            double s=0;
            for(int q=0;q<nf;q++)s+=(Cf(p,fa[q])-Cf(p,fb[q]))*u[q];
            fx.x[p]=fl.x[p]-s;
        }
        std::vector<std::vector<ObsAux>> aux2;
        bool ok_pass=true;
        for(int it=0;(it<2)&&ok_pass;it++)
        {
            PassMode m;
            m.need_cov=(it==1);
            m.blocks=(it==1);
            m.fixes=&fixes;
            if(it==1)m.aux=&aux2;
            std::string perr;
            ok_pass=fx.pass(m,perr);
            if(!ok_pass)failed="the fixed adjustment failed: "+perr;
        }
        if(!ok_pass)return finish(failed);
        PppResult rf;
        fx.fill(rf);
        double d[3],denu[3];
        for(int i=0;i<3;i++)d[i]=rf.xyz[i]-R.float_xyz[i];
        for(int i=0;i<3;i++)denu[i]=Rf[i][0]*d[0]+Rf[i][1]*d[1]+Rf[i][2]*d[2];
        bool c_pos=true;
        for(int i=0;i<3;i++)if(std::fabs(denu[i])>ao.fixed_float_sigmas*sig_f[i])c_pos=false;
        const bool c_sigma0=(fx.sigma0<=ao.sigma0_ratio*fl.sigma0);
        //(each fixed SD's mean post-fit residual over the epochs both arcs
        //have, in its narrow-lane cycles)
        const std::map<int,std::map<int,double>> rm=residual_map(E,aux2,ao.fix_mask);
        int worst=-1;
        double worst_v=-1,max_res=0;
        std::vector<double> sd_mean(nf,0.0);
        for(int q=0;q<nf;q++)
        {
            auto ia=rm.find(fixes[q].arc_a),ib=rm.find(fixes[q].arc_b);
            double s=0;
            long cnt=0;
            if((ia!=rm.end())&&(ib!=rm.end()))
                for(const auto &pv:ia->second)
                {
                    auto jt=ib->second.find(pv.first);
                    if(jt==ib->second.end())continue;
                    s+=pv.second-jt->second;
                    cnt++;
                }
            sd_mean[q]=cnt?std::fabs(s/(double)cnt)/sds[(size_t)fix_sd[q]].lnl:0.0;
            max_res=std::max(max_res,sd_mean[q]);
            if(sd_mean[q]>worst_v){worst_v=sd_mean[q];worst=q;}
        }
        const bool c_res=(max_res<=ao.max_sd_residual);
        //(no step in a fixed arc's post-fit residuals: a slip the float
        //absorbed would be one now)
        bool c_step=true;
        std::set<int> step_arcs;
        for(const SdFix &f:fixes)
            for(int id:{f.arc_a,f.arc_b})
            {
                auto it=rm.find(id);
                if(it==rm.end()||step_arcs.count(id))continue;
                std::vector<double> v;
                for(const auto &pv:it->second)v.push_back(pv.second);
                int at=-1;
                if(std::fabs(ppp_ar_step(v,min_side,&at))>ao.max_step)
                {
                    c_step=false;
                    step_arcs.insert(id);
                }
            }
        if(!c_step)
        {
            //(the worst is then among the SDs of the stepping arcs)
            worst=-1;
            worst_v=-1;
            for(int q=0;q<nf;q++)
                if((step_arcs.count(fixes[q].arc_a)||step_arcs.count(fixes[q].arc_b))&&(sd_mean[q]>worst_v))
                {
                    worst_v=sd_mean[q];
                    worst=q;
                }
        }
        R.max_sd_residual=max_res;
        if(c_pos&&c_sigma0&&c_res&&c_step)
        {
            result=rf;
            //(the fixed solution's own residual k: what the float's
            //ambiguities took is in its residuals now)
            for(int i=0;i<3;i++)
                for(int j=0;j<3;j++)R.fixed_cov_formal_xyz[i][j]=rf.cov_xyz[i][j];
            residual_ks(E,aux2,R.k_fixed_lags,R.k_fixed0_lags);
            {
                const double kx=residual_k(E,aux2,opts.sigma_max_lag,opts.sigma_about_zero);
                R.k_fixed=kx;
                result.residual_k=kx;
                for(int i=0;i<3;i++)result.residual_k_lags[i]=R.k_fixed_lags[i];
                choose_cov(result,opts,kx);
            }
            R.fixed=true;
            R.sigma0_fixed=fx.sigma0;
            for(int i=0;i<3;i++)R.fixed_minus_float_enu[i]=denu[i];
            for(int q=0;q<nf;q++)
            {
                const SdAr &s=sds[(size_t)fix_sd[q]];
                R.sys[s.sys].nl_fixed++;
                PppArFix pf;
                pf.arc_a=s.a;
                pf.arc_b=s.b;
                pf.sat_a=arcs[s.a].sat;
                pf.sat_b=arcs[s.b].sat;
                pf.nwl=s.dwl;
                pf.nl=fix_nl[q];
                R.fixes.push_back(pf);
            }
            return finish(std::string());
        }
        failed.clear();
        if(!c_pos)failed+=" fixed-float beyond 3 sigma;";
        if(!c_sigma0)failed+=" sigma0 grew;";
        if(!c_res)failed+=" a fixed SD's residuals are off;";
        if(!c_step)failed+=" a fixed arc's residuals step;";
        if((round>=ao.max_rejections)||(nf<=1)||(worst<0))
        {
            R.sigma0_fixed=fx.sigma0;
            for(int i=0;i<3;i++)R.fixed_minus_float_enu[i]=denu[i];
            if(!failed.empty())failed.pop_back();
            return finish("the fixed solution failed its checks:"+failed);
        }
        fixes.erase(fixes.begin()+worst);
        fix_sd.erase(fix_sd.begin()+worst);
        fix_nl.erase(fix_nl.begin()+worst);
        R.rejected++;
    }
}

//(a position near the Earth's surface, 6,300 to 6,450 km from its centre:
//one a RINEX header's approximate position can be)
bool plausible_station(const double x[3])
{
    const double r=std::sqrt(x[0]*x[0]+x[1]*x[1]+x[2]*x[2]);
    return std::isfinite(r)&&(r>6.30e6)&&(r<6.45e6);
}

//(a satellite's position (m, ECEF at the receive time) and clock (s, its
//relativistic term in) for a signal received at trx by a receiver at rx)
bool satellite_at(const Sp3Reader &sp3,const RinexClockReader &clk,const SatId &sat,double trx,
                  const double rx[3],double p[3],double &dts)
{
    double tau=0.075,q[3]={0,0,0},c=NAN;
    for(int k=0;k<3;k++)
    {
        int wk;
        double tw;
        split_time(trx-tau,wk,tw);
        if(!sp3.at(sat,wk,tw,q,c))return false;
        const double th=OMEGA_EARTH*tau;
        p[0]=std::cos(th)*q[0]+std::sin(th)*q[1];
        p[1]=-std::sin(th)*q[0]+std::cos(th)*q[1];
        p[2]=q[2];
        const double d[3]={p[0]-rx[0],p[1]-rx[1],p[2]-rx[2]};
        tau=norm(d)/CLIGHT;
    }
    int wk;
    double tw;
    split_time(trx-tau,wk,tw);
    double cf=NAN;
    if(clk.at(sat,wk,tw,cf))c=cf;
    if(!std::isfinite(c)||(std::fabs(c)>=1e-2))return false;
    //(the relativistic clock term, from the orbit's velocity)
    double qp[3],qm[3],cc;
    int wp,wm;
    double tp,tm;
    split_time(trx-tau+0.5,wp,tp);
    split_time(trx-tau-0.5,wm,tm);
    double rel=0;
    if(sp3.at(sat,wp,tp,qp,cc)&&sp3.at(sat,wm,tm,qm,cc))
    {
        const double v[3]={qp[0]-qm[0],qp[1]-qm[1],qp[2]-qm[2]};
        rel=-2.0*dot(q,v)/(CLIGHT*CLIGHT);
    }
    dts=c+rel;
    const double rq=norm(q);
    return std::isfinite(rq)&&(rq>1.0e7)&&(rq<5.0e7);
}

//(the station's position from the day's ionosphere-free codes alone: for a
//file whose header has no approximate position (RINEX lets it be 0 0 0, and
//the LC29H's own daily writer leaves it so until its first fix; at the
//Earth's centre the latitude isn't a number, and that crashed gnss_ppp).
//Each of up to 40 epochs through the day is solved alone from the Earth's
//centre (a clock for each system), and the median of the epochs that come
//to the Earth's surface is the start: metres, which the adjustment's first
//pass takes up)
bool code_position(const std::vector<PppEpoch> &epochs,const Sp3Reader &sp3,const RinexClockReader &clk,
                   const PppOpts &opts,double xyz[3],std::string &err)
{
    std::vector<double> xs,ys,zs;
    const size_t n=epochs.size();
    const size_t step=std::max<size_t>(1,n/40);
    for(size_t ie=0;ie<n;ie+=step)
    {
        const PppEpoch &e=epochs[ie];
        const double trx=(double)e.week*604800.0+e.tow;
        double x[3]={0,0,0};
        double clk_sys[4]={0,0,0,0};
        bool done=false;
        for(int it=0;(it<12)&&!done;it++)
        {
            //(the rows: -e (3) and the system's clock (1); systems GPS,
            //Galileo, BeiDou, QZSS)
            struct Row{double a[3];int sys;double y;};
            std::vector<Row> rows;
            const bool near=plausible_station(x);
            double lat=0,lon=0,h=0;
            if(near)ecef_to_lla(x[0],x[1],x[2],lat,lon,h);
            for(const PppObs &o:e.obs)
            {
                if(!std::isfinite(o.code))continue;
                double p[3],dts=0;
                if(!satellite_at(sp3,clk,o.sat,trx,x,p,dts))continue;
                const double d[3]={p[0]-x[0],p[1]-x[1],p[2]-x[2]};
                const double rho=norm(d);
                if(!(rho>0))continue;
                Row r;
                for(int j=0;j<3;j++)r.a[j]=-d[j]/rho;
                r.sys=o.sat.qzss()?3:weight_system(o.sat);
                //(near the surface: the mask, and a standard troposphere)
                double trop=0;
                if(near)
                {
                    const double up[3]={std::cos(lat*PIE/180)*std::cos(lon*PIE/180),
                                        std::cos(lat*PIE/180)*std::sin(lon*PIE/180),std::sin(lat*PIE/180)};
                    const double sel=-(r.a[0]*up[0]+r.a[1]*up[1]+r.a[2]*up[2]);
                    const double el=std::asin(std::max(-1.0,std::min(1.0,sel)))*180/PIE;
                    if(el<opts.elevation_mask)continue;
                    trop=tropo_delay(lat,h,el);
                }
                r.y=o.code-(rho-CLIGHT*dts+trop+clk_sys[r.sys]);
                rows.push_back(r);
            }
            //(the unknowns: the position and the clocks of the systems seen)
            int col[4]={-1,-1,-1,-1};
            int nu=3;
            for(const Row &r:rows)if(col[r.sys]<0)col[r.sys]=nu++;
            if((int)rows.size()<nu+2)break;
            std::vector<double> N((size_t)nu*nu,0.0),b(nu,0.0);
            for(const Row &r:rows)
            {
                double a[7]={r.a[0],r.a[1],r.a[2],0,0,0,0};
                a[col[r.sys]]=1.0;
                for(int p=0;p<nu;p++)
                {
                    b[p]+=a[p]*r.y;
                    for(int q=0;q<nu;q++)N[(size_t)p*nu+q]+=a[p]*a[q];
                }
            }
            std::string cerr;
            if(!cholesky(N,nu,cerr))break;
            std::vector<double> dx;
            chol_solve(N,nu,b,dx);
            for(int j=0;j<3;j++)x[j]+=dx[j];
            for(int s=0;s<4;s++)if(col[s]>=0)clk_sys[s]+=dx[col[s]];
            if(!std::isfinite(x[0])||!std::isfinite(x[1])||!std::isfinite(x[2]))break;
            if(std::sqrt(dx[0]*dx[0]+dx[1]*dx[1]+dx[2]*dx[2])<0.01)done=plausible_station(x);
        }
        if(!done)continue;
        xs.push_back(x[0]);
        ys.push_back(x[1]);
        zs.push_back(x[2]);
    }
    if(xs.size()<3)
    {
        err="the header has no approximate position and the day's codes gave none (too few epochs with four or more satellites on the products' orbits)";
        return false;
    }
    auto median=[](std::vector<double> v)
    {
        std::nth_element(v.begin(),v.begin()+(long)(v.size()/2),v.end());
        return v[v.size()/2];
    };
    xyz[0]=median(xs);
    xyz[1]=median(ys);
    xyz[2]=median(zs);
    return plausible_station(xyz);
}

//(the arcs split where a satellite comes back from a window of doubtful
//attitude (the noon and midnight turns and the shadow, as the batch's own
//drop_attitude finds them, at the same transmit time and Sun): the rest of
//the arc goes on as a new one with its own ambiguity, its wind-up started
//afresh. Across a turn near beta 0 the nominal yaw swings by nearly 180
//degrees and the wind-up by nearly half a cycle, and which way the satellite
//turned decides a whole cycle (10.7 cm on the ionosphere-free phase) that
//the slip detector can't see: 164 such windows in 30 days at one station, a median
//change of 0.34 cycles, one wrong (G10, day 304). Pieces shorter than
//min_arc_seconds go, as ppp_read_day's arcs do. out holds the epochs when
//anything was split; the count is returned)
int split_at_turns(const std::vector<PppEpoch> &in,const Sp3Reader &sp3,const ErpReader *erp,
                   const PppOpts &opts,const double rx[3],std::vector<PppEpoch> &out)
{
    if(!opts.split_at_turns||!opts.drop_attitude||!opts.windup)return 0;
    int next_id=0;
    for(const PppEpoch &e:in)
        for(const PppObs &o:e.obs)next_id=std::max(next_id,o.arc+1);
    //(per original arc: the arc it goes on as, inside a window now, and
    //whether it had an epoch of regular attitude before)
    std::map<int,int> current;
    std::map<int,char> inside,regular_before;
    std::vector<PppEpoch> w=in;
    int splits=0;
    for(PppEpoch &e:w)
    {
        const double trx=(double)e.week*604800.0+e.tow;
        double xp=0,yp=0,ut1=0;
        const bool have_erp=(erp!=nullptr)&&erp->at(e.week,e.tow,xp,yp,ut1);
        double sun[3],moon[3];
        sun_moon_ecef(mjd_of_gps(e.week,e.tow),have_erp?ut1:0.0,sun,moon);
        for(PppObs &o:e.obs)
        {
            const int a0=o.arc;
            //(the satellite at the transmit time, unrotated, as the batch
            //takes its attitude)
            double tau=0.075,q[3]={0,0,0},c=0;
            bool got=false;
            for(int k=0;k<3;k++)
            {
                int wk;
                double tw;
                split_time(trx-tau,wk,tw);
                if(!sp3.at(o.sat,wk,tw,q,c))break;
                const double th=OMEGA_EARTH*tau;
                const double p[3]={std::cos(th)*q[0]+std::sin(th)*q[1]-rx[0],
                                   -std::sin(th)*q[0]+std::cos(th)*q[1]-rx[1],q[2]-rx[2]};
                tau=norm(p)/CLIGHT;
                got=true;
            }
            if(got)
            {
                double qp[3],qm[3],v[3]={0,0,0},cc;
                int wp,wm;
                double tp,tm;
                split_time(trx-tau+0.5,wp,tp);
                split_time(trx-tau-0.5,wm,tm);
                if(sp3.at(o.sat,wp,tp,qp,cc)&&sp3.at(o.sat,wm,tm,qm,cc))
                    for(int j=0;j<3;j++)v[j]=qp[j]-qm[j];
                AttitudeTurn turn;
                const bool irregular=!attitude_turn(q,v,sun,opts.max_yaw_rate_deg*PIE/180.0,opts.attitude_margin,turn)||
                                     turn.irregular();
                if(irregular)
                {
                    if(regular_before[a0])inside[a0]=1;
                }
                else
                {
                    if(inside[a0])
                    {
                        current[a0]=next_id++;
                        inside[a0]=0;
                        splits++;
                    }
                    regular_before[a0]=1;
                }
            }
            const auto it=current.find(a0);
            if(it!=current.end())o.arc=it->second;
        }
    }
    if(splits==0)return 0;
    //(the pieces under min_arc_seconds go, their restarts kept as
    //ppp_read_day keeps them)
    std::map<int,double> first_t,last_t;
    for(const PppEpoch &e:w)
    {
        const double t=(double)e.week*604800.0+e.tow;
        for(const PppObs &o:e.obs)
        {
            if(!first_t.count(o.arc))first_t[o.arc]=t;
            last_t[o.arc]=t;
        }
    }
    bool restart_pending=false;
    for(PppEpoch &e:w)
    {
        std::vector<PppObs> keep;
        for(const PppObs &o:e.obs)
            if(last_t[o.arc]-first_t[o.arc]>=opts.min_arc_seconds)keep.push_back(o);
        e.obs.swap(keep);
        if(e.restart&&e.obs.empty())restart_pending=true;
        else if(restart_pending&&!e.obs.empty()){e.restart=true;restart_pending=false;}
    }
    w.erase(std::remove_if(w.begin(),w.end(),[](const PppEpoch &e){return e.obs.empty();}),w.end());
    out.swap(w);
    return splits;
}

bool ppp_batch_core(const std::vector<PppEpoch> &epochs,const Sp3Reader &sp3,
                    const RinexClockReader &clk,const AntexReader &antex,
                    const ErpReader *erp,const Gpt3Model *gpt3,const SignalBiases *osb,
                    const BlqEntry *ocean,
                    const PppOpts &opts,const double approx[3],
                    PppResult &result,std::string &err)
{
    if(opts.ar.on)
    {
        //(fixed, the fixed solution; else the float exactly as without AR
        //(AR's own float takes each band's OSBs and splits its arcs at
        //residual steps, for the fixing), with AR's account of why)
        PppResult ra;
        if(!batch_ar(epochs,sp3,clk,antex,erp,gpt3,osb,ocean,opts,approx,ra,err))return false;
        if(ra.ar.fixed)
        {
            result=ra;
            return true;
        }
        PppOpts plain=opts;
        plain.ar.on=false;
        if(!ppp_batch_core(epochs,sp3,clk,antex,erp,gpt3,osb,ocean,plain,approx,result,err))return false;
        result.ar=ra.ar;
        return true;
    }
    //(the float alone, or with the slip check (the unsplit float's position
    //kept beside); then its own residual k)
    std::vector<PppEpoch> split_epochs;
    const std::vector<PppEpoch> *ep=&epochs;
    std::unique_ptr<Adjustment> adj;
    std::vector<std::vector<ObsAux>> aux;
    bool unsplit_blocks=false;
    double unsplit_blk[3][3]={{0}};
    if(opts.slip_check)
    {
        const int min_side=std::max(4,(int)std::lround(300.0/epoch_interval(epochs)));
        int n_split=0;
        PppResult unsplit;
        if(!float_with_splits(epochs,sp3,clk,antex,erp,gpt3,osb,ocean,opts,approx,min_side,split_epochs,ep,
                              adj,aux,n_split,&unsplit,opts.slip_check_z,err))return false;
        adj->fill(result);
        result.slips_split=n_split;
        result.have_unsplit=true;
        //(the unsplit float's covariance as the result's is chosen: its own
        //block one with blocks enough, else from its formal one below, with
        //k (and its block one beside, for the larger))
        unsplit_blocks=(opts.sigma_block>0)&&(unsplit.n_blocks>=ppp_min_sigma_blocks);
        for(int i=0;i<3;i++)
        {
            result.unsplit_xyz[i]=unsplit.xyz[i];
            for(int j=0;j<3;j++)
            {
                result.unsplit_cov_xyz[i][j]=unsplit_blocks?unsplit.cov_blocks_xyz[i][j]:unsplit.cov_xyz[i][j];
                unsplit_blk[i][j]=unsplit.cov_blocks_xyz[i][j];
            }
        }
    }
    else
    {
        adj.reset(new Adjustment(epochs,sp3,clk,antex,erp,gpt3,osb,ocean,opts));
        if(!adj->setup(approx,err))return false;
        if(!float_passes(*adj,&aux,err))return false;
        adj->fill(result);
    }
    residual_ks(*ep,aux,result.residual_k_lags,result.residual_k0_lags);
    result.residual_k=residual_k(*ep,aux,opts.sigma_max_lag,opts.sigma_about_zero);
    if(result.have_unsplit&&!unsplit_blocks)
    {
        if(opts.sigma_block>0)
        {
            double c[3][3];
            larger_cov(result.unsplit_cov_xyz,unsplit_blk,result.residual_k,result.unsplit_xyz,c);
            for(int i=0;i<3;i++)
                for(int j=0;j<3;j++)result.unsplit_cov_xyz[i][j]=c[i][j];
        }
        else if(opts.realistic_sigma)scale_cov(result.unsplit_cov_xyz,result.residual_k);
    }
    choose_cov(result,opts,result.residual_k);
    return true;
}

}

const char *ppp_antex_band(const SatId &sat,double f)
{
    return antex_band(sat,f);
}

bool ppp_batch(const std::vector<PppEpoch> &epochs,const Sp3Reader &sp3,
               const RinexClockReader &clk,const AntexReader &antex,
               const ErpReader *erp,const Gpt3Model *gpt3,const SignalBiases *osb,
               const BlqEntry *ocean,
               const PppOpts &opts,const double approx[3],
               PppResult &result,std::string &err)
{
    if(epochs.empty())
    {
        err="ppp: no epochs";
        return false;
    }
    if(!(opts.f1>opts.f2)||!(opts.f2>0))
    {
        err="ppp: the two bands' frequencies are wrong";
        return false;
    }
    //(the start: the header's position when it can be one, else the codes')
    double start[3]={approx[0],approx[1],approx[2]};
    const bool from_codes=!plausible_station(start);
    if(from_codes&&!code_position(epochs,sp3,clk,opts,start,err))return false;
    //(the arcs split after the attitude windows)
    std::vector<PppEpoch> turned;
    const int splits=split_at_turns(epochs,sp3,erp,opts,start,turned);
    const std::vector<PppEpoch> &ep=(splits>0)?turned:epochs;
    if(ep.empty())
    {
        err="ppp: no epochs";
        return false;
    }
    if(!ppp_batch_core(ep,sp3,clk,antex,erp,gpt3,osb,ocean,opts,start,result,err))return false;
    result.approx_from_codes=from_codes;
    for(int i=0;i<3;i++)result.approx_xyz[i]=start[i];
    result.turn_splits=splits;
    return true;
}

bool ppp_code_position(const std::vector<PppEpoch> &epochs,const Sp3Reader &sp3,const RinexClockReader &clk,
                       const PppOpts &opts,double xyz[3],std::string &err)
{
    return code_position(epochs,sp3,clk,opts,xyz,err);
}

}
