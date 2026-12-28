#include "rtcm3.h"
#include "datums.h"
#include "ephemeris_fit.h"
#include "sun_moon.h"

#include <algorithm>
#include <array>
#include <set>

namespace gnss {

namespace {

const double RANGE_MS=SPEED_OF_LIGHT*0.001;   //m in a millisecond of light
const double LAMBDA_L1=SPEED_OF_LIGHT/1575.42e6;
const double SC=PI;                            //radians in a semicircle

inline double P2(int n){return std::ldexp(1.0,n);}

struct BitWriter
{
    std::vector<uint8_t> b;
    size_t n=0;
    void u(int bits,uint64_t v)
    {
        for(int i=bits-1;i>=0;i--)
        {
            if((n&7)==0)b.push_back(0);
            if((v>>i)&1)b.back()|=(uint8_t)(0x80>>(n&7));
            n++;
        }
    }
    void s(int bits,int64_t v){u(bits,(uint64_t)v&((bits<64)?(((uint64_t)1<<bits)-1):~(uint64_t)0));}
};

struct BitReader
{
    const std::vector<uint8_t> &b;
    size_t n=0;
    bool bad=false;
    explicit BitReader(const std::vector<uint8_t> &b):b(b){}
    uint64_t u(int bits)
    {
        uint64_t v=0;
        for(int i=0;i<bits;i++)
        {
            if(n>=b.size()*8)
            {
                bad=true;
                return 0;
            }
            v=(v<<1)|((b[n>>3]>>(7-(n&7)))&1);
            n++;
        }
        return v;
    }
    int64_t s(int bits)
    {
        const uint64_t v=u(bits);
        if((bits<64)&&((v>>(bits-1))&1))return (int64_t)v-((int64_t)1<<bits);
        return (int64_t)v;
    }
};

//MSM: the satellite's number in the mask (1..64) and the L1 signal's
int msm_sat_id(const SatId &s){return s.qzss()?s.prn-192:s.prn;}
int msm_signal(System sys){return (sys==System::BeiDou)?31:2;}

//lock time indicators: DF402 (4 bits, MSM4) and DF407 (10 bits, MSM7)
int lock4(double s)
{
    const double ms=s*1000;
    if(!(ms>=32))return 0;
    int i=1;
    double lim=64;
    while((i<15)&&(ms>=lim))
    {
        i++;
        lim*=2;
    }
    return i;
}
double lock4_ms(int i){return (i<=0)?0:std::ldexp(1.0,i+4);}
int lock10(double s)
{
    const long long ms=(long long)std::floor(s*1000);
    if(ms<0)return 0;
    if(ms<64)return (int)ms;
    long long lo=64;
    int base=64;
    long long step=2;
    for(int k=0;k<20;k++)
    {
        if(ms<2*lo)return base+(int)((ms-lo)/step);
        lo*=2;
        base+=32;
        step*=2;
    }
    return 704;
}
double lock10_ms(int i)
{
    if(i<64)return i;
    if(i>=704)return 67108864.0;
    const int k=(i-64)/32;
    return std::ldexp(1.0,k+1)*i-64.0*std::ldexp(1.0,k)*(1+k);
}

long long r(double v){return std::llround(v);}

}

uint32_t rtcm_crc24q(const uint8_t *d,size_t n)
{
    uint32_t crc=0;
    for(size_t i=0;i<n;i++)
    {
        crc^=(uint32_t)d[i]<<16;
        for(int k=0;k<8;k++)
        {
            crc<<=1;
            if(crc&0x1000000)crc^=0x1864CFB;
        }
    }
    return crc&0xFFFFFF;
}

std::vector<uint8_t> rtcm_frame(const std::vector<uint8_t> &m)
{
    std::vector<uint8_t> f;
    f.reserve(m.size()+6);
    f.push_back(0xD3);
    f.push_back((uint8_t)((m.size()>>8)&0x03));
    f.push_back((uint8_t)(m.size()&0xFF));
    f.insert(f.end(),m.begin(),m.end());
    const uint32_t c=rtcm_crc24q(f.data(),f.size());
    f.push_back((uint8_t)(c>>16));
    f.push_back((uint8_t)(c>>8));
    f.push_back((uint8_t)c);
    return f;
}

int rtcm_type(const std::vector<uint8_t> &m)
{
    if(m.size()<2)return -1;
    return ((int)m[0]<<4)|(m[1]>>4);
}

//---- MSM

std::vector<std::vector<uint8_t>> rtcm_msm(int msm,int station,int week,double tow,const std::vector<RtcmObs> &obs)
{
    (void)week;
    msm=((msm>=4)&&(msm<=7))?msm:4;
    //(MSM5 and MSM7 have the rates (and each satellite's extended
    //information); MSM6 and MSM7 the finer, longer fields)
    const bool rates=(msm==5)||(msm==7),fine=(msm==6)||(msm==7);
    struct Sys{int base;System system;bool qzss;double offset;};
    const Sys systems[4]={{1070,System::GPS,false,0},{1090,System::Galileo,false,0},{1110,System::GPS,true,0},{1120,System::BeiDou,false,14}};
    //(each system's satellites by MSM id, each with its signals'
    //observables: its L1 signal's and, GPS's and QZSS's, L1C's; or any
    //signal its RINEX code names, an LC29H's L5 say. A cell's carrier phase
    //and Doppler are in its own signal's wavelengths)
    std::vector<std::map<int,std::map<int,const RtcmObs*>>> per(4);
    std::map<const RtcmObs*,double> lambda_of;
    for(const RtcmObs &o:obs)
    {
        if(!(std::isfinite(o.C)&&(o.C>0)))continue;
        int k=-1;
        if(o.sat.system==System::GPS)k=o.sat.qzss()?2:0;
        else if(o.sat.system==System::Galileo)k=1;
        else if(o.sat.system==System::BeiDou)k=3;
        if(k<0)continue;
        const int id=msm_sat_id(o.sat);
        if((id<1)||(id>64))continue;
        int sig=(o.l1c&&(o.sat.system==System::GPS))?31:msm_signal(systems[k].system);
        double lambda=LAMBDA_L1;
        if(!o.code.empty())
        {
            sig=-1;
            for(int q=1;q<=32;q++)
            {
                std::string c;
                double f;
                if(rtcm_msm_signal(o.sat.system,o.sat.qzss(),q,c,f)&&(c==o.code))
                {
                    sig=q;
                    lambda=SPEED_OF_LIGHT/f;
                    break;
                }
            }
            if(sig<0)continue;
        }
        auto &cellmap=per[k][id];
        if(!cellmap.count(sig))
        {
            cellmap[sig]=&o;
            lambda_of[&o]=lambda;
        }
    }
    int last=-1;
    for(int k=0;k<4;k++)if(!per[k].empty())last=k;
    std::vector<std::vector<uint8_t>> out;
    for(int k=0;k<4;k++)
    {
        const auto &sm=per[k];
        if(sm.empty())continue;
        //(the signals in the message, in the signal mask's order)
        std::vector<int> slots;
        {
            std::set<int> any;
            for(const auto &kv:sm)for(const auto &c:kv.second)any.insert(c.first);
            slots.assign(any.begin(),any.end());
        }
        std::vector<int> ids;
        for(const auto &kv:sm)ids.push_back(kv.first);
        //(at most 64 cells)
        while(ids.size()*slots.size()>64)ids.pop_back();
        const size_t ns=ids.size();
        auto cell_of=[&](size_t i,int q)->const RtcmObs*
        {
            const auto &cm=sm.at(ids[i]);
            auto it=cm.find(q);
            return (it==cm.end())?nullptr:it->second;
        };
        //(the cells, satellite by satellite: which satellite, its observables)
        struct Cell{size_t sat;const RtcmObs *o;double lambda;};
        std::vector<Cell> cells;
        std::vector<const RtcmObs*> first(ns,nullptr);
        for(size_t i=0;i<ns;i++)for(int q:slots)
        {
            const RtcmObs *o=cell_of(i,q);
            if(!o)continue;
            cells.push_back({i,o,lambda_of[o]});
            if(!first[i])first[i]=o;
        }
        const size_t nc=cells.size();
        BitWriter w;
        w.u(12,systems[k].base+msm);
        w.u(12,station);
        double t=tow-systems[k].offset;
        while(t<0)t+=604800;
        while(t>=604800)t-=604800;
        w.u(30,(uint64_t)(r(t*1000)%604800000));
        w.u(1,(k==last)?0:1);//multiple message bit
        w.u(3,0);//IODS
        w.u(7,0);//reserved
        w.u(2,0);//clock steering: none (the receiver's clock is set again by whole ms)
        w.u(2,0);//external clock: no
        w.u(1,0);//divergence free smoothing: no
        w.u(3,0);//smoothing interval: none
        uint64_t satmask=0;
        for(int id:ids)satmask|=(uint64_t)1<<(64-id);
        w.u(64,satmask);
        uint32_t sigmask=0;
        for(int q:slots)sigmask|=(uint32_t)1<<(32-q);
        w.u(32,sigmask);
        //(the cell mask: a satellite's row, a bit for each signal it has)
        for(size_t i=0;i<ns;i++)for(int q:slots)w.u(1,cell_of(i,q)?1:0);
        //rough ranges (1/1024 ms): each satellite's from its first signal's
        std::vector<double> rough(ns);
        std::vector<bool> ok(ns);
        for(size_t i=0;i<ns;i++)
        {
            rough[i]=std::round(first[i]->C/RANGE_MS*1024)/1024;
            ok[i]=(rough[i]>=0)&&(rough[i]<255);
        }
        for(size_t i=0;i<ns;i++)w.u(8,ok[i]?(uint64_t)std::floor(rough[i]):255);
        if(rates)for(size_t i=0;i<ns;i++)w.u(4,0);//extended satellite information
        for(size_t i=0;i<ns;i++)w.u(10,ok[i]?(uint64_t)r((rough[i]-std::floor(rough[i]))*1024)&1023:0);
        std::vector<double> rate_rough(ns,NAN);
        if(rates)
        {
            for(size_t i=0;i<ns;i++)
            {
                //(from the first of its signals with a Doppler)
                for(const Cell &c:cells)if((c.sat==i)&&std::isfinite(c.o->D))
                {
                    rate_rough[i]=std::round(-c.lambda*c.o->D);
                    if(std::abs(rate_rough[i])>8191)rate_rough[i]=NAN;
                    break;
                }
                w.s(14,std::isfinite(rate_rough[i])?r(rate_rough[i]):-8192);
            }
        }
        //signal data
        const double pr_unit=fine?P2(-29):P2(-24),ph_unit=fine?P2(-31):P2(-29);
        const int pr_bits=fine?20:15,ph_bits=fine?24:22;
        const long long pr_lim=((long long)1<<(pr_bits-1))-1,ph_lim=((long long)1<<(ph_bits-1))-1;
        for(const Cell &c:cells)
        {
            long long f=-(pr_lim+1);
            if(ok[c.sat])
            {
                const long long x=r((c.o->C/RANGE_MS-rough[c.sat])/pr_unit);
                if(std::abs(x)<=pr_lim)f=x;
            }
            w.s(pr_bits,f);
        }
        std::vector<bool> phase_ok(nc,false);
        for(size_t j=0;j<nc;j++)
        {
            const Cell &c=cells[j];
            long long f=-(ph_lim+1);
            if(ok[c.sat]&&std::isfinite(c.o->L))
            {
                const long long x=r((c.lambda*c.o->L/RANGE_MS-rough[c.sat])/ph_unit);
                if(std::abs(x)<=ph_lim)
                {
                    f=x;
                    phase_ok[j]=true;
                }
            }
            w.s(ph_bits,f);
        }
        for(size_t j=0;j<nc;j++)
        {
            const double lk=phase_ok[j]?cells[j].o->lock_s:0;
            if(fine)w.u(10,lock10(lk));
            else w.u(4,lock4(lk));
        }
        for(const Cell &c:cells)w.u(1,c.o->half?1:0);
        for(const Cell &c:cells)
        {
            const double S=std::isfinite(c.o->S)?c.o->S:0;
            if(fine)w.u(10,(uint64_t)std::max(0LL,std::min(1023LL,r(S*16))));
            else w.u(6,(uint64_t)std::max(0LL,std::min(63LL,r(S))));
        }
        if(rates)
        {
            for(const Cell &c:cells)
            {
                long long f=-16384;
                if(std::isfinite(c.o->D)&&std::isfinite(rate_rough[c.sat]))
                {
                    const long long x=r((-c.lambda*c.o->D-rate_rough[c.sat])/0.0001);
                    if(std::abs(x)<=16383)f=x;
                }
                w.s(15,f);
            }
        }
        out.push_back(w.b);
    }
    return out;
}

bool rtcm_msm_signal(System system,bool qzss,int sig,std::string &code,double &freq)
{
    //(RTCM 10403.3 tables 3.5-91, -98, -105 and -108 with the B1C rows of
    //amendment 1, as RTKLIB has them; index sig-1)
    static const char *gps[32]={"","1C","1P","1W","","","","2C","2P","2W","","","","","2S","2L","2X","","","","","5I","5Q","5X","","","","","","1S","1L","1X"};
    static const char *gal[32]={"","1C","1A","1B","1X","1Z","","6C","6A","6B","6X","6Z","","7I","7Q","7X","","8I","8Q","8X","","5I","5Q","5X","","","","","","","",""};
    static const char *qzs[32]={"","1C","","","","","","","6S","6L","6X","","","","2S","2L","2X","","","","","5I","5Q","5X","","","","","","1S","1L","1X"};
    static const char *bds[32]={"","2I","2Q","2X","","","","6I","6Q","6X","","","","7I","7Q","7X","","","","","","5D","5P","5X","7D","","","","","1D","1P","1X"};
    code.clear();
    freq=NAN;
    if((sig<1)||(sig>32))return false;
    const char *c=(system==System::Galileo)?gal[sig-1]:((system==System::BeiDou)?bds[sig-1]:(qzss?qzs[sig-1]:gps[sig-1]));
    if(!c[0])return false;
    code=c;
    const char band=c[0];
    if(system==System::BeiDou)freq=(band=='1')?1575.42e6:((band=='2')?1561.098e6:((band=='5')?1176.45e6:((band=='6')?1268.52e6:((band=='7')?1207.14e6:NAN))));
    else if(system==System::Galileo)freq=(band=='1')?1575.42e6:((band=='5')?1176.45e6:((band=='6')?1278.75e6:((band=='7')?1207.14e6:((band=='8')?1191.795e6:NAN))));
    else freq=(band=='1')?1575.42e6:((band=='2')?1227.60e6:((band=='5')?1176.45e6:((band=='6')?1278.75e6:NAN)));
    return std::isfinite(freq);
}

bool rtcm_msm_header(const std::vector<uint8_t> &m,int &type,int &station,uint32_t &epoch,bool &more)
{
    BitReader b(m);
    type=(int)b.u(12);
    if((type<1071)||(type>1137)||((type%10)<1)||((type%10)>7))return false;
    station=(int)b.u(12);
    epoch=(uint32_t)b.u(30);
    more=b.u(1)!=0;
    return !b.bad;
}

int rtcm_l1_rank(const RtcmObs &o,bool bds_b1i)
{
    const std::string &c=o.code;
    if(o.sat.system==System::Galileo)return (c=="1C")?0:((c=="1X")?1:((c=="1B")?2:-1));
    if((o.sat.system==System::BeiDou)&&bds_b1i)return (c=="2I")?0:((c=="2X")?1:((c=="2Q")?2:-1));
    if(o.sat.system==System::BeiDou)return (c=="1P")?0:((c=="1X")?1:((c=="1D")?2:-1));
    //(GPS and QZSS: C/A; L1C's ranked apart, as l1c)
    if(o.l1c)return (c=="1L")?0:((c=="1X")?1:((c=="1S")?2:-1));
    return (c=="1C")?0:-1;
}

int rtcm_l5_rank(const RtcmObs &o)
{
    const std::string &c=o.code;
    if(o.sat.system==System::BeiDou)return (c=="5P")?0:((c=="5X")?1:((c=="5D")?2:-1));
    if((o.sat.system==System::GPS)||(o.sat.system==System::Galileo))return (c=="5Q")?0:((c=="5X")?1:((c=="5I")?2:-1));
    return -1;
}

bool rtcm_read_msm(const std::vector<uint8_t> &m,RtcmMsm &out)
{
    BitReader b(m);
    out=RtcmMsm();
    out.type=(int)b.u(12);
    const int base=(out.type/10)*10,kind=out.type%10;
    //(MSM4 to MSM7: 5 and 7 with the rates (and each satellite's extended
    //information), 6 and 7 with the finer, longer fields. Until 3 December
    //4 and 7 alone: a caster's MSM5 or MSM6 gave no epochs, and said nothing)
    if((kind<4)||(kind>7)||((base!=1070)&&(base!=1090)&&(base!=1110)&&(base!=1120)))return false;
    const bool rates=(kind==5)||(kind==7),fine=(kind==6)||(kind==7);
    out.system=(base==1090)?System::Galileo:((base==1120)?System::BeiDou:System::GPS);
    out.qzss=(base==1110);
    out.station=(int)b.u(12);
    out.tow_ms=(double)b.u(30);
    out.more=b.u(1)!=0;
    b.u(3);
    b.u(7);
    b.u(2);
    b.u(2);
    b.u(1);
    b.u(3);
    const uint64_t satmask=b.u(64);
    const uint32_t sigmask=(uint32_t)b.u(32);
    std::vector<int> sats,sigs;
    for(int i=1;i<=64;i++)if((satmask>>(64-i))&1)sats.push_back(i);
    for(int i=1;i<=32;i++)if((sigmask>>(32-i))&1)sigs.push_back(i);
    if((sats.size()*sigs.size())>64)return false;
    std::vector<std::pair<int,int>> cells;//(satellite, signal) indices
    for(size_t i=0;i<sats.size();i++)for(size_t j=0;j<sigs.size();j++)if(b.u(1))cells.push_back({(int)i,(int)j});
    const size_t ns=sats.size(),nc=cells.size();
    std::vector<double> rough(ns,NAN),rate(ns,NAN);
    for(size_t i=0;i<ns;i++)
    {
        const int ms=(int)b.u(8);
        rough[i]=(ms==255)?NAN:ms;
    }
    if(rates)for(size_t i=0;i<ns;i++)b.u(4);
    for(size_t i=0;i<ns;i++)rough[i]+=b.u(10)/1024.0;
    if(rates)for(size_t i=0;i<ns;i++)
    {
        const long long x=b.s(14);
        rate[i]=(x==-8192)?NAN:(double)x;
    }
    const bool m7=fine;
    std::vector<double> pr(nc,NAN),ph(nc,NAN),lk(nc,0),cn(nc,NAN),rr(nc,NAN);
    std::vector<bool> half(nc,false);
    for(size_t c=0;c<nc;c++)
    {
        const long long x=b.s(m7?20:15);
        if(x!=-((long long)1<<((m7?20:15)-1)))pr[c]=x*(m7?P2(-29):P2(-24));
    }
    for(size_t c=0;c<nc;c++)
    {
        const long long x=b.s(m7?24:22);
        if(x!=-((long long)1<<((m7?24:22)-1)))ph[c]=x*(m7?P2(-31):P2(-29));
    }
    for(size_t c=0;c<nc;c++)lk[c]=(m7?lock10_ms((int)b.u(10)):lock4_ms((int)b.u(4)))/1000.0;
    for(size_t c=0;c<nc;c++)half[c]=b.u(1)!=0;
    for(size_t c=0;c<nc;c++)
    {
        const double x=m7?b.u(10)/16.0:(double)b.u(6);
        cn[c]=(x>0)?x:NAN;
    }
    if(rates)for(size_t c=0;c<nc;c++)
    {
        const long long x=b.s(15);
        if(x!=-16384)rr[c]=x*0.0001;
    }
    if(b.bad)return false;
    for(size_t c=0;c<nc;c++)
    {
        const int i=cells[c].first;
        RtcmObs o;
        o.sat.system=out.system;
        o.sat.prn=sats[i]+(out.qzss?192:0);
        //(GPS's and QZSS's L1C: 1S, 1L and 1X)
        const int sg=sigs[(size_t)cells[c].second];
        o.l1c=(out.system==System::GPS)&&(sg>=30)&&(sg<=32);
        //(its signal, and its phase in its own frequency's cycles: a base's
        //L2, L5, E5 or B1I cells aren't L1's)
        o.sig=sg;
        rtcm_msm_signal(out.system,out.qzss,sg,o.code,o.freq);
        const double lambda=SPEED_OF_LIGHT/o.freq;
        if(std::isfinite(rough[i]))
        {
            if(std::isfinite(pr[c]))o.C=(rough[i]+pr[c])*RANGE_MS;
            if(std::isfinite(ph[c])&&std::isfinite(lambda))o.L=(rough[i]+ph[c])*RANGE_MS/lambda;
            if(std::isfinite(rate[i])&&std::isfinite(rr[c])&&std::isfinite(lambda))o.D=-(rate[i]+rr[c])/lambda;
        }
        o.S=cn[c];
        o.lock_s=lk[c];
        o.fine_lock=m7;
        o.half=half[c];
        out.obs.push_back(o);
    }
    return true;
}

//---- the station

std::vector<uint8_t> rtcm_1006(int station,const double xyz[3],double antenna_height)
{
    BitWriter w;
    w.u(12,1006);
    w.u(12,station);
    w.u(6,0);//ITRF realization year
    w.u(1,1);//GPS
    w.u(1,0);//GLONASS
    w.u(1,1);//Galileo
    w.u(1,0);//a real station
    w.s(38,r(xyz[0]*10000));
    w.u(1,1);//one oscillator for all its signals
    w.u(1,0);
    w.s(38,r(xyz[1]*10000));
    w.u(2,0);//quarter cycle indicator: not given
    w.s(38,r(xyz[2]*10000));
    w.u(16,(uint64_t)std::max(0LL,std::min(65535LL,r(antenna_height*10000))));
    return w.b;
}

bool rtcm_read_1006(const std::vector<uint8_t> &m,int &station,double xyz[3],double &antenna_height)
{
    BitReader b(m);
    const int type=(int)b.u(12);
    if((type!=1005)&&(type!=1006))return false;
    station=(int)b.u(12);
    b.u(6);
    b.u(4);
    xyz[0]=b.s(38)*0.0001;
    b.u(2);
    xyz[1]=b.s(38)*0.0001;
    b.u(2);
    xyz[2]=b.s(38)*0.0001;
    antenna_height=(type==1006)?b.u(16)*0.0001:0;
    return !b.bad;
}

bool rtcm_read_1013(const std::vector<uint8_t> &m,int &week,double &tow)
{
    BitReader b(m);
    if(b.u(12)!=1013)return false;
    b.u(12);
    const long long mjd=(long long)b.u(16);
    const long long sod=(long long)b.u(17);
    b.u(5);
    const long long leap=(long long)b.u(8);
    //(GPS time began at MJD 44244, 6 January 1980; UTC is behind it by the
    //leap seconds)
    if(b.bad||(mjd<44244)||(sod>=86400)||(leap>60))return false;
    const long long s=(mjd-44244)*86400+sod+leap;
    week=(int)(s/604800);
    tow=(double)(s%604800);
    return true;
}

std::vector<uint8_t> rtcm_1033(int station,const std::string &antenna,int antenna_setup,const std::string &antenna_serial,
                               const std::string &receiver,const std::string &firmware,const std::string &receiver_serial)
{
    BitWriter w;
    w.u(12,1033);
    w.u(12,station);
    auto str=[&](const std::string &s)
    {
        const size_t n=std::min<size_t>(s.size(),31);
        w.u(8,n);
        for(size_t i=0;i<n;i++)w.u(8,(uint8_t)s[i]);
    };
    str(antenna);
    w.u(8,(uint64_t)(antenna_setup&255));
    str(antenna_serial);
    str(receiver);
    str(firmware);
    str(receiver_serial);
    return w.b;
}

bool rtcm_read_1033(const std::vector<uint8_t> &m,int &station,std::string &antenna,std::string &receiver,std::string &firmware)
{
    BitReader b(m);
    if(b.u(12)!=1033)return false;
    station=(int)b.u(12);
    auto str=[&]()
    {
        const int n=(int)b.u(8);
        std::string s;
        for(int i=0;(i<n)&&!b.bad;i++)s+=(char)b.u(8);
        return s;
    };
    antenna=str();
    b.u(8);
    str();
    receiver=str();
    firmware=str();
    str();
    return !b.bad;
}

std::vector<uint8_t> rtcm_1029(int station,int mjd,int sod,const std::string &text)
{
    //(the longest start of the text that ends at a character's end, within
    //255 bytes and 127 characters: a character starts at each byte that
    //isn't a UTF-8 continuation byte, 10xxxxxx)
    size_t n=0;
    int chars=0,count=0;
    for(size_t i=0;i<=text.size();i++)
    {
        if((i<text.size())&&(((unsigned char)text[i]&0xC0)==0x80))continue;
        if((i>255)||(count>127))break;
        n=i;
        chars=count;
        count++;
    }
    BitWriter w;
    w.u(12,1029);
    w.u(12,(uint64_t)(station&4095));
    w.u(16,(uint64_t)(mjd&0xFFFF));
    w.u(17,(uint64_t)std::min(std::max(sod,0),86399));
    w.u(7,(uint64_t)chars);
    w.u(8,(uint64_t)n);
    for(size_t i=0;i<n;i++)w.u(8,(uint8_t)text[i]);
    return w.b;
}

bool rtcm_read_1029(const std::vector<uint8_t> &m,int &station,int &mjd,int &sod,std::string &text,int *chars)
{
    BitReader b(m);
    if(b.u(12)!=1029)return false;
    station=(int)b.u(12);
    mjd=(int)b.u(16);
    sod=(int)b.u(17);
    const int nc=(int)b.u(7);
    const size_t nb=(size_t)b.u(8);
    //(its header is 72 bits: the text starts at byte 9)
    if(b.bad||(m.size()<9+nb))return false;
    text.assign((const char*)m.data()+9,nb);
    if(chars)*chars=nc;
    return true;
}

void rtcm_utc_day(int week,double tow,int &mjd,int &sod)
{
    const int leap=gps_utc_leap_seconds(44244.0+7.0*week+tow/86400.0);
    const long long s=(long long)week*604800+(long long)std::floor(tow)-leap;
    mjd=(int)(44244+s/86400);
    sod=(int)(s%86400);
}

std::string rtcm_datum_text(const std::string &name)
{
    return "datum "+name;
}

int rtcm_text_datum(const std::string &text,std::string &name)
{
    name.clear();
    static const std::string head="datum ";
    if((text.size()>rtcm_datum_text_max)||(text.compare(0,head.size(),head)!=0))return 0;
    for(const char c:text)if(((unsigned char)c<0x20)||((unsigned char)c>0x7E))return 0;
    size_t a=head.size(),e=text.size();
    while((a<e)&&(text[a]==' '))a++;
    while((e>a)&&(text[e-1]==' '))e--;
    if(a==e)return 0;
    const std::string n=text.substr(a,e-a);
    const DatumDef *d=datum_find(n);
    if(!d)
    {
        name=n;
        return -1;
    }
    name=d->name;
    return 1;
}

//---- ephemerides

namespace {
int week_in_era(int w,int bits,int near)
{
    const int span=1<<bits;
    if(near<=0)return w;
    int k=(near-w+span/2)/span;
    return w+k*span;
}
}

std::vector<uint8_t> rtcm_1019(const Ephemeris &e)
{
    BitWriter w;
    w.u(12,1019);
    w.u(6,(uint64_t)e.sat.prn&63);
    w.u(10,(uint64_t)(e.week%1024));
    w.u(4,(uint64_t)(e.ura&15));
    w.u(2,0);//code on L2
    w.s(14,r(e.idot/SC/P2(-43)));
    w.u(8,(uint64_t)r(e.iode)&255);
    w.u(16,(uint64_t)r(e.toc/16));
    w.s(8,r(e.af2/P2(-55)));
    w.s(16,r(e.af1/P2(-43)));
    w.s(22,r(e.af0/P2(-31)));
    w.u(10,(uint64_t)((e.iodc>=0)?e.iodc:(int)r(e.iode))&1023);
    w.s(16,r(e.crs/P2(-5)));
    w.s(16,r(e.dn/SC/P2(-43)));
    w.s(32,r(e.m0/SC/P2(-31)));
    w.s(16,r(e.cuc/P2(-29)));
    w.u(32,(uint64_t)r(e.e/P2(-33)));
    w.s(16,r(e.cus/P2(-29)));
    w.u(32,(uint64_t)r(e.sqrtA/P2(-19)));
    w.u(16,(uint64_t)r(e.toe/16));
    w.s(16,r(e.cic/P2(-29)));
    w.s(32,r(e.omg0/SC/P2(-31)));
    w.s(16,r(e.cis/P2(-29)));
    w.s(32,r(e.i0/SC/P2(-31)));
    w.s(16,r(e.crc/P2(-5)));
    w.s(32,r(e.w/SC/P2(-31)));
    w.s(24,r(e.odot/SC/P2(-43)));
    w.s(8,r(e.tgd/P2(-31)));
    w.u(6,(uint64_t)(e.health&63));
    w.u(1,0);//L2 P data flag
    w.u(1,0);//fit interval: 4 hours
    return w.b;
}

bool rtcm_read_1019(const std::vector<uint8_t> &m,int week_near,Ephemeris &e)
{
    BitReader b(m);
    if(b.u(12)!=1019)return false;
    e=Ephemeris();
    e.sat.system=System::GPS;
    e.sat.prn=(int)b.u(6);
    e.week=week_in_era((int)b.u(10),10,week_near);
    e.ura=(int)b.u(4);
    b.u(2);
    e.idot=b.s(14)*P2(-43)*SC;
    e.iode=(double)b.u(8);
    e.toc=b.u(16)*16.0;
    e.af2=b.s(8)*P2(-55);
    e.af1=b.s(16)*P2(-43);
    e.af0=b.s(22)*P2(-31);
    e.iodc=(int)b.u(10);
    e.crs=b.s(16)*P2(-5);
    e.dn=b.s(16)*P2(-43)*SC;
    e.m0=b.s(32)*P2(-31)*SC;
    e.cuc=b.s(16)*P2(-29);
    e.e=b.u(32)*P2(-33);
    e.cus=b.s(16)*P2(-29);
    e.sqrtA=b.u(32)*P2(-19);
    e.toe=b.u(16)*16.0;
    e.cic=b.s(16)*P2(-29);
    e.omg0=b.s(32)*P2(-31)*SC;
    e.cis=b.s(16)*P2(-29);
    e.i0=b.s(32)*P2(-31)*SC;
    e.crc=b.s(16)*P2(-5);
    e.w=b.s(32)*P2(-31)*SC;
    e.odot=b.s(24)*P2(-43)*SC;
    e.tgd=b.s(8)*P2(-31);
    e.health=(int)b.u(6);
    b.u(1);
    b.u(1);
    e.source="rtcm";
    return !b.bad;
}

std::vector<uint8_t> rtcm_1044(const Ephemeris &e)
{
    BitWriter w;
    w.u(12,1044);
    w.u(4,(uint64_t)(e.sat.prn-192)&15);
    w.u(16,(uint64_t)r(e.toc/16));
    w.s(8,r(e.af2/P2(-55)));
    w.s(16,r(e.af1/P2(-43)));
    w.s(22,r(e.af0/P2(-31)));
    w.u(8,(uint64_t)r(e.iode)&255);
    w.s(16,r(e.crs/P2(-5)));
    w.s(16,r(e.dn/SC/P2(-43)));
    w.s(32,r(e.m0/SC/P2(-31)));
    w.s(16,r(e.cuc/P2(-29)));
    w.u(32,(uint64_t)r(e.e/P2(-33)));
    w.s(16,r(e.cus/P2(-29)));
    w.u(32,(uint64_t)r(e.sqrtA/P2(-19)));
    w.u(16,(uint64_t)r(e.toe/16));
    w.s(16,r(e.cic/P2(-29)));
    w.s(32,r(e.omg0/SC/P2(-31)));
    w.s(16,r(e.cis/P2(-29)));
    w.s(32,r(e.i0/SC/P2(-31)));
    w.s(16,r(e.crc/P2(-5)));
    w.s(32,r(e.w/SC/P2(-31)));
    w.s(24,r(e.odot/SC/P2(-43)));
    w.s(14,r(e.idot/SC/P2(-43)));
    w.u(2,0);//codes on L2
    w.u(10,(uint64_t)(e.week%1024));
    w.u(4,(uint64_t)(e.ura&15));
    w.u(6,(uint64_t)(e.health&63));
    w.s(8,r(e.tgd/P2(-31)));
    w.u(10,(uint64_t)((e.iodc>=0)?e.iodc:(int)r(e.iode))&1023);
    w.u(1,0);//fit interval: 2 hours
    return w.b;
}

bool rtcm_read_1044(const std::vector<uint8_t> &m,int week_near,Ephemeris &e)
{
    BitReader b(m);
    if(b.u(12)!=1044)return false;
    e=Ephemeris();
    e.sat.system=System::GPS;
    e.sat.prn=192+(int)b.u(4);
    e.toc=b.u(16)*16.0;
    e.af2=b.s(8)*P2(-55);
    e.af1=b.s(16)*P2(-43);
    e.af0=b.s(22)*P2(-31);
    e.iode=(double)b.u(8);
    e.crs=b.s(16)*P2(-5);
    e.dn=b.s(16)*P2(-43)*SC;
    e.m0=b.s(32)*P2(-31)*SC;
    e.cuc=b.s(16)*P2(-29);
    e.e=b.u(32)*P2(-33);
    e.cus=b.s(16)*P2(-29);
    e.sqrtA=b.u(32)*P2(-19);
    e.toe=b.u(16)*16.0;
    e.cic=b.s(16)*P2(-29);
    e.omg0=b.s(32)*P2(-31)*SC;
    e.cis=b.s(16)*P2(-29);
    e.i0=b.s(32)*P2(-31)*SC;
    e.crc=b.s(16)*P2(-5);
    e.w=b.s(32)*P2(-31)*SC;
    e.odot=b.s(24)*P2(-43)*SC;
    e.idot=b.s(14)*P2(-43)*SC;
    b.u(2);
    e.week=week_in_era((int)b.u(10),10,week_near);
    e.ura=(int)b.u(4);
    e.health=(int)b.u(6);
    e.tgd=b.s(8)*P2(-31);
    e.iodc=(int)b.u(10);
    b.u(1);
    e.source="rtcm";
    return !b.bad;
}

std::vector<uint8_t> rtcm_1046(const Ephemeris &e)
{
    BitWriter w;
    w.u(12,1046);
    w.u(6,(uint64_t)e.sat.prn&63);
    w.u(12,(uint64_t)((e.week-1024)&4095));//GST week
    w.u(10,(uint64_t)r(e.iode)&1023);
    w.u(8,(uint64_t)(e.ura&255));
    w.s(14,r(e.idot/SC/P2(-43)));
    w.u(14,(uint64_t)r(e.toc/60));
    w.s(6,r(e.af2/P2(-59)));
    w.s(21,r(e.af1/P2(-46)));
    w.s(31,r(e.af0/P2(-34)));
    w.s(16,r(e.crs/P2(-5)));
    w.s(16,r(e.dn/SC/P2(-43)));
    w.s(32,r(e.m0/SC/P2(-31)));
    w.s(16,r(e.cuc/P2(-29)));
    w.u(32,(uint64_t)r(e.e/P2(-33)));
    w.s(16,r(e.cus/P2(-29)));
    w.u(32,(uint64_t)r(e.sqrtA/P2(-19)));
    w.u(14,(uint64_t)r(e.toe/60));
    w.s(16,r(e.cic/P2(-29)));
    w.s(32,r(e.omg0/SC/P2(-31)));
    w.s(16,r(e.cis/P2(-29)));
    w.s(32,r(e.i0/SC/P2(-31)));
    w.s(16,r(e.crc/P2(-5)));
    w.s(32,r(e.w/SC/P2(-31)));
    w.s(24,r(e.odot/SC/P2(-43)));
    w.s(10,r(e.bgd_e1e5a/P2(-32)));
    w.s(10,r(e.bgd_e1e5b/P2(-32)));
    //(health as RINEX: bit 0 E1-B DVS, 1-2 E1-B HS, 6 E5b DVS, 7-8 E5b HS)
    w.u(2,(uint64_t)((e.health>>7)&3));
    w.u(1,(uint64_t)((e.health>>6)&1));
    w.u(2,(uint64_t)((e.health>>1)&3));
    w.u(1,(uint64_t)(e.health&1));
    w.u(2,0);
    return w.b;
}

std::vector<uint8_t> rtcm_1042(const Ephemeris &e_in)
{
    const Ephemeris e=from_bcnav1(e_in)?bds_as_d1(e_in):e_in;
    BitWriter w;
    bool fits=true;
    auto s=[&](int bits,double v)
    {
        const long long x=r(v);
        if(std::abs(x)>=((long long)1<<(bits-1)))fits=false;
        w.s(bits,x);
    };
    auto u=[&](int bits,double v)
    {
        const long long x=r(v);
        if((x<0)||(x>=((long long)1<<bits)))fits=false;
        w.u(bits,(uint64_t)x);
    };
    w.u(12,1042);
    w.u(6,(uint64_t)e.sat.prn&63);
    u(13,e.week-1356);//BDT week
    w.u(4,(uint64_t)(e.ura&15));
    s(14,e.idot/SC/P2(-43));
    w.u(5,(uint64_t)r(e.iode)&31);//AODE
    u(17,e.toc/8);
    s(11,e.af2/P2(-66));
    s(22,e.af1/P2(-50));
    s(24,e.af0/P2(-33));
    w.u(5,(uint64_t)((e.iodc>=0)?e.iodc:(int)r(e.iode))&31);//AODC
    s(18,e.crs/P2(-6));
    s(16,e.dn/SC/P2(-43));
    s(32,e.m0/SC/P2(-31));
    s(18,e.cuc/P2(-31));
    u(32,e.e/P2(-33));
    s(18,e.cus/P2(-31));
    u(32,e.sqrtA/P2(-19));
    u(17,e.toe/8);
    s(18,e.cic/P2(-31));
    s(32,e.omg0/SC/P2(-31));
    s(18,e.cis/P2(-31));
    s(32,e.i0/SC/P2(-31));
    s(18,e.crc/P2(-6));
    s(32,e.w/SC/P2(-31));
    s(24,e.odot/SC/P2(-43));
    //(TGD1: B1C's pilot group delay, as the observables are B1C's)
    s(10,(std::isfinite(e.tgd_b1cp)?e.tgd_b1cp:e.tgd)*1e10);
    s(10,e.tgd2*1e10);
    w.u(1,(e.health!=0)?1:0);
    if(!fits)return {};
    return w.b;
}

bool rtcm_read_1042(const std::vector<uint8_t> &m,Ephemeris &e)
{
    BitReader b(m);
    if(b.u(12)!=1042)return false;
    e=Ephemeris();
    e.sat.system=System::BeiDou;
    e.sat.prn=(int)b.u(6);
    e.week=(int)b.u(13)+1356;
    e.ura=(int)b.u(4);
    e.idot=b.s(14)*P2(-43)*SC;
    e.iode=(double)b.u(5);
    e.toc=b.u(17)*8.0;
    e.af2=b.s(11)*P2(-66);
    e.af1=b.s(22)*P2(-50);
    e.af0=b.s(24)*P2(-33);
    e.iodc=(int)b.u(5);
    e.crs=b.s(18)*P2(-6);
    e.dn=b.s(16)*P2(-43)*SC;
    e.m0=b.s(32)*P2(-31)*SC;
    e.cuc=b.s(18)*P2(-31);
    e.e=b.u(32)*P2(-33);
    e.cus=b.s(18)*P2(-31);
    e.sqrtA=b.u(32)*P2(-19);
    e.toe=b.u(17)*8.0;
    e.cic=b.s(18)*P2(-31);
    e.omg0=b.s(32)*P2(-31)*SC;
    e.cis=b.s(18)*P2(-31);
    e.i0=b.s(32)*P2(-31)*SC;
    e.crc=b.s(18)*P2(-6);
    e.w=b.s(32)*P2(-31)*SC;
    e.odot=b.s(24)*P2(-43)*SC;
    e.tgd=b.s(10)*1e-10;
    e.tgd2=b.s(10)*1e-10;
    e.health=(int)b.u(1);
    e.source="rtcm";
    return !b.bad;
}

bool rtcm_read_1046(const std::vector<uint8_t> &m,int week_near,Ephemeris &e)
{
    BitReader b(m);
    if(b.u(12)!=1046)return false;
    e=Ephemeris();
    e.sat.system=System::Galileo;
    e.sat.prn=(int)b.u(6);
    e.week=week_in_era((int)b.u(12),12,week_near-1024)+1024;
    e.iode=(double)b.u(10);
    e.ura=(int)b.u(8);
    e.idot=b.s(14)*P2(-43)*SC;
    e.toc=b.u(14)*60.0;
    e.af2=b.s(6)*P2(-59);
    e.af1=b.s(21)*P2(-46);
    e.af0=b.s(31)*P2(-34);
    e.crs=b.s(16)*P2(-5);
    e.dn=b.s(16)*P2(-43)*SC;
    e.m0=b.s(32)*P2(-31)*SC;
    e.cuc=b.s(16)*P2(-29);
    e.e=b.u(32)*P2(-33);
    e.cus=b.s(16)*P2(-29);
    e.sqrtA=b.u(32)*P2(-19);
    e.toe=b.u(14)*60.0;
    e.cic=b.s(16)*P2(-29);
    e.omg0=b.s(32)*P2(-31)*SC;
    e.cis=b.s(16)*P2(-29);
    e.i0=b.s(32)*P2(-31)*SC;
    e.crc=b.s(16)*P2(-5);
    e.w=b.s(32)*P2(-31)*SC;
    e.odot=b.s(24)*P2(-43)*SC;
    e.bgd_e1e5a=b.s(10)*P2(-32);
    e.bgd_e1e5b=b.s(10)*P2(-32);
    const int e5b_hs=(int)b.u(2),e5b_dvs=(int)b.u(1),e1b_hs=(int)b.u(2),e1b_dvs=(int)b.u(1);
    b.u(2);
    e.health=e1b_dvs|(e1b_hs<<1)|(e5b_dvs<<6)|(e5b_hs<<7);
    e.source="rtcm";
    return !b.bad;
}

//---- reading frames

void RtcmReader::push(const uint8_t *data,size_t n)
{
    buf.insert(buf.end(),data,data+n);
}

bool RtcmReader::next(std::vector<uint8_t> &message)
{
    size_t i=0;
    bool got=false;
    while(i<buf.size())
    {
        if(buf[i]!=0xD3)
        {
            i++;
            skipped++;
            continue;
        }
        if(buf.size()-i<3)break;
        //(the 6 bits after the preamble are 0: if not, it's not a frame, and
        //waiting for its "length" held up the real ones behind it)
        if((buf[i+1]&0xFC)!=0)
        {
            i++;
            skipped++;
            continue;
        }
        const size_t len=((size_t)(buf[i+1]&0x03)<<8)|buf[i+2];
        if(buf.size()-i<len+6)break;
        const uint32_t c=((uint32_t)buf[i+3+len]<<16)|((uint32_t)buf[i+4+len]<<8)|buf[i+5+len];
        if(((buf[i+1]&0xFC)==0)&&(rtcm_crc24q(&buf[i],len+3)==c))
        {
            message.assign(buf.begin()+(long)i+3,buf.begin()+(long)(i+3+len));
            i+=len+6;
            got=true;
            break;
        }
        bad_crc++;
        i++;
        skipped++;
    }
    buf.erase(buf.begin(),buf.begin()+(long)i);
    return got;
}

//---- a base's stream

void RtcmBase::set_position(const double p[3],double antenna_height)
{
    for(int j=0;j<3;j++)xyz[j]=p[j];
    height=antenna_height;
    have_xyz=true;
    t_pos=-1e18;//(sent with the next epoch)
}

void RtcmBase::set_ephemerides(const std::vector<Ephemeris> &e)
{
    for(const Ephemeris &x:e)
    {
        const bool want=x.sat.qzss()?eph_qzss:((x.sat.system==System::GPS)?eph_gps:((x.sat.system==System::Galileo)?eph_galileo:
                        ((x.sat.system==System::BeiDou)?eph_beidou:false)));
        if(!want)continue;
        if(from_bcnav1(x))
        {
            //(B-CNAV1: its D1 form for 1042, fitted once for each ephemeris)
            auto f=fitted.find(x.sat);
            const bool same=(f!=fitted.end())&&(f->second.first.toe==x.toe)&&(f->second.first.iode==x.iode)&&(f->second.first.af0==x.af0)&&
                            (f->second.first.m0==x.m0)&&(f->second.first.sqrtA==x.sqrtA)&&(f->second.first.adot==x.adot)&&(f->second.first.dndot==x.dndot);
            if(!same)fitted[x.sat]={x,bds_as_d1(x)};
            eph[x.sat]=fitted[x.sat].second;
        }
        else eph[x.sat]=x;
    }
}

std::vector<uint8_t> RtcmBase::epoch(int week,double tow,const std::vector<ObsValue> &obs)
{
    const double t=(double)week*604800.0+tow;
    //(each satellite's lock: from its first epoch, its last lock loss, or a gap)
    const double gap=std::isfinite(t_last)?std::max(1.5*(t-t_last),0.5):1e9;
    std::vector<RtcmObs> ro;
    for(const ObsValue &o:obs)
    {
        Lock &k=locks[{o.sat,o.l1c}];
        const bool fresh=!std::isfinite(k.start)||!std::isfinite(o.L)||(o.lli&1)||!(t-k.last<=gap);
        if(fresh)k.start=t;
        k.last=t;
        RtcmObs x;
        x.sat=o.sat;
        x.l1c=o.l1c;
        x.C=o.C;
        x.L=o.L;
        x.D=o.D;
        x.S=o.S;
        x.lock_s=std::isfinite(o.L)?t-k.start:0;
        x.half=(o.lli&2)!=0;
        ro.push_back(x);
    }
    t_last=t;
    for(auto it=locks.begin();it!=locks.end();)
    {
        if(t-it->second.last>600)it=locks.erase(it);
        else ++it;
    }
    return frames(week,tow,t,ro);
}

std::vector<uint8_t> RtcmBase::epoch_signals(int week,double tow,const std::vector<ObsSignal> &obs)
{
    const double t=(double)week*604800.0+tow;
    //(each signal's lock, as epoch()'s: from its first epoch, its last new
    //arc, a missing phase or a gap)
    const double gap=std::isfinite(t_last)?std::max(1.5*(t-t_last),0.5):1e9;
    std::vector<RtcmObs> ro;
    for(const ObsSignal &o:obs)
    {
        std::string c;
        double f=NAN;
        bool known=false;
        for(int q=1;(q<=32)&&!known;q++)known=rtcm_msm_signal(o.sat.system,o.sat.qzss(),q,c,f)&&(c==o.code);
        if(!known)continue;
        Lock &k=sig_locks[{o.sat,o.code}];
        const bool fresh=!std::isfinite(k.start)||!std::isfinite(o.L)||(o.lli&1)||!(t-k.last<=gap);
        if(fresh)k.start=t;
        k.last=t;
        RtcmObs x;
        x.sat=o.sat;
        x.code=o.code;
        x.freq=f;
        x.C=o.C;
        x.L=o.L;
        x.D=o.D;
        x.S=o.S;
        x.lock_s=std::isfinite(o.L)?t-k.start:0;
        x.half=(o.lli&2)!=0;
        ro.push_back(x);
    }
    t_last=t;
    for(auto it=sig_locks.begin();it!=sig_locks.end();)
    {
        if(t-it->second.last>600)it=sig_locks.erase(it);
        else ++it;
    }
    return frames(week,tow,t,ro);
}

std::vector<uint8_t> RtcmBase::text_frame(int week,double tow) const
{
    if(text.empty())return {};
    int mjd,sod;
    rtcm_utc_day(week,tow,mjd,sod);
    return rtcm_frame(rtcm_1029(station,mjd,sod,text));
}

std::vector<uint8_t> RtcmBase::frames(int week,double tow,double t,const std::vector<RtcmObs> &ro)
{
    std::vector<uint8_t> out;
    auto put=[&](const std::vector<uint8_t> &m)
    {
        if(m.empty())return;
        const std::vector<uint8_t> f=rtcm_frame(m);
        out.insert(out.end(),f.begin(),f.end());
        sent[rtcm_type(m)]++;
    };
    for(const std::vector<uint8_t> &m:rtcm_msm(msm,station,week,tow,ro))put(m);
    if(have_xyz&&(t-t_pos>=position_every-1e-6))
    {
        put(rtcm_1006(station,xyz,height));
        t_pos=t;
    }
    if(t-t_desc>=descriptor_every-1e-6)
    {
        put(rtcm_1033(station,antenna,0,"",receiver,firmware,""));
        t_desc=t;
    }
    if(!text.empty()&&(t-t_text>=text_every-1e-6))
    {
        int mjd,sod;
        rtcm_utc_day(week,tow,mjd,sod);
        put(rtcm_1029(station,mjd,sod,text));
        t_text=t;
    }
    //(ephemerides: new ones at once, the others every ephemeris_every s)
    for(const auto &kv:eph)
    {
        const Ephemeris &e=kv.second;
        auto s=eph_sent.find(kv.first);
        const int iode=(int)r(e.iode);
        const bool due=(s==eph_sent.end())||(s->second.first!=iode)||(t-s->second.second>=ephemeris_every-1e-6);
        if(!due)continue;
        put(e.sat.qzss()?rtcm_1044(e):((e.sat.system==System::GPS)?rtcm_1019(e):((e.sat.system==System::BeiDou)?rtcm_1042(e):rtcm_1046(e))));
        eph_sent[kv.first]={iode,t};
    }
    return out;
}


bool RtcmEpochs::push(const std::vector<uint8_t> &m,RtcmEpoch &out)
{
    const int t=rtcm_type(m);
    if((t==1005)||(t==1006))
    {
        int st=0;
        double xyz[3],h=0;
        if(rtcm_read_1006(m,st,xyz,h))
        {
            for(int j=0;j<3;j++)arp[j]=xyz[j];
            antenna_height=h;
            have_position=true;
            station=st;
        }
        return false;
    }
    if(t==1033)
    {
        int st=0;
        if(rtcm_read_1033(m,st,antenna,receiver,firmware))have_descriptor=true;
        return false;
    }
    if(t==1029)
    {
        int st=0,mjd=0,sod=0,nc=0;
        std::string x,n;
        if(rtcm_read_1029(m,st,mjd,sod,x,&nc))
        {
            texts++;
            //(a datum's text is ASCII: its characters its bytes, and nothing
            //after them. One whose counts don't agree isn't taken)
            const int k=((nc==(int)x.size())&&(m.size()==9+x.size()))?rtcm_text_datum(x,n):0;
            if(k>0)datum=n;
            else if(k<0)datum_unknown=n;
        }
        return false;
    }
    int type=0,st=0;
    uint32_t epoch=0;
    bool more=false;
    if(!rtcm_msm_header(m,type,st,epoch,more))return false;
    msms++;
    RtcmMsm msm;
    //(a time past the end of the week isn't one: the 30 bits go to 1073 s
    //more. Found by fuzz_rtcm)
    const bool ours=rtcm_read_msm(m,msm)&&(epoch<604800000u);
    bool done=false;
    if(ours)
    {
        //(on GPS time: BeiDou's is 14 s behind)
        uint32_t ms=epoch;
        if(msm.system==System::BeiDou)ms=(uint32_t)((ms+14000)%604800000u);
        //(another epoch's: the open one is done)
        if(open&&(ms!=key))done=finish(out);
        if(!open)
        {
            open=true;
            key=ms;
            cur=RtcmEpoch();
            at.clear();
            at5.clear();
            cur.station=st;
            cur.tow=ms/1000.0;
            cur.week=week_hint;
            if(std::isfinite(tow_hint))
            {
                if(cur.tow-tow_hint>302400)cur.week--;
                else if(tow_hint-cur.tow>302400)cur.week++;
            }
        }
        //(each satellite's best L1-band signal)
        for(const RtcmObs &o:msm.obs)
        {
            if(keep_l5)
            {
                const int r5=rtcm_l5_rank(o);
                if(r5>=0)
                {
                    auto it=at5.find(o.sat);
                    if(it==at5.end())
                    {
                        at5[o.sat]=cur.obs5.size();
                        cur.obs5.push_back(o);
                    }
                    else if(r5<rtcm_l5_rank(cur.obs5[it->second]))cur.obs5[it->second]=o;
                    continue;
                }
            }
            const int r=rtcm_l1_rank(o,bds_b1i);
            if(r<0)continue;
            const std::pair<SatId,bool> k{o.sat,o.l1c};
            auto it=at.find(k);
            if(it==at.end())
            {
                at[k]=cur.obs.size();
                cur.obs.push_back(o);
            }
            else if(r<rtcm_l1_rank(cur.obs[it->second],bds_b1i))cur.obs[it->second]=o;
        }
    }
    //(the last MSM of its epoch: GLONASS's too, which this doesn't read)
    if(!more&&open&&!done)return finish(out);
    return done;
}

bool RtcmEpochs::finish(RtcmEpoch &out)
{
    if(!open)return false;
    open=false;
    out=cur;
    //(an arc goes on while the lock time has grown by the time since: a
    //shorter lock time, or a gap longer than it, is a slip. RTCM's rule,
    //with only MSM7's quantization allowed for (0.05 s: its indicator is to
    //16 ms at a second, 32 at two); MSM4's is the power of two under the
    //lock time, so only an arc begun at the epoch before can be under the
    //time since, and its ambiguity is new anyway. Until 7 December 0.5 s
    //more: a slip, a lock again and a second slip in the first half of
    //the next second went on as the same arc)
    auto arc_of=[&](const RtcmObs &o,Lock *prev,Lock &l)
    {
        const double dt=!prev?INFINITY:(out.week-prev->week)*604800.0+(out.tow-prev->tow);
        const double tol=o.fine_lock?0.05:0.0;
        //(and a change of the signal it's from: Galileo's 1C one epoch and 1X
        //the next, say, whose phases needn't agree)
        const bool slip=!prev||!std::isfinite(o.L)||(o.lock_s+1e-6<prev->lock_s)||(dt>o.lock_s+tol+1e-6)||(o.half!=prev->half)||(o.sig!=prev->sig);
        if(slip)l.arc=next_arc++;
        l.sig=o.sig;
        l.lock_s=o.lock_s;
        l.tow=out.tow;
        l.week=out.week;
        l.half=o.half;
        return l.arc;
    };
    out.arc.assign(out.obs.size(),0);
    for(size_t i=0;i<out.obs.size();i++)
    {
        const RtcmObs &o=out.obs[i];
        const std::pair<SatId,bool> k{o.sat,o.l1c};
        auto it=locks.find(k);
        Lock *prev=(it==locks.end())?nullptr:&it->second;
        Lock now=prev?*prev:Lock();
        out.arc[i]=arc_of(o,prev,now);
        locks[k]=now;
    }
    out.arc5.assign(out.obs5.size(),0);
    for(size_t i=0;i<out.obs5.size();i++)
    {
        const RtcmObs &o=out.obs5[i];
        auto it=locks5.find(o.sat);
        Lock *prev=(it==locks5.end())?nullptr:&it->second;
        Lock now=prev?*prev:Lock();
        out.arc5[i]=arc_of(o,prev,now);
        locks5[o.sat]=now;
    }
    epochs++;
    return true;
}

bool RtcmEpochs::flush(RtcmEpoch &out)
{
    return finish(out);
}

}

