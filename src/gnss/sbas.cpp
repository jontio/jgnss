#include "sbas.h"
#include "coords.h"
#include "ephemeris.h"
#include "gps_time.h"
#include "galileo_inav.h"
#include "nav_bits.h"
#include "types.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <sstream>

namespace gnss {

const uint8_t SBAS_PREAMBLE[3]={0x53,0x9A,0xC6};

static const unsigned G1=0x79;//171o
static const unsigned G2=0x5B;//133o
static const double P2_11=1.0/2048,P2_31=1.0/2147483648.0,P2_39=P2_31/256;

static inline int parity7(unsigned v)
{
    v&=0x7F;
    v^=v>>4;
    v^=v>>2;
    v^=v>>1;
    return (int)(v&1);
}

//---- the coding

std::vector<uint8_t> sbas_frame(int preamble_index,int type,const std::vector<uint8_t> &data212)
{
    std::vector<uint8_t> b(250,0);
    setbitu(b,0,8,SBAS_PREAMBLE[((preamble_index%3)+3)%3]);
    setbitu(b,8,6,(uint64_t)(type&63));
    for(int i=0;(i<212)&&(i<(int)data212.size());i++)b[14+i]=data212[i]&1;
    std::vector<uint8_t> c(b.begin(),b.begin()+226);
    setbitu(b,226,24,crc24q(c));
    return b;
}

bool sbas_crc_ok(const std::vector<uint8_t> &b)
{
    if(b.size()<250)return false;
    std::vector<uint8_t> c(b.begin(),b.begin()+226);
    return crc24q(c)==(uint32_t)getbitu(b,226,24);
}

std::vector<uint8_t> SbasEncoder::encode(const std::vector<uint8_t> &bits)
{
    std::vector<uint8_t> out;
    out.reserve(2*bits.size());
    for(uint8_t b:bits)
    {
        const unsigned sr=((b&1u)<<6)|state;
        out.push_back((uint8_t)parity7(sr&G1));
        out.push_back((uint8_t)parity7(sr&G2));
        state=sr>>1;
    }
    return out;
}

//the two symbols of each (input bit, state) as a 7 bit shift register
//(the new bit at the top)
struct SbasOutputs
{
    uint8_t o1[128],o2[128];
    SbasOutputs()
    {
        for(unsigned sr=0;sr<128;sr++)
        {
            o1[sr]=(uint8_t)parity7(sr&G1);
            o2[sr]=(uint8_t)parity7(sr&G2);
        }
    }
};
static const SbasOutputs &sbas_outputs()
{
    static const SbasOutputs o;
    return o;
}

SbasDecoder::Viterbi::Viterbi()
{
    reset();
}

void SbasDecoder::Viterbi::reset()
{
    //(the stream starts anywhere: every state the same)
    for(float &m:metric)m=0;
    dec.assign(DEPTH,0);
    step=0;
}

bool SbasDecoder::Viterbi::add(float g1,float g2,uint8_t &bit)
{
    const SbasOutputs &o=sbas_outputs();
    float nm[64];
    uint64_t d=0;
    int best_state=0;
    float best_metric=-std::numeric_limits<float>::infinity();
    //the state is the last 6 bits, the newest at the top: state s with bit b
    //goes to (b<<5)|(s>>1), so state n comes from ((n&31)<<1)|x for x 0 or 1
    for(int n=0;n<64;n++)
    {
        const unsigned b=(unsigned)n>>5;
        float m[2];
        for(int x=0;x<2;x++)
        {
            const unsigned s=(((unsigned)n&31u)<<1)|(unsigned)x;
            const unsigned sr=(b<<6)|s;
            m[x]=metric[s]+(o.o1[sr]?-g1:g1)+(o.o2[sr]?-g2:g2);
        }
        const int x=(m[1]>m[0])?1:0;
        nm[n]=m[x];
        if(x)d|=(uint64_t)1<<n;
        if(nm[n]>best_metric)
        {
            best_metric=nm[n];
            best_state=n;
        }
    }
    for(int n=0;n<64;n++)metric[n]=nm[n]-best_metric;
    dec[(size_t)(step%DEPTH)]=d;
    step++;
    if(step<DEPTH)return false;
    //back DEPTH steps from the best state: the input bit of the oldest
    unsigned s=(unsigned)best_state,b=0;
    for(int k=0;k<DEPTH;k++)
    {
        const long long i=step-1-k;
        b=s>>5;
        const unsigned x=(unsigned)((dec[(size_t)(i%DEPTH)]>>s)&1u);
        s=((s&31u)<<1)|x;
    }
    bit=(uint8_t)b;
    return true;
}

SbasDecoder::SbasDecoder()
{
    reset();
}

void SbasDecoder::reset()
{
    for(Viterbi &v:vit)v.reset();
    last=0;
    n_symbols=0;
    for(int d=0;d<2;d++)
    {
        hist[d].clear();
        hist_bits[d]=0;
    }
}

void SbasDecoder::add_symbol(float soft)
{
    //pairing 0: symbols (0,1), (2,3) ...; pairing 1: (1,2), (3,4) ...
    const long long i=n_symbols++;
    if(i>0)
    {
        const int d=(i&1)?0:1;
        uint8_t b;
        if(vit[d].add(last,soft,b))bit_out(d,b);
    }
    last=soft;
}

void SbasDecoder::bit_out(int d,uint8_t b)
{
    std::vector<uint8_t> &h=hist[d];
    h.push_back(b);
    if(h.size()>250)h.erase(h.begin());
    hist_bits[d]++;
    if(h.size()<250)return;
    const unsigned pre=(unsigned)getbitu(h,0,8);
    for(int inv=0;inv<2;inv++)
    {
        const unsigned p=inv?(pre^0xFFu):pre;
        if((p!=SBAS_PREAMBLE[0])&&(p!=SBAS_PREAMBLE[1])&&(p!=SBAS_PREAMBLE[2]))continue;
        std::vector<uint8_t> m=h;
        if(inv)for(uint8_t &x:m)x^=1;
        if(!sbas_crc_ok(m))continue;
        messages++;
        inverted=inv!=0;
        //(bit k of pairing d is from symbols 2k+d and 2k+1+d)
        const long long k=hist_bits[d]-1;
        if(on_message)on_message(m,2*k+1+d);
        return;
    }
}

//---- the ionospheric grid (DO-229 table A-14, as RTKLIB's igpband1 and 2)

static const short X1[]={-75,-65,-55,-50,-45,-40,-35,-30,-25,-20,-15,-10,-5,0,5,10,15,20,25,30,35,40,45,50,55,65,75,85};
static const short X2[]={-55,-50,-45,-40,-35,-30,-25,-20,-15,-10,-5,0,5,10,15,20,25,30,35,40,45,50,55};
static const short X3[]={-75,-65,-55,-50,-45,-40,-35,-30,-25,-20,-15,-10,-5,0,5,10,15,20,25,30,35,40,45,50,55,65,75};
static const short X4[]={-85,-75,-65,-55,-50,-45,-40,-35,-30,-25,-20,-15,-10,-5,0,5,10,15,20,25,30,35,40,45,50,55,65,75};
static const short X5[]={-180,-175,-170,-165,-160,-155,-150,-145,-140,-135,-130,-125,-120,-115,-110,-105,-100,-95,-90,-85,-80,-75,-70,-65,-60,-55,-50,-45,
                         -40,-35,-30,-25,-20,-15,-10,-5,0,5,10,15,20,25,30,35,40,45,50,55,60,65,70,75,80,85,90,95,100,105,110,115,120,125,130,135,
                         140,145,150,155,160,165,170,175};
static const short X6[]={-180,-170,-160,-150,-140,-130,-120,-110,-100,-90,-80,-70,-60,-50,-40,-30,-20,-10,0,10,20,30,40,50,60,70,80,90,100,110,120,130,140,150,160,170};
static const short X7[]={-180,-150,-120,-90,-60,-30,0,30,60,90,120,150};
static const short X8[]={-170,-140,-110,-80,-50,-20,10,40,70,100,130,160};

namespace {
struct IgpColumn
{
    short x;        //bands 0..8: the longitude; 9..10: the latitude
    const short *y; //the latitudes (bands 0..8) or longitudes along it
    short bits,bite;//its mask bits
};
}

static const IgpColumn IGP_BAND1[9][8]={
    {{-180,X1,1,28},{-175,X2,29,51},{-170,X3,52,78},{-165,X2,79,101},{-160,X3,102,128},{-155,X2,129,151},{-150,X3,152,178},{-145,X2,179,201}},
    {{-140,X4,1,28},{-135,X2,29,51},{-130,X3,52,78},{-125,X2,79,101},{-120,X3,102,128},{-115,X2,129,151},{-110,X3,152,178},{-105,X2,179,201}},
    {{-100,X3,1,27},{-95,X2,28,50},{-90,X1,51,78},{-85,X2,79,101},{-80,X3,102,128},{-75,X2,129,151},{-70,X3,152,178},{-65,X2,179,201}},
    {{-60,X3,1,27},{-55,X2,28,50},{-50,X4,51,78},{-45,X2,79,101},{-40,X3,102,128},{-35,X2,129,151},{-30,X3,152,178},{-25,X2,179,201}},
    {{-20,X3,1,27},{-15,X2,28,50},{-10,X3,51,77},{-5,X2,78,100},{0,X1,101,128},{5,X2,129,151},{10,X3,152,178},{15,X2,179,201}},
    {{20,X3,1,27},{25,X2,28,50},{30,X3,51,77},{35,X2,78,100},{40,X4,101,128},{45,X2,129,151},{50,X3,152,178},{55,X2,179,201}},
    {{60,X3,1,27},{65,X2,28,50},{70,X3,51,77},{75,X2,78,100},{80,X3,101,127},{85,X2,128,150},{90,X1,151,178},{95,X2,179,201}},
    {{100,X3,1,27},{105,X2,28,50},{110,X3,51,77},{115,X2,78,100},{120,X3,101,127},{125,X2,128,150},{130,X4,151,178},{135,X2,179,201}},
    {{140,X3,1,27},{145,X2,28,50},{150,X3,51,77},{155,X2,78,100},{160,X3,101,127},{165,X2,128,150},{170,X3,151,177},{175,X2,178,200}}};
static const IgpColumn IGP_BAND2[2][5]={
    {{60,X5,1,72},{65,X6,73,108},{70,X6,109,144},{75,X6,145,180},{85,X7,181,192}},
    {{-60,X5,1,72},{-65,X6,73,108},{-70,X6,109,144},{-75,X6,145,180},{-85,X8,181,192}}};

bool SbasCorrections::igp_of(int band,int bit,int &lat,int &lon)
{
    if((band<0)||(band>10))return false;
    const IgpColumn *c=(band<=8)?IGP_BAND1[band]:IGP_BAND2[band-9];
    const int m=(band<=8)?8:5;
    for(int j=0;j<m;j++)
    {
        if((bit<c[j].bits)||(bit>c[j].bite))continue;
        const int v=c[j].y[bit-c[j].bits];
        if(band<=8)
        {
            lat=v;
            lon=c[j].x;
        }
        else
        {
            lat=c[j].x;
            lon=v;
        }
        return true;
    }
    return false;
}

int SbasCorrections::igp_bits(int band)
{
    if((band<0)||(band>10))return 0;
    return (band<=8)?IGP_BAND1[band][7].bite:IGP_BAND2[band-9][4].bite;
}

//---- the messages

//variances (m^2) of the UDREIs 0..13, the GIVEIs 0..14, and the fast
//corrections' degradation (m/s^2) of each MT7 a_i indicator (DO-229, as RTKLIB)
static const double UDRE_VAR[14]={0.0520,0.0924,0.1444,0.2830,0.4678,0.8315,1.2992,1.8709,2.5465,3.3260,5.1968,20.7870,230.9661,2078.695};
static const double GIVE_VAR[15]={0.0084,0.0333,0.0749,0.1331,0.2079,0.2994,0.4075,0.5322,0.6735,0.8315,1.1974,1.8709,3.326,20.787,187.0826};
static const double FC_DEGRADATION[16]={0,0.00005,0.00009,0.00012,0.00015,0.00020,0.00030,0.00045,0.00060,0.00090,0.00150,0.00210,0.00270,0.00330,0.00460,0.00580};

void SbasCorrections::add(const std::vector<uint8_t> &b,double t)
{
    if(b.size()<250)return;
    const int type=(int)getbitu(b,8,6);
    messages++;
    type_count[type]++;
    last_t=t;
    int band=-1;
    const bool changed=apply(b,t,band);
    //(the ones before it again, in order, for the mask that's come)
    if(changed)for(const auto &h:history)
    {
        const int ty=(int)getbitu(h.first,8,6);
        if((type==1)&&(ty!=1))
        {
            int bd;
            apply(h.first,h.second,bd);
        }
        else if((type==18)&&(ty==26)&&((int)getbitu(h.first,14,4)==band))
        {
            int bd;
            apply(h.first,h.second,bd);
        }
    }
    history.push_back({b,t});
    size_t old=0;
    while((old<history.size())&&(history[old].second<t-max_long_age))old++;
    if(old)history.erase(history.begin(),history.begin()+(long)old);
}

bool SbasCorrections::apply(const std::vector<uint8_t> &b,double t,int &changed_band)
{
    const int type=(int)getbitu(b,8,6);
    changed_band=-1;
    switch(type)
    {
    case 1:
    {
        std::vector<int> m;
        for(int i=1;i<=210;i++)if(getbitu(b,13+i,1))m.push_back(i);
        const int iodp_new=(int)getbitu(b,224,2);
        const bool changed=(m!=mask)||(iodp_new!=iodp);
        iodp=iodp_new;
        if(m!=mask)
        {
            mask=m;
            fast.assign(mask.size(),Fast());
            lng.assign(mask.size(),Long());
        }
        return changed;
    }
    case 0:
    case 2:
    case 3:
    case 4:
    case 5:
    {
        //(MT0 "don't use for safety": sent while testing, with MT2's content
        //or none. Taken as MT2 unless it's all 0s)
        if(type==0)
        {
            bool any=false;
            for(int i=14;i<226;i++)any|=(b[i]!=0);
            if(!any)break;
        }
        if(mask.empty()||((int)getbitu(b,16,2)!=iodp))break;
        const int iodf=(int)getbitu(b,14,2);
        const int first=13*(((type==0)?2:type)-2);
        for(int i=0;i<13;i++)
        {
            const size_t j=(size_t)(first+i);
            if(j>=mask.size())break;
            Fast &f=fast[j];
            f.prc=getbits(b,18+12*i,12)*0.125;
            f.udrei=(int)getbitu(b,174+4*i,4);
            f.t=t;
            f.iodf=iodf;
        }
        break;
    }
    case 9:
    {
        //the satellite's own position (for the summary)
        geo_xyz[0]=getbits(b,39,30)*0.08;
        geo_xyz[1]=getbits(b,69,30)*0.08;
        geo_xyz[2]=getbits(b,99,25)*0.4;
        break;
    }
    case 6:
    {
        int iodf[4];
        for(int i=0;i<4;i++)iodf[i]=(int)getbitu(b,14+2*i,2);
        for(size_t j=0;(j<mask.size())&&(j<51);j++)
        {
            if(fast[j].iodf!=iodf[j/13])continue;
            fast[j].udrei=(int)getbitu(b,22+4*(int)j,4);
        }
        break;
    }
    case 7:
    {
        if((int)getbitu(b,18,2)!=iodp)break;
        tlat=(int)getbitu(b,14,4);
        for(size_t j=0;(j<mask.size())&&(j<51);j++)fast[j].ai=(int)getbitu(b,22+4*(int)j,4);
        break;
    }
    case 18:
    {
        const int band=(int)getbitu(b,18,4);
        if(band>10)break;
        Band &B=bands[band];
        std::vector<Igp> igp;
        for(int i=1;i<=201;i++)
        {
            if(!getbitu(b,23+i,1))continue;
            Igp g;
            if(igp_of(band,i,g.lat,g.lon))igp.push_back(g);
        }
        bool same=igp.size()==B.igp.size();
        for(size_t i=0;same&&(i<igp.size());i++)same=(igp[i].lat==B.igp[i].lat)&&(igp[i].lon==B.igp[i].lon);
        if(!same)B.igp=igp;
        const int iodi=(int)getbitu(b,22,2);
        const bool changed=!same||(iodi!=B.iodi);
        B.iodi=iodi;
        //(how many bands it sends, and when this one's mask came: grid_covers)
        igp_bands=(int)getbitu(b,14,4);
        B.mask_t=t;
        if(changed)changed_band=band;
        return changed;
    }
    case 24:
    {
        if(mask.empty()||((int)getbitu(b,110,2)!=iodp))break;
        const int blk=(int)getbitu(b,112,2),iodf=(int)getbitu(b,114,2);
        for(int i=0;i<6;i++)
        {
            const size_t j=(size_t)(13*blk+i);
            if(j>=mask.size())break;
            Fast &f=fast[j];
            f.prc=getbits(b,14+12*i,12)*0.125;
            f.udrei=(int)getbitu(b,86+4*i,4);
            f.t=t;
            f.iodf=iodf;
        }
        long_half(b,120,t);
        break;
    }
    case 25:
        long_half(b,14,t);
        long_half(b,120,t);
        break;
    case 26:
    {
        const int band=(int)getbitu(b,14,4);
        if(band>10)break;
        Band &B=bands[band];
        if(B.iodi!=(int)getbitu(b,217,2))break;
        const int block=(int)getbitu(b,18,4);
        for(int i=0;i<15;i++)
        {
            const size_t j=(size_t)(15*block+i);
            if(j>=B.igp.size())break;
            Igp &g=B.igp[j];
            const int d=(int)getbitu(b,22+13*i,9);
            g.givd=(d==0x1FF)?NAN:d*0.125;
            g.givei=(int)getbitu(b,22+13*i+9,4);
            g.t=t;
        }
        break;
    }
    default:
        break;
    }
    return false;
}

void SbasCorrections::long_half(const std::vector<uint8_t> &b,int p,double t)
{
    if(mask.empty())return;
    if(getbitu(b,p,1)==0)
    {
        //velocity code 0: two satellites
        if((int)getbitu(b,p+103,2)!=iodp)return;
        for(int k=0;k<2;k++)
        {
            const int q=p+1+51*k;
            const int n=(int)getbitu(b,q,6);
            if((n==0)||(n>(int)mask.size()))continue;
            Long &L=lng[(size_t)(n-1)];
            L.iode=(int)getbitu(b,q+6,8);
            for(int i=0;i<3;i++)
            {
                L.dpos[i]=getbits(b,q+14+9*i,9)*0.125;
                L.dvel[i]=0;
            }
            L.daf0=getbits(b,q+41,10)*P2_31;
            L.daf1=0;
            L.t0=t;
            L.t=t;
        }
    }
    else
    {
        //velocity code 1: one satellite with rates
        if((int)getbitu(b,p+104,2)!=iodp)return;
        const int q=p+1;
        const int n=(int)getbitu(b,q,6);
        if((n==0)||(n>(int)mask.size()))return;
        Long &L=lng[(size_t)(n-1)];
        L.iode=(int)getbitu(b,q+6,8);
        for(int i=0;i<3;i++)
        {
            L.dpos[i]=getbits(b,q+14+11*i,11)*0.125;
            L.dvel[i]=getbits(b,q+58+8*i,8)*P2_11;
        }
        L.daf0=getbits(b,q+47,11)*P2_31;
        L.daf1=getbits(b,q+82,8)*P2_39;
        //t0 is a time of day (16 s units): the one nearest the message
        double dt=getbitu(b,q+90,13)*16.0-std::fmod(t,86400.0);
        if(dt<=-43200)dt+=86400;
        else if(dt>43200)dt-=86400;
        L.t0=t+dt;
        L.t=t;
    }
}

bool SbasCorrections::satellite(int prn,int iode,double t,double &prc,double dpos[3],double &dclk,double &var) const
{
    if((prn<1)||(prn>37))return false;
    size_t j=0;
    while((j<mask.size())&&(mask[j]!=prn))j++;
    if(j==mask.size())return false;
    const Fast &f=fast[j];
    const Long &L=lng[j];
    if(!std::isfinite(f.prc)||!std::isfinite(f.t)||(f.udrei>=14))return false;
    const double age=t-f.t+tlat;
    if((age<-1)||(age>max_fast_age))return false;
    if(!std::isfinite(L.t)||(std::abs(t-L.t)>max_long_age)||(L.iode!=iode))return false;
    prc=f.prc;
    for(int i=0;i<3;i++)dpos[i]=L.dpos[i]+L.dvel[i]*(t-L.t0);
    dclk=L.daf0+L.daf1*(t-L.t0);
    const double deg=((f.ai>=0)&&(f.ai<=15))?FC_DEGRADATION[f.ai]:FC_DEGRADATION[15];
    var=UDRE_VAR[f.udrei]+deg*std::max(age,0.0)*std::max(age,0.0)/2;
    return true;
}

int SbasCorrections::long_term_iode(int prn,double t) const
{
    for(size_t j=0;j<mask.size();j++)
    {
        if(mask[j]!=prn)continue;
        const Long &L=lng[j];
        if(!std::isfinite(L.t)||(std::abs(t-L.t)>max_long_age))return -1;
        return L.iode;
    }
    return -1;
}

const SbasCorrections::Igp *SbasCorrections::find_igp(int lat,int lon,double t) const
{
    for(const Band &B:bands)for(const Igp &g:B.igp)
    {
        if((g.lat!=lat)||(g.lon!=lon))continue;
        if(!std::isfinite(g.givd)||(g.givei>=15)||!std::isfinite(g.t)||(std::abs(t-g.t)>max_iono_age))continue;
        return &g;
    }
    return nullptr;
}

//the grid points around a pierce point at la, lo (degrees, lo in -180..180),
//as RTKLIB's searchigp: {ws, wn, es, en} at (latp[0],lonp[0]),
//(latp[1],lonp[1]), (latp[0],lonp[2]) and (latp[1],lonp[3]), and the point's
//place between them (x east, y north, 0..1)
void SbasCorrections::igp_cell(double la,double lo,int latp[2],int lonp[4],double &x,double &y)
{
    if((-55<=la)&&(la<55))
    {
        latp[0]=(int)std::floor(la/5)*5;
        latp[1]=latp[0]+5;
        lonp[0]=lonp[1]=(int)std::floor(lo/5)*5;
        lonp[2]=lonp[3]=lonp[0]+5;
        x=(lo-lonp[0])/5;
        y=(la-latp[0])/5;
    }
    else
    {
        latp[0]=(int)std::floor((la-5)/10)*10+5;
        latp[1]=latp[0]+10;
        lonp[0]=lonp[1]=(int)std::floor(lo/10)*10;
        lonp[2]=lonp[3]=lonp[0]+10;
        x=(lo-lonp[0])/10;
        y=(la-latp[0])/10;
        if((75<=la)&&(la<85))
        {
            lonp[1]=(int)std::floor(lo/90)*90;
            lonp[3]=lonp[1]+90;
        }
        else if((-85<=la)&&(la<-75))
        {
            lonp[0]=(int)std::floor((lo-50)/90)*90+40;
            lonp[2]=lonp[0]+90;
        }
        else if(la>=85)
        {
            for(int i=0;i<4;i++)lonp[i]=(int)std::floor(lo/90)*90;
        }
        else if(la<-85)
        {
            for(int i=0;i<4;i++)lonp[i]=(int)std::floor((lo-50)/90)*90+40;
        }
    }
    for(int i=0;i<4;i++)if(lonp[i]==180)lonp[i]=-180;
}

int SbasCorrections::grid_covers(double lat,double lon,double since) const
{
    //(its grid's mask whole: every band it says it sends, each band's MT18
    //at or after since, all with one IODI)
    if(igp_bands<=0)return -1;
    int have=0,iodi=-1;
    for(const Band &B:bands)
    {
        if(!std::isfinite(B.mask_t)||(B.mask_t<since))continue;
        if(iodi<0)iodi=B.iodi;
        else if(B.iodi!=iodi)return -1;
        have++;
    }
    if(have<igp_bands)return -1;
    if(!std::isfinite(lat)||!std::isfinite(lon))return -1;
    //(the cell around the receiver: where its zenith's pierce point is)
    double lo=std::fmod(lon+180,360.0);
    if(lo<0)lo+=360;
    lo-=180;
    int latp[2],lonp[4];
    double x,y;
    igp_cell(lat,lo,latp,lonp,x,y);
    const int cl[4][2]={{latp[0],lonp[0]},{latp[1],lonp[1]},{latp[0],lonp[2]},{latp[1],lonp[3]}};
    for(const Band &B:bands)for(const Igp &g:B.igp)
        for(int i=0;i<4;i++)if((g.lat==cl[i][0])&&(g.lon==cl[i][1]))return 1;
    return 0;
}

bool SbasCorrections::iono(double t,double lat,double lon,double az,double el,double &delay,double &var) const
{
    if(!(el>0))return false;
    //the pierce point at 350 km (DO-229 A.4.4.10.1)
    const double re=6378.1363,hion=350.0,D2R=PI/180;
    const double E=el*D2R,A=az*D2R,phi=lat*D2R,lam=lon*D2R;
    const double rp=re/(re+hion)*std::cos(E);
    const double ap=PI/2-E-std::asin(rp);
    const double sinap=std::sin(ap),tanap=std::tan(ap),cosaz=std::cos(A);
    const double phip=std::asin(std::sin(phi)*std::cos(ap)+std::cos(phi)*sinap*cosaz);
    double lamp;
    if(((phi>70*D2R)&&(tanap*cosaz>std::tan(PI/2-phi)))||((phi<-70*D2R)&&(-tanap*cosaz>std::tan(PI/2+phi))))
        lamp=lam+PI-std::asin(sinap*std::sin(A)/std::cos(phip));
    else lamp=lam+std::asin(sinap*std::sin(A)/std::cos(phip));
    const double fp=1/std::sqrt(1-rp*rp);
    const double la=phip/D2R;
    double lo=std::fmod(lamp/D2R+180,360.0);
    if(lo<0)lo+=360;
    lo-=180;
    int latp[2],lonp[4];
    double x,y;
    igp_cell(la,lo,latp,lonp,x,y);
    const Igp *g[4]={find_igp(latp[0],lonp[0],t),find_igp(latp[1],lonp[1],t),find_igp(latp[0],lonp[2],t),find_igp(latp[1],lonp[3],t)};
    double w[4]={0,0,0,0};
    bool err=false;
    if(g[0]&&g[1]&&g[2]&&g[3])
    {
        w[0]=(1-x)*(1-y);
        w[1]=(1-x)*y;
        w[2]=x*(1-y);
        w[3]=x*y;
    }
    else if(g[0]&&g[1]&&g[2])
    {
        w[1]=y;
        w[2]=x;
        err=(w[0]=1-w[1]-w[2])<0;
    }
    else if(g[0]&&g[2]&&g[3])
    {
        w[0]=1-x;
        w[3]=y;
        err=(w[2]=1-w[0]-w[3])<0;
    }
    else if(g[0]&&g[1]&&g[3])
    {
        w[0]=1-y;
        w[3]=x;
        err=(w[1]=1-w[0]-w[3])<0;
    }
    else if(g[1]&&g[2]&&g[3])
    {
        w[1]=1-x;
        w[2]=1-y;
        err=(w[3]=1-w[1]-w[2])<0;
    }
    else err=true;
    if(err)return false;
    delay=0;
    var=0;
    for(int i=0;i<4;i++)
    {
        if(!g[i])continue;
        delay+=w[i]*g[i]->givd;
        var+=w[i]*GIVE_VAR[std::min(g[i]->givei,14)];
    }
    delay*=fp;
    var*=fp*fp;
    return true;
}

double SbasCorrections::network_time(double t) const
{
    double sum=0;
    int n=0;
    for(size_t j=0;j<mask.size();j++)
    {
        const int prn=mask[j];
        if(prn>37)continue;
        const int iode=long_term_iode(prn,t);
        double prc,dpos[3],dclk,var;
        if((iode<0)||!satellite(prn,iode,t,prc,dpos,dclk,var))continue;
        sum+=SPEED_OF_LIGHT*dclk+prc;
        n++;
    }
    return (n>=4)?sum/n:NAN;
}

bool SbasCorrections::dont_use(int prn,double t) const
{
    for(size_t j=0;j<mask.size();j++)
    {
        if(mask[j]!=prn)continue;
        const Fast &f=fast[j];
        return std::isfinite(f.t)&&(t-f.t+tlat<=max_fast_age)&&(f.udrei==15);
    }
    return false;
}

int SbasCorrections::corrected(double t) const
{
    int n=0;
    for(size_t j=0;j<mask.size();j++)
    {
        if(mask[j]>37)continue;
        const Fast &f=fast[j];
        const Long &L=lng[j];
        if(!std::isfinite(f.prc)||(f.udrei>=14)||(t-f.t+tlat>max_fast_age))continue;
        if(!std::isfinite(L.t)||(std::abs(t-L.t)>max_long_age))continue;
        n++;
    }
    return n;
}

int SbasCorrections::grid_points(double t) const
{
    int n=0;
    for(const Band &B:bands)for(const Igp &g:B.igp)
        if(std::isfinite(g.givd)&&(g.givei<15)&&std::isfinite(g.t)&&(std::abs(t-g.t)<=max_iono_age))n++;
    return n;
}

std::string SbasCorrections::summary(double t) const
{
    int gps=0,fast_n=0,long_n=0;
    for(size_t j=0;j<mask.size();j++)
    {
        if(mask[j]<=37)gps++;
        if(std::isfinite(fast[j].prc)&&(t-fast[j].t+tlat<=max_fast_age))fast_n++;
        if(std::isfinite(lng[j].t)&&(std::abs(t-lng[j].t)<=max_long_age))long_n++;
    }
    char buf[200];
    snprintf(buf,sizeof(buf),"%d messages, mask %d (%d GPS), fast %d, long term %d, grid %d",
             messages,(int)mask.size(),gps,fast_n,long_n,grid_points(t));
    std::string out=buf;
    if(std::isfinite(geo_xyz[0])&&((geo_xyz[0]!=0)||(geo_xyz[1]!=0)))
    {
        const double lon=std::atan2(geo_xyz[1],geo_xyz[0])*180/PI;
        snprintf(buf,sizeof(buf),", at %.1f%c",std::abs(lon),(lon>=0)?'E':'W');
        out+=buf;
    }
    return out;
}

//---- making messages

namespace sbas_make {

static std::vector<uint8_t> data_of(const std::vector<uint8_t> &msg)
{
    return std::vector<uint8_t>(msg.begin()+14,msg.begin()+226);
}

static int64_t q(double v,double scale,int bits)
{
    const int64_t lim=((int64_t)1<<(bits-1))-1;
    int64_t r=(int64_t)std::llround(v/scale);
    return std::max(-lim,std::min(lim,r));
}

std::vector<uint8_t> mt1(const std::vector<int> &prns,int iodp)
{
    std::vector<uint8_t> m(250,0);
    for(int p:prns)if((p>=1)&&(p<=210))m[(size_t)(13+p)]=1;
    setbitu(m,224,2,(uint64_t)iodp);
    return data_of(m);
}

std::vector<uint8_t> mt2_5(int iodf,int iodp,const std::vector<double> &prc13,const std::vector<int> &udrei13)
{
    std::vector<uint8_t> m(250,0);
    setbitu(m,14,2,(uint64_t)iodf);
    setbitu(m,16,2,(uint64_t)iodp);
    for(int i=0;i<13;i++)
    {
        setbits(m,18+12*i,12,(i<(int)prc13.size())?q(prc13[i],0.125,12):0);
        setbitu(m,174+4*i,4,(uint64_t)((i<(int)udrei13.size())?udrei13[i]:15));
    }
    return data_of(m);
}

std::vector<uint8_t> mt7(int tlat,int iodp,const std::vector<int> &ai51)
{
    std::vector<uint8_t> m(250,0);
    setbitu(m,14,4,(uint64_t)tlat);
    setbitu(m,18,2,(uint64_t)iodp);
    for(int i=0;(i<51)&&(i<(int)ai51.size());i++)setbitu(m,22+4*i,4,(uint64_t)ai51[i]);
    return data_of(m);
}

std::vector<uint8_t> mt25(const LongTerm lt[4],int iodp)
{
    std::vector<uint8_t> m(250,0);
    for(int h=0;h<2;h++)
    {
        const int p=(h==0)?14:120;
        m[(size_t)p]=0;//velocity code 0
        for(int k=0;k<2;k++)
        {
            const LongTerm &l=lt[2*h+k];
            const int s=p+1+51*k;
            setbitu(m,s,6,(uint64_t)l.entry);
            setbitu(m,s+6,8,(uint64_t)l.iode);
            for(int i=0;i<3;i++)setbits(m,s+14+9*i,9,q(l.dpos[i],0.125,9));
            setbits(m,s+41,10,q(l.daf0,P2_31,10));
        }
        setbitu(m,p+103,2,(uint64_t)iodp);
    }
    return data_of(m);
}

std::vector<uint8_t> mt18(int nbands,int band,int iodi,const std::vector<int> &bits201)
{
    std::vector<uint8_t> m(250,0);
    setbitu(m,14,4,(uint64_t)nbands);
    setbitu(m,18,4,(uint64_t)band);
    setbitu(m,22,2,(uint64_t)iodi);
    for(int i=1;(i<=201)&&(i<=(int)bits201.size());i++)m[(size_t)(23+i)]=(uint8_t)(bits201[(size_t)(i-1)]&1);
    return data_of(m);
}

std::vector<uint8_t> mt26(int band,int block,int iodi,const std::vector<double> &givd15,const std::vector<int> &givei15)
{
    std::vector<uint8_t> m(250,0);
    setbitu(m,14,4,(uint64_t)band);
    setbitu(m,18,4,(uint64_t)block);
    for(int i=0;i<15;i++)
    {
        const double d=(i<(int)givd15.size())?givd15[i]:NAN;
        const uint64_t v=std::isfinite(d)?(uint64_t)std::max(0LL,std::min(510LL,(long long)std::llround(d/0.125))):0x1FF;
        setbitu(m,22+13*i,9,v);
        setbitu(m,22+13*i+9,4,(uint64_t)((i<(int)givei15.size())?givei15[i]:15));
    }
    setbitu(m,217,2,(uint64_t)iodi);
    return data_of(m);
}

}


//---- which SBAS

const char *sbas_system_name(int prn)
{
    switch(prn)
    {
    case 122:case 124:return "SouthPAN";
    case 131:case 133:case 135:case 138:return "WAAS";
    case 121:case 123:case 136:case 150:return "EGNOS";
    case 158:return "UK SBAS";
    case 129:case 137:case 139:return "MSAS";
    case 134:case 142:return "KASS";
    case 127:case 128:case 132:return "GAGAN";
    case 130:case 143:case 144:return "BDSBAS";
    case 125:case 140:case 141:return "SDCM";
    case 145:return "Pak-SBAS";
    case 120:case 147:return "ANGA";
    case 148:return "A-SBAS";
    }
    return "";
}

bool sbas_slot(int prn,double &lon_lo,double &lon_hi)
{
    //(gps.gov's L1 C/A PRN code assignments, January 2026: the orbital slots)
    double lon=NAN;
    switch(prn)
    {
    case 120:case 147://(ASECNA's: anywhere from 20W to 55E)
        lon_lo=-20;
        lon_hi=55;
        return true;
    case 121:lon=-5;break;     //EGNOS, Eutelsat 5WB
    case 122:lon=143.5;break;  //SouthPAN, Inmarsat 4F2
    case 123:lon=31.5;break;   //EGNOS, Astra 5B
    case 124:lon=178;break;    //SouthPAN, Inmarsat 4F1
    case 125:lon=-16;break;    //SDCM, Luch-5B
    case 127:lon=55;break;     //GAGAN, GSAT-8
    case 128:lon=83;break;     //GAGAN, GSAT-10
    case 129:lon=90.5;break;   //MSAS, QZS-6
    case 130:lon=140;break;    //BDSBAS, G1
    case 131:lon=-117;break;   //WAAS, Eutelsat 117 West B
    case 132:lon=93.5;break;   //GAGAN, GSAT-15
    case 133:lon=-129;break;   //WAAS, SES-15
    case 134:lon=91.5;break;   //KASS, MEASAT-3D
    case 135:lon=-125;break;   //WAAS, Intelsat Galaxy 30
    case 136:lon=5;break;      //EGNOS, SES 5
    case 137:lon=127;break;    //MSAS, QZS-3
    case 138:lon=-117;break;   //WAAS, GEO 8
    case 139:lon=-175;break;   //MSAS, QZS-7
    case 140:lon=95;break;     //SDCM, Luch-5V
    case 141:lon=167;break;    //SDCM, Luch-5A
    case 142:lon=116;break;    //KASS, Koreasat 116N
    case 143:lon=110.5;break;  //BDSBAS, G3
    case 144:lon=80;break;     //BDSBAS, G2
    case 145:lon=38.2;break;   //Pak-SBAS, PakSat-MM1
    case 148:lon=-24.8;break;  //A-SBAS, Alcomsat-1
    case 150:lon=13;break;     //EGNOS, Hotbird 13G
    case 158:lon=-53.9;break;  //UK SBAS, Inmarsat 3F5
    default:return false;      //(126 reserved; 146, 149 and 151-157 unallocated)
    }
    lon_lo=lon_hi=lon;
    return true;
}

double geo_elevation(double lat,double lon,double h,double lon_lo,double lon_hi)
{
    const double R=42164.17e3;
    double best=-90;
    const int n=std::max(1,(int)std::ceil((lon_hi-lon_lo)/0.5));
    for(int i=0;i<=n;i++)
    {
        const double L=(lon_lo+(lon_hi-lon_lo)*i/n)*PI/180;
        double az,el,r;
        ecef_to_aer(R*std::cos(L),R*std::sin(L),0,lat,lon,h,az,el,r);
        best=std::max(best,el);
    }
    return best;
}

bool sbas_plausible(int prn,double cn0,bool known,double lat,double lon,double h,bool have_geo,const double geo[3],std::string &why)
{
    why.clear();
    double lo=0,hi=0;
    const bool slot=sbas_slot(prn,lo,hi);
    if(!slot&&!(cn0>=33))
    {
        char b[160];
        snprintf(b,sizeof(b),"gps.gov's list has no satellite on PRN %d, and %.0f dB-Hz is too weak for a new one",prn,cn0);
        why=b;
        return false;
    }
    if(!known)return true;
    double el=NAN;
    if(have_geo)
    {
        double az,r;
        ecef_to_aer(geo[0],geo[1],geo[2],lat,lon,h,az,el,r);
    }
    else if(slot)el=geo_elevation(lat,lon,h,lo,hi);
    if(std::isfinite(el)&&(el<-2))
    {
        auto lon_text=[](double x)
        {
            char b[32];
            snprintf(b,sizeof(b),(std::abs(x-std::round(x))<1e-6)?"%.0f%s":"%.1f%s",std::abs(x),(x<0)?"W":"E");
            return std::string(b);
        };
        const std::string where=have_geo?"where its own messages (MT9) put it":
                                (lo==hi)?"its slot ("+lon_text(lo)+")":"its slot (somewhere from "+lon_text(lo)+" to "+lon_text(hi)+")";
        char b[200];
        snprintf(b,sizeof(b)," is %.0f degrees below the horizon",-el);
        why=where+b;
        return false;
    }
    return true;
}

bool qzss_geo_slot(int prn,double &lon)
{
    switch(prn)
    {
    case 199:lon=127;return true;
    case 200:lon=90.5;return true;
    case 201:lon=-175;return true;
    }
    return false;
}

//(lower case, letters and digits only: "UK SBAS" and "uk-sbas" are both "uksbas")
static std::string sbas_key(const std::string &s)
{
    std::string k;
    for(char c:s)if(std::isalnum((unsigned char)c))k+=(char)std::tolower((unsigned char)c);
    return k;
}

bool sbas_parse_setting(const std::string &s,bool &on,std::vector<int> &prns,std::string &error)
{
    on=true;
    prns.clear();
    error.clear();
    if(s.find_first_not_of(" \t")==std::string::npos)return true;
    const std::string all=sbas_key(s);
    if(all=="auto")return true;
    if(all=="off")
    {
        on=false;
        return true;
    }
    size_t a=0;
    while(a<=s.size())
    {
        size_t b=s.find(',',a);
        if(b==std::string::npos)b=s.size();
        std::string item=s.substr(a,b-a);
        a=b+1;
        const size_t i0=item.find_first_not_of(" \t"),i1=item.find_last_not_of(" \t");
        if(i0==std::string::npos)continue;
        item=item.substr(i0,i1-i0+1);
        //PRNs (spaces between them are fine too)
        if(item.find_first_not_of("0123456789 \t")==std::string::npos)
        {
            std::istringstream is(item);
            std::string number;
            while(is>>number)
            {
                const int v=(number.size()<=3)?std::stoi(number):-1;
                if((v<120)||(v>158))
                {
                    error="--sbas: "+number+" isn't an SBAS satellite's PRN (120..158)";
                    return false;
                }
                prns.push_back(v);
            }
            continue;
        }
        //an SBAS's name: all its satellites
        std::string key=sbas_key(item);
        if(key=="span")key="southpan";
        if(key=="asecna")key="anga";
        bool found=false;
        for(int prn=120;(prn<=158)&&!key.empty();prn++)
            if(sbas_key(sbas_system_name(prn))==key)
            {
                prns.push_back(prn);
                found=true;
            }
        if(!found)
        {
            std::vector<std::string> names;
            for(int prn=120;prn<=158;prn++)
            {
                const std::string n=sbas_system_name(prn);
                if(!n.empty()&&(std::find(names.begin(),names.end(),n)==names.end()))names.push_back(n);
            }
            std::sort(names.begin(),names.end(),[](const std::string &x,const std::string &y){return sbas_key(x)<sbas_key(y);});
            std::string list;
            for(const std::string &n:names)list+=(list.empty()?"":", ")+n;
            error="--sbas: \""+item+"\" isn't auto, off, an SBAS satellite's PRN (120..158) or an SBAS ("+list+")";
            return false;
        }
    }
    if(prns.empty())
    {
        error="--sbas: \""+s+"\" has no SBAS or PRN in it";
        return false;
    }
    std::vector<int> once;
    for(int p:prns)if(std::find(once.begin(),once.end(),p)==once.end())once.push_back(p);
    prns=once;
    return true;
}

//---- EMS lines

std::string sbas_ems_line(int prn,double t_gps,const std::vector<uint8_t> &bits)
{
    const double ts=std::floor(t_gps+0.5);
    const int week=(int)std::floor(ts/604800.0);
    int y,mo,d,h,mi;
    double sec;
    calendar_from_gps_time(week,ts-604800.0*week,y,mo,d,h,mi,sec);
    char head[64];
    snprintf(head,sizeof(head),"%d %02d %02d %02d %02d %02d %02d %d ",prn,y%100,mo,d,h,mi,(int)std::lround(sec),(bits.size()>=14)?(int)getbitu(bits,8,6):0);
    std::string out=head;
    static const char *hx="0123456789ABCDEF";
    for(int n=0;n<64;n++)
    {
        int v=0;
        for(int j=0;j<4;j++)
        {
            const size_t k=(size_t)(4*n+j);
            v=(v<<1)|(((k<250)&&(k<bits.size()))?(bits[k]&1):0);
        }
        out+=hx[v];
    }
    return out;
}

bool sbas_parse_ems_line(const std::string &line,int &prn,double &t_gps,std::vector<uint8_t> &bits)
{
    int y,mo,d,h,mi,type;
    double sec;
    char hex[128];
    if(sscanf(line.c_str(),"%d %d %d %d %d %d %lf %d %127s",&prn,&y,&mo,&d,&h,&mi,&sec,&type,hex)!=9)return false;
    if((prn<120)||(prn>158))return false;
    if(y<100)y+=(y<80)?2000:1900;
    const size_t n=strlen(hex);
    if(n<63)return false;
    bits.assign(250,0);
    for(size_t i=0;i<63;i++)
    {
        const char c=hex[i];
        const int v=((c>='0')&&(c<='9'))?(c-'0'):(((c>='A')&&(c<='F'))?(c-'A'+10):(((c>='a')&&(c<='f'))?(c-'a'+10):-1));
        if(v<0)return false;
        for(int j=0;j<4;j++)
        {
            const size_t k=4*i+(size_t)j;
            if(k<250)bits[k]=(uint8_t)((v>>(3-j))&1);
        }
    }
    int week;
    double tow;
    gps_time_from_calendar(y,mo,d,h,mi,sec,week,tow);
    t_gps=604800.0*week+tow;
    return true;
}

//---- which one to use

int sbas_choose(const std::map<int,SbasCorrections> &corr,const std::vector<SatId> &gps,const EphemerisStore &store,
                int week,double tow,double lat,double lon,int in_use,const std::function<bool(int)> &wanted,bool any_area)
{
    const double t=604800.0*week+tow;
    int best=0,best_prn=0;
    for(const auto &kv:corr)
    {
        if(wanted&&!wanted(kv.first))continue;
        int n=0;
        for(const SatId &id:gps)
        {
            if(id.system!=System::GPS)continue;
            const int iode=kv.second.long_term_iode(id.prn,t);
            double prc,dp[3],dc,v;
            if((iode>=0)&&store.with_iode(id,iode,week,tow)&&kv.second.satellite(id.prn,iode,t,prc,dp,dc,v))n++;
        }
        //(in its service area: its grid covers the receiver. An SBAS that's
        //sent no grid yet (its first minutes) counts if it corrects 6 or more
        //satellites in view, but one whose grid doesn't cover the receiver
        //doesn't, however many: every SBAS's mask has all 32 GPS satellites,
        //and MSAS's corrections at Bangkok (CUUT, 29 November) made its fixes
        //worse)
        double d,v;
        const bool grid=std::isfinite(lat)&&kv.second.iono(t,lat,lon,0,90,d,v);
        const bool has_grid=kv.second.grid_points(t)>0;
        const bool area=grid||(!has_grid&&(n>=6))||any_area;
        if(grid)n+=2;
        const int need=(kv.first==in_use)?3:4;
        if(area&&(n>=need)&&(n>best))
        {
            best=n;
            best_prn=kv.first;
        }
    }
    return best_prn;
}
}
