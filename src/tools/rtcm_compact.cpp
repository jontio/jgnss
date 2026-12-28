//rtcm_compact: a prototype of a compact correction format of our own, for
//links with little bandwidth (LoRa), and the measurements behind
//it. Research only: nothing in
//gnss_receiver uses it.
//
//A base's MSM4 epochs (GPS 1074, Galileo 1094, QZSS 1114, BeiDou 1124; not
//GLONASS, which our reader doesn't decode) are taken back to the integers
//they were sent as (code in 2^-24 ms, phase in 2^-29 ms, lock indicator,
//half cycle flag, C/N0), so the format is lossless and its decoding exact
//and the same on every platform. Each epoch is one packet:
//  - the cells (satellite, signal) as a change from the last epoch's;
//  - each cell's side information as changes (lock, half cycle, C/N0);
//  - one common term an epoch (the receiver clock's part of the phases);
//  - each phase as its residual from a prediction out of its own last
//    epochs: its 2nd or 3rd difference (f2, f3), or observed minus computed
//    from the broadcast ephemeris and the base's 1006 (omc1, omc2: the
//    computed range differenced, in whole units on both ends);
//  - each code from its last one moved on by its phase (carrier aided:
//    code noise only; hatch: from the arc's smoothed code minus phase);
//  - a new or slipped cell absolutely (its phase from its code).
//The residuals are entropy coded (each value: its bit length as a token,
//then the bits under its top one), by: Exp-Golomb (static k a field),
//an adaptive binary range coder (LZMA's, contexts by field, C/N0 and the
//cell's last residual; reset each packet to flat or trained
//probabilities, or carried on), static rANS (tables trained on other
//recordings), and varints for deflate/xz to work on (--dump).
//
//  rtcm_compact eval --test kin1.rtcm --nav kin1_nav3.rnx
//      [--train rtk1.rtcm:rtk1_nav3.rnx ...] [--subset all|l1|sdr]
//      [--pred f2|f3|omc1|omc2] [--code ca|hatch] [--key N] [--refkey]
//      [--code-every K] [--every S] [--dump DIR] [--out-rtcm FILE]
//      [--orig-rtcm FILE] [--quiet]

#include "ephemeris.h"
#include "pvt.h"
#include "rinex_nav.h"
#include "rtcm3.h"
#include "types.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <set>
#include <string>
#include <vector>

using namespace gnss;

namespace {

const double RANGE_MS=SPEED_OF_LIGHT*0.001;
const double U_PH=RANGE_MS/536870912.0;//(2^-29 ms in m)

//---- bits

struct BitR
{
    const std::vector<uint8_t> &b;
    size_t n=0;
    bool bad=false;
    explicit BitR(const std::vector<uint8_t> &b):b(b){}
    uint64_t u(int bits)
    {
        uint64_t v=0;
        for(int i=0;i<bits;i++)
        {
            if(n>=b.size()*8){bad=true;return 0;}
            v=(v<<1)|((b[n>>3]>>(7-(n&7)))&1);
            n++;
        }
        return v;
    }
    int64_t s(int bits)
    {
        const uint64_t v=u(bits);
        if((v>>(bits-1))&1)return (int64_t)v-((int64_t)1<<bits);
        return (int64_t)v;
    }
};
struct BitW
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
    void s(int bits,int64_t v){u(bits,(uint64_t)v&((bits==64)?~0ULL:((1ULL<<bits)-1)));}
};

//---- the base's epochs as integers

struct Cell
{
    bool hasP=false,hasL=false;
    int64_t P=0,F=0;     //code (2^-24 ms), phase (2^-29 ms), rough range included
    int lock=0,half=0,cn=0;
    bool operator==(const Cell &o) const
    {
        return (hasP==o.hasP)&&(hasL==o.hasL)&&(!hasP||(P==o.P))&&(!hasL||(F==o.F))&&(lock==o.lock)&&(half==o.half)&&(cn==o.cn);
    }
};
//(key: system index (0 GPS, 1 Galileo, 2 QZSS, 3 BeiDou), satellite id 1..64, MSM signal 1..32)
inline uint32_t ckey(int sys,int id,int sig){return ((uint32_t)sys<<16)|((uint32_t)id<<8)|(uint32_t)sig;}
inline int ksys(uint32_t k){return (int)(k>>16);}
inline int kid(uint32_t k){return (int)((k>>8)&255);}
inline int ksig(uint32_t k){return (int)(k&255);}
struct Hdr{int station=0,iods=0,res=0,clk=0,ext=0,sm=0,smi=0;};
struct Epoch
{
    int64_t t=0;                       //GPS time of week, ms
    std::map<uint32_t,Cell> cells;
    std::vector<std::vector<uint8_t>> other;//(the frames after it that aren't MSMs: 1006, 1033, ephemerides ...)
    size_t rtcm_bytes=0;               //its MSM frames as sent (all of them, GLONASS's too)
    size_t rtcm_other_bytes=0;
};
const int sys_base[4]={1070,1090,1110,1120};

bool parse_msm4(const std::vector<uint8_t> &m,int &sys,int64_t &t_gps,Hdr &h,std::map<uint32_t,Cell> &out)
{
    BitR b(m);
    const int type=(int)b.u(12);
    sys=-1;
    for(int k=0;k<4;k++)if(type==sys_base[k]+4)sys=k;
    if(sys<0)return false;
    h.station=(int)b.u(12);
    int64_t t=(int64_t)b.u(30);
    b.u(1);
    h.iods=(int)b.u(3);h.res=(int)b.u(7);h.clk=(int)b.u(2);h.ext=(int)b.u(2);h.sm=(int)b.u(1);h.smi=(int)b.u(3);
    if(sys==3)t=(t+14000)%604800000;
    t_gps=t;
    const uint64_t satmask=b.u(64);
    const uint32_t sigmask=(uint32_t)b.u(32);
    std::vector<int> sats,sigs;
    for(int i=1;i<=64;i++)if((satmask>>(64-i))&1)sats.push_back(i);
    for(int i=1;i<=32;i++)if((sigmask>>(32-i))&1)sigs.push_back(i);
    if(sats.size()*sigs.size()>64)return false;
    std::vector<std::pair<int,int>> cl;
    for(size_t i=0;i<sats.size();i++)for(size_t j=0;j<sigs.size();j++)if(b.u(1))cl.push_back({(int)i,(int)j});
    const size_t ns=sats.size(),nc=cl.size();
    std::vector<int> ri(ns),rf(ns);
    for(size_t i=0;i<ns;i++)ri[i]=(int)b.u(8);
    for(size_t i=0;i<ns;i++)rf[i]=(int)b.u(10);
    std::vector<int64_t> pr(nc),ph(nc);
    std::vector<int> lk(nc),hf(nc),cn(nc);
    for(size_t c=0;c<nc;c++)pr[c]=b.s(15);
    for(size_t c=0;c<nc;c++)ph[c]=b.s(22);
    for(size_t c=0;c<nc;c++)lk[c]=(int)b.u(4);
    for(size_t c=0;c<nc;c++)hf[c]=(int)b.u(1);
    for(size_t c=0;c<nc;c++)cn[c]=(int)b.u(6);
    if(b.bad)return false;
    for(size_t c=0;c<nc;c++)
    {
        const int i=cl[c].first;
        Cell x;
        const bool rok=(ri[i]!=255);
        const int64_t rough=(int64_t)ri[i]*1024+rf[i];
        x.hasP=rok&&(pr[c]!=-16384);
        x.hasL=rok&&(ph[c]!=-2097152);
        if(x.hasP)x.P=rough*16384+pr[c];
        if(x.hasL)x.F=rough*524288+ph[c];
        x.lock=lk[c];
        x.half=hf[c];
        x.cn=cn[c];
        out[ckey(sys,sats[i],sigs[(size_t)cl[c].second])]=x;
    }
    return true;
}

struct Stream
{
    std::vector<Epoch> ep;
    std::vector<std::vector<uint8_t>> pre;//(frames before the first epoch)
    Hdr hdr[4];
    bool have_pos=false;
    double xyz[3]={0,0,0};
    long long glonass=0,other_msm=0;
};

bool read_stream(const std::string &name,Stream &s)
{
    FILE *f=fopen(name.c_str(),"rb");
    if(!f){fprintf(stderr,"can't read %s\n",name.c_str());return false;}
    RtcmReader rd;
    uint8_t buf[65536];
    size_t n;
    std::vector<uint8_t> m;
    auto take=[&](const std::vector<uint8_t> &msg)
    {
        const int type=rtcm_type(msg);
        const size_t fb=msg.size()+6;
        int sys;
        int64_t t;
        Hdr h;
        std::map<uint32_t,Cell> cells;
        if(parse_msm4(msg,sys,t,h,cells))
        {
            s.hdr[sys]=h;
            if(s.ep.empty()||(s.ep.back().t!=t))
            {
                s.ep.push_back(Epoch());
                s.ep.back().t=t;
            }
            for(auto &kv:cells)s.ep.back().cells[kv.first]=kv.second;
            s.ep.back().rtcm_bytes+=fb;
            return;
        }
        if((type>=1071)&&(type<=1137))
        {
            //(GLONASS's MSMs, or MSMs other than 4: counted with the epoch's bytes)
            if((type/10)==108)s.glonass++;else s.other_msm++;
            if(!s.ep.empty())s.ep.back().rtcm_bytes+=fb;
            return;
        }
        if(type==1006)
        {
            int st;
            double ah;
            if(rtcm_read_1006(msg,st,s.xyz,ah))s.have_pos=true;
        }
        if(s.ep.empty())s.pre.push_back(msg);
        else
        {
            s.ep.back().other.push_back(msg);
            s.ep.back().rtcm_other_bytes+=fb;
        }
    };
    while((n=fread(buf,1,sizeof(buf),f))>0)
    {
        rd.push(buf,n);
        while(rd.next(m))take(m);
    }
    fclose(f);
    return true;
}

//(the L1 subset: each satellite's one L1-band signal, as an SDR rover uses:
//GPS's and QZSS's C/A, Galileo's E1 (1C, 1X, 1B), BeiDou's B1C (1P, 1X, 1D)
//else its B1I (2I))
int l1_rank(int sys,int sig)
{
    std::string code;
    double fr;
    const System sy=(sys==1)?System::Galileo:((sys==3)?System::BeiDou:System::GPS);
    if(!rtcm_msm_signal(sy,sys==2,sig,code,fr))return -1;
    if(sys==1)return (code=="1C")?0:((code=="1X")?1:((code=="1B")?2:-1));
    if(sys==3)return (code=="1P")?0:((code=="1X")?1:((code=="1D")?2:((code=="2I")?3:-1)));
    return (code=="1C")?0:-1;
}
//(GPS's and QZSS's L1C, apart: 1L, 1X, 1S)
int l1c_rank(int sys,int sig)
{
    if((sys!=0)&&(sys!=2))return -1;
    return (sig==31)?0:((sig==32)?1:((sig==30)?2:-1));
}
//(l1c: GPS's and QZSS's L1C kept beside their C/A, as the SDR rover's RTK
//takes them: the "sdr" subset)
void subset_l1(Stream &s,bool l1c=false)
{
    for(Epoch &e:s.ep)
    {
        std::map<uint32_t,Cell> keep;
        std::map<uint32_t,std::pair<int,uint32_t>> best;//(satellite (and L1C apart): rank, cell)
        for(auto &kv:e.cells)
        {
            int r=l1_rank(ksys(kv.first),ksig(kv.first));
            uint32_t sk=(kv.first>>8)<<1;
            if((r<0)&&l1c&&((r=l1c_rank(ksys(kv.first),ksig(kv.first)))>=0))sk|=1;
            if(r<0)continue;
            auto it=best.find(sk);
            if((it==best.end())||(r<it->second.first))best[sk]={r,kv.first};
        }
        for(auto &kv:best)keep[kv.second.second]=e.cells[kv.second.second];
        e.cells.swap(keep);
    }
}

//---- MSM4 back out of the integers (our own writer: the same integers in,
//the same values out of any reader)

int64_t fdiv(int64_t a,int64_t b){int64_t q=a/b;if(((a%b)!=0)&&((a<0)!=(b<0)))q--;return q;}
int64_t rdiv(int64_t a,int64_t b){return fdiv(2*a+b,2*b);}//(nearest, halves up)

std::vector<std::vector<uint8_t>> write_msm4(const Epoch &e,const Hdr hdr[4],long long &bad)
{
    std::vector<std::vector<uint8_t>> out;
    std::vector<std::vector<uint8_t>> msgs;
    for(int sys=0;sys<4;sys++)
    {
        std::map<int,std::map<int,const Cell*>> sm;
        for(auto &kv:e.cells)if(ksys(kv.first)==sys)sm[kid(kv.first)][ksig(kv.first)]=&kv.second;
        if(sm.empty())continue;
        std::set<int> sigset;
        for(auto &s:sm)for(auto &c:s.second)sigset.insert(c.first);
        std::vector<int> sigs(sigset.begin(),sigset.end());
        std::vector<int> ids;
        for(auto &s:sm)ids.push_back(s.first);
        const size_t per=std::max<size_t>(1,64/sigs.size());
        for(size_t a=0;a<ids.size();a+=per)
        {
            std::vector<int> part(ids.begin()+(long)a,ids.begin()+(long)std::min(ids.size(),a+per));
            //(the signals this part has)
            std::set<int> ps;
            for(int id:part)for(auto &c:sm[id])ps.insert(c.first);
            std::vector<int> psig(ps.begin(),ps.end());
            BitW w;
            const Hdr &h=hdr[sys];
            w.u(12,sys_base[sys]+4);
            w.u(12,h.station);
            int64_t t=e.t;
            if(sys==3)t=(t-14000+604800000)%604800000;
            w.u(30,(uint64_t)t);
            w.u(1,1);//(multiple message: cleared on the epoch's last below)
            w.u(3,h.iods);w.u(7,h.res);w.u(2,h.clk);w.u(2,h.ext);w.u(1,h.sm);w.u(3,h.smi);
            uint64_t smask=0;
            for(int id:part)smask|=1ULL<<(64-id);
            w.u(64,smask);
            uint32_t gmask=0;
            for(int q:psig)gmask|=1U<<(32-q);
            w.u(32,gmask);
            std::vector<const Cell*> cells;
            for(int id:part)for(int q:psig)
            {
                auto it=sm[id].find(q);
                w.u(1,(it!=sm[id].end())?1:0);
                if(it!=sm[id].end())cells.push_back(it->second);
            }
            //(rough range: from the satellite's first code, else its first phase)
            std::vector<int64_t> rough(part.size(),-1);
            size_t ci=0;
            std::vector<size_t> cell_sat;
            for(size_t i=0;i<part.size();i++)
            {
                for(int q:psig)
                {
                    auto it=sm[part[i]].find(q);
                    if(it==sm[part[i]].end())continue;
                    cell_sat.push_back(i);
                    const Cell *c=it->second;
                    if(rough[i]<0&&c->hasP)rough[i]=rdiv(c->P,16384);
                }
                if(rough[i]<0)for(int q:psig)
                {
                    auto it=sm[part[i]].find(q);
                    if((it!=sm[part[i]].end())&&it->second->hasL){rough[i]=rdiv(it->second->F,524288);break;}
                }
                if((rough[i]<0)||(rough[i]>=255*1024))rough[i]=-1;
            }
            (void)ci;
            for(size_t i=0;i<part.size();i++)w.u(8,(rough[i]<0)?255:(uint64_t)(rough[i]>>10));
            for(size_t i=0;i<part.size();i++)w.u(10,(rough[i]<0)?0:(uint64_t)(rough[i]&1023));
            for(size_t j=0;j<cells.size();j++)
            {
                const int64_t r=rough[cell_sat[j]];
                int64_t v=-16384;
                if((r>=0)&&cells[j]->hasP)
                {
                    v=cells[j]->P-r*16384;
                    if((v<-16383)||(v>16383)){v=-16384;bad++;}
                }
                w.s(15,v);
            }
            for(size_t j=0;j<cells.size();j++)
            {
                const int64_t r=rough[cell_sat[j]];
                int64_t v=-2097152;
                if((r>=0)&&cells[j]->hasL)
                {
                    v=cells[j]->F-r*524288;
                    if((v<-2097151)||(v>2097151)){v=-2097152;bad++;}
                }
                w.s(22,v);
            }
            for(const Cell *c:cells)w.u(4,(uint64_t)c->lock);
            for(const Cell *c:cells)w.u(1,(uint64_t)c->half);
            for(const Cell *c:cells)w.u(6,(uint64_t)c->cn);
            msgs.push_back(w.b);
        }
    }
    if(!msgs.empty())msgs.back()[6]&=(uint8_t)~0x02;
    return msgs;
}

//---- coders: a value at a time, encoding or decoding

int bitlen(uint64_t u){int n=0;while(u){n++;u>>=1;}return n;}
inline uint64_t zz(int64_t v){return (v<0)?((uint64_t)(-(v+1))<<1)|1:((uint64_t)v<<1);}
inline int64_t unzz(uint64_t u){return (u&1)?-(int64_t)(u>>1)-1:(int64_t)(u>>1);}

const int NF=20,NC=16,NT=66;
struct Coder
{
    bool dec=false;
    virtual ~Coder(){}
    virtual void start(const std::vector<uint8_t> *in){(void)in;}
    virtual std::vector<uint8_t> finish(){return {};}
    virtual size_t bits_now() const {return 0;}
    virtual void val(int field,int ctx,int64_t &v)=0;
    virtual void raw(int bits,uint64_t &v)=0;
};

//(statistics: each field's values and tokens; no output)
struct StatCoder:Coder
{
    std::map<int,std::map<int64_t,long long>> vals;//(field: value counts)
    long long tok[NF][NC][NT]={};
    long long rawbits=0;
    void val(int field,int ctx,int64_t &v) override
    {
        vals[field][v]++;
        tok[field][ctx][bitlen(zz(v))]++;
    }
    void raw(int bits,uint64_t &v) override {(void)v;rawbits+=bits;}
};

//(Exp-Golomb, order k a field: bits counted)
struct EgCoder:Coder
{
    int k[NF];
    size_t bits=0;
    EgCoder(){for(int i=0;i<NF;i++)k[i]=0;}
    static int eg_bits(uint64_t u,int k)
    {
        const uint64_t x=(u>>k)+1;
        return 2*bitlen(x)-1+k;
    }
    void start(const std::vector<uint8_t> *in) override {(void)in;bits=0;}
    size_t bits_now() const override {return bits;}
    void val(int field,int ctx,int64_t &v) override {(void)ctx;bits+=(size_t)eg_bits(zz(v),k[field]);}
    void raw(int b,uint64_t &v) override {(void)v;bits+=(size_t)b;}
};

//(LZMA's binary range coder: 11 bit probabilities, moved 1/32 each bit)
struct RcCoder:Coder
{
    //encoder
    uint64_t low=0;
    uint32_t range=0xFFFFFFFFu;
    uint8_t cache=0;
    uint64_t cache_size=1;
    std::vector<uint8_t> out;
    //decoder
    const std::vector<uint8_t> *in=nullptr;
    size_t pos=0;
    uint32_t code=0;
    //models: the token's unary bits, and the top mantissa bit, by field, context
    uint16_t pt[NF][NC][NT],pm[NF][NC][NT];
    uint16_t init_t[NF][NC][NT],init_m[NF][NC][NT];
    bool reset_each=true;
    RcCoder()
    {
        for(int a=0;a<NF;a++)for(int b=0;b<NC;b++)for(int c=0;c<NT;c++)init_t[a][b][c]=init_m[a][b][c]=1024;
        load_init();
    }
    void load_init(){memcpy(pt,init_t,sizeof(pt));memcpy(pm,init_m,sizeof(pm));}
    void keep_as_init(){memcpy(init_t,pt,sizeof(pt));memcpy(init_m,pm,sizeof(pm));}
    void shift_low()
    {
        if((uint32_t)low<0xFF000000u||(low>>32)!=0)
        {
            uint8_t temp=cache;
            do
            {
                out.push_back((uint8_t)(temp+(uint8_t)(low>>32)));
                temp=0xFF;
            }while(--cache_size!=0);
            cache=(uint8_t)(low>>24);
        }
        cache_size++;
        low=(low&0x00FFFFFFu)<<8;
    }
    uint8_t next_byte(){return (pos<in->size())?(*in)[pos++]:0;}
    void start(const std::vector<uint8_t> *input) override
    {
        if(reset_each)load_init();
        if(!dec)
        {
            low=0;range=0xFFFFFFFFu;cache=0;cache_size=1;out.clear();
        }
        else
        {
            in=input;pos=0;code=0;range=0xFFFFFFFFu;
            for(int i=0;i<4;i++)code=(code<<8)|next_byte();
        }
    }
    std::vector<uint8_t> finish() override
    {
        if(dec)return {};
        //(the shortest value in the last interval: the most whole zero bytes
        //at its end, which aren't sent, the decoder reading zeros past the end)
        {
            const uint64_t hi=low+range-1;
            for(int j=4;j>=0;j--)
            {
                const uint64_t v=hi&~((1ULL<<(8*j))-1);
                if(v>=low){low=v;break;}
            }
        }
        for(int i=0;i<5;i++)shift_low();
        //(LZMA's first byte is always 0: dropped, and trailing zeros the
        //decoder reads as padding anyway)
        std::vector<uint8_t> o(out.begin()+1,out.end());
        while(!o.empty()&&(o.back()==0))o.pop_back();
        return o;
    }
    size_t bits_now() const override {return 0;}
    int bit(uint16_t &p,int b)
    {
        const uint32_t bound=(range>>11)*p;
        if(!dec)
        {
            if(b==0){range=bound;p+=(2048-p)>>5;}
            else{low+=bound;range-=bound;p-=p>>5;}
            while(range<(1u<<24)){range<<=8;shift_low();}
            return b;
        }
        int r;
        if(code<bound){range=bound;p+=(2048-p)>>5;r=0;}
        else{code-=bound;range-=bound;p-=p>>5;r=1;}
        while(range<(1u<<24)){range<<=8;code=(code<<8)|next_byte();}
        return r;
    }
    int direct(int b)
    {
        range>>=1;
        if(!dec)
        {
            if(b)low+=range;
            while(range<(1u<<24)){range<<=8;shift_low();}
            return b;
        }
        int r=0;
        if(code>=range){code-=range;r=1;}
        while(range<(1u<<24)){range<<=8;code=(code<<8)|next_byte();}
        return r;
    }
    void val(int field,int ctx,int64_t &v) override
    {
        uint64_t u=dec?0:zz(v);
        int tk=dec?0:bitlen(u);
        //(the token: unary)
        int t=0;
        while(true)
        {
            const int b=bit(pt[field][ctx][std::min(t,NT-1)],dec?0:(tk>t));
            if(!b)break;
            t++;
        }
        tk=t;
        if(tk>1)
        {
            //(the top bit under the leading one modelled, the rest direct)
            const int top=bit(pm[field][ctx][tk],dec?0:(int)((u>>(tk-2))&1));
            uint64_t x=((uint64_t)1<<1)|(uint64_t)top;
            for(int i=tk-3;i>=0;i--)x=(x<<1)|(uint64_t)direct(dec?0:(int)((u>>i)&1));
            u=x;
        }
        else u=(uint64_t)tk;
        if(dec)v=unzz(u);
    }
    void raw(int b,uint64_t &v) override
    {
        uint64_t x=0;
        for(int i=b-1;i>=0;i--)x=(x<<1)|(uint64_t)direct(dec?0:(int)((v>>i)&1));
        if(dec)v=x;
    }
};

//(static rANS: the tokens by tables trained on other recordings, 12 bit
//frequencies; the mantissa's bits uniform, 8 at a time. ryg's rans_byte)
struct RansCoder:Coder
{
    static const uint32_t L=1u<<23;
    uint16_t freq[NF][NC][NT],cum[NF][NC][NT+1];
    struct Op{uint32_t start,freq;int scale;};
    std::vector<Op> ops;
    const std::vector<uint8_t> *in=nullptr;
    size_t pos=0;
    uint32_t x=0;
    void train(const StatCoder &s)
    {
        for(int f=0;f<NF;f++)for(int c=0;c<NC;c++)
        {
            //(each token at least 1 of 4096; the rest as counted)
            long long tot=0;
            for(int t=0;t<NT;t++)tot+=s.tok[f][c][t];
            std::vector<double> want(NT);
            int sum=0;
            for(int t=0;t<NT;t++)
            {
                want[t]=(tot>0)?(4096.0-NT)*(double)s.tok[f][c][t]/(double)tot:((4096.0-NT)/NT);
                freq[f][c][t]=(uint16_t)(1+(int)std::floor(want[t]));
                sum+=freq[f][c][t];
            }
            //(the remainder to the most frequent)
            int best=0;
            for(int t=1;t<NT;t++)if(freq[f][c][t]>freq[f][c][best])best=t;
            freq[f][c][best]=(uint16_t)(freq[f][c][best]+(4096-sum));
            cum[f][c][0]=0;
            for(int t=0;t<NT;t++)cum[f][c][t+1]=(uint16_t)(cum[f][c][t]+freq[f][c][t]);
        }
    }
    void start(const std::vector<uint8_t> *input) override
    {
        ops.clear();
        if(dec)
        {
            in=input;pos=0;x=0;
            for(int i=0;i<4;i++)x|=(uint32_t)next()<<(8*i);
        }
    }
    uint8_t next(){return (pos<in->size())?(*in)[pos++]:0;}
    std::vector<uint8_t> finish() override
    {
        if(dec)return {};
        //(encoded last to first, bytes out backwards)
        uint32_t s=L;
        std::vector<uint8_t> rev;
        for(size_t i=ops.size();i-->0;)
        {
            const Op &o=ops[i];
            const uint32_t xmax=((L>>o.scale)<<8)*o.freq;
            while(s>=xmax){rev.push_back((uint8_t)(s&0xff));s>>=8;}
            s=((s/o.freq)<<o.scale)+(s%o.freq)+o.start;
        }
        for(int i=0;i<4;i++)rev.push_back((uint8_t)(s>>(8*(3-i))));
        std::vector<uint8_t> o(rev.rbegin(),rev.rend());
        return o;
    }
    uint32_t get(int scale,const uint16_t *cf,int n,uint32_t &start,uint32_t &fr)
    {
        //(decode one symbol: cf the cumulative frequencies (null: uniform))
        const uint32_t m=x&((1u<<scale)-1);
        uint32_t sym;
        if(cf){sym=0;while((int)sym+1<n&&cf[sym+1]<=m)sym++;start=cf[sym];fr=(uint32_t)(cf[sym+1]-cf[sym]);}
        else{sym=m;start=m;fr=1;}
        x=fr*(x>>scale)+m-start;
        while(x<L)x=(x<<8)|next();
        return sym;
    }
    void val(int field,int ctx,int64_t &v) override
    {
        if(!dec)
        {
            const uint64_t u=zz(v);
            const int tk=bitlen(u);
            ops.push_back({cum[field][ctx][tk],freq[field][ctx][tk],12});
            //(the bits under the leading one, 8 at a time)
            for(int i=tk-1;i>0;)
            {
                const int b=std::min(8,i);
                const uint32_t chunk=(uint32_t)((u>>(i-b))&((1u<<b)-1));
                ops.push_back({chunk,1,b});
                i-=b;
            }
            return;
        }
        uint32_t st,fr;
        const int tk=(int)get(12,cum[field][ctx],NT,st,fr);
        uint64_t u=(tk>0)?1:0;
        for(int i=tk-1;i>0;)
        {
            const int b=std::min(8,i);
            u=(u<<b)|get(b,nullptr,0,st,fr);
            i-=b;
        }
        v=unzz(u);
    }
    void raw(int b,uint64_t &v) override
    {
        if(!dec)
        {
            for(int i=b;i>0;)
            {
                const int k=std::min(8,i);
                ops.push_back({(uint32_t)((v>>(i-k))&((1u<<k)-1)),1,k});
                i-=k;
            }
            return;
        }
        uint32_t st,fr;
        uint64_t r=0;
        for(int i=b;i>0;)
        {
            const int k=std::min(8,i);
            r=(r<<k)|get(k,nullptr,0,st,fr);
            i-=k;
        }
        v=r;
    }
};

//(varints, zigzagged, for deflate and xz to work on)
struct VarCoder:Coder
{
    std::vector<uint8_t> out;
    void start(const std::vector<uint8_t> *in) override {(void)in;out.clear();}
    std::vector<uint8_t> finish() override {return out;}
    void put(uint64_t u){while(u>=128){out.push_back((uint8_t)(u|128));u>>=7;}out.push_back((uint8_t)u);}
    void val(int field,int ctx,int64_t &v) override {(void)field;(void)ctx;put(zz(v));}
    void raw(int b,uint64_t &v) override {(void)b;put(v);}
};

//---- the model

enum Field{F_DT,F_PRES,F_NNEW,F_VALID,F_LOCK,F_LOCKN,F_HALF,F_CN,F_CNN,F_COMMON,F_PH,F_PHABS,F_PHRAW,F_CODE,F_CODESAT,F_CODEPREV,F_CODERAW,F_NONE};
const char *field_name[NF]={"dt","present","new cells","valid","lock","lock (new)","half","C/N0","C/N0 (new)","common","phase","phase abs","phase raw","code","code (sat)","code (prev)","code raw","","",""};

struct Opt
{
    std::string pred="omc1";//f2 f3 omc1 omc2
    std::string code="ca";  //ca hatch
    int key=0;              //a key epoch (no state) every key epochs (0 never)
    bool refkey=false;      //(with key) each epoch from the key's state, not the last epoch's
    int code_every=1;       //code sent every K s (lossy in between)
    int hatch_n=100;
};

struct Hist{int64_t t;int64_t F;int64_t R;bool hasR;};//(R: the computed range in phase units, omc)
struct St
{
    Cell c;
    std::vector<Hist> h;    //(continuous phase history, latest last, at most 3)
    int64_t E=0;int nE=0;   //(hatch: smoothed 32 code - phase)
    int64_t lastP_t=-1;     //(when its code was last sent)
    int mag=0;              //(last phase residual's token)
};

struct Model
{
    Opt opt;
    std::map<uint32_t,St> st;
    int64_t t_prev=-1;
    const EphemerisStore *store=nullptr;
    int week=0;
    double xyz[3]={0,0,0};
    bool have_pos=false;
    //(statistics)
    long long phase_n=0,phase_abs=0,code_skipped=0;

    int cnb(int cn) const {return (cn<35)?0:((cn<42)?1:((cn<48)?2:3));}
    int magb(int m) const {return (m<=2)?0:((m<=5)?1:2);}

    //(the computed range (phase units) of each cell's satellite at t, from the
    //last code sent: the transmission time both ends know)
    std::map<uint32_t,int64_t> ranges(int64_t t,const std::vector<uint32_t> &keys,const std::map<uint32_t,Cell> *now=nullptr)
    {
        //(the transmission time from the cell's last code (st), or (now) this epoch's)
        std::map<uint32_t,int64_t> out;
        if(!store||!have_pos)return out;
        std::vector<PvtObs> po;
        std::vector<uint32_t> pk;
        for(uint32_t k:keys)
        {
            const Cell *cc=nullptr;
            if(now){auto it=now->find(k);if(it!=now->end())cc=&it->second;}
            else{auto it=st.find(k);if(it!=st.end())cc=&it->second.c;}
            if(!cc||!cc->hasP)continue;
            PvtObs p;
            const int s=ksys(k);
            p.sat.system=(s==1)?System::Galileo:((s==3)?System::BeiDou:System::GPS);
            p.sat.prn=kid(k)+((s==2)?192:0);
            const double C=(double)cc->P*(RANGE_MS/16384.0/1024.0);
            p.tsv=t/1000.0-C/SPEED_OF_LIGHT-((s==3)?14.0:0.0);
            if(p.tsv<0)p.tsv+=604800;
            po.push_back(p);
            pk.push_back(k);
        }
        if(po.empty())return out;
        PvtSettings q;
        q.corrections.gps_week=week;
        //(one satellite at a time: pvt_satellites leaves out what it can't use;
        //a satellite's signals share its first cell's (in key order))
        std::map<uint32_t,int64_t> sat_done;
        for(size_t i=0;i<po.size();i++)
        {
            auto sd=sat_done.find(pk[i]>>8);
            if(sd!=sat_done.end()){if(sd->second!=INT64_MIN)out[pk[i]]=sd->second;continue;}
            sat_done[pk[i]>>8]=INT64_MIN;
            std::vector<PvtObs> one(1,po[i]);
            std::vector<PvtSat> sv=pvt_satellites(one,t/1000.0,*store,q);
            if(sv.empty())continue;
            const PvtSat &s=sv[0];
            const double dts=s.rho-SPEED_OF_LIGHT*(t/1000.0-po[i].tsv);//(c x the satellite clock's offset)
            double S[3],V[3];
            pvt_rotated(s,xyz,true,S,V);
            const double g=std::sqrt((S[0]-xyz[0])*(S[0]-xyz[0])+(S[1]-xyz[1])*(S[1]-xyz[1])+(S[2]-xyz[2])*(S[2]-xyz[2]));
            out[pk[i]]=std::llround((g-dts)/U_PH);
            sat_done[pk[i]>>8]=out[pk[i]];
        }
        return out;
    }

    //one epoch through the coder: e in (encoding) or out (decoding); key: a
    //key epoch. e's cells are the values as the decoder will have them (the
    //encoder's changed where it's lossy)
    void epoch(Coder &cd,Epoch &e,bool key)
    {
        const bool dec=cd.dec;
        if(key){st.clear();t_prev=-1;}
        //(time)
        {
            int64_t v=(t_prev<0)?(int64_t)(e.t/1000):((e.t-t_prev)/1000-1);
            cd.val(F_DT,(t_prev<0)?1:0,v);
            if(dec)e.t=(t_prev<0)?v*1000:t_prev+(v+1)*1000;
        }
        const int64_t dt=(t_prev<0)?0:(e.t-t_prev);
        //(the cells: the last epoch's still here, then the new ones)
        std::vector<uint32_t> keys;
        for(auto &kv:st)
        {
            int64_t p=dec?0:(e.cells.count(kv.first)?1:0);
            cd.val(F_PRES,0,p);
            if(p)keys.push_back(kv.first);
        }
        {
            std::vector<uint32_t> nk;
            if(!dec)for(auto &kv:e.cells)if(!st.count(kv.first))nk.push_back(kv.first);
            int64_t n=(int64_t)nk.size();
            cd.val(F_NNEW,0,n);
            for(int64_t i=0;i<n;i++)
            {
                uint64_t k=dec?0:(uint64_t)((ksys(nk[(size_t)i])<<11)|((kid(nk[(size_t)i])-1)<<5)|(ksig(nk[(size_t)i])-1));
                cd.raw(13,k);
                if(dec)nk.push_back(ckey((int)(k>>11),(int)((k>>5)&63)+1,(int)(k&31)+1));
            }
            for(uint32_t k:nk)keys.push_back(k);
            std::sort(keys.begin(),keys.end());
        }
        //(each cell's side information)
        std::map<uint32_t,bool> cont;//(its phase continues: predicted)
        for(uint32_t k:keys)
        {
            Cell &c=e.cells[k];
            auto it=st.find(k);
            const bool old=(it!=st.end());
            const Cell *pc=old?&it->second.c:nullptr;
            int64_t vp=dec?0:((c.hasP?2:0)|(c.hasL?1:0));
            int64_t pv=old?((pc->hasP?2:0)|(pc->hasL?1:0)):3;
            int64_t x=vp^pv;
            cd.val(F_VALID,old?0:1,x);
            if(dec){vp=x^pv;c.hasP=(vp&2)!=0;c.hasL=(vp&1)!=0;}
            if(old)
            {
                int64_t d=c.lock-pc->lock;
                cd.val(F_LOCK,std::min(pc->lock,15),d);
                if(dec)c.lock=pc->lock+(int)d;
                int64_t hx=c.half^pc->half;
                cd.val(F_HALF,0,hx);
                if(dec)c.half=pc->half^(int)hx;
                int64_t dc=c.cn-pc->cn;
                cd.val(F_CN,cnb(pc->cn),dc);
                if(dec)c.cn=pc->cn+(int)dc;
            }
            else
            {
                int64_t l=c.lock,h=c.half,n=c.cn;
                cd.val(F_LOCKN,0,l);
                cd.val(F_HALF,1,h);
                cd.val(F_CNN,0,n);
                if(dec){c.lock=(int)l;c.half=(int)h;c.cn=(int)n;}
            }
            //(its phase continues: here last epoch with one, the lock not gone down)
            cont[k]=old&&pc->hasL&&c.hasL&&(c.lock>=pc->lock)&&!it->second.h.empty()&&(it->second.h.back().t==t_prev);
        }
        //(the computed ranges: omc)
        const bool omc=(opt.pred=="omc1")||(opt.pred=="omc2");
        std::map<uint32_t,int64_t> R;
        if(omc)R=ranges(e.t,keys);
        //(each continuing phase's prediction)
        std::map<uint32_t,int64_t> pred;
        for(uint32_t k:keys)
        {
            if(!cont[k])continue;
            const St &s=st[k];
            const std::vector<Hist> &h=s.h;
            const size_t n=h.size();
            auto uniform=[&](size_t m)->bool
            {
                //(the last m epochs dt apart, up to now)
                if(n<m)return false;
                int64_t tt=e.t;
                for(size_t i=0;i<m;i++){if(h[n-1-i].t!=tt-dt)return false;tt-=dt;}
                return true;
            };
            int64_t p;
            auto rk=R.find(k);
            const bool have_r=omc&&(rk!=R.end())&&h.back().hasR;
            if(have_r)
            {
                //(observed less computed: its last, or its last two's line)
                const int64_t G1=h[n-1].F-h[n-1].R;
                int64_t G=G1;
                if((opt.pred=="omc2")&&uniform(2)&&h[n-2].hasR)G=2*G1-(h[n-2].F-h[n-2].R);
                p=G+rk->second;
            }
            else if(((opt.pred=="f3")||omc)&&uniform(3))p=3*h[n-1].F-3*h[n-2].F+h[n-3].F;
            else if(uniform(2))p=2*h[n-1].F-h[n-2].F;
            else continue;//(one epoch of history and no computed range: from its code, as a new arc)
            pred[k]=p;
        }
        //(the common term: the median residual)
        int64_t common=0;
        if(!dec)
        {
            std::vector<int64_t> r;
            for(auto &kv:pred)r.push_back(e.cells[kv.first].F-kv.second);
            if(!r.empty())
            {
                std::nth_element(r.begin(),r.begin()+(long)(r.size()/2),r.end());
                common=r[r.size()/2];
            }
        }
        cd.val(F_COMMON,0,common);
        //(phases)
        std::map<uint32_t,int> mag_now;
        for(uint32_t k:keys)
        {
            Cell &c=e.cells[k];
            if(!c.hasL)continue;
            auto pk=pred.find(k);
            if(pk!=pred.end())
            {
                const St &s=st[k];
                int64_t r=dec?0:(c.F-pk->second-common);
                cd.val(F_PH,cnb(c.cn)*3+magb(s.mag),r);
                if(dec)c.F=pk->second+common+r;
                mag_now[k]=bitlen(zz(r));
                phase_n++;
            }
            else
            {
                //(from its code (sent below: its code first then, so the
                //decoder has it), else raw)
                phase_abs++;
            }
        }
        //(codes)
        const bool code_due=(opt.code_every<=1)||((e.t/1000)%opt.code_every==0);
        std::map<int,int64_t> sat_code;//(satellite: a code this epoch)
        for(uint32_t k:keys)
        {
            Cell &c=e.cells[k];
            auto it=st.find(k);
            const bool old=(it!=st.end());
            const int sk=(int)(k>>8);
            if(c.hasP)
            {
                const bool ca=pred.count(k)&&it->second.c.hasP;
                if(ca)
                {
                    const St &s=it->second;
                    int64_t p;
                    if((opt.code=="hatch")&&(s.nE>0))p=rdiv(c.F+s.E,32);
                    else p=s.c.P+rdiv(c.F-s.c.F,32);
                    if(!code_due)
                    {
                        //(not sent: rebuilt from the phase, both ends)
                        c.P=p;
                        code_skipped++;
                    }
                    else
                    {
                        int64_t r=dec?0:(c.P-p);
                        cd.val(F_CODE,cnb(c.cn),r);
                        if(dec)c.P=p+r;
                    }
                }
                else if(sat_code.count(sk))
                {
                    int64_t r=dec?0:(c.P-sat_code[sk]);
                    cd.val(F_CODESAT,0,r);
                    if(dec)c.P=sat_code[sk]+r;
                }
                else if(old&&it->second.c.hasP&&(t_prev>=0))
                {
                    int64_t r=dec?0:(c.P-it->second.c.P);
                    cd.val(F_CODEPREV,0,r);
                    if(dec)c.P=it->second.c.P+r;
                }
                else
                {
                    uint64_t r=dec?0:(uint64_t)c.P;
                    cd.raw(32,r);
                    if(dec)c.P=(int64_t)r;
                }
                sat_code[sk]=c.P;
            }
            if(c.hasL&&!pred.count(k))
            {
                if(c.hasP)
                {
                    int64_t r=dec?0:(c.F-32*c.P);
                    cd.val(F_PHABS,0,r);
                    if(dec)c.F=32*c.P+r;
                }
                else
                {
                    uint64_t r=dec?0:(uint64_t)c.F;
                    cd.raw(38,r);
                    if(dec)c.F=(int64_t)r;
                }
            }
        }
        //(the state: from this epoch, or (refkey) only at keys)
        if(!opt.refkey||key)
        {
            if(omc)
            {
                //(a history point without a computed range: from this epoch's own code)
                std::vector<uint32_t> miss;
                for(uint32_t k:keys)if(!R.count(k)&&e.cells[k].hasL)miss.push_back(k);
                if(!miss.empty())for(auto &kv:ranges(e.t,miss,&e.cells))R[kv.first]=kv.second;
            }
            std::map<uint32_t,St> ns;
            for(uint32_t k:keys)
            {
                const Cell &c=e.cells[k];
                St s;
                auto it=st.find(k);
                if(it!=st.end())s=it->second;
                if(!cont[k])s.h.clear();
                s.c=c;
                if(c.hasL)
                {
                    auto rk=R.find(k);
                    s.h.push_back({e.t,c.F,(rk!=R.end())?rk->second:0,rk!=R.end()});
                    if(s.h.size()>3)s.h.erase(s.h.begin());
                }
                else s.h.clear();
                s.mag=mag_now.count(k)?mag_now[k]:0;
                if(c.hasP&&c.hasL)
                {
                    const int64_t x=32*c.P-c.F;
                    if(!cont[k]||(s.nE==0)){s.E=x;s.nE=1;}
                    else
                    {
                        s.nE=std::min(s.nE+1,opt.hatch_n);
                        s.E+=rdiv(x-s.E,s.nE);
                    }
                }
                else s.nE=0;
                ns[k]=s;
            }
            st.swap(ns);
            t_prev=e.t;
        }
    }
};

struct Result
{
    std::string name;
    std::vector<size_t> bytes;//(each epoch's packet)
    double enc_us=0,dec_us=0;
    long long mismatch=-1;
};

double mean_bytes(const std::vector<size_t> &b){double s=0;for(size_t x:b)s+=x;return b.empty()?0:s/b.size();}
size_t max_bytes(const std::vector<size_t> &b){size_t m=0;for(size_t x:b)m=std::max(m,x);return m;}

bool load(const std::string &rtcm,const std::string &nav,Stream &s,EphemerisStore &store,const std::string &subset,int every)
{
    if(!read_stream(rtcm,s))return false;
    std::string err;
    if(!nav.empty()&&!read_rinex_nav(nav,store,err)){fprintf(stderr,"%s: %s\n",nav.c_str(),err.c_str());return false;}
    if(subset=="l1")subset_l1(s);
    if(subset=="sdr")subset_l1(s,true);
    if(every>1)
    {
        std::vector<Epoch> k;
        for(Epoch &e:s.ep)if(((e.t/1000)%every)==0)k.push_back(e);
        s.ep.swap(k);
    }
    return true;
}

void setup(Model &m,const Opt &o,const Stream &s,const EphemerisStore &store)
{
    m=Model();
    m.opt=o;
    m.store=&store;
    m.week=store.most_common_week();
    m.have_pos=s.have_pos;
    for(int j=0;j<3;j++)m.xyz[j]=s.xyz[j];
}
bool is_key(const Opt &o,size_t i){return (o.key>0)&&((i%(size_t)o.key)==0);}

}

int main(int argc,char **argv)
{
    if((argc<2)||(std::string(argv[1])!="eval"))
    {
        fprintf(stderr,"usage: rtcm_compact eval --test F.rtcm --nav F.rnx [--train F.rtcm:F.rnx ...] [--subset all|l1|sdr] [--pred f2|f3|omc1|omc2] [--code ca|hatch] [--key N] [--refkey] [--code-every K] [--every S] [--dump DIR] [--out-rtcm F] [--orig-rtcm F]\n");
        return 1;
    }
    std::string test,nav,subset="all",dump,out_rtcm,orig_rtcm;
    std::vector<std::pair<std::string,std::string>> train;
    Opt opt;
    int every=1;
    bool quiet=false;
    for(int i=2;i<argc;i++)
    {
        const std::string a=argv[i];
        auto next=[&]()->std::string{if(i+1>=argc){fprintf(stderr,"%s needs a value\n",a.c_str());exit(1);}return argv[++i];};
        if(a=="--test")test=next();
        else if(a=="--nav")nav=next();
        else if(a=="--train"){const std::string v=next();const size_t c=v.find(':');train.push_back({v.substr(0,c),(c==std::string::npos)?"":v.substr(c+1)});}
        else if(a=="--subset")subset=next();
        else if(a=="--pred")opt.pred=next();
        else if(a=="--code")opt.code=next();
        else if(a=="--key")opt.key=atoi(next().c_str());
        else if(a=="--refkey")opt.refkey=true;
        else if(a=="--code-every")opt.code_every=atoi(next().c_str());
        else if(a=="--every")every=atoi(next().c_str());
        else if(a=="--dump")dump=next();
        else if(a=="--out-rtcm")out_rtcm=next();
        else if(a=="--orig-rtcm")orig_rtcm=next();
        else if(a=="--quiet")quiet=true;
        else{fprintf(stderr,"unknown option %s\n",a.c_str());return 1;}
    }
    //---- training: the token statistics and the range coder's probabilities
    //at the end, from the other recordings
    StatCoder tstat;
    RcCoder rc_tr;
    rc_tr.reset_each=false;
    for(auto &tr:train)
    {
        Stream s;
        EphemerisStore st;
        if(!load(tr.first,tr.second,s,st,subset,every))return 1;
        Model m1,m2;
        setup(m1,opt,s,st);
        setup(m2,opt,s,st);
        for(size_t i=0;i<s.ep.size();i++)
        {
            Epoch a=s.ep[i],b=s.ep[i];
            m1.epoch(tstat,a,is_key(opt,i));
            rc_tr.start(nullptr);
            m2.epoch(rc_tr,b,is_key(opt,i));
            rc_tr.finish();
        }
    }
    //---- the test recording
    Stream s;
    EphemerisStore store;
    if(!load(test,nav,s,store,subset,every))return 1;
    const size_t ne=s.ep.size();
    double span=(ne>1)?(double)(s.ep.back().t-s.ep.front().t)/1000.0+every:1;
    if(!quiet)printf("%s: %zu epochs over %.0f s (subset %s, every %d s); GLONASS MSMs %lld (left out), other MSMs %lld; base position %s\n",
                     test.c_str(),ne,span,subset.c_str(),every,s.glonass,s.other_msm,s.have_pos?"from 1006":"none");
    //(the epochs as the encoder will leave them: the original, or lossy's)
    std::vector<Epoch> ref=s.ep;
    {
        //(what the cells are)
        double cells=0,withL=0;
        for(Epoch &e:s.ep){cells+=e.cells.size();for(auto &kv:e.cells)if(kv.second.hasL)withL++;}
        if(!quiet)printf("cells an epoch %.1f (%.1f with phase)\n",cells/ne,withL/ne);
    }
    //(plain RTCM: an epoch's MSM4 frames as LINZ sent them, and with what
    //else came with it; and our own MSM4 of the subset)
    std::vector<size_t> rtcm_msm,rtcm_all,rtcm_ours;
    long long bad=0;
    for(Epoch &e:s.ep)
    {
        rtcm_msm.push_back(e.rtcm_bytes);
        rtcm_all.push_back(e.rtcm_bytes+e.rtcm_other_bytes);
        size_t b=0;
        for(auto &m:write_msm4(e,s.hdr,bad))b+=m.size()+6;
        rtcm_ours.push_back(b);
    }
    //---- statistics of the residuals
    StatCoder stat;
    {
        Model m;
        setup(m,opt,s,store);
        for(size_t i=0;i<ne;i++){Epoch e=s.ep[i];m.epoch(stat,e,is_key(opt,i));ref[i]=e;}
        if(opt.code_every>1)
        {
            //(the codes rebuilt from the phase against the real ones, m)
            double n=0,s2=0,mx=0;
            for(size_t i=0;i<ne;i++)for(auto &kv:s.ep[i].cells)
            {
                const Cell &a=kv.second,&b=ref[i].cells[kv.first];
                if(!a.hasP||!b.hasP||(a.P==b.P))continue;
                const double d=(double)(b.P-a.P)*RANGE_MS/16384.0/1024.0;
                n++;s2+=d*d;mx=std::max(mx,std::abs(d));
            }
            printf("codes rebuilt from the phase (code every %d s): %.0f, rms %.3f m, worst %.3f m\n",opt.code_every,n,n?std::sqrt(s2/n):0.0,mx);
        }
        if(!quiet)
        {
            printf("\nresiduals (kin1): field, count, sd, entropy (bits a value, empirical), mean Exp-Golomb bits at its best k\n");
            for(auto &fv:stat.vals)
            {
                double n=0,s1=0,s2=0,H=0;
                for(auto &kv:fv.second){n+=kv.second;s1+=kv.second*(double)kv.first;s2+=kv.second*(double)kv.first*(double)kv.first;}
                for(auto &kv:fv.second){const double p=kv.second/n;H-=p*std::log2(p);}
                const double mean=s1/n,sd=std::sqrt(std::max(0.0,s2/n-mean*mean));
                double bestb=1e30;int bk=0;
                for(int k=0;k<40;k++)
                {
                    double b=0;
                    for(auto &kv:fv.second)b+=kv.second*EgCoder::eg_bits(zz(kv.first),k);
                    if(b<bestb){bestb=b;bk=k;}
                }
                //(|value| at 50, 95, 99.9% and the most)
                std::map<int64_t,long long> av;
                for(auto &kv:fv.second)av[std::llabs(kv.first)]+=kv.second;
                double q[3]={0.5,0.95,0.999};
                int64_t qv[3]={0,0,0};
                for(int j=0;j<3;j++){double c=0;for(auto &kv:av){c+=kv.second;if(c>=q[j]*n){qv[j]=kv.first;break;}}}
                printf("  %-12s %8.0f  sd %10.2f |v| 50%% %lld 95%% %lld 99.9%% %lld max %lld  H %5.2f  EG(k=%d) %5.2f  (%.1f an epoch)\n",field_name[fv.first],n,sd,
                       (long long)qv[0],(long long)qv[1],(long long)qv[2],(long long)av.rbegin()->first,H,bk,bestb/n,n/ne);
            }
        }
    }
    std::vector<Result> res;
    //---- Exp-Golomb (k a field from the training, else from kin1's own: said)
    {
        EgCoder eg;
        const StatCoder &src=train.empty()?stat:tstat;
        for(int f=0;f<NF;f++)
        {
            double bestb=1e300;
            for(int k=0;k<40;k++)
            {
                double b=0;
                for(int c=0;c<NC;c++)for(int t=0;t<NT;t++)
                {
                    //(a token's typical value: the middle of its range)
                    const long long n=src.tok[f][c][t];
                    if(!n)continue;
                    const uint64_t u=(t==0)?0:((t==1)?1:((uint64_t)3<<(t-2)));
                    b+=n*EgCoder::eg_bits(u,k);
                }
                if(b<bestb){bestb=b;eg.k[f]=k;}
            }
        }
        Model m;
        setup(m,opt,s,store);
        Result r;
        r.name="Exp-Golomb (static k)";
        for(size_t i=0;i<ne;i++)
        {
            Epoch e=s.ep[i];
            eg.start(nullptr);
            m.epoch(eg,e,is_key(opt,i));
            r.bytes.push_back((eg.bits+7)/8);
        }
        res.push_back(r);
    }
    //---- the range coder, rANS: encoded, decoded, checked
    auto run=[&](Coder &enc,Coder &dec,const std::string &name)
    {
        Result r;
        r.name=name;
        Model me,md;
        setup(me,opt,s,store);
        setup(md,opt,s,store);
        std::vector<std::vector<uint8_t>> pk(ne);
        auto t0=std::chrono::steady_clock::now();
        for(size_t i=0;i<ne;i++)
        {
            Epoch e=s.ep[i];
            enc.dec=false;
            enc.start(nullptr);
            me.epoch(enc,e,is_key(opt,i));
            pk[i]=enc.finish();
            r.bytes.push_back(pk[i].size());
        }
        auto t1=std::chrono::steady_clock::now();
        std::vector<Epoch> out(ne);
        for(size_t i=0;i<ne;i++)
        {
            dec.dec=true;
            dec.start(&pk[i]);
            out[i].t=0;
            md.epoch(dec,out[i],is_key(opt,i));
        }
        auto t2=std::chrono::steady_clock::now();
        r.enc_us=std::chrono::duration<double,std::micro>(t1-t0).count()/ne;
        r.dec_us=std::chrono::duration<double,std::micro>(t2-t1).count()/ne;
        long long mm=0;
        for(size_t i=0;i<ne;i++)
        {
            if(out[i].t!=ref[i].t)mm++;
            if(out[i].cells.size()!=ref[i].cells.size()){mm++;continue;}
            for(auto &kv:ref[i].cells)
            {
                auto it=out[i].cells.find(kv.first);
                if((it==out[i].cells.end())||!(it->second==kv.second))mm++;
            }
        }
        r.mismatch=mm;
        res.push_back(r);
        return out;
    };
    std::vector<Epoch> decoded;
    {
        RcCoder e,d;
        e.reset_each=d.reset_each=true;
        decoded=run(e,d,"range coder, flat, reset each packet");
    }
    if(!train.empty())
    {
        RcCoder e,d;
        memcpy(e.init_t,rc_tr.pt,sizeof(e.init_t));memcpy(e.init_m,rc_tr.pm,sizeof(e.init_m));
        memcpy(d.init_t,rc_tr.pt,sizeof(d.init_t));memcpy(d.init_m,rc_tr.pm,sizeof(d.init_m));
        e.reset_each=d.reset_each=true;
        e.load_init();d.load_init();
        run(e,d,"range coder, trained, reset each packet");
    }
    {
        RcCoder e,d;
        e.reset_each=d.reset_each=false;
        run(e,d,"range coder, carried on (no loss)");
    }
    if(!train.empty())
    {
        RansCoder e,d;
        e.train(tstat);
        d.train(tstat);
        run(e,d,"rANS, static tables (trained)");
    }
    //(varints: for deflate and xz, --dump)
    {
        VarCoder vc;
        Model m;
        setup(m,opt,s,store);
        Result r;
        r.name="varints (bytes, before deflate/xz)";
        std::vector<std::vector<uint8_t>> pk;
        for(size_t i=0;i<ne;i++)
        {
            Epoch e=s.ep[i];
            vc.start(nullptr);
            m.epoch(vc,e,is_key(opt,i));
            pk.push_back(vc.finish());
            r.bytes.push_back(pk.back().size());
        }
        res.push_back(r);
        if(!dump.empty())
        {
            //(length-prefixed records: the varints, LINZ's MSM frames of the epoch)
            FILE *f=fopen((dump+"/varint.rec").c_str(),"wb");
            FILE *g=fopen((dump+"/rtcm_msm.rec").c_str(),"wb");
            FILE *h=fopen((dump+"/rtcm_ours.rec").c_str(),"wb");
            long long b2=0;
            for(size_t i=0;i<ne;i++)
            {
                uint32_t n=(uint32_t)pk[i].size();
                fwrite(&n,4,1,f);fwrite(pk[i].data(),1,n,f);
                std::vector<uint8_t> all;
                for(auto &m2:write_msm4(s.ep[i],s.hdr,b2)){auto fr=rtcm_frame(m2);all.insert(all.end(),fr.begin(),fr.end());}
                n=(uint32_t)all.size();
                fwrite(&n,4,1,h);fwrite(all.data(),1,n,h);
                (void)g;
            }
            fclose(f);fclose(h);fclose(g);
        }
    }
    //---- the table
    printf("\n%-42s %8s %8s %6s %9s %9s %9s\n","coder","B/epoch","B/s","max B","enc us","dec us","mismatch");
    auto row=[&](const std::string &n,const std::vector<size_t> &b,double eu,double du,long long mm)
    {
        printf("%-42s %8.1f %8.1f %6zu %9.1f %9.1f %9s\n",n.c_str(),mean_bytes(b),mean_bytes(b)*ne/span,max_bytes(b),eu,du,(mm<0)?"-":std::to_string(mm).c_str());
    };
    if(subset=="all")row("RTCM MSM4 as sent (all MSMs, GLONASS too)",rtcm_msm,0,0,-1);
    if(subset=="all")row("RTCM as sent (MSMs + 1006/1033/eph/1013/1230)",rtcm_all,0,0,-1);
    row("RTCM MSM4 of these cells (ours)",rtcm_ours,0,0,-1);
    for(Result &r:res)row(r.name,r.bytes,r.enc_us,r.dec_us,r.mismatch);
    printf("(MSM4 cells out of range on writing: %lld)\n",bad);
    //(packets over LoRa's 255 bytes, and with keys: a key's size against the
    //rest, and what's decodable at a packet loss: chained, an epoch needs
    //every packet since its key; refkey, its key and itself)
    for(Result &r:res)
    {
        size_t over=0;
        for(size_t x:r.bytes)if(x>255)over++;
        double kb=0,db=0;
        size_t kn=0,dn=0;
        for(size_t i=0;i<r.bytes.size();i++)
        {
            if(is_key(opt,i)){kb+=r.bytes[i];kn++;}
            else{db+=r.bytes[i];dn++;}
        }
        printf("  %-42s packets over 255 B: %zu of %zu; keys %.1f B (%zu), others %.1f B (%zu)\n",r.name.c_str(),over,r.bytes.size(),kn?kb/kn:0.0,kn,dn?db/dn:0.0,dn);
    }
    if(opt.key>0)
    {
        printf("decodable at a packet loss p (key every %d, %s):",opt.key,opt.refkey?"each from its key":"chained");
        for(double p:{0.01,0.05,0.10,0.20})
        {
            double f=0;
            for(int j=0;j<opt.key;j++)f+=opt.refkey?((j==0)?(1-p):(1-p)*(1-p)):std::pow(1-p,j+1);
            printf("  p %.0f%%: %.1f%%",100*p,100*f/opt.key);
        }
        printf("\n");
    }
    //---- RTCM out: the decoded epochs, and the original's own (no compaction)
    auto write_rtcm=[&](const std::string &name,const std::vector<Epoch> &eps)
    {
        FILE *f=fopen(name.c_str(),"wb");
        if(!f)return;
        for(auto &m2:s.pre){auto fr=rtcm_frame(m2);fwrite(fr.data(),1,fr.size(),f);}
        long long b2=0;
        for(size_t i=0;i<ne;i++)
        {
            for(auto &m2:write_msm4(eps[i],s.hdr,b2)){auto fr=rtcm_frame(m2);fwrite(fr.data(),1,fr.size(),f);}
            for(auto &m2:s.ep[i].other){auto fr=rtcm_frame(m2);fwrite(fr.data(),1,fr.size(),f);}
        }
        fclose(f);
        printf("wrote %s (%lld cells out of MSM4's range)\n",name.c_str(),b2);
    };
    if(!out_rtcm.empty())write_rtcm(out_rtcm,decoded);
    if(!orig_rtcm.empty())write_rtcm(orig_rtcm,s.ep);
    return 0;
}
