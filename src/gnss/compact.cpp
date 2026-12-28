#include "compact.h"
#include "rtcm3.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <random>
#include <set>

//The format (version 1) is in gui/COMPACT.md. In brief, a packet's body is
//one byte (the coder's table id, 2 bits, and a sequence number, 6 bits),
//then a range coded payload:
//  has an epoch part (flag)
//  [its header: MSM7 or not, the stream's tag, the roster's generation,
//   the epoch's time, the time since the epoch before]
//  the slow lane's fragments (objects: the configuration, the roster, the
//  base's other RTCM messages)
//  [the epoch part: which part of the epoch (by roster satellites), the
//   roster's change if it's just changed, the common term, then each
//   roster satellite in the part: there or not, refreshed or not, its
//   cells, each cell's values as residuals]
//Every choice the encoder makes (how each value is predicted) is said in
//the packet, so a packet always parses; whether a cell's values can be
//rebuilt depends on the decoder having its history at the times the
//packet names, which it checks.

namespace gnss {

namespace {

const uint8_t SYNC=0xC3;

//---- bits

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
    void s(int bits,int64_t v){u(bits,(uint64_t)v&((bits>=64)?~0ULL:((1ULL<<bits)-1)));}
};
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
        if((bits<64)&&((v>>(bits-1))&1))return (int64_t)v-((int64_t)1<<bits);
        return (int64_t)v;
    }
};

int64_t fdiv(int64_t a,int64_t b){int64_t q=a/b;if(((a%b)!=0)&&((a<0)!=(b<0)))q--;return q;}
int64_t rdiv(int64_t a,int64_t b){return fdiv(2*a+b,2*b);}//(nearest, halves up; b>0)

const int sys_base[4]={1070,1090,1110,1120};
const int64_t WEEK_MS=604800000;

//(units: code's per 1/1024 ms of rough range, phase's, and phase per code unit)
inline int kP(bool m7){return m7?19:14;}
inline int kF(bool m7){return m7?21:19;}
inline int64_t kFP(bool m7){return m7?4:32;}

//MSM7's lock time indicator (DF407), integers only
int64_t lock10_ms_i(int i)
{
    if(i<64)return i;
    if(i>=704)return 67108864;
    const int k=(i-64)/32;
    return ((int64_t)2<<k)*i-64*((int64_t)1<<k)*(1+k);
}
int lock10_i(int64_t ms)
{
    if(ms<0)return 0;
    if(ms<64)return (int)ms;
    int64_t lo=64,step=2;
    int base=64;
    for(int k=0;k<20;k++)
    {
        if(ms<2*lo)return base+(int)((ms-lo)/step);
        lo*=2;
        base+=32;
        step*=2;
    }
    return 704;
}

//a cell's signal class for its phase residual's context: GPS/QZSS L1, Galileo
//E1, BeiDou B1, the L5 band, other
int sig_class(int sys,int sig)
{
    std::string code;
    double f;
    const System s=(sys==1)?System::Galileo:((sys==3)?System::BeiDou:System::GPS);
    if(!rtcm_msm_signal(s,sys==2,sig,code,f)||code.empty())return 4;
    const char b=code[0];
    if(b=='5')return 3;
    if(sys==1)return (b=='1')?1:4;
    if(sys==3)return ((b=='1')||(b=='2'))?2:4;
    return (b=='1')?0:4;
}
int sig_band(int sys,int sig)
{
    std::string code;
    double f;
    const System s=(sys==1)?System::Galileo:((sys==3)?System::BeiDou:System::GPS);
    if(!rtcm_msm_signal(s,sys==2,sig,code,f)||code.empty())return 0;
    return code[0];
}

uint16_t crc16(const uint8_t *d,size_t n)
{
    uint16_t c=0xFFFF;
    for(size_t i=0;i<n;i++)
    {
        c^=(uint16_t)d[i]<<8;
        for(int k=0;k<8;k++)c=(c&0x8000)?(uint16_t)((c<<1)^0x1021):(uint16_t)(c<<1);
    }
    return c;
}

}

bool CompactCell::operator==(const CompactCell &o) const
{
    return (hasP==o.hasP)&&(hasL==o.hasL)&&(hasD==o.hasD)&&(!hasP||(P==o.P))&&(!hasL||(F==o.F))&&(!hasD||(D==o.D))&&
           (lock==o.lock)&&(half==o.half)&&(cn==o.cn);
}
bool CompactSat::operator==(const CompactSat &o) const
{
    return (rough==o.rough)&&(ext==o.ext)&&(hasR==o.hasR)&&(!hasR||(rate==o.rate));
}
bool CompactMsmHeader::operator==(const CompactMsmHeader &o) const
{
    return (station==o.station)&&(iods==o.iods)&&(reserved==o.reserved)&&(clock==o.clock)&&(ext_clock==o.ext_clock)&&
           (smoothing==o.smoothing)&&(interval==o.interval);
}

//---- MSM

bool compact_read_msm(const std::vector<uint8_t> &m,int &sys,int64_t &t_gps,bool &more,CompactMsmHeader &h,CompactEpoch &e)
{
    BitR b(m);
    const int type=(int)b.u(12);
    sys=-1;
    for(int k=0;k<4;k++)if((type/10)*10==sys_base[k])sys=k;
    const int kind=type%10;
    if((sys<0)||((kind!=4)&&(kind!=7)))return false;
    const bool m7=(kind==7);
    h.station=(int)b.u(12);
    int64_t t=(int64_t)b.u(30);
    more=b.u(1)!=0;
    h.iods=(int)b.u(3);
    h.reserved=(int)b.u(7);
    h.clock=(int)b.u(2);
    h.ext_clock=(int)b.u(2);
    h.smoothing=(int)b.u(1);
    h.interval=(int)b.u(3);
    if(sys==3)t=(t+14000)%WEEK_MS;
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
    std::vector<int> ri(ns),rf(ns),ext(ns,0);
    std::vector<int64_t> rr(ns,-8192);
    for(size_t i=0;i<ns;i++)ri[i]=(int)b.u(8);
    if(m7)for(size_t i=0;i<ns;i++)ext[i]=(int)b.u(4);
    for(size_t i=0;i<ns;i++)rf[i]=(int)b.u(10);
    if(m7)for(size_t i=0;i<ns;i++)rr[i]=b.s(14);
    const int pb=m7?20:15,fb=m7?24:22;
    std::vector<int64_t> pr(nc),ph(nc),dr(nc,-16384);
    std::vector<int> lk(nc),hf(nc),cn(nc);
    for(size_t c=0;c<nc;c++)pr[c]=b.s(pb);
    for(size_t c=0;c<nc;c++)ph[c]=b.s(fb);
    for(size_t c=0;c<nc;c++)lk[c]=(int)b.u(m7?10:4);
    for(size_t c=0;c<nc;c++)hf[c]=(int)b.u(1);
    for(size_t c=0;c<nc;c++)cn[c]=(int)b.u(m7?10:6);
    if(m7)for(size_t c=0;c<nc;c++)dr[c]=b.s(15);
    if(b.bad)return false;
    e.msm=m7?7:4;
    for(size_t i=0;i<ns;i++)
    {
        CompactSat s;
        s.rough=(ri[i]==255)?-1:((int64_t)ri[i]*1024+rf[i]);
        s.ext=ext[i];
        s.hasR=m7&&(rr[i]!=-8192);
        s.rate=s.hasR?rr[i]:0;
        e.sats[((uint32_t)sys<<8)|(uint32_t)sats[i]]=s;
    }
    for(size_t c=0;c<nc;c++)
    {
        const int i=cl[c].first;
        const int64_t rough=(ri[i]==255)?-1:((int64_t)ri[i]*1024+rf[i]);
        CompactCell x;
        x.hasP=(rough>=0)&&(pr[c]!=-((int64_t)1<<(pb-1)));
        x.hasL=(rough>=0)&&(ph[c]!=-((int64_t)1<<(fb-1)));
        x.hasD=m7&&(rough>=0)&&(rr[i]!=-8192)&&(dr[c]!=-16384);
        if(x.hasP)x.P=rough*((int64_t)1<<kP(m7))+pr[c];
        if(x.hasL)x.F=rough*((int64_t)1<<kF(m7))+ph[c];
        if(x.hasD)x.D=rr[i]*10000+dr[c];
        x.lock=lk[c];
        x.half=hf[c];
        x.cn=cn[c];
        e.cells[compact_key(sys,sats[i],sigs[(size_t)cl[c].second])]=x;
    }
    return true;
}

std::vector<std::vector<uint8_t>> compact_write_msm(const CompactEpoch &e,const CompactMsmHeader hdr[4])
{
    const bool m7=(e.msm==7);
    std::vector<std::vector<uint8_t>> msgs;
    for(int sys=0;sys<4;sys++)
    {
        std::map<int,std::map<int,const CompactCell*>> sm;
        for(const auto &kv:e.cells)if(compact_key_sys(kv.first)==sys)sm[compact_key_sat(kv.first)][compact_key_sig(kv.first)]=&kv.second;
        if(sm.empty())continue;
        std::set<int> sigset;
        for(const auto &s:sm)for(const auto &c:s.second)sigset.insert(c.first);
        std::vector<int> ids;
        for(const auto &s:sm)ids.push_back(s.first);
        const size_t per=std::max<size_t>(1,64/sigset.size());
        for(size_t a=0;a<ids.size();a+=per)
        {
            const std::vector<int> part(ids.begin()+(long)a,ids.begin()+(long)std::min(ids.size(),a+per));
            std::set<int> ps;
            for(int id:part)for(const auto &c:sm[id])ps.insert(c.first);
            const std::vector<int> psig(ps.begin(),ps.end());
            BitW w;
            const CompactMsmHeader &h=hdr[sys];
            w.u(12,(uint64_t)(sys_base[sys]+e.msm));
            w.u(12,(uint64_t)h.station);
            int64_t t=e.t;
            if(sys==3)t=((t-14000)%WEEK_MS+WEEK_MS)%WEEK_MS;
            w.u(30,(uint64_t)t);
            w.u(1,1);//(cleared on the epoch's last below)
            w.u(3,(uint64_t)h.iods);
            w.u(7,(uint64_t)h.reserved);
            w.u(2,(uint64_t)h.clock);
            w.u(2,(uint64_t)h.ext_clock);
            w.u(1,(uint64_t)h.smoothing);
            w.u(3,(uint64_t)h.interval);
            uint64_t smask=0;
            for(int id:part)smask|=1ULL<<(64-id);
            w.u(64,smask);
            uint32_t gmask=0;
            for(int q:psig)gmask|=1U<<(32-q);
            w.u(32,gmask);
            std::vector<const CompactCell*> cells;
            std::vector<size_t> cell_sat;
            for(size_t i=0;i<part.size();i++)for(int q:psig)
            {
                auto it=sm[part[i]].find(q);
                w.u(1,(it!=sm[part[i]].end())?1:0);
                if(it!=sm[part[i]].end()){cells.push_back(it->second);cell_sat.push_back(i);}
            }
            //(each satellite's own: as given, else from its first code (MSM's
            //rule, rtcm_msm's), else its first phase)
            std::vector<CompactSat> sat(part.size());
            for(size_t i=0;i<part.size();i++)
            {
                auto it=e.sats.find(((uint32_t)sys<<8)|(uint32_t)part[i]);
                if(it!=e.sats.end()){sat[i]=it->second;continue;}
                CompactSat s;
                for(int q:psig)
                {
                    auto c=sm[part[i]].find(q);
                    if((c!=sm[part[i]].end())&&c->second->hasP){s.rough=rdiv(c->second->P,(int64_t)1<<kP(m7));break;}
                }
                if(s.rough<0)for(int q:psig)
                {
                    auto c=sm[part[i]].find(q);
                    if((c!=sm[part[i]].end())&&c->second->hasL){s.rough=rdiv(c->second->F,(int64_t)1<<kF(m7));break;}
                }
                if(m7)for(int q:psig)
                {
                    auto c=sm[part[i]].find(q);
                    if((c!=sm[part[i]].end())&&c->second->hasD){s.rate=rdiv(c->second->D,10000);s.hasR=true;break;}
                }
                if((s.rough<0)||(s.rough>=255*1024))s.rough=-1;
                sat[i]=s;
            }
            for(size_t i=0;i<part.size();i++)w.u(8,(sat[i].rough<0)?255:(uint64_t)(sat[i].rough>>10));
            if(m7)for(size_t i=0;i<part.size();i++)w.u(4,(uint64_t)sat[i].ext);
            for(size_t i=0;i<part.size();i++)w.u(10,(sat[i].rough<0)?0:(uint64_t)(sat[i].rough&1023));
            if(m7)for(size_t i=0;i<part.size();i++)w.s(14,sat[i].hasR?sat[i].rate:-8192);
            const int pb=m7?20:15,fb=m7?24:22;
            const int64_t plim=((int64_t)1<<(pb-1))-1,flim=((int64_t)1<<(fb-1))-1;
            for(size_t j=0;j<cells.size();j++)
            {
                const CompactSat &s=sat[cell_sat[j]];
                int64_t v=-(plim+1);
                if((s.rough>=0)&&cells[j]->hasP)
                {
                    v=cells[j]->P-s.rough*((int64_t)1<<kP(m7));
                    if((v<-plim)||(v>plim))v=-(plim+1);
                }
                w.s(pb,v);
            }
            for(size_t j=0;j<cells.size();j++)
            {
                const CompactSat &s=sat[cell_sat[j]];
                int64_t v=-(flim+1);
                if((s.rough>=0)&&cells[j]->hasL)
                {
                    v=cells[j]->F-s.rough*((int64_t)1<<kF(m7));
                    if((v<-flim)||(v>flim))v=-(flim+1);
                }
                w.s(fb,v);
            }
            for(const CompactCell *c:cells)w.u(m7?10:4,(uint64_t)c->lock);
            for(const CompactCell *c:cells)w.u(1,(uint64_t)c->half);
            for(const CompactCell *c:cells)w.u(m7?10:6,(uint64_t)c->cn);
            if(m7)for(size_t j=0;j<cells.size();j++)
            {
                const CompactSat &s=sat[cell_sat[j]];
                int64_t v=-16384;
                if((s.rough>=0)&&s.hasR&&cells[j]->hasD)
                {
                    v=cells[j]->D-s.rate*10000;
                    if((v<-16383)||(v>16383))v=-16384;
                }
                w.s(15,v);
            }
            msgs.push_back(w.b);
        }
    }
    for(size_t i=0;i+1<msgs.size();i++)msgs[i][6]|=0x02;
    if(!msgs.empty())msgs.back()[6]&=(uint8_t)~0x02;
    return msgs;
}

//---- framing

std::vector<uint8_t> compact_frame(const std::vector<uint8_t> &body)
{
    std::vector<uint8_t> f;
    f.reserve(body.size()+compact_overhead);
    f.push_back(SYNC);
    f.push_back((uint8_t)body.size());
    f.insert(f.end(),body.begin(),body.end());
    const uint32_t c=rtcm_crc24q(f.data()+1,f.size()-1);
    f.push_back((uint8_t)(c>>16));
    f.push_back((uint8_t)(c>>8));
    f.push_back((uint8_t)c);
    return f;
}

void CompactFramer::push(const uint8_t *data,size_t n)
{
    if(pos>0)
    {
        buf.erase(buf.begin(),buf.begin()+(long)pos);
        pos=0;
    }
    buf.insert(buf.end(),data,data+n);
}

bool CompactFramer::next(std::vector<uint8_t> &body)
{
    while(true)
    {
        //(a sync byte)
        size_t i=pos;
        while((i<buf.size())&&(buf[i]!=SYNC))i++;
        skipped+=(long long)(i-pos);
        pos=i;
        if(buf.size()-pos<2)return false;
        const size_t len=buf[pos+1];
        if(len<2)
        {
            pos++;
            skipped++;
            continue;
        }
        if(buf.size()-pos<len+5)return false;
        const uint32_t c=rtcm_crc24q(buf.data()+pos+1,len+1);
        const size_t e=pos+2+len;
        const uint32_t got=((uint32_t)buf[e]<<16)|((uint32_t)buf[e+1]<<8)|buf[e+2];
        if(c!=got)
        {
            //(not a packet, or one with bytes lost: on from the next byte)
            bad_crc++;
            pos++;
            skipped++;
            continue;
        }
        body.assign(buf.begin()+(long)pos+2,buf.begin()+(long)e);
        pos=e+3;
        return true;
    }
}

//---- the range coder

namespace {

const int NF=32,NC=8,NT=66;
const size_t NPROB=(size_t)NF*NC*NT*2+(size_t)NF*NC;

enum Field
{
    F_FRAG=0,F_TIME,F_PART,F_RD,F_COMMON,F_VALID,F_KIND,F_PMODE,F_DMODE,F_LOCK,F_CN,F_LOCKA,F_CNA,
    F_PH3,F_PH3M7,F_PH2,F_PH1,F_CODE,F_CODEP,F_CODESAT,F_PHA,F_REFD,F_D1,F_D2,F_D1S,F_D2S,F_RATE,F_ROUGH,F_EXT,
    F_PREF,F_CNR
};
enum Flag{FL_HASOBS=0,FL_SINGLE,FL_RDELTA,FL_SATP,FL_SATREF,FL_CELLP,FL_HALF,FL_WHOLE,FL_RRV,FL_ALLREF};

inline uint64_t zz(int64_t v){return (v<0)?((uint64_t)(-(v+1))<<1)|1:((uint64_t)v<<1);}
inline int64_t unzz(uint64_t u){return (u&1)?-(int64_t)(u>>1)-1:(int64_t)(u>>1);}
inline int bitlen(uint64_t u){int n=0;while(u){n++;u>>=1;}return n;}

//(-log2(p/2048) in 1/256 bits, for the cost of each bit)
struct CostTable
{
    uint16_t c[2049];
    CostTable()
    {
        c[0]=8192;
        for(int i=1;i<=2048;i++)c[i]=(uint16_t)std::lround(-std::log2(i/2048.0)*256.0);
    }
};
const CostTable cost_table;

std::vector<uint64_t> *train_counts=nullptr;
//(the bits each field costs, 1/256 bits: decoders' packets, while counting)
uint64_t field_cost[48];
bool field_costing=false;

//the probabilities: tokens' unary bits [f][c][t], the top mantissa bit
//[f][c][t], and flags [f][c]
struct Probs
{
    uint16_t p[NPROB];
    static size_t it(int f,int c,int t){return ((size_t)f*NC+(size_t)c)*NT+(size_t)t;}
    static size_t im(int f,int c,int t){return (size_t)NF*NC*NT+((size_t)f*NC+(size_t)c)*NT+(size_t)t;}
    static size_t ifl(int f,int c){return (size_t)NF*NC*NT*2+(size_t)f*NC+(size_t)c;}
    void flat(){for(size_t i=0;i<NPROB;i++)p[i]=1024;}
};

//the tables, expanded once
std::mutex table_mutex;
std::map<int,std::shared_ptr<Probs>> tables;
std::shared_ptr<const Probs> table_probs(int id)
{
    std::lock_guard<std::mutex> lock(table_mutex);
    auto it=tables.find(id);
    if(it!=tables.end())return it->second;
    auto t=std::make_shared<Probs>();
    t->flat();
    if(id!=0)
    {
        size_t n=0;
        const uint16_t *d=compact_table(id,n);
        if(!d)return nullptr;
        //(pairs: index hi, index lo, value)
        for(size_t i=0;i+2<n;i+=3)
        {
            const size_t ix=((size_t)d[i]<<16)|d[i+1];
            if(ix<NPROB)t->p[ix]=d[i+2];
        }
    }
    tables[id]=t;
    return t;
}

struct RC
{
    enum Mode{ENC,DEC,COUNT} mode=ENC;
    Probs pr;
    //(encoder)
    uint64_t low=0;
    uint32_t range=0xFFFFFFFFu;
    uint8_t cache=0;
    uint64_t cache_size=1;
    std::vector<uint8_t> out;
    //(decoder)
    const uint8_t *in=nullptr;
    size_t in_n=0,pos=0;
    uint32_t code=0;
    bool overrun=false;
    //(counting, for the training: zeros and ones each probability saw)
    std::vector<uint64_t> *counts=nullptr;
    //(the cost so far, 1/256 bits)
    uint64_t cost=0;
    bool train=false;
    int cur_field=46;

    void start_enc(const Probs &p0)
    {
        mode=ENC;
        pr=p0;
        low=0;range=0xFFFFFFFFu;cache=0;cache_size=1;out.clear();cost=0;
    }
    void start_dec(const Probs &p0,const uint8_t *d,size_t n)
    {
        mode=DEC;
        pr=p0;
        in=d;in_n=n;pos=0;code=0;range=0xFFFFFFFFu;overrun=false;cost=0;
        for(int i=0;i<4;i++)code=(code<<8)|next_byte();
    }
    void start_count(const Probs &p0,std::vector<uint64_t> *c)
    {
        mode=COUNT;
        pr=p0;
        counts=c;
        cost=0;
    }
    uint8_t next_byte()
    {
        if(pos<in_n)return in[pos++];
        pos++;
        //(the encoder leaves off its last zero bytes, however many: the body
        //and its CRC bound a packet, a malformed one can only read so far)
        if(pos>in_n+512)overrun=true;
        return 0;
    }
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
    std::vector<uint8_t> finish()
    {
        //(the shortest value in the last interval: the most whole zero bytes
        //at its end, which aren't sent, the decoder reading zeros past it)
        const uint64_t hi=low+range-1;
        for(int j=4;j>=0;j--)
        {
            const uint64_t v=hi&~((1ULL<<(8*j))-1);
            if(v>=low){low=v;break;}
        }
        for(int i=0;i<5;i++)shift_low();
        std::vector<uint8_t> o(out.begin()+1,out.end());
        while(!o.empty()&&(o.back()==0))o.pop_back();
        return o;
    }
    int bit(size_t ix,int b)
    {
        uint16_t &p=pr.p[ix];
        if(mode==COUNT)
        {
            (*counts)[2*ix+(size_t)b]++;
            cost+=cost_table.c[b?(2048-p):p];
            if(b==0)p=(uint16_t)(p+((2048-p)>>5));else p=(uint16_t)(p-(p>>5));
            return b;
        }
        const uint32_t bound=(range>>11)*p;
        if(mode==ENC)
        {
            cost+=cost_table.c[b?(2048-p):p];
            if(b==0){range=bound;p=(uint16_t)(p+((2048-p)>>5));}
            else{low+=bound;range-=bound;p=(uint16_t)(p-(p>>5));}
            while(range<(1u<<24)){range<<=8;shift_low();}
            return b;
        }
        int r;
        if(code<bound){range=bound;p=(uint16_t)(p+((2048-p)>>5));r=0;}
        else{code-=bound;range-=bound;p=(uint16_t)(p-(p>>5));r=1;}
        if(train&&train_counts)(*train_counts)[2*ix+(size_t)r]++;
        if(train&&field_costing)field_cost[cur_field]+=cost_table.c[r?(2048-pr.p[ix]):pr.p[ix]];
        while(range<(1u<<24)){range<<=8;code=(code<<8)|next_byte();}
        return r;
    }
    int direct(int b)
    {
        if(mode==COUNT){cost+=256;return b;}
        range>>=1;
        if(mode==ENC)
        {
            cost+=256;
            if(b)low+=range;
            while(range<(1u<<24)){range<<=8;shift_low();}
            return b;
        }
        if(train&&field_costing)field_cost[cur_field]+=256;
        int r=0;
        if(code>=range){code-=range;r=1;}
        while(range<(1u<<24)){range<<=8;code=(code<<8)|next_byte();}
        return r;
    }
    void val(int f,int c,int64_t &v)
    {
        cur_field=f;
        const bool dec=(mode==DEC);
        uint64_t u=dec?0:zz(v);
        const int tk_in=dec?0:bitlen(u);
        int t=0;
        while(t<64)
        {
            const int b=bit(Probs::it(f,c,std::min(t,NT-1)),dec?0:(tk_in>t));
            if(!b)break;
            t++;
        }
        if(t>1)
        {
            const int top=bit(Probs::im(f,c,t),dec?0:(int)((u>>(t-2))&1));
            uint64_t x=2|(uint64_t)top;
            for(int i=t-3;i>=0;i--)x=(x<<1)|(uint64_t)direct(dec?0:(int)((u>>i)&1));
            u=x;
        }
        else u=(uint64_t)t;
        if(dec)v=unzz(u);
    }
    void flag(int f,int c,bool &b)
    {
        cur_field=32+f;
        const int r=bit(Probs::ifl(f,c),(mode==DEC)?0:(b?1:0));
        if(mode==DEC)b=(r!=0);
    }
    void raw(int bits,uint64_t &v)
    {
        cur_field=47;
        uint64_t x=0;
        for(int i=bits-1;i>=0;i--)x=(x<<1)|(uint64_t)direct((mode==DEC)?0:(int)((v>>i)&1));
        if(mode==DEC)v=x;
    }
    //(helpers taking ints)
    void vali(int f,int c,int &v){int64_t x=v;val(f,c,x);v=(int)x;}
    void rawi(int bits,int &v){uint64_t x=(uint64_t)v;raw(bits,x);v=(int)x;}
};

//---- the state: what a decoder knows (the encoder keeps one too: what a
//decoder that missed nothing knows)

struct Hist
{
    int64_t t=0,F=0,P=0;
    bool hasF=false,hasP=false;
};
struct CellSt
{
    int n=0;
    Hist h[3];          //(h[0] the latest)
    int lock=0,half=0,cn=0;
    int64_t D=0;
    bool hasD=false;
    //(the entry at time t, or null)
    const Hist *at(int64_t t) const
    {
        for(int i=0;i<n;i++)if(h[i].t==t)return &h[i];
        return nullptr;
    }
};
struct Roster
{
    int gen=-1;
    std::vector<std::pair<uint32_t,uint32_t>> sats;//(satellite key, its signals: bit sig-1)
    int find(uint32_t skey) const
    {
        for(size_t i=0;i<sats.size();i++)if(sats[i].first==skey)return (int)i;
        return -1;
    }
};
struct State
{
    int tag=-1;               //(the stream's tag its cells are from)
    Roster roster;
    std::map<uint32_t,CellSt> cells;
};

//(the roster and the configuration as objects: bit-packed bytes)
std::vector<uint8_t> roster_bytes(const Roster &r)
{
    BitW w;
    w.u(8,(uint64_t)r.gen);
    for(int sys=0;sys<4;sys++)
    {
        std::vector<std::pair<uint32_t,uint32_t>> v;
        uint32_t sigs=0;
        for(const auto &s:r.sats)if((int)(s.first>>8)==sys){v.push_back(s);sigs|=s.second;}
        std::vector<int> sl;
        for(int q=0;q<32;q++)if((sigs>>q)&1)sl.push_back(q);
        w.u(6,(uint64_t)v.size());
        if(v.empty())continue;
        w.u(32,sigs);
        for(const auto &s:v)
        {
            w.u(6,(uint64_t)((s.first&255)-1));
            if(sl.size()>1)for(int q:sl)w.u(1,(s.second>>q)&1);
        }
    }
    return w.b;
}
bool roster_parse(const std::vector<uint8_t> &b,Roster &r)
{
    BitR rd(b);
    r=Roster();
    r.gen=(int)rd.u(8);
    for(int sys=0;sys<4;sys++)
    {
        const int n=(int)rd.u(6);
        if(n==0)continue;
        const uint32_t sigs=(uint32_t)rd.u(32);
        std::vector<int> sl;
        for(int q=0;q<32;q++)if((sigs>>q)&1)sl.push_back(q);
        for(int i=0;i<n;i++)
        {
            const int id=(int)rd.u(6)+1;
            uint32_t m=0;
            if(sl.size()>1){for(int q:sl)if(rd.u(1))m|=1U<<q;}
            else m=sigs;
            if(m==0)return false;
            r.sats.push_back({((uint32_t)sys<<8)|(uint32_t)id,m});
        }
    }
    if(rd.bad)return false;
    std::sort(r.sats.begin(),r.sats.end());
    return true;
}
struct Config
{
    int tag=-1;
    CompactMsmHeader hdr[4];
};
std::vector<uint8_t> config_bytes(const Config &c)
{
    BitW w;
    w.u(8,(uint64_t)c.tag);
    for(int s=0;s<4;s++)
    {
        const CompactMsmHeader &h=c.hdr[s];
        w.u(12,(uint64_t)h.station);
        w.u(3,(uint64_t)h.iods);
        w.u(7,(uint64_t)h.reserved);
        w.u(2,(uint64_t)h.clock);
        w.u(2,(uint64_t)h.ext_clock);
        w.u(1,(uint64_t)h.smoothing);
        w.u(3,(uint64_t)h.interval);
    }
    return w.b;
}
bool config_parse(const std::vector<uint8_t> &b,Config &c)
{
    BitR r(b);
    c.tag=(int)r.u(8);
    for(int s=0;s<4;s++)
    {
        CompactMsmHeader &h=c.hdr[s];
        h.station=(int)r.u(12);
        h.iods=(int)r.u(3);
        h.reserved=(int)r.u(7);
        h.clock=(int)r.u(2);
        h.ext_clock=(int)r.u(2);
        h.smoothing=(int)r.u(1);
        h.interval=(int)r.u(3);
    }
    return !r.bad;
}

//---- a packet's parts

enum Kind{K_F3=0,K_F2=1,K_F1=2,K_NEW=3,K_REF=4,K_NOPH=5};
enum PMode{P_CHAIN=0,P_SAT=1,P_RAW=2};
enum DMode{D_PHASE=0,D_PREV=1,D_ABS=2,D_SAT=3};

struct PCell
{
    uint32_t key=0;
    CompactCell c;
    int kind=K_F3,pmode=P_CHAIN,dmode=D_ABS,depth=0;
    int64_t d1=0,d2=0;
    bool ok=false;          //(its values rebuilt)
    bool okP=false,okF=false,okD=false,okS=false;
};
struct PSat
{
    uint32_t skey=0;
    bool present=false,ref=false;
    CompactSat s;
    bool okS=false;          //(its rough values rebuilt)
    std::vector<PCell> cells;
};
struct Frag
{
    int type=0;              //0 config, 1 roster, 2 RTCM message, 3 an epoch's MSMs as sent
    int rtype=0,key=0;       //(RTCM: its message type, and a key: its satellite)
    bool whole=true;
    int ver=0,total=0,off=0;
    std::vector<uint8_t> data;
};
const int OBJ_CONFIG=0,OBJ_ROSTER=1,OBJ_RTCM=2,OBJ_RAW=3;

struct Packet
{
    int table=1,seq=0;
    bool has_obs=false;
    //(the epoch part's header)
    bool msm7=false;
    int tag=0,gen=0;
    int64_t t=0,dt=0;
    //(slow lane)
    std::vector<Frag> frags;
    //(the epoch part)
    bool single=true;
    bool allref=false;       //(every satellite refreshed, no history: an epoch sent whole)
    int idx=0,count=1,first=0,nsat=0;
    bool has_delta=false;
    int delta_from=0;
    std::vector<std::pair<uint32_t,uint32_t>> delta;//(satellite, its signals; 0: gone)
    int64_t common=0;
    std::vector<PSat> sats;
};

//(the roster after a change)
bool apply_delta(Roster &r,int to,const std::vector<std::pair<uint32_t,uint32_t>> &d)
{
    for(const auto &op:d)
    {
        const int i=r.find(op.first);
        if(op.second==0){if(i>=0)r.sats.erase(r.sats.begin()+i);}
        else if(i>=0)r.sats[(size_t)i].second=op.second;
        else r.sats.push_back(op);
    }
    std::sort(r.sats.begin(),r.sats.end());
    r.gen=to;
    return true;
}

//the payload, either way. st: the state the values are predicted from
//(encoding: the encoder's; decoding: the decoder's, the values rebuilt
//where it has what's needed). False if it's malformed
bool code_packet(RC &rc,Packet &pk,const State &st,const Roster *roster_for_obs)
{
    const bool dec=(rc.mode==RC::DEC);
    rc.flag(FL_HASOBS,0,pk.has_obs);
    if(pk.has_obs)
    {
        uint64_t x=pk.msm7?1:0;
        rc.raw(1,x);pk.msm7=(x!=0);
        rc.rawi(8,pk.tag);
        rc.rawi(8,pk.gen);
        uint64_t ts=(uint64_t)(pk.t/1000);
        rc.raw(20,ts);
        int64_t tms=pk.t%1000;
        rc.val(F_TIME,0,tms);
        int64_t dts=pk.dt/1000,dtms=pk.dt%1000;
        rc.val(F_TIME,1,dts);
        rc.val(F_TIME,2,dtms);
        if(dec)
        {
            if((ts>=604800)||(tms<0)||(tms>999)||(dts<0)||(dts>100000)||(dtms<0)||(dtms>999))return false;
            pk.t=(int64_t)ts*1000+tms;
            pk.dt=dts*1000+dtms;
        }
    }
    //---- the slow lane
    {
        int n=(int)pk.frags.size();
        rc.vali(F_FRAG,5,n);
        if(dec)
        {
            if((n<0)||(n>64))return false;
            pk.frags.resize((size_t)n);
        }
        for(Frag &f:pk.frags)
        {
            rc.vali(F_FRAG,0,f.type);
            if((f.type<0)||(f.type>3))return false;
            if(f.type==OBJ_RTCM)
            {
                rc.rawi(12,f.rtype);
                rc.vali(F_FRAG,1,f.key);
            }
            rc.flag(FL_WHOLE,(f.type==OBJ_RTCM)?1:0,f.whole);
            int len=(int)f.data.size();
            if(!f.whole)
            {
                rc.rawi(16,f.ver);
                rc.vali(F_FRAG,3,f.total);
                rc.vali(F_FRAG,4,f.off);
            }
            rc.vali(F_FRAG,2,len);
            if(dec)
            {
                if((len<0)||(len>255)||(f.key<0)||(f.key>255))return false;
                if(f.whole){f.total=len;f.off=0;}
                if((f.total<len)||(f.total>4096)||(f.off<0)||(f.off+len>f.total))return false;
                f.data.resize((size_t)len);
            }
            for(uint8_t &b:f.data)
            {
                uint64_t v=b;
                rc.raw(8,v);
                b=(uint8_t)v;
            }
        }
    }
    if(!pk.has_obs)return !rc.overrun;
    //---- the epoch part
    const bool m7=pk.msm7;
    rc.flag(FL_SINGLE,0,pk.single);
    rc.flag(FL_ALLREF,0,pk.allref);
    if(!pk.single)
    {
        rc.vali(F_PART,0,pk.idx);
        int c1=pk.count-1;
        rc.vali(F_PART,1,c1);
        pk.count=c1+1;
        rc.vali(F_PART,2,pk.first);
    }
    if(!pk.single)rc.vali(F_PART,3,pk.nsat);
    rc.flag(FL_RDELTA,0,pk.has_delta);
    if(pk.has_delta)
    {
        rc.rawi(8,pk.delta_from);
        int n=(int)pk.delta.size();
        rc.vali(F_RD,0,n);
        if(dec)
        {
            if((n<0)||(n>256))return false;
            pk.delta.resize((size_t)n);
        }
        for(auto &op:pk.delta)
        {
            uint64_t sys=op.first>>8,id=(op.first&255)-1;
            rc.raw(2,sys);
            rc.raw(6,id);
            int ns=0;
            for(int q=0;q<32;q++)if((op.second>>q)&1)ns++;
            rc.vali(F_RD,1,ns);
            if(dec&&((ns<0)||(ns>32)))return false;
            std::vector<int> sl;
            for(int q=0;q<32;q++)if((op.second>>q)&1)sl.push_back(q);
            if(dec)sl.assign((size_t)ns,0);
            uint32_t m=0;
            for(int &q:sl)
            {
                rc.rawi(5,q);
                m|=1U<<q;
            }
            if(dec)op={(uint32_t)((sys<<8)|(id+1)),m};
        }
    }
    if(dec&&pk.single)pk.first=0;
    //(the roster the satellites are coded against: the packet's own)
    if(!roster_for_obs)return !rc.overrun;//(the decoder doesn't have it: no further)
    const Roster &ro=*roster_for_obs;
    if(dec&&pk.single)pk.nsat=(int)ro.sats.size();
    if(dec)
    {
        if((pk.first<0)||(pk.nsat<0)||(pk.first+pk.nsat>(int)ro.sats.size())||(pk.count<1)||(pk.count>64)||(pk.idx<0)||(pk.idx>=pk.count))return false;
        pk.sats.assign((size_t)pk.nsat,PSat());
    }
    rc.val(F_COMMON,m7?1:0,pk.common);
    const int64_t t=pk.t,dt=pk.dt;
    const int64_t kp=(int64_t)1<<kP(m7);
    bool prev_present=true;
    //(the last refreshed satellite's code and the last C/N0 sent whole in
    //this packet: the next ones' references, always rebuilt)
    int64_t prevP=-1;
    int prevCn=m7?640:40;
    for(int i=0;i<pk.nsat;i++)
    {
        PSat &ps=pk.sats[(size_t)i];
        const uint32_t skey=ro.sats[(size_t)(pk.first+i)].first;
        const uint32_t mask=ro.sats[(size_t)(pk.first+i)].second;
        ps.skey=skey;
        const int sys=(int)(skey>>8);
        rc.flag(FL_SATP,prev_present?0:1,ps.present);
        prev_present=ps.present;
        if(!ps.present)continue;
        if(pk.allref)ps.ref=true;
        else rc.flag(FL_SATREF,0,ps.ref);
        std::vector<int> sl;
        for(int q=0;q<32;q++)if((mask>>q)&1)sl.push_back(q+1);
        //(its cells there)
        if(sl.size()>1)
        {
            std::vector<PCell> nc;
            size_t k=0;
            for(size_t j=0;j<sl.size();j++)
            {
                const uint32_t key=(skey<<8)|(uint32_t)sl[j];
                bool here=false;
                if(!dec){while((k<ps.cells.size())&&(ps.cells[k].key<key))k++;here=(k<ps.cells.size())&&(ps.cells[k].key==key);}
                rc.flag(FL_CELLP,(int)std::min<size_t>(j,3),here);
                if(dec&&here){PCell c;c.key=key;nc.push_back(c);}
            }
            if(dec)ps.cells.swap(nc);
        }
        else if(dec)
        {
            PCell c;
            c.key=(skey<<8)|(uint32_t)sl[0];
            ps.cells.assign(1,c);
        }
        if(dec&&ps.cells.empty())return false;
        int firstP=-1,firstD=-1,firstL=-1;
        for(size_t j=0;j<ps.cells.size();j++)
        {
            PCell &pc=ps.cells[j];
            CompactCell &c=pc.c;
            const int sig=compact_key_sig(pc.key);
            {
                int v=(c.hasP?1:0)|(c.hasL?2:0)|(c.hasD?4:0);
                int x=v^(m7?7:3);
                rc.vali(F_VALID,m7?1:0,x);
                if(dec)
                {
                    v=x^(m7?7:3);
                    if((v<0)||(v>7)||(!m7&&(v&4)))return false;
                    c.hasP=(v&1)!=0;c.hasL=(v&2)!=0;c.hasD=(v&4)!=0;
                }
            }
            if(ps.ref)pc.kind=K_REF;
            else if(c.hasL)
            {
                rc.vali(F_KIND,(j==0)?0:1,pc.kind);
                if((pc.kind<0)||(pc.kind>K_NEW))return false;
                if((pc.kind==K_F1)&&!c.hasP)return false;
            }
            else pc.kind=K_NOPH;
            const CellSt *cs=nullptr;
            {
                auto it=st.cells.find(pc.key);
                if(it!=st.cells.end())cs=&it->second;
            }
            const Hist *h1=(cs&&(dt>0))?cs->at(t-dt):nullptr;
            const Hist *h2=(cs&&(dt>0))?cs->at(t-2*dt):nullptr;
            const Hist *h3=(cs&&(dt>0))?cs->at(t-3*dt):nullptr;
            const bool chained=(pc.kind==K_F3)||(pc.kind==K_F2)||(pc.kind==K_F1);
            //(side information)
            bool okS=true;
            if(chained)
            {
                const bool have=(h1!=nullptr)&&(cs->h[0].t==t-dt);
                okS=have;
                int64_t r;
                if(!m7)
                {
                    r=have?(c.lock-cs->lock):0;
                    rc.val(F_LOCK,0,r);
                    if(dec&&have)c.lock=cs->lock+(int)r;
                }
                else
                {
                    const int pred=have?lock10_i(lock10_ms_i(cs->lock)+dt):0;
                    r=have?(c.lock-pred):0;
                    rc.val(F_LOCK,1,r);
                    if(dec&&have)c.lock=pred+(int)r;
                }
                bool hx=have?((c.half^cs->half)!=0):false;
                rc.flag(FL_HALF,0,hx);
                if(dec&&have)c.half=cs->half^(hx?1:0);
                int64_t dc=have?(c.cn-cs->cn):0;
                rc.val(F_CN,m7?1:0,dc);
                if(dec&&have)c.cn=cs->cn+(int)dc;
                if(dec&&have&&((c.lock<0)||(c.lock>(m7?1023:15))||(c.cn<0)||(c.cn>(m7?1023:63))))return false;
            }
            else
            {
                rc.vali(F_LOCKA,m7?1:0,c.lock);
                bool hb=c.half!=0;
                rc.flag(FL_HALF,1,hb);
                c.half=hb?1:0;
                int64_t dc=c.cn-prevCn;
                rc.val(F_CNR,m7?1:0,dc);
                if(dec)c.cn=prevCn+(int)dc;
                prevCn=c.cn;
                if(dec&&((c.lock<0)||(c.lock>(m7?1023:15))||(c.cn<0)||(c.cn>(m7?1023:63))))return false;
            }
            pc.okS=okS;
            //(code and phase: phase first for F3 and F2, whose code is
            //carrier aided; code first otherwise)
            bool okP=!c.hasP,okF=!c.hasL;
            int ptok=0;
            auto code_P=[&]()->bool
            {
                if(!c.hasP)return true;
                if(pc.kind==K_REF)
                {
                    if(firstP<0)
                    {
                        if(prevP<0)
                        {
                            uint64_t v=(uint64_t)(c.P+((int64_t)1<<(m7?19:14)));
                            rc.raw(m7?38:33,v);
                            if(dec)c.P=(int64_t)v-((int64_t)1<<(m7?19:14));
                        }
                        else
                        {
                            //(against the satellite refreshed before it)
                            int64_t r=c.P-prevP;
                            rc.val(F_PREF,m7?1:0,r);
                            if(dec)c.P=prevP+r;
                        }
                        prevP=c.P;
                        okP=true;
                    }
                    else
                    {
                        const PCell &f=ps.cells[(size_t)firstP];
                        const int ctx=((sig_band(sys,sig)==sig_band(sys,compact_key_sig(f.key)))?0:1)+(m7?2:0);
                        int64_t r=c.P-f.c.P;
                        rc.val(F_CODESAT,ctx,r);
                        if(dec){okP=f.okP;if(okP)c.P=f.c.P+r;}
                        else okP=true;
                    }
                    return true;
                }
                rc.vali(F_PMODE,pc.kind,pc.pmode);
                if((pc.pmode<0)||(pc.pmode>P_RAW))return false;
                if(pc.kind==K_F1&&(pc.pmode!=P_CHAIN))return false;
                if(pc.pmode==P_CHAIN)
                {
                    const bool have=(h1!=nullptr)&&h1->hasP;
                    if((pc.kind==K_F3)||(pc.kind==K_F2))
                    {
                        const bool can=have&&okF;
                        const int64_t pred=can?(h1->P+rdiv(c.F-h1->F,kFP(m7))):0;
                        int64_t r=c.P-pred;
                        const int b=(ptok<=3)?0:((ptok<=5)?1:((ptok<=7)?2:3));
                        rc.val(F_CODE,b+(m7?4:0),r);
                        okP=can;
                        if(dec&&can)c.P=pred+r;
                    }
                    else
                    {
                        const int64_t pred=have?h1->P:0;
                        int64_t r=c.P-pred;
                        rc.val(F_CODEP,m7?1:0,r);
                        okP=have;
                        if(dec&&have)c.P=pred+r;
                    }
                }
                else if(pc.pmode==P_SAT)
                {
                    if(firstP<0)return false;
                    const PCell &f=ps.cells[(size_t)firstP];
                    const int ctx=((sig_band(sys,sig)==sig_band(sys,compact_key_sig(f.key)))?0:1)+(m7?2:0);
                    int64_t r=c.P-f.c.P;
                    rc.val(F_CODESAT,ctx,r);
                    okP=f.okP;
                    if(dec&&okP)c.P=f.c.P+r;
                }
                else
                {
                    uint64_t v=(uint64_t)(c.P+((int64_t)1<<(m7?19:14)));
                    rc.raw(m7?38:33,v);
                    if(dec)c.P=(int64_t)v-((int64_t)1<<(m7?19:14));
                    okP=true;
                }
                return true;
            };
            auto code_F=[&]()->bool
            {
                if(!c.hasL)return true;
                if(pc.kind==K_F3)
                {
                    const bool can=h1&&h2&&h3&&h1->hasF&&h2->hasF&&h3->hasF;
                    const int64_t pred=can?(3*h1->F-3*h2->F+h3->F+pk.common):0;
                    int64_t r=c.F-pred;
                    rc.val(m7?F_PH3M7:F_PH3,sig_class(sys,sig),r);
                    ptok=bitlen(zz(r));
                    okF=can;
                    if(dec&&can)c.F=pred+r;
                }
                else if(pc.kind==K_F2)
                {
                    const bool can=h1&&h2&&h1->hasF&&h2->hasF;
                    const int64_t pred=can?(2*h1->F-h2->F):0;
                    int64_t r=c.F-pred;
                    rc.val(F_PH2,m7?1:0,r);
                    ptok=bitlen(zz(r));
                    okF=can;
                    if(dec&&can)c.F=pred+r;
                }
                else if(pc.kind==K_F1)
                {
                    const bool can=h1&&h1->hasF&&h1->hasP&&okP;
                    const int64_t pred=can?(h1->F+kFP(m7)*(c.P-h1->P)):0;
                    int64_t r=c.F-pred;
                    rc.val(F_PH1,m7?1:0,r);
                    okF=can;
                    if(dec&&can)c.F=pred+r;
                }
                else
                {
                    //(NEW and REF: against its code, else whole)
                    if(c.hasP)
                    {
                        int64_t r=c.F-kFP(m7)*c.P;
                        rc.val(F_PHA,((pc.kind==K_REF)?0:1)+(m7?2:0),r);
                        okF=okP;
                        if(dec&&okP)c.F=kFP(m7)*c.P+r;
                    }
                    else
                    {
                        uint64_t v=(uint64_t)(c.F+((int64_t)1<<(m7?23:21)));
                        rc.raw(m7?42:40,v);
                        if(dec)c.F=(int64_t)v-((int64_t)1<<(m7?23:21));
                        okF=true;
                    }
                    if(pc.kind==K_REF)
                    {
                        if(pk.allref)pc.depth=0;
                        else rc.vali(F_REFD,0,pc.depth);
                        if((pc.depth<0)||(pc.depth>2))return false;
                        if(pc.depth>=1)
                        {
                            if(firstL<0)rc.val(F_D1,m7?1:0,pc.d1);
                            else
                            {
                                int64_t r=pc.d1-ps.cells[(size_t)firstL].d1;
                                rc.val(F_D1S,m7?1:0,r);
                                if(dec)pc.d1=ps.cells[(size_t)firstL].d1+r;
                            }
                        }
                        if(pc.depth>=2)
                        {
                            if((firstL<0)||(ps.cells[(size_t)firstL].depth<2))rc.val(F_D2,m7?1:0,pc.d2);
                            else
                            {
                                int64_t r=pc.d2-ps.cells[(size_t)firstL].d2;
                                rc.val(F_D2S,m7?1:0,r);
                                if(dec)pc.d2=ps.cells[(size_t)firstL].d2+r;
                            }
                        }
                    }
                }
                return true;
            };
            if((pc.kind==K_F3)||(pc.kind==K_F2))
            {
                if(!code_F()||!code_P())return false;
            }
            else
            {
                if(!code_P()||!code_F())return false;
            }
            //(the rate)
            bool okD=!c.hasD;
            if(c.hasD)
            {
                if(pc.kind==K_REF)
                {
                    if(firstD<0)
                    {
                        rc.val(F_RATE,2,c.D);
                        okD=true;
                    }
                    else
                    {
                        const PCell &f=ps.cells[(size_t)firstD];
                        int64_t r=c.D-f.c.D;
                        rc.val(F_RATE,3,r);
                        okD=f.okD;
                        if(dec&&okD)c.D=f.c.D+r;
                    }
                }
                else
                {
                    rc.vali(F_DMODE,0,pc.dmode);
                    if((pc.dmode<0)||(pc.dmode>D_SAT))return false;
                    if(pc.dmode==D_PHASE)
                    {
                        if(!((pc.kind==K_F3)||(pc.kind==K_F2)))return false;
                        const bool can=okF&&h1&&h2&&h1->hasF&&h2->hasF;
                        int64_t pred=0;
                        if(can)
                        {
                            //(the rate at t from the phase: (3F - 4F1 + F2) / 2dt,
                            //2^-31 ms of light into 0.0001 m/s, integers only)
                            const __int128 num=(__int128)(3*c.F-4*h1->F+h2->F)*(__int128)2997924580000LL;
                            const __int128 den=(__int128)dt*((__int128)1<<32);
                            __int128 q=(2*num+den)/(2*den);
                            if(((2*num+den)%(2*den)!=0)&&((2*num+den)<0))q--;
                            pred=(int64_t)q;
                        }
                        int64_t r=c.D-pred;
                        rc.val(F_RATE,0,r);
                        okD=can;
                        if(dec&&can)c.D=pred+r;
                    }
                    else if(pc.dmode==D_PREV)
                    {
                        const bool can=(h1!=nullptr)&&(cs->h[0].t==t-dt)&&cs->hasD;
                        int64_t r=c.D-(can?cs->D:0);
                        rc.val(F_RATE,1,r);
                        okD=can;
                        if(dec&&can)c.D=cs->D+r;
                    }
                    else if(pc.dmode==D_ABS)
                    {
                        rc.val(F_RATE,2,c.D);
                        okD=true;
                    }
                    else
                    {
                        if(firstD<0)return false;
                        const PCell &f=ps.cells[(size_t)firstD];
                        int64_t r=c.D-f.c.D;
                        rc.val(F_RATE,3,r);
                        okD=f.okD;
                        if(dec&&okD)c.D=f.c.D+r;
                    }
                }
            }
            pc.okP=okP;pc.okF=okF;pc.okD=okD;
            pc.ok=okP&&okF&&okD&&okS;
            if(c.hasP&&(firstP<0))firstP=(int)j;
            if(c.hasD&&(firstD<0))firstD=(int)j;
            if(c.hasL&&(pc.kind==K_REF)&&(firstL<0))firstL=(int)j;
        }
        //(the satellite's rough range and (MSM7) its extended information
        //and rough rate)
        {
            const PCell *fp=(firstP>=0)?&ps.cells[(size_t)firstP]:nullptr;
            if(fp)
            {
                const bool can=fp->okP;
                const int64_t pred=can?rdiv(fp->c.P,kp):0;
                int64_t r=ps.s.rough-pred;
                rc.val(F_ROUGH,0,r);
                ps.okS=can;
                if(dec&&can)ps.s.rough=pred+r;
            }
            else
            {
                uint64_t v=(ps.s.rough<0)?0x3FFFF:(uint64_t)ps.s.rough;
                rc.raw(18,v);
                if(dec)ps.s.rough=(v==0x3FFFF)?-1:(int64_t)v;
                ps.okS=true;
            }
            if(m7)
            {
                rc.vali(F_EXT,0,ps.s.ext);
                if(dec&&((ps.s.ext<0)||(ps.s.ext>15)))return false;
                const PCell *fd=(firstD>=0)?&ps.cells[(size_t)firstD]:nullptr;
                if(fd)
                {
                    const bool can=fd->okD;
                    const int64_t pred=can?rdiv(fd->c.D,10000):0;
                    int64_t r=ps.s.rate-pred;
                    rc.val(F_ROUGH,1,r);
                    if(dec){ps.s.hasR=true;if(can)ps.s.rate=pred+r;}
                    ps.okS=ps.okS&&can;
                }
                else
                {
                    rc.flag(FL_RRV,0,ps.s.hasR);
                    if(ps.s.hasR)
                    {
                        uint64_t v=(uint64_t)(ps.s.rate+8192);
                        rc.raw(14,v);
                        if(dec)ps.s.rate=(int64_t)v-8192;
                    }
                }
            }
        }
    }
    return !rc.overrun;
}

//(a decoded part into the state: each of its cells' history moved on, or
//(not rebuilt) dropped)
void apply_part(State &st,const Packet &pk)
{
    const int64_t t=pk.t,dt=pk.dt;
    for(const PSat &ps:pk.sats)
    {
        if(!ps.present)continue;
        for(const PCell &pc:ps.cells)
        {
            CellSt &cs=st.cells[pc.key];
            if(!pc.ok)
            {
                cs=CellSt();
                continue;
            }
            const CompactCell &c=pc.c;
            Hist nh;
            nh.t=t;nh.F=c.F;nh.P=c.P;nh.hasF=c.hasL;nh.hasP=c.hasP;
            CellSt ns;
            ns.h[0]=nh;
            ns.n=1;
            if((pc.kind==K_F3)||(pc.kind==K_F2)||(pc.kind==K_F1))
            {
                for(int i=0;(i<cs.n)&&(ns.n<3);i++)ns.h[ns.n++]=cs.h[i];
            }
            else if((pc.kind==K_REF)&&c.hasL)
            {
                if(pc.depth>=1)
                {
                    Hist a;
                    a.t=t-dt;a.F=c.F-pc.d1;a.hasF=true;
                    ns.h[ns.n++]=a;
                }
                if(pc.depth>=2)
                {
                    Hist b;
                    b.t=t-2*dt;b.F=c.F-2*pc.d1+pc.d2;b.hasF=true;
                    ns.h[ns.n++]=b;
                }
            }
            ns.lock=c.lock;ns.half=c.half;ns.cn=c.cn;ns.D=c.D;ns.hasD=c.hasD;
            cs=ns;
        }
    }
}

}

void compact_field_costs(bool on,std::vector<double> *bits)
{
    if(bits)
    {
        bits->clear();
        for(int i=0;i<48;i++)bits->push_back(field_cost[i]/256.0);
    }
    if(on)for(int i=0;i<48;i++)field_cost[i]=0;
    field_costing=on;
}

void compact_train_counts(std::vector<uint64_t> *counts)
{
    if(counts)counts->assign(2*NPROB,0);
    train_counts=counts;
}

std::vector<uint16_t> compact_train_table(const std::vector<uint64_t> &c)
{
    std::vector<uint16_t> out;
    for(size_t i=0;(i<NPROB)&&(2*i+1<c.size());i++)
    {
        const double n0=(double)c[2*i],n1=(double)c[2*i+1];
        if(n0+n1<1)continue;
        const long v=std::lround(2048.0*(n0+0.4)/(n0+n1+0.8));
        const uint16_t p=(uint16_t)std::max(31L,std::min(2017L,v));
        if(p==1024)continue;
        out.push_back((uint16_t)(i>>16));
        out.push_back((uint16_t)(i&0xFFFF));
        out.push_back(p);
    }
    return out;
}

//---- presets and estimates

const std::vector<CompactPreset> &compact_presets()
{
    //(Ebyte-style UART modules' air rates, and LoRa SF7-SF12 at 125 kHz,
    //coding rate 4/5: SF x 125000 / 2^SF x 4/5)
    static const std::vector<CompactPreset> p=
    {
        {"air-0.3k",300,300/8.0*0.7},
        {"air-1.2k",1200,1200/8.0*0.7},
        {"air-2.4k",2400,2400/8.0*0.7},
        {"air-4.8k",4800,4800/8.0*0.7},
        {"air-9.6k",9600,9600/8.0*0.7},
        {"air-19.2k",19200,19200/8.0*0.7},
        {"sf12-125",293,293/8.0*0.7},
        {"sf11-125",537,537/8.0*0.7},
        {"sf10-125",977,977/8.0*0.7},
        {"sf9-125",1758,1758/8.0*0.7},
        {"sf8-125",3125,3125/8.0*0.7},
        {"sf7-125",5469,5469/8.0*0.7},
    };
    return p;
}

bool compact_parse_rate(const std::string &s,double &bps)
{
    for(const CompactPreset &p:compact_presets())if(s==p.name){bps=p.bytes_per_s;return true;}
    char *e=nullptr;
    const double v=strtod(s.c_str(),&e);
    if(e&&(*e==0)&&(v>=0)&&std::isfinite(v)){bps=v;return true;}
    return false;
}

namespace {
//(the epoch intervals chosen from: at most 15 s, as the rover's hold of the
//base's last epoch measured as good as 1 Hz to 10 s and within 3 mm at 15;
//30 s cost 5-7 mm)
const int every_list[]={1,2,3,4,5,6,10,12,15};
//(the slow lane's least share: config, roster and the position within
//about 20 s)
double slow_min(double rate){return std::max(2.5,0.12*rate);}
//(the fast lane's bytes an epoch at N s, from 1 s's: the third difference
//grows with the gap)
double fast_at(double f1,int N){return f1*std::pow((double)N,0.25);}
//the epoch interval and the refresh period for a capacity
//the epoch interval and the refresh period for a capacity: f1 the fast
//lane's bytes an epoch at 1 s, refresh_total a refresh of every satellite,
//whole the bytes of an epoch sent whole (every satellite refreshed: no
//history needed, 0 if not known). The smallest interval that fits; at an
//interval where an epoch sent whole fits too, whole epochs (intra true):
//a lost packet then costs its own epoch alone, and a rover joins at once
void choose(double f1,double refresh_total,double whole,double rate,double refresh_s,int &N,double &tr,bool &intra,bool *fits=nullptr)
{
    N=1;
    tr=refresh_s;
    intra=false;
    if(fits)*fits=true;
    if(rate<=0)return;
    const double cap=0.92*rate-slow_min(rate);
    for(int n:every_list)
    {
        if((whole>0)&&(whole/n<=cap)&&(n>1))
        {
            N=n;
            tr=n;
            intra=true;
            return;
        }
        const double avail=cap-fast_at(f1,n)/n;
        if(avail<=0)continue;
        const double need=refresh_total/avail;
        if(need<=std::max(refresh_s,5.0*n))
        {
            N=n;
            tr=std::max(need,refresh_s);
            return;
        }
    }
    //(nothing fits in 15 s: whole epochs every 20 or 30 s; and if they
    //don't fit either, every 30 s all the same (the most a rover holds the
    //base's last epoch: RtkFilter's max_age), more than the link carries:
    //this base's stream is too much for it (MSM7 or two bands at 300 bit/s))
    for(int n:{20,30})if((whole>0)&&(whole/n<=cap)){N=n;tr=n;intra=true;return;}
    if(whole>0){N=30;tr=30;intra=true;if(fits)*fits=false;return;}
    N=15;
    const double avail=cap-fast_at(f1,15)/15;
    if(fits)*fits=(avail>0)&&(refresh_total/avail<=600);
    tr=(avail>0)?std::max(refresh_s,refresh_total/avail):600;
    tr=std::min(tr,600.0);
}
}

int compact_pick_every(double fast_bytes,double refresh_bytes_per_s,double rate)
{
    int N;
    double tr;
    bool intra;
    choose(fast_bytes,refresh_bytes_per_s*10,fast_bytes*0.25+refresh_bytes_per_s*10*0.75,rate,10,N,tr,intra);
    return N;
}

void compact_estimate(const std::string &kind,int msm,double &fast,double &refresh,double &slow)
{
    //(measured: gnss_compact eval on recordings, gui/COMPACT.md. fast: an
    //epoch's packet at 1 s, framing included; refresh: B/s for every
    //satellite each 10 s)
    const bool lc=(kind=="lc29h");
    const bool m7=(msm==7);
    //(roof1 and kin1 at an epoch a second: 226.6, 446.2, 118.5 and 227.0 B/s
    //in all, the slow lane 13-18 of it)
    if(lc){fast=m7?365:160;refresh=m7?63:50;}
    else{fast=m7?175:75;refresh=m7?38:30;}
    slow=15;
}

//---- the encoder

struct CompactEncoder::Impl
{
    CompactSettings set;
    RtcmReader rr;
    //(the epoch being read)
    bool open=false;
    CompactEpoch cur;
    std::vector<std::vector<uint8_t>> cur_msgs;
    CompactMsmHeader cur_hdr[4];
    bool cur_mixed=false;
    //(the stream)
    Config cfg;
    bool cfg_valid=false;
    int msm=0;
    State mirror;
    std::map<uint32_t,int64_t> last_seen;//(satellite: ms of week)
    int64_t last_change=-1000000000;
    //(the roster as last sent whole, which rovers may have; the one being sent)
    Roster base,sending;
    std::map<uint32_t,int64_t> last_ref;
    int64_t t_prev=-1;      //(the last epoch sent's time)
    int64_t t_clock=-1;     //(the last epoch read's)
    double elapsed=0;       //(s of the stream)
    int seq=0;
    //(slow lane objects)
    struct Obj
    {
        int type=0,rtype=0,key=0;
        std::vector<uint8_t> data;
        double period=10,last=-1e18;
        int prio=1;
        bool fresh=true;
        size_t off=0;
        uint16_t ver=0;
    };
    std::map<uint64_t,Obj> objs;
    //(pacing)
    //(the link's bytes in hand (its capacity less what's gone), the slow
    //lane's share in hand, and what an epoch's fast lane has cost)
    double link_bank=0,slow_guar=0,expect_fast=0;
    double slow_bank=0;
    double f1=0,refsat=0;   //(fast bytes an epoch at 1 s; a satellite's refresh)
    bool have_f1=false,have_ref=false;
    int every=1;
    double tr=10;
    bool intra=false;       //(every epoch sent whole)
    bool fits=true;         //(the link carries it)
    double whole=0;         //(an epoch sent whole: bytes)
    double t_choose=-1e18;
    int pending_every=0;
    CompactEncoderStats st;
    std::shared_ptr<const Probs> probs;
    int table_id=0;          //(the table used: set.table's if it's there, else flat)
    std::mt19937 rng;

    Impl()
    {
        rng.seed((uint32_t)std::chrono::steady_clock::now().time_since_epoch().count()^(uint32_t)(uintptr_t)this);
        cfg.tag=(int)(rng()&255);
        mirror.roster.gen=(int)(rng()&255);
    }
    int max_packet() const
    {
        if(set.max_packet>0)return std::max(compact_min_packet,std::min(compact_max_packet_limit,set.max_packet));
        //(automatic: about 3 s of the link a packet, 64..200 B: a lost one
        //costs that, and each packet's 13 B or so of framing and header
        //stays under a fifth)
        if(set.rate<=0)return 200;
        return std::max(64,std::min(200,(int)std::lround(3.0*set.rate)));
    }
    uint64_t obj_id(int type,int rtype,int key){return ((uint64_t)type<<32)|((uint64_t)rtype<<16)|(uint64_t)key;}
    void set_obj(int type,int rtype,int key,const std::vector<uint8_t> &d,double period,int prio,bool fresh_on_change)
    {
        Obj &o=objs[obj_id(type,rtype,key)];
        const bool changed=(o.data!=d);
        o.type=type;o.rtype=rtype;o.key=key;o.period=period;o.prio=prio;
        if(changed)
        {
            o.data=d;
            o.ver=crc16(d.data(),d.size());
            o.off=0;
            if(fresh_on_change||(o.last<-1e17))o.fresh=true;
        }
    }
    //(an RTCM message that isn't an MSM: kept for the slow lane)
    void other(const std::vector<uint8_t> &m)
    {
        const int type=rtcm_type(m);
        if(type<0)return;
        static const std::set<int> eph={1019,1020,1041,1042,1044,1045,1046};
        if(eph.count(type))
        {
            if(!set.ephemerides)return;
            //(its satellite: the 6 bits after the type, QZSS's 4)
            BitR b(m);
            b.u(12);
            const int key=(int)b.u((type==1044)?4:6);
            set_obj(OBJ_RTCM,type,key,m,300,4,true);
            return;
        }
        if((type==1005)||(type==1006))set_obj(OBJ_RTCM,1006,0,m,10,1,true);
        else if((type==1007)||(type==1008)||(type==1033))set_obj(OBJ_RTCM,1033,0,m,30,2,true);
        else if((type>=1071)&&(type<=1137)){/*(other MSMs: not carried)*/}
        else set_obj(OBJ_RTCM,type,0,m,30,2,false);
    }
    void config_changed()
    {
        cfg.tag=(cfg.tag+1+(int)(rng()%200))&255;
        cfg_valid=true;
        //(a new stream: every cell starts again)
        mirror.cells.clear();
        mirror.roster.sats.clear();
        mirror.roster.gen=(mirror.roster.gen+1)&255;
        mirror.tag=cfg.tag;
        last_change=-1000000000;
        t_prev=-1;
        base=Roster();
        sending=Roster();
        last_ref.clear();
        set_obj(OBJ_CONFIG,0,0,config_bytes(cfg),10,1,true);
    }
    std::vector<std::vector<uint8_t>> epoch_done();
    std::vector<std::vector<uint8_t>> send_epoch(const CompactEpoch &e);
    std::vector<Frag> pick_frags(int room,double &budget,bool urgent_only);
    void frag_sent(const Frag &f);
    bool encode(Packet &pk,std::vector<uint8_t> &body,uint64_t *cost_ref=nullptr);
    bool decode_into(const std::vector<uint8_t> &body,State &s,Packet &pk);
};

CompactEncoder::CompactEncoder():p(new Impl){}
CompactEncoder::~CompactEncoder(){delete p;}
void CompactEncoder::set_stream_id(int id){p->rng.seed((uint32_t)id);p->cfg.tag=id&255;p->mirror.roster.gen=(id*7+3)&255;}
CompactEncoderStats CompactEncoder::stats() const
{
    CompactEncoderStats s=p->st;
    s.every=p->every;
    s.refresh_s=p->tr;
    s.whole=p->intra;
    s.fits=p->fits;
    return s;
}

std::vector<std::vector<uint8_t>> CompactEncoder::push(const uint8_t *data,size_t n)
{
    Impl &I=*p;
    I.set=set;
    std::vector<std::vector<uint8_t>> out;
    I.rr.push(data,n);
    std::vector<uint8_t> m;
    while(I.rr.next(m))
    {
        int sys;
        int64_t t;
        bool more;
        CompactMsmHeader h;
        CompactEpoch one;
        if(compact_read_msm(m,sys,t,more,h,one))
        {
            if(I.open&&((t!=I.cur.t)||(one.msm!=I.cur.msm)))
            {
                auto o=I.epoch_done();
                out.insert(out.end(),o.begin(),o.end());
            }
            if(!I.open)
            {
                I.cur=CompactEpoch();
                I.cur.t=t;
                I.cur.msm=one.msm;
                I.cur_msgs.clear();
                I.cur_mixed=false;
                for(int k=0;k<4;k++)I.cur_hdr[k]=I.cfg.hdr[k];
                I.open=true;
            }
            for(auto &kv:one.cells)
            {
                if(I.cur.cells.count(kv.first))I.cur_mixed=true;
                I.cur.cells[kv.first]=kv.second;
            }
            for(auto &kv:one.sats)I.cur.sats[kv.first]=kv.second;
            I.cur_hdr[sys]=h;
            I.cur_msgs.push_back(m);
            if(!more)
            {
                auto o=I.epoch_done();
                out.insert(out.end(),o.begin(),o.end());
            }
            continue;
        }
        I.other(m);
    }
    return out;
}

std::vector<std::vector<uint8_t>> CompactEncoder::flush()
{
    if(!p->open)return {};
    p->set=set;
    return p->epoch_done();
}

bool CompactEncoder::Impl::encode(Packet &pk,std::vector<uint8_t> &body,uint64_t *cost_ref)
{
    RC rc;
    rc.start_enc(*probs);
    const Roster *ro=&mirror.roster;
    if(!code_packet(rc,pk,mirror,pk.has_obs?ro:nullptr))return false;
    std::vector<uint8_t> o=rc.finish();
    body.clear();
    body.push_back((uint8_t)(((pk.table&3)<<6)|(pk.seq&63)));
    body.insert(body.end(),o.begin(),o.end());
    (void)cost_ref;
    return body.size()<=255;
}

bool CompactEncoder::Impl::decode_into(const std::vector<uint8_t> &body,State &s,Packet &pk)
{
    RC rc;
    rc.start_dec(*probs,body.data()+1,body.size()-1);
    pk=Packet();
    return code_packet(rc,pk,s,&s.roster);
}

std::vector<Frag> CompactEncoder::Impl::pick_frags(int room,double &budget,bool urgent_only)
{
    std::vector<Frag> out;
    //(each fragment: about 3 bytes of its own, 6 if it's a part)
    while(true)
    {
        //(the configuration and roster are needed to read the epochs: sent
        //when new whatever the slow lane's budget)
        bool urgent=false;
        for(const auto &kv:objs)
        {
            const Obj &o=kv.second;
            if((o.fresh||(o.off>0))&&((o.type==OBJ_CONFIG)||(o.type==OBJ_ROSTER)||(o.type==OBJ_RAW)))
            {
                bool sent_now=false;
                for(const Frag &f:out)if((f.type==o.type)&&(f.rtype==o.rtype)&&(f.key==o.key))sent_now=true;
                if(!sent_now)urgent=true;
            }
        }
        const double avail=urgent?(double)room:std::min((double)room,budget);
        if(avail<8)break;
        //(the object most due: by priority, then lateness; one started first)
        Obj *best=nullptr;
        double best_score=-1e300;
        for(auto &kv:objs)
        {
            Obj &o=kv.second;
            bool sent_now=false;
            for(const Frag &f:out)if((f.type==o.type)&&(f.rtype==o.rtype)&&(f.key==o.key))sent_now=true;
            if(sent_now)continue;
            const double late=elapsed-o.last;
            const bool due=o.fresh||(o.off>0)||(late>=o.period);
            if(!due)continue;
            if(urgent_only&&(o.prio>=4)&&!o.fresh)continue;
            //(by priority first: one begun goes on before others of its
            //kind, never before a more urgent kind)
            double score=(o.off>0)?5e6:0;
            score+=(o.fresh?1e6:0)-o.prio*1e7+std::min(late/std::max(1.0,o.period),1e5);
            if(o.type==OBJ_RAW)score+=1e12;
            if(score>best_score){best_score=score;best=&o;}
        }
        if(!best)break;
        Frag f;
        f.type=best->type;
        f.rtype=best->rtype;
        f.key=best->key;
        const size_t left=best->data.size()-best->off;
        const int head_whole=(f.type==OBJ_RTCM)?5:3;
        if((best->off==0)&&((int)left+head_whole<=(int)avail))
        {
            f.whole=true;
            f.data=best->data;
        }
        else
        {
            const int head=head_whole+5;
            const int can=(int)avail-head;
            if(can<4)break;
            f.whole=false;
            f.ver=best->ver;
            f.total=(int)best->data.size();
            f.off=(int)best->off;
            const size_t k=std::min(left,(size_t)can);
            f.data.assign(best->data.begin()+(long)best->off,best->data.begin()+(long)(best->off+k));
        }
        const int cost=(int)f.data.size()+(f.whole?head_whole:head_whole+5);
        room-=cost;
        budget-=cost;
        out.push_back(f);
    }
    return out;
}

void CompactEncoder::Impl::frag_sent(const Frag &f)
{
    auto it=objs.find(obj_id(f.type,f.rtype,f.key));
    if(it==objs.end())return;
    Obj &o=it->second;
    if(f.whole||(f.off+(int)f.data.size()>=f.total))
    {
        o.off=0;
        o.fresh=false;
        o.last=elapsed;
        st.objects_sent++;
        if((o.type==OBJ_ROSTER)&&(sending.gen>=0))
        {
            Roster r;
            if(roster_parse(o.data,r))base=r;
        }
        if(o.type==OBJ_RAW)objs.erase(it);
    }
    else o.off=(size_t)(f.off+(int)f.data.size());
}

std::vector<std::vector<uint8_t>> CompactEncoder::Impl::epoch_done()
{
    open=false;
    CompactEpoch e=cur;
    st.epochs_in++;
    if(!probs)
    {
        probs=table_probs(set.table);
        table_id=set.table;
        if(!probs){probs=table_probs(0);table_id=0;}
        //(what an epoch and a refresh cost to start with: measured, by the
        //base's signals; then as they come)
        double fe,re,se;
        bool l5=false;
        for(const auto &kv:e.cells)if(sig_class(compact_key_sys(kv.first),compact_key_sig(kv.first))==3)l5=true;
        compact_estimate(l5?"lc29h":"sdr",e.msm,fe,re,se);
        f1=fe;refsat=re*10/std::max<size_t>(1,e.sats.size());
        have_f1=have_ref=true;
    }
    //(the clock: epochs' times)
    if(t_clock>=0)
    {
        int64_t d=e.t-t_clock;
        if(d<-WEEK_MS/2)d+=WEEK_MS;
        if((d>0)&&(d<3600000))
        {
            elapsed+=d/1000.0;
            if(set.rate>0)
            {
                link_bank=std::min(link_bank+0.92*set.rate*d/1000.0,0.92*set.rate*every+max_packet());
                slow_guar=std::min(slow_guar+slow_min(set.rate)*d/1000.0,2.0*max_packet());
            }
        }
    }
    else
    {
        link_bank=(set.rate>0)?0.92*set.rate*2:0;
        slow_guar=(set.rate>0)?slow_min(set.rate)*2:0;
    }
    t_clock=e.t;
    //(the slow lane may have its share, and what the link has that the next
    //epoch won't need)
    {
        const int64_t s_in=(e.t/1000)%std::max(1,every);
        const double reserve=expect_fast*(double)(s_in+1)/std::max(1,every);
        slow_bank=(set.rate>0)?std::max(slow_guar,link_bank-reserve):1e9;
    }
    //(the configuration: the MSM header fields and the MSM kind)
    {
        bool changed=!cfg_valid||(e.msm!=msm);
        for(int k=0;k<4;k++)
        {
            bool has=false;
            for(auto &kv:e.cells)if(compact_key_sys(kv.first)==k)has=true;
            if(has&&!(cur_hdr[k]==cfg.hdr[k])){cfg.hdr[k]=cur_hdr[k];changed=true;}
        }
        if(changed)
        {
            msm=e.msm;
            config_changed();
        }
    }
    std::vector<std::vector<uint8_t>> out;
    //(due: every N s on GPS time)
    const int64_t ts=e.t/1000;
    bool due=(t_prev<0)||((ts%every)==0);
    if(!due&&(t_prev>=0))
    {
        int64_t d=e.t-t_prev;
        if(d<0)d+=WEEK_MS;
        if(d>=(int64_t)(every+1)*1000)due=true;
    }
    if(cur_mixed)due=false;
    if(due)out=send_epoch(e);
    //(the slow lane on its own: what's left of its budget, in whole packets;
    //the configuration and roster when new, whatever it is)
    {
        const int mp=max_packet();
        int k=0;
        while(k<4)
        {
            bool urgent=false;
            for(const auto &kv:objs)
            {
                const Obj &o=kv.second;
                if((o.fresh||(o.off>0))&&((o.type==OBJ_CONFIG)||(o.type==OBJ_ROSTER)||(o.type==OBJ_RAW)))urgent=true;
            }
            if(!urgent&&(slow_bank<std::min(mp,40)))break;
            //(an epoch just sent: more only for what must go now, or from a
            //packet's worth of spare capacity (an unlimited link: anything due))
            if(due&&!urgent&&(set.rate>0)&&(slow_bank<mp))break;
            const int room=mp-compact_overhead-3;
            const double before=slow_bank;
            std::vector<Frag> fr=pick_frags(room,slow_bank,false);
            if(fr.empty())break;
            const double spent=before-slow_bank;
            if(set.rate>0)
            {
                link_bank-=spent;
                slow_guar=std::max(0.0,slow_guar-spent);
            }
            Packet pk;
            pk.table=table_id;
            pk.seq=seq;
            pk.has_obs=false;
            pk.frags=fr;
            std::vector<uint8_t> body;
            if(!encode(pk,body))break;
            for(const Frag &f:fr)frag_sent(f);
            seq=(seq+1)&63;
            out.push_back(compact_frame(body));
            st.packets++;
            st.bytes+=(long long)body.size()+compact_overhead;
            st.slow_bytes+=(long long)body.size()-1;
            st.framing_bytes+=compact_overhead+1;
            k++;
        }
    }
    return out;
}

std::vector<std::vector<uint8_t>> CompactEncoder::Impl::send_epoch(const CompactEpoch &e)
{
    std::vector<std::vector<uint8_t>> out;
    const bool m7=(e.msm==7);
    const int64_t t=e.t;
    int64_t dt=(t_prev<0)?0:(t-t_prev);
    if(dt<0)dt+=WEEK_MS;
    if(dt>3600000)dt=0;
    //---- the roster
    std::map<uint32_t,uint32_t> present;//(satellite: its signals now)
    for(const auto &kv:e.cells)present[compact_sat_key(kv.first)]|=1U<<(compact_key_sig(kv.first)-1);
    for(const auto &kv:present)last_seen[kv.first]=t;
    {
        Roster &ro=mirror.roster;
        std::vector<std::pair<uint32_t,uint32_t>> ops;
        for(const auto &kv:present)
        {
            const int i=ro.find(kv.first);
            if(i<0)ops.push_back(kv);
            else if((ro.sats[(size_t)i].second|kv.second)!=ro.sats[(size_t)i].second)ops.push_back({kv.first,ro.sats[(size_t)i].second|kv.second});
        }
        for(const auto &s:ro.sats)
        {
            int64_t d=t-last_seen[s.first];
            if(d<0)d+=WEEK_MS;
            if(!present.count(s.first)&&(d>60000))ops.push_back({s.first,0});
        }
        int64_t since=t-last_change;
        if(since<0)since+=WEEK_MS;
        bool adds=false;
        for(const auto &op:ops)if(op.second!=0)adds=true;
        if(!ops.empty()&&(ro.sats.empty()||adds||(since>=3000)))
        {
            apply_delta(ro,(ro.gen+1)&255,ops);
            last_change=t;
            st.roster_changes++;
            sending=ro;
            //(sent whole at once: a rover needs it, or its change since the
            //last one sent whole, to read the epochs)
            set_obj(OBJ_ROSTER,0,0,roster_bytes(ro),20,0,true);
        }
        mirror.tag=cfg.tag;
    }
    const Roster &ro=mirror.roster;
    //---- the cells to send: those of the roster's satellites and signals
    std::map<uint32_t,std::vector<std::pair<uint32_t,const CompactCell*>>> by_sat;
    for(const auto &kv:e.cells)
    {
        const uint32_t sk=compact_sat_key(kv.first);
        const int i=ro.find(sk);
        if((i<0)||!((ro.sats[(size_t)i].second>>(compact_key_sig(kv.first)-1))&1))continue;
        by_sat[sk].push_back({kv.first,&kv.second});
    }
    //---- the refresh: a few satellites' whole state each epoch, the most
    //overdue first; a satellite new to the stream at once
    std::set<uint32_t> refs;
    bool force_whole=intra||set.whole;
    {
        const int n=(int)by_sat.size();
        const int q=(int)std::ceil(n*(double)every/std::max(1.0,tr)-1e-9);
        std::vector<std::pair<int64_t,uint32_t>> cand;
        for(const auto &kv:by_sat)
        {
            auto it=last_ref.find(kv.first);
            int64_t age=(it==last_ref.end())?INT64_MAX/4:(t-it->second);
            if(age<0)age+=WEEK_MS;
            if(it==last_ref.end()||(dt==0)||force_whole)refs.insert(kv.first);
            else cand.push_back({-age,kv.first});
        }
        std::sort(cand.begin(),cand.end());
        for(const auto &c:cand)
        {
            if((int)refs.size()>=q)break;
            refs.insert(c.second);
        }
    }
    //---- each cell's coding, from what a decoder that missed nothing has
    auto plan_sat=[&](uint32_t sk,PSat &ps)
    {
        ps.skey=sk;
        ps.present=true;
        ps.ref=refs.count(sk)>0;
        ps.s=e.sats.count(sk)?e.sats.at(sk):CompactSat();
        ps.cells.clear();
        bool anyP=false,anyD=false;
        for(const auto &kc:by_sat[sk])
        {
            PCell pc;
            pc.key=kc.first;
            pc.c=*kc.second;
            const CompactCell &c=pc.c;
            auto it=mirror.cells.find(pc.key);
            const CellSt *cs=(it!=mirror.cells.end())?&it->second:nullptr;
            const Hist *h1=(cs&&dt>0)?cs->at(t-dt):nullptr;
            const Hist *h2=(cs&&dt>0)?cs->at(t-2*dt):nullptr;
            const Hist *h3=(cs&&dt>0)?cs->at(t-3*dt):nullptr;
            const bool prev_ok=h1&&(cs->h[0].t==t-dt);
            if(ps.ref)
            {
                pc.kind=K_REF;
                //(its history, up to two steps back, if its phase has gone on)
                int depth=0;
                if(c.hasL&&prev_ok&&h1->hasF&&(c.lock>=cs->lock))
                {
                    depth=1;
                    pc.d1=c.F-h1->F;
                    if(h2&&h2->hasF&&(cs->n>=2)&&(cs->h[1].t==t-2*dt))
                    {
                        depth=2;
                        pc.d2=c.F-2*h1->F+h2->F;
                    }
                }
                pc.depth=force_whole?0:depth;
            }
            else
            {
                const bool cont=c.hasL&&prev_ok&&h1->hasF&&(c.lock>=cs->lock);
                if(!c.hasL)pc.kind=K_NOPH;
                else if(cont&&h2&&h3&&h2->hasF&&h3->hasF&&(cs->n>=3)&&(cs->h[1].t==t-2*dt)&&(cs->h[2].t==t-3*dt))pc.kind=K_F3;
                else if(cont&&h2&&h2->hasF&&(cs->n>=2)&&(cs->h[1].t==t-2*dt))pc.kind=K_F2;
                else if(cont&&c.hasP&&h1->hasP)pc.kind=K_F1;
                else pc.kind=K_NEW;
                if(c.hasP)
                {
                    if(pc.kind==K_F1)pc.pmode=P_CHAIN;
                    else if(((pc.kind==K_F3)||(pc.kind==K_F2))&&h1->hasP)pc.pmode=P_CHAIN;
                    else if(anyP)pc.pmode=P_SAT;
                    else if(prev_ok&&h1->hasP)pc.pmode=P_CHAIN;
                    else pc.pmode=P_RAW;
                }
                if(c.hasD)
                {
                    if(((pc.kind==K_F3)||(pc.kind==K_F2))&&h2&&h2->hasF)pc.dmode=D_PHASE;
                    else if(prev_ok&&cs->hasD)pc.dmode=D_PREV;
                    else if(anyD)pc.dmode=D_SAT;
                    else pc.dmode=D_ABS;
                }
            }
            if(c.hasP)anyP=true;
            if(c.hasD)anyD=true;
            ps.cells.push_back(pc);
        }
    };
    //(the satellites in roster order: the parts)
    std::vector<uint32_t> order;
    for(const auto &s:ro.sats)order.push_back(s.first);
    const int mp=max_packet();
    auto make=[&](int a,int b,bool single,Packet &pk)
    {
        pk=Packet();
        pk.table=table_id;
        pk.has_obs=true;
        pk.msm7=m7;
        pk.tag=cfg.tag;
        pk.gen=ro.gen;
        pk.t=t;
        pk.dt=dt;
        pk.single=single;
        pk.allref=force_whole;
        pk.first=single?0:a;
        pk.nsat=b-a;
        if((base.gen>=0)&&(base.gen!=ro.gen))
        {
            //(the change since the roster last sent whole)
            pk.has_delta=true;
            pk.delta_from=base.gen;
            for(const auto &x:ro.sats)
            {
                const int i=base.find(x.first);
                if((i<0)||(base.sats[(size_t)i].second!=x.second))pk.delta.push_back(x);
            }
            for(const auto &x:base.sats)if(ro.find(x.first)<0)pk.delta.push_back({x.first,0});
        }
        for(int i=a;i<b;i++)
        {
            PSat ps;
            ps.skey=order[(size_t)i];
            if(by_sat.count(ps.skey))plan_sat(ps.skey,ps);
            pk.sats.push_back(ps);
        }
        //(the common term: the median third difference)
        std::vector<int64_t> r;
        for(const PSat &ps:pk.sats)for(const PCell &pc:ps.cells)
        {
            if(pc.kind!=K_F3)continue;
            const CellSt &cs=mirror.cells.at(pc.key);
            const Hist *h1=cs.at(t-dt),*h2=cs.at(t-2*dt),*h3=cs.at(t-3*dt);
            r.push_back(pc.c.F-(3*h1->F-3*h2->F+h3->F));
        }
        if(!r.empty())
        {
            std::nth_element(r.begin(),r.begin()+(long)(r.size()/2),r.end());
            pk.common=r[r.size()/2];
        }
    };
    //(parts: as many satellites as fit a packet, in roster order; the first
    //with room for the configuration, roster and position if they're new:
    //a rover needs them to read it)
    std::vector<std::pair<int,int>> parts;
    {
        int reserve=0;
        for(const auto &kv:objs)
        {
            const Obj &o=kv.second;
            if(o.fresh&&((o.type==OBJ_CONFIG)||(o.type==OBJ_ROSTER)))reserve+=(int)o.data.size()+4;
        }
        reserve=std::min(reserve,mp/2);
        const int n=(int)order.size();
        Packet pk;
        std::vector<uint8_t> body;
        make(0,n,true,pk);
        if(encode(pk,body)&&((int)body.size()+compact_overhead<=mp-reserve))parts.push_back({0,n});
        else
        {
            int a=0;
            while(a<n)
            {
                int b=a+1;
                //(grow while it fits)
                while(b<n)
                {
                    make(a,b+1,false,pk);
                    pk.count=2;
                    if(!encode(pk,body)||((int)body.size()+compact_overhead>mp-4-(parts.empty()?reserve:0)))break;
                    b++;
                }
                parts.push_back({a,b});
                a=b;
            }
        }
    }
    //---- each part: encoded, decoded as a rover would, and checked
    State trial=mirror;
    std::vector<Packet> pks;
    std::vector<std::vector<uint8_t>> bodies;
    bool good=true;
    double budget=slow_bank;
    std::vector<Frag> used;
    for(size_t k=0;k<parts.size();k++)
    {
        Packet pk;
        make(parts[k].first,parts[k].second,parts.size()==1,pk);
        pk.idx=(int)k;
        pk.count=(int)parts.size();
        pk.seq=(seq+(int)k)&63;
        std::vector<uint8_t> body;
        if(!encode(pk,body)){good=false;break;}
        //(the slow lane in what's left of the packet: config, roster,
        //position first)
        int room=mp-compact_overhead-(int)body.size();
        if(room>=8)
        {
            std::vector<Frag> fr=pick_frags(room,budget,false);
            //(not one already in this epoch's packets)
            std::vector<Frag> keep;
            for(const Frag &f:fr)
            {
                bool dup=false;
                for(const Frag &u:used)if((u.type==f.type)&&(u.rtype==f.rtype)&&(u.key==f.key))dup=true;
                if(!dup)keep.push_back(f);
            }
            for(int tries=0;(tries<4)&&!keep.empty();tries++)
            {
                Packet q=pk;
                q.frags=keep;
                std::vector<uint8_t> b2;
                if(encode(q,b2)&&((int)b2.size()+compact_overhead<=mp))
                {
                    pk=q;
                    body=b2;
                    break;
                }
                //(too big by a little: the last fragment shortened, or left)
                Frag &l=keep.back();
                const int over=(int)b2.size()+compact_overhead-mp+2;
                if(!l.whole&&((int)l.data.size()>over+4))l.data.resize(l.data.size()-(size_t)over);
                else keep.pop_back();
            }
            for(const Frag &f:pk.frags)used.push_back(f);
        }
        //(decoded as a rover would, from what it would have)
        Packet dk;
        if(!decode_into(body,trial,dk)){good=false;break;}
        for(const PSat &ps:dk.sats)
        {
            if(!ps.present)continue;
            for(const PCell &pc:ps.cells)
            {
                auto it=e.cells.find(pc.key);
                if(!pc.ok||(it==e.cells.end())||!(it->second==pc.c)){good=false;break;}
            }
            auto si=e.sats.find(ps.skey);
            if(!ps.okS||(si==e.sats.end())||!(si->second==ps.s))good=false;
        }
        if(!good)break;
        apply_part(trial,dk);
        pks.push_back(pk);
        bodies.push_back(body);
    }
    //(the MSMs this epoch's packets give back, byte for byte the same as sent)
    if(good)
    {
        CompactEpoch back;
        back.t=t;
        back.msm=e.msm;
        for(const auto &kv:by_sat)for(const auto &c:kv.second)back.cells[c.first]=*c.second;
        for(const auto &kv:by_sat)back.sats[kv.first]=e.sats.at(kv.first);
        if(back.cells.size()==e.cells.size())
        {
            const auto msgs=compact_write_msm(back,cfg.hdr);
            good=(msgs==cur_msgs);
        }
    }
    if(!good)
    {
        //(not as it came: this epoch's MSMs sent as they are, in the slow
        //lane at once; the cells start again from the next)
        st.fallbacks++;
        std::vector<uint8_t> all;
        for(const auto &m:cur_msgs){const auto f=rtcm_frame(m);all.insert(all.end(),f.begin(),f.end());}
        set_obj(OBJ_RAW,0,(int)(st.fallbacks&255),all,0,0,true);
        mirror.cells.clear();
        t_prev=-1;
        double b=1e9;
        while(true)
        {
            std::vector<Frag> fr=pick_frags(mp-compact_overhead-3,b,true);
            if(fr.empty())break;
            Packet pk;
            pk.table=table_id;
            pk.seq=seq;
            pk.frags=fr;
            std::vector<uint8_t> body;
            if(!encode(pk,body))break;
            for(const Frag &f:fr)frag_sent(f);
            seq=(seq+1)&63;
            out.push_back(compact_frame(body));
            st.packets++;
            st.bytes+=(long long)body.size()+compact_overhead;
            bool raw_left=false;
            for(auto &kv:objs)if(kv.second.type==OBJ_RAW)raw_left=true;
            if(!raw_left)break;
        }
        return out;
    }
    st.verified++;
    //(what an epoch costs without its refreshes: encoded again without them,
    //from the same state)
    long long noref=0;
    {
        if(!refs.empty())
        {
            std::set<uint32_t> keep;
            keep.swap(refs);
            for(size_t k=0;k<parts.size();k++)
            {
                Packet pk;
                make(parts[k].first,parts[k].second,parts.size()==1,pk);
                pk.idx=(int)k;
                pk.count=(int)parts.size();
                std::vector<uint8_t> body;
                //(a refresh-free coding needs the history it would have used;
                //new satellites have none: counted as refreshes)
                bool ok=true;
                for(const PSat &ps:pk.sats)for(const PCell &pc:ps.cells)if(pc.kind==K_REF)ok=false;
                if(!ok||!encode(pk,body)){noref=-1;break;}
                noref+=(long long)body.size()+compact_overhead;
            }
            refs.swap(keep);
        }
    }
    //---- committed: the state moves on, the packets go
    mirror=trial;
    mirror.tag=cfg.tag;
    t_prev=t;
    for(uint32_t sk:refs)last_ref[sk]=t;
    long long fast=0;
    for(size_t k=0;k<pks.size();k++)
    {
        for(const Frag &f:pks[k].frags)frag_sent(f);
        long long sb=0;
        for(const Frag &f:pks[k].frags)sb+=(long long)f.data.size()+(f.whole?3:8);
        const long long b=(long long)bodies[k].size()+compact_overhead;
        st.bytes+=b;
        st.slow_bytes+=sb;
        st.framing_bytes+=compact_overhead+1;
        fast+=b-sb;
        out.push_back(compact_frame(bodies[k]));
    }
    st.packets+=(long long)pks.size();
    st.parts+=(long long)pks.size();
    st.epochs_sent++;
    st.refreshed_sats+=(long long)refs.size();
    seq=(seq+(int)pks.size())&63;
    if(set.rate>0)
    {
        const double slow_spent=std::max(0.0,slow_bank-budget);
        long long allb=0;
        for(const auto &b:bodies)allb+=(long long)b.size()+compact_overhead;
        link_bank-=(double)allb;
        slow_guar=std::max(0.0,slow_guar-slow_spent);
        const double f=(double)allb-slow_spent;
        expect_fast=(expect_fast<=0)?f:expect_fast+0.2*(f-expect_fast);
    }
    slow_bank=std::max(-(double)mp,budget);
    //(what an epoch costs, and a refresh: the fast lane's bytes with and
    //without the refreshes)
    {
        if((noref>0)||refs.empty())
        {
            const long long nf=(noref>0)?noref:fast;
            const double f_now=nf/std::pow((double)std::max(1,every),0.12);
            f1+=0.05*(f_now-f1);
        }
        if((noref>0)&&!refs.empty())
        {
            const double per=(double)(fast-noref)/(double)refs.size();
            refsat+=0.05*(per-refsat);
        }
        st.refresh_bytes+=(noref>0)?(fast-noref):0;
        st.fast_bytes+=fast;
        st.fast_avg=st.fast_bytes/(double)std::max(1LL,st.epochs_sent);
    }
    //---- the epoch interval and the refresh period for the link, looked at
    //again each minute (and changed if two looks agree); at once, and the
    //interval longer, if what's gone out is well over the link's capacity
    //(the estimates were short: the link's queue would grow, and the base's
    //epochs reach the rovers later and later)
    const bool over=(set.rate>0)&&(set.every<=0)&&(link_bank<-std::max(3.0*mp,6.0*set.rate));
    if(over||(elapsed-t_choose>=60))
    {
        t_choose=elapsed;
        int N=every;
        double trn=tr;
        bool in=intra;
        const double rtot=refsat*(double)by_sat.size();
        //(this epoch sent whole: what it would cost)
        if(set.rate>0)
        {
            const bool fw=force_whole;
            const std::set<uint32_t> keep=refs;
            force_whole=true;
            for(const auto &kv:by_sat)refs.insert(kv.first);
            const int n=(int)order.size();
            long long tot=0;
            int a=0;
            Packet pk;
            std::vector<uint8_t> body;
            while(a<n)
            {
                int b=a+1;
                while(b<n)
                {
                    make(a,b+1,false,pk);
                    pk.count=2;
                    if(!encode(pk,body)||((int)body.size()+compact_overhead>mp-4))break;
                    b++;
                }
                make(a,b,false,pk);
                pk.count=2;
                if(encode(pk,body))tot+=(long long)body.size()+compact_overhead;
                a=b;
            }
            whole=(whole<=0)?(double)tot:0.5*(whole+(double)tot);
            force_whole=fw;
            refs=keep;
        }
        bool fit=true;
        choose(f1,rtot,whole,set.rate,set.refresh_s,N,trn,in,&fit);
        fits=fit;
        if(set.every>0)
        {
            N=set.every;
            const double avail=(set.rate>0)?0.92*set.rate-slow_min(set.rate)-fast_at(f1,N)/N:1e9;
            trn=(avail>0)?std::min(600.0,std::max(set.refresh_s,rtot/avail)):600;
        }
        if(over)
        {
            //(longer than now: the next interval at which whole epochs fit,
            //else the next one up, whole)
            const double cap=0.92*set.rate-slow_min(set.rate);
            int n2=30;
            for(int n:{2,3,4,5,6,10,12,15,20,30})if((n>every)&&(whole>0)&&(whole/n<=cap)){n2=n;break;}
            if((N<=every)||(N>n2)){N=n2;in=true;trn=N;}
            pending_every=N;
            st.escalations++;
            link_bank=0;
        }
        if(set.every>0)in=set.whole;
        else if(set.whole)
        {
            //(every epoch whole, asked for: the fewest seconds they fit in)
            in=true;
            N=1;
            if(set.rate>0)
            {
                const double cap=0.92*set.rate-slow_min(set.rate);
                N=30;
                for(int n:{1,2,3,4,5,6,10,12,15,20,30})if((whole>0)&&(whole/n<=cap)){N=n;break;}
                fits=(whole>0)&&(whole/N<=cap);
            }
            trn=N;
        }
        if(((N!=every)||(in!=intra))&&((pending_every==N)||(st.epochs_sent<=3)))
        {
            every=N;
            intra=in;
            pending_every=0;
        }
        else if((N!=every)||(in!=intra))pending_every=N;
        tr=trn;
    }
    return out;
}

//---- the decoder

struct CompactDecoder::Impl
{
    CompactFramer fr;
    State st;
    Config cfg;
    bool have_cfg=false;
    int last_seq=-1;
    //(the rosters known, by generation: the last few; packets waiting for
    //theirs, read once it comes)
    std::map<int,Roster> known;
    std::deque<int> known_order;
    struct Waiting
    {
        std::vector<uint8_t> body;
        Packet head;
    };
    std::deque<Waiting> waiting;
    int64_t pend_t=-1;        //(the epoch being put together, its parts)
    CompactEpoch pend;
    bool pend_whole=true;
    int pend_parts=0,pend_count=0;
    long long pend_missed=0;
    int64_t last_out=-1;
    double first_s=-1;        //(the first packet's time, s of the stream: its epoch time)
    bool have_pos=false;
    struct Buf
    {
        int ver=-1,total=0,got=0;
        std::vector<uint8_t> d;
        std::vector<bool> have;
    };
    std::map<uint64_t,Buf> bufs;
    CompactDecoderStats s;
    std::function<void(const std::vector<uint8_t>&)> *out=nullptr;
    mutable std::mutex m;
    std::map<int,std::shared_ptr<const Probs>> probs;
    double min_cells=0;

    void emit(const std::vector<uint8_t> &message)
    {
        if(out&&*out)(*out)(rtcm_frame(message));
    }
    void object(int type,int rtype,int key,const std::vector<uint8_t> &d,int pkt_gen,bool pkt_obs)
    {
        (void)key;
        s.objects++;
        if(type==OBJ_CONFIG)
        {
            Config c;
            if(!config_parse(d,c))return;
            cfg=c;
            have_cfg=true;
        }
        else if(type==OBJ_ROSTER)
        {
            Roster r;
            if(!roster_parse(d,r))return;
            (void)pkt_gen;(void)pkt_obs;
            learn(r);
        }
        else if(type==OBJ_RTCM)
        {
            if((rtype==1006)&&(rtcm_type(d)==1005||rtcm_type(d)==1006))have_pos=true;
            emit(d);
        }
        else if(type==OBJ_RAW)
        {
            //(an epoch's MSMs as sent, framed)
            if(out&&*out)
            {
                RtcmReader r;
                r.push(d.data(),d.size());
                std::vector<uint8_t> mm;
                while(r.next(mm))emit(mm);
            }
        }
    }
    void learn(const Roster &r)
    {
        if(!known.count(r.gen))known_order.push_back(r.gen);
        known[r.gen]=r;
        while(known_order.size()>6)
        {
            known.erase(known_order.front());
            known_order.pop_front();
        }
        //(packets that waited for it, in order)
        std::deque<Waiting> w;
        w.swap(waiting);
        for(Waiting &x:w)
        {
            if(roster_for(x.head))obs(x.body,x.head);
            else waiting.push_back(std::move(x));
        }
    }
    //(the roster a packet's coded against: known, or from one known and
    //the change it carries)
    bool roster_for(const Packet &pk)
    {
        auto it=known.find(pk.gen);
        if(it==known.end()&&pk.has_delta)
        {
            auto b=known.find(pk.delta_from);
            if(b!=known.end())
            {
                Roster r=b->second;
                apply_delta(r,pk.gen,pk.delta);
                known_order.push_back(pk.gen);
                known[pk.gen]=r;
                while(known_order.size()>6)
                {
                    known.erase(known_order.front());
                    known_order.pop_front();
                }
                it=known.find(pk.gen);
            }
        }
        if(it==known.end())return false;
        st.roster=it->second;
        return true;
    }
    //(an epoch part, its roster known)
    void obs(const std::vector<uint8_t> &body,const Packet &head)
    {
        if((pend_t>=0)&&(pend_t!=head.t))flush_epoch();
        auto pi=probs.find(body[0]>>6);
        RC rc2;
        rc2.start_dec(*pi->second,body.data()+1,body.size()-1);
        rc2.train=true;
        Packet pk2;
        if(!code_packet(rc2,pk2,st,&st.roster)){s.unparsed++;return;}
        //(its cells into the epoch)
        if(pend_t<0)
        {
            pend_t=pk2.t;
            pend=CompactEpoch();
            pend.t=pk2.t;
            pend.msm=pk2.msm7?7:4;
            pend_whole=true;
            pend_parts=0;
            pend_count=pk2.count;
            pend_missed=0;
        }
        pend_parts++;
        for(const PSat &ps:pk2.sats)
        {
            if(!ps.present)continue;
            bool all=ps.okS;
            for(const PCell &pc:ps.cells)
            {
                if(pc.ok){pend.cells[pc.key]=pc.c;s.cells++;}
                else{all=false;pend_whole=false;s.cells_missed++;pend_missed++;}
            }
            if(all)pend.sats[ps.skey]=ps.s;
        }
        apply_part(st,pk2);
        if(pk2.single||(pk2.idx==pk2.count-1))flush_epoch();
    }
    void flush_epoch()
    {
        if(pend_t<0)return;
        const bool all=pend_whole&&(pend_parts==pend_count)&&(pend_missed==0);
        const double share=(pend.cells.size()+(size_t)pend_missed>0)?(double)pend.cells.size()/(double)(pend.cells.size()+(size_t)pend_missed):0;
        const bool enough=(min_cells<=0)||(all||(share>=min_cells-1e-9));
        if(!enough&&!pend.cells.empty())s.held_back++;
        if(!pend.cells.empty()&&have_cfg&&(cfg.tag==st.tag)&&enough)
        {
            CompactEpoch e=pend;
            //(satellites whose rough values weren't rebuilt: worked out again)
            for(auto it=e.sats.begin();it!=e.sats.end();)
            {
                bool any=false;
                for(const auto &kv:e.cells)if(compact_sat_key(kv.first)==it->first)any=true;
                if(!any)it=e.sats.erase(it);
                else ++it;
            }
            for(const auto &m:compact_write_msm(e,cfg.hdr))emit(m);
            s.epochs++;
            if(!all)s.epochs_partial++;
            if(all&&!s.joined&&have_pos)
            {
                s.joined=true;
                s.joined_at=(pend_t/1000.0)-first_s;
                if(s.joined_at<0)s.joined_at+=604800;
            }
            if(last_out>=0)
            {
                int64_t d=pend_t-last_out;
                if(d<0)d+=WEEK_MS;
                if((d>0)&&(d<=120000))s.every=(int)std::lround(d/1000.0);
            }
            last_out=pend_t;
            s.last_t=pend_t;
        }
        pend_t=-1;
        pend=CompactEpoch();
    }
    void packet(const std::vector<uint8_t> &body)
    {
        if(body.size()<2){s.unparsed++;return;}
        const int table=body[0]>>6,seq=body[0]&63;
        auto pi=probs.find(table);
        if(pi==probs.end())pi=probs.insert({table,table_probs(table)}).first;
        if(!pi->second){s.bad_version++;return;}
        s.packets++;
        if(last_seq>=0)s.lost+=(seq-last_seq-1+64)&63;
        last_seq=seq;
        RC rc;
        rc.start_dec(*pi->second,body.data()+1,body.size()-1);
        Packet pk;
        //(first the header and the slow lane, without the roster; then, if
        //there's an epoch part and its roster is known, again with it)
        const bool ok1=code_packet(rc,pk,st,nullptr);
        if(!ok1){s.unparsed++;return;}
        if(first_s<0&&pk.has_obs)first_s=pk.t/1000.0;
        //(a new stream (its tag): every cell's history goes)
        if(pk.has_obs&&(pk.tag!=st.tag))
        {
            flush_epoch();
            st.cells.clear();
            st.roster=Roster();
            known.clear();
            known_order.clear();
            waiting.clear();
            st.tag=pk.tag;
        }
        for(const Frag &f:pk.frags)
        {
            const uint64_t id=((uint64_t)f.type<<32)|((uint64_t)f.rtype<<16)|(uint64_t)f.key;
            if(f.whole)
            {
                object(f.type,f.rtype,f.key,f.data,pk.gen,pk.has_obs);
                continue;
            }
            Buf &b=bufs[id];
            if((b.ver!=f.ver)||(b.total!=f.total))
            {
                b=Buf();
                b.ver=f.ver;
                b.total=f.total;
                b.d.assign((size_t)f.total,0);
                b.have.assign((size_t)f.total,false);
            }
            for(size_t i=0;i<f.data.size();i++)
            {
                const size_t k=(size_t)f.off+i;
                if(!b.have[k]){b.have[k]=true;b.got++;}
                b.d[k]=f.data[i];
            }
            if(b.got==b.total)
            {
                if(crc16(b.d.data(),b.d.size())==(uint16_t)b.ver)object(f.type,f.rtype,f.key,b.d,pk.gen,pk.has_obs);
                bufs.erase(id);
            }
        }
        if(!pk.has_obs)return;
        if(!roster_for(pk))
        {
            //(its roster not known yet: kept, a minute's worth at most)
            s.unparsed++;
            Waiting w;
            w.body=body;
            w.head=pk;
            waiting.push_back(std::move(w));
            while(waiting.size()>64)waiting.pop_front();
            return;
        }
        obs(body,pk);
    }
};

CompactDecoder::CompactDecoder():p(new Impl){p->out=&on_rtcm;}
CompactDecoder::~CompactDecoder(){delete p;}

void CompactDecoder::push(const uint8_t *data,size_t n)
{
    std::lock_guard<std::mutex> lock(p->m);
    p->min_cells=min_cells;
    p->s.bytes+=(long long)n;
    p->fr.push(data,n);
    std::vector<uint8_t> body;
    while(p->fr.next(body))p->packet(body);
    p->s.bad_crc=p->fr.bad_crc;
    p->s.skipped=p->fr.skipped;
}

CompactDecoderStats CompactDecoder::stats() const
{
    std::lock_guard<std::mutex> lock(p->m);
    return p->s;
}

}
