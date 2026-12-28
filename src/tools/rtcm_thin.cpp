//rtcm_thin: what an RTCM 3 base stream costs, and the stream thinned with
//standard RTCM only (research, 10 December 2026: corrections over a slow radio link such as LoRa).
//
//  rtcm_thin stats IN
//      bytes a second by message type (frames: 6 bytes of framing each), over
//      the stream's span (its MSM epochs, first to last, plus one interval)
//  rtcm_thin thin IN OUT [options]
//      --msm 4|7        the MSMs re-encoded as MSM4 (or MSM7); else as sent
//      --sys LETTERS    the systems kept: G E C J (R: GLONASS, as sent)
//      --sig SET        each satellite's signals kept: all (default); l1 (its
//                       L1-band signal: GPS/QZSS C/A, Galileo E1, BeiDou
//                       B1C, rtcm_l1_rank's best); sdr (l1 and GPS/QZSS L1C:
//                       what our SDR rover uses); lc29h (L1 C/A, E1, B1I and
//                       the L5 band: L5, E5a, B2a, rtcm_l5_rank's best)
//      --every S        the observations every S s only (GPS time a multiple of S)
//      --pos-every S    1005/1006 at most every S s
//      --desc-every S   1007/1008/1033 and 1230 at most every S s
//      --no-eph         no ephemerides (1019 1020 1041 1042 1044 1045 1046)
//      --drop LIST      these message types left out (e.g. 1013,1230)
//  rtcm_thin rinex OBS NAV OUT --pos X,Y,Z [--msm 4|7] [--lc29h]
//      a RINEX obs file (our receiver's own) as our base sends it (RtcmBase:
//      MSMs, 1006 every 10 s, 1033 every 30 s, GPS/QZSS/Galileo ephemerides
//      when new and every 60 s), as the caster serves it
//
//Re-encoded MSMs are rtcm_msm's (src/gnss/rtcm3.cpp), a system's satellites
//split across messages so no message has more than 64 cells, the multiple
//message bit set on all but an epoch's last.

#include "rinex_nav.h"
#include "rinex_obs.h"
#include "rtcm3.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <set>
#include <string>
#include <vector>

using namespace gnss;

static std::vector<uint8_t> read_file(const char *name)
{
    std::vector<uint8_t> d;
    FILE *f=fopen(name,"rb");
    if(!f)return d;
    uint8_t b[65536];
    size_t n;
    while((n=fread(b,1,sizeof(b),f))>0)d.insert(d.end(),b,b+n);
    fclose(f);
    return d;
}

static std::vector<std::vector<uint8_t>> messages(const std::vector<uint8_t> &d)
{
    RtcmReader r;
    r.push(d.data(),d.size());
    std::vector<std::vector<uint8_t>> out;
    std::vector<uint8_t> m;
    while(r.next(m))out.push_back(m);
    return out;
}

static bool is_glonass_msm(int t){return (t>=1081)&&(t<=1087);}
static bool is_msm(int t){return (t>=1071)&&(t<=1127)&&((t%10)>=1)&&((t%10)<=7);}

//an MSM's epoch as GPS milliseconds of the week (-1 if not an MSM)
static long long msm_gps_ms(const std::vector<uint8_t> &m)
{
    int type=0,st=0;
    uint32_t ep=0;
    bool more=false;
    if(!rtcm_msm_header(m,type,st,ep,more))return -1;
    long long ms=ep;
    const int base=(type/10)*10;
    if(base==1120)ms+=14000;
    else if(base==1080)
    {
        //(GLONASS: 3 bits day of week, 27 bits time of day in Moscow time, UTC+3 h)
        const long long dow=(ep>>27)&7,tod=ep&((1u<<27)-1);
        ms=dow*86400000LL+tod-10800000LL+18000LL;
    }
    const long long W=604800000LL;
    ms%=W;
    if(ms<0)ms+=W;
    return ms;
}

static void stats(const char *in)
{
    const std::vector<uint8_t> d=read_file(in);
    const auto ms=messages(d);
    std::map<int,long long> bytes,count;
    std::set<long long> epochs;
    long long first=-1,last=-1,total=0;
    std::map<long long,long long> per_epoch;//(MSM bytes an epoch)
    long long prev=-1;
    double step=1e18;
    for(const auto &m:ms)
    {
        const int t=rtcm_type(m);
        bytes[t]+=(long long)m.size()+6;
        count[t]++;
        total+=(long long)m.size()+6;
        if(is_msm(t)&&!is_glonass_msm(t))
        {
            const long long e=msm_gps_ms(m);
            if(first<0)first=e;
            if(e!=prev)
            {
                if((prev>=0)&&(e>prev))step=std::min(step,(double)(e-prev));
                prev=e;
            }
            last=e;
            epochs.insert(e);
        }
        if(is_msm(t))per_epoch[msm_gps_ms(m)]+=(long long)m.size()+6;
    }
    if(!(step<1e17))step=1000;
    const double span=(last-first+step)/1000.0;
    printf("%s: %zu bytes in, %lld in frames, %zu MSM epochs over %.0f s (every %.0f s)\n",in,d.size(),total,epochs.size(),span,step/1000);
    printf("type      count  bytes/frame   bytes/s   share\n");
    for(const auto &kv:bytes)
        printf("%4d %10lld %12.1f %9.1f %6.1f%%\n",kv.first,count[kv.first],(double)kv.second/count[kv.first],kv.second/span,100.0*kv.second/total);
    printf("total                       %9.1f B/s  (%.0f bit/s)\n",total/span,8*total/span);
    std::vector<long long> pe;
    for(const auto &kv:per_epoch)pe.push_back(kv.second);
    std::sort(pe.begin(),pe.end());
    if(!pe.empty())printf("MSM bytes an epoch (all systems' messages): median %lld, max %lld\n",pe[pe.size()/2],pe.back());
}

struct ThinOpt
{
    int msm=0;                 //0: as sent
    std::string sys="GECJR";
    std::string sig="all";
    double every=0,pos_every=0,desc_every=0;
    bool no_eph=false;
    std::set<int> drop;
};

static char sys_letter(const RtcmMsm &m)
{
    if(m.qzss)return 'J';
    switch(m.system)
    {
    case System::GPS:return 'G';
    case System::Galileo:return 'E';
    case System::BeiDou:return 'C';
    default:return '?';
    }
}

//an epoch's cells kept by --sig
static std::vector<RtcmObs> pick(const std::vector<RtcmObs> &all,const std::string &sig)
{
    if(sig=="all")
    {
        std::vector<RtcmObs> o;
        for(const RtcmObs &x:all)if(!x.code.empty())o.push_back(x);
        return o;
    }
    const bool b1i=(sig=="lc29h");
    std::map<std::pair<SatId,int>,const RtcmObs*> best;//(satellite, 0 L1 1 L1C 2 L5)
    std::map<std::pair<SatId,int>,int> rank;
    for(const RtcmObs &x:all)
    {
        if(x.code.empty())continue;
        int band=-1,r=-1;
        const int r1=rtcm_l1_rank(x,b1i),r5=rtcm_l5_rank(x);
        if(r1>=0){band=x.l1c?1:0;r=r1;}
        else if(r5>=0){band=2;r=r5;}
        if(band<0)continue;
        if((band==1)&&(sig!="sdr"))continue;
        if((band==2)&&(sig!="lc29h"))continue;
        const auto k=std::make_pair(x.sat,band);
        if(!best.count(k)||(r<rank[k])){best[k]=&x;rank[k]=r;}
    }
    std::vector<RtcmObs> o;
    for(const auto &kv:best)o.push_back(*kv.second);
    return o;
}

//an epoch's cells as MSMs: a system's satellites split so each message has at
//most 64 cells, the multiple message bit on all but the last
static std::vector<std::vector<uint8_t>> encode_epoch(int msm,int station,double tow,const std::vector<RtcmObs> &obs)
{
    std::map<char,std::map<int,std::vector<RtcmObs>>> by;//(system, satellite id)
    for(const RtcmObs &o:obs)
    {
        const char s=o.sat.qzss()?'J':(o.sat.system==System::GPS)?'G':(o.sat.system==System::Galileo)?'E':(o.sat.system==System::BeiDou)?'C':'?';
        if(s=='?')continue;
        by[s][o.sat.prn].push_back(o);
    }
    std::vector<std::vector<uint8_t>> out;
    for(const char s:std::string("GEJC"))
    {
        auto it=by.find(s);
        if(it==by.end())continue;
        std::set<std::string> sigs;
        for(const auto &kv:it->second)for(const RtcmObs &o:kv.second)sigs.insert(o.code);
        const size_t per=std::max<size_t>(1,64/std::max<size_t>(1,sigs.size()));
        std::vector<RtcmObs> chunk;
        size_t n=0;
        for(const auto &kv:it->second)
        {
            chunk.insert(chunk.end(),kv.second.begin(),kv.second.end());
            if(++n==per)
            {
                for(auto &m:rtcm_msm(msm,station,0,tow,chunk))out.push_back(m);
                chunk.clear();
                n=0;
            }
        }
        if(!chunk.empty())for(auto &m:rtcm_msm(msm,station,0,tow,chunk))out.push_back(m);
    }
    for(size_t i=0;i<out.size();i++)
    {
        if(out[i].size()>6)
        {
            if(i+1<out.size())out[i][6]|=0x02;
            else out[i][6]&=(uint8_t)~0x02;
        }
    }
    return out;
}

static int thin(const char *in,const char *outname,const ThinOpt &opt)
{
    const auto ms=messages(read_file(in));
    FILE *f=fopen(outname,"wb");
    if(!f){fprintf(stderr,"can't write %s\n",outname);return 1;}
    auto put=[&](const std::vector<uint8_t> &m){const auto fr=rtcm_frame(m);fwrite(fr.data(),1,fr.size(),f);};
    static const std::set<int> eph={1019,1020,1041,1042,1044,1045,1046};
    static const std::set<int> desc={1007,1008,1033,1230};
    double now=-1e18,t_pos=-1e18,t_desc=-1e18;
    //(the open epoch: its key, messages)
    long long key=-1;
    std::vector<std::vector<uint8_t>> held;
    int station=0;
    long long kept_ep=0,all_ep=0;
    auto keep_epoch=[&](long long k){return !(opt.every>0)||((k%(long long)std::llround(opt.every*1000))==0);};
    auto flush=[&]()
    {
        if(held.empty())return;
        all_ep++;
        if(keep_epoch(key))
        {
            kept_ep++;
            const bool as_sent=(opt.msm==0)&&(opt.sig=="all");
            if(as_sent)
            {
                for(const auto &m:held)
                {
                    const int t=rtcm_type(m);
                    char s='?';
                    RtcmMsm x;
                    if(is_glonass_msm(t))s='R';
                    else if(rtcm_read_msm(m,x))s=sys_letter(x);
                    if(opt.sys.find(s)!=std::string::npos)put(m);
                }
            }
            else
            {
                std::vector<RtcmObs> all;
                int msm=opt.msm?opt.msm:4;
                std::vector<std::vector<uint8_t>> glo;
                for(const auto &m:held)
                {
                    const int t=rtcm_type(m);
                    if(is_glonass_msm(t)){if(opt.sys.find('R')!=std::string::npos)glo.push_back(m);continue;}
                    RtcmMsm x;
                    if(!rtcm_read_msm(m,x))continue;
                    if(!opt.msm)msm=t%10;
                    if(opt.sys.find(sys_letter(x))==std::string::npos)continue;
                    station=x.station;
                    all.insert(all.end(),x.obs.begin(),x.obs.end());
                }
                for(const auto &m:glo)put(m);
                const auto o=pick(all,opt.sig);
                for(const auto &m:encode_epoch(msm,station,key/1000.0,o))put(m);
            }
        }
        held.clear();
    };
    for(const auto &m:ms)
    {
        const int t=rtcm_type(m);
        if(is_msm(t))
        {
            const long long k=msm_gps_ms(m);
            if((k!=key)&&!held.empty())flush();
            key=k;
            now=k/1000.0;
            held.push_back(m);
            int type=0,st=0;
            uint32_t ep=0;
            bool more=false;
            if(rtcm_msm_header(m,type,st,ep,more)&&!more)flush();
            continue;
        }
        if(opt.drop.count(t))continue;
        if(opt.no_eph&&eph.count(t))continue;
        if((t==1005)||(t==1006))
        {
            if((opt.pos_every>0)&&(now-t_pos<opt.pos_every-0.5))continue;
            t_pos=now;
        }
        if(desc.count(t))
        {
            static std::map<int,double> last;
            auto it=last.find(t);
            if((opt.desc_every>0)&&(it!=last.end())&&(now-it->second<opt.desc_every-0.5))continue;
            last[t]=now;
            (void)t_desc;
        }
        put(m);
    }
    flush();
    fclose(f);
    fprintf(stderr,"%lld of %lld epochs kept\n",kept_ep,all_ep);
    return 0;
}

static int from_rinex(const char *obs,const char *nav,const char *outname,const double pos[3],int msm,bool lc29h)
{
    RinexObsReader r;
    if(lc29h)r.band2_l5=true;
    std::string err;
    if(!r.open(obs,err)){fprintf(stderr,"%s\n",err.c_str());return 1;}
    EphemerisStore store;
    if(!read_rinex_nav(nav,store,err)){fprintf(stderr,"%s\n",err.c_str());return 1;}
    RtcmBase b;
    b.msm=msm;
    b.set_position(pos,0);
    b.antenna="ANTENNA NONE";
    FILE *f=fopen(outname,"wb");
    if(!f)return 1;
    int week;
    double tow;
    std::vector<ObsValue> ov,ov2;
    long long n=0;
    while(r.next(week,tow,ov,lc29h?&ov2:nullptr))
    {
        //(each satellite's ephemeris valid now)
        std::vector<Ephemeris> e;
        for(const ObsValue &o:ov)
        {
            const Ephemeris *p=store.closest(o.sat,week,tow);
            if(p)e.push_back(*p);
        }
        b.set_ephemerides(e);
        std::vector<uint8_t> fr;
        if(lc29h)
        {
            std::vector<ObsSignal> s;
            auto add=[&](const std::vector<ObsValue> &v,int band)
            {
                for(const ObsValue &o:v)
                {
                    ObsSignal x;
                    x.sat=o.sat;
                    const char sl=o.sat.qzss()?'J':(o.sat.system==System::GPS)?'G':(o.sat.system==System::Galileo)?'E':'C';
                    x.code=(band==1)?((sl=='C')?"2I":"1C"):((sl=='C')?"5P":"5Q");
                    x.C=o.C;x.L=o.L;x.D=o.D;x.S=o.S;x.lli=o.lli;
                    s.push_back(x);
                }
            };
            add(ov,1);
            add(ov2,2);
            fr=b.epoch_signals(week,tow,s);
        }
        else fr=b.epoch(week,tow,ov);
        fwrite(fr.data(),1,fr.size(),f);
        n++;
    }
    fclose(f);
    fprintf(stderr,"%lld epochs\n",n);
    return 0;
}

int main(int argc,char **argv)
{
    if(argc<3)
    {
        fprintf(stderr,"usage: rtcm_thin stats IN | thin IN OUT [options] | rinex OBS NAV OUT --pos X,Y,Z [--msm 4|7] [--lc29h]\n");
        return 1;
    }
    const std::string cmd=argv[1];
    if(cmd=="stats"){stats(argv[2]);return 0;}
    if((cmd=="thin")&&(argc>=4))
    {
        ThinOpt o;
        for(int i=4;i<argc;i++)
        {
            const std::string a=argv[i];
            auto next=[&]()->std::string{return (i+1<argc)?argv[++i]:"";};
            if(a=="--msm")o.msm=atoi(next().c_str());
            else if(a=="--sys")o.sys=next();
            else if(a=="--sig")o.sig=next();
            else if(a=="--every")o.every=atof(next().c_str());
            else if(a=="--pos-every")o.pos_every=atof(next().c_str());
            else if(a=="--desc-every")o.desc_every=atof(next().c_str());
            else if(a=="--no-eph")o.no_eph=true;
            else if(a=="--drop")
            {
                std::string l=next();
                size_t p=0;
                while(p<l.size())
                {
                    size_t q=l.find(',',p);
                    if(q==std::string::npos)q=l.size();
                    o.drop.insert(atoi(l.substr(p,q-p).c_str()));
                    p=q+1;
                }
            }
            else{fprintf(stderr,"unknown option %s\n",a.c_str());return 1;}
        }
        return thin(argv[2],argv[3],o);
    }
    if((cmd=="rinex")&&(argc>=5))
    {
        double pos[3]={0,0,0};
        int msm=4;
        bool lc=false;
        for(int i=5;i<argc;i++)
        {
            const std::string a=argv[i];
            if((a=="--pos")&&(i+1<argc))sscanf(argv[++i],"%lf,%lf,%lf",&pos[0],&pos[1],&pos[2]);
            else if((a=="--msm")&&(i+1<argc))msm=atoi(argv[++i]);
            else if(a=="--lc29h")lc=true;
        }
        return from_rinex(argv[2],argv[3],argv[4],pos,msm,lc);
    }
    fprintf(stderr,"unknown command\n");
    return 1;
}
