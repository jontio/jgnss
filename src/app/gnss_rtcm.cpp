//gnss_rtcm: what's in an RTCM 3 stream (a file, or stdin): each message, or
//with --summary how many of each. Reads what gnss/rtcm3 does: MSM4 and MSM7
//(GPS, Galileo, QZSS, BeiDou), 1005/1006, 1033, 1019, 1042, 1044, 1046;
//other messages are counted.
//
//  gnss_rtcm base.rtcm
//  curl -s -H "Ntrip-Version: Ntrip/2.0" http://minipc:2101/GNSS | gnss_rtcm -
//  gnss_rtcm --ntrip positionz-rt.linz.govt.nz:2101/AUCK00NZL0 --login FILE --seconds 600 --record auck.rtcm
//  gnss_rtcm --sourcetable positionz-rt.linz.govt.nz:2101 --near -36.85,174.76

#include "coords.h"
#include "gps_time.h"
#include "ntrip_client.h"
#include "rinex_writer.h"
#include "rtcm3.h"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <set>
#include <thread>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <map>
#include <string>
#include <vector>

using namespace gnss;

//--rinex DIR: a recorded stream's observations as a RINEX 3.05 obs file in
//DIR (DailyObsWriter's: a file a day, every epoch), and its ephemerides as a
//RINEX 3.04 nav file beside it, for gnss_postproc: a base station's stream
//as a rover's (a GeoNet station against another base, its truth its own 1006).
//Each satellite's signals as a base's stream is read for RTK (RtcmEpochs):
//its L1-band signal (GPS's and QZSS's C/A, and their L1C apart; Galileo's
//E1; BeiDou's B1C) and, with signals "all", BeiDou's B1I and every L5-band
//one (L5, E5a, B2a) too; "l1" leaves those out: what an SDR rover tracks.
//LLI bit 0 where the stream's lock time says its carrier phase began again
//(RtcmEpochs's arcs), bit 1 its half cycle flag. Its time is its RTCM 1013s'
//(LINZ's, every 10 s: a recording appended to day after day is right each
//day), else the week given, else the week now
static int rtcm_to_rinex(const std::string &name,const std::string &dir,const std::string &signals,int week_given,int week_now)
{
    const bool all=(signals!="l1");
    FILE *f=fopen(name.c_str(),"rb");
    if(!f)
    {
        fprintf(stderr,"can't read %s\n",name.c_str());
        return 1;
    }
    int week=(week_given>0)?week_given:week_now;
    double tow=NAN;
    bool from_1013=false;
    double arp[3]={0,0,0};
    std::string antenna;
    std::map<char,std::set<std::string>> codes;
    EphemerisStore store;
    double interval=NAN;
    long long epochs=0;
    struct Sig
    {
        RtcmObs o;
        long long arc=0;
    };
    //(each pass: the stream's epochs, each satellite's signals as above)
    auto pass=[&](const std::function<void(int,double,const std::vector<Sig>&)> &each)
    {
        std::rewind(f);
        RtcmReader rd;
        RtcmEpochs a,b;
        a.keep_l5=all;
        b.bds_b1i=true;
        a.week_hint=b.week_hint=week;
        a.tow_hint=b.tow_hint=tow;
        int last_week=0;
        auto out=[&](const RtcmEpoch &ea,const RtcmEpoch *eb)
        {
            std::vector<Sig> v;
            for(size_t i=0;i<ea.obs.size();i++)v.push_back({ea.obs[i],(i<ea.arc.size())?ea.arc[i]:0});
            for(size_t i=0;i<ea.obs5.size();i++)v.push_back({ea.obs5[i],(i<ea.arc5.size())?ea.arc5[i]:0});
            //(BeiDou's B1I: the second reader's, its arcs its own)
            if(eb&&(eb->tow==ea.tow))for(size_t i=0;i<eb->obs.size();i++)
                if(eb->obs[i].sat.system==System::BeiDou)v.push_back({eb->obs[i],(i<eb->arc.size())?eb->arc[i]:0});
            a.week_hint=b.week_hint=last_week=ea.week;
            a.tow_hint=b.tow_hint=ea.tow;
            each(ea.week,ea.tow,v);
        };
        uint8_t buf[65536];
        size_t n;
        std::vector<uint8_t> m;
        while((n=fread(buf,1,sizeof(buf),f))>0)
        {
            rd.push(buf,n);
            while(rd.next(m))
            {
                const int type=rtcm_type(m);
                //(each 1013 the time again: a recording appended to over
                //days (--ntrip-record) has a session a day, its week the
                //1013's, not the first one's run on)
                int wk13;
                double tw13;
                if((type==1013)&&rtcm_read_1013(m,wk13,tw13))
                {
                    a.week_hint=b.week_hint=last_week=wk13;
                    a.tow_hint=b.tow_hint=tw13;
                    continue;
                }
                if((type==1019)||(type==1042)||(type==1044)||(type==1046))
                {
                    Ephemeris e;
                    const int wk=(last_week>0)?last_week:week;
                    if((type==1019)?rtcm_read_1019(m,wk,e):((type==1044)?rtcm_read_1044(m,wk,e):((type==1046)?rtcm_read_1046(m,wk,e):rtcm_read_1042(m,e))))store.add_if_new(e);
                }
                RtcmEpoch ea,eb;
                const bool gb=all&&b.push(m,eb);
                if(a.push(m,ea))out(ea,gb?&eb:nullptr);
                if(a.have_position)for(int j=0;j<3;j++)arp[j]=a.arp[j];
                if(a.have_descriptor)antenna=a.antenna;
            }
        }
        RtcmEpoch ea,eb;
        const bool gb=all&&b.flush(eb);
        if(a.flush(ea))out(ea,gb?&eb:nullptr);
    };
    //(its time: the first 1013's)
    {
        RtcmReader pr;
        uint8_t pb[65536];
        size_t pk;
        std::vector<uint8_t> pm;
        while(!from_1013&&((pk=fread(pb,1,sizeof(pb),f))>0))
        {
            pr.push(pb,pk);
            while(pr.next(pm))
            {
                int wk;
                double tw;
                if((rtcm_type(pm)==1013)&&rtcm_read_1013(pm,wk,tw))
                {
                    week=wk;
                    tow=tw;
                    from_1013=true;
                    break;
                }
            }
        }
    }
    //(the first pass: the signals there are, for the header's types; the
    //epochs' spacing; the station's position and antenna; the ephemerides)
    double t_prev=NAN;
    pass([&](int w,double t,const std::vector<Sig> &v)
    {
        for(const Sig &s:v)if(!s.o.code.empty())codes[s.o.sat.qzss()?'J':system_letter(s.o.sat.system)].insert(s.o.code);
        const double ta=w*604800.0+t;
        if(std::isfinite(t_prev)&&(ta>t_prev+1e-3)&&!(ta-t_prev>=interval))interval=ta-t_prev;
        t_prev=ta;
        epochs++;
    });
    if(!epochs)
    {
        fclose(f);
        fprintf(stderr,"%s: no MSM epochs in it\n",name.c_str());
        return 1;
    }
    DailyObsWriter w;
    w.marker="RTCM";
    w.receiver="gnss_rtcm";
    w.antenna=antenna;
    for(int j=0;j<3;j++)w.approx[j]=arp[j];
    for(const auto &kv:codes)
    {
        std::vector<std::string> &t=w.types[kv.first];
        for(const std::string &c:kv.second)for(const char *k:{"C","L","D","S"})t.push_back(k+c);
    }
    w.log=[](const std::string &x){fprintf(stderr,"%s\n",x.c_str());};
    std::error_code ec;
    std::filesystem::create_directories(dir,ec);
    std::string err;
    if(!w.open(dir,std::isfinite(interval)?interval:1.0,err))
    {
        fclose(f);
        fprintf(stderr,"%s\n",err.c_str());
        return 1;
    }
    std::map<std::pair<SatId,std::string>,long long> last_arc;
    long long n_sig=0,n_phase=0,n_lli=0;
    std::set<std::string> files;
    pass([&](int wk,double t,const std::vector<Sig> &v)
    {
        std::vector<ObsSignal> sig;
        for(const Sig &s:v)
        {
            if(s.o.code.empty())continue;
            ObsSignal x;
            x.sat=s.o.sat;
            x.code=s.o.code;
            x.C=s.o.C;
            x.L=s.o.L;
            x.D=s.o.D;
            x.S=s.o.S;
            long long &was=last_arc[{s.o.sat,s.o.code}];
            if(std::isfinite(x.L))
            {
                x.lli=((s.arc!=was)?1:0)|(s.o.half?2:0);
                was=s.arc;
                n_phase++;
                n_lli+=x.lli&1;
            }
            sig.push_back(x);
            n_sig++;
        }
        w.write(wk,t,sig);
        files.insert(w.filename());
    });
    w.close();
    fclose(f);
    //(and its ephemerides)
    std::string navs;
    if(store.size())
    {
        std::filesystem::path p(name);
        const std::string nav=dir+"/"+p.stem().string()+".nav";
        if(write_rinex3_nav(nav,store,err))navs=nav;
        else fprintf(stderr,"%s\n",err.c_str());
    }
    std::string types;
    for(const auto &kv:codes)
    {
        types+=std::string(types.empty()?"":"; ")+kv.first;
        for(const std::string &c:kv.second)types+=" "+c;
    }
    printf("%lld epochs (%s s apart), %lld signals (%lld with a carrier phase, %lld new arcs), time from %s: %s\n",epochs,std::isfinite(interval)?std::to_string(interval).c_str():"?",
           n_sig,n_phase,n_lli,from_1013?"its RTCM 1013":((week_given>0)?"--week":"the week now"),types.c_str());
    for(const std::string &x:files)printf("obs: %s\n",x.c_str());
    if(!navs.empty())printf("nav: %s (%zu ephemerides)\n",navs.c_str(),store.size());
    return 0;
}

int main(int argc,char *argv[])
{
    std::string name,ntrip,login,record,table,rinex,rinex_signals="all";
    bool summary=false;
    int week_given=0;
    double seconds=0,near[2]={NAN,NAN};
    const char *use="usage: gnss_rtcm [--summary] FILE|-\n"
                    "       gnss_rtcm [--summary] --ntrip HOST[:PORT]/MOUNT [--login FILE] [--seconds S] [--record FILE]\n"
                    "       gnss_rtcm --sourcetable HOST[:PORT] [--near LAT,LON]\n"
                    "       gnss_rtcm FILE --rinex DIR [--rinex-signals all|l1] [--week W]\n\n"
                    "what's in an RTCM 3 stream: each message (an MSM's signals and C/N0s), or how many of each.\n"
                    "--login FILE: the caster's user and password, a line each (they're not printed)\n"
                    "--rinex DIR: a recorded stream's observations as a RINEX 3.05 obs file in DIR and its\n"
                    "ephemerides as a RINEX 3.04 nav file there (for gnss_postproc: a base's stream as a\n"
                    "rover's). Each satellite's L1-band signal (GPS's and QZSS's C/A and L1C, Galileo's E1,\n"
                    "BeiDou's B1C) and with all (the default) BeiDou's B1I and the L5 band too (L5, E5a,\n"
                    "B2a); l1: what an SDR rover tracks. LLI from its lock times. Its time is its RTCM\n"
                    "1013's, else --week's, else the week now\n";
    for(int i=1;i<argc;i++)
    {
        const std::string a=argv[i];
        auto next=[&]()->std::string{if(i+1>=argc){fprintf(stderr,"%s",use);exit(1);}return argv[++i];};
        if(a=="--summary")summary=true;
        else if(a=="--ntrip")ntrip=next();
        else if(a=="--login")login=next();
        else if(a=="--record")record=next();
        else if(a=="--seconds")seconds=atof(next().c_str());
        else if(a=="--sourcetable")table=next();
        else if(a=="--rinex")rinex=next();
        else if(a=="--rinex-signals")
        {
            rinex_signals=next();
            if((rinex_signals!="all")&&(rinex_signals!="l1"))
            {
                fprintf(stderr,"--rinex-signals is all or l1\n");
                return 1;
            }
        }
        else if(a=="--week")week_given=atoi(next().c_str());
        else if(a=="--near")
        {
            if(sscanf(next().c_str(),"%lf,%lf",&near[0],&near[1])!=2)
            {
                fprintf(stderr,"--near needs LAT,LON\n");
                return 1;
            }
        }
        else if((a=="-h")||(a=="--help"))
        {
            printf("%s",use);
            return 0;
        }
        else name=a;
    }
    //(a caster's mounts, nearest first with --near)
    if(!table.empty())
    {
        std::string host=table;
        int port=2101;
        const size_t c=host.rfind(':');
        if(c!=std::string::npos)
        {
            port=atoi(host.c_str()+c+1);
            host=host.substr(0,c);
        }
        std::vector<NtripClient::Mount> ms;
        std::string err;
        if(!NtripClient::sourcetable(host,port,ms,err))
        {
            fprintf(stderr,"%s\n",err.c_str());
            return 1;
        }
        auto dist=[&](const NtripClient::Mount &m)
        {
            if(!std::isfinite(near[0]))return 0.0;
            double a[3],b[3];
            lla_to_ecef(near[0],near[1],0,a[0],a[1],a[2]);
            lla_to_ecef(m.lat,m.lon,0,b[0],b[1],b[2]);
            return std::sqrt((a[0]-b[0])*(a[0]-b[0])+(a[1]-b[1])*(a[1]-b[1])+(a[2]-b[2])*(a[2]-b[2]))/1000;
        };
        if(std::isfinite(near[0]))std::sort(ms.begin(),ms.end(),[&](const NtripClient::Mount &x,const NtripClient::Mount &y){return dist(x)<dist(y);});
        for(const NtripClient::Mount &m:ms)
            printf("%-12s %8.3f %8.3f %s %-24s %s %s%s\n",m.name.c_str(),m.lat,m.lon,std::isfinite(near[0])?(std::to_string((int)std::lround(dist(m)))+" km").c_str():"",
                   m.identifier.c_str(),m.format.c_str(),m.nav_system.c_str(),m.nmea?" (needs a GGA)":"");
        return 0;
    }
    if(name.empty()&&ntrip.empty())
    {
        fprintf(stderr,"%s",use);
        return 1;
    }
    if(!rinex.empty())
    {
        if(name.empty()||(name=="-")||!ntrip.empty())
        {
            fprintf(stderr,"--rinex is for a file\n");
            return 1;
        }
        int wn=0;
        double tw;
        const std::time_t t=std::time(nullptr);
        const std::tm *u=std::gmtime(&t);
        gps_time_from_calendar(u->tm_year+1900,u->tm_mon+1,u->tm_mday,u->tm_hour,u->tm_min,u->tm_sec,wn,tw);
        return rtcm_to_rinex(name,rinex,rinex_signals,week_given,wn);
    }
    FILE *f=nullptr;
    if(ntrip.empty())
    {
        f=(name=="-")?stdin:fopen(name.c_str(),"rb");
        if(!f)
        {
            fprintf(stderr,"can't read %s\n",name.c_str());
            return 1;
        }
    }
    //(from a caster: the client's bytes through a buffer)
    std::unique_ptr<NtripClient> client;
    std::mutex bm;
    std::vector<uint8_t> bytes_in;
    if(!ntrip.empty())
    {
        NtripClient::Settings cs;
        if(!NtripClient::parse_target(ntrip,cs.host,cs.port,cs.mount))
        {
            fprintf(stderr,"--ntrip needs HOST[:PORT]/MOUNT\n");
            return 1;
        }
        if(!login.empty())
        {
            FILE *lf=fopen(login.c_str(),"r");
            if(!lf)
            {
                fprintf(stderr,"can't read %s\n",login.c_str());
                return 1;
            }
            char l1[256]={0},l2[256]={0};
            if(!fgets(l1,sizeof(l1),lf)||!fgets(l2,sizeof(l2),lf))
            {
                fclose(lf);
                fprintf(stderr,"%s needs two lines: the user, then the password\n",login.c_str());
                return 1;
            }
            fclose(lf);
            auto trim=[](char *x){std::string v(x);while(!v.empty()&&((v.back()=='\n')||(v.back()=='\r')||(v.back()==' ')))v.pop_back();return v;};
            cs.user=trim(l1);
            cs.password=trim(l2);
        }
        cs.record_file=record;
        client.reset(new NtripClient(cs,[](const std::string &x){fprintf(stderr,"%s\n",x.c_str());}));
        client->on_data=[&](const uint8_t *d,size_t n){std::lock_guard<std::mutex> l(bm);bytes_in.insert(bytes_in.end(),d,d+n);};
        client->start();
    }
    const auto t_start=std::chrono::steady_clock::now();
    //(the ephemerides' 10 and 12 bit weeks put in today's era)
    int week_now=0;
    {
        const std::time_t t=std::time(nullptr);
        const std::tm *u=std::gmtime(&t);
        double tow;
        gps_time_from_calendar(u->tm_year+1900,u->tm_mon+1,u->tm_mday,u->tm_hour,u->tm_min,u->tm_sec,week_now,tow);
    }
    RtcmReader rd;
    std::map<int,long long> count;
    std::vector<uint8_t> m;
    uint8_t buf[65536];
    size_t n;
    auto more=[&]()->bool
    {
        if(f)return (n=fread(buf,1,sizeof(buf),f))>0;
        while(true)
        {
            if((seconds>0)&&(std::chrono::duration<double>(std::chrono::steady_clock::now()-t_start).count()>=seconds))return false;
            {
                std::lock_guard<std::mutex> l(bm);
                if(!bytes_in.empty())
                {
                    n=std::min(sizeof(buf),bytes_in.size());
                    std::copy(bytes_in.begin(),bytes_in.begin()+(long)n,buf);
                    bytes_in.erase(bytes_in.begin(),bytes_in.begin()+(long)n);
                    return true;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    };
    while(more())
    {
        rd.push(buf,n);
        while(rd.next(m))
        {
            const int type=rtcm_type(m);
            count[type]++;
            if(summary)continue;
            RtcmMsm x;
            if(rtcm_read_msm(m,x))
            {
                const double s=x.tow_ms/1000.0;
                printf("%d station %d %s %.3f s of the week%s:",x.type,x.station,x.qzss?"QZSS":((x.system==System::Galileo)?"Galileo":((x.system==System::BeiDou)?"BeiDou":"GPS")),
                       s,x.more?" (more this epoch)":"");
                //(each satellite's signals: code and C/N0)
                SatId last;
                for(const RtcmObs &o:x.obs)
                {
                    if(!(o.sat==last))printf(" %s",o.sat.str().c_str());
                    last=o.sat;
                    printf(" %s:%.0f",o.code.empty()?("sig"+std::to_string(o.sig)).c_str():o.code.c_str(),o.S);
                }
                printf("\n");
                continue;
            }
            int st;
            double xyz[3],h;
            if(((type==1005)||(type==1006))&&rtcm_read_1006(m,st,xyz,h))
            {
                double lat,lon,hh;
                ecef_to_lla(xyz[0],xyz[1],xyz[2],lat,lon,hh);
                printf("%d station %d at ECEF %.4f %.4f %.4f (%.9f %.9f %.3f m), antenna height %.4f m\n",type,st,xyz[0],xyz[1],xyz[2],lat,lon,hh,h);
                continue;
            }
            std::string ant,rcv,fw;
            if((type==1033)&&rtcm_read_1033(m,st,ant,rcv,fw))
            {
                printf("1033 station %d antenna \"%s\" receiver \"%s\" firmware \"%s\"\n",st,ant.c_str(),rcv.c_str(),fw.c_str());
                continue;
            }
            int mjd,sod,nc;
            std::string text;
            if((type==1029)&&rtcm_read_1029(m,st,mjd,sod,text,&nc))
            {
                //(its text as it is, control characters as ?; and the datum it says, if it's one)
                for(char &c:text)if((unsigned char)c<0x20)c='?';
                std::string dn;
                const int k=rtcm_text_datum(text,dn);
                printf("1029 station %d MJD %d %05d s (UTC) %d characters \"%s\"%s\n",st,mjd,sod,nc,text.c_str(),
                       (k>0)?(": the datum "+dn).c_str():((k<0)?": a datum not known here":""));
                continue;
            }
            Ephemeris e;
            if(((type==1019)&&rtcm_read_1019(m,week_now,e))||((type==1042)&&rtcm_read_1042(m,e))||((type==1044)&&rtcm_read_1044(m,week_now,e))||((type==1046)&&rtcm_read_1046(m,week_now,e)))
            {
                printf("%d %s IOD %d toe %.0f s of week %d, health %d\n",type,e.sat.str().c_str(),(int)std::lround(e.iode),e.toe,e.week,e.health);
                continue;
            }
            printf("%d (%zu bytes)\n",type,m.size());
        }
    }
    if(f&&(f!=stdin))fclose(f);
    if(client)client->stop();
    printf("messages:");
    for(const auto &kv:count)printf(" %d x%lld",kv.first,kv.second);
    printf("; %lld bad CRCs, %lld bytes not in frames\n",rd.bad_crc,rd.skipped);
    return 0;
}
