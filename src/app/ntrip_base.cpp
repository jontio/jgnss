#include "ntrip_base.h"
#include "coords.h"
#include "octave_compat.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace gnss {

namespace {
std::string fmtd(const char *f,double a,double b,double c)
{
    char buf[200];
    snprintf(buf,sizeof(buf),f,a,b,c);
    return buf;
}
}

NtripBase::NtripBase()
{
}

NtripBase::~NtripBase()
{
    stop();
}

bool NtripBase::start(const Settings &s,std::string &error)
{
    set=s;
    base.msm=s.msm;
    base.station=s.station;
    base.eph_gps=s.eph_gps;
    base.eph_qzss=s.eph_qzss;
    base.eph_galileo=s.eph_galileo;
    base.eph_beidou=s.eph_beidou;
    //(the datum its position is in, said in RTCM 1029: --base-datum-out's;
    //else, with its position its own fixes' (surveyed, or the state's
    //surveyed before: no --base), theirs, WGS84 now; else (--base alone)
    //none said: it isn't known)
    datum_said=!s.datum_out.empty()?s.datum_out:(!s.have_position?std::string("WGS84"):std::string());
    base.text=datum_said.empty()?std::string():rtcm_datum_text(datum_said);
    if(!s.rtcm_filename.empty())
    {
        file=(s.rtcm_filename=="-")?stdout:fopen(s.rtcm_filename.c_str(),"wb");
        if(!file)
        {
            error="can't write "+s.rtcm_filename;
            return false;
        }
    }
    if(!s.compact_out.empty())
    {
        CompactLinkSpec ls;
        if(!compact_link_parse(s.compact_out,ls,error))return false;
        compact_tx.reset(new CompactSender);
        compact_tx->set=s.compact;
        compact_tx->log=log;
        if(!compact_tx->start(ls,error))
        {
            error="--compact-out "+s.compact_out+": "+error;
            compact_tx.reset();
            return false;
        }
    }
    if(s.caster)
    {
        NtripCaster::Settings cs=s.caster_settings;
        const int m=(s.msm==7)?7:4;
        cs.format_details="1006(10),1033(30)";
        for(int b:{1070,1090,1110,1120})cs.format_details+=","+std::to_string(b+m)+"(1)";
        if(s.eph_gps)cs.format_details+=",1019(60)";
        if(s.eph_qzss)cs.format_details+=",1044(60)";
        if(s.eph_galileo)cs.format_details+=",1046(60)";
        if(s.eph_beidou)cs.format_details+=",1042(60)";
        if(!base.text.empty())cs.format_details+=",1029(30)";
        if(!caster.start(cs,error))return false;
    }
    if(!base.text.empty())
        say("RTCM base: its positions said to be in "+datum_said+
            (s.datum_out.empty()?std::string(", its own fixes' (surveyed; --base-datum-out says another)"):std::string())+
            " (RTCM 1029 \""+base.text+"\" every "+fmtd("%.0f",base.text_every,0,0)+" s"+
            (s.caster?std::string(", and to each caster client as it connects)"):std::string(")")));
    if(s.have_position)
    {
        double xyz[3];
        lla_to_ecef(s.lla[0],s.lla[1],s.lla[2],xyz[0],xyz[1],xyz[2]);
        use(xyz,"given",false);
    }
    else if(!s.state_dir.empty())
    {
        //(the last one, if the fixes agree with it)
        std::ifstream f(s.state_dir+"/base_position.txt");
        std::string key;
        double x,y,z;
        while(f>>key)
        {
            if((key=="position_ecef")&&(f>>x>>y>>z))
            {
                cand[0]=x;
                cand[1]=y;
                cand[2]=z;
                candidate=true;
            }
            else
            {
                std::string rest;
                std::getline(f,rest);
            }
        }
    }
    return true;
}

void NtripBase::stop()
{
    if(compact_tx)compact_tx->stop();
    caster.stop();
    if(file&&(file!=stdout))fclose(file);
    else if(file)fflush(file);
    file=nullptr;
}

bool NtripBase::has_position() const
{
    return base.has_position();
}

void NtripBase::use(const double xyz[3],const std::string &why,bool save)
{
    base.set_position(xyz);
    double lat,lon,h;
    ecef_to_lla(xyz[0],xyz[1],xyz[2],lat,lon,h);
    caster.set_position(lat,lon);
    say("RTCM base position ("+why+"): "+fmtd("%.9f %.9f %.3f",lat,lon,h)+" (ECEF "+fmtd("%.4f %.4f %.4f",xyz[0],xyz[1],xyz[2])+")");
    if(save&&!set.state_dir.empty())
    {
        std::error_code ec;
        std::filesystem::create_directories(set.state_dir,ec);
        const std::string path=set.state_dir+"/base_position.txt",tmp=path+".new";
        FILE *f=fopen(tmp.c_str(),"w");
        if(f)
        {
            fprintf(f,"position_ecef %.4f %.4f %.4f\n",xyz[0],xyz[1],xyz[2]);
            fprintf(f,"lla %.9f %.9f %.3f\n",lat,lon,h);
            fprintf(f,"how %s\n",why.c_str());
            if(fclose(f)==0)std::filesystem::rename(tmp,path,ec);
        }
    }
}

void NtripBase::snapshot(const ReceiverSnapshot &sn)
{
    //(what the caster's thread has to say (wrong passwords, a flood turned
    //away), in the log from here, the receiver's thread)
    if(set.caster)
    {
        const std::string notes=caster.take_notes();
        size_t a=0;
        while(a<notes.size())
        {
            size_t b=notes.find('\n',a);
            if(b==std::string::npos)b=notes.size();
            say(notes.substr(a,b-a));
            a=b+1;
        }
    }
    std::lock_guard<std::mutex> lock(m);
    if(base.has_position()||!sn.fix||!std::isfinite(sn.lat)||!std::isfinite(sn.height))return;
    std::array<double,3> p;
    lla_to_ecef(sn.lat,sn.lon,sn.height,p[0],p[1],p[2]);
    if(!std::isfinite(t_first))t_first=sn.t;
    fixes.push_back(p);
    const double span=sn.t-t_first;
    auto median=[&](double out[3])
    {
        for(int j=0;j<3;j++)
        {
            std::vector<double> v;
            for(const auto &q:fixes)v.push_back(q[j]);
            out[j]=octave_median(v);
        }
    };
    if(candidate&&(span>=60))
    {
        double md[3];
        median(md);
        const double d=std::sqrt((md[0]-cand[0])*(md[0]-cand[0])+(md[1]-cand[1])*(md[1]-cand[1])+(md[2]-cand[2])*(md[2]-cand[2]));
        //(reused only within reuse_m: a minute's median of standalone fixes
        //is good to a metre or two, so more is a move. Until 7 December 30
        //m: an antenna moved 5 to 25 m (the garden, another spot on the
        //roof) kept its old coordinates in 1006, and every rover against
        //it was fixed, mm sure, out by the move. Said as a warning either
        //way, for the Log tab)
        if(d<reuse_m)
        {
            use(cand,fmtd("the state's: the first minute's fixes are %.1f m from it",d,0,0),false);
            say(fmtd("warning: RTCM base position: the saved one reused (the first minute's fixes %.1f m from it, under %.0f m). If the antenna has been moved, "
                     "however little, survey it again: delete base_position.txt in the state folder, or give its position",d,reuse_m,0));
            return;
        }
        say(fmtd("warning: RTCM base position: the saved one is %.1f m from the first minute's fixes (%.0f m or more): not used, surveying again",d,reuse_m,0));
        candidate=false;
    }
    if(!candidate&&(span>=set.survey_s))
    {
        double md[3];
        median(md);
        use(md,fmtd("surveyed: the median of %.0f fixes over %.0f s",(double)fixes.size(),span,0),true);
        fixes.clear();
    }
}

void NtripBase::obs(int week,double tow,const std::vector<ObsValue> &o)
{
    std::vector<uint8_t> by;
    {
        std::lock_guard<std::mutex> lock(m);
        by=base.epoch(week,tow,o);
    }
    hello(week,tow);
    send(by);
}

void NtripBase::hello(int week,double tow)
{
    if(!set.caster||datum_said.empty())return;
    std::vector<uint8_t> h;
    {
        std::lock_guard<std::mutex> lock(m);
        h=base.text_frame(week,tow);
    }
    caster.set_hello(h);
}

void NtripBase::signals(int week,double tow,const std::vector<ObsSignal> &o)
{
    std::vector<uint8_t> by;
    {
        std::lock_guard<std::mutex> lock(m);
        by=base.epoch_signals(week,tow,o);
    }
    //(what's served: said once its first 10 epochs are in, then again if a
    //signal has come that hadn't, at most once a minute (60 epochs). Each
    //system's signal as it came, after the module's cold start of 5
    //December, was seven lines in its first minute. An LC29H's are GPS's
    //and QZSS's 1C and 5Q, Galileo's 1C and 5Q, BeiDou's 2I and 5P)
    for(const ObsSignal &x:o)
    {
        const char c=x.sat.qzss()?'J':system_letter(x.sat.system);
        std::string code;
        double f;
        bool known=false;
        for(int q=1;(q<=32)&&!known;q++)known=rtcm_msm_signal(x.sat.system,x.sat.qzss(),q,code,f)&&(code==x.code);
        if(known&&served[c].insert(x.code).second)served_pending=true;
    }
    served_epochs++;
    if(served_pending&&(served_epochs>=10)&&(served_epochs-served_said>=60))
    {
        served_pending=false;
        served_said=served_epochs;
        auto name=[](char sys,const std::string &code)->std::string
        {
            const char b=code.empty()?' ':code[0];
            if(sys=='E')return (b=='1')?"E1":((b=='5')?"E5a":code);
            if(sys=='C')return (b=='2')?"B1I":((b=='5')?"B2a":((b=='1')?"B1C":code));
            return (code=="1C")?"L1 C/A":((b=='5')?"L5":code);
        };
        std::string s;
        for(const char sys:{'G','J','E','C'})
        {
            auto it=served.find(sys);
            if(it==served.end())continue;
            s+=std::string(s.empty()?"":"; ")+((sys=='G')?"GPS":((sys=='J')?"QZSS":((sys=='E')?"Galileo":"BeiDou")));
            for(const std::string &code:it->second)s+=" "+name(sys,code)+" ("+code+")";
        }
        say("RTCM base: the LC29H's own measurements served, MSM"+std::to_string((set.msm==7)?7:4)+": "+s+
            (base.has_position()?"":" (no 1006 until its position is known)"));
    }
    hello(week,tow);
    send(by);
}

void NtripBase::send(const std::vector<uint8_t> &by)
{
    if(by.empty())return;
    bytes+=(long long)by.size();
    if(set.caster)caster.send(by.data(),by.size());
    if(compact_tx)compact_tx->push(by.data(),by.size());
    if(file)
    {
        fwrite(by.data(),1,by.size(),file);
        fflush(file);
    }
}

void NtripBase::nav(const std::vector<Ephemeris> &eph)
{
    std::lock_guard<std::mutex> lock(m);
    base.set_ephemerides(eph);
}

}
