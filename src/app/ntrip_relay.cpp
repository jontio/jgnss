#include "ntrip_relay.h"
#include "coords.h"
#include "ntrip_client.h"
#include "rtk_base.h"

#include <algorithm>
#include <cmath>

namespace gnss {

namespace {

//(the frames each client gets first: the station's position (1005 and
//1006 kept as one, the last of either), its antenna and the GLONASS
//biases, by their type; a datum's 1029 apart)
const int KEPT_POSITION=1006;

bool msm_type(int t)
{
    return (t>=1071)&&(t<=1127)&&((t%10)>=1)&&((t%10)<=7);
}

//(the system a message is for, as a sourcetable names it: "" none)
const char *system_of(int t)
{
    if(((t>=1001)&&(t<=1004))||(t==1019)||((t>=1071)&&(t<=1077)))return "GPS";
    if(((t>=1009)&&(t<=1012))||(t==1020)||((t>=1081)&&(t<=1087)))return "GLO";
    if((t==1045)||(t==1046)||((t>=1091)&&(t<=1097)))return "GAL";
    if((t>=1101)&&(t<=1107))return "SBAS";
    if((t==1044)||((t>=1111)&&(t<=1117)))return "QZS";
    if((t==1042)||((t>=1121)&&(t<=1127)))return "BDS";
    return "";
}

}

NtripRelay::NtripRelay(NtripCaster &c):caster(c)
{
}

NtripRelay::~NtripRelay()
{
    stop();
}

bool NtripRelay::start(const Settings &s,std::string &error)
{
    set=s;
    mount_k=caster.add_mount(s.mount,info_now());
    if(mount_k<0)
    {
        error="--ntrip-relay-mount: the caster can't have a mountpoint "+s.mount+" as well (taken, or a character a mountpoint can't have: "
              "letters, digits, _ . and - only)";
        return false;
    }
    //(before anything has come, a client gets the datum alone)
    {
        std::lock_guard<std::mutex> l(m);
        caster.set_hello(mount_k,hello_now());
    }
    if(s.ask_table&&!s.host.empty())
    {
        quit=false;
        th=std::thread([this]
        {
            std::vector<NtripClient::Mount> ms;
            std::string err;
            NtripClient::sourcetable(set.host,set.port,ms,err,&quit);
            if(quit)return;
            const NtripClient::Mount *f=nullptr;
            for(const NtripClient::Mount &x:ms)if(x.name==set.upstream_mount)f=&x;
            std::lock_guard<std::mutex> l(m);
            if(f)
            {
                have_line=true;
                line.identifier=f->identifier;
                line.format=f->format;
                line.format_details=f->details;
                line.carrier=f->carrier;
                line.nav_systems=f->nav_system;
                line.network=f->network;
                line.country=f->country;
                line.lat=f->lat;
                line.lon=f->lon;
                line.generator=f->generator;
                say("NTRIP relay "+set.mount+": its sourcetable line is the caster's own for "+set.upstream_mount+" ("+f->identifier+", "+f->format+")");
            }
            else say("NTRIP relay "+set.mount+": "+set.upstream_mount+"'s sourcetable line couldn't be had ("+(err.empty()?std::string("not in its sourcetable"):err)+
                     "): the relay's is made from the stream as it comes (its 1005/1006's position, the messages)");
            caster.set_mount_info(mount_k,info_now());
        });
    }
    return true;
}

void NtripRelay::stop()
{
    quit=true;
    if(th.joinable())th.join();
}

void NtripRelay::push(const uint8_t *data,size_t n)
{
    if((mount_k<0)||!n)return;
    std::lock_guard<std::mutex> l(m);
    n_bytes+=(long long)n;
    rr.push(data,n);
    std::vector<uint8_t> out,msg;
    bool hello_changed=false,info_changed=false;
    const auto now=std::chrono::steady_clock::now();
    while(rr.next(msg))
    {
        //(the frame as it came: the reader takes only a frame whose
        //reserved bits are 0 and whose CRC is right, so framed again it's
        //the same bytes)
        const std::vector<uint8_t> f=rtcm_frame(msg);
        const int type=rtcm_type(msg);
        n_frames++;
        Seen &sn=seen[type];
        if(!sn.n)
        {
            sn.first=now;
            info_changed=true;
        }
        sn.last=now;
        sn.n++;
        int slot=0;
        if((type==1005)||(type==1006))
        {
            int st;
            double xyz[3],ah;
            if(rtcm_read_1006(msg,st,xyz,ah))
            {
                double la,lo,h;
                ecef_to_lla(xyz[0],xyz[1],xyz[2],la,lo,h);
                if(!((std::abs(la-lat)<1e-6)&&(std::abs(lo-lon)<1e-6)))info_changed=true;
                lat=la;
                lon=lo;
                station=st;
                slot=KEPT_POSITION;
            }
        }
        else if((type==1007)||(type==1008)||(type==1033)||(type==1230))slot=type;
        else if(type==1029)
        {
            //(a datum's: "datum NAME", ASCII (its characters its bytes), as
            //RtcmEpochs reads it; another text is passed on and not kept)
            int st,mjd,sod,nc=-1;
            std::string text,name;
            if(rtcm_read_1029(msg,st,mjd,sod,text,&nc)&&(nc==(int)text.size())&&(msg.size()==9+text.size())&&(rtcm_text_datum(text,name)!=0))
            {
                slot=1029;
                if(name!=their_datum)
                {
                    their_datum=name;
                    if(!their_datum_said)
                    {
                        their_datum_said=true;
                        say("NTRIP relay "+set.mount+": the caster says its own datum, "+name+" (RTCM 1029): passed on as it came"+
                            (set.datum.empty()?std::string():", and this receiver's ("+set.datum+") no longer added")+
                            ((!set.datum.empty()&&(set.datum!=name))?std::string(" (they differ: the caster's stands for its clients)"):std::string()));
                    }
                }
            }
        }
        else if(msm_type(type))
        {
            //(the station's ID before its 1005/1006 comes; and for the line
            //made from the stream, whether it has a second band)
            int t,st;
            uint32_t ep;
            bool more;
            if(!kept.count(KEPT_POSITION)&&rtcm_msm_header(msg,t,st,ep,more))station=st;
            RtcmMsm mm;
            if(!have_line&&!two_bands&&rtcm_read_msm(msg,mm))
                for(const RtcmObs &o:mm.obs)
                    if(!o.code.empty()&&(o.code[0]!='1'))
                    {
                        two_bands=true;
                        info_changed=true;
                    }
        }
        if(slot)
        {
            kept[slot]=f;
            hello_changed=true;
        }
        out.insert(out.end(),f.begin(),f.end());
    }
    if(!out.empty()||hello_changed)
    {
        std::vector<uint8_t> h;
        if(hello_changed)h=hello_now();
        caster.send(mount_k,out.data(),out.size(),hello_changed?&h:nullptr);
    }
    //(the line made from the stream: as a message or the position first
    //comes, and each minute for the messages' intervals)
    if(info_changed||(now-info_said>std::chrono::seconds(60)))
    {
        info_said=now;
        caster.set_mount_info(mount_k,info_now());
    }
}

std::vector<uint8_t> NtripRelay::hello_now() const
{
    std::vector<uint8_t> h;
    auto add=[&](int t)
    {
        auto it=kept.find(t);
        if(it!=kept.end())h.insert(h.end(),it->second.begin(),it->second.end());
    };
    add(KEPT_POSITION);
    add(1033);
    add(1007);
    add(1008);
    //(the datum: the upstream's own if it's said one, else ours, now)
    if(kept.count(1029))add(1029);
    else if(!set.datum.empty())
    {
        int w,mjd,sod;
        double tow;
        gps_time_now(w,tow);
        rtcm_utc_day(w,tow,mjd,sod);
        const std::vector<uint8_t> f=rtcm_frame(rtcm_1029(station,mjd,sod,rtcm_datum_text(set.datum)));
        h.insert(h.end(),f.begin(),f.end());
    }
    add(1230);
    return h;
}

NtripCaster::MountInfo NtripRelay::info_now() const
{
    NtripCaster::MountInfo i;
    if(have_line)
    {
        i=line;
        //(a caster that gives no position: the stream's)
        if((i.lat==0)&&(i.lon==0)&&std::isfinite(lat))
        {
            i.lat=lat;
            i.lon=lon;
        }
    }
    else
    {
        i.identifier=set.upstream_mount.empty()?set.mount:set.upstream_mount;
        i.format="RTCM 3";
        //(each message with its interval in s, as far as it's known)
        std::string sys;
        for(const auto &kv:seen)
        {
            if(!i.format_details.empty())i.format_details+=",";
            i.format_details+=std::to_string(kv.first);
            if(kv.second.n>=2)
            {
                const double dt=std::chrono::duration<double>(kv.second.last-kv.second.first).count()/(double)(kv.second.n-1);
                i.format_details+="("+std::to_string(std::max(1LL,(long long)std::llround(dt)))+")";
            }
            const std::string s=system_of(kv.first);
            if(!s.empty()&&(("+"+sys+"+").find("+"+s+"+")==std::string::npos))sys+=(sys.empty()?"":"+")+s;
        }
        i.nav_systems=sys;
        bool msm=false;
        for(const auto &kv:seen)msm|=msm_type(kv.first);
        i.carrier=two_bands?"2":(msm?"1":"0");
        i.lat=lat;
        i.lon=lon;
    }
    i.misc="relay of "+(set.upstream_mount.empty()?std::string("a caster"):set.upstream_mount);
    return i;
}

int NtripRelay::clients() const
{
    return (mount_k<0)?0:caster.clients(mount_k);
}

long long NtripRelay::frames() const
{
    std::lock_guard<std::mutex> l(m);
    return n_frames;
}

long long NtripRelay::bytes() const
{
    std::lock_guard<std::mutex> l(m);
    return n_bytes;
}

long long NtripRelay::skipped() const
{
    std::lock_guard<std::mutex> l(m);
    return rr.skipped;
}

bool NtripRelay::upstream_datum() const
{
    std::lock_guard<std::mutex> l(m);
    return kept.count(1029)>0;
}

}
