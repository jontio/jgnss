//Another caster's stream made ready for the compact encoder (compact.h's
//CompactUpstream: gnss_receiver --compact-from corrections).

#include "compact.h"
#include "rtcm3.h"

#include <chrono>
#include <cmath>
#include <map>
#include <mutex>
#include <set>

namespace gnss {

namespace {

const int64_t WEEK_MS=604800000LL;
const char *sys_name[4]={"GPS","Galileo","QZSS","BeiDou"};
const int sys_base_up[4]={1070,1090,1110,1120};

System system_of(int sys){return (sys==1)?System::Galileo:((sys==3)?System::BeiDou:System::GPS);}

std::string code_of(int sys,int sig)
{
    std::string code;
    double f;
    if(!rtcm_msm_signal(system_of(sys),sys==2,sig,code,f)||code.empty())return "#"+std::to_string(sig);
    return code;
}

//"GPS 1C 5Q; Galileo 1C" from system << 8 | signal
std::string signal_words(const std::map<uint32_t,int> &m)
{
    std::string s;
    int last=-1;
    for(const auto &kv:m)
    {
        const int sys=(int)(kv.first>>8),sig=(int)(kv.first&255);
        if(sys!=last)
        {
            s+=std::string(s.empty()?"":"; ")+sys_name[sys&3];
            last=sys;
        }
        s+=" "+code_of(sys,sig);
    }
    return s;
}

}

bool compact_rover_signal(int sys,int sig,int &kind,int &rank)
{
    if((sys<0)||(sys>3))return false;
    RtcmObs o;
    o.sat.system=system_of(sys);
    o.sat.prn=(sys==2)?193:1;
    double f;
    if(!rtcm_msm_signal(o.sat.system,sys==2,sig,o.code,f)||o.code.empty())return false;
    o.sig=sig;
    //(GPS's and QZSS's L1C: 1S, 1L and 1X, as rtcm_read_msm says)
    o.l1c=(o.sat.system==System::GPS)&&(sig>=30)&&(sig<=32);
    int r=rtcm_l5_rank(o);
    if(r>=0)
    {
        kind=3;
        rank=r;
        return true;
    }
    r=rtcm_l1_rank(o,false);
    if(r>=0)
    {
        kind=o.l1c?1:0;
        rank=r;
        return true;
    }
    //(BeiDou's B1I: an LC29H rover's)
    if(sys==3)
    {
        r=rtcm_l1_rank(o,true);
        if(r>=0)
        {
            kind=2;
            rank=r;
            return true;
        }
    }
    return false;
}

struct CompactUpstream::Impl
{
    CompactUpstream *self=nullptr;
    mutable std::mutex m;
    RtcmReader rr;
    bool open=false;
    CompactEpoch cur;
    CompactMsmHeader hdr[4];
    int64_t datum_t=-1;          //(the epoch time our 1029 was last added at, ms of the week)
    CompactUpstreamStats st;
    std::map<uint32_t,int> kept,dropped;//(system << 8 | signal)

    static void put(std::vector<uint8_t> &out,const std::vector<uint8_t> &msg)
    {
        const std::vector<uint8_t> f=rtcm_frame(msg);
        out.insert(out.end(),f.begin(),f.end());
    }

    //(the GPS week now by the system clock, for a 1029's day: only its date
    //matters, and our rovers read only its text)
    static int week_near(int64_t t_ms)
    {
        const double now=std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count()-315964800.0+18.0;
        int w=(int)std::floor(now/604800.0);
        const double tow=now-604800.0*w;
        if(t_ms/1000.0-tow>302400)w--;
        else if(tow-t_ms/1000.0>302400)w++;
        return w;
    }

    void finish(std::vector<uint8_t> &out)
    {
        if(!open)return;
        open=false;
        CompactEpoch e=cur;
        st.cells_in+=(long long)e.cells.size();
        if(!self->all_signals)
        {
            //(each satellite's best of each kind, as RtcmEpochs picks them: the
            //rest our rovers never read)
            std::map<std::pair<uint32_t,int>,std::pair<int,uint32_t>> best;//((satellite, kind), (rank, cell))
            std::map<uint32_t,CompactCell> keep;
            for(const auto &kv:e.cells)
            {
                int kind,rank;
                if(!compact_rover_signal(compact_key_sys(kv.first),compact_key_sig(kv.first),kind,rank))continue;
                const auto k=std::make_pair(compact_sat_key(kv.first),kind);
                auto it=best.find(k);
                if((it==best.end())||(rank<it->second.first))best[k]={rank,kv.first};
            }
            for(const auto &kv:best)keep[kv.second.second]=e.cells.at(kv.second.second);
            for(const auto &kv:e.cells)
                if(!keep.count(kv.first))dropped[((uint32_t)compact_key_sys(kv.first)<<8)|(uint32_t)compact_key_sig(kv.first)]++;
            e.cells.swap(keep);
        }
        for(const auto &kv:e.cells)kept[((uint32_t)compact_key_sys(kv.first)<<8)|(uint32_t)compact_key_sig(kv.first)]++;
        //(only the satellites with a cell left)
        std::map<uint32_t,CompactSat> sats;
        for(const auto &kv:e.cells)
        {
            auto it=e.sats.find(compact_sat_key(kv.first));
            if(it!=e.sats.end())sats[it->first]=it->second;
        }
        e.sats.swap(sats);
        if(e.cells.empty())return;
        st.epochs++;
        st.cells_kept+=(long long)e.cells.size();
        for(const auto &msg:compact_write_msm(e,hdr))put(out,msg);
        //(the datum, when the upstream says none of its own: every 30 s of its
        //epochs, the first at once)
        if(!self->datum.empty()&&st.their_datum.empty())
        {
            int64_t d=e.t-datum_t;
            if(d<0)d+=WEEK_MS;
            if((datum_t<0)||(d>=30000))
            {
                datum_t=e.t;
                int mjd,sod;
                rtcm_utc_day(week_near(e.t),e.t/1000.0,mjd,sod);
                put(out,rtcm_1029(std::max(0,st.station),mjd,sod,rtcm_datum_text(self->datum)));
                st.datum_added++;
            }
        }
    }

    void message(const std::vector<uint8_t> &msg,std::vector<uint8_t> &out)
    {
        const int type=rtcm_type(msg);
        int mt=0,station=0;
        uint32_t ep=0;
        bool more=false;
        if(rtcm_msm_header(msg,mt,station,ep,more))
        {
            int sys=-1;
            for(int k=0;k<4;k++)if((type/10)*10==sys_base_up[k])sys=k;
            int s2;
            int64_t t;
            bool more2;
            CompactMsmHeader h;
            CompactEpoch one;
            if((sys>=0)&&compact_read_msm(msg,s2,t,more2,h,one))
            {
                //(another epoch's, or another kind's: the open one is done)
                if(open&&((t!=cur.t)||(one.msm!=cur.msm)))finish(out);
                if(!open)
                {
                    open=true;
                    cur=CompactEpoch();
                    cur.t=t;
                    cur.msm=one.msm;
                }
                for(const auto &kv:one.cells)cur.cells[kv.first]=kv.second;
                for(const auto &kv:one.sats)cur.sats[kv.first]=kv.second;
                hdr[sys]=h;
                st.station=h.station;
                st.msm=one.msm;
            }
            else
            {
                st.msm_other++;
                if(sys>=0)st.msm_unread++;
            }
            //(the last MSM of its epoch: GLONASS's too)
            if(!more)finish(out);
            return;
        }
        if((type==1005)||(type==1006))
        {
            int s;
            double xyz[3],ah;
            if(rtcm_read_1006(msg,s,xyz,ah))st.station=s;
        }
        else if(type==1029)
        {
            //(a datum's "datum NAME", as NtripRelay and RtcmEpochs read it; another
            //text isn't carried)
            int s,mjd,sod,nc=-1;
            std::string text,name;
            if(!(rtcm_read_1029(msg,s,mjd,sod,text,&nc)&&(nc==(int)text.size())&&(msg.size()==9+text.size())&&(rtcm_text_datum(text,name)!=0)))
            {
                st.dropped++;
                return;
            }
            st.their_datum=name;
        }
        else if(!((type==1007)||(type==1008)||(type==1033)||(type==1019)||(type==1042)||(type==1044)||(type==1046)))
        {
            st.dropped++;
            return;
        }
        st.passed++;
        put(out,msg);
    }
};

CompactUpstream::CompactUpstream():p(new Impl)
{
    p->self=this;
}

CompactUpstream::~CompactUpstream()
{
    delete p;
}

std::vector<uint8_t> CompactUpstream::push(const uint8_t *data,size_t n)
{
    std::lock_guard<std::mutex> l(p->m);
    std::vector<uint8_t> out,msg;
    p->st.bytes_in+=(long long)n;
    p->rr.push(data,n);
    while(p->rr.next(msg))p->message(msg,out);
    p->st.bytes_out+=(long long)out.size();
    return out;
}

std::vector<uint8_t> CompactUpstream::flush()
{
    std::lock_guard<std::mutex> l(p->m);
    std::vector<uint8_t> out;
    p->finish(out);
    p->st.bytes_out+=(long long)out.size();
    return out;
}

CompactUpstreamStats CompactUpstream::stats() const
{
    std::lock_guard<std::mutex> l(p->m);
    CompactUpstreamStats s=p->st;
    s.kept=signal_words(p->kept);
    s.dropped_signals=signal_words(p->dropped);
    return s;
}

}
