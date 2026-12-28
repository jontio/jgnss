#include "rtk_base.h"

#include "coords.h"
#include "gps_time.h"
#include "rinex_obs.h"

#include <cmath>
#include <cstdio>
#include <ctime>
#include <algorithm>
#include <map>

namespace gnss {

RtkEpoch rtk_epoch_of(const RtcmEpoch &ep,bool l1c)
{
    RtkEpoch e;
    e.week=ep.week;
    e.t=ep.tow;
    for(size_t i=0;i<ep.obs.size();i++)
    {
        const RtcmObs &o=ep.obs[i];
        if(o.l1c&&!l1c)continue;
        RtkObs x;
        x.sat=o.sat;
        x.l1c=o.l1c;
        x.C=o.C;
        x.L=o.L;
        x.S=o.S;
        x.freq=o.freq;
        x.half=o.half;
        x.data=rtk_data_channel(o.sat.system,o.code);
        x.arc=(i<ep.arc.size())?ep.arc[i]:-1;
        e.obs.push_back(x);
    }
    //(the second band's, RtcmEpochs::keep_l5: each as a satellite of its own)
    for(size_t i=0;i<ep.obs5.size();i++)
    {
        const RtcmObs &o=ep.obs5[i];
        RtkObs x;
        x.sat=rtk_band2(o.sat);
        x.C=o.C;
        x.L=o.L;
        x.S=o.S;
        x.freq=o.freq;
        x.half=o.half;
        x.data=rtk_data_channel(o.sat.system,o.code);
        x.arc=(i<ep.arc5.size())?ep.arc5[i]:-1;
        e.obs.push_back(x);
    }
    return e;
}

void gps_time_now(int &week,double &tow)
{
    const std::time_t t=std::time(nullptr);
    std::tm u;
#ifdef _WIN32
    gmtime_s(&u,&t);
#else
    gmtime_r(&t,&u);
#endif
    gps_time_from_calendar(u.tm_year+1900,u.tm_mon+1,u.tm_mday,u.tm_hour,u.tm_min,u.tm_sec,week,tow);
    //(GPS time is ahead of UTC by the leap seconds: 18 since 2017)
    tow+=18;
    if(tow>=604800)
    {
        tow-=604800;
        week++;
    }
}

//(a RINEX header's mark plus its antenna's delta H, up: its reference point)
static void arp_up(const double arp[3],double h,double out[3])
{
    double la,lo,hh;
    ecef_to_lla(arp[0],arp[1],arp[2],la,lo,hh);
    lla_to_ecef(la,lo,hh+h,out[0],out[1],out[2]);
}

//(1005/1006's position is the antenna reference point, RTCM 10403.3's
//DF025..027: 1006's antenna height (DF028) is how far that is above the
//mark, not to be added. A LINZ station's stream sends GeoNet's RINEX header
//position, the mark's, plus its ANTENNA: DELTA H of 0.055 m, to 0.1 mm. Its
//antenna's phase centre offset isn't added: RTK's positions are then the
//rover's phase centre's less the base's offset, a few cm in height)
static std::string fmt_arp(double h)
{
    char b[120];
    snprintf(b,sizeof(b),"its 1006: the antenna reference point, %.4f m above the mark",h);
    return b;
}

RtcmToBase::RtcmToBase(std::shared_ptr<BaseFeed> f,const std::string &n,const double *base_xyz,std::function<void(const std::string&)> l)
    :feed(f),name(n),log(l)
{
    if(base_xyz)
    {
        have_xyz=true;
        for(int j=0;j<3;j++)xyz[j]=base_xyz[j];
    }
}

void RtcmToBase::set_bds_b1i(bool b)
{
    std::lock_guard<std::mutex> l(m);
    re.bds_b1i=b;
    //(an LC29H rover's: its L5 too)
    re.keep_l5=b;
}

void RtcmToBase::set_l1c(bool b)
{
    std::lock_guard<std::mutex> l(m);
    l1c=b;
}

long long RtcmToBase::epochs() const
{
    std::lock_guard<std::mutex> l(m);
    return n_epochs;
}

void RtcmToBase::station()
{
    double x[3];
    if(have_xyz)for(int j=0;j<3;j++)x[j]=xyz[j];
    else if(re.have_position)for(int j=0;j<3;j++)x[j]=re.arp[j];
    else return;
    //(its antenna's type first, if there's a file to look it up in)
    if(pos_epoch<0)pos_epoch=n_epochs;
    pending=!feed->antex.empty()&&!re.have_descriptor&&(n_epochs-pos_epoch<pending_epochs);
    if(pending)return;
    //(the position pinned once it's established: a 1005/1006 within pin_m
    //of it is the same one, kept as it was; further, or another station's
    //ID, is another base: its arcs start again, and BaseFeed::set_station's
    //new generation starts RTK again, with a warning. Until 7 December a
    //move under 1 m was taken silently, so every fixed position moved with
    //whatever the stream said: a fault, or a man in the middle on the
    //plain-HTTP NTRIP link, could walk them a metre at a time)
    if(said&&!have_xyz)
    {
        const double d=std::hypot(std::hypot(x[0]-said_xyz[0],x[1]-said_xyz[1]),x[2]-said_xyz[2]);
        if((re.station==said_id)&&(d<=pin_m))for(int j=0;j<3;j++)x[j]=said_xyz[j];
        else
        {
            re.new_arcs();
            said=false;
            if(log)
            {
                char b[300];
                snprintf(b,sizeof(b),"warning: RTK base %s: another station or its position moved (station %d then %d, %.3f m): its satellites' arcs, and RTK, start again with the new one",
                         name.c_str(),said_id,re.station,d);
                log(b);
            }
        }
    }
    feed->set_station(x,re.station,name,re.antenna);
    for(int j=0;j<3;j++)said_xyz[j]=x[j];
    said_id=re.station;
    if(!said)
    {
        said=true;
        if(!log)return;
        double la,lo,hh;
        ecef_to_lla(x[0],x[1],x[2],la,lo,hh);
        char b[300];
        snprintf(b,sizeof(b),"RTK base %s: station %d, its antenna at %.7f %.7f %.3f m (ellipsoid; %s)",name.c_str(),re.station,la,lo,hh,
                 have_xyz?"as given":fmt_arp(re.antenna_height).c_str());
        std::string s=b;
        if(!re.antenna.empty())s+=", antenna "+re.antenna;
        if(!re.receiver.empty())s+=", receiver "+re.receiver+(re.firmware.empty()?"":" "+re.firmware);
        log(s);
    }
}

std::string base_datum_words(const std::string &said_name,int said,const std::string &kept)
{
    std::string s="the base says its positions are in "+said_name+" (RTCM 1029)";
    //(--base-datum's, or LINZ's NZGD2000, stands)
    if(said<0)s+="; the datum set, "+kept+", kept";
    return s;
}

void RtcmToBase::datum()
{
    if(!re.datum.empty()&&(re.datum!=datum_seen))
    {
        datum_seen=re.datum;
        const int said=feed->said_datum(re.datum);
        if(log&&(datum_lines<8))
        {
            datum_lines++;
            log("RTK base "+name+": "+base_datum_words(re.datum,said,feed->datum()));
        }
    }
    if(!re.datum_unknown.empty()&&!unknown_said)
    {
        unknown_said=true;
        if(log)log("RTK base "+name+": its RTCM 1029 names a datum not known here, \""+re.datum_unknown+"\" (gnss_datum --list names them): left");
    }
}

void RtcmToBase::push(const uint8_t *data,size_t n)
{
    std::lock_guard<std::mutex> l(m);
    rr.push(data,n);
    std::vector<uint8_t> msg;
    while(rr.next(msg))
    {
        int w;
        double tow;
        gps_time_now(w,tow);
        re.week_hint=w;
        re.tow_hint=tow;
        RtcmEpoch ep;
        const bool got=re.push(msg,ep);
        //(the station's position, once 1006 or 1005 is in, again with each)
        const int type=rtcm_type(msg);
        //(the satellites' ephemerides, for a rover that has none yet)
        if((type==1019)||(type==1042)||(type==1044)||(type==1046))
        {
            Ephemeris e;
            const bool ok=(type==1019)?rtcm_read_1019(msg,w,e):((type==1044)?rtcm_read_1044(msg,w,e):((type==1046)?rtcm_read_1046(msg,w,e):rtcm_read_1042(msg,e)));
            if(ok)feed->push_ephemeris(e,w*604800.0+tow);
        }
        if((type==1005)||(type==1006)||(type==1033)||(have_xyz&&got&&!said)||(got&&pending))station();
        if(type==1029)datum();
        if(got)
        {
            //(its MSMs from another station ID: new arcs from this epoch on,
            //and, its position not given (--base-pos), the last station's
            //coordinates dropped at once: none until a 1005/1006 comes, and
            //this epoch and those after it never solved with the old ones.
            //Until 7 December they stayed until that 1006, 10 s at LINZ,
            //and a fix in that time would have been out by the stations'
            //separation)
            if((msm_id>=0)&&(ep.station!=msm_id))
            {
                re.new_arcs();
                for(long long &a:ep.arc)a=-1;
                for(long long &a:ep.arc5)a=-1;
                //(unless the position known is already the new station's: its
                //1006 came before its first MSMs, and set_station started
                //the new generation then)
                const bool drop=!have_xyz&&!(re.have_position&&(re.station==ep.station));
                if(drop)
                {
                    feed->clear_station();
                    re.have_position=false;
                    re.have_descriptor=false;
                    said=false;
                    pos_epoch=-1;
                }
                if(log)log("RTK base "+name+": its observations from station "+std::to_string(ep.station)+" now ("+std::to_string(msm_id)+" before); its satellites' arcs start again"+
                           (drop?std::string(", and RTK waits for that station's position (1005/1006): the last one's dropped"):std::string()));
            }
            msm_id=ep.station;
            n_epochs++;
            //(RTK can't start without the station's position: say so once)
            if((n_epochs==30)&&!have_xyz&&!re.have_position&&!said_no_position&&log)
            {
                said_no_position=true;
                log("RTK base "+name+": 30 epochs and no station position yet (RTCM 1005 or 1006): RTK waits for it (--base-pos gives it)");
            }
            feed->push(rtk_epoch_of(ep,l1c));
        }
    }
}

static void rinex_header(const std::string &f,double &delta_h,std::string &marker)
{
    delta_h=0;
    marker.clear();
    FILE *h=fopen(f.c_str(),"r");
    if(!h)return;
    char line[256];
    while(fgets(line,sizeof(line),h))
    {
        const std::string l(line);
        if(l.find("ANTENNA: DELTA H/E/N")!=std::string::npos)delta_h=atof(l.substr(0,14).c_str());
        if(l.find("MARKER NAME")!=std::string::npos)
        {
            marker=l.substr(0,std::min<size_t>(60,l.size()));
            while(!marker.empty()&&(marker.back()==' '))marker.pop_back();
        }
        if(l.find("END OF HEADER")!=std::string::npos)break;
    }
    fclose(h);
}

bool load_base_files(const std::vector<std::string> &obs_files,const std::string &rtcm_file,BaseFeed &feed,const double *base_xyz,
                     std::string &error,std::function<void(const std::string&)> log,bool bds_b1i,bool l1c)
{
    feed.max_queue=(size_t)-1;
    feed.recorded=true;
    bool from_1013=false;
    double arp_moved=0;
    long long n=0;
    double x[3]={0,0,0};
    bool have=false;
    std::string name;
    int id=-1;
    std::string antenna;
    if(!rtcm_file.empty())
    {
        FILE *f=fopen(rtcm_file.c_str(),"rb");
        if(!f)
        {
            error="can't read "+rtcm_file;
            return false;
        }
        RtcmReader rr;
        RtcmEpochs re;
        re.bds_b1i=bds_b1i;
        re.keep_l5=bds_b1i;
        //(the recording's own time: its first RTCM 1013's, LINZ's every 10
        //s; else the week now by the system clock, as a live base's. From
        //its first epoch on, each epoch's week is the one before's, or the
        //next across the week's end: until 7 December every epoch, and the
        //time each ephemeris was filed under, had the PC's week, and a
        //replay after the week the recording was made in never took the
        //base's ephemerides. The receiver then puts them all on the rover's
        //clock, BaseFeed::align)
        int w;
        double tow;
        gps_time_now(w,tow);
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
                        w=wk;
                        tow=tw;
                        from_1013=true;
                        break;
                    }
                }
            }
            std::rewind(f);
        }
        re.week_hint=w;
        re.tow_hint=from_1013?tow:NAN;
        uint8_t b[65536];
        size_t k;
        std::vector<uint8_t> m;
        RtcmEpoch ep;
        int last_week=0;
        double last_t=0;
        double first_arp[3]={NAN,NAN,NAN};
        while((k=fread(b,1,sizeof(b),f))>0)
        {
            rr.push(b,k);
            while(rr.next(m))
            {
                //(its satellites' ephemerides: when its last epoch was)
                const int type=rtcm_type(m);
                if((type==1019)||(type==1042)||(type==1044)||(type==1046))
                {
                    Ephemeris e;
                    const int wk=(last_week>0)?last_week:w;
                    const bool ok=(type==1019)?rtcm_read_1019(m,wk,e):((type==1044)?rtcm_read_1044(m,wk,e):((type==1046)?rtcm_read_1046(m,wk,e):rtcm_read_1042(m,e)));
                    if(ok)feed.push_ephemeris(e,last_t);
                }
                if(re.push(m,ep))
                {
                    last_week=ep.week;
                    last_t=ep.week*604800.0+ep.tow;
                    re.week_hint=ep.week;
                    re.tow_hint=ep.tow;
                    feed.push(rtk_epoch_of(ep,l1c));
                    n++;
                }
                //(its station's position over the file: one is used for every
                //epoch, so one that moves is said)
                if(((type==1005)||(type==1006))&&re.have_position)
                {
                    if(!std::isfinite(first_arp[0]))for(int j=0;j<3;j++)first_arp[j]=re.arp[j];
                    arp_moved=std::max(arp_moved,std::hypot(std::hypot(re.arp[0]-first_arp[0],re.arp[1]-first_arp[1]),re.arp[2]-first_arp[2]));
                }
            }
        }
        if(re.flush(ep))
        {
            feed.push(rtk_epoch_of(ep,l1c));
            n++;
        }
        fclose(f);
        if(re.have_position)
        {
            for(int j=0;j<3;j++)x[j]=re.arp[j];
            have=true;
        }
        id=re.station;
        antenna=re.antenna;
        name=rtcm_file.substr(rtcm_file.find_last_of('/')+1);
        //(the datum it says, its last 1029's: RtcmToBase's words)
        if(!re.datum.empty())
        {
            const int said=feed.said_datum(re.datum);
            if(log)log("RTK base "+name+" (recorded): "+base_datum_words(re.datum,said,feed.datum()));
        }
    }
    else
    {
        //(an L1C's arc apart from its C/A's)
        std::map<std::pair<SatId,bool>,long long> arc;
        std::map<std::pair<SatId,bool>,double> last;
        double prev=NAN;
        long long next_arc=1;
        for(size_t fi=0;fi<obs_files.size();fi++)
        {
            RinexObsReader r;
            //(an LC29H rover's: L5 as the second band, GPS's and QZSS's too,
            //and BeiDou's B1I; an SDR rover's: BeiDou's B1C alone, as its
            //RTCM bases', never B1I in its place: GeoNet's daily files have
            //both. Each labelled with its own frequency, which RTK pairs by)
            r.band2_l5=bds_b1i;
            r.bds_l1=bds_b1i?RinexObsReader::BdsL1::B1I:RinexObsReader::BdsL1::B1C;
            std::string err;
            if(!r.open(obs_files[fi],err))
            {
                if(log)log(err);
                continue;
            }
            if(!have&&(r.approx_xyz[0]!=0))
            {
                double dh;
                rinex_header(obs_files[fi],dh,name);
                arp_up(r.approx_xyz,dh,x);
                have=true;
            }
            //(its antenna's type and radome, for its calibration: BaseFeed::antex)
            if(antenna.empty())antenna=r.antenna_type;
            int w;
            double tw;
            std::vector<ObsValue> v,v2;
            while(r.next(w,tw,v,bds_b1i?&v2:nullptr))
            {
                RtkEpoch e;
                e.week=w;
                e.t=tw;
                const double ta=w*604800.0+tw;
                //(the second band's as satellites of their own, rtk_band2)
                for(const ObsValue &o:v2)
                {
                    ObsValue b=o;
                    b.sat=rtk_band2(o.sat);
                    v.push_back(b);
                }
                for(const ObsValue &o:v)
                {
                    if(o.l1c&&!l1c)continue;
                    RtkObs q;
                    q.sat=o.sat;
                    q.l1c=o.l1c;
                    if(rtk_is_band2(o.sat))q.freq=1176.45e6;
                    else if((o.sat.system==System::BeiDou)&&std::isfinite(r.bds_l1_freq))q.freq=r.bds_l1_freq;
                    q.C=o.C;
                    q.L=o.L;
                    q.S=o.S;
                    q.half=(o.lli&2)!=0;
                    //(its phase's signal, the file's for its system and band: a
                    //data channel's can slip half a cycle, RtkObs::data)
                    if(!o.l1c)
                    {
                        const SatId rs=rtk_real(o.sat);
                        const std::string oc=r.obs_code(rs.qzss()?'J':system_letter(rs.system),rtk_is_band2(o.sat)?2:1,'L');
                        q.data=(oc.size()==3)&&rtk_data_channel(rs.system,oc.substr(1));
                    }
                    const std::pair<SatId,bool> ks{o.sat,o.l1c};
                    auto it=last.find(ks);
                    if((o.lli&1)||(it==last.end())||!(std::isfinite(prev)&&(std::abs(it->second-prev)<1e-6)))arc[ks]=next_arc++;
                    last[ks]=ta;
                    q.arc=arc[ks];
                    e.obs.push_back(q);
                }
                prev=ta;
                feed.push(e);
                n++;
            }
        }
    }
    if(!n)
    {
        error="no base epochs in "+(rtcm_file.empty()?std::string("the RINEX files"):rtcm_file);
        return false;
    }
    if(base_xyz)
    {
        for(int j=0;j<3;j++)x[j]=base_xyz[j];
        have=true;
    }
    if(!have)
    {
        error="the base's position isn't in its files: give it (--base-pos)";
        return false;
    }
    feed.set_station(x,id,name,antenna);
    if(log)
    {
        double la,lo,hh;
        ecef_to_lla(x[0],x[1],x[2],la,lo,hh);
        char b[300];
        snprintf(b,sizeof(b),"RTK base %s (recorded): %lld epochs, at %.7f %.7f %.3f m (ellipsoid)%s",name.c_str(),n,la,lo,hh,
                 rtcm_file.empty()?"":(from_1013?"; its time from its RTCM 1013":"; no RTCM 1013 in it: its time the rover's"));
        log(b);
        if((arp_moved>0.02)&&!base_xyz)
        {
            snprintf(b,sizeof(b),"warning: RTK base %s (recorded): its 1005/1006 positions differ by up to %.3f m over the file: the last one's is used for every epoch",
                     name.c_str(),arp_moved);
            log(b);
        }
    }
    return true;
}

}
