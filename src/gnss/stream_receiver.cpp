#include "stream_receiver.h"
#include "build_info.h"
#include "ephemeris_fit.h"
#include "gps_cnav2.h"
#include "gps_l1c_codes.h"
#include "l1c_match.h"
#include "ephemeris_check.h"
#include "drop_report.h"
#include "acquisition.h"
#include "coords.h"
#include "fast_channel.h"
#include "galileo_inav.h"
#include "gps_lnav.h"
#include "geoid.h"
#include "gps_time.h"
#include "input_check.h"
#include "nmea.h"
#include "octave_compat.h"
#include "pvt.h"
#include "nav_filter.h"
#include "graphic.h"
#include "beidou_bcnav1.h"
#include "rinex_nav.h"
#include "rinex_writer.h"
#include "sbas.h"
#include "satpos.h"
#include "sbas_channel.h"
#include "sky_predict.h"
#include "smoothing.h"
#include "thread_pool.h"
#include "wav_iq_reader.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <condition_variable>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <filesystem>
#include <functional>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <regex>
#ifndef _WIN32
#include <fcntl.h>
#include <unistd.h>
#endif
#include <set>
#include <sstream>
#include <thread>

namespace gnss {

//(a file written, on the disk before it's renamed over the old one)
static void sync_file(const std::string &path)
{
#ifndef _WIN32
    const int fd=::open(path.c_str(),O_RDONLY);
    if(fd>=0)
    {
        ::fsync(fd);
        ::close(fd);
    }
#else
    (void)path;
#endif
}


static std::string fmt(const char *f,...)
{
    char buf[1024];
    va_list ap;
    va_start(ap,f);
    vsnprintf(buf,sizeof(buf),f,ap);
    va_end(ap);
    return buf;
}

namespace {

//a chunk of samples from the reader thread, or a gap where samples were
//dropped because the processing couldn't keep up
struct Chunk
{
    long long first=0;//sample number of the first sample
    std::vector<cf> s;
    size_t gap=0;
};

class ChunkQueue
{
public:
    explicit ChunkQueue(size_t max_chunks):max_chunks(std::max<size_t>(max_chunks,2)){}

    //if drop_when_full the oldest chunks become a gap rather than waiting
    void push(Chunk &&c,bool drop_when_full,std::atomic<long long> &dropped)
    {
        std::unique_lock<std::mutex> lock(mutex);
        if(drop_when_full)
        {
            while(q.size()>=max_chunks)
            {
                Chunk a=std::move(q.front());
                q.pop_front();
                Chunk b=std::move(q.front());
                q.pop_front();
                dropped+=(long long)(a.s.size()+b.s.size());
                Chunk g;
                g.first=a.first;
                g.gap=a.gap+a.s.size()+b.gap+b.s.size();
                q.push_front(std::move(g));
            }
        }
        else cv_space.wait(lock,[&]{return (q.size()<max_chunks)||closed;});
        if(closed)return;
        q.push_back(std::move(c));
        cv_data.notify_one();
    }

    bool pop(Chunk &c)
    {
        std::unique_lock<std::mutex> lock(mutex);
        cv_data.wait(lock,[&]{return !q.empty()||closed;});
        if(q.empty())return false;
        c=std::move(q.front());
        q.pop_front();
        cv_space.notify_one();
        return true;
    }

    //no more chunks will come (the reader has finished)
    void finish()
    {
        std::lock_guard<std::mutex> lock(mutex);
        finished=true;
        closed_if_empty();
    }

    //stop everything now
    void close()
    {
        std::lock_guard<std::mutex> lock(mutex);
        closed=true;
        cv_data.notify_all();
        cv_space.notify_all();
    }

private:
    void closed_if_empty()
    {
        //let pop drain what's left then return false
        cv_data.notify_all();
    }

public:
    bool done()
    {
        std::lock_guard<std::mutex> lock(mutex);
        return finished&&q.empty();
    }

    //(stop: checked every 0.2 s while it waits, so a receiver asked to stop
    //while its input's stalled does)
    bool pop_or_done(Chunk &c,const std::function<bool()> &stop=nullptr)
    {
        std::unique_lock<std::mutex> lock(mutex);
        while(!cv_data.wait_for(lock,std::chrono::milliseconds(200),[&]{return !q.empty()||closed||finished;}))
            if(stop&&stop())return false;
        if(q.empty())return false;
        c=std::move(q.front());
        q.pop_front();
        cv_space.notify_one();
        return true;
    }

private:
    size_t max_chunks;
    std::mutex mutex;
    std::condition_variable cv_data;
    std::condition_variable cv_space;
    std::deque<Chunk> q;
    bool closed=false;
    bool finished=false;
};

struct Chan
{
    std::shared_ptr<FastChannel> ch;
    bool fixed=false;        //asked for rather than found by a search
    long long start=0;       //first sample it gets
    bool removed=false;
    ChannelResult result;    //measurements collected (files)
    int measurement_count=0;

    //for the epochs
    std::deque<Measurement> recent;
    //sample, carrier, and its lock id*2 + 1 if its half cycle is known, of the
    //last 0.7 s (a GPS carrier phase moves half a cycle when the bits'
    //polarity is first known, in the same lock)
    std::deque<std::pair<long long,std::pair<double,int>>> phase_hist;
    double last_L=NAN;       //carrier phase at the last epoch
    long long last_L_sample=-1;
    int last_lock=-1;        //lock id at the last epoch
    int obs_lli=0;           //loss of lock since the last obs file epoch
    int rtk_lli=0;           //(and since the last RTK epoch)
    double ca_l1c_d=NAN;     //(a C/A channel's obs L less its satellite's L1C one, followed: cycles)
    int ca_l1c_half=-1;      //(and whether C/A's half cycle wasn't known then)
    int ca_slips=0;          //(and the slips that's shown up)
    double obs_L_offset=NAN; //cycles taken off its carrier phase in the obs this lock: whole ones at its start (near C/lambda), then moved with the receiver clock
    //(found by the satellite search: searched again near its last result
    //when it hasn't tracked for a while, as its own search of one block
    //can't find a weak satellite)
    long long last_tracking=-1;
    double last_retry=-1e9;
    int retries=0;
    long long last_usable=-1;//(the last usable measurement's sample)
    //(the Doppler the fix last predicted for it, from its own orbit, and when:
    //a channel that agrees with it is its own satellite, whatever else is
    //at that Doppler)
    double aid_doppler=NAN;
    double aid_t=-1e9;

    //Hatch filter of the pseudorange for the positions, and its multipath
    //from code minus carrier (for its weight)
    HatchFilter hatch;
    CmcMonitor mp;

    //code minus carrier (m) against time over the current lock: a straight
    //line fit, for the rate every satellite has in common (an SDR whose LO
    //isn't exactly where its sample clock says)
    int cmc_lock=-1;
    bool cmc_half=false;
    long long cmc_sample=-1;
    double cmc_t0=0,cmc_y0=0;
    int cmc_n=0;
    double cmc_st=0,cmc_sy=0,cmc_stt=0,cmc_sty=0;

    //vector tracking: its time came from the receiver's fix at some point
    bool used_rx_time=false;

    //unique to this channel (for the carrier phase arcs: lock ids start
    //again from 0 in a new channel)
    long long serial=0;

    //in the positions (StreamConfig::elevation_mask and cn0_mask, with hysteresis)
    bool el_in=false,cn0_in=false;
    bool in_fix=false;       //in the last fix

    //for StreamConfig::on_snapshot: its last observables, and at the last
    //fix its elevation, azimuth, corrections and residual
    ObsValue last_obs;
    long long last_obs_sample=-1;
    double el=NAN,az=NAN,iono=NAN,tropo=NAN;
    long long el_sample=-1;
    double residual=NAN;
    bool excluded=false;

    //an L1C channel (GPS III's or QZSS's L1C, beside the satellite's C/A
    //one): since when (sample) its measurements have been usable at every
    //epoch in this lock, for the switch to it (do_epoch)
    bool l1c=false;
    std::shared_ptr<std::atomic<bool>> l1c_found;//(its pilot found: its channel's log said)
    bool l1c_searched=false; //(started from a search, not a C/A channel's time: its overlay's phase found among 1800)
    int l1c_lock=-1;
    long long l1c_since=-1,l1c_last=-1;
    bool on_l1c=false;       //(the satellite's range in the last fix was its L1C's: on both its channels)

    //(with both, StreamConfig::l1c_aiding: the C/A channel's carrier follows
    //the L1C pilot's once the pilot is confirmed as the satellite's, its
    //aligned carrier steady within 0.1 cycle of C/A's own for 5 s)
    bool l1c_ok=false;       //(L1C) its pilot confirmed (until its lock changes, or C/A's signal stops agreeing with it)
    int l1c_ok_lock=-1;      //(L1C) its lock then
    std::complex<double> conf_sum=0;//(L1C) its aligned carrier less C/A's, as e^(2 pi i f) (f doubled while C/A's half cycle isn't known), summed
    int conf_n=0,conf_half=-1;
    std::vector<Measurement> fresh;//(L1C) its measurements from this chunk, taken before the C/A channels it aids run
    bool pilot_aided=false;  //(C/A) given its pilot's carrier for this chunk
    std::vector<std::pair<long long,double>> pref_tail;//(C/A) the pilot's last points from the chunk before, and their lock
    int pref_tail_lock=-1;
    double pilot_bad_s=0;    //(C/A) how long its own sums haven't agreed with the pilot's phase while strong enough to tell
    int pilot_pol_errs=0;    //(C/A) its status's pilot_polarity_errors, last seen
};

//a source someone else owns
class BorrowedSource:public SampleSource
{
public:
    explicit BorrowedSource(SampleSource *s):s(s){}
    double sample_rate() const override {return s->sample_rate();}
    size_t read(cf *out,size_t n) override
    {
        size_t got=s->read(out,n);
        if(got==0)err=s->error();
        return got;
    }
    bool is_live() const override {return s->is_live();}
    bool clock_is_now() const override {return s->clock_is_now();}
    std::string description() const override {return s->description();}
    void interrupt() override {s->interrupt();}
    std::vector<std::string> take_notes(bool all=false) override {return s->take_notes(all);}
private:
    SampleSource *s;
};

}

//GPS week now from the system clock
static int gps_week_now(int leap_seconds)
{
    std::time_t t=std::time(nullptr);
    std::tm *u=std::gmtime(&t);
    int week;
    double sow;
    gps_time_from_calendar(u->tm_year+1900,u->tm_mon+1,u->tm_mday,u->tm_hour,u->tm_min,u->tm_sec+leap_seconds,week,sow);
    return week;
}

//the time of the first sample from a recording's name: SDRuno writes UTC
//(..._20201025_223133Z_...), SDRconnect local time (SDRconnect_IQ_20261126_202858_...,
//taken to be this computer's time zone)
static bool time_from_name(const std::string &name,int leap_seconds,int &week,double &tow,std::string &how)
{
    std::smatch match;
    static const std::regex utc("(\\d{4})(\\d{2})(\\d{2})_(\\d{2})(\\d{2})(\\d{2})Z");
    static const std::regex local("(?:SDRconnect|gnss)_IQ_(\\d{4})(\\d{2})(\\d{2})_(\\d{2})(\\d{2})(\\d{2})");
    int Y,M,D,h,m,s;
    if(std::regex_search(name,match,utc))how="UTC";
    else if(std::regex_search(name,match,local))how="local time";
    else return false;
    Y=std::stoi(match[1]);
    M=std::stoi(match[2]);
    D=std::stoi(match[3]);
    h=std::stoi(match[4]);
    m=std::stoi(match[5]);
    s=std::stoi(match[6]);
    if(how=="local time")
    {
        std::tm t={};
        t.tm_year=Y-1900;
        t.tm_mon=M-1;
        t.tm_mday=D;
        t.tm_hour=h;
        t.tm_min=m;
        t.tm_sec=s;
        t.tm_isdst=-1;
        std::time_t tt=std::mktime(&t);
        std::tm *u=std::gmtime(&tt);
        if(!u)return false;
        Y=u->tm_year+1900;
        M=u->tm_mon+1;
        D=u->tm_mday;
        h=u->tm_hour;
        m=u->tm_min;
        s=u->tm_sec;
        char buf[96];
        snprintf(buf,sizeof(buf),"local time, %04d-%02d-%02d %02d:%02d:%02d UTC",Y,M,D,h,m,s);
        how=buf;
    }
    gps_time_from_calendar(Y,M,D,h,m,s+leap_seconds,week,tow);
    return true;
}

bool time_of_recording(const std::string &filename,int leap_seconds,int &week,double &tow,std::string &how)
{
    WavIqReader r;
    int Y,M,D,h,m;
    double sec;
    if(r.open(filename)&&r.start_utc(Y,M,D,h,m,sec))
    {
        char buf[96];
        snprintf(buf,sizeof(buf),"UTC, %04d-%02d-%02d %02d:%02d:%06.3f, from the file's comment",Y,M,D,h,m,sec);
        how=buf;
        gps_time_from_calendar(Y,M,D,h,m,sec+leap_seconds,week,tow);
        return true;
    }
    const std::string base=filename.substr(filename.find_last_of("/\\")+1);
    if(!time_from_name(base,leap_seconds,week,tow,how))return false;
    how+=", from the name";
    return true;
}

bool centre_of_recording(const std::string &filename,double &hz,std::string &how)
{
    {
        WavIqReader r;
        if(r.open(filename))
        {
            const double f=r.centre_hz();
            if(std::isfinite(f)&&(f>1e6))
            {
                hz=f;
                how="the file's comment";
                return true;
            }
        }
    }
    //SDRconnect and gnss_recorder: Hz (..._1572000000HZ.wav), SDRuno: kHz
    //(..._1575409kHz.wav)
    const std::string base=filename.substr(filename.find_last_of("/\\")+1);
    std::smatch m;
    if(std::regex_search(base,m,std::regex("_(\\d{6,})HZ",std::regex::icase))&&(base.find("kHz")==std::string::npos))hz=std::stod(m[1]);
    else if(std::regex_search(base,m,std::regex("_(\\d{4,})kHz")))hz=std::stod(m[1])*1000;
    else return false;
    how="the file name";
    return true;
}

long long RtkArcs::epoch(const SatId &sat,bool l1c,double t,long long serial,const void *at,int lock,bool half,bool lli,double cn0)
{
    std::map<SatId,Arc> &m=l1c?arcs_l1c:arcs;
    auto it=m.find(sat);
    if((it!=m.end())&&it->second.lost)lli=true;
    //(the cause counted: the first of these. A new lock id is a loss of lock
    //too: Lli's are losses with the lock id the same, C/A's slips against its
    //L1C, and lose's)
    int why=-1;
    if(it==m.end())started++;
    else if(!std::isfinite(prev_t)||(it->second.t!=prev_t))
    {
        //(gap: back within that many s missing, nothing else new, strong
        //enough before and the fix held: kept. RTK's epochs are whole
        //seconds, one missed 2 s on)
        const double dt=std::remainder(t-it->second.t,604800.0);
        int no=-1;
        if((gap>0)&&(dt>0)&&(dt<gap+1.5))
        {
            no=(it->second.serial!=serial)?GapChannel:(it->second.lock!=lock)?GapLock:(it->second.half!=half)?GapHalf:lli?GapLli:
               ((gap_cn0>0)&&!(it->second.cn0>=gap_cn0))?GapWeak:!holding?GapUnheld:N_gap;
            if(no<N_gap)refused[no]++;
        }
        if(no==N_gap)bridged++;
        else
        {
            why=(std::isfinite(prev2_t)&&(it->second.t==prev2_t))?Missed1:Missed;
            if(it->second.serial!=serial)missed_new++;
        }
    }
    else if(it->second.serial!=serial)why=Channel;
    else if(it->second.lock!=lock)why=Lock;
    else if(it->second.half!=half)why=Half;
    else if(lli)why=Lli;
    if(why>=0)again[why]++;
    else if((it!=m.end())&&(it->second.at!=at))moved++;
    Arc &a=m[sat];
    if((it==m.end())||(why>=0))a.arc=next++;
    a.t=t;
    a.serial=serial;
    a.at=at;
    a.lock=lock;
    a.half=half;
    a.cn0=cn0;
    a.lost=false;
    return a.arc;
}

long long RtkArcs::carry(const SatId &sat,bool l1c,long long serial,int lock,bool half,bool lli) const
{
    const std::map<SatId,Arc> &m=l1c?arcs_l1c:arcs;
    auto it=m.find(sat);
    return ((it!=m.end())&&!lli&&!it->second.lost&&(it->second.serial==serial)&&(it->second.lock==lock)&&(it->second.half==half))?it->second.arc:-1;
}

long long RtkArcs::lose(const SatId &sat,bool l1c,long long arc)
{
    std::map<SatId,Arc> &m=l1c?arcs_l1c:arcs;
    auto it=m.find(sat);
    if((it!=m.end())&&(it->second.arc==arc))it->second.lost=true;
    late++;
    return next++;
}

bool run_stream_receiver(const StreamConfig &cfg_in,ReceiverResult &result,std::string &error,const std::function<void(const std::string&)> &log,const std::atomic<bool> *stop)
{
    //the systems in use: those searched for and not turned off. One that's off
    //isn't searched for, added from the fix's predictions or in a fix, and
    //GPS off takes SBAS and QZSS (L1 C/A too) with it
    StreamConfig cfg=cfg_in;
    //(positions given out faster than the epochs come: epochs that often)
    if((cfg.fix_rate>0)&&(cfg.epoch_interval>1/cfg.fix_rate+1e-9))cfg.epoch_interval=1/cfg.fix_rate;
    if(!cfg.gps)
    {
        cfg.search_gps=false;
        cfg.fix_gps=false;
        cfg.qzss=false;
        cfg.sbas="off";
    }
    if(!cfg.galileo)
    {
        cfg.search_galileo=false;
        cfg.fix_galileo=false;
    }
    if(!cfg.beidou)
    {
        cfg.search_beidou=false;
        cfg.fix_beidou=false;
    }
    cfg.svs.erase(std::remove_if(cfg.svs.begin(),cfg.svs.end(),[&](const SatId &x)
    {
        return ((x.system==System::GPS)&&!cfg.gps)||((x.system==System::Galileo)&&!cfg.galileo)||((x.system==System::BeiDou)&&!cfg.beidou);
    }),cfg.svs.end());
    std::mutex log_mutex;
    auto say=[&](const std::string &s)
    {
        std::lock_guard<std::mutex> lock(log_mutex);
        if(log)log(s);
    };
    result=ReceiverResult();
    auto stopping=[&]{return stop&&stop->load();};
    {
        NavFilterSettings ns;
        if(!NavFilterSettings::dynamics(cfg.dynamics,ns))
        {
            error="unknown dynamics "+cfg.dynamics+" (static, walk or car)";
            return false;
        }
    }

    //---- the input
    std::unique_ptr<SampleSource> src;
    long long start_sample=1;
    if(cfg.source)src=std::make_unique<BorrowedSource>(cfg.source);
    else if(!cfg.wav_filename.empty())
    {
        WavIqReader probe;
        if(!probe.open(cfg.wav_filename))
        {
            error=probe.error();
            return false;
        }
        start_sample=1+std::llround(cfg.offset_seconds*probe.sample_rate());
        long long max_samples=std::isfinite(cfg.seconds)?std::llround(cfg.seconds*probe.sample_rate()):-1;
        probe.close();
        auto w=std::make_unique<WavSource>();
        if(!w->open(cfg.wav_filename,start_sample,max_samples))
        {
            error=w->error();
            return false;
        }
        if(start_sample>w->total_samples())
        {
            error="the offset is past the end of the recording";
            return false;
        }
        src=std::move(w);
    }
    else if(!cfg.raw_filename.empty())
    {
        auto r=std::make_unique<RawSource>();
        if(!r->open(cfg.raw_filename,cfg.format,cfg.sample_rate))
        {
            error=r->error();
            return false;
        }
        src=std::move(r);
    }
    else if(!cfg.tcp.empty())
    {
        auto t=std::make_unique<TcpSource>();
        if(!t->open(cfg.tcp,cfg.format,cfg.sample_rate))
        {
            error=t->error();
            return false;
        }
        src=std::move(t);
    }
    else
    {
        error="no input";
        return false;
    }
    //(a test: the input through the SDRplay sample numbering, with faults)
    if(!cfg.numbering_test.empty())
    {
        auto t=std::make_unique<NumberingTestSource>(std::move(src));
        if(!t->configure(cfg.numbering_test))
        {
            error=t->error();
            return false;
        }
        src=std::move(t);
    }
    if(cfg.realtime&&!src->is_live())src=std::make_unique<PacedSource>(std::move(src));
    //(a DC offset strong enough to matter taken out: DcBlockSource)
    DcBlockSource *dc_block=nullptr;
    if(cfg.dc_block_dbhz>0)
    {
        auto d=std::make_unique<DcBlockSource>(std::move(src),cfg.dc_block_dbhz);
        dc_block=d.get();
        src=std::move(d);
    }
    //(an SDR too slow for the tracking's one-sample early and late
    //correlators is interpolated first: only when asked for)
    if(cfg.upsample>1)
    {
        src=std::make_unique<UpsampleSource>(std::move(src),cfg.upsample);
        //(sample numbers count the interpolated samples from here)
        start_sample=1+(long long)cfg.upsample*(start_sample-1);
    }
    const bool live=src->is_live();
    const double Fs=src->sample_rate();
    if((Fs<1000)||(std::fmod(Fs,1000)!=0))
    {
        error="the sample rate must be a multiple of 1kHz";
        return false;
    }
    result.Fs=Fs;
    result.start_sample=start_sample;
    const long long live_max_samples=(!cfg.wav_filename.empty()||!std::isfinite(cfg.seconds))?-1:std::llround(cfg.seconds*Fs);

    //---- nav data and the GPS week
    //the store, almanac and parsers are shared with the channels (which
    //decode on the pool's threads) so they go behind nav_mutex
    uint32_t shared_tlm=0,shared_flags=0;
    int shared_tlm_rev=0,shared_tlm_given=0;
    std::mutex nav_mutex;
    EphemerisStore store;
    AlmanacStore almanac;
    SolverSettings ss=cfg.corrections;
    if(!cfg.nav_filename.empty())
    {
        if(!read_rinex_nav(cfg.nav_filename,store,error))return false;
    }
    bool week_fixed=false;
    {
        std::string how;
        int name_week=0;
        double name_tow=0;
        std::string name_how;
        if(cfg.gps_week>0)
        {
            ss.gps_week=cfg.gps_week;
            week_fixed=true;
            how="from the settings";
        }
        else if((cfg.approx_tow>=0)&&(cfg.approx_week>0))
        {
            ss.gps_week=cfg.approx_week;
            how="from the time given";
        }
        else if(!cfg.wav_filename.empty()&&time_of_recording(cfg.wav_filename,cfg.leap_seconds,name_week,name_tow,name_how))
        {
            ss.gps_week=name_week;
            how="from the recording's date, "+name_how;
        }
        else if(src->is_live()&&!cfg.realtime&&(!cfg.source||src->clock_is_now()))
        {
            ss.gps_week=gps_week_now(cfg.leap_seconds);
            how="from the system clock";
        }
        else if(store.size()>0)
        {
            ss.gps_week=store.most_common_week();
            how="from the nav file";
        }
        if(ss.gps_week>0)say(fmt("using GPS week %d (%s)",ss.gps_week,how.c_str()));
        else if(cfg.decode_nav)say("the GPS week will come from the nav data");
        result.gps_week=ss.gps_week;
    }
    const int week_guess=ss.gps_week;

    //---- warm start
    //the approximate time of the first sample
    int approx_week=0;
    double approx_tow=-1;
    std::string approx_time_how;
    {
        std::string name_how;
        if(cfg.approx_tow>=0)
        {
            approx_week=cfg.approx_week;
            approx_tow=cfg.approx_tow;
            approx_time_how="given";
        }
        else if(!cfg.wav_filename.empty()&&time_of_recording(cfg.wav_filename,cfg.leap_seconds,approx_week,approx_tow,name_how))
        {
            approx_tow+=cfg.offset_seconds;
            approx_time_how="from the recording ("+name_how+")";
        }
        //(an SDR's samples too: they come through StreamConfig::source, which
        //was taken to be the simulator's or a test's, so the RSP1A always
        //started cold, with no time to predict the sky from: GPS searched
        //+-20 kHz and BeiDou everywhere, 19 s, and the first fix took 16-22 s)
        else if(src->is_live()&&!cfg.realtime&&(!cfg.source||src->clock_is_now()))
        {
            std::time_t t=std::time(nullptr);
            std::tm *u=std::gmtime(&t);
            gps_time_from_calendar(u->tm_year+1900,u->tm_mon+1,u->tm_mday,u->tm_hour,u->tm_min,u->tm_sec+cfg.leap_seconds,approx_week,approx_tow);
            approx_time_how="from the system clock";
        }
    }
    //the state from last time
    //Hz: the measured minus the predicted Doppler (the receiver's oscillator
    //error). (Atomic: worked out again every minute, and the searches read it)
    std::atomic<double> osc_offset{0};
    //the receiver's own Galileo minus GPS delay (PvtSettings::isb_hardware):
    //the Galileo clock offset from fixes that work it out, less -c*(GST-GPS).
    //Saved with the tuner offset it was measured at, as it depends on where
    //L1 is in the SDR's passband
    double isb_hw=0,isb_hw_run=0;
    int isb_hw_n=0;
    bool isb_hw_known=false;
    //and BeiDou's (PvtSettings::isb_bds_hardware): its clock offset less
    //-c*(BDT-GPS) as BGTO broadcasts it. Until there's a BGTO, the whole
    //offset as fixes with both work it out (this run's, after 50 of them:
    //PvtSettings::isb_bds_fallback)
    double bds_hw=0,bds_hw_run=0,bds_all=0,bds_all_run=0;
    int bds_hw_n=0,bds_all_n=0;
    bool bds_hw_known=false;
    //and QZSS's clock offset from GPS's (PvtSettings::qzss_offset): its
    //clocks' datum, about -1.1 m on 29 November. The filters work it out
    //(started from this); after 50 fixes with QZSS and 4 or more GPS
    //satellites, this run's latest is kept, for restarts, and for the state
    //after 600 (else the state's is kept)
    double qzss_off=0,qzss_off_state=NAN;
    int qzss_off_n=0;
    //(what's learnt about the receiver over a run, kept in the state: each
    //from fixes 5 minutes or more after the first (StreamConfig::
    //learn_settle_s: the filters' first minutes were 0.3-0.8 m out for
    //Galileo and BeiDou and up to 4 m for QZSS), and starting from the
    //state's as if it were 10 minutes of fixes, so a short run only nudges
    //it. QZSS's: the average of what the filters work out, saved)
    const double learn_prior=600.0/cfg.epoch_interval;
    double isb_hw_w0=0,bds_hw_w0=0,qzss_avg_w0=0;
    double qzss_avg_run=0;
    int qzss_avg_n=0;
    //(and what the filters have each now, before it's learnt: the GUI's
    //State tab shows them as settling)
    double gal_now=NAN,bds_now=NAN,qzss_now=NAN;
    bool qzss_off_known=false;
    double qzss_off_said=NAN;
    //and L1C's against C/A's (l1c_match.h: L1C's ranges are matched to C/A's
    //in do_epoch), from satellites tracked on both whose CNAV-2 gives their
    //ISCs: the state's until this run has one. And each satellite's own L1C
    //less C/A less that (-c*(ISC_L1CP-ISC_L1CA), the satellite's whatever
    //the receiver), for GPS III satellites whose CNAV-2 doesn't give them
    L1cMatch l1c_match;
    std::atomic<bool> osc_known{false};
    bool osc_learnt=false;//(worked out this run)
    //(and measured this run: from the satellites a search found, or those
    //tracked, agreeing (consensus). The state's is a starting guess until
    //then, checked at every start)
    std::atomic<bool> osc_measured{false};
    double osc_state=NAN;//(the state's, for the log)
    //(the check of the channels against it: when next, and when each
    //satellite was last made to search again)
    double osc_recheck_t=0;
    std::map<SatId,double> osc_rechecked;
    int osc_ring=0;//(the live searches' window while it's not known)
    //(the receiver's velocity, east, north and up m/s, as the start's
    //measurement found it: 0 unless it was moving)
    double rx_v_meas[3]={0,0,0};
    //(the middle of what the searches found bounds it to, NAN none: the
    //channels' limits until it's measured)
    std::atomic<double> osc_bound_mid{NAN};
    //(and half its width, and the motion the searches allow for once it's
    //measured (Hz): the channels' own windows, StreamConfig::narrow_channel_search)
    std::atomic<double> osc_bound_half{NAN},chan_motion_hz{0};
    double osc_learnt_t=-1e9,osc_said=NAN;//(s of signal it was last worked out; the Hz last said)
    //(when each of those was last measured, GPS week and seconds: this run's
    //once it has one, else the state's (0 and NAN not known); and from how
    //many fixes, or satellites for the oscillator. Kept in the state with
    //them, and shown in the GUI's State tab)
    struct WhenLearned
    {
        int week=0;
        double tow=NAN;
        int n=0;
    };
    WhenLearned osc_when,isb_hw_when,bds_hw_when,qzss_off_when,l1c_b_when,lo_when;
    //(the SDR's LO against its sample clock, Hz, from the state: for the
    //code's aiding from the start, StreamConfig::lo_to_code_aiding)
    double lo_state=NAN;
    //(L1C's delay's: this run's as soon as it has one, at each fix)
    auto l1c_b_now=[&](int week,double tow){if(std::isfinite(l1c_match.b_run))l1c_b_when={week,tow,l1c_match.b_sats};};
    bool have_last_fix=false;
    double last_fix_lla[3]={0,0,0};
    //(SBAS satellites' positions, ECEF m, by PRN: where each said it was
    //(MT9), kept in the state as GEOs hardly move, for the sky at the start)
    std::map<int,std::array<double,3>> sbas_geo;
    if(!cfg.state_dir.empty())
    {
        std::string err;
        int n_eph=0;
        EphemerisStore st;
        if(read_rinex_nav(cfg.state_dir+"/ephemerides.rnx",st,err))
        {
            for(const Ephemeris &e:st.all())
            {
                Ephemeris x=e;
                x.source="state";
                if(store.add_if_new(x))n_eph++;
            }
            if(!store.gps_iono.valid&&st.gps_iono.valid)store.gps_iono=st.gps_iono;
            if(!store.gal_iono.valid&&st.gal_iono.valid)store.gal_iono=st.gal_iono;
            if(!store.gps_utc.valid&&st.gps_utc.valid)store.gps_utc=st.gps_utc;
            if(!store.gal_utc.valid&&st.gal_utc.valid)store.gal_utc=st.gal_utc;
            if(!store.ggto.valid&&st.ggto.valid)store.ggto=st.ggto;
            if(!store.bds_utc.valid&&st.bds_utc.valid)store.bds_utc=st.bds_utc;
            if(!store.bgto_gps.valid&&st.bgto_gps.valid)store.bgto_gps=st.bgto_gps;
            if(!store.bgto_gal.valid&&st.bgto_gal.valid)store.bgto_gal=st.bgto_gal;
            if(!store.bds_iono.valid&&st.bds_iono.valid)store.bds_iono=st.bds_iono;
        }
        almanac.load_yuma(cfg.state_dir+"/almanac_gps.txt",System::GPS,err);
        almanac.load_yuma(cfg.state_dir+"/almanac_gal.txt",System::Galileo,err);
        almanac.load_yuma(cfg.state_dir+"/almanac_bds.txt",System::BeiDou,err);
        {
            std::ifstream g(cfg.state_dir+"/sbas_geo.txt");
            int prn;
            double x,y,z;
            while(g>>prn>>x>>y>>z)if((prn>=120)&&(prn<=158))sbas_geo[prn]={x,y,z};
        }
        //(an ephemeris kept from a channel that was tracking another
        //satellite's signal is that one's orbit under the wrong number: not
        //the satellite's own if its almanac puts it elsewhere, or if it's
        //another satellite's orbit too, whose the almanacs then say)
        {
            const std::vector<Ephemeris> all=store.all();
            std::vector<bool> bad(all.size(),false);
            std::vector<double> dist(all.size());
            for(size_t i=0;i<all.size();i++)
            {
                dist[i]=ephemeris_vs_almanac(all[i],almanac);
                if(std::isfinite(dist[i])&&(dist[i]>not_its_own_m))bad[i]=true;
            }
            for(size_t i=0;i<all.size();i++)for(size_t j=i+1;j<all.size();j++)
            {
                if((all[i].sat==all[j].sat)||!same_orbit(all[i],all[j]))continue;
                const bool fi=std::isfinite(dist[i])&&(dist[i]<=not_its_own_m),fj=std::isfinite(dist[j])&&(dist[j]<=not_its_own_m);
                if(fi&&!fj)bad[j]=true;
                else if(fj&&!fi)bad[i]=true;
                else if(!fi&&!fj)bad[i]=bad[j]=true;
            }
            std::string which;
            int n=0;
            for(size_t i=0;i<all.size();i++)if(bad[i])
            {
                const Ephemeris &x=all[i];
                n+=store.remove_if([&](const Ephemeris &y){return (y.sat==x.sat)&&(y.week==x.week)&&(y.toe==x.toe)&&(y.iode==x.iode);});
                if(which.find(x.sat.str())==std::string::npos)which+=(which.empty()?"":" ")+x.sat.str();
            }
            if(n)
            {
                n_eph-=n;
                say(fmt("left out %d ephemerides from the state that weren't their satellites' own (kept from channels tracking another satellite's signal): ",n)+which);
            }
        }
        std::ifstream lf(cfg.state_dir+"/last_fix.txt");
        std::string line;
        //(after a learned value: when it was measured and from how many, if
        //it says: states before 30 November don't)
        auto read_when=[](std::istringstream &is,WhenLearned &w)
        {
            int wk=0,n=0;
            double tw=NAN;
            if(is>>wk>>tw)
            {
                w.week=wk;
                w.tow=tw;
                if(is>>n)w.n=n;
            }
        };
        while(std::getline(lf,line))
        {
            std::istringstream is(line);
            std::string key;
            is>>key;
            if(key=="position")
            {
                if(is>>last_fix_lla[0]>>last_fix_lla[1]>>last_fix_lla[2])have_last_fix=true;
            }
            else if(key=="oscillator_offset_hz")
            {
                double v;
                if(is>>v)
                {
                    osc_offset=v;
                    osc_known=true;
                    osc_state=v;
                    read_when(is,osc_when);
                }
            }
            else if(key=="lo_minus_sample_clock_hz")
            {
                //(with the tuner offset and sample rate it was measured at:
                //a synthesizer's rounding is its tuning's)
                double v,tuner,fs;
                if((is>>v>>tuner>>fs)&&std::isfinite(v)&&(std::abs(v)<1000)&&(std::abs(tuner-cfg.tuner_frequency_offset_for_carrier_aiding)<1)&&(std::abs(fs-Fs)<1))
                {
                    lo_state=v;
                    read_when(is,lo_when);
                }
            }
            else if(key=="galileo_minus_gps_m")
            {
                double v,tuner;
                if((is>>v>>tuner)&&(std::abs(tuner-cfg.tuner_frequency_offset_for_carrier_aiding)<1000))
                {
                    isb_hw=isb_hw_run=v;
                    isb_hw_w0=learn_prior;
                    isb_hw_known=true;
                    read_when(is,isb_hw_when);
                }
            }
            else if(key=="beidou_minus_gps_m")
            {
                double v,tuner;
                if((is>>v>>tuner)&&(std::abs(tuner-cfg.tuner_frequency_offset_for_carrier_aiding)<1000))
                {
                    bds_hw=bds_hw_run=v;
                    bds_hw_w0=learn_prior;
                    bds_hw_known=true;
                    read_when(is,bds_hw_when);
                }
            }
            else if(key=="qzss_minus_gps_m")
            {
                double v;
                if((is>>v)&&std::isfinite(v)&&(std::abs(v)<10))
                {
                    qzss_off=qzss_off_state=qzss_avg_run=v;
                    qzss_avg_w0=learn_prior;
                    qzss_off_known=true;
                    read_when(is,qzss_off_when);
                }
            }
            else if(key=="l1c_minus_ca_m")
            {
                double v,tuner;
                if((is>>v>>tuner)&&std::isfinite(v)&&(std::abs(tuner-cfg.tuner_frequency_offset_for_carrier_aiding)<1000))
                {
                    l1c_match.b_state=v;
                    read_when(is,l1c_b_when);
                }
            }
            else if(key=="l1c_satellite_m")
            {
                std::string name;
                double v;
                SatId id;
                if((is>>name>>v)&&SatId::parse(name,id)&&std::isfinite(v)&&(std::abs(v)<30))l1c_match.sat_state[id]=v;
            }
        }
        say(fmt("state from %s: %d ephemerides, %d GPS and %d Galileo almanacs",cfg.state_dir.c_str(),n_eph,almanac.count(System::GPS),almanac.count(System::Galileo))+
            (have_last_fix?fmt(", last fix %.4f %.4f",last_fix_lla[0],last_fix_lla[1]):std::string())+(osc_known?fmt(", oscillator offset %.0f Hz",osc_offset.load()):std::string())+
            (isb_hw_known?fmt(", Galileo delayed %.1f m against GPS",isb_hw):std::string())+(bds_hw_known?fmt(", BeiDou %.1f m",bds_hw):std::string())+
            (qzss_off_known?fmt(", QZSS %.2f m",qzss_off):std::string())+
            (std::isfinite(l1c_match.b_state)?fmt(", L1C %.2f m against C/A",l1c_match.b_state):std::string())+
            (std::isfinite(lo_state)?fmt(", its LO %.1f Hz from its sample clock",lo_state):std::string()));
    }
    if(!cfg.almanac_filename.empty())
    {
        std::string err;
        if(!almanac.load_yuma(cfg.almanac_filename,System::GPS,err))say(err);
        else say(fmt("almanac from %s: %d GPS",cfg.almanac_filename.c_str(),almanac.count(System::GPS)));
    }
    bool have_rx_approx=cfg.have_approx||have_last_fix;
    double rx_approx_xyz[3]={0,0,0};
    if(have_rx_approx)
    {
        const double *lla=cfg.have_approx?cfg.approx_lla:last_fix_lla;
        lla_to_ecef(lla[0],lla[1],lla[2],rx_approx_xyz[0],rx_approx_xyz[1],rx_approx_xyz[2]);
    }
    //(where the receiver is: that, then each fix's)
    double approx_xyz[3]={rx_approx_xyz[0],rx_approx_xyz[1],rx_approx_xyz[2]};
    bool have_approx=have_rx_approx;
    std::vector<PredictedSat> sky;
    if(cfg.warm_start&&have_rx_approx&&(approx_tow>=0))
    {
        //(tracked from a bit below the mask, ready for when they're in)
        const double track_mask=cfg.elevation_mask-cfg.elevation_hysteresis;
        sky=predict_sky(store,almanac,approx_week,approx_tow,rx_approx_xyz,track_mask);
        //(BeiDou: only BDS-3's MEOs and IGSOs have B1C; and none if not wanted)
        sky.erase(std::remove_if(sky.begin(),sky.end(),[&](const PredictedSat &p)
        {
            //(only the systems in use; BeiDou's with B1C; not one whose only
            //ephemerides are CNAV-2's, with no sign of a C/A: QZS-1R)
            if(p.sat.system==System::GPS)
            {
                bool cnav2=false,lnav=false;
                for(const Ephemeris &e:store.all())if(e.sat==p.sat)(e.cnav2?cnav2:lnav)=true;
                return !cfg.search_gps||(cnav2&&!lnav);
            }
            if(p.sat.system==System::Galileo)return !cfg.search_galileo;
            return !cfg.search_beidou||!beidou_has_b1c(p.sat.prn);
        }),sky.end());
        if(!sky.empty())say("warm start (time "+approx_time_how+"): "+predicted_sky_str(sky,track_mask)+(osc_known?fmt(", oscillator offset %.0f Hz",osc_offset.load()):std::string()));
        else if(predict_sky(store,almanac,approx_week,approx_tow,rx_approx_xyz,-90).empty())say("warm start: no satellites predicted (no ephemerides or almanac for the time): searching for them all");
        //(orbits, but none of them up from where it thinks it is: moved, or
        //the time's wrong)
        else say(fmt("warm start: none of the satellites with orbits for the time are above %.0f degrees from the rough position (moved?): searching for them all",track_mask));
    }
    std::map<SatId,double> predicted_doppler;
    std::map<SatId,PredictedSat> predicted_sat;//(and where each is, for the receiver's own Doppler)
    for(const PredictedSat &p:sky)predicted_sat[p.sat]=p;
    for(const PredictedSat &p:sky)predicted_doppler[p.sat]=p.doppler;
    std::map<int,std::unique_ptr<GpsLnavParser>> gps_parsers;
    std::map<int,std::unique_ptr<GalileoNavParser>> gal_parsers;
    int week_candidate=0,week_candidate_n=0;
    std::map<int,int> bds_hs;//(BeiDou satellites' health from B-CNAV1 subframe 3, under nav_mutex)
    //(and the rest of what subframe 3 says of the satellite sending it, for
    //its next ephemeris: SISMAI, the SISAI indices, t_op and AIF)
    struct BdsSf3Status{double sismai=NAN,sisai_oe=NAN,sisai_ocb=NAN,sisai_oc1=NAN,sisai_oc2=NAN,t_op=NAN;int aif=0;};//(NAN: not said yet)
    std::map<int,BdsSf3Status> bds_sf3;
    std::map<int,int> bds_pages,bds_bgto_ids;//(subframe 3 pages decoded, by type; BGTO's GNSS IDs)
    int bds_reduced_at_limit=0;//(reduced almanacs left out: bcnav1_parse_sf3)
    //the receiver's GPS time of week at the last epoch, in ss.gps_week (-1
    //before the first): the week moves on when it goes round past 604800
    //(do_epoch), and a week from the nav data is checked against it
    double week_ref_tow=-1;
    auto new_week=[&](int w,double end_tow,const char *from)
    {
        //nav_mutex is held. end_tow: the GPS time of week at the end of the
        //message the week is from, which can be past the end of that week
        //(Galileo's last page of a week ends on the next one's 0, BeiDou's
        //last frame 14 s into the next GPS week), -1 if not known
        if(w<=0)return;
        if(end_tow>=0)
        {
            while(end_tow>=604800)
            {
                w++;
                end_tow-=604800;
            }
            //(the receiver's own time, to within an hour: nothing new. Just
            //after the week rolls over, the old week's last messages are
            //still being decoded)
            if((ss.gps_week>0)&&(week_ref_tow>=0)&&(std::abs((w-ss.gps_week)*604800.0+(end_tow-week_ref_tow))<3600))
            {
                week_candidate_n=0;
                return;
            }
        }
        if(week_fixed)return;
        if(w==ss.gps_week)
        {
            week_candidate_n=0;
            return;
        }
        //(once there's a week, a different one has to come twice in a row: a
        //subframe 1 with a wrong week that got through its parity, live, had
        //the week 2604 rather than 2446 until Galileo's next, and no
        //ephemeris was usable meanwhile)
        if(ss.gps_week>0)
        {
            if(w!=week_candidate)
            {
                week_candidate=w;
                week_candidate_n=1;
                return;
            }
            if(++week_candidate_n<2)return;
        }
        week_candidate_n=0;
        ss.gps_week=w;
        result.gps_week=w;
        say(fmt("GPS week %d (%s)",w,from));
    };
    //satellites found by their nav data to be tracking another satellite's
    //signal (ephemeris_check.h), for the main thread to drop (the channels
    //decode on the pool's threads: under nav_mutex), and each satellite's
    //C/N0 after the last chunk, to tell an impostor from the real one when
    //there's no almanac to (also under nav_mutex)
    std::vector<std::pair<SatId,std::string>> not_own;
    std::map<SatId,double> cn0_now;
    std::set<SatId> cnav2_same_said;//(a CNAV-2 ephemeris with another satellite's orbit: said)
    auto add_ephemeris=[&](const Ephemeris &e0)
    {
        Ephemeris e=e0;
        e.source="decoded";
        //(the satellite's own? Its almanac puts it there, and it's not
        //another satellite's orbit)
        //(a CNAV-2 one that isn't is just left out: its L1C channel is the
        //odd one, not the C/A channel the impostors' check would drop)
        const double d=ephemeris_vs_almanac(e,almanac);
        if(std::isfinite(d)&&(d>not_its_own_m))
        {
            //(another satellite's signal, a cross-correlation, is 20 dB or
            //more under the one it's from: with no satellite of its system
            //10 dB stronger than it now, it's the almanac that's wrong, and
            //that's left out instead. Live, 30 November, an almanac computed
            //a week out had every BeiDou satellite at 44-49 dB-Hz dropped)
            const double own=cn0_now.count(e.sat)?cn0_now[e.sat]:NAN;
            double strongest=-1e9;
            for(const auto &kv:cn0_now)if((kv.first.system==e.sat.system)&&!(kv.first==e.sat)&&std::isfinite(kv.second))strongest=std::max(strongest,kv.second);
            if(!e.cnav2&&std::isfinite(own)&&(strongest<own+10))
            {
                say(fmt("%s: its new ephemeris is %.0f km from where its almanac puts it, but at %.0f dB-Hz",e.sat.str().c_str(),d/1000,own)+
                    fmt(" (the strongest of its system %.0f) it can't be another satellite's signal: its almanac is left out",strongest));
                almanac.remove(e.sat);
            }
            else
            {
                if(e.cnav2)say(fmt("%s: a CNAV-2 ephemeris %.0f km from where its almanac puts it, left out",e.sat.str().c_str(),d/1000));
                else not_own.push_back({e.sat,fmt("decoded an ephemeris %.0f km from where its almanac puts it",d/1000)});
                return;
            }
        }
        for(const Ephemeris &o:store.all())
        {
            if((o.sat==e.sat)||!same_orbit(e,o))continue;
            if(e.cnav2)
            {
                if(cnav2_same_said.insert(e.sat).second)say(e.sat.str()+": a CNAV-2 ephemeris with "+o.sat.str()+"'s orbit, left out");
                return;
            }
            //(the same orbit as another satellite's: the real one is the one
            //its almanac agrees with, else the much stronger signal)
            const double dov=ephemeris_vs_almanac(o,almanac);
            const bool e_fits=std::isfinite(d),o_fits=std::isfinite(dov)&&(dov<=not_its_own_m);
            const double ce=cn0_now.count(e.sat)?cn0_now[e.sat]:0,co=cn0_now.count(o.sat)?cn0_now[o.sat]:0;
            if((e_fits&&!o_fits)||(!e_fits&&!o_fits&&(ce>co+6)))
            {
                const SatId os=o.sat;
                store.remove_if([&](const Ephemeris &x){return (x.sat==os)&&same_orbit(x,e);});
                not_own.push_back({os,"had "+e.sat.str()+"'s orbit as its ephemeris"});
                break;
            }
            not_own.push_back({e.sat,"decoded "+o.sat.str()+"'s orbit as its ephemeris"});
            return;
        }
        if(store.add_if_new(e))
        {
            int ng=0,ne=0,nj=0,nc=0;
            for(const Ephemeris &x:store.all())(x.sat.qzss()?nj:((x.sat.system==System::GPS)?ng:((x.sat.system==System::BeiDou)?nc:ne)))++;
            //(a CNAV-2 one against the satellite's LNAV one, if it has one
            //within 2 hours: over the hour about its toe, the orbits and an
            //L1 C/A user's clock, LNAV's with TGD and CNAV-2's with TGD and
            //ISC_L1CA)
            std::string vs;
            if(e.cnav2)
            {
                const Ephemeris *l=store.closest_of(e.sat,false,e.week,e.toe);
                if(l&&(std::abs((l->week-e.week)*604800.0+l->toe-e.toe)<=7200))
                {
                    double wp=0,wc=0;
                    for(double dt=-1800;dt<=1800;dt+=600)
                    {
                        double p[3],q[3],cp,cq;
                        SatPosOptions opt;
                        satellite_position(*l,e.week,e.toe+dt,true,opt,p,cp);
                        satellite_position(e,e.week,e.toe+dt,true,opt,q,cq);
                        if(!e.sat.qzss()&&std::isfinite(e.isc_l1ca))cq+=e.isc_l1ca;
                        wp=std::max(wp,std::sqrt((p[0]-q[0])*(p[0]-q[0])+(p[1]-q[1])*(p[1]-q[1])+(p[2]-q[2])*(p[2]-q[2])));
                        wc=std::max(wc,SPEED_OF_LIGHT*std::abs(cp-cq));
                    }
                    vs=fmt("; against its LNAV one (IODE %d) over an hour: orbits within %.2f m, an L1 C/A user's clocks within %.2f m",(int)l->iode,wp,wc);
                }
            }
            //(its toe, a GPS time of week, said so: the GUI's log shows this
            //line as it is, and every other time there is UTC's)
            say((e.cnav2?fmt("%s CNAV-2 ephemeris (L1C) toe ",e.sat.str().c_str()):fmt("%s ephemeris %s %d toe ",e.sat.str().c_str(),(e.sat.system==System::Galileo)?"IODnav":"IODE",(int)e.iode))+gps_tow_to_str(e.toe)+" GPS time"+
                (e.cnav2&&std::isfinite(e.isc_l1cp)?fmt(" (ISC_L1CP %.2f ns)",e.isc_l1cp*1e9):std::string())+
                (std::isfinite(e.tgd_b1cp)?fmt(" (B-CNAV1: B1C pilot TGD %.2f ns)",e.tgd_b1cp*1e9):std::string())+
                fmt(" (%d GPS, %d Galileo",ng,ne)+(nj?fmt(", %d QZSS",nj):std::string())+(nc?fmt(", %d BeiDou)",nc):std::string(")"))+vs);
        }
        //(GPS's and QZSS's LNAV health, from each subframe 1: set unhealthy,
        //or healthy again, within an issue comes as the same issue again,
        //which the store had dropped as one it has, so the change went
        //unseen until the next IODE. Now on every LNAV ephemeris of it)
        else if((e.sat.system==System::GPS)&&!e.cnav2)
        {
            if(store.set_health_bits(e.sat,false,0x3F,e.health)>0)
                say(fmt(e.healthy_e1()?"%s's health is %d now (subframe 1)":"%s says it's unhealthy now (subframe 1 health %d): left out",e.sat.str().c_str(),e.health));
        }
    };
    auto add_almanac=[&](const Almanac &a)
    {
        Almanac old;
        bool had=almanac.get(a.sat,old);
        almanac.add(a);
        if(!had)
        {
            const int nc=almanac.count(System::BeiDou);
            say(fmt("almanac %s (%d GPS, %d Galileo",a.sat.str().c_str(),almanac.count(System::GPS),almanac.count(System::Galileo))+(nc?fmt(", %d BeiDou)",nc):std::string(")")));
        }
    };
    auto gps_parser=[&](int prn)->GpsLnavParser&
    {
        std::unique_ptr<GpsLnavParser> &p=gps_parsers[prn];
        if(!p)
        {
            p=std::make_unique<GpsLnavParser>(prn);
            p->approx_week=week_guess;
            p->on_ephemeris=add_ephemeris;
            //(a subframe 1 never spans the end of a week: 604800 is a whole
            //number of 30 s frames)
            p->on_week=[&](int w){new_week(w,-1,"from subframe 1");};
            //(QZSS's subframe 4 page 18 has an ionosphere for Japan, and its
            //subframes 4 and 5 QZSS almanacs: just its ephemeris and week)
            if(prn<=32)
            {
                p->on_almanac=add_almanac;
                p->on_iono_utc=[&](const IonoParams &io,const UtcParams &u)
                {
                    bool first=!store.gps_utc.valid;
                    store.gps_iono=io;
                    store.gps_utc=u;
                    if(first)say(fmt("GPS ionosphere and UTC (GPS-UTC %d s)",u.dt_ls));
                };
            }
        }
        return *p;
    };
    auto gal_parser=[&](int prn)->GalileoNavParser&
    {
        std::unique_ptr<GalileoNavParser> &p=gal_parsers[prn];
        if(!p)
        {
            p=std::make_unique<GalileoNavParser>(prn);
            p->on_ephemeris=add_ephemeris;
            p->on_almanac=add_almanac;
            //(its E1-B health from every word type 5, on every ephemeris of
            //it: one set unhealthy, or healthy again, within an IODnav makes
            //no new ephemeris, so the change went unseen until the next
            //IODnav, 10 minutes on or up to 2 hours if uploads stop)
            p->on_health=[&,prn](int h)
            {
                SatId sid;
                sid.system=System::Galileo;
                sid.prn=prn;
                if(store.set_health_bits(sid,false,7,h)>0)
                    say((h&7)?fmt("E%02d says it's unhealthy now (E1-B HS %d, DVS %d): left out",prn,(h>>1)&3,h&1):fmt("E%02d says it's healthy again",prn));
            };
            //(word type 4 from another satellite: tracking its signal)
            p->on_other_satellite=[&,prn](int svid)
            {
                SatId sid;
                sid.system=System::Galileo;
                sid.prn=prn;
                not_own.push_back({sid,fmt("decoded nav data that's E%02d's",svid)});
            };
            p->on_utc=[&](const GalileoUtc &u)
            {
                bool first=!store.gal_utc.valid;
                UtcParams x;
                x.A0=u.A0;x.A1=u.A1;x.tot=u.t0t;x.wnt=u.wn0t;x.dt_ls=u.dt_ls;x.wn_lsf=u.wn_lsf;x.dn=u.dn;x.dt_lsf=u.dt_lsf;
                x.valid=true;
                x.sent=u.sent;
                store.gal_utc=x;
                if(first)say(fmt("Galileo GST-UTC (%d s)",u.dt_ls));
            };
            p->on_iono=[&](const GalileoIono &g)
            {
                bool changed=!store.gal_iono.valid||(store.gal_iono.ai[0]!=g.ai0)||(store.gal_iono.ai[1]!=g.ai1)||(store.gal_iono.ai[2]!=g.ai2);
                store.gal_iono.ai[0]=g.ai0;
                store.gal_iono.ai[1]=g.ai1;
                store.gal_iono.ai[2]=g.ai2;
                store.gal_iono.flags=g.flags;
                store.gal_iono.valid=true;
                store.gal_iono.sent=g.sent;
                if(changed)say(fmt("Galileo ionosphere (NeQuick G) ai0 %.2f ai1 %.4f ai2 %.6f",g.ai0,g.ai1,g.ai2));
            };
            p->on_ggto=[&](const GalileoGgto &g)
            {
                bool first=!store.ggto.valid;
                store.ggto.A0G=g.A0G;store.ggto.A1G=g.A1G;store.ggto.t0G=g.t0G;store.ggto.wn0G=g.wn0G;
                store.ggto.valid=true;
                store.ggto.sent=g.sent;
                if(first)say(fmt("Galileo GST-GPS %.1f ns",g.A0G*1e9));
            };
        }
        return *p;
    };

    //---- threads
    int nthreads=cfg.threads>0?cfg.threads:(int)std::max(1u,std::thread::hardware_concurrency());
    ParallelFor pool(nthreads);
    //(live, the searches' threads below the tracking's: on a slow laptop a
    //long search (BeiDou's took 20 s of CPU on an i7 at the start) shared
    //the CPU evenly with the tracking, which fell behind and the SDR lost
    //samples)
    BackgroundQueue searches(live?std::max(1,nthreads/2):1,live);
    //for satellite searches. files use the main pool as nothing else is
    //going on, live input gets its own so the tracking isn't held up
    ParallelFor live_search_pool(live?std::max(1,nthreads/2):1,live);
    ParallelFor *search_pool=live?&live_search_pool:&pool;

    say("--------------------");
    say("input "+src->description());
    say(fmt("sample rate %g Hz, %d threads, %s",Fs,nthreads,live?"live":"file"));

    //---- channels
    std::vector<Chan> chans;
    long long chan_serial=0;
    long long processed=start_sample-1;//last sample given to the channels
    //(StreamConfig::lo_to_code_aiding: Hz out of the carrier the code is aided
    //from, as each channel's set_code_lo_hz. 0 unless it's on: the state's
    //until this run measures it)
    double code_lo_hz=(cfg.lo_to_code_aiding&&std::isfinite(lo_state))?lo_state:0;
    //the channels' settings: a signal's, and the receiver's
    auto channel_settings=[&](Signal signal)->ChannelSettings
    {
        ChannelSettings cs=ChannelSettings::defaults(signal,Fs);
        cs.use_carrier_aiding=cfg.use_carrier_aiding;
        cs.tuner_frequency_offset_for_carrier_aiding=cfg.tuner_frequency_offset_for_carrier_aiding;
        cs.verbose=cfg.verbose;
        cs.fine_acquisition=cfg.fine_acquisition;
        //the PLLs' bandwidth for how the antenna moves: narrower is better
        //with weak signals (a 5-7 Hz GPS loop keeps its phase at 21 dB-Hz
        //where a 10 Hz one slips) but wider follows acceleration
        cs.pll_bandwidth_hz=(cfg.dynamics=="static")?7:((cfg.dynamics=="car")?15:10);
        //following the receiver's Doppler, a static antenna's loops only have
        //the oscillator and what's left of the prediction to follow. A moving
        //one's still have the motion the filter hasn't caught up with
        cs.aided_bandwidth_hz=(cfg.dynamics=="static")?3:cs.pll_bandwidth_hz;
        cs.aided_window_hz=cfg.aided_window_hz;
        //the Kalman filter loops' process noise: the oscillator and the
        //motion. Their bandwidth then follows the C/N0 (static: about 3 Hz at
        //20 dB-Hz to 40 at 45, car: 11 to 70)
        cs.carrier_kf=cfg.carrier_kf;
        cs.predict_bits=cfg.predict_bits;
        cs.ca_half_reset=cfg.ca_half_reset;
        cs.ca_half_bits=cfg.ca_half_bits;
        cs.ca_vote_after_wait=cfg.ca_vote_after_wait;
        cs.ca_half_tlm=cfg.ca_half_tlm;
        cs.pll_fade_freeze=cfg.pll_fade_freeze;
        cs.restart_predicted=cfg.restart_predicted;
        cs.restart_wait_s=0.3+std::max(0.0,cfg.epoch_interval-0.1);
        cs.gal_data_pll=cfg.gal_data_pll;
        cs.joint_l1c_pll=cfg.joint_l1c_pll;
        cs.joint_bds_pll=cfg.joint_bds_pll;
        //(with the GPS bits predicted the sums can be longer: by how the
        //antenna moves unless it's given)
        cs.gps_known_coherent_ms=(cfg.gps_known_coherent_ms>0)?cfg.gps_known_coherent_ms:
                                 ((cfg.dynamics=="static")?100:((cfg.dynamics=="car")?20:40));
        if(cfg.dynamics=="static")
        {
            cs.kf_q_phase=0.01;
            cs.kf_q_freq=0.03;
            cs.kf_q_jerk=0;
        }
        else if(cfg.dynamics=="car")
        {
            cs.kf_q_phase=0.1;
            cs.kf_q_freq=1;
            cs.kf_q_jerk=1000;
        }
        else
        {
            cs.kf_q_phase=0.05;
            cs.kf_q_freq=0.3;
            cs.kf_q_jerk=20;
        }
        return cs;
    };
    //the largest Doppler of a satellite seen from the ground (4.3 kHz GPS,
    //3.4 kHz Galileo) and a car's speed
    const double moving_hz=(cfg.dynamics=="car")?300:((cfg.dynamics=="walk")?30:0);
    //(and BeiDou's MEOs about 3.6 kHz)
    const double max_doppler[3]={4500+moving_hz,3700+moving_hz,3800+moving_hz};
    //(a search's measured oscillator offset is good to this: the satellites
    //it found agree within it)
    const double osc_tol=150+moving_hz;
    //(StreamConfig::narrow_channel_search: a channel's own searches' half
    //width, Hz, as the satellite search's window for its system: about the
    //offset its uncertainty (measured, the state's or the first search's
    //bound) + the largest Doppler + the motion. NAN: +-20 kHz as before)
    auto chan_search_half=[&](System sys)->double
    {
        if(!cfg.narrow_channel_search)return NAN;
        double u=NAN;
        if(osc_measured)u=osc_tol;
        else if(osc_known)u=1000;
        else u=osc_bound_half.load();
        if(!std::isfinite(u))return NAN;
        return u+max_doppler[(sys==System::Galileo)?1:((sys==System::BeiDou)?2:0)]+chan_motion_hz.load();
    };
    auto add_channel=[&](const SatId &id,bool fixed,bool at_start)->bool
    {
        for(const Chan &k:chans)if(!k.removed&&(k.ch->sat()==id))return false;
        if(((id.system==System::GPS)&&((id.prn<1)||(id.prn>32))&&!id.qzss())||((id.system==System::Galileo)&&((id.prn<1)||(id.prn>50)))||
           ((id.system==System::BeiDou)&&((id.prn<1)||(id.prn>63))))
        {
            say("no code for "+id.str());
            return false;
        }
        ChannelSettings cs=channel_settings(default_signal(id.system));
        const SignalDef &sig=signal_for(id.system);
        const long long spc=(long long)(Fs/sig.prns_per_second)*cs.prns_per_correlation;
        Chan k;
        k.serial=++chan_serial;
        if(at_start)
        {
            //like the Octave, skip the first block
            k.ch=std::make_shared<FastChannel>(id,cs,start_sample,true);
            k.start=start_sample;
        }
        else
        {
            //start on the same grid of blocks as the first channels so epochs line up
            long long blocks=(processed+1-start_sample+spc-1)/spc;
            k.start=start_sample+spc*std::max(blocks,1LL);
            k.ch=std::make_shared<FastChannel>(id,cs,k.start,false);
        }
        k.fixed=fixed;
        k.result.sat=id;
        k.ch->keep_history=!live;
        k.ch->set_signal_start(start_sample);
        if(code_lo_hz!=0)k.ch->set_code_lo_hz(code_lo_hz);
        //(its lock's limit about where the oscillator puts L1)
        {
            const double oc=osc_known?osc_offset.load():osc_bound_mid.load();
            if(std::isfinite(oc))k.ch->set_limit_center(cfg.tuner_frequency_offset_for_carrier_aiding-oc,chan_search_half(id.system));
        }
        //(BeiDou's pilot: longer sums, as GPS with its bits known. On a
        //synthetic B1C signal with an RSP-like wandering oscillator and the
        //receiver's aiding, static, 20 ms sums held to 20 dB-Hz, 40 ms to 18
        //and 100 ms to 16-18)
        if(id.system==System::BeiDou)k.ch->set_galileo_coherent_ms((cfg.beidou_coherent_ms>0)?cfg.beidou_coherent_ms:
                                                                ((cfg.dynamics=="static")?100:((cfg.dynamics=="car")?20:40)));
        else k.ch->set_galileo_coherent_ms(cfg.galileo_coherent_ms);
        if(id.system==System::GPS)
        {
            //(the TLM word and HOW flags for the other satellites' bit
            //prediction, and the nav data)
            const int prn=id.prn;
            const bool decode=cfg.decode_nav;
            k.ch->on_gps_subframe=[&,prn,decode](const uint32_t w[10],const bool ok[10])
            {
                std::lock_guard<std::mutex> lock(nav_mutex);
                //(QZSS's TLM word isn't GPS's)
                if((prn<=32)&&((shared_tlm!=w[0])||(shared_flags!=((w[1]>>5)&3))))
                {
                    shared_tlm=w[0];
                    shared_flags=(w[1]>>5)&3;
                    shared_tlm_rev++;
                }
                if(decode)gps_parser(prn).add_subframe(w,ok);
            };
        }
        else if(cfg.decode_nav&&(id.system==System::BeiDou))
        {
            //B-CNAV1 subframe 2: the ephemeris, clock and B1C's group delay
            const int prn=id.prn;
            k.ch->on_beidou_frame=[&,prn](const std::vector<uint8_t> &sf2,bool ok2,const std::vector<uint8_t> &sf3,bool ok3,int soh)
            {
                std::lock_guard<std::mutex> lock(nav_mutex);
                SatId sid;
                sid.system=System::BeiDou;
                sid.prn=prn;
                //(subframe 2 first: its week and hour of the week, with
                //subframe 1's seconds of the hour, are when the frame was sent)
                Ephemeris e;
                int wn=-1,how=-1;
                const bool have2=ok2&&bcnav1_parse_sf2(sf2,prn,e,wn,how);
                SentTime sent;
                if(have2&&(soh>=0))
                {
                    sent.week=wn+1356;
                    sent.tow=how*3600.0+soh*18.0;
                }
                //subframe 3: the satellite's health, and a page of the BDGIM
                //ionosphere and BDT-UTC, almanacs, or BDT against GPS or
                //Galileo time
                BcnavSf3 p;
                if(ok3&&bcnav1_parse_sf3(sf3,p))
                {
                    //(the accuracy indices, t_op and AIF, for its next ephemeris)
                    BdsSf3Status &st=bds_sf3[prn];
                    st.sismai=p.sismai;
                    st.aif=p.aif?1:0;
                    if(p.have_sisai_oe)st.sisai_oe=p.sisai_oe;
                    if(p.have_sisai_oc)
                    {
                        st.sisai_ocb=p.sisai_ocb;
                        st.sisai_oc1=p.sisai_oc1;
                        st.sisai_oc2=p.sisai_oc2;
                        st.t_op=p.t_op;
                    }
                    //(how many of each page type, and of BGTO's systems: 0 none, 1 GPS, 2 Galileo)
                    bds_pages[p.page]++;
                    if(p.page==3)bds_bgto_ids[p.gnss_id]++;
                    if(p.hs>=0)
                    {
                        //(its health: HS, and B1C's integrity flags. SIF: the
                        //signal is abnormal; DIF: the broadcast orbit and
                        //clock are worse than their accuracy index says.
                        //Either leaves it out, as an unhealthy HS does)
                        const int h=p.hs|(p.sif?4:0)|(p.dif?8:0);
                        auto it=bds_hs.find(prn);
                        if((it==bds_hs.end())||(it->second!=h))
                        {
                            if(h!=0)say(fmt("C%02d says it's unhealthy (B-CNAV1 HS %d",prn,p.hs)+(p.sif?", B1C abnormal (SIF)":"")+(p.dif?", its nav data worse than its accuracy (DIF)":"")+"): left out");
                            else if(it!=bds_hs.end())say(fmt("C%02d is healthy again",prn));
                        }
                        bds_hs[prn]=h;
                        store.set_health(sid,h);
                    }
                    if(p.have_iono)
                    {
                        const bool first=!store.bds_iono.valid;
                        store.bds_iono=p.iono;
                        store.bds_iono.sent=sent;
                        if(first)say(fmt("BeiDou ionosphere (BDGIM) alpha1 %.3f",p.iono.alpha[0])+fmt(" alpha2 %.3f",p.iono.alpha[1])+fmt(" alpha3 %.3f TECu",p.iono.alpha[2]));
                    }
                    if(p.have_utc)
                    {
                        if(!store.bds_utc.valid)say(fmt("BeiDou BDT-UTC (%d s)",p.utc.dt_ls));
                        store.bds_utc=p.utc;
                        store.bds_utc.sent=sent;
                    }
                    if(p.have_bgto)
                    {
                        BgtoParams &g=(p.gnss_id==1)?store.bgto_gps:store.bgto_gal;
                        const bool first=!g.valid;
                        g=p.bgto;
                        g.sent=sent;
                        if(first)say(fmt((p.gnss_id==1)?"BeiDou BDT-GPS %.1f ns (BGTO)":"BeiDou BDT-GST %.1f ns (BGTO)",p.bgto.A0*1e9));
                    }
                    for(const Almanac &a:p.almanacs)add_almanac(a);
                    bds_reduced_at_limit+=p.reduced_at_limit;
                }
                if(!have2)return;
                //(its health, and the rest, as subframe 3 last said)
                auto it=bds_hs.find(prn);
                if(it!=bds_hs.end())e.health=it->second;
                auto st=bds_sf3.find(prn);
                if(st!=bds_sf3.end())
                {
                    e.sismai=st->second.sismai;
                    e.sisai_oe=st->second.sisai_oe;
                    e.sisai_ocb=st->second.sisai_ocb;
                    e.sisai_oc1=st->second.sisai_oc1;
                    e.sisai_oc2=st->second.sisai_oc2;
                    e.t_op=st->second.t_op;
                    e.aif=st->second.aif;
                }
                e.sent=sent;
                //(the week: BeiDou's alone gives it too. The frame ends 18 s
                //after it starts, which is 14 s behind GPS time: the last
                //frame of a BDT week ends in the next GPS week)
                new_week(wn+1356,(soh>=0)?how*3600.0+soh*18.0+18+system_time_offset(System::BeiDou):-1,"from the BeiDou nav data");
                add_ephemeris(e);
            };
        }
        else if(cfg.decode_nav)
        {
            const int prn=id.prn;
            k.ch->on_galileo_page=[&,prn](const GalileoWord &w,double gst)
            {
                std::lock_guard<std::mutex> lock(nav_mutex);
                GalileoNavParser &p=gal_parser(prn);
                p.add_word(w,gst);
                //(from the pages with the week, word types 0 and 5: a page
                //is 2 s from gst, and GST is GPS time's week numbering)
                if(((w.type==0)||(w.type==5))&&(p.gst_week>=0))new_week(p.gst_week+1024,(gst>=0)?gst+2:-1,"from the Galileo nav data");
            };
        }
        std::string prefix="["+id.str()+"] ";
        k.ch->log=[&say,prefix](const std::string &s){say(prefix+s);};
        if(live)
        {
            std::weak_ptr<FastChannel> weak=k.ch;
            k.ch->request_search=[&searches,weak](FastChannel*)
            {
                if(auto sp=weak.lock())searches.post([sp]{sp->run_pending_search();});
            };
        }
        chans.push_back(std::move(k));
        return true;
    };

    //---- L1C (GPS III's and QZSS's): channels on satellites' L1C, a list of
    //their own, each started from the fix's prediction as the top-up's are
    //(no search), its CNAV-2 into the store. A satellite's range in the
    //fixes is its L1C's once that can be matched to its C/A's (do_epoch)
    const bool l1c_on=(cfg.l1c=="auto")&&cfg.gps;
    std::vector<Chan> l1c_chans;
    std::map<SatId,double> l1c_absent_until;//(s of signal: not found, not tried again till then)
    std::set<SatId> l1c_said;               //(tracking its L1C: said)
    //(a satellite's C/A carrier going on its L1C pilot's (kind 0) or off it
    //(1): each said at most once a minute a satellite, but with --verbose)
    std::map<std::pair<SatId,int>,double> l1c_aid_said;
    auto say_aid=[&](const SatId &id,int kind,double t,const std::string &s)
    {
        auto it=l1c_aid_said.find({id,kind});
        if(!cfg.verbose&&(it!=l1c_aid_said.end())&&(t-it->second<60))return;
        l1c_aid_said[{id,kind}]=t;
        say(s);
    };
    std::map<SatId,std::string> l1c_text;   //(each satellite's last CNAV-2 text, said once)
    //(QZSS's SV configuration from its CNAV-2 text pages, Cnav2Sf3::qzss_config,
    //for PRNs 193..202: the L1C search leaves out those not in PNT service; nav_mutex)
    std::vector<int> qzss_config;
    //(each satellite's ISC_L1CA, L2C, L5I5 and L5Q5 from its last CNAV-2
    //subframe 3 page 1, for its later subframe 2 ephemerides)
    std::map<SatId,std::array<double,4>> l1c_iscs;
    //(L1C's ranges matched to C/A's: l1c_match, above, and what's been said)
    double l1c_b_said=NAN;
    std::set<SatId> l1c_far_said; //(its L1C code far from its C/A's: said)
    std::set<SatId> l1c_in_said; //(in the fixes on L1C: said)
    std::set<SatId> l1c_sick_said;//(its L1C unhealthy: said)
    std::set<SatId> l1c_isc_bad_said;//(its ISCs out: said)
    std::set<SatId> l1c_eph_bad_said;//(its CNAV-2 subframe 2 not an ephemeris for now: said)
    std::map<SatId,std::complex<double>> l1c_phase_sum;//(its aligned L1C carrier phase less C/A's, as e^(2 pi i f), summed)
    std::map<SatId,long long> l1c_phase_n;
    std::map<SatId,int> l1c_both_n,l1c_aided_n;//(epochs with both, and of those C/A's carrier on its pilot's)
    std::map<SatId,int> l1c_fixes;//(fixes each satellite was in on L1C)
    auto add_l1c_channel=[&](const SatId &id)->Chan*
    {
        for(const Chan &k:l1c_chans)if(!k.removed&&(k.ch->sat()==id))return nullptr;
        if((id.system!=System::GPS)||!l1c_prn_ok(id.prn))return nullptr;
        ChannelSettings cs=channel_settings(Signal::L1C);
        const long long spc=(long long)(Fs/gps_l1c().prns_per_second)*cs.prns_per_correlation;
        Chan k;
        k.serial=++chan_serial;
        k.l1c=true;
        //(on the same grid of blocks as the others, so epochs line up)
        const long long blocks=(processed+1-start_sample+spc-1)/spc;
        k.start=start_sample+spc*std::max(blocks,1LL);
        k.ch=std::make_shared<FastChannel>(id,Signal::L1C,cs,k.start,false);
        k.result.sat=id;
        k.ch->keep_history=false;
        k.ch->set_signal_start(start_sample);
        if(code_lo_hz!=0)k.ch->set_code_lo_hz(code_lo_hz);
        //(its lock's limit about where the oscillator puts L1)
        {
            const double oc=osc_known?osc_offset.load():osc_bound_mid.load();
            if(std::isfinite(oc))k.ch->set_limit_center(cfg.tuner_frequency_offset_for_carrier_aiding-oc,chan_search_half(System::GPS));
        }
        //(the pilot's sums as B1C's)
        k.ch->set_galileo_coherent_ms((cfg.beidou_coherent_ms>0)?cfg.beidou_coherent_ms:((cfg.dynamics=="static")?100:((cfg.dynamics=="car")?20:40)));
        if(cfg.decode_nav)
        {
            k.ch->on_cnav2_frame=[&,id](const std::vector<uint8_t> &sf2,bool ok2,const std::vector<uint8_t> &sf3,bool ok3,int toi)
            {
                std::lock_guard<std::mutex> lock(nav_mutex);
                Cnav2Sf3 p3;
                if(ok3)cnav2_parse_sf3(sf3,p3);
                //(--verbose: what each frame has)
                if(cfg.verbose)
                {
                    std::string t=fmt("[%s L1C] CNAV-2 frame: TOI %d, subframe 2 %s, subframe 3 %s",id.str().c_str(),toi,ok2?"good":"bad",ok3?fmt("page %d",p3.page).c_str():"bad");
                    if(ok2)
                    {
                        Ephemeris x;
                        int it=0;
                        cnav2_parse_sf2(sf2,id,x,it);
                        t+=fmt(" (WN %d ITOW %d toe %.0f, health %d, URA_ED %d, ISC_L1CP %.2f ns, sqrt(A) %.3f, e %.6f)",x.week,it,x.toe,x.health,x.ura,
                               std::isfinite(x.isc_l1cp)?x.isc_l1cp*1e9:0.0,x.sqrtA,x.e);
                    }
                    say(t);
                }
                //(QZSS's page 0: its L1C is being tested, the frame's data
                //not to be used, IS-QZSS-PNT-006 Table 4.2.2-2)
                if(ok3&&id.qzss()&&(p3.page==0))return;
                if(ok2)
                {
                    Ephemeris e;
                    int itow=0;
                    cnav2_parse_sf2(sf2,id,e,itow);
                    if(toi>=0)
                    {
                        //(WN is the week the data's sent in: toe can be in the next)
                        const double sent=itow*7200.0+((toi>0)?toi-1:399)*18.0;
                        e.sent.week=e.week;
                        e.sent.tow=sent;
                        if(e.toe-sent<-302400)e.week++;
                        else if(e.toe-sent>302400)e.week--;
                    }
                    auto is=l1c_iscs.find(id);
                    if(is!=l1c_iscs.end())
                    {
                        e.isc_l1ca=is->second[0];
                        e.isc_l2c=is->second[1];
                        e.isc_l5i5=is->second[2];
                        e.isc_l5q5=is->second[3];
                    }
                    //(GPS III's CNAV-2 is a stand-in while its L1C isn't in
                    //service: on 29 November G04's and G28's subframe 2 had the
                    //same orbit, its toe the start of a week that wasn't that
                    //one, its ISCs 0. Only an ephemeris for now whose orbit is
                    //the satellite's goes in: its toe within a day of the
                    //receiver's time, and at its toe within 10 km of its LNAV
                    //ephemeris if it has one for then)
                    std::string why;
                    if((ss.gps_week>0)&&(week_ref_tow>=0))
                    {
                        const double from_now=(e.week-ss.gps_week)*604800.0+(e.toe-week_ref_tow);
                        if(!(std::abs(from_now)<=86400))why=fmt("its toe %s of week %d, %.0f hours from now",gps_tow_to_str(e.toe).c_str(),e.week,from_now/3600);
                        else
                        {
                            const Ephemeris *l=store.closest_of(id,false,e.week,e.toe);
                            if(l&&(std::abs((l->week-e.week)*604800.0+l->toe-e.toe)<=4*3600))
                            {
                                double p[3],q[3],c1,c2;
                                SatPosOptions opt;
                                satellite_position(*l,e.week,e.toe,false,opt,p,c1);
                                satellite_position(e,e.week,e.toe,false,opt,q,c2);
                                const double dist=std::sqrt((p[0]-q[0])*(p[0]-q[0])+(p[1]-q[1])*(p[1]-q[1])+(p[2]-q[2])*(p[2]-q[2]));
                                if(!(dist<=10000))why=fmt("its orbit %.0f km from its LNAV ephemeris's",dist/1000);
                            }
                        }
                    }
                    if(why.empty())add_ephemeris(e);
                    else if(l1c_eph_bad_said.insert(id).second)
                        say(id.str()+"'s CNAV-2 subframe 2 isn't an ephemeris of it for now ("+why+"; a stand-in while its L1C isn't in service?): left out");
                }
                if(ok3&&(p3.page==1))
                {
                    l1c_iscs[id]={p3.isc_l1ca,p3.isc_l2c,p3.isc_l5i5,p3.isc_l5q5};
                    store.set_cnav2_iscs(id,p3.isc_l1ca,p3.isc_l2c,p3.isc_l5i5,p3.isc_l5q5);
                }
                if(ok3&&(p3.page==6)&&!p3.qzss_config.empty())
                {
                    //(QZSS's SV configuration rather than a text: said when it changes)
                    if(p3.qzss_config!=qzss_config)
                    {
                        qzss_config=p3.qzss_config;
                        std::vector<std::pair<int,std::string>> kinds;//(each value, in order first seen, and its PRNs)
                        for(size_t i=0;i<qzss_config.size();i++)
                        {
                            SatId q;
                            q.prn=193+(int)i;
                            size_t j=0;
                            while((j<kinds.size())&&(kinds[j].first!=qzss_config[i]))j++;
                            if(j==kinds.size())kinds.push_back({qzss_config[i],""});
                            kinds[j].second+=" "+q.str();
                        }
                        std::string l;
                        for(const auto &kv:kinds)l+=(l.empty()?"":";")+kv.second+" "+qzss_config_name(kv.first);
                        say("QZSS's satellites, as "+id.str()+"'s CNAV-2 has them (its SV configuration):"+l);
                    }
                }
                else if(ok3&&(p3.page==6))
                {
                    std::string t=p3.text;
                    while(!t.empty()&&(t.back()==' '))t.pop_back();
                    if(!t.empty()&&(l1c_text[id]!=t))
                    {
                        l1c_text[id]=t;
                        say("["+id.str()+" L1C] CNAV-2 text: "+t);
                    }
                }
            };
        }
        std::string prefix="["+id.str()+" L1C] ";
        //(what an L1C channel says once it's found the pilot, or with
        //--verbose: most GPS satellites have no L1C, and each try's search
        //said so every 10 minutes)
        k.l1c_found=std::make_shared<std::atomic<bool>>(false);
        std::shared_ptr<std::atomic<bool>> found=k.l1c_found;
        const bool verbose=cfg.verbose;
        k.ch->log=[&say,prefix,found,verbose](const std::string &s){if(verbose||*found)say(prefix+s);};
        if(live)
        {
            std::weak_ptr<FastChannel> weak=k.ch;
            k.ch->request_search=[&searches,weak](FastChannel*)
            {
                if(auto sp=weak.lock())searches.post([sp]{sp->run_pending_search();});
            };
        }
        l1c_chans.push_back(std::move(k));
        return &l1c_chans.back();
    };

    //---- reader thread
    //120 ms: a whole number of GPS (15 ms) and Galileo (8 ms) blocks so the
    //channels' blocks are never split between chunks (and needn't be copied)
    const size_t chunk_len=(size_t)std::llround(Fs*0.12);
    //(live, up to 4 s waits: at the start the searches (GPS's 3 s, BeiDou's up
    //to 14 on the mini PC) share the CPU with the channels just added, and with 2
    //s a run on the mini PC dropped 240 ms 3 s in, and every lock with it. The
    //queue only takes memory (64 MB a second at 8 MS/s) while it's behind)
    ChunkQueue queue(live?(size_t)std::ceil(std::max(cfg.live_queue_s,0.1)*Fs/chunk_len):3);
    std::atomic<long long> dropped{0};
    std::atomic<bool> reader_quit{false};
    std::string reader_error;
    std::thread reader([&]
    {
        long long next=start_sample;
        long long total=0;
        while(!reader_quit&&!stopping())
        {
            size_t want=chunk_len;
            if(live_max_samples>=0)want=(size_t)std::min<long long>((long long)want,live_max_samples-total);
            if(want==0)break;
            Chunk c;
            c.first=next;
            c.s.resize(want);
            size_t got=src->read(c.s.data(),want);
            //(what the input has to say as it goes: an SDR's sample numbering)
            for(const std::string &l:src->take_notes())say(l);
            if(got==0)
            {
                reader_error=src->error();
                break;
            }
            c.s.resize(got);
            next+=got;
            total+=got;
            queue.push(std::move(c),live,dropped);
        }
        queue.finish();
    });

    //---- copies in the input: an SDR program that loses a USB buffer can
    //put another buffer in its place so the sample count stays right (on the
    //RSP1A recordings a lost 50 ms buffer's place had a copy of the next one:
    //every satellite's signal 50 ms early, its code a chip out and its carrier
    //phase anywhere). Both copies are blanked, and the channels coast over
    //blank samples. The chunks are held back long enough (max_lag) for the
    //first copy to be blanked once the second comes
    RepeatFinder repeats(Fs,0.25);
    std::deque<Chunk> pending;
    size_t pending_final=0;//chunks at the front of pending that are final whatever
    bool input_done=false;
    auto pending_samples=[&](long long a,long long b,std::vector<cf> &out)
    {
        out.assign((size_t)std::max(0LL,b-a),cf(0,0));
        for(const Chunk &k:pending)
        {
            if(k.gap)continue;
            const long long c0=k.first,c1=k.first+(long long)k.s.size();
            const long long x0=std::max(a,c0),x1=std::min(b,c1);
            for(long long i=x0;i<x1;i++)out[(size_t)(i-a)]=k.s[(size_t)(i-c0)];
        }
    };
    auto blank_found=[&]()
    {
        for(const RepeatFinder::Repeat &r:repeats.found)
        {
            //the stretch from r.first-r.lag to r.first+r.len is copies of
            //the same lag samples (two, or more if it's longer than the lag)
            const long long a=r.first-r.lag,b=r.first+r.len;
            const int copies=(int)std::max(2LL,(b-a+r.lag/2)/r.lag);
            //which one has the signal where the strong channels expect it
            //(a copy in the wrong place has each code out by the lag, mod
            //the code period: a satellite whose code is in the same place in
            //two copies can't tell them apart). A satellite says which if one
            //copy's prompt power is at least 3 times any other's (the middle
            //30 ms of each), and only that copy is kept if at least 2 say it
            //and none says another
            std::vector<int> best_of;
            std::vector<double> ratio_of;
            const long long wlen=std::min((long long)(0.03*Fs),(long long)(0.6*r.lag));
            std::vector<std::vector<cf>> win(copies);
            for(int i=0;i<copies;i++)
            {
                const long long mid=a+i*r.lag+r.lag/2;
                pending_samples(mid-wlen/2,mid-wlen/2+wlen,win[i]);
            }
            for(Chan &k:chans)
            {
                if(k.removed||!k.ch->strong_lock())continue;
                std::vector<double> pw(copies);
                bool ok=true;
                for(int i=0;i<copies;i++)
                {
                    const long long mid=a+i*r.lag+r.lag/2;
                    if(mid-wlen/2<k.ch->next_block_start())ok=false;
                    else pw[i]=k.ch->prompt_power(win[i].data(),(int)wlen,mid-wlen/2);
                    if(!std::isfinite(pw[i]))ok=false;
                }
                if(!ok)continue;
                int best=0;
                for(int i=1;i<copies;i++)if(pw[i]>pw[best])best=i;
                double second=0;
                for(int i=0;i<copies;i++)if(i!=best)second=std::max(second,pw[i]);
                best_of.push_back(best);
                ratio_of.push_back(pw[best]/std::max(second,1e-300));
            }
            const int voters=(int)best_of.size();
            std::vector<int> votes(copies,0);
            for(int v=0;v<voters;v++)if(ratio_of[v]>=3)votes[best_of[v]]++;
            int keep=-1,agree=0,said=0;
            for(int i=0;i<copies;i++)said+=votes[i];
            for(int i=0;i<copies;i++)if((votes[i]>=2)&&(votes[i]==said))
            {
                keep=i;
                agree=votes[i];
            }
            long long blanked=0;
            for(int i=0;i<copies;i++)
            {
                if(i==keep)continue;
                const long long a0=a+i*r.lag,b0=std::min(a0+r.lag,b);
                blanked+=b0-a0;
                for(Chunk &k:pending)
                {
                    if(k.gap)continue;
                    const long long c0=k.first,c1=k.first+(long long)k.s.size();
                    const long long x0=std::max(a0,c0),x1=std::min(b0,c1);
                    for(long long j=x0;j<x1;j++)k.s[(size_t)(j-c0)]=cf(0,0);
                }
            }
            result.repeats_blanked++;
            result.blanked_seconds+=blanked/Fs;
            std::string what=(keep>=0)?fmt("the signal is in copy %d of ",keep+1)+fmt("%d",copies)+fmt(" (by %d satellites",agree)+fmt(" of %d): the others blanked",voters):
                                       fmt("%d copies, all blanked",copies)+((voters>0)?fmt(" (%d satellites couldn't tell which has the signal)",voters):std::string());
            say(fmt("the input at %.3f s repeats ",(r.first-start_sample)/Fs)+fmt("%.0f ms of samples from ",1000.0*r.len/Fs)+
                fmt("%.1f ms before it (an SDR program filling the place of a lost buffer?): ",1000.0*r.lag/Fs)+what);
        }
        repeats.found.clear();
    };
    //the queue's chunks with the copies blanked
    auto next_chunk=[&](Chunk &out)->bool
    {
        while(true)
        {
            if(!pending.empty())
            {
                const Chunk &f=pending.front();
                const long long last=f.first+(long long)(f.gap?f.gap:f.s.size())-1;
                if(!cfg.blank_repeats||input_done||(pending_final>0)||(last<repeats.final_before()))
                {
                    out=std::move(pending.front());
                    pending.pop_front();
                    if(pending_final>0)pending_final--;
                    return true;
                }
            }
            if(input_done)return false;
            Chunk c;
            if(!queue.pop_or_done(c,stopping))
            {
                input_done=true;
                repeats.finish();
                blank_found();
                continue;
            }
            if(!cfg.blank_repeats)
            {
                out=std::move(c);
                return true;
            }
            if(c.gap)
            {
                //(what's before a gap is final)
                repeats.finish();
                blank_found();
                repeats.reset();
                pending.push_back(std::move(c));
                pending_final=pending.size();
                continue;
            }
            repeats.add(c.s.data(),c.s.size(),c.first);
            pending.push_back(std::move(c));
            blank_found();
        }
    };

    //---- satellite searches
    const bool want_search=cfg.search_gps||cfg.search_galileo||(cfg.search_beidou&&cfg.beidou);
    std::mutex sky_mutex;
    struct Found
    {
        SatId id;
        double freq;
        int chip;
        double corr;
        long long block_start;//sample number
        bool sensitive=true;//from NoncoherentSearch (FastChannel::set_initial_search_result)
        double cn0=NAN;     //dB-Hz, the search's (SBAS's and L1C's, for sbas_plausible and the QZSS slots)
        bool predicted=false;//found where its orbit put it (search_predicted), not in the whole window's search
        bool from_alm=false; //that orbit its almanac's (else an ephemeris's)
        bool only_existing=false;//(the warm start's GPS search: for the predicted satellites' channels, no new ones)
    };
    std::vector<Found> sky_found;
    //(QZSS satellites with L1C alone the searches found on L1C, sky_mutex)
    std::vector<Found> l1c_found;
    //(QZSS's PRNs that send L1C and no C/A: QZS-1R, QZS-6 and QZS-7, as the
    //QZSS constellation page has them in November 2026. They're searched
    //for on L1C: there's no C/A to find them by, or start L1C from)
    const int l1c_only_prns[3]={196,200,201};
    //(QZSS's geostationary ones aren't searched for on L1C, nor taken from a
    //search, where they're below the horizon: live on the mini PC the periodic
    //search "found" QZS-6, at 90.5E, 4 degrees below New Zealand's horizon)
    auto l1c_geo_in_view=[&](int prn)
    {
        double lon;
        if(!have_approx||!qzss_geo_slot(prn,lon))return true;
        double lla[3];
        ecef_to_lla(approx_xyz[0],approx_xyz[1],approx_xyz[2],lla[0],lla[1],lla[2]);
        return geo_elevation(lla[0],lla[1],lla[2],lon,lon)>=-2;
    };
    std::vector<int> l1c_search_prns;//(the first searches': all of them that can be in view)
    if((cfg.l1c=="auto")&&cfg.gps)for(int prn:l1c_only_prns)
    {
        if(l1c_geo_in_view(prn))l1c_search_prns.push_back(prn);
        else if(cfg.verbose)
        {
            SatId id;
            id.prn=prn;
            say(id.str()+" (geostationary) is below the horizon from here: not searched for on L1C");
        }
    }
    //SBAS (sbas.h): the SBAS satellites the searches found (sky_mutex), their
    //channels, the messages they've decoded and not yet been taken (from the
    //channels' threads, sbas_mutex: PRN, bits, the sample it ended at), and
    //each one's corrections so far
    std::vector<Found> sbas_found;
    struct SbasChan
    {
        std::unique_ptr<SbasChannel> ch;
        long long start=0;
        bool removed=false;
    };
    std::vector<SbasChan> sbas_chans;
    std::mutex sbas_mutex;
    struct SbasMsg
    {
        int prn;
        std::vector<uint8_t> bits;
        long long end_sample;
    };
    std::vector<SbasMsg> sbas_msgs;
    std::map<int,SbasCorrections> sbas_corr;
    std::unique_ptr<FILE,int(*)(FILE*)> sbas_log(cfg.sbas_log_filename.empty()?nullptr:fopen(cfg.sbas_log_filename.c_str(),"a"),&fclose);
    if(!cfg.sbas_log_filename.empty()&&!sbas_log)say("can't write "+cfg.sbas_log_filename);
    std::map<int,int> sbas_holds;//(dips each SBAS satellite's channels held through)
    //(StreamConfig::sbas_service_area: the SBAS satellites dropped as their
    //own grid leaves this position out of their service area, and when (the
    //run's s): not tracked again for half an hour. And from when (GPS time)
    //one tracked again has to have sent its grid's mask again: NAN until its
    //first epoch, then that epoch's time)
    std::map<int,double> sbas_out_at,sbas_mask_since;
    const double sbas_look_again_s=1800;
    //(the SBAS satellites' positions from their MT9s into sbas_geo)
    auto update_sbas_geo=[&]
    {
        for(const auto &kv:sbas_corr)
        {
            const double *g=kv.second.geo_xyz;
            if(std::isfinite(g[0])&&((g[0]!=0)||(g[1]!=0)))sbas_geo[kv.first]={g[0],g[1],g[2]};
        }
    };
    std::map<int,int> sbas_fixes;//fixes that used each one's corrections
    int sbas_using=0;            //the one the last fix used
    bool sbas_said_sats=false;   //(said that its clock and orbit corrections are in)
    std::set<SatId> sbas_left_said;//(satellites said to be left out of SBAS fixes: pvt_sbas_rules)
    int sbas_implausible=0;      //the searches' SBAS detections that can't be satellites (sbas_plausible)
    std::set<int> sbas_implausible_said;
    int l1c_implausible=0;       //and L1C ones of QZSS's geostationary satellites from below the horizon
    //"auto": any SBAS satellite found (the one with corrections for the most
    //satellites in view is used), "off", or the SBASs and PRNs to use
    std::vector<int> sbas_allowed;
    bool sbas_on=true;
    {
        std::string why;
        if(!sbas_parse_setting(cfg.sbas,sbas_on,sbas_allowed,why))
        {
            say(why+", so no SBAS");
            sbas_on=false;
        }
    }
    auto sbas_wanted=[&](int prn){return sbas_on&&(sbas_allowed.empty()||(std::find(sbas_allowed.begin(),sbas_allowed.end(),prn)!=sbas_allowed.end()));};
    //the other L1 C/A signals the GPS searches look for: SBAS satellites
    //(their messages, and their cross-correlations) and QZSS (seen from
    //Asia and Oceania: its cross-correlations)
    std::vector<int> other_prns;
    for(int prn=120;prn<=158;prn++)other_prns.push_back(prn);
    for(int prn=193;prn<=202;prn++)other_prns.push_back(prn);
    //the latest result of the searches for each satellite they found
    std::map<SatId,Found> origin;
    bool sky_running=false;
    double last_sky_time=0;
    //(the run is ending: a live search still going stops at its next
    //system or window, so waiting for it stays short)
    std::atomic<bool> search_quit{false};
    //the sensitive search (NoncoherentSearch): GPS on 10 ms blocks, Galileo
    //on its 4 ms codes, E1-B and E1-C both, BeiDou on its 10 ms B1C codes,
    //data and pilot both
    auto sys_of=[](int s){return (s==0)?System::GPS:((s==1)?System::Galileo:System::BeiDou);};
    auto sky_wanted=[&](int s){return (s==0)?cfg.search_gps:((s==1)?cfg.search_galileo:(cfg.beidou&&cfg.search_beidou));};
    auto sky_settings=[&](int s)
    {
        const SignalDef &sig=signal_for(sys_of(s));
        NoncoherentSearch::Settings ns;
        ns.coherent_prns=(s==0)?10:1;
        const double block_ms=1000.0*ns.coherent_prns/sig.prns_per_second;
        ns.blocks=std::max(1,(int)std::lround(((s==0)?cfg.search_gps_ms:((s==1)?cfg.search_gal_ms:cfg.search_bds_ms))/block_ms));
        ns.fft_len=NoncoherentSearch::fft_len_for(sig,Fs);
        ns.tuner_hz=cfg.tuner_frequency_offset_for_carrier_aiding;
        ns.center_hz=ns.tuner_hz;
        ns.half_width_hz=cfg.search_max_hz;
        ns.data_too=true;
        return ns;
    };
    size_t search_need=0;
    for(int s=0;s<3;s++)
    {
        if(!sky_wanted(s))continue;
        const SignalDef &sig=signal_for(sys_of(s));
        search_need=std::max(search_need,NoncoherentSearch::samples_needed(sig,Fs,sky_settings(s)));
    }
    //the oscillator's offset for the searches' windows: known (from the
    //state, or learnt from the satellites' predicted Dopplers), or bounded by
    //the satellites an earlier search found (lo..hi)
    struct OscHint
    {
        bool have=false;
        double lo=0,hi=0;
    };
    OscHint osc_bound;//(what the searches found, under sky_mutex)
    //the oscillator's offset a search measured: the satellites it found whose
    //measured less predicted Dopplers agree (consensus), for the main loop
    //(sky_mutex). A satellite's prediction is a few Hz out (its almanac, the
    //rough time and place), a search's frequency tens, and the receiver's
    //own movement is in it too: they agree within osc_tol
    struct OscMeas
    {
        bool have=false;
        double value=NAN,spread=0;
        int n=0,of=0;
        System sys=System::GPS;
        bool moving=false;//(from osc_velocity_fit: the receiver's velocity too)
        double v[2]={0,0};//(east, north m/s)
    };
    OscMeas osc_meas_new;
    //(and a channel not yet on its satellite's bits further than this from
    //where it puts it isn't on its satellite)
    const double osc_recheck_hz=500+moving_hz;
    //(the satellites found: still, when 4 in 5 of those with a prediction
    //agree on one offset (consensus). Else, with 5 or more, the offset and
    //the receiver's velocity they agree on (osc_velocity_fit): a receiver
    //moving when it starts, as in a plane at 1000 km/h, adds up to 1.5 kHz
    //to a satellite ahead and takes it from one behind, so they don't agree
    //on an offset alone, and a few side on that did would be the offset
    //with the rest of them taken for something else)
    auto measure_found=[&](const std::vector<NoncoherentSearch::Result> &det,System sys,double tuner,const std::map<SatId,PredictedSat> &pred)
    {
        OscMeas m;
        m.sys=sys;
        m.of=(int)det.size();
        if(pred.empty())return m;
        std::vector<double> d;
        std::vector<std::array<double,3>> rows;
        for(const NoncoherentSearch::Result &r:det)
        {
            SatId id;
            id.system=sys;
            id.prn=r.prn;
            auto it=pred.find(id);
            if(it==pred.end())continue;
            const double x=tuner-r.freq-it->second.doppler,az=it->second.azimuth*M_PI/180,el=it->second.elevation*M_PI/180;
            d.push_back(x);
            rows.push_back({std::cos(el)*std::sin(az),std::cos(el)*std::cos(az),x});
        }
        const int matched=(int)d.size();
        const Consensus c=consensus(d,osc_tol,3);
        if(c.ok&&(5*c.n>=4*matched))
        {
            m.have=true;
            m.value=c.value;
            m.n=c.n;
            m.spread=c.spread;
        }
        else if(matched>=5)
        {
            const OscVelocity f=osc_velocity_fit(rows,100,5,cfg.max_speed);
            if(f.ok)
            {
                m.have=true;
                m.moving=true;
                m.value=f.osc;
                m.v[0]=f.v[0];
                m.v[1]=f.v[1];
                m.n=f.n;
                m.spread=f.rms;
            }
        }
        return m;
    };
    //(the receiver's own Doppler on a satellite at az, el (degrees), moving
    //at v (east, north, up m/s))
    auto own_hz=[](const double v[3],double az_deg,double el_deg)
    {
        const double az=az_deg*M_PI/180,el=el_deg*M_PI/180;
        return (v[0]*std::cos(el)*std::sin(az)+v[1]*std::cos(el)*std::cos(az)+v[2]*std::sin(el))/(SPEED_OF_LIGHT/1575.42e6);
    };
    //(and the speed the searches allow for, Hz, once it's measured)
    std::atomic<double> motion_hz{0};
    //(satellites in view as the ephemerides (BeiDou's up to 2 days old,
    //others' 4 hours) or the almanac put them: a PRN and its search window's
    //centre and half width, Hz in the channels' convention. BeiDou's, for
    //every search, the warm start's Galileo ones, and the live searches' GPS
    //and Galileo ones too)
    struct WindowPred
    {
        int prn;
        double center,half;
        System sys=System::BeiDou;
        bool from_eph=false;//(else from the almanac)
        double mid=0;//(the oscillator offset its centre is for)
        double az=0,el=0;//(degrees: for the receiver's own Doppler)
    };
    //pred: the satellites' predicted Dopplers at the snapshot (none: the
    //oscillator's offset isn't measured). rings: if nothing found agrees on
    //it, look further out (StreamConfig::osc_ppm)
    auto run_sky_search=[&](std::vector<cf> snap,long long snap_first,bool initial,OscHint osc_in,std::vector<SatId> tracked,bool sbas_only=false,
                            std::vector<WindowPred> win_pred={},std::vector<int> l1c_prns={},std::map<SatId,PredictedSat> pred={},bool rings=false)
    {
        //(measured or bounded this search: the oscillator's offset)
        bool meas_done=false,bound_done=false;
        //each system's satellites are handed over as soon as its search is
        //done. GPS first: what it finds measures the oscillator's offset
        //(or bounds it), so Galileo's (8 times the work a Hz) can be over a
        //narrower window
        auto pass=[&](OscHint osc)
        {
        for(int s=0;s<3;s++)
        {
            if(search_quit)break;
            std::vector<Found> found;
            //(the warm start's search: the SBAS satellites, and Galileo's and
            //BeiDou's where they're predicted)
            auto preds_of=[&](System x){int n=0;for(const WindowPred &p:win_pred)n+=(p.sys==x);return n;};
            if(sbas_only&&(s==1)&&(!preds_of(System::Galileo)||!sky_wanted(1)))continue;
            if(sbas_only&&(s==0)&&!cfg.search_gps)continue;
            if(sbas_only&&(s==2)&&(!preds_of(System::BeiDou)||!sky_wanted(2)))continue;
            if(!sbas_only&&!sky_wanted(s))continue;
            System sys=sys_of(s);
            const SignalDef &sig=signal_for(sys);
            NoncoherentSearch::Settings set=sky_settings(s);
            const double tuner=set.tuner_hz;
            //(the satellites' frequencies are tuner-(Doppler+offset))
            if(osc.have)
            {
                set.center_hz=tuner-0.5*(osc.lo+osc.hi);
                set.half_width_hz=std::min(cfg.search_max_hz,0.5*(osc.hi-osc.lo)+max_doppler[s]+motion_hz);
            }
            if(snap.size()<NoncoherentSearch::samples_needed(sig,Fs,set))continue;
            //(the satellites tracked aren't searched for again, but for GPS
            //they are: a strong one's cross-correlations are only told from
            //satellites when it's found too)
            std::vector<bool> skip(sig.max_search_prn,false);
            if(sys!=System::GPS)for(const SatId &id:tracked)if((id.system==sys)&&(id.prn>=1)&&(id.prn<=sig.max_search_prn))skip[id.prn-1]=true;
            //(only BDS-3's MEOs and IGSOs have B1C)
            if(sys==System::BeiDou)for(int prn=1;prn<=sig.max_search_prn;prn++)if(!beidou_has_b1c(prn))skip[prn-1]=true;
            auto t0=std::chrono::steady_clock::now();
            NoncoherentSearch ns;
            ns.prepare(sig,Fs,set,snap.data(),snap.size(),search_pool);
            auto logf=[&](const std::string &m){say(std::string((s==0)?"GPS search ":((s==1)?"Galileo search ":"BeiDou search "))+m);};
            std::vector<NoncoherentSearch::Result> det;
            //(GPS's and Galileo's satellites in view, live, with no channel:
            //their windows, and those found there)
            auto windows_of=[&](System x,const std::vector<bool> &not_these)
            {
                std::vector<SearchWindow> w;
                for(const WindowPred &p:win_pred)
                {
                    if((p.sys!=x)||(p.prn<1)||(p.prn>sig.max_search_prn))continue;
                    if(((size_t)(p.prn-1)<not_these.size())&&not_these[p.prn-1])continue;
                    w.push_back({p.prn,p.center,p.half});
                }
                return w;
            };
            std::set<int> where_predicted;
            if(s==0)
            {
                //then the other L1 C/A signals about the oscillator offset the
                //strongest few GPS satellites (or the hint) leave: SBAS
                //satellites, whose messages are wanted, and QZSS, whose
                //cross-correlations look like GPS satellites (QZS-4 at 44
                //dB-Hz in New Zealand: every GPS PRN at whole kHz plus 566 Hz)
                //(the GPS satellites even when only SBAS is wanted, a warm start:
                //they explain their cross-correlations with the SBAS codes)
                std::vector<std::vector<NoncoherentSearch::Result>> pk=sky_peaks(ns,search_pool,skip,&search_quit);
                //(the run's ending: not on to the other C/A signals' and
                //L1C's searches)
                if(search_quit)break;
                SkyNoise noise;
                det=sky_select(ns,pk,skip,{},logf,&noise);
                double lo,hi;
                bool ok=false;
                //(about the offset the satellites found agree on, measured)
                const OscMeas m0=measure_found(det,sys,tuner,pred);
                if(m0.have)
                {
                    lo=m0.value-osc_tol;
                    hi=m0.value+osc_tol;
                    ok=true;
                }
                else
                {
                    std::vector<NoncoherentSearch::Result> top=det;
                    if(top.size()>4)top.resize(4);
                    ok=oscillator_window(top,tuner,max_doppler[0],lo,hi);
                }
                if(!ok&&osc.have)
                {
                    lo=osc.lo;
                    hi=osc.hi;
                    ok=true;
                }
                //(QZSS's Doppler is within 3 kHz, a geostationary SBAS satellite's
                //a few hundred Hz: QZSS first, then SBAS with what it found)
                std::vector<int> qzss,sbas_prns;
                for(int prn:other_prns)
                {
                    if(prn>158)qzss.push_back(prn);
                    else if(sbas_wanted(prn))sbas_prns.push_back(prn);
                }
                std::vector<NoncoherentSearch::Result> others;
                if(ok)
                {
                    const double c=tuner-0.5*(lo+hi),hw=0.5*(hi-lo);
                    if(!sbas_only)others=search_ca_others(ns,search_pool,qzss,c,std::min(cfg.search_max_hz,hw+3000+motion_hz),det);
                    std::vector<NoncoherentSearch::Result> known=det;
                    known.insert(known.end(),others.begin(),others.end());
                    std::vector<NoncoherentSearch::Result> sb=search_ca_others(ns,search_pool,sbas_prns,c,std::min(cfg.search_max_hz,hw+600+motion_hz),known);
                    others.insert(others.end(),sb.begin(),sb.end());
                }
                else if(sbas_only)others=search_ca_others(ns,search_pool,sbas_prns,set.center_hz,set.half_width_hz,det);
                //(QZSS's satellites with L1C alone, QZS-1R, QZS-6 and QZS-7:
                //searched for on L1C, its 10 ms codes, pilot and data, over
                //QZSS's Dopplers about the oscillator's offset)
                if(ok&&!l1c_prns.empty())
                {
                    const SignalDef &ls=gps_l1c();
                    NoncoherentSearch::Settings lset=sky_settings(2);
                    lset.fft_len=NoncoherentSearch::fft_len_for(ls,Fs);
                    lset.center_hz=tuner-0.5*(lo+hi);
                    lset.half_width_hz=std::min(cfg.search_max_hz,0.5*(hi-lo)+3500+motion_hz);
                    if(snap.size()>=NoncoherentSearch::samples_needed(ls,Fs,lset))
                    {
                        NoncoherentSearch nl;
                        nl.prepare(ls,Fs,lset,snap.data(),snap.size(),search_pool);
                        const double thr=nl.threshold(1e-3);
                        std::vector<Found> lf;
                        std::string ll;
                        for(int prn:l1c_prns)
                        {
                            NoncoherentSearch::Result r=nl.search(prn,lset.center_hz,lset.half_width_hz);
                            if(!(r.stat>thr))continue;
                            SatId id;
                            id.prn=prn;
                            lf.push_back({id,r.freq,r.chip,std::max(r.corr,1e-12),snap_first,true,r.cn0});
                            ll+=" "+id.str()+fmt(" %.0f",r.cn0);
                        }
                        if(!lf.empty())
                        {
                            say("QZSS's satellites with L1C alone, found on L1C (dB-Hz):"+ll);
                            std::lock_guard<std::mutex> lock(sky_mutex);
                            l1c_found.insert(l1c_found.end(),lf.begin(),lf.end());
                        }
                    }
                }
                //(warm: a search for SBAS alone shows only them)
                if(sbas_only)others.erase(std::remove_if(others.begin(),others.end(),[](const NoncoherentSearch::Result &r){return r.prn>158;}),others.end());
                if(!others.empty())
                {
                    if(!sbas_only)det=sky_select(ns,pk,skip,others,logf,&noise);
                    std::string ol;
                    std::vector<Found> sf,qf;
                    for(const NoncoherentSearch::Result &r:others)
                    {
                        const bool sb=r.prn<=158;
                        SatId id;
                        id.prn=r.prn;
                        ol+=" "+(sb?fmt("S%d",r.prn):id.str())+fmt(" %.0f",r.cn0);
                        if(sb&&sbas_wanted(r.prn))sf.push_back({id,r.freq,r.chip,std::max(r.corr,1e-12),snap_first,true,r.cn0});
                        //(QZSS satellites for the positions like GPS ones)
                        if(!sb&&cfg.qzss&&!sbas_only)qf.push_back({id,r.freq,r.chip,std::max(r.corr,1e-12),snap_first,true});
                    }
                    if(initial||cfg.verbose)say("other L1 C/A signals (S: SBAS, J: QZSS, dB-Hz):"+ol);
                    std::lock_guard<std::mutex> lock(sky_mutex);
                    sbas_found.insert(sbas_found.end(),sf.begin(),sf.end());
                    sky_found.insert(sky_found.end(),qf.begin(),qf.end());
                }
                //and where the ephemerides or almanacs put the satellites in
                //view with no channel: one the guard left out, or a little
                //weak for the whole window (live, a rising one with no
                //ephemeris yet had no other way in). (Not the warm start's:
                //its GPS satellites are tracked from the prediction, and
                //what it found goes to their channels)
                if(!sbas_only)
                {
                    std::vector<bool> chan(sig.max_search_prn,false);
                    for(const SatId &id:tracked)if((id.system==System::GPS)&&!id.qzss()&&(id.prn>=1)&&(id.prn<=sig.max_search_prn))chan[id.prn-1]=true;
                    for(const NoncoherentSearch::Result &r:search_predicted(ns,windows_of(sys,chan),det,others,&noise))
                    {
                        where_predicted.insert(r.prn);
                        det.push_back(r);
                    }
                }
            }
            else if(((sys==System::BeiDou)||((sys==System::Galileo)&&sbas_only))&&preds_of(sys))
            {
                //just where the ephemerides or almanacs put them
                det=search_predicted(ns,windows_of(sys,skip));
            }
            else
            {
                SkyNoise noise;
                det=search_sky(ns,search_pool,skip,logf,&noise,&search_quit);
                //(Galileo's, live, where they should be too, as GPS's)
                if(!sbas_only&&(sys==System::Galileo))
                {
                    for(const NoncoherentSearch::Result &r:search_predicted(ns,windows_of(sys,skip),det,{},&noise))
                    {
                        where_predicted.insert(r.prn);
                        det.push_back(r);
                    }
                }
            }
            //(cut short as the run ends: what it found isn't the sky's)
            if(search_quit)break;
            double dt=std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count();
            std::string list;
            for(const NoncoherentSearch::Result &r:det)list+=(list.empty()?"":",")+std::string(1,system_letter(sys))+fmt("%02d",r.prn);
            if(initial||cfg.verbose)say(fmt("%s search found %d svs in %.1f s (%.0f ms, %+.1f kHz about %.1f kHz): ",(s==0)?"GPS":((s==1)?"Galileo":"BeiDou"),(int)det.size(),dt,1000*ns.terms()/(set.data_too&&sig.has_pilot?2:1)*ns.block_seconds(),set.half_width_hz/1000,(set.center_hz-tuner)/1000)+list);
            AcquisitionResult ar;
            ar.correlation.assign(sig.max_search_prn,0);
            ar.best_freq.assign(sig.max_search_prn,0);
            ar.best_chip.assign(sig.max_search_prn,1);
            ar.best_corr.assign(sig.max_search_prn,0);
            ar.best_block_offset.assign(sig.max_search_prn,0);
            for(const NoncoherentSearch::Result &r:det)
            {
                SatId id;
                id.system=sys;
                id.prn=r.prn;
                ar.detected.push_back(id);
                ar.correlation[r.prn-1]=r.stat;
                ar.best_freq[r.prn-1]=r.freq;
                ar.best_chip[r.prn-1]=r.chip;
                ar.best_corr[r.prn-1]=r.corr;
                found.push_back({id,r.freq,r.chip,std::max(r.corr,1e-12),snap_first,true});
                found.back().only_existing=sbas_only&&(s==0);
                if(where_predicted.count(r.prn))
                {
                    found.back().predicted=true;
                    for(const WindowPred &p:win_pred)if((p.sys==sys)&&(p.prn==r.prn))found.back().from_alm=!p.from_eph;
                }
            }
            //the satellites found measure the oscillator's offset (their
            //measured less predicted Dopplers agree), for Galileo's and
            //BeiDou's searches, the channels and later searches. GPS's, or
            //Galileo's without GPS. With no prediction, GPS's bound it
            if(!meas_done&&((s==0)||((s==1)&&!cfg.search_gps)))
            {
                //(from the whole window's finds: not those found just where
                //the offset in use put them)
                std::vector<NoncoherentSearch::Result> whole;
                for(const NoncoherentSearch::Result &r:det)if(!where_predicted.count(r.prn))whole.push_back(r);
                const OscMeas m=measure_found(whole,sys,tuner,pred);
                if(m.have)
                {
                    meas_done=true;
                    osc.have=true;
                    osc.lo=m.value-osc_tol;
                    osc.hi=m.value+osc_tol;
                    //(Galileo's and BeiDou's windows where they're predicted:
                    //about it, as narrow as when it's known, and moved by
                    //the receiver's own Doppler if it's moving)
                    const double v3[3]={m.v[0],m.v[1],0};
                    for(WindowPred &p:win_pred)
                    {
                        p.center+=p.mid-m.value-(m.moving?own_hz(v3,p.az,p.el):0.0);
                        p.mid=m.value;
                        p.half=cfg.warm_window_known_hz;
                    }
                    //(and the speed allowed for in the windows from here)
                    if(m.moving)motion_hz=std::hypot(m.v[0],m.v[1])/(SPEED_OF_LIGHT/1575.42e6)+50;
                    chan_motion_hz=motion_hz.load();
                    std::lock_guard<std::mutex> lock(sky_mutex);
                    osc_meas_new=m;
                    osc_bound=osc;
                    if(osc_bound.have)
                    {
                        osc_bound_mid=0.5*(osc_bound.lo+osc_bound.hi);
                        osc_bound_half=0.5*(osc_bound.hi-osc_bound.lo);
                    }
                }
            }
            if(!meas_done&&(s==0))
            {
                //(the most of them that can be at one offset: a stray find
                //doesn't spoil it)
                double lo,hi;
                if(oscillator_bound(det,tuner,max_doppler[0],2,lo,hi))
                {
                    bound_done=true;
                    lo-=300;
                    hi+=300;
                    if(!osc.have||(hi-lo<osc.hi-osc.lo))
                    {
                        osc.have=true;
                        osc.lo=lo;
                        osc.hi=hi;
                    }
                    std::lock_guard<std::mutex> lock(sky_mutex);
                    osc_bound=osc;
                    if(osc_bound.have)
                    {
                        osc_bound_mid=0.5*(osc_bound.lo+osc_bound.hi);
                        osc_bound_half=0.5*(osc_bound.hi-osc_bound.lo);
                    }
                }
            }
            std::lock_guard<std::mutex> lock(sky_mutex);
            if(initial)result.searches.push_back(ar);
            sky_found.insert(sky_found.end(),found.begin(),found.end());
        }
        };
        pass(osc_in);
        //nothing found agrees on the oscillator's offset (or bounds it):
        //further out, the window either side of more and more of it up to
        //StreamConfig::osc_ppm (GPS's search, or Galileo's without GPS),
        //and when the satellites there agree, everything again about it
        const int ps=cfg.search_gps?0:(cfg.search_galileo?1:-1);
        const double reach=cfg.osc_ppm*1575.42,half_osc=cfg.search_max_hz-max_doppler[std::max(ps,0)],step=2*half_osc;
        //(with predictions, a bound alone doesn't stop it: what doesn't agree
        //with them can be strong satellites outside the window showing as
        //other PRNs, 16 of them with a crystal 10 ppm out and 0 Hz saved)
        if(!search_quit&&rings&&!meas_done&&(!bound_done||!pred.empty())&&(ps>=0)&&(half_osc>0)&&(reach>half_osc))
        {
            const bool had_bound=bound_done;
            const int J=(int)std::ceil((reach-half_osc)/step);
            say(fmt("the searches found nothing that agrees on the oscillator's offset: looking further out, to %.0f ppm (%+.0f kHz)",cfg.osc_ppm,reach/1000));
            const System sys=sys_of(ps);
            const SignalDef &sig=signal_for(sys);
            //(the windows: the whole one about the tuner offset if the first
            //search was about the state's offset, then further and further
            //out either side)
            std::vector<double> mids;
            if(osc_in.have)mids.push_back(0);
            for(int j=1;j<=J;j++)
            {
                mids.push_back(j*step);
                mids.push_back(-j*step);
            }
            //(with predictions, the first window whose finds agree with
            //them. Without, every window, and the one with the most finds
            //one offset can explain (then the strongest): a strong
            //satellite's signal 20-30 kHz from a window shows there as other
            //PRNs, and a crystal 100 ppm slow had 4 of them agree in the
            //window next to its satellites')
            bool best_have=false,best_meas=false;
            OscHint best_h;
            OscMeas best_m;
            int best_n=0;
            double best_cn0=0,best_mid=0;
            for(double mid:mids)
            {
                if(search_quit)break;
                NoncoherentSearch::Settings set=sky_settings(ps);
                const double tuner=set.tuner_hz;
                set.center_hz=tuner-mid;
                set.half_width_hz=cfg.search_max_hz;
                if(snap.size()<NoncoherentSearch::samples_needed(sig,Fs,set))break;
                std::vector<bool> skip(sig.max_search_prn,false);
                NoncoherentSearch ns;
                ns.prepare(sig,Fs,set,snap.data(),snap.size(),search_pool);
                auto logf=[&](const std::string &m){if(cfg.verbose)say(m);};
                SkyNoise noise;
                std::vector<NoncoherentSearch::Result> det;
                if(ps==0)
                {
                    std::vector<std::vector<NoncoherentSearch::Result>> pk=sky_peaks(ns,search_pool,skip,&search_quit);
                    det=sky_select(ns,pk,skip,{},logf,&noise);
                }
                else det=search_sky(ns,search_pool,skip,logf,&noise,&search_quit);
                const OscMeas m=measure_found(det,sys,tuner,pred);
                if(m.have)
                {
                    best_have=best_meas=true;
                    best_m=m;
                    best_h={true,m.value-osc_tol,m.value+osc_tol};
                    best_mid=mid;
                    break;
                }
                double lo,hi;
                int n=0;
                if(pred.empty()&&oscillator_bound(det,tuner,max_doppler[ps],4,lo,hi,&n))
                {
                    double cn0=0;
                    for(const NoncoherentSearch::Result &r:det)cn0+=r.cn0;
                    if(cfg.verbose)say(fmt("(%s search about %+.0f kHz: %d of %d found fit the oscillator offset %.0f to %.0f Hz)",(ps==0)?"GPS":"Galileo",-mid/1000,n,(int)det.size(),lo,hi));
                    if(!best_have||(n>best_n)||((n==best_n)&&(cn0>best_cn0)))
                    {
                        best_have=true;
                        best_n=n;
                        best_cn0=cn0;
                        best_h={true,lo-300,hi+300};
                        best_mid=mid;
                    }
                }
            }
            if(search_quit){}
            else if(best_have)
            {
                if(best_meas)say(fmt("%s search +-%.0f kHz about %+.0f kHz: %d of the %d satellites found agree on an oscillator offset of %.0f Hz",(ps==0)?"GPS":"Galileo",cfg.search_max_hz/1000,-best_mid/1000,best_m.n,best_m.of,best_m.value));
                else say(fmt("%s search +-%.0f kHz about %+.0f kHz: %d satellites found fit an oscillator offset of %.0f to %.0f Hz",(ps==0)?"GPS":"Galileo",cfg.search_max_hz/1000,-best_mid/1000,best_n,best_h.lo+300,best_h.hi-300));
                //(everything again, about it)
                {
                    std::lock_guard<std::mutex> lock(sky_mutex);
                    if(initial)result.searches.clear();
                }
                pass(best_h);
                if(!meas_done&&(!bound_done||had_bound))
                {
                    //(what the window found, if the search about it didn't
                    //measure it again)
                    std::lock_guard<std::mutex> lock(sky_mutex);
                    if(best_meas)
                    {
                        meas_done=true;
                        osc_meas_new=best_m;
                        if(best_m.moving)motion_hz=std::hypot(best_m.v[0],best_m.v[1])/(SPEED_OF_LIGHT/1575.42e6)+50;
                        chan_motion_hz=motion_hz.load();
                    }
                    else bound_done=true;
                    osc_bound=best_h;
                    if(osc_bound.have)
                    {
                        osc_bound_mid=0.5*(osc_bound.lo+osc_bound.hi);
                        osc_bound_half=0.5*(osc_bound.hi-osc_bound.lo);
                    }
                }
            }
            else if(had_bound)say("nothing found agrees with the predictions anywhere (moved, or the time's wrong?): the oscillator's offset is bounded by what the first search found");
            else say("nothing found agrees on the oscillator's offset anywhere: the later searches go on looking (no signal?)");
        }
        std::lock_guard<std::mutex> lock(sky_mutex);
        sky_running=false;
    };
    //(the live searches, however the run ends, are stopped and waited for
    //before run_sky_search and what it writes to go: searches, declared
    //before all of them, is undone after them, and its destructor only
    //joins its threads, so a search still running at the end used them
    //freed. Declared here, after everything a search uses, so it's undone
    //first. The end of the run does it sooner, before the summary)
    struct SearchesDone
    {
        BackgroundQueue &q;
        std::atomic<bool> &quit;
        ~SearchesDone()
        {
            quit=true;
            q.drain();
        }
    } searches_done{searches,search_quit};

    //satellites are tracked from a little below where they join the fixes
    //(the mask less its hysteresis), so a rising one's loops and smoothing
    //have settled when it does, but not below the horizon. Below that, by 2
    //degrees, they're dropped, and they're not searched for
    const double track_from=std::max(0.0,cfg.elevation_mask-cfg.elevation_hysteresis-3);
    //BeiDou satellites in view at GPS time week,tow from xyz, with the
    //search windows the oscillator's offset leaves (and Galileo's, with_gal).
    //live: GPS's and Galileo's too, from where satellites are tracked, for
    //the live searches to look where they should be as well as everywhere
    //(the whole window's search keeps only the strongest when the noise
    //isn't like noise: search_predicted)
    auto predicted_windows=[&](int week,double tow,const double xyz[3],const OscHint &osc,bool with_gal=false,bool live=false)->std::vector<WindowPred>
    {
        std::vector<WindowPred> out;
        if(!(cfg.search_beidou||((with_gal||live)&&cfg.search_galileo)||(live&&cfg.search_gps))||(week<=0)||!(tow>=0))return out;
        double mid=0,half=cfg.warm_window_hz;
        if(osc_known)
        {
            mid=osc_offset;
            half=cfg.warm_window_known_hz;
        }
        else if(osc.have)
        {
            mid=0.5*(osc.lo+osc.hi);
            half=0.5*(osc.hi-osc.lo)+300;
        }
        const double mask=cfg.elevation_mask-cfg.elevation_hysteresis,gg_mask=live?track_from:mask;
        std::vector<PredictedSat> now;
        {
            std::lock_guard<std::mutex> lock(nav_mutex);
            now=predict_sky(store,almanac,week,tow,xyz,std::min(mask,gg_mask));
        }
        for(const PredictedSat &p:now)
        {
            const double c=cfg.tuner_frequency_offset_for_carrier_aiding-(p.doppler+mid);
            if(cfg.search_beidou&&(p.sat.system==System::BeiDou)&&beidou_has_b1c(p.sat.prn)&&(p.elevation>=mask))
                out.push_back({p.sat.prn,c,half,System::BeiDou,p.from_ephemeris,mid,p.azimuth,p.elevation});
            if((with_gal||live)&&cfg.search_galileo&&(p.sat.system==System::Galileo)&&(p.elevation>=gg_mask))
                out.push_back({p.sat.prn,c,half,System::Galileo,p.from_ephemeris,mid,p.azimuth,p.elevation});
            //(GPS's own, PRNs 1 to 32: QZSS's are looked for by the GPS search's look for the other C/A signals)
            if(live&&cfg.search_gps&&(p.sat.system==System::GPS)&&!p.sat.qzss()&&(p.sat.prn>=1)&&(p.sat.prn<=32)&&(p.elevation>=gg_mask))
                out.push_back({p.sat.prn,c,half,System::GPS,p.from_ephemeris,mid,p.azimuth,p.elevation});
        }
        return out;
    };
    std::deque<Chunk> held;
    //with a prediction the satellites expected are tracked with narrow
    //searches rather than searching for everything first. Unless it can't
    //be the whole sky: from a few ephemerides saved last time (only the
    //satellites tracked then) with no almanac for the rest, which had a run
    //track just the 1 GPS and 3 Galileo satellites it had ephemerides for.
    //There are usually 8 to 12 GPS and 6 to 10 Galileo satellites in view
    bool warm=false;
    int predicted_n[3]={0,0,0};
    for(const PredictedSat &p:sky)
    {
        const int s=(p.sat.system==System::GPS)?0:((p.sat.system==System::Galileo)?1:2);
        if((s==0)?cfg.search_gps:((s==1)?cfg.search_galileo:(cfg.search_beidou&&cfg.beidou)))warm=true;
        predicted_n[s]++;
    }
    bool whole_sky=true;
    {
        std::lock_guard<std::mutex> lock(nav_mutex);
        if(cfg.search_gps&&(almanac.count(System::GPS)<24)&&(predicted_n[0]<6))whole_sky=false;
        if(cfg.search_galileo&&(almanac.count(System::Galileo)<20)&&(predicted_n[1]<4))whole_sky=false;
        //(BeiDou's almanac counts BDS-2's satellites too, which have no B1C)
        if(cfg.search_beidou&&cfg.beidou&&(almanac.count(System::BeiDou)<24)&&(predicted_n[2]<4))whole_sky=false;
    }
    if(warm&&!whole_sky)say("(too few satellites predicted for the whole sky, with no almanac: searching for everything too)");
    //(every satellite above the horizon then: the first search measures the
    //oscillator's offset from those it finds, the state's only a guess)
    std::map<SatId,PredictedSat> meas_pred;
    if(cfg.warm_start&&have_rx_approx&&(approx_tow>=0))
    {
        std::lock_guard<std::mutex> lock(nav_mutex);
        for(const PredictedSat &p:predict_sky(store,almanac,approx_week,approx_tow,rx_approx_xyz,0))meas_pred[p.sat]=p;
    }
    if(want_search&&(!warm||!whole_sky))
    {
        //the first samples for the first search
        std::vector<cf> snap;
        Chunk c;
        while((snap.size()<search_need)&&next_chunk(c))
        {
            if(c.gap)snap.clear();
            else snap.insert(snap.end(),c.s.begin(),c.s.end());
            held.push_back(std::move(c));
        }
        //(an oscillator offset from last time can have drifted with the
        //temperature: a TCXO's 0.5 ppm is 800 Hz)
        OscHint osc;
        if(osc_known)
        {
            osc.have=true;
            osc.lo=osc_offset-1000;
            osc.hi=osc_offset+1000;
        }
        if(snap.size()<search_need)say("not enough signal for a search");
        else if(live)
        {
            sky_running=true;
            searches.post([&,snap,first=start_sample,osc,svs=cfg.svs,lp=l1c_search_prns,mp=meas_pred]{run_sky_search(snap,first,true,osc,svs,false,{},lp,mp,true);});
        }
        else
        {
            say("--searching for satellites--");
            run_sky_search(snap,start_sample,true,osc,cfg.svs,false,{},l1c_search_prns,meas_pred,true);
        }
    }
    else if(want_search&&(cfg.search_gps||cfg.search_beidou||cfg.search_galileo))
    {
        //(a warm start doesn't search the whole sky: the SBAS satellites on
        //their own, and Galileo's and BeiDou's where their ephemerides or
        //almanacs put them. A channel's own search is one prn, which has a
        //secondary code chip change in it about half the time, and on
        //Galileo is only 4 ms: on the outdoor recording Galileo alone, warm,
        //found the 4 satellites over 38 dB-Hz of 12 and fixed 107 m out at
        //HDOP 33 from them. This search finds them to about 25 dB-Hz)
        std::vector<cf> snap;
        Chunk c;
        while((snap.size()<search_need)&&next_chunk(c))
        {
            if(c.gap)snap.clear();
            else snap.insert(snap.end(),c.s.begin(),c.s.end());
            held.push_back(std::move(c));
        }
        OscHint osc;
        if(osc_known)
        {
            osc.have=true;
            osc.lo=osc_offset-1000;
            osc.hi=osc_offset+1000;
        }
        std::vector<WindowPred> bp;
        if(have_rx_approx)bp=predicted_windows(approx_week,approx_tow,rx_approx_xyz,osc,true);
        if((snap.size()>=search_need)&&(cfg.search_gps||!bp.empty()))
        {
            if(live)
            {
                sky_running=true;
                searches.post([&,snap,first=start_sample,osc,svs=cfg.svs,bp,lp=l1c_search_prns,mp=meas_pred]{run_sky_search(snap,first,true,osc,svs,true,bp,lp,mp,true);});
            }
            else run_sky_search(snap,start_sample,true,osc,cfg.svs,true,bp,l1c_search_prns,meas_pred,true);
        }
    }
    //an SBAS satellite found: a channel for its messages (from sample first on)
    auto add_sbas=[&](const Found &f,long long first)
    {
        for(const SbasChan &k:sbas_chans)if(!k.removed&&(k.ch->prn()==f.id.prn))return;
        //(one dropped as its service area leaves this position out: not again
        //for half an hour, then from a fresh mask)
        const auto out=sbas_out_at.find(f.id.prn);
        if(out!=sbas_out_at.end())
        {
            if((double)std::max(0LL,processed-start_sample)/Fs<out->second+sbas_look_again_s)return;
            sbas_mask_since[f.id.prn]=NAN;
        }
        //(with --sbas auto, a detection of a satellite that can't be in view
        //from here is a false alarm: sbas_plausible)
        if(sbas_allowed.empty())
        {
            double lla[3]={0,0,0};
            if(have_approx)ecef_to_lla(approx_xyz[0],approx_xyz[1],approx_xyz[2],lla[0],lla[1],lla[2]);
            auto g=sbas_geo.find(f.id.prn);
            const bool have_geo=(g!=sbas_geo.end());
            std::string why;
            if(!sbas_plausible(f.id.prn,f.cn0,have_approx,lla[0],lla[1],lla[2],have_geo,have_geo?g->second.data():nullptr,why))
            {
                sbas_implausible++;
                if(cfg.verbose&&sbas_implausible_said.insert(f.id.prn).second)say(fmt("the search's S%d (%.0f dB-Hz) left out: ",f.id.prn,f.cn0)+why+" (not said again)");
                return;
            }
        }
        SbasChan k;
        k.ch.reset(new SbasChannel(f.id.prn,Fs,cfg.tuner_frequency_offset_for_carrier_aiding,first));
        if(code_lo_hz!=0)k.ch->set_code_lo_hz(code_lo_hz);
        k.ch->start(f.freq,f.chip,f.block_start);
        k.start=first;
        const int prn=f.id.prn;
        k.ch->on_message=[&,prn](const std::vector<uint8_t> &bits,long long end_sample)
        {
            std::lock_guard<std::mutex> lock(sbas_mutex);
            sbas_msgs.push_back({prn,bits,end_sample});
        };
        sbas_chans.push_back(std::move(k));
        const std::string sys=sbas_system_name(prn);
        say(fmt("tracking SBAS satellite S%d",prn)+(sys.empty()?std::string():" ("+sys+")")+" for its corrections");
    };
    for(const SatId &id:cfg.svs)add_channel(id,true,true);
    auto set_window=[&](Chan &k)
    {
        auto it=predicted_doppler.find(k.ch->sat());
        if(it==predicted_doppler.end())return;
        //(and the receiver's own Doppler, if the measurement found it moving)
        double own=0;
        auto ps=predicted_sat.find(k.ch->sat());
        if(ps!=predicted_sat.end())own=own_hz(rx_v_meas,ps->second.azimuth,ps->second.elevation);
        double center=cfg.tuner_frequency_offset_for_carrier_aiding-(it->second+own+(osc_known?osc_offset.load():0.0));
        k.ch->set_search_window(center,osc_known?cfg.warm_window_known_hz:cfg.warm_window_hz);
    };
    //the oscillator's offset a search measured: the channels' limits about
    //it, and the windows of those not yet on their satellites' bits (and a
    //check every second that they're where it puts them: osc_recheck)
    auto osc_limits=[&]()
    {
        const double c=cfg.tuner_frequency_offset_for_carrier_aiding-osc_offset;
        for(Chan &k:chans)if(!k.removed)k.ch->set_limit_center(c,chan_search_half(k.ch->sat().system));
        for(Chan &k:l1c_chans)if(!k.removed)k.ch->set_limit_center(c,chan_search_half(System::GPS));
    };
    //(the bound the channels' windows were last moved to: narrow_channel_search)
    double chan_bound_mid=NAN,chan_bound_half=NAN;
    auto take_osc_meas=[&]()->bool
    {
        OscMeas m;
        {
            std::lock_guard<std::mutex> lock(sky_mutex);
            m=osc_meas_new;
            osc_meas_new=OscMeas();
        }
        if(!m.have)return false;
        const double t=(double)std::max(0LL,processed-start_sample+1)/Fs;
        osc_offset=m.value;
        osc_known=true;
        osc_measured=true;
        osc_learnt=true;
        osc_learnt_t=t;
        osc_said=m.value;
        if((approx_week>0)&&(approx_tow>=0))osc_when={approx_week,approx_tow+t,m.n};
        rx_v_meas[0]=m.moving?m.v[0]:0;
        rx_v_meas[1]=m.moving?m.v[1]:0;
        rx_v_meas[2]=0;
        const double speed=std::hypot(m.v[0],m.v[1]);
        say(fmt("oscillator offset %.0f Hz, measured: %d of the %d %s satellites the search found agree (within %.0f Hz",m.value,m.n,m.of,(m.sys==System::GPS)?"GPS":"Galileo",m.spread)+
            (m.moving?fmt(" rms, the receiver moving at %.0f m/s (%.0f km/h) toward %.0f degrees)",speed,3.6*speed,std::fmod(std::atan2(m.v[0],m.v[1])*180/M_PI+360,360)):std::string(")"))+
            (std::isfinite(osc_state)?fmt(" (the state had %.0f Hz)",osc_state):std::string(" (none in the state)")));
        osc_limits();
        for(Chan &k:chans)
        {
            if(k.removed)continue;
            const ChannelStatus st=k.ch->status();
            if(!std::strcmp(st.carrier,"bits")||!std::strcmp(st.carrier,"pilot"))continue;
            set_window(k);
        }
        return true;
    };
    //(a file's search is done: before any channel starts)
    take_osc_meas();
    if(warm)
    {
        for(const PredictedSat &p:sky)
        {
            //(Galileo's and BeiDou's are found by the warm start's search,
            //above: a channel's own search (a prn) is too often split by the
            //secondary code, and Galileo's is only 4 ms. Galileo's ones it
            //didn't find (or all of them live, until it's done) get a channel
            //of their own as before, below)
            if((p.sat.system==System::BeiDou)||(p.sat.system==System::Galileo))continue;
            if(!cfg.search_gps)continue;
            add_channel(p.sat,false,true);
        }
        //the first full search when live comes after search_interval
        last_sky_time=0;
    }
    for(Chan &k:chans)set_window(k);
    {
        std::lock_guard<std::mutex> lock(sky_mutex);
        for(const Found &f:sky_found)
        {
            //(a predicted satellite's channel: from what the search found)
            Chan *have=nullptr;
            for(Chan &k:chans)if(!k.removed&&(k.ch->sat()==f.id))have=&k;
            if(have)
            {
                have->ch->set_initial_search_result(f.freq,f.chip,f.corr,f.block_start,f.sensitive);
                origin[f.id]=f;
                continue;
            }
            if(f.only_existing||!add_channel(f.id,false,true))continue;
            chans.back().ch->set_initial_search_result(f.freq,f.chip,f.corr,f.block_start,f.sensitive);
            origin[f.id]=f;
            //(a later search of its own about its predicted Doppler, if it has one)
            set_window(chans.back());
        }
        sky_found.clear();
        for(const Found &f:sbas_found)add_sbas(f,start_sample);
        sbas_found.clear();
        //(QZSS's satellites with L1C alone, found on L1C)
        for(const Found &f:l1c_found)
        {
            if(!l1c_geo_in_view(f.id.prn))
            {
                l1c_implausible++;
                continue;
            }
            Chan *k=add_l1c_channel(f.id);
            if(!k)continue;
            k->ch->set_initial_search_result(f.freq,f.chip,f.corr,f.block_start,f.sensitive);
            k->l1c_searched=true;
            say("adding "+f.id.str()+"'s L1C (found by the search: it sends no C/A)");
        }
        l1c_found.clear();
    }
    if(warm&&cfg.search_galileo)
    {
        //(the warm start's Galileo satellites its search didn't find, or
        //hasn't yet live: their own searches, as before)
        for(const PredictedSat &p:sky)if((p.sat.system==System::Galileo)&&add_channel(p.sat,false,true))set_window(chans.back());
    }
    if(chans.empty()&&!(live&&want_search))
    {
        reader_quit=true;
        queue.close();
        src->interrupt();
        reader.join();
        error="no svs to track";
        return false;
    }
    {
        std::string list;
        for(const Chan &k:chans)list+=(list.empty()?"":",")+k.ch->sat().str();
        if(!list.empty())say("tracking "+list);
    }

    //---- outputs
    FILE *nmea=nullptr;
    if(cfg.nmea_filename=="-")nmea=stdout;
    else if(!cfg.nmea_filename.empty())
    {
        nmea=fopen(cfg.nmea_filename.c_str(),"wb");
        if(!nmea)say("can't write "+cfg.nmea_filename);
    }
    FILE *sol_csv=nullptr;
    if(live&&!cfg.out_dir.empty())
    {
        std::error_code ec;
        std::filesystem::create_directories(cfg.out_dir,ec);
        sol_csv=fopen((cfg.out_dir+"/solutions.csv").c_str(),"w");
        if(sol_csv)fprintf(sol_csv,"sample,time,x,y,z,clock_m,lat,lon,height,east,north,up,nsats,hdop,gps_tow,v_east,v_north,v_up\n");
    }

    //---- solving
    bool have_fix=false;
    Solution last_sol;
    //(the receiver's velocity, east, north and up m/s: the last fix's, else
    //what the start's measurement found)
    auto rx_velocity=[&](double v[3])
    {
        for(int j=0;j<3;j++)v[j]=rx_v_meas[j];
        if(!have_fix||!std::isfinite(last_sol.vel[0])||!std::isfinite(last_sol.vel[1])||!std::isfinite(last_sol.vel[2]))return;
        double lat,lon,h;
        ecef_to_lla(last_sol.x[0],last_sol.x[1],last_sol.x[2],lat,lon,h);
        ecef_to_enu(last_sol.x[0]+last_sol.vel[0],last_sol.x[1]+last_sol.vel[1],last_sol.x[2]+last_sol.vel[2],lat,lon,h,v[0],v[1],v[2]);
    };
    double last_lla[3]={0,0,0};
    double last_venu[3]={NAN,NAN,NAN};
    //(on_nmea's GSA and GSV: the first position given out in each second of
    //GPS time has them)
    long long nmea_sky_sec=-1;
    //(the NMEA: GGA and RMC at a position's time, StreamConfig::fix_rate;
    //and on_nmea's NMEA 4.11 sentences: E the epoch, rr RTK's solution
    //given out, null for the fix's; sigma its 1-sigma east, north and up
    //and cov_en their east-north covariance, null for none)
    auto write_nmea=[&](double tow,const double lla[3],const double venu[3],int nsats,double hdop,int quality,double age,int station,char mode,long long E,
                        const RtkResult *rr,const double *sigma,double cov_en)
    {
        const bool all=cfg.on_nmea||(nmea&&cfg.nmea_extra);
        if((!nmea&&!all)||!std::isfinite(tow))return;
        //(to NMEA's hundredths: a fix a fraction of a ms short of a whole
        //minute isn't written as hhmm60.00)
        tow=std::round(tow*100)/100;
        //(its week: its time of week can be just the other side of the end
        //of the week from the epoch's)
        int week=ss.gps_week;
        if(week_ref_tow>=0)
        {
            if(tow-week_ref_tow>302400)week--;
            else if(week_ref_tow-tow>302400)week++;
        }
        //(GPS-UTC: GPS's, else Galileo's (GST-UTC is the same), else
        //BeiDou's BDT-UTC and the 14 s BDT is behind GPS time. GPS's and
        //Galileo's with a leap second they've scheduled once its time has
        //come, and its own second written 23:59:60: until then the UTC out
        //was a second out from the leap until the satellites' dt_ls caught up)
        int leap=cfg.leap_seconds;
        bool in_leap=false;
        if(store.gps_utc.valid)leap=store.gps_utc.leap_at(week,tow,&in_leap);
        else if(store.gal_utc.valid)leap=store.gal_utc.leap_at(week,tow,&in_leap);
        else if(store.bds_utc.valid)leap=store.bds_utc.dt_ls+(int)system_time_offset(System::BeiDou);
        double speed=NAN,course=NAN;
        if(std::isfinite(venu[0]))
        {
            const double hs=std::sqrt(venu[0]*venu[0]+venu[1]*venu[1]);
            speed=hs*3600/1852;
            if(hs>0.1)course=std::fmod(std::atan2(venu[0],venu[1])*180/PI+360,360);
        }
        if(nmea&&!cfg.nmea_extra)
        {
            const std::string s=nmea_gga(week,tow,leap,lla[0],lla[1],lla[2],nsats,hdop,quality,age,station,in_leap)+nmea_rmc(week,tow,leap,lla[0],lla[1],speed,course,mode,in_leap);
            std::lock_guard<std::mutex> lock(log_mutex);
            fputs(s.c_str(),nmea);
            fflush(nmea);
        }
        if(!all)return;
        //---- NMEA 4.11: the same position, and its satellites, sigmas and
        //velocity
        NmeaFix f;
        f.gps_week=week;
        f.gps_tow=tow;
        f.leap_seconds=leap;
        f.leap_second=in_leap;
        f.lat=lla[0];
        f.lon=lla[1];
        f.height=lla[2];
        f.nsats=nsats;
        f.hdop=hdop;
        f.vdop=last_sol.vdop;
        f.quality=quality;
        f.age=age;
        f.station=station;
        f.mode=mode;
        if(std::isfinite(venu[0]))
        {
            f.speed_ms=std::sqrt(venu[0]*venu[0]+venu[1]*venu[1]);
            f.course_deg=course;
        }
        //(the sigmas: none (least squares, GRAPHIC): no GST)
        if(sigma)
        {
            for(int j=0;j<3;j++)f.sigma_enu[j]=sigma[j];
            f.cov_en=cov_en;
        }
        //(the fix's range residuals' rms)
        {
            double ss=0;
            int n=0;
            for(const Chan &k:chans)if(!k.removed&&k.in_fix&&std::isfinite(k.residual))
            {
                ss+=k.residual*k.residual;
                n++;
            }
            if(n)f.rms=std::sqrt(ss/n);
        }
        //(the satellites in it: RTK's (each once, its second band's not
        //another) or the fix's)
        if(rr)for(const SatId &x:rr->sats)f.used.push_back(rtk_real(x));
        else f.used=last_sol.sats;
        //(once a second, the satellites in view: those the fix put an
        //elevation on lately, each once, its C/A channel's (else its L1C
        //one's: QZS-1R's), with its C/N0 while it's locked; and the SBAS
        //satellites where their MT9s or the state put them)
        const long long sec=(long long)week*604800+(long long)std::floor(tow+1e-6);
        if(sec!=nmea_sky_sec)
        {
            nmea_sky_sec=sec;
            f.sky=true;
            std::set<SatId> seen;
            auto add=[&](const Chan &k,int signal_id)
            {
                if(k.removed||(k.el_sample<0)||((E-k.el_sample)>=(long long)(2*Fs))||!seen.insert(k.ch->sat()).second)return;
                NmeaFix::Sat s;
                s.sat=k.ch->sat();
                s.signal_id=signal_id;
                s.el=k.el;
                s.az=k.az;
                const ChannelStatus st=k.ch->status();
                if(st.locked)s.cn0=st.cn0;
                f.in_view.push_back(s);
            };
            for(const Chan &k:chans)
            {
                const System sy=k.ch->sat().system;
                add(k,(sy==System::Galileo)?7:((sy==System::BeiDou)?3:1));
            }
            //(L1C alone: QZSS's pilot is NMEA 4.11's signal 3; GPS's L1C has
            //no number there)
            for(const Chan &k:l1c_chans)if(k.ch->sat().qzss())add(k,3);
            for(const SbasChan &k:sbas_chans)
            {
                if(k.removed)continue;
                auto g=sbas_geo.find(k.ch->prn());
                if(g==sbas_geo.end())continue;
                NmeaFix::Sat s;
                s.sbas_prn=k.ch->prn();
                double range;
                ecef_to_aer(g->second[0],g->second[1],g->second[2],lla[0],lla[1],lla[2],s.az,s.el,range);
                const SbasChannel::Status st=k.ch->status();
                if(st.locked)s.cn0=st.cn0;
                f.in_view.push_back(s);
            }
        }
        const std::string x=nmea_sentences(f);
        if(nmea&&cfg.nmea_extra)
        {
            std::lock_guard<std::mutex> lock(log_mutex);
            fputs(x.c_str(),nmea);
            fflush(nmea);
        }
        if(cfg.on_nmea)cfg.on_nmea(x);
    };
    const size_t max_live_solutions=100000;
    double first_fix_time=-1;
    std::string snap_iono="none";//the ionosphere model the last fix used (for on_snapshot)
    auto handle_solution=[&](const Solution &sol)
    {
        if(first_fix_time<0)first_fix_time=(double)(sol.sample-start_sample)/Fs;
        std::array<double,3> lla,enu{{0,0,0}};
        ecef_to_lla(sol.x[0],sol.x[1],sol.x[2],lla[0],lla[1],lla[2]);
        if(cfg.have_reference)ecef_to_enu(sol.x[0],sol.x[1],sol.x[2],cfg.reference_lla[0],cfg.reference_lla[1],cfg.reference_lla[2],enu[0],enu[1],enu[2]);
        result.solutions.push_back(sol);
        result.solutions_lla.push_back(lla);
        result.solutions_enu.push_back(enu);
        if(live&&(result.solutions.size()>max_live_solutions))
        {
            size_t n=result.solutions.size()-max_live_solutions/2;
            result.solutions.erase(result.solutions.begin(),result.solutions.begin()+n);
            result.solutions_lla.erase(result.solutions_lla.begin(),result.solutions_lla.begin()+n);
            result.solutions_enu.erase(result.solutions_enu.begin(),result.solutions_enu.begin()+n);
        }
        have_fix=true;
        last_sol=sol;
        for(int j=0;j<3;j++)last_lla[j]=lla[j];
        //velocity east, north, up
        double venu[3]={NAN,NAN,NAN};
        if(std::isfinite(sol.vel[0]))
        {
            double la=lla[0]*PI/180,lo=lla[1]*PI/180;
            venu[0]=-std::sin(lo)*sol.vel[0]+std::cos(lo)*sol.vel[1];
            venu[1]=-std::sin(la)*std::cos(lo)*sol.vel[0]-std::sin(la)*std::sin(lo)*sol.vel[1]+std::cos(la)*sol.vel[2];
            venu[2]=std::cos(la)*std::cos(lo)*sol.vel[0]+std::cos(la)*std::sin(lo)*sol.vel[1]+std::sin(la)*sol.vel[2];
        }
        for(int j=0;j<3;j++)last_venu[j]=venu[j];
        if(sol_csv)
        {
            fprintf(sol_csv,"%lld,%.6f,%.4f,%.4f,%.4f,%.4f,%.9f,%.9f,%.4f,%.4f,%.4f,%.4f,%d,%.2f,%.9f,%.4f,%.4f,%.4f\n",sol.sample,(double)(sol.sample-start_sample)/Fs,sol.x[0],sol.x[1],sol.x[2],sol.x[3],
                    lla[0],lla[1],lla[2],enu[0],enu[1],enu[2],(int)sol.sats.size(),sol.hdop,sol.gps_tow,venu[0],venu[1],venu[2]);
            fflush(sol_csv);
        }
    };

    //---- epochs: every channel's measurements interpolated to the same
    //sample for the positions and the observables. Until the first fix the
    //receiver clock is a guess (the latest transmission time + 75 ms). The
    //first fix sets it to GPS time with the epochs on whole epoch intervals,
    //then it runs free from the sample clock (it's set again if it gets
    //more than 1 ms out)
    const long long epoch_step=std::max(1LL,std::llround(cfg.epoch_interval*Fs));
    const long long epoch_wait=(long long)std::ceil(0.04*Fs);//the blocks after an epoch must have been done
    //(StreamConfig::rtk_late, up to a whole number of epochs: an epoch's let
    //go at the first epoch rtk_late on, with everything to then measured)
    const long long late_n=(cfg.rtk_late>0)?epoch_step*std::max(1LL,(long long)std::ceil(std::min(cfg.rtk_late,2.0)*Fs/epoch_step-0.01)):0;
    if((late_n>0)&&(std::abs((double)late_n/Fs-cfg.rtk_late)>1e-6))say(fmt("--rtk-late %g s: %g s, a whole number of epochs",cfg.rtk_late,(double)late_n/Fs));
    bool said_default_iono=false;
    bool said_nequick=false;
    int said_bdgim=0;//(1 its background model, 2 with BeiDou's coefficients)
    NeQuickDelays nequick_delays;
    //the rate (m/s) code minus carrier grows at on every satellite, and the
    //carrier phase (cycles) taken out of L1C so far for it
    double cmc_rate=0;
    double cmc_tow0=0;   //the code minus carrier fits' clock: this at sample cmc_E0, then the sample clock
    long long cmc_E0=-1;
    double carrier_fix=0;
    long long carrier_fix_sample=-1;
    bool said_cmc=false;
    int cmc_slopes=0;//(the satellites cmc_rate is from)
    NavFilter nav;
    NavFilterSettings::dynamics(cfg.dynamics,nav.settings);
    GraphicFilter graphic;
    NavFilterSettings::dynamics(cfg.dynamics,graphic.settings);
    std::map<SatId,int> outliers;//epochs each satellite was left out of a position
    const int hatch_epochs=(int)std::lround(std::max(cfg.smoothing,0.0)/cfg.epoch_interval);
    const bool keep_obs=cfg.keep_observables&&!live;
    bool clock_set=false;
    long long clock_sample0=0;
    double clock_t0=0;//receiver clock (GPS time of week) at clock_sample0
    long long next_epoch=start_sample+epoch_step;
    RinexObsWriter obs_writer;
    bool obs_failed=false;
    //(the daily files: RINEX 3.05, one a GPS day; each signal's loss of lock
    //since the last epoch written: by satellite and signal (true: L1C), not
    //by its channel's address, which moves whenever a channel is added or
    //one dropped is let go, so a slip was lost or written on another
    //satellite)
    DailyObsWriter daily_writer;
    bool daily_ready=false,daily_failed=false;
    std::map<std::pair<SatId,bool>,int> daily_slipped;
    auto t_rx_of=[&](long long sample){return clock_t0+(double)(sample-clock_sample0)/Fs;};
    auto align_epochs=[&](long long sample,double t)
    {
        double T=std::floor(t/cfg.epoch_interval+1)*cfg.epoch_interval;
        long long E=sample+std::max(1LL,std::llround((T-t)*Fs));
        clock_t0=T;
        clock_sample0=E;
        next_epoch=E;
        clock_set=true;
    };
    auto interpolate=[&](const Chan &k,long long E,Measurement &out)->bool
    {
        for(size_t i=0;i+1<k.recent.size();i++)
        {
            const Measurement &a=k.recent[i],&b=k.recent[i+1];
            if(!((a.sample<=E)&&(E<b.sample)))continue;
            if((a.lock_id!=b.lock_id)||((b.sample-a.sample)>(long long)(0.03*Fs)))return false;
            double f=(double)(E-a.sample)/(double)(b.sample-a.sample);
            double dt=b.tsv-a.tsv;
            if(dt<-302400)dt+=604800;
            out=b;
            out.sample=E;
            out.tsv=a.tsv+f*dt;
            if(out.tsv>=604800)out.tsv-=604800;
            out.ftsv=octave_mod(out.tsv,1);
            out.carrier=a.carrier+f*(b.carrier-a.carrier);
            out.doppler=a.doppler+f*(b.doppler-a.doppler);
            out.half_cycle=a.half_cycle&&b.half_cycle;
            //(a GPS carrier phase moves half a cycle when the bits' polarity
            //is first known, in the same lock: none across that)
            if(a.half_cycle!=b.half_cycle)out.carrier=NAN;
            out.usable=a.usable&&b.usable;
            out.pilot_carrier=a.pilot_carrier||b.pilot_carrier;
            return true;
        }
        return false;
    };
    //satellites in view to add once there's a fix (see do_epoch)
    struct ToAdd
    {
        SatId id;
        SatPrediction p;
        double off;  //the common Doppler offset then
        long long E; //the epoch it's for
    };
    std::vector<ToAdd> to_add,l1c_to_add;
    double last_topup=-1e9,last_l1c_topup=-1e9;
    std::map<SatId,double> dropped_at;//(live: when one was dropped for not being locked)
    //(how many times running a satellite's channel was dropped for giving
    //nothing usable: it's left out 1, 2, 4 then 8 minutes before it's
    //searched for or added again; usable measurements start the count again)
    std::map<SatId,int> idle_drops;
    auto hold_off=[&](const SatId &id)->double
    {
        auto it=idle_drops.find(id);
        const int n=(it==idle_drops.end())?0:it->second;
        return 60.0*(double)(1<<std::min(std::max(n-1,0),3));
    };
    //(satellites dropped for tracking another satellite's signal: not added
    //again by a search or the fix until then)
    std::map<SatId,double> banned_until;
    double isb_bds_last=0;//m: BeiDou's clock offset from the last fix with it
    bool rough_failed=false;//(StreamConfig::rough_time: the frames it gave weren't clear)
    double rough_shift=0;   //(s: frames the rough time was found out by)
    int rough_gen=0;        //(its tries: Measurement::rough_gen)
    int rough_tries=0;
    //---- RTK (StreamConfig::base_feed): the rover's obs epochs kept a few
    //seconds, each solved when the base's at the same time comes
    RtkFilter rtk;
    //(static or kinematic as cfg.rtk says: gnss_receiver's --rtk, else by
    //--dynamics. Until 1 December this was set from the dynamics again here,
    //so --rtk static with --dynamics walk ran kinematic)
    rtk.settings=cfg.rtk;
    for(int j=0;j<3;j++)rtk.debug_wrong_hold[j]=cfg.rtk_debug_wrong_hold[j];
    struct RoverEp
    {
        RtkEpoch e;
        double approx[3]={0,0,0};
        long long sample=0;
        double gps_tow=NAN;   //(its true time, from its fix)
        int nsats=0;
        double hdop=NAN;
    };
    std::deque<RoverEp> rtk_rover;
    std::deque<RtkEpoch> rtk_base;
    int rtk_base_gen=0;      //(the base station's generation its epochs are from, BaseFeed::station)
    bool rtk_model_said=false;//(the base antenna's calibration said, and in RTK's settings)
    std::string rtk_model_note;
    RtkArcs rtk_arcs;//(each satellite's carrier phase arc, and its L1C's: rtk_l1c)
    rtk_arcs.gap=cfg.rtk_arc_gap;
    rtk_arcs.gap_cn0=cfg.rtk_arc_gap_cn0;
    double rtk_arcs_said_t=NAN;//(their causes, said at most every 10 minutes)
    long long rtk_arcs_said=0;
    auto rtk_arcs_line=[&]
    {
        const long long *g=rtk_arcs.again;
        long long n=0;
        for(int i=0;i<RtkArcs::N_why;i++)n+=g[i];
        return fmt("RTK arcs so far: %lld started, started again %lld times (missed one epoch %lld, missed more %lld (%lld of them back on a new channel), a new channel %lld, a new lock id %lld, "
                   "its half cycle known or not %lld, a loss of lock %lld); kept %lld times as their channels moved",
                   rtk_arcs.started,n,g[RtkArcs::Missed1],g[RtkArcs::Missed],rtk_arcs.missed_new,g[RtkArcs::Channel],g[RtkArcs::Lock],g[RtkArcs::Half],g[RtkArcs::Lli],rtk_arcs.moved)+
               ((rtk_arcs.gap>0)?fmt(", %lld times across epochs missed (not, back in time: a new channel %lld, a new lock id %lld, its half cycle %lld, a loss of lock %lld, "
                                    "weak before %lld, no fix held %lld)",rtk_arcs.bridged,rtk_arcs.refused[RtkArcs::GapChannel],rtk_arcs.refused[RtkArcs::GapLock],
                                    rtk_arcs.refused[RtkArcs::GapHalf],rtk_arcs.refused[RtkArcs::GapLli],rtk_arcs.refused[RtkArcs::GapWeak],rtk_arcs.refused[RtkArcs::GapUnheld]):std::string())+
               ((late_n>0)?fmt("; %lld times a new arc of its own at an epoch its channel lost its lock %.2g s after",rtk_arcs.late,(double)late_n/Fs):std::string());
    };
    RtkL1c rtk_l1c;
    ReceiverSnapshot::Rtk rtk_snap;
    rtk_snap.kinematic=rtk.settings.kinematic;
    rtk_snap.float_only=rtk.settings.float_only;
    rtk_snap.need=rtk.ratio_needed();
    rtk_snap.held_dd=0;
    //(when an epoch was last solved: the newest rover epoch's time then,
    //seconds of signal. They come once a second: none for over 2.5 s, the
    //positions given out are the last one's carried on)
    double rtk_solved_at=NAN;
    auto rtk_carried=[&](double now){return std::isfinite(rtk_solved_at)&&(now-rtk_solved_at>2.5);};
    std::vector<std::array<double,3>> rtk_fixed_x;//(the fixes, for the summary)
    int rtk_said=-1;
    double rtk_said_t=-1e9;
    bool rtk_far_said=false;    //(the distance guard's float only said)
    bool rtk_held_said=false;   //(kinematic: "held, you can move" said)
    double rtk_held_change=NAN; //(since when it's been otherwise)
    int rtk_bid=-1;             //(the base's station ID, for the NMEA)
    //(--rtk-known saved: the place the state's last long static hold was
    //at, to start from once the phases say it's still the antenna's; and
    //this run's, once a hold's lasted rtk_known_save_s, for the next (a
    //known place's hold counted from when the shadow agreed). A hold found
    //wrong takes it out)
    double rtk_known_since=NAN,rtk_known_lla[3]={NAN,NAN,NAN};
    bool rtk_known_gone=false;
    if(cfg.rtk_known_saved&&cfg.base_feed)
    {
        std::ifstream kf(cfg.state_dir.empty()?std::string():cfg.state_dir+"/rtk_known.txt");
        std::string key;
        double v[3];
        if((kf>>key>>v[0]>>v[1]>>v[2])&&(key=="position"))
        {
            lla_to_ecef(v[0],v[1],v[2],rtk.settings.known_pos[0],rtk.settings.known_pos[1],rtk.settings.known_pos[2]);
            say(fmt("RTK: the place saved held, %.9f %.9f %.3f m (ellipsoid), to start from once the phases say the antenna's still there",v[0],v[1],v[2]));
        }
        else say(fmt("RTK: no place saved held yet (%s/rtk_known.txt): one's kept once a static hold has lasted %.0f s",cfg.state_dir.c_str(),cfg.rtk_known_save_s));
    }
    //(the models for RTK: the rover's fixes'. Under nav_mutex)
    auto rtk_ps=[&](int week)
    {
        PvtSettings ps;
        ps.corrections=ss;
        ps.corrections.gps_week=week;
        ps.elevation_mask=cfg.elevation_mask;
        ps.iono_model=cfg.iono_model;
        ps.nequick=&nequick_delays;
        return ps;
    };
    //(the rover's epoch less the base's, s: a recorded base's by absolute
    //time, on the rover's clock (BaseFeed::align); a live one's by time of
    //week, as before)
    const bool base_abs=cfg.base_feed&&cfg.base_feed->recorded;
    auto rover_less_base=[base_abs](const RtkEpoch &r,const RtkEpoch &b)
    {
        return base_abs?((double)(r.week-b.week)*604800.0+(r.t-b.t)):std::remainder(r.t-b.t,604800.0);
    };
    auto rtk_process=[&]()
    {
        //(a recorded base on the rover's clock, at its first epoch)
        if(!rtk_rover.empty())
        {
            const RtkEpoch &r0=rtk_rover.front().e;
            const int k=cfg.base_feed->align((double)r0.week*604800.0+r0.t);
            if(k)say(fmt("RTK: the recorded base's times moved %+d week(s) to the rover's clock",k));
        }
        //(the base's epochs, kept from a minute before the rover's newest: a
        //recorded base's are all here from the start)
        for(const RtkEpoch &b:cfg.base_feed->take())rtk_base.push_back(b);
        if(!rtk_rover.empty())
        {
            const RtkEpoch &rn=rtk_rover.back().e;
            while(!rtk_base.empty()&&(rover_less_base(rn,rtk_base.front())>65))rtk_base.pop_front();
        }
        while(rtk_base.size()>500000)rtk_base.pop_front();
        double bx[3];
        int bid,bgen=0;
        std::string bname,bant;
        if(!cfg.base_feed->station(bx,bid,bname,bant,&bgen))
        {
            while(rtk_rover.size()>10)rtk_rover.pop_front();
            return;
        }
        //(the base changed station, or moved: its epochs from before, never
        //solved with this position, and RTK started again, what it held
        //with them: its fixes were relative to the last one)
        if(bgen!=rtk_base_gen)
        {
            rtk_base.erase(std::remove_if(rtk_base.begin(),rtk_base.end(),[bgen](const RtkEpoch &b){return b.gen!=bgen;}),rtk_base.end());
            rtk_base_gen=bgen;
            rtk.reset();
            say("warning: RTK: the base station changed (another station, or its position moved): RTK starts again");
        }
        //(the base antenna's calibration, BaseFeed::antenna_model: in from
        //the first epoch solved; another later (another station's antenna)
        //starts RTK again, the base's observations having changed under the
        //filter by the difference)
        {
            std::string note;
            const std::shared_ptr<const AntexEntry> am=cfg.base_feed->antenna_model(&note);
            if(am!=rtk.settings.base_antenna)
            {
                if(rtk_model_said)
                {
                    rtk.reset();
                    say("RTK: the base antenna's calibration changed: RTK starts again");
                }
                rtk.settings.base_antenna=am;
            }
            if(!rtk_model_said||(note!=rtk_model_note))
            {
                rtk_model_said=true;
                rtk_model_note=note;
                say("RTK base antenna "+(bant.empty()?std::string("(none named)"):bant)+": "+note);
            }
        }
        while(!rtk_rover.empty())
        {
            RoverEp &re=rtk_rover.front();
            //(the base's epoch at its time, by time of week; none if the
            //base has gone past it, or it's waited 5 s)
            const RtkEpoch *match=nullptr;
            bool past=false;
            for(const RtkEpoch &b:rtk_base)
            {
                const double d=rover_less_base(re.e,b);
                if(std::abs(d)<=0.5)
                {
                    match=&b;
                    break;
                }
                if(d<-0.5)past=true;
            }
            //(the compact radio link's base, every N s: no epoch at the
            //rover's time, the base's last one up to hold_s older, at once
            //if the base won't send one at this time, else once it's gone
            //past it or two more rover epochs have come. Off (0) for every
            //other base: as before)
            if(!match)
            {
                double hold_s=0;
                int hold_every=0;
                cfg.base_feed->hold(hold_s,hold_every);
                if(hold_s>0)
                {
                    const RtkEpoch *last=nullptr;
                    for(const RtkEpoch &b:rtk_base)
                    {
                        const double d=rover_less_base(re.e,b);
                        if((d>0.5)&&(d<=hold_s))last=&b;
                    }
                    const double tr=std::fmod(std::fmod(re.e.t,604800.0)+604800.0,604800.0);
                    const bool due=(hold_every<=1)||(std::fabs(std::remainder(tr,(double)hold_every))<=0.5);
                    if(last&&(past||!due||(rtk_rover.size()>2)))match=last;
                }
            }
            if(!match)
            {
                if(past||(rtk_rover.size()>8))
                {
                    rtk_rover.pop_front();
                    continue;
                }
                break;
            }
            RtkEpoch b=*match;
            b.week=re.e.week+(int)std::lround((re.e.t-b.t)/604800.0-std::remainder(re.e.t-b.t,604800.0)/604800.0);
            if(cfg.rtk_l1c)rtk_l1c.pick(re.e,b);
            RtkResult r;
            {
                std::lock_guard<std::mutex> lock(nav_mutex);
                r=rtk.update(re.e,b,bx,store,rtk_ps(re.e.week),re.approx);
            }
            if(cfg.rtk_l1c)rtk_l1c_used(rtk_l1c,re.e,rtk,r);
            const double tsig=(double)(re.sample-start_sample)/Fs;
            //(the distance guard: the base too far to fix against, float only;
            //for the snapshot, and said as it starts and ends)
            rtk_snap.base_km=r.base_km;
            rtk_snap.max_km=r.max_km;
            rtk_snap.resume_km=r.resume_km;
            rtk_snap.bands=r.bands;
            rtk_snap.too_far=r.too_far;
            if(r.too_far!=rtk_far_said)
            {
                say(rtk_far_words(r));
                rtk_far_said=r.too_far;
            }
            if(r.mode>=RtkResult::Dgnss)
            {
                double lla[3];
                ecef_to_lla(r.x[0],r.x[1],r.x[2],lla[0],lla[1],lla[2]);
                rtk_snap.mode=r.mode;
                rtk_snap.t=tsig;
                rtk_snap.age=r.age;
                rtk_snap.ratio=r.ratio;
                rtk_snap.need=rtk.ratio_needed();
                rtk_snap.still=r.still;
                rtk_snap.holding=r.holding;
                rtk_snap.held_dd=rtk.held_dd();
                rtk_snap.known_unchecked=r.holding&&rtk.known_unconfirmed();
                if(!r.holding)rtk_snap.held_since=NAN;
                else if(!std::isfinite(rtk_snap.held_since)||r.dropped_hold)rtk_snap.held_since=tsig;
                rtk_snap.solved=tsig;
                rtk_snap.carried=false;
                rtk_solved_at=(double)(rtk_rover.back().sample-start_sample)/Fs;
                rtk_snap.sats=r.n_sats;
                rtk_snap.dd=r.n_dd;
                rtk_snap.fixed_dd=r.n_fixed;
                //(display only: the best-ratio candidate a Float tried, and
                //why it didn't fix; fixed clears them. The LC29H path doesn't
                //set these, so its JSON doesn't change)
                rtk_snap.cand_na=r.cand_na;
                rtk_snap.cand_of=r.cand_of;
                rtk_snap.cand_coh=r.cand_coh;
                rtk_snap.cand_why=r.cand_why;
                rtk_snap.bie=r.bie?1:0;
                rtk_snap.lat=lla[0];
                rtk_snap.lon=lla[1];
                rtk_snap.height=lla[2];
                for(int j=0;j<3;j++)
                {
                    rtk_snap.enu[j]=r.enu[j];
                    rtk_snap.sigma_enu[j]=r.sigma_enu[j];
                }
                rtk_snap.baseline=r.baseline;
                rtk_snap.epochs++;
                if(r.mode==RtkResult::Fixed)
                {
                    rtk_snap.fixed++;
                    if(!std::isfinite(rtk_snap.first_fix))rtk_snap.first_fix=tsig;
                    if(rtk_fixed_x.size()<200000)rtk_fixed_x.push_back({r.x[0],r.x[1],r.x[2]});
                }
                else if(r.mode==RtkResult::Float)rtk_snap.floated++;
                ReceiverResult::RtkSol q;
                q.sample=re.sample;
                q.mode=r.mode;
                for(int j=0;j<3;j++)q.x[j]=r.x[j];
                q.ratio=r.ratio;
                q.dd=r.n_dd;
                if(!live||(result.rtk.size()<100000))result.rtk.push_back(q);
                //(its NMEA: the positions given out, carried on from it)
                rtk_bid=bid;
            }
            //(a held fix found wrong: the unheld shadow fixed elsewhere, check_n
            //times, or its float was elsewhere, check_float_n; or satellites
            //back were off whole cycles there, rejoin_alarm)
            if(r.rejoin_off)say(fmt("RTK: %d satellite%s back off whole cycles where the held fix puts it",r.rejoin_off,(r.rejoin_off==1)?"":"s"));
            if(r.dropped_hold&&r.by_rejoin)say("RTK: the fix held was wrong (satellites back were off whole cycles there): dropped, carrying on from a filter that holds nothing");
            else if(r.dropped_hold)say(r.by_float?"RTK: the fix held was wrong (a filter that holds nothing kept its float elsewhere): dropped, carrying on from that filter's":
                                             "RTK: the fix held was wrong (a filter that holds nothing kept fixing elsewhere): dropped, carrying on from that filter's");
            //(for the user: re-checking from a drop until something's held again)
            if(r.dropped_hold)rtk_snap.rechecking=true;
            else if(r.holding)rtk_snap.rechecking=false;
            rtk_snap.dropped=rtk.dropped_holds;
            if(cfg.rtk_known_saved)
            {
                if(r.dropped_hold)
                {
                    rtk_known_lla[0]=NAN;
                    rtk_known_gone=true;
                }
                //(a known place's hold only once the shadow's fixed with it:
                //never one on its own word)
                if((r.mode==RtkResult::Fixed)&&r.holding&&(!rtk.settings.kinematic||r.still)&&!r.dropped_hold&&!rtk.known_unconfirmed())
                {
                    if(!std::isfinite(rtk_known_since))rtk_known_since=tsig;
                    if(tsig-rtk_known_since>=cfg.rtk_known_save_s)
                    {
                        if(!std::isfinite(rtk_known_lla[0]))say(fmt("RTK: held still for %.0f s: its place kept for the next start (--rtk-known saved)",tsig-rtk_known_since));
                        ecef_to_lla(r.x[0],r.x[1],r.x[2],rtk_known_lla[0],rtk_known_lla[1],rtk_known_lla[2]);
                        rtk_known_gone=false;
                    }
                }
                else rtk_known_since=NAN;
            }
            //(said: the first float and fix, and a fix lost, at most once a minute)
            if((r.mode>=RtkResult::Dgnss)&&(r.mode!=rtk_said)&&((r.mode==RtkResult::Fixed)||(tsig-rtk_said_t>=60)))
            {
                if(r.mode==RtkResult::Fixed)say(fmt("RTK fixed: %d DD ambiguities, ratio %.1f, %.1f km from the base",r.n_fixed,r.ratio,r.baseline/1000)+
                                                 (std::isfinite(rtk_snap.first_fix)&&(rtk_snap.fixed==1)?fmt(" (the first fix, %.0f s in)",tsig):std::string()));
                else if(r.mode==RtkResult::Float)say(fmt("RTK float: %d DD, the base's epoch %.1f s old",r.n_dd,r.age)+
                                                     (r.too_far?fmt(" (float only: the base %.1f km away, limit %g km)",r.base_km,r.max_km):std::string()));
                else if(r.mode==RtkResult::Dgnss)say("RTK: code only (DGNSS)");
                rtk_said=r.mode;
                rtk_said_t=tsig;
            }
            //(kinematic: when its fix is held, the antenna can move; said when
            //that's been so for 3 s, and when it's stopped being for 3 s:
            //stand still again; not when the base is too far to fix at all)
            if(rtk.settings.kinematic&&(r.holding!=rtk_held_said))
            {
                if(!std::isfinite(rtk_held_change))rtk_held_change=tsig;
                if(tsig-rtk_held_change>=3)
                {
                    if(r.holding)say("RTK kinematic: fixed and held, the antenna can move now (keep the sky in view)");
                    else if(r.too_far)say("RTK kinematic: the fix isn't held any more: the base is too far to fix against (float only)");
                    else say("RTK kinematic: the fix isn't held any more: stand still for it to fix again");
                    rtk_held_said=r.holding;
                    rtk_held_change=NAN;
                }
            }
            else rtk_held_change=NAN;
            rtk_rover.pop_front();
        }
    };
    //(a snapshot's fix: the last one's)
    auto fill_fix=[&](ReceiverSnapshot &sn)
    {
        sn.fix=true;
        sn.lat=last_lla[0];
        sn.lon=last_lla[1];
        sn.height=last_lla[2];
        sn.height_msl=last_lla[2]-geoid_height_egm96(last_lla[0],last_lla[1]);
        sn.hdop=last_sol.hdop;
        sn.vdop=last_sol.vdop;
        sn.clock_bias=last_sol.x[3];
        sn.clock_drift=last_sol.clock_drift;
        sn.sbas_prn=last_sol.sbas;
        for(int j=0;j<3;j++)sn.vel_enu[j]=last_venu[j];
        if(cfg.kalman&&!cfg.graphic)
        {
            sn.sigma_enu[0]=nav.sigma_east;
            sn.sigma_enu[1]=nav.sigma_north;
            sn.sigma_enu[2]=nav.sigma_up;
        }
        for(const SatId &x:last_sol.sats)
        {
            if(x.qzss())sn.used_qzss++;
            else if(x.system==System::GPS)sn.used_gps++;
            else if(x.system==System::Galileo)sn.used_galileo++;
            else sn.used_beidou++;
        }
    };
    //---- the positions given out (StreamConfig::fix_rate): at each epoch on
    //the receiver clock's whole 1/fix_rate s with a fix. RTK's if there's a
    //solution within carry_max s: the last one's (the base's come a second
    //or so late), its position carried on to now by the rover's carrier
    //phase (kinematic and moving); else the fix's. The NMEA, on_fix, and the
    //snapshots' RTK position. Until 2 December the NMEA was the fixes' once
    //a second, and RTK's when its epoch was solved, a second or so late
    long long out_slot=-1;
    //(once RTK has solved an epoch: the positions given out, RTK's and the
    //fix's, and how often they went from one to the other, for the log)
    long long out_rtk=0,out_fix=0,out_changes=0;
    int out_was=-1;
    auto give_out=[&](long long E,double t_rx,const std::vector<ObsValue> &obs,const std::vector<Chan*> &obs_k)
    {
        //(the first epoch with a fix in each 1/fix_rate s of the receiver's
        //clock: on the whole 1/fix_rate s when epoch_interval divides it)
        if(!have_fix||(last_sol.sample!=E)||!(cfg.fix_rate>0))return;
        const long long slot=(long long)std::floor(t_rx*cfg.fix_rate+1e-6);
        if(slot==out_slot)return;
        out_slot=slot;
        const double tsig=(double)(E-start_sample)/Fs;
        RtkResult rr;
        bool use_rtk=false;
        if(cfg.base_feed)
        {
            //(this epoch's carrier phases, in the arcs the last RTK epochs had)
            RtkEpoch fe;
            fe.week=ss.gps_week;
            fe.t=t_rx;
            for(size_t i=0;i<obs.size();i++)
            {
                const ObsValue &o=obs[i];
                const Chan &k=*obs_k[i];
                if((o.l1c&&!cfg.rtk_l1c)||!std::isfinite(o.C))continue;
                RtkObs x;
                x.sat=o.sat;
                x.C=o.C;
                x.L=o.L;
                x.S=o.S;
                x.D=o.D;
                x.half=(o.lli&2)!=0;
                x.l1c=o.l1c;
                x.arc=rtk_arcs.carry(o.sat,o.l1c,k.serial,k.last_lock,x.half,(k.rtk_lli&1)!=0);
                fe.obs.push_back(x);
            }
            if(cfg.rtk_l1c)rtk_l1c.carry(fe);
            {
                std::lock_guard<std::mutex> lock(nav_mutex);
                use_rtk=rtk.carry(fe,store,rtk_ps(fe.week),rr);
            }
            if(use_rtk)
            {
                ecef_to_lla(rr.x[0],rr.x[1],rr.x[2],rtk_snap.lat,rtk_snap.lon,rtk_snap.height);
                for(int j=0;j<3;j++)rtk_snap.enu[j]=rr.enu[j];
                rtk_snap.baseline=rr.baseline;
                rtk_snap.t=tsig;
                rtk_snap.age=rr.age;
            }
            rtk_snap.current=use_rtk;
            if(rtk_snap.epochs>0)
            {
                (use_rtk?out_rtk:out_fix)++;
                if((out_was>=0)&&(out_was!=(int)use_rtk))out_changes++;
                out_was=(int)use_rtk;
            }
            rtk_snap.carried=use_rtk&&rtk_carried(tsig);
        }
        if(cfg.on_fix)
        {
            ReceiverSnapshot fx;
            fx.t=tsig;
            fx.gps_week=ss.gps_week;
            fx.gps_tow=last_sol.gps_tow;
            if(std::isfinite(fx.gps_tow)&&(fx.gps_tow>=604800))
            {
                fx.gps_tow-=604800;
                fx.gps_week++;
            }
            fx.leap_seconds=store.gps_utc.valid?store.gps_utc.leap_at(fx.gps_week,std::isfinite(fx.gps_tow)?fx.gps_tow:0.0):cfg.leap_seconds;
            fill_fix(fx);
            if(cfg.base_feed)
            {
                fx.rtk=rtk_snap;
                fx.rtk.on=true;
                //(not given out now: its age now, not its epoch's, so a
                //client doesn't take the last one for where it is)
                if(!use_rtk&&std::isfinite(fx.rtk.t))fx.rtk.age+=tsig-fx.rtk.t;
                fx.rtk.datum=cfg.base_feed->datum();
            }
            cfg.on_fix(fx);
        }
        if(use_rtk)
        {
            double lla[3];
            ecef_to_lla(rr.x[0],rr.x[1],rr.x[2],lla[0],lla[1],lla[2]);
            const char m=(rr.mode==RtkResult::Fixed)?'R':((rr.mode==RtkResult::Float)?'F':'D');
            write_nmea(last_sol.gps_tow,lla,last_venu,rr.n_sats,last_sol.hdop,rr.mode,rr.age,rtk_bid,m,E,&rr,rr.sigma_enu,rr.cov_en);
        }
        else
        {
            //(the navigation filter's sigmas; least squares and GRAPHIC have none)
            const double nav_sigma[3]={nav.sigma_east,nav.sigma_north,nav.sigma_up};
            write_nmea(last_sol.gps_tow,last_lla,last_venu,(int)last_sol.sats.size(),last_sol.hdop,last_sol.sbas?2:1,NAN,-1,'A',E,nullptr,
                       (cfg.kalman&&!cfg.graphic)?nav_sigma:nullptr,nav.cov_en);
        }
    };
    //---- StreamConfig::rtk_late: RTK's epochs and the obs file's kept that
    //long, each satellite's channel watched meanwhile. One whose lock id
    //changes in that time, that stops measuring or is let go, lost its lock
    //just after the epoch, and the loop's phase there was on noise: a loss
    //of lock at the epoch, a new arc. (The on_obs epochs, an RTCM base's, go
    //as they come)
    struct LateEp
    {
        long long E=0;
        std::vector<long long> serial;//(each observation's channel, its lock id then, and lost)
        std::vector<int> lock;
        std::vector<char> lost;
        bool rtk=false;       //(RTK's epoch, and where each observation is in it: -1 not)
        RoverEp re;
        std::vector<int> at;
        bool file=false;      //(the obs file's)
        int week=0;
        double t_rx=0;
        std::vector<ObsValue> obs;
    };
    std::deque<LateEp> late_eps;
    long long late_lost=0;
    auto late_ep=[&](long long E,const std::vector<Chan*> &obs_k)->LateEp&
    {
        if(late_eps.empty()||(late_eps.back().E!=E))
        {
            LateEp l;
            l.E=E;
            for(const Chan *k:obs_k)
            {
                l.serial.push_back(k->serial);
                l.lock.push_back(k->last_lock);
            }
            l.lost.assign(obs_k.size(),0);
            late_eps.push_back(std::move(l));
        }
        return late_eps.back();
    };
    //(before each epoch E, the measurements in to just past it: the epochs
    //late_n before it used. end: the input's ended, all of them)
    auto late_step=[&](long long E,bool end)
    {
        if(late_eps.empty())return;
        std::map<long long,const Chan*> by_serial;
        for(const Chan &k:chans)if(!k.removed)by_serial[k.serial]=&k;
        for(const Chan &k:l1c_chans)if(!k.removed)by_serial[k.serial]=&k;
        auto due=[&](const LateEp &l){return end||(E-l.E>=late_n);};
        for(auto l=late_eps.begin();l!=late_eps.end();++l)for(size_t i=0;i<l->lost.size();i++)
        {
            if(l->lost[i])continue;
            auto it=by_serial.find(l->serial[i]);
            if(it==by_serial.end())
            {
                l->lost[i]=1;
                continue;
            }
            const Chan &k=*it->second;
            for(const Measurement &m:k.recent)if((m.sample>l->E)&&(m.sample<=l->E+late_n)&&(m.lock_id!=l->lock[i]))l->lost[i]=1;
            if(due(*l)&&!end&&(k.recent.empty()||(k.recent.back().sample<l->E+late_n)))
            {
                l->lost[i]=1;
                //(and its later epochs waiting, in that lock still: over an
                //epoch interval late, one that measures again in the same
                //lock would have them go on in the arc it lost)
                for(auto q=l+1;q!=late_eps.end();++q)for(size_t j=0;j<q->serial.size();j++)
                    if((q->serial[j]==l->serial[i])&&(q->lock[j]==l->lock[i]))q->lost[j]=1;
            }
        }
        while(!late_eps.empty()&&due(late_eps.front()))
        {
            LateEp &l=late_eps.front();
            for(size_t i=0;i<l.lost.size();i++)
            {
                if(!l.lost[i])continue;
                late_lost++;
                if(l.file)l.obs[i].lli|=1;
                if(l.rtk&&(l.at[i]>=0))
                {
                    RtkObs &x=l.re.e.obs[l.at[i]];
                    x.arc=rtk_arcs.lose(x.sat,x.l1c,x.arc);
                }
            }
            if(l.file&&obs_writer.is_open())obs_writer.write_epoch(l.week,l.t_rx,l.obs);
            if(l.rtk)
            {
                rtk_rover.push_back(l.re);
                while(rtk_rover.size()>10)rtk_rover.pop_front();
                rtk_process();
            }
            late_eps.pop_front();
        }
    };
    auto do_epoch=[&](long long E)
    {
        struct One
        {
            Chan *k;
            Measurement m;
        };
        std::vector<One> ms;
        //(BeiDou before the first fix: the rough time of the start, carried
        //on, less BDT's 14 s and about the signal's 75 ms, to put each
        //channel's secondary code in its frame. Before anything has a
        //measurement, so before the return below)
        if(!clock_set&&cfg.rough_time&&!rough_failed&&(approx_tow>=0))
        {
            double t=approx_tow+rough_shift+(double)(E-start_sample)/Fs-system_time_offset(System::BeiDou)-0.075;
            t=std::fmod(std::fmod(t,604800.0)+604800.0,604800.0);
            for(Chan &k:chans)if(!k.removed&&(k.ch->sat().system==System::BeiDou)&&!k.ch->has_time())k.ch->set_rough_time(t,E,rough_gen);
        }
        //(only measurements whose code has been checked and has settled: see
        //ChannelSettings::settle_s and the Galileo side peak check)
        for(Chan &k:chans)
        {
            if(k.removed)continue;
            Measurement m;
            if(interpolate(k,E,m)&&m.usable)ms.push_back({&k,m});
        }
        //(and the L1C channels', after them: a satellite can have two
        //measurements, of which one goes into the fix, see below)
        for(Chan &k:l1c_chans)
        {
            if(k.removed)continue;
            Measurement m;
            if(interpolate(k,E,m)&&m.usable)ms.push_back({&k,m});
        }
        if(ms.empty())return;
        double t_rx;
        if(clock_set)t_rx=t_rx_of(E);
        else
        {
            double mx=-1;
            for(const One &o:ms)mx=std::max(mx,o.m.tsv+system_time_offset(o.k->ch->sat().system));
            t_rx=mx+0.075;
        }
        //the end of the week: the time of week goes back round to 0 (and the
        //receiver clock with it) and the week moves on. Before the clock is
        //set the time comes from the transmission times (BeiDou's are 14 s
        //behind, so theirs can be past 604800), which go round by themselves
        if(t_rx>=604800)
        {
            t_rx-=604800;
            if(clock_set)clock_t0-=604800;
        }
        {
            std::lock_guard<std::mutex> lock(nav_mutex);
            //(and back, if the clock is set again across the end of the week)
            const int step=(week_ref_tow<0)?0:((t_rx<week_ref_tow-302400)?1:((t_rx>week_ref_tow+302400)?-1:0));
            if((step!=0)&&(ss.gps_week>0))
            {
                ss.gps_week+=step;
                result.gps_week=ss.gps_week;
                say(fmt((step>0)?"GPS week %d (the week rolled over)":"GPS week %d (the clock was set back across the end of the week)",ss.gps_week));
            }
            week_ref_tow=t_rx;
        }

        //code minus carrier: what every satellite has in common. If the SDR's
        //LO isn't exactly where its sample clock puts it (a few Hz from a
        //synthesizer's rounding), the carrier is measured against a slightly
        //different clock than the code and code minus carrier grows at the
        //same rate on every satellite (0.19 m/s a Hz). The carrier smoothing,
        //the Dopplers and L1C/D1C have it taken out. The rate is the median
        //of each satellite's straight line fit over its lock. The fits are
        //against the sample clock rather than t_rx, which is a guess until
        //the first fix: so they start as soon as there are transmission
        //times, and the carrier smoothing has the rate long before a cold
        //start's first fix (30 s or more, by when the smoothed pseudoranges
        //would be many metres out, and by different amounts as they started
        //at different times)
        {
            const double lambda=SPEED_OF_LIGHT/1575.42e6;
            if(cmc_E0<0)
            {
                cmc_tow0=t_rx;
                cmc_E0=E;
            }
            const double ts=cmc_tow0+(double)(E-cmc_E0)/Fs;
            std::vector<double> slopes;
            for(size_t i=0;i<ms.size();i++)
            {
                Chan &k=*ms[i].k;
                const Measurement &m=ms[i].m;
                if(!std::isfinite(m.carrier))continue;
                double dt=ts-(m.tsv+system_time_offset(k.ch->sat().system));
                if(dt<-302400)dt+=604800;
                else if(dt>302400)dt-=604800;
                const double y=SPEED_OF_LIGHT*dt-lambda*m.carrier;
                const double t=(double)E/Fs;
                if((k.cmc_lock!=m.lock_id)||(k.cmc_half!=m.half_cycle)||(k.cmc_sample<0)||((E-k.cmc_sample)>(long long)(1.5*epoch_step))||(k.cmc_n==0))
                {
                    k.cmc_n=0;
                    k.cmc_st=k.cmc_sy=k.cmc_stt=k.cmc_sty=0;
                    k.cmc_t0=t;
                    k.cmc_y0=y;
                }
                k.cmc_lock=m.lock_id;
                k.cmc_half=m.half_cycle;
                k.cmc_sample=E;
                const double tt=t-k.cmc_t0,yy=y-k.cmc_y0;
                k.cmc_n++;
                k.cmc_st+=tt;
                k.cmc_sy+=yy;
                k.cmc_stt+=tt*tt;
                k.cmc_sty+=tt*yy;
                const double span=tt;
                const double den=k.cmc_n*k.cmc_stt-k.cmc_st*k.cmc_st;
                if((k.cmc_n>=20)&&(span>=3)&&(den>0))slopes.push_back((k.cmc_n*k.cmc_sty-k.cmc_st*k.cmc_sy)/den);
            }
            if(slopes.size()>=3)
            {
                cmc_rate=octave_median(slopes);
                cmc_slopes=(int)slopes.size();
                if(!said_cmc&&(std::abs(cmc_rate)>0.05)&&((E-start_sample)/Fs>15))
                {
                    say(fmt("code minus carrier grows %.2f m/s on every satellite: the SDR's LO is %.1f Hz from where its sample clock puts it. Taken out of the carrier smoothing, the Dopplers and the obs file's L1C and D1C",cmc_rate,cmc_rate/lambda));
                    said_cmc=true;
                }
                //(and, when the input asks, out of the carrier the code is
                //aided from: the LO moves every carrier and not the codes)
                if(cfg.lo_to_code_aiding)
                {
                    //(an LO d Hz high takes d off every carrier's Doppler, not
                    //the codes': code minus carrier grows at -d*lambda, and the
                    //code is aided from the carrier less cmc_rate/lambda)
                    code_lo_hz=cmc_rate/lambda;
                    for(Chan &c:chans)if(!c.removed)c.ch->set_code_lo_hz(code_lo_hz);
                    for(Chan &c:l1c_chans)if(!c.removed)c.ch->set_code_lo_hz(code_lo_hz);
                    for(SbasChan &s:sbas_chans)if(!s.removed)s.ch->set_code_lo_hz(code_lo_hz);
                }
            }
            if(clock_set)
            {
                if(carrier_fix_sample>=0)carrier_fix+=cmc_rate/lambda*(double)(E-carrier_fix_sample)/Fs;
                carrier_fix_sample=E;
            }
        }

        //SBAS messages to corrections once the receiver clock is set (they're
        //timed by it), and the SBAS satellite whose corrections cover the
        //most satellites in view
        const SbasCorrections *sbas=nullptr;
        if(sbas_on&&clock_set&&(ss.gps_week>0))
        {
            std::vector<SbasMsg> msgs;
            {
                std::lock_guard<std::mutex> lock(sbas_mutex);
                msgs.swap(sbas_msgs);
            }
            for(const SbasMsg &m:msgs)
            {
                auto it=sbas_corr.find(m.prn);
                if(it==sbas_corr.end())it=sbas_corr.emplace(m.prn,SbasCorrections(m.prn)).first;
                const double tm=(double)ss.gps_week*604800.0+t_rx_of(m.end_sample);
                it->second.add(m.bits,tm);
                //(--sbas-log: each as EMS, for gnss_postproc --sbas)
                if(sbas_log)fprintf(sbas_log.get(),"%s\n",sbas_ems_line(m.prn,tm,m.bits).c_str());
            }
            if(sbas_log&&!msgs.empty())fflush(sbas_log.get());
            //(how many of the GPS satellites measured it can correct, and 2
            //more if its grid covers the receiver: one whose service area
            //the receiver isn't in, WAAS from New Zealand, corrects the odd
            //satellite North America sees too and has no grid here. It's
            //used with 4 or more, and kept down to 3, so it doesn't come and
            //go: each time the navigation filter lets go of the position)
            double rlat=NAN,rlon=NAN,rh;
            if(have_approx)ecef_to_lla(approx_xyz[0],approx_xyz[1],approx_xyz[2],rlat,rlon,rh);
            int best_prn=0;
            {
                //(the receiver should be in its service area: its grid covers
                //it, or it corrects 6 or more satellites in view, or it was
                //asked for: MSAS, Japan's, on QZS-7 (PRN 139) is seen from New
                //Zealand too, as is WAAS)
                std::lock_guard<std::mutex> lock(nav_mutex);
                std::vector<SatId> gps;
                for(const One &o:ms)if(!o.k->l1c)gps.push_back(o.k->ch->sat());
                best_prn=sbas_choose(sbas_corr,gps,store,ss.gps_week,t_rx,rlat,rlon,sbas_using,sbas_wanted,!sbas_allowed.empty());
            }
            if(best_prn)sbas=&sbas_corr.at(best_prn);
            //(StreamConfig::sbas_service_area: one whose own grid's mask is
            //whole and leaves this position out, with a grid now, is where
            //sbas_choose never picks it, so its channel goes. Only from this
            //run's own fix, never the one in use or picked, nor with SBASs
            //asked for)
            if(cfg.sbas_service_area&&sbas_allowed.empty()&&have_fix&&std::isfinite(rlat)&&std::isfinite(rlon))
            {
                const double t_gps=(double)ss.gps_week*604800.0+t_rx;
                const double t_run=(double)std::max(0LL,processed-start_sample)/Fs;
                for(SbasChan &k:sbas_chans)
                {
                    if(k.removed)continue;
                    const int prn=k.ch->prn();
                    if((prn==best_prn)||(prn==sbas_using))continue;
                    const auto c=sbas_corr.find(prn);
                    if(c==sbas_corr.end())continue;
                    double since=-INFINITY;
                    const auto si=sbas_mask_since.find(prn);
                    if(si!=sbas_mask_since.end())
                    {
                        if(std::isnan(si->second))si->second=t_gps;
                        since=si->second;
                    }
                    if((c->second.grid_covers(rlat,rlon,since)!=0)||(c->second.grid_points(t_gps)<=0))continue;
                    k.removed=true;
                    sbas_holds[prn]+=k.ch->status().holds;
                    sbas_out_at[prn]=t_run;
                    const std::string name=sbas_system_name(prn);
                    say(fmt("SBAS satellite S%d",prn)+(name.empty()?std::string():" ("+name+")")+
                        ": its own grid leaves this position out of its service area, so its corrections can't be used here: no longer tracked (looked at again in 30 minutes)");
                }
            }
        }

        //the ionosphere model's rate of change on each satellite (m/s), once
        //the position is known, for the carrier smoothing (smoothing.h: else
        //the smoothed pseudoranges lag by twice the rate times the smoothing
        //time)
        std::map<SatId,double> iono_rate;
        if(cfg.smoothing_iono&&(hatch_epochs>1)&&have_approx&&(ss.gps_week>0))
        {
            std::vector<PvtObs> all;
            std::set<SatId> in;
            for(const One &o:ms)
            {
                PvtObs p;
                p.sat=o.k->ch->sat();
                p.tsv=o.m.tsv;
                if(in.insert(p.sat).second)all.push_back(p);
            }
            std::lock_guard<std::mutex> lock(nav_mutex);
            PvtSettings ps;
            ps.corrections=ss;
            ps.iono_model=cfg.iono_model;
            ps.cn0_deficit=cfg.cn0_deficit;
            ps.nequick=&nequick_delays;
            ps.sbas=sbas;
            std::vector<PvtSat> sv=pvt_satellites(all,t_rx,store,ps);
            bool di=false;
            pvt_corrections(sv,approx_xyz,store,ps,di);
            for(const PvtSat &s:sv)iono_rate[s.sat]=s.iono_rate;
        }

        //carrier smoothed transmission times for the position. The
        //smoothed pseudorange is moved on by the change in carrier phase
        //(lambda*dL = dC but for twice the change in the ionosphere, which
        //the model's rate stands in for) and by any jump of the receiver
        //clock against the sample clock (it's a guess until the first fix and
        //is set again then)
        std::vector<double> tsv_smoothed(ms.size());
        for(size_t i=0;i<ms.size();i++)
        {
            Chan &k=*ms[i].k;
            const Measurement &m=ms[i].m;
            double dt=t_rx-(m.tsv+system_time_offset(k.ch->sat().system));
            if(dt<-302400)dt+=604800;
            else if(dt>302400)dt-=604800;
            const double C=SPEED_OF_LIGHT*dt;
            auto ir=iono_rate.find(k.ch->sat());
            const double rate=(ir!=iono_rate.end())?ir->second:0.0;
            const double Cs=k.hatch.update(C,m.carrier,m.lock_id,m.half_cycle,t_rx,E,Fs,hatch_epochs,(long long)(1.5*epoch_step),
                                           cmc_rate,rate,10,cfg.smoothing_shift_m,(cfg.smoothing_shift_m>0)?5:0);
            if(cfg.multipath_window>0)k.mp.update(C,m.carrier,m.lock_id,m.half_cycle,(double)E/Fs,hatch_epochs,1.5*epoch_step/Fs,cmc_rate,rate,cfg.multipath_window);
            double t=t_rx-Cs/SPEED_OF_LIGHT-system_time_offset(k.ch->sat().system);
            if(t<0)t+=604800;
            else if(t>=604800)t-=604800;
            tsv_smoothed[i]=t;
        }

        //Doppler: the slope at the epoch of a quadratic through the carrier
        //phase from 0.1 s before it to the blocks after it (the epoch waits
        //for them). Much less noisy than the NCO's frequency (used if there
        //isn't enough phase), and with no lag when the receiver accelerates,
        //which a difference over the last 0.1 s would have
        //(the Doppler is the slope of a quadratic through the carrier phase
        //over the last dopp_window s: 0.1 s followed a car's acceleration,
        //and a static antenna's over 0.5 s is a fifth of the noise: 1 s
        //carrier phase changes were out from the Dopplers by 0.4 cycles 1
        //time in 100 on the mini PC)
        const double dopp_window=(cfg.dynamics=="static")?0.5:0.1;
        std::vector<double> dopp(ms.size()),dopp_sigma(ms.size());
        for(size_t i=0;i<ms.size();i++)
        {
            Chan &k=*ms[i].k;
            const Measurement &m=ms[i].m;
            dopp[i]=m.doppler;
            dopp_sigma[i]=2;
            double N[3][3]={{0}},b[3]={0};
            int n=0;
            double t0=-1,t1=1;
            //(the carrier phases less the first's: they're 1e8 cycles, and the
            //fit's sums lost the Doppler's last digits, 1e-4 Hz, to rounding)
            double ref=NAN;
            for(const auto &h:k.phase_hist)
            {
                if(h.second.second!=2*m.lock_id+(m.half_cycle?1:0))continue;
                const double tau=(double)(h.first-E)/Fs;
                if((tau<-dopp_window)||(tau>0.045))continue;
                if(!std::isfinite(ref))ref=h.second.first;
                const double f[3]={1,tau,tau*tau};
                for(int a=0;a<3;a++)
                {
                    b[a]+=f[a]*(h.second.first-ref);
                    for(int c=0;c<3;c++)N[a][c]+=f[a]*f[c];
                }
                n++;
                t0=std::max(t0,tau);
                t1=std::min(t1,tau);
            }
            if((n>=5)&&(t0-t1>0.06))
            {
                //(the common code minus carrier rate is taken out below)
                //solve N c = b (3x3, Cramer)
                auto det3=[](double M[3][3]){return M[0][0]*(M[1][1]*M[2][2]-M[1][2]*M[2][1])-M[0][1]*(M[1][0]*M[2][2]-M[1][2]*M[2][0])+M[0][2]*(M[1][0]*M[2][1]-M[1][1]*M[2][0]);};
                double D=det3(N);
                if(std::abs(D)>1e-30)
                {
                    double M1[3][3];
                    for(int a=0;a<3;a++)for(int c=0;c<3;c++)M1[a][c]=(c==1)?b[a]:N[a][c];
                    dopp[i]=-det3(M1)/D;
                    dopp_sigma[i]=0.1;
                }
            }
            dopp[i]-=cmc_rate/(SPEED_OF_LIGHT/1575.42e6);
        }

        //L1C: a satellite tracked on both its C/A and its L1C has its range
        //from its L1C (the pilot's: no half cycle, a sharper code) once its
        //L1C channel has had usable measurements at every epoch for 10 s and
        //its range can be matched to C/A's, else from its C/A (and straight
        //back to it when its L1C isn't usable). The solvers are C/A's: an
        //LNAV clock with TGD, the receiver's clock on C/A. So L1C's range is
        //matched, in this order, by
        //  its CNAV-2's ISC_L1CP (IS-GPS-800J 3.5.3.9.1: L1CP's clock is
        //  t_SV-TGD+ISC_L1CP, as C/A's is t_SV-TGD+ISC_L1CA, which LNAV
        //  leaves out) less the receiver's L1C delay against C/A, b
        //  its own L1C less C/A, over 20 s of both (for GPS III satellites
        //  whose CNAV-2 doesn't give the ISCs: L1C then has C/A's level)
        //  its offset from the state, and b
        //b is the median, over satellites tracked on both for 20 s whose
        //CNAV-2 gives their ISCs, of L1C less C/A + c*(ISC_L1CP-ISC_L1CA)
        //(QZSS's ISC_L1CA is 0: its TGD is L1C/A's, IS-QZSS-PNT-006 Table
        //4.2.2-11). A satellite with L1C alone (QZS-1R) is used once there's
        //a b. Changing signal starts a new carrier arc (another channel)
        std::vector<char> use(ms.size(),1);
        std::vector<double> l1c_shift(ms.size(),0.0);//(s added to an L1C one's transmission times)
        std::map<SatId,size_t> ca_of,l1c_of;
        if(!l1c_chans.empty())
        {
            for(size_t i=0;i<ms.size();i++)
            {
                (ms[i].k->l1c?l1c_of:ca_of)[ms[i].k->ch->sat()]=i;
                if(ms[i].k->l1c)use[i]=0;
            }
            const double ts=(double)(E-start_sample)/Fs;
            for(const auto &kv:l1c_of)
            {
                const SatId id=kv.first;
                Chan &kl=*ms[kv.second].k;
                const Measurement &ml=ms[kv.second].m;
                //(usable at every epoch since l1c_since, on its pilot, in this lock)
                if((kl.l1c_lock!=ml.lock_id)||!ml.half_cycle||(kl.l1c_last<0)||((E-kl.l1c_last)>(long long)(1.5*epoch_step)))kl.l1c_since=E;
                kl.l1c_lock=ml.lock_id;
                kl.l1c_last=E;
                auto ca=ca_of.find(id);
                if(ca==ca_of.end())continue;
                const Measurement &mc=ms[ca->second].m;
                double dt=mc.tsv-ml.tsv;
                if(dt<-302400)dt+=604800;
                else if(dt>302400)dt-=604800;
                const double d=SPEED_OF_LIGHT*dt;
                if(!l1c_match.pair(id,d,ts,std::isfinite(mc.cn0)&&std::isfinite(ml.cn0)&&(std::min(mc.cn0,ml.cn0)>=cfg.cn0_mask)))
                {
                    if((l1c_match.far_for(id,ts)>=5)&&l1c_far_said.insert(id).second)
                        say(id.str()+fmt("'s L1C code is %.0f m from its C/A's (L1C on a side peak of its code, or one of them on another satellite's): its L1C isn't used while it is",d));
                    kl.l1c_since=E;
                }
            }
            //b
            {
                std::lock_guard<std::mutex> lock(nav_mutex);
                l1c_match.update(store,ss.gps_week,t_rx);
            }
            const double b_now=l1c_match.b_run;
            if(std::isfinite(b_now)&&(!std::isfinite(l1c_b_said)||(std::abs(b_now-l1c_b_said)>0.25)))
            {
                say(fmt("the receiver delays L1C %.2f m against C/A (from %d satellite",b_now,l1c_match.b_sats)+((l1c_match.b_sats>1)?"s":"")+" tracked on both, with their CNAV-2's ISCs)"+
                    (std::isfinite(l1c_match.b_state)&&!std::isfinite(l1c_b_said)?fmt("; the state had %.2f m",l1c_match.b_state):std::string()));
                l1c_b_said=b_now;
            }
        }

        //position: least squares until the receiver clock is set, then the
        //navigation filter (which starts from a least squares fix)
        PvtResult pr;
        if(ms.size()>=4)
        {
            //the C/N0 mask: in from cn0_mask, out below cn0_mask-cn0_hysteresis
            for(const One &o:ms)if(std::isfinite(o.m.cn0))o.k->cn0_in=o.m.cn0>=(o.k->cn0_in?cfg.cn0_mask-cfg.cn0_hysteresis:cfg.cn0_mask);
            //(each satellite's signal, as above)
            if(!l1c_of.empty())
            {
                for(const auto &kv:l1c_of)
                {
                    const SatId id=kv.first;
                    const size_t il=kv.second;
                    const Chan &kl=*ms[il].k;
                    if(!kl.cn0_in||((double)(E-kl.l1c_since)/Fs<10))continue;
                    const auto ca=ca_of.find(id);
                    L1cMatch::Shift sh;
                    {
                        std::lock_guard<std::mutex> lock(nav_mutex);
                        sh=l1c_match.shift(id,store,ss.gps_week,t_rx);
                    }
                    if(sh.unhealthy)
                    {
                        if(l1c_sick_said.insert(id).second)say(id.str()+"'s CNAV-2 says its L1C is unhealthy: "+((ca==ca_of.end())?"not used":"its C/A is used"));
                        continue;
                    }
                    if(std::isfinite(sh.isc_out)&&l1c_isc_bad_said.insert(id).second)
                        say(id.str()+fmt("'s L1C less C/A is %.2f m from what its CNAV-2's ISCs and the receiver's L1C delay make it: its own L1C less C/A is used",sh.isc_out));
                    if(!std::isfinite(sh.m))continue;
                    use[il]=1;
                    if(ca!=ca_of.end())use[ca->second]=0;
                    l1c_shift[il]=-sh.m/SPEED_OF_LIGHT;
                    if(l1c_in_said.insert(id).second)say(id.str()+" in the fixes on its L1C"+((ca==ca_of.end())?" (it has no C/A)":"")+": matched to C/A by "+sh.how);
                }
            }
            std::vector<PvtObs> po;
            std::vector<bool> rough_of;
            for(size_t i=0;i<ms.size();i++)
            {
                const One &o=ms[i];
                Chan &k=*o.k;
                if(!use[i]||!k.cn0_in)continue;
                //(the systems the positions are from: --fix-systems)
                const System sy=k.ch->sat().system;
                if(!((sy==System::GPS)?cfg.fix_gps:((sy==System::Galileo)?cfg.fix_galileo:cfg.fix_beidou)))continue;
                //(before the first fix: a BeiDou time from the rough time, and
                //only from its latest try; ones already made from an earlier
                //try, a frame out, are dropped)
                const bool rough=!clock_set&&(o.m.rough_gen>=0);
                if(rough&&(o.m.rough_gen!=rough_gen))continue;
                rough_of.push_back(rough);
                //(an L1C one's transmission times matched to C/A's)
                auto week_wrap=[](double t){return (t>=604800)?t-604800:((t<0)?t+604800:t);};
                PvtObs p;
                p.sat=k.ch->sat();
                p.tsv=week_wrap(tsv_smoothed[i]+l1c_shift[i]);
                p.cn0=o.m.cn0;
                p.doppler=dopp[i];
                p.doppler_sigma=dopp_sigma[i];
                //the elevation mask, likewise
                p.elevation_mask=k.el_in?cfg.elevation_mask-cfg.elevation_hysteresis:cfg.elevation_mask;
                //the raw code and the carrier phase (for graphic.h)
                p.tsv_raw=week_wrap(o.m.tsv+l1c_shift[i]);
                if(std::isfinite(o.m.carrier)&&o.m.half_cycle)
                {
                    p.carrier=o.m.carrier;
                    p.arc=(k.serial<<24)+o.m.lock_id;
                }
                //its multipath as measured (an independent look each two smoothing times)
                if(cfg.multipath_window>0)
                {
                    p.mp_var=k.mp.variance(cfg.multipath_min);
                    if(std::isfinite(p.mp_var))p.mp_dof=k.mp.span()/(2*std::max(cfg.smoothing,10.0));
                    p.code_var=k.mp.fast_variance();
                    p.code_var_slow=k.mp.slow_variance();
                }
                po.push_back(p);
            }
            std::lock_guard<std::mutex> lock(nav_mutex);
            PvtSettings ps;
            ps.corrections=ss;
            ps.elevation_mask=cfg.elevation_mask;
            ps.iono_model=cfg.iono_model;
            ps.cn0_deficit=cfg.cn0_deficit;
            ps.nequick=&nequick_delays;
            //(with SBAS corrections GPS's ranges are on its network time: the
            //other systems' known offsets from GPS's, learned on GPS time,
            //are that much less)
            double nt_now=0;
            if(sbas)
            {
                const double nt=sbas->network_time((double)ss.gps_week*604800.0+t_rx);
                if(std::isfinite(nt))nt_now=nt;
            }
            ps.isb_hardware=isb_hw_known?isb_hw-nt_now:0;
            ps.qzss_offset=qzss_off_known?qzss_off-nt_now:0;
            ps.isb_bds_hardware=bds_hw_known?bds_hw-nt_now:0;
            ps.isb_bds_fallback=(bds_all_n>=50)?bds_all-nt_now:NAN;
            ps.sbas=sbas;
            //(the first fix and BeiDou satellites whose time is the rough
            //time's: with 4 satellites that have their own time, the fix is
            //from those. With BeiDou's from the rough time alone, the frame
            //18 s either side is tried too, all of them together: the right
            //frames fit and the others don't, by far. One the other side
            //moves the rough time 18 s and the channels take it again.
            //Else no fix yet)
            bool rough_fix=false;
            if(!clock_set)
            {
                int n_own=0,n_rough=0;
                for(bool b:rough_of)(b?n_rough:n_own)++;
                if((n_rough>0)&&(n_own>=4))
                {
                    std::vector<PvtObs> own;
                    for(size_t i=0;i<po.size();i++)if(!rough_of[i])own.push_back(po[i]);
                    po.swap(own);
                }
                else if(n_rough>0)
                {
                    if((n_own>0)||(n_rough<5))po.clear();
                    else rough_fix=true;
                }
            }
            if(rough_fix&&(ss.gps_week>0))
            {
                PvtResult cand[3];
                for(int c=0;c<3;c++)
                {
                    const double d=18.0*(c-1);
                    std::vector<PvtObs> sh=po;
                    for(PvtObs &x:sh)x.tsv=std::fmod(x.tsv+d+604800.0,604800.0);
                    cand[c]=solve_pvt(sh,std::fmod(t_rx+d+604800.0,604800.0),store,ps,have_approx?approx_xyz:nullptr);
                }
                auto rms=[](const PvtResult &x){return x.ok?x.residual_rms:1e9;};
                int best=1;
                for(int c=0;c<3;c++)if(rms(cand[c])<rms(cand[best]))best=c;
                double other=1e9;
                for(int c=0;c<3;c++)if(c!=best)other=std::min(other,rms(cand[c]));
                const bool clear=(rms(cand[best])<30)&&(other>std::max(5*rms(cand[best]),60.0));
                if(clear&&(best==1))pr=cand[1];
                else if(clear)
                {
                    rough_shift+=18.0*(best-1);
                    rough_gen++;
                    say(fmt("the BeiDou satellites fit the frame %+.0f s from the one the rough time put them in: the rough time was more than 9 s out, taking them again",18.0*(best-1)));
                    for(Chan &k:chans)if(!k.removed&&(k.ch->sat().system==System::BeiDou))k.ch->forget_rough_time();
                }
                if(++rough_tries>=50)
                {
                    //(nothing clear in 5 s at 10 Hz (it's more than a frame
                    //out): their B-CNAV1 times instead)
                    say("the BeiDou satellites' frames aren't clear from the rough time: waiting for their B-CNAV1 times");
                    for(Chan &k:chans)if(!k.removed&&(k.ch->sat().system==System::BeiDou))k.ch->forget_rough_time();
                    rough_failed=true;
                    rough_gen++;
                }
            }
            else if((ss.gps_week>0)&&(po.size()>=4))
            {
                if(cfg.graphic&&clock_set)
                {
                    //(its carrier phase is the raw one, whose clock runs at
                    //minus the code minus carrier rate against the code's)
                    graphic.carrier_rate=-cmc_rate;
                    pr=graphic.update(po,t_rx,(double)E/Fs,store,ps,have_approx?approx_xyz:nullptr);
                }
                else if(cfg.kalman&&clock_set)pr=nav.update(po,t_rx,(double)E/Fs,store,ps,have_approx?approx_xyz:nullptr);
                else pr=solve_pvt(po,t_rx,store,ps,have_approx?approx_xyz:nullptr);
            }
            //every satellite's elevation at the fix, for the mask's hysteresis
            if(pr.ok)
            {
                std::vector<PvtObs> all;
                std::set<SatId> in;
                for(size_t i=0;i<ms.size();i++)
                {
                    PvtObs p;
                    p.sat=ms[i].k->ch->sat();
                    p.tsv=tsv_smoothed[i];
                    if(in.insert(p.sat).second)all.push_back(p);
                }
                std::vector<PvtSat> sv=pvt_satellites(all,t_rx,store,ps);
                bool di=false;
                pvt_corrections(sv,pr.sol.x,store,ps,di);
                for(const PvtSat &s:sv)for(const One &o:ms)if(o.k->ch->sat()==s.sat)
                {
                    o.k->el_in=s.el>=(o.k->el_in?cfg.elevation_mask-cfg.elevation_hysteresis:cfg.elevation_mask);
                    o.k->el=s.el;
                    o.k->az=s.az;
                    o.k->iono=s.iono;
                    o.k->tropo=s.tropo;
                    o.k->el_sample=E;
                }
            }
        }
        //(the fix's results to both of a satellite's channels: an L1C one is
        //in the fix if the satellite's range was its L1C's)
        std::set<SatId> on_l1c;
        for(size_t i=0;i<ms.size();i++)if(use[i]&&ms[i].k->l1c)on_l1c.insert(ms[i].k->ch->sat());
        auto fix_results=[&](Chan &k)
        {
            k.in_fix=false;
            k.residual=NAN;
            k.excluded=false;
            k.on_l1c=false;
            if(pr.ok)
            {
                const bool l1c_used=on_l1c.count(k.ch->sat())>0;
                for(size_t i=0;i<pr.sol.sats.size();i++)if((pr.sol.sats[i]==k.ch->sat())&&(!k.l1c||l1c_used))
                {
                    k.in_fix=true;
                    k.on_l1c=l1c_used;
                    if(i<pr.residual.size())k.residual=pr.residual[i];
                }
                for(const SatId &x:pr.excluded)if(x==k.ch->sat())k.excluded=true;
            }
        };
        for(Chan &k:chans)fix_results(k);
        for(Chan &k:l1c_chans)
        {
            fix_results(k);
            if(k.in_fix)
            {
                l1c_fixes[k.ch->sat()]++;
                pr.sol.n_l1c++;
            }
        }
        if(pr.ok)
        {
            snap_iono=pr.bdgim?"BDGIM":(pr.nequick?"NeQuick G":(pr.default_iono?"Klobuchar (default)":"Klobuchar"));
            if(!ss.use_ionospheric_correction)snap_iono="none";
            else if(pr.sbas_iono>0)snap_iono+=", SBAS grid";
        }
        if(pr.ok)
        {
            if(pr.nequick&&!said_nequick)
            {
                say("ionosphere: NeQuick G with Galileo's coefficients");
                said_nequick=true;
            }
            if(pr.bdgim)
            {
                const int k=store.bds_iono.valid?2:1;
                if(said_bdgim<k)say((k==2)?"ionosphere: BDGIM with BeiDou's coefficients":"ionosphere: BDGIM's background model (no BeiDou coefficients yet)");
                said_bdgim=std::max(said_bdgim,k);
            }
            if(pr.default_iono&&!said_default_iono)
            {
                say("no Klobuchar coefficients decoded yet (GPS subframe 4 page 18, every 12.5 minutes): using default ones for the ionosphere");
                said_default_iono=true;
            }
            for(const SatId &x:pr.excluded)
            {
                if(outliers[x]++==0)say(x.str()+" left out of a position as an outlier (it disagreed with the others)");
            }
            //learn the receiver's own Galileo delay from fixes that work out
            //the Galileo clock offset (after 50 of them this run's is used).
            //A fix with SBAS corrections has GPS's ranges on SBAS network
            //time, which moves every other system's clock offset from GPS's
            //by it: put back, so those fixes count too (before 30 November
            //they didn't, and with SouthPAN's corrections in nearly every
            //fix the state's Galileo delay was never measured again: 3.32 m
            //where the obs file of the same run gave 1.20)
            double nt_fix=0;
            bool nt_ok=!pr.sol.sbas;
            if(pr.sol.sbas&&sbas)
            {
                const double nt=sbas->network_time((double)ss.gps_week*604800.0+t_rx);
                if(std::isfinite(nt))
                {
                    nt_fix=nt;
                    nt_ok=true;
                }
            }
            //(this run's: the mean of its first hour, then of about the last
            //hour, so a long run follows a receiver warming up or ageing.
            //From the state's, counted as w0 fixes; and only from fixes once
            //the filters have settled, learn_settle_s after the first)
            const double a_hour=cfg.epoch_interval/3600.0;
            auto learn=[&](double &run,int &n,double w0,double x){n++;run+=std::max(1.0/(w0+n),a_hour)*(x-run);};
            const bool settled=(first_fix_time>=0)&&((double)(E-start_sample)/Fs-first_fix_time>=cfg.learn_settle_s);
            if(nt_ok&&std::isfinite(pr.isb)&&(pr.n_gps>0)&&(pr.n_gal>0)&&(pr.n_gps+pr.n_gal>=5)&&store.ggto.valid)gal_now=pr.isb+nt_fix+SPEED_OF_LIGHT*store.ggto.offset(ss.gps_week,t_rx);
            if(settled&&nt_ok&&std::isfinite(pr.isb)&&(pr.n_gps>0)&&(pr.n_gal>0)&&(pr.n_gps+pr.n_gal>=5)&&store.ggto.valid)
            {
                learn(isb_hw_run,isb_hw_n,isb_hw_w0,pr.isb+nt_fix+SPEED_OF_LIGHT*store.ggto.offset(ss.gps_week,t_rx));
                if(isb_hw_n>=50)
                {
                    isb_hw=isb_hw_run;
                    isb_hw_known=true;
                    isb_hw_when={ss.gps_week,t_rx,isb_hw_n};
                }
            }
            //and QZSS's, as the filters work it out with 4 or more GPS satellites
            {
                int ng=0;
                for(const SatId &x:pr.sol.sats)ng+=(x.system==System::GPS)&&!x.qzss();
                //(its average once settled, for the state: this run's after 50
                //fixes, as Galileo's and BeiDou's)
                if(nt_ok&&std::isfinite(pr.isb_qzss)&&(ng>=4))qzss_now=pr.isb_qzss+nt_fix;
                if(settled&&nt_ok&&std::isfinite(pr.isb_qzss)&&(ng>=4))
                {
                    learn(qzss_avg_run,qzss_avg_n,qzss_avg_w0,pr.isb_qzss+nt_fix);
                    if(qzss_avg_n>=50)qzss_off_when={ss.gps_week,t_rx,qzss_avg_n};
                }
                if(nt_ok&&std::isfinite(pr.isb_qzss)&&(ng>=4)&&(++qzss_off_n>=50))
                {
                    qzss_off=pr.isb_qzss+nt_fix;
                    qzss_off_known=true;
                    //(said once it's had half a minute of fixes, and when it moves
                    //half a metre: on a 40 s recording, one QZSS satellite, it went
                    //-0.9 to -1.75 m in 4 lines)
                    if((qzss_off_n>=300)&&(!std::isfinite(qzss_off_said)||(std::abs(qzss_off-qzss_off_said)>=0.5)))
                    {
                        say(fmt("QZSS's clock is %.2f m from GPS's in its ranges (its clocks' datum, and any delay of the receiver's): QZSS has its own clock offset in the fixes",qzss_off));
                        qzss_off_said=qzss_off;
                    }
                }
            }
            //and BeiDou's, from fixes with GPS and at least 4 BeiDou satellites
            //that work its offset out
            if(nt_ok&&pr.isb_bds_solved&&std::isfinite(pr.isb_bds)&&(pr.n_gps>=2)&&(pr.n_bds>=4)&&store.bgto_gps.valid)
                bds_now=pr.isb_bds+nt_fix+SPEED_OF_LIGHT*store.bgto_gps.offset(ss.gps_week,t_rx);
            if(settled&&nt_ok&&pr.isb_bds_solved&&std::isfinite(pr.isb_bds)&&(pr.n_gps>=2)&&(pr.n_bds>=4))
            {
                learn(bds_all_run,bds_all_n,0,pr.isb_bds+nt_fix);
                if(bds_all_n>=50)bds_all=bds_all_run;
                if(store.bgto_gps.valid)
                {
                    learn(bds_hw_run,bds_hw_n,bds_hw_w0,pr.isb_bds+nt_fix+SPEED_OF_LIGHT*store.bgto_gps.offset(ss.gps_week,t_rx));
                    if(bds_hw_n>=50)
                    {
                        bds_hw=bds_hw_run;
                        bds_hw_known=true;
                        bds_hw_when={ss.gps_week,t_rx,bds_hw_n};
                    }
                }
            }
            pr.sol.sample=E;
            l1c_b_now(ss.gps_week,t_rx);
            if(pr.sol.sbas!=sbas_using)
            {
                if(pr.sol.sbas)say(fmt("positions with SBAS S%d's corrections: %d satellites' clocks and orbits, %d with its ionosphere",pr.sol.sbas,pr.sbas_corrected,pr.sbas_iono));
                else say(fmt("positions without SBAS corrections (S%d's have run out)",sbas_using));
                sbas_said_sats=pr.sbas_corrected>0;
            }
            else if(pr.sol.sbas&&!sbas_said_sats&&(pr.sbas_corrected>0))
            {
                say(fmt("SBAS S%d: clock and orbit corrections now for %d satellites",pr.sol.sbas,pr.sbas_corrected));
                sbas_said_sats=true;
            }
            //(pvt_sbas_rules's: once for each satellite)
            if(pr.sol.sbas&&!pr.sbas_left_out.empty())
            {
                std::string names;
                bool fresh=false;
                for(const SatId &x:pr.sbas_left_out)
                {
                    fresh|=sbas_left_said.insert(x).second;
                    names+=(names.empty()?"":" ")+x.str();
                }
                if(fresh)say(fmt("SBAS S%d says not to use %s (UDREI 15): left out of the fixes",pr.sol.sbas,names.c_str()));
            }
            sbas_using=pr.sol.sbas;
            if(pr.sol.sbas)sbas_fixes[pr.sol.sbas]++;
            for(int j=0;j<3;j++)approx_xyz[j]=pr.sol.x[j];
            have_approx=true;
            handle_solution(pr.sol);
            if(!clock_set||(std::abs(pr.sol.x[3]/SPEED_OF_LIGHT)>1e-3))
            {
                if(clock_set)say(fmt("the receiver clock was %.3f ms out, setting it again",pr.sol.x[3]/SPEED_OF_LIGHT*1e3));
                const bool was_set=clock_set;
                align_epochs(E,pr.sol.gps_tow);
                //the filter's clock bias moves with it, and the code minus
                //carrier fits start again (the code jumped)
                if(was_set)
                {
                    nav.clock_moved(t_rx_of(E)-t_rx);
                    graphic.clock_moved(t_rx_of(E)-t_rx);
                    //(and the obs file's carrier phases move with it, as its
                    //pseudoranges do: c*dt is f*dt cycles. Left as they
                    //were, every satellite's code minus carrier jumped 300 km
                    //at once when the RSP1A's clock, 117 m/s out, was set
                    //again after 43 minutes)
                    const double moved=(t_rx_of(E)-t_rx)*1575.42e6;
                    for(Chan &k:chans)if(std::isfinite(k.obs_L_offset))k.obs_L_offset-=moved;
                    for(Chan &k:l1c_chans)if(std::isfinite(k.obs_L_offset))k.obs_L_offset-=moved;
                }
                for(Chan &k:chans)k.cmc_n=0;
                for(Chan &k:l1c_chans)k.cmc_n=0;
                for(const One &o:ms)o.k->last_L_sample=-1;
                return;
            }
        }
        //---- vector tracking: each channel is told the Doppler its satellite
        //should have from this fix and how fast that's changing, which its
        //carrier NCO follows. One that's tracked but too weak to read its own
        //time gets the transmission time predicted, and an unlocked one
        //searches close to the prediction. Only from fixes with at least 4
        //satellites that have their own time, and a geometry that pins the
        //fix down (HDOP 5 or less: live on the mini PC a warm start's first fix,
        //from 6 satellites at HDOP 18.5, was 55 m and 200 m out, and from it
        //G04's and G09's codes looked 250-400 us out and four Galileo
        //channels 30-50 Hz off: all searched again, for a minute and a half)
        if(cfg.vector_tracking&&pr.ok&&clock_set&&std::isfinite(pr.sol.vel[0])&&std::isfinite(pr.sol.clock_drift)&&(pr.sol.hdop<=5))
        {
            int own=0;
            for(const SatId &s:pr.sol.sats)for(const Chan &k:chans)if(!k.removed&&(k.ch->sat()==s)&&!k.ch->status().time_from_rx)own++;
            if(own>=4)
            {
                PvtSettings pp;
                pp.corrections=ss;
                pp.iono_model=cfg.iono_model;
                pp.cn0_deficit=cfg.cn0_deficit;
                pp.nequick=&nequick_delays;
                pp.isb_hardware=isb_hw_known?isb_hw:0;
                pp.qzss_offset=qzss_off_known?qzss_off:0;
                pp.isb_bds_hardware=bds_hw_known?bds_hw:0;
                pp.isb_bds_fallback=(bds_all_n>=50)?bds_all:NAN;
                pp.sbas=sbas;
                std::lock_guard<std::mutex> lock(nav_mutex);
                //(the clock offsets the fix had, else the known ones (as the
                //fix would have used), else BeiDou's from the last fix with it:
                //BDT is GPS less 14 s to tens of ns, the receiver's delays a few metres)
                double known_isb,known_bds;
                pvt_known_isbs(store,pp,ss.gps_week,t_rx,known_isb,known_bds);
                double isb=pr.isb;
                if(!std::isfinite(isb))isb=std::isfinite(known_isb)?known_isb:0;
                if(std::isfinite(pr.isb_bds))isb_bds_last=pr.isb_bds;
                else if(std::isfinite(known_bds))isb_bds_last=known_bds;
                const double isb_bds=isb_bds_last;
                struct Pred
                {
                    Chan *k;
                    SatPrediction p;
                };
                std::vector<Pred> preds;
                for(Chan &k:chans)
                {
                    if(k.removed)continue;
                    SatPrediction p;
                    if(predict_satellite(k.ch->sat(),t_rx,store,pp,pr.sol.x,pr.sol.vel,pr.sol.x[3],pr.sol.clock_drift,isb,p,isb_bds)&&(p.el>-5))preds.push_back({&k,p});
                }
                //the NCOs' Doppler is the prediction plus what every satellite
                //has in common (the code minus carrier rate: the SDR's LO
                //against its sample clock), the median of the locked ones'
                //differences (their Doppler is at the end of the last chunk)
                const double ahead=(double)(processed-E)/Fs;
                std::vector<double> diff;
                for(const Pred &q:preds)
                {
                    ChannelStatus s=q.k->ch->status();
                    const std::string c=s.carrier;
                    if(s.locked&&std::isfinite(s.doppler)&&((c=="bits")||(c=="pilot")))diff.push_back(s.doppler-(q.p.doppler+q.p.doppler_rate*ahead));
                }
                if(diff.size()>=3)
                {
                    const double off=octave_median(diff);
                    for(const Pred &q:preds)
                    {
                        FastChannel &ch=*q.k->ch;
                        ch.set_aiding(q.p.doppler+off,q.p.doppler_rate,E);
                        q.k->aid_doppler=q.p.doppler+off;
                        q.k->aid_t=(double)(E-start_sample)/Fs;
                        ChannelStatus s=ch.status();
                        //(an unlocked one starts tracking from it, rather than search)
                        if(!ch.has_time())ch.set_time_hint(q.p.tsv,-(SPEED_OF_LIGHT/1575.42e6)*q.p.doppler,E);
                        if(s.time_from_rx)q.k->used_rx_time=true;
                    }
                    //(and the L1C channels, likewise: their satellite's prediction)
                    if(!l1c_chans.empty())
                    {
                        std::map<SatId,const SatPrediction*> pred_of;
                        for(const Pred &q:preds)pred_of[q.k->ch->sat()]=&q.p;
                        for(Chan &k:l1c_chans)
                        {
                            if(k.removed)continue;
                            SatPrediction own;
                            auto it=pred_of.find(k.ch->sat());
                            const SatPrediction *p=(it!=pred_of.end())?it->second:nullptr;
                            if(!p&&predict_satellite(k.ch->sat(),t_rx,store,pp,pr.sol.x,pr.sol.vel,pr.sol.x[3],pr.sol.clock_drift,isb,own,isb_bds))p=&own;
                            if(!p)continue;
                            k.ch->set_aiding(p->doppler+off,p->doppler_rate,E);
                            k.aid_doppler=p->doppler+off;
                            k.aid_t=(double)(E-start_sample)/Fs;
                            if(!k.ch->has_time())k.ch->set_time_hint(p->tsv,-(SPEED_OF_LIGHT/1575.42e6)*p->doppler,E);
                        }
                    }
                    //L1C: every 2 s, a channel for each GPS or QZSS satellite
                    //whose C/A channel has its time, and each QZSS one with a
                    //CNAV-2 ephemeris and no C/A channel, started from its
                    //prediction; not one whose L1C wasn't found in the last 10
                    //minutes
                    const double t_l1c=(double)(E-start_sample)/Fs;
                    if(l1c_on&&(t_l1c-last_l1c_topup>=2))
                    {
                        last_l1c_topup=t_l1c;
                        std::set<SatId> have;
                        for(const Chan &k:l1c_chans)if(!k.removed)have.insert(k.ch->sat());
                        auto wanted=[&](const SatId &id)
                        {
                            if((id.system!=System::GPS)||!l1c_prn_ok(id.prn)||have.count(id))return false;
                            auto ab=l1c_absent_until.find(id);
                            return (ab==l1c_absent_until.end())||(t_l1c>=ab->second);
                        };
                        std::set<SatId> ca;
                        for(const Pred &q:preds)
                        {
                            const SatId id=q.k->ch->sat();
                            ca.insert(id);
                            if(wanted(id)&&q.k->ch->has_time()&&(q.p.el>track_from))
                            {
                                l1c_to_add.push_back({id,q.p,off,E});
                                have.insert(id);
                            }
                        }
                        for(const Ephemeris &e:store.all())
                        {
                            const SatId id=e.sat;
                            if(!e.cnav2||!id.qzss()||ca.count(id)||!wanted(id))continue;
                            SatPrediction p;
                            if(predict_satellite(id,t_rx,store,pp,pr.sol.x,pr.sol.vel,pr.sol.x[3],pr.sol.clock_drift,isb,p,isb_bds)&&(p.el>track_from))
                            {
                                l1c_to_add.push_back({id,p,off,E});
                                have.insert(id);
                            }
                        }
                    }
                    //satellites in view with an ephemeris but no channel (not
                    //found by a search, or not predicted at the start) get one,
                    //started from the prediction like the unlocked ones: they
                    //needn't be strong enough for a search. Every 5 s
                    const double tt=(double)(E-start_sample)/Fs;
                    if(want_search&&(tt-last_topup>=5))
                    {
                        last_topup=tt;
                        const double mask=track_from;
                        std::set<SatId> have;
                        for(const Chan &k:chans)if(!k.removed)have.insert(k.ch->sat());
                        std::set<SatId> seen;
                        for(const Ephemeris &e:store.all())
                        {
                            const SatId id=e.sat;
                            //(not from a CNAV-2 ephemeris: L1C's, whose top-up
                            //is above. One with that alone, QZS-1R, has no C/A)
                            if(e.cnav2)continue;
                            if(have.count(id)||seen.count(id))continue;
                            seen.insert(id);
                            if(!((id.system==System::GPS)?cfg.search_gps:((id.system==System::BeiDou)?cfg.search_beidou:cfg.search_galileo)))continue;
                            if((id.system==System::BeiDou)&&!beidou_has_b1c(id.prn))continue;//(BDS-2 and the GEOs: no B1C)
                            //(not one dropped in the last minute: live, after 20 s unlocked)
                            auto dr=dropped_at.find(id);
                            if((dr!=dropped_at.end())&&(tt-dr->second<hold_off(id)))continue;
                            auto bn=banned_until.find(id);
                            if((bn!=banned_until.end())&&(tt<bn->second))continue;
                            SatPrediction p;
                            if(predict_satellite(id,t_rx,store,pp,pr.sol.x,pr.sol.vel,pr.sol.x[3],pr.sol.clock_drift,isb,p,isb_bds)&&(p.el>mask))
                                to_add.push_back({id,p,off,E});
                        }
                    }
                }
            }
        }
        if(!clock_set)return;

        //observables
        bool obs_epoch=false,daily_epoch=false;
        const bool want_rinex=!cfg.obs_filename.empty()&&!obs_failed;
        const bool want_daily=!cfg.obs_daily_dir.empty()&&!daily_failed;
        if(want_rinex||cfg.on_obs)
        {
            double q=t_rx/cfg.obs_interval;
            obs_epoch=std::abs(q-std::round(q))<1e-6;
        }
        if(want_daily)
        {
            //(the daily files have their own interval: 30 s by default)
            double q=t_rx/((cfg.obs_daily_interval>0)?cfg.obs_daily_interval:30);
            daily_epoch=std::abs(q-std::round(q))<1e-6;
        }
        std::vector<ObsValue> obs;
        std::vector<Chan*> obs_k;
        std::vector<char> obs_pc;//(C/A: its carrier was its L1C pilot's)
        for(const One &o:ms)
        {
            Chan &k=*o.k;
            const Measurement &m=o.m;
            ObsValue v;
            v.sat=k.ch->sat();
            v.l1c=k.l1c;
            double dt=t_rx-(m.tsv+system_time_offset(v.sat.system));
            if(dt<-302400)dt+=604800;
            else if(dt>302400)dt-=604800;
            v.C=SPEED_OF_LIGHT*dt;
            v.L=m.carrier+carrier_fix;
            //(L1C's carrier is in phase with P(Y) (IS-GPS-800J 3.2.1.6.1),
            //which C/A's lags by a quarter cycle (IS-GPS-200N 3.3.1.5.1):
            //aligned to C/A's, as RINEX 3.04 Table A23 has it, +1/4 cycle)
            if(k.l1c)v.L+=0.25;
            //(Galileo's and BeiDou's B1C carriers are their pilots': aligned
            //as LINZ's base (a Trimble Alloy) has them, RINEX 3.05 Table A23's
            //reference signals (Galileo's E1-B, B1C's data), +1/2 and +1/4
            //cycle. Measured on 5 runs against a GeoNet station, its RTCM and
            //GeoNet's RINEX: Galileo +0.47 to +0.50 (or -0.48) of a cycle, BeiDou
            //-0.22 to -0.28, GPS and QZSS 0 (each against GPS's). Until 2
            //December not done, the obs files' SYS / PHASE SHIFT saying 0)
            else if(v.sat.system==System::Galileo)v.L+=0.5;
            else if(v.sat.system==System::BeiDou)v.L+=0.25;
            v.S=m.cn0;
            v.D=dopp[&o-&ms[0]];
            int lli=0;
            if((k.last_lock>=0)&&(k.last_lock!=m.lock_id))lli|=1;
            //(each lock's carrier phase starts within a cycle of the code's
            //range in cycles, as receivers' do: whole cycles taken off. A
            //channel's own carrier counts the tuner offset's cycles from the
            //receiver's start, so one added 2700 s in started at -1.35e9
            //cycles with a 500 kHz offset, too many digits for RINEX's F14.3:
            //every line of every satellite added after about 33 minutes came
            //out a character wide, its LLI, Doppler and C/N0 misread)
            if(!std::isfinite(k.obs_L_offset)||(k.last_lock!=m.lock_id))
                k.obs_L_offset=std::isfinite(v.L)&&std::isfinite(v.C)?std::round(v.L-v.C/(SPEED_OF_LIGHT/1575.42e6)):0;
            v.L-=k.obs_L_offset;
            if(!m.half_cycle)lli|=2;
            k.obs_lli|=lli&1;
            v.lli=lli;
            k.last_L=m.carrier;
            k.last_L_sample=E;
            k.last_lock=m.lock_id;
            k.last_obs=v;
            k.last_obs_sample=E;
            obs.push_back(v);
            obs_k.push_back(&k);
            obs_pc.push_back(m.pilot_carrier?1:0);
        }
        //(a carrier that's slipped on a satellite with both: its L1L less L1C
        //jumps with neither lock new. L1C's pilot has no half cycle, so a
        //half's C/A's: live on the mini PC J07's C/A slipped half a cycle twice
        //within seconds, twice in 80 minutes, a whole cycle with no change of
        //polarity to show it (and once and back). That one's loss of lock is
        //set, so users of its carrier start a new arc; a whole cycle could be
        //either's, so both)
        {
            std::map<SatId,size_t> ca_at;
            for(size_t i=0;i<obs.size();i++)if(!obs[i].l1c&&std::isfinite(obs[i].L))ca_at[obs[i].sat]=i;
            for(size_t i=0;i<obs.size();i++)
            {
                ObsValue &v=obs[i];
                if(!v.l1c||!std::isfinite(v.L))continue;
                auto it=ca_at.find(v.sat);
                if(it==ca_at.end())continue;
                ObsValue &c=obs[it->second];
                Chan &kc=*obs_k[it->second];
                //(against a reference that follows it over about a second,
                //rather than the last epoch: a weak satellite's slip can take
                //a few epochs, none of them 0.3 cycles alone (live, G04 at 25-30
                //dB-Hz: 8 not flagged in 50 minutes))
                //(nor while C/A's half cycle isn't known, or as it becomes
                //known: its phase is put right by half a cycle then, which
                //isn't a slip)
                const double d=c.L-v.L;
                bool reset=true;
                const int half=(c.lli&2)?1:0;
                const bool half_same=(half==kc.ca_l1c_half);
                kc.ca_l1c_half=half;
                if(std::isfinite(kc.ca_l1c_d)&&!(c.lli&1)&&!(v.lli&1)&&!half&&half_same)
                {
                    const double j=d-kc.ca_l1c_d;
                    reset=false;
                    if(std::abs(j)<=0.3)kc.ca_l1c_d+=0.1*j;
                    else
                    {
                        reset=true;
                        const bool whole=std::abs(j-std::round(j))<0.25;
                        c.lli|=1;
                        kc.obs_lli|=1;
                        kc.ca_slips++;
                        if(whole)
                        {
                            v.lli|=1;
                            obs_k[i]->obs_lli|=1;
                        }
                        if(cfg.verbose)say(fmt("[%s] its carrier phase moved %+.2f cycles against its L1C pilot's: %s",v.sat.str().c_str(),j,
                                               whole?"a cycle slip on one of them, loss of lock set on both":"a half cycle slip of C/A's, its loss of lock set"));
                    }
                }
                if(reset)kc.ca_l1c_d=d;
            }
            for(auto &kv:ca_at)
            {
                //(no L1C this epoch: start again next time)
                bool has=false;
                for(const ObsValue &v:obs)has|=v.l1c&&(v.sat==kv.first)&&std::isfinite(v.L);
                if(!has)obs_k[kv.second]->ca_l1c_d=NAN;
            }
        }
        //(an L1C pilot confirmed as its satellite's, for its C/A's carrier to
        //follow it, StreamConfig::l1c_aiding: its aligned carrier steady
        //within 0.1 cycle of C/A's own for 5 s, their codes within 30 m and
        //neither lock new. While C/A's half cycle isn't known half a cycle
        //out is as good, the angle doubled. A pilot locked on something else
        //wanders, and one on C/A's own signal leaking into its channel sits a
        //quarter cycle out)
        {
            std::map<SatId,size_t> ca_at;
            for(size_t i=0;i<obs.size();i++)if(!obs[i].l1c&&std::isfinite(obs[i].L))ca_at[obs[i].sat]=i;
            const int need=std::max(10,(int)std::lround(5.0/cfg.epoch_interval));
            for(size_t i=0;i<obs.size();i++)
            {
                const ObsValue &v=obs[i];
                if(!v.l1c)continue;
                Chan &kv=*obs_k[i];
                auto it=ca_at.find(v.sat);
                if(std::isfinite(v.L)&&(it!=ca_at.end()))
                {
                    l1c_both_n[v.sat]++;
                    if(obs_pc[it->second])l1c_aided_n[v.sat]++;
                }
                if(kv.l1c_ok)continue;
                if(!std::isfinite(v.L)||(it==ca_at.end())||obs_pc[it->second])
                {
                    kv.conf_sum=0;
                    kv.conf_n=0;
                    continue;
                }
                const ObsValue &c=obs[it->second];
                const int half=(c.lli&2)?1:0;
                const bool go=!(c.lli&1)&&!(v.lli&1)&&(half==kv.conf_half)&&std::isfinite(c.C)&&std::isfinite(v.C)&&(std::abs(v.C-c.C)<=30);
                kv.conf_half=half;
                if(!go)
                {
                    kv.conf_sum=0;
                    kv.conf_n=0;
                    continue;
                }
                kv.conf_sum+=std::polar(1.0,2*PI*(half?2:1)*(v.L-c.L));
                if(++kv.conf_n<need)continue;
                const std::complex<double> mm=kv.conf_sum/(double)kv.conf_n;
                const double f=std::arg(mm)/(2*PI)/(half?2:1);
                kv.conf_sum=0;
                kv.conf_n=0;
                if((std::abs(mm)<0.9)||(std::abs(f)>0.1))
                {
                    if(cfg.verbose)say(fmt("[%s] its L1C pilot's carrier isn't steady with its C/A's (%.2f",v.sat.str().c_str(),std::abs(mm))+fmt(", %+.2f cycles): not confirmed",f));
                    continue;
                }
                kv.l1c_ok=true;
                kv.l1c_ok_lock=kv.last_lock;
                if(cfg.l1c_aiding)say_aid(v.sat,0,(double)(E-start_sample)/Fs,fmt("[%s] its L1C pilot's carrier agrees with its C/A's (%+.3f cycles): C/A's carrier follows it",v.sat.str().c_str(),f));
            }
        }
        //(each satellite's L1C carrier phase, aligned, against its C/A's: a
        //whole number of cycles if the quarter cycle is right, which real
        //satellites show; a C/A half cycle out shows as a half. Not while
        //C/A's carrier is the pilot's)
        {
            std::map<SatId,const ObsValue*> ca_obs;
            for(size_t i=0;i<obs.size();i++)
            {
                const ObsValue &v=obs[i];
                if(!v.l1c&&!(v.lli&2)&&std::isfinite(v.L)&&!obs_pc[i])ca_obs[v.sat]=&v;
            }
            for(const ObsValue &v:obs)
            {
                if(!v.l1c||!std::isfinite(v.L))continue;
                auto it=ca_obs.find(v.sat);
                if(it==ca_obs.end())continue;
                const double f=v.L-it->second->L;
                l1c_phase_sum[v.sat]+=std::polar(1.0,2*PI*f);
                l1c_phase_n[v.sat]++;
            }
        }
        //(RTK: losses of lock between its epochs, whatever the obs file's)
        if(cfg.base_feed)for(size_t i=0;i<obs.size();i++)obs_k[i]->rtk_lli|=obs[i].lli&1;
        //(and the daily files': over their own interval)
        if(want_daily)for(size_t i=0;i<obs.size();i++)daily_slipped[{obs[i].sat,obs[i].l1c}]|=obs[i].lli&1;
        if(keep_obs)
        {
            ReceiverResult::ObsEpoch oe;
            oe.sample=E;
            oe.t_rx=t_rx;
            oe.obs=obs;
            result.observables.push_back(oe);
        }
        if(obs_epoch)
        {
            //(lost locks since the last obs epoch)
            for(size_t i=0;i<obs.size();i++)
            {
                Chan &k=*obs_k[i];
                obs[i].lli=(obs[i].lli&2)|k.obs_lli;
                k.obs_lli=0;
            }
            if(want_rinex&&!obs_writer.is_open())
            {
                std::string err;
                obs_writer.l1c=l1c_on;
                if(!obs_writer.open(cfg.obs_filename,have_approx?approx_xyz:nullptr,cfg.obs_interval,err))
                {
                    say(err);
                    obs_failed=true;
                }
            }
            if(want_rinex&&obs_writer.is_open())
            {
                if(late_n>0)
                {
                    LateEp &l=late_ep(E,obs_k);
                    l.file=true;
                    l.week=ss.gps_week;
                    l.t_rx=t_rx;
                    l.obs=obs;
                }
                else obs_writer.write_epoch(ss.gps_week,t_rx,obs);
            }
            if(cfg.on_obs)cfg.on_obs(ss.gps_week,t_rx,obs);
        }
        //(the daily files: RINEX 3.05, a file a GPS day, at their own interval)
        if(daily_epoch)
        {
            if(!daily_ready)
            {
                daily_writer.marker=cfg.marker_name;
                daily_writer.marker_number=(cfg.marker_number>=0)?(char)('0'+std::min(9,cfg.marker_number)):'0';
                daily_writer.marker_number_given=cfg.marker_number>=0;
                //(0 the LC29H, 1 the SDR: this is the SDR's)
                daily_writer.receiver_number=(cfg.receiver_number>=0)?(char)('0'+std::min(9,cfg.receiver_number)):'1';
                daily_writer.receiver_version=build_git;
                daily_writer.country=cfg.country;
                daily_writer.antenna=cfg.antenna_type;
                for(int j=0;j<3;j++)daily_writer.ant_delta[j]=cfg.antenna_delta[j];
                daily_writer.receiver=cfg.receiver_type;
                std::vector<std::string> g={"C1C","L1C","D1C","S1C"};
                if(l1c_on)g.insert(g.end(),{"C1L","L1L","D1L","S1L"});
                daily_writer.types.clear();
                daily_writer.types['G']=g;
                daily_writer.types['J']=g;
                daily_writer.types['E']={"C1C","L1C","D1C","S1C"};
                daily_writer.types['C']={"C1P","L1P","D1P","S1P"};
                daily_writer.log=[&](const std::string &m){say(m);};
                std::string err;
                if(!daily_writer.open(cfg.obs_daily_dir,cfg.obs_daily_interval,err))
                {
                    say(err);
                    daily_failed=true;
                }
                else daily_ready=true;
            }
            if(daily_ready)
            {
                if(have_fix)for(int j=0;j<3;j++)daily_writer.approx[j]=last_sol.x[j];
                std::vector<ObsSignal> sig;
                for(size_t i=0;i<obs.size();i++)
                {
                    const ObsValue &v=obs[i];
                    ObsSignal s;
                    s.sat=v.sat;
                    s.code=(v.sat.system==System::BeiDou)?"1P":(v.l1c?"1L":"1C");
                    s.C=v.C;
                    s.L=v.L;
                    s.D=v.D;
                    s.S=v.S;
                    //(the loss of lock over the daily interval, and its half cycle now)
                    auto li=daily_slipped.find({v.sat,v.l1c});
                    s.lli=((li!=daily_slipped.end())?(li->second&1):0)|(v.lli&2);
                    if(li!=daily_slipped.end())li->second&=~1;
                    sig.push_back(s);
                }
                daily_writer.write(ss.gps_week,t_rx,sig,0);
            }
        }
        //(RTK, at each whole second of the receiver's clock: this epoch's
        //observables, each satellite's arc new with a loss of lock since the
        //last, a gap, a new channel or its half cycle changing, kept until the
        //base's for its time comes)
        if(cfg.base_feed&&(std::abs(t_rx-std::round(t_rx))<1e-6)&&have_fix&&(std::llabs(E-last_sol.sample)<(long long)(2*Fs)))
        {
            RoverEp re;
            re.e.week=ss.gps_week;
            re.e.t=t_rx;
            re.sample=E;
            for(int j=0;j<3;j++)re.approx[j]=last_sol.x[j];
            re.gps_tow=last_sol.gps_tow+(double)(E-last_sol.sample)/Fs;
            re.nsats=(int)last_sol.sats.size();
            re.hdop=last_sol.hdop;
            rtk_arcs.holding=rtk.holding();//(as of the last epoch it's had, a base's latency ago)
            std::vector<int> at;//(rtk_late)
            for(size_t i=0;i<obs.size();i++)
            {
                const ObsValue &o=obs[i];
                Chan &k=*obs_k[i];
                const int lli=k.rtk_lli;
                //(one left out keeps its losses of lock for when it's back,
                //rtk_arc_gap)
                const bool out=(o.l1c&&!cfg.rtk_l1c)||!std::isfinite(o.C);
                if(!out||!(rtk_arcs.gap>0))k.rtk_lli=0;
                at.push_back(out?-1:(int)re.e.obs.size());
                if(out)continue;
                RtkObs x;
                x.sat=o.sat;
                x.C=o.C;
                x.L=o.L;
                x.S=o.S;
                x.D=o.D;
                x.half=(o.lli&2)!=0;
                x.l1c=o.l1c;
                //(an L1C's arc its own, rtk_l1c)
                x.arc=rtk_arcs.epoch(o.sat,o.l1c,t_rx,k.serial,&k,k.last_lock,x.half,(lli&1)!=0,o.S);
                re.e.obs.push_back(x);
            }
            rtk_arcs.done(t_rx);
            //(how often each cause started an arc again: said when they've
            //changed, at most every 10 minutes)
            {
                long long n=rtk_arcs.started+rtk_arcs.moved+rtk_arcs.bridged+rtk_arcs.late;
                for(long long a:rtk_arcs.again)n+=a;
                if(!std::isfinite(rtk_arcs_said_t))rtk_arcs_said_t=t_rx;
                if((n!=rtk_arcs_said)&&(std::abs(std::remainder(t_rx-rtk_arcs_said_t,604800.0))>=600))
                {
                    say(rtk_arcs_line());
                    rtk_arcs_said=n;
                    rtk_arcs_said_t=t_rx;
                }
            }
            if(late_n>0)
            {
                LateEp &l=late_ep(E,obs_k);
                l.rtk=true;
                l.re=std::move(re);
                l.at=std::move(at);
            }
            else
            {
                rtk_rover.push_back(re);
                while(rtk_rover.size()>10)rtk_rover.pop_front();
                rtk_process();
            }
        }
        give_out(E,t_rx,obs,obs_k);
    };

    double next_status=cfg.status_interval;
    double next_snapshot=cfg.snapshot_interval;
    double next_retry=1;//(satellites the searches found, searched for again)
    //what the receiver is doing, for StreamConfig::on_snapshot
    auto snapshot=[&](double t)
    {
        ReceiverSnapshot sn;
        sn.t=t;
        sn.input=src->description();
        sn.fs=Fs;
        sn.leap_seconds=store.gps_utc.valid?store.gps_utc.dt_ls:cfg.leap_seconds;
        sn.first_fix=(first_fix_time>=0)?first_fix_time:NAN;
        sn.solver=cfg.graphic?"graphic":(cfg.kalman?"filter "+cfg.dynamics:"least squares");
        sn.iono=snap_iono;
        //(the state: what it's learnt about this receiver, and the
        //satellites' data it holds, as it would save them now)
        sn.state_dir=cfg.state_dir;
        if(cfg.base_feed)
        {
            sn.rtk=rtk_snap;
            sn.rtk.on=true;
            double bx[3];
            int bid;
            std::string bname,bant;
            if(cfg.base_feed->station(bx,bid,bname,bant))
            {
                ecef_to_lla(bx[0],bx[1],bx[2],sn.rtk.base_lat,sn.rtk.base_lon,sn.rtk.base_height);
                sn.rtk.base_id=bid;
            sn.rtk.base_name=bname;
                sn.rtk.base_antenna=bant;
                //(and whether its phase centre offset is applied, for the RTK tab)
                std::string note;
                cfg.base_feed->antenna_model(&note);
                if(!note.empty())sn.rtk.base_antenna+=(bant.empty()?std::string():std::string("; "))+note;
            }
            cfg.base_feed->caster(sn.rtk.connected,sn.rtk.bytes,sn.rtk.caster_state);
            sn.rtk.datum=cfg.base_feed->datum();
            //(its age now, not the last epoch's; and current only while
            //positions are being given out with it)
            if(std::isfinite(sn.rtk.t))sn.rtk.age+=sn.t-sn.rtk.t;
            sn.rtk.current=sn.rtk.current&&std::isfinite(sn.rtk.t)&&(sn.t-sn.rtk.t<1.5);
            sn.rtk.carried=sn.rtk.current&&rtk_carried(sn.t);
        }
        {
            auto add=[&](const char *key,double v,bool this_run,const WhenLearned &w,double now=NAN)
            {
                ReceiverSnapshot::Learned l;
                l.key=key;
                l.value=v;
                l.this_run=this_run;
                l.week=w.week;
                l.tow=w.tow;
                l.n=w.n;
                l.now=this_run?NAN:now;
                sn.learned.push_back(l);
            };
            if(osc_known)add("oscillator_offset_hz",osc_offset.load(),osc_learnt,osc_when);
            //(the delays: this run's once learnt, else the state's, with what
            //the filters have now while it's settling)
            if(isb_hw_known||std::isfinite(gal_now))add("galileo_minus_gps_m",isb_hw_known?isb_hw:NAN,isb_hw_n>=50,isb_hw_when,gal_now);
            if(bds_hw_known||std::isfinite(bds_now))add("beidou_minus_gps_m",bds_hw_known?bds_hw:NAN,bds_hw_n>=50,bds_hw_when,bds_now);
            if((qzss_avg_n>=50)||std::isfinite(qzss_off_state)||std::isfinite(qzss_now))
                add("qzss_minus_gps_m",(qzss_avg_n>=50)?qzss_avg_run:qzss_off_state,qzss_avg_n>=50,qzss_off_when,qzss_now);
            const double b=l1c_match.b();
            if(std::isfinite(b))add("l1c_minus_ca_m",b,std::isfinite(l1c_match.b_run),l1c_b_when);
            if(cmc_rate!=0)add("lo_minus_sample_clock_hz",cmc_rate/(SPEED_OF_LIGHT/1575.42e6),true,WhenLearned());
            else if(std::isfinite(lo_state))add("lo_minus_sample_clock_hz",lo_state,false,lo_when);
        }
        //GPS time now: from the fix, else the approximate time
        double rx_xyz[3]={0,0,0};
        bool have_pos=false;
        if(have_fix)
        {
            sn.gps_week=ss.gps_week;
            sn.gps_tow=last_sol.gps_tow+(double)(processed-last_sol.sample)/Fs;
            for(int j=0;j<3;j++)rx_xyz[j]=last_sol.x[j];
            have_pos=true;
        }
        else if(approx_tow>=0)
        {
            sn.gps_week=approx_week;
            sn.gps_tow=approx_tow+(double)(processed-start_sample)/Fs;
        }
        if(!have_pos&&have_approx)
        {
            for(int j=0;j<3;j++)rx_xyz[j]=approx_xyz[j];
            have_pos=true;
        }
        if(std::isfinite(sn.gps_tow)&&(sn.gps_tow>=604800))
        {
            sn.gps_tow-=604800;
            sn.gps_week++;
        }
        //(and GPS-UTC then, with a leap second scheduled once its time's come)
        if(store.gps_utc.valid&&(sn.gps_week>0)&&std::isfinite(sn.gps_tow))sn.leap_seconds=store.gps_utc.leap_at(sn.gps_week,sn.gps_tow);
        if(have_fix&&((processed-last_sol.sample)<(long long)(2*Fs)))fill_fix(sn);
        //elevations and azimuths for satellites with no fix of their own yet
        std::map<SatId,std::pair<double,double>> sky_now;
        std::lock_guard<std::mutex> lock(nav_mutex);
        if(have_pos&&(sn.gps_week>0)&&std::isfinite(sn.gps_tow))
            for(const PredictedSat &p:predict_sky(store,almanac,sn.gps_week,sn.gps_tow,rx_xyz,-90,true))sky_now[p.sat]={p.elevation,p.azimuth};
        //(each satellite's row from its channel: its C/A one if it has one,
        //its L1C one's state and C/N0 with it, else its L1C one: QZS-1R's)
        auto sat_row=[&](const Chan &k)
        {
            const ChannelStatus st=k.ch->status();
            ReceiverSnapshot::Sat s;
            s.sat=k.ch->sat();
            s.state=st.locked?(std::isnan(st.tsv)?(st.code_ok?2:1):3):0;
            if(st.locked)s.cn0=st.cn0;
            const bool fresh=(k.el_sample>=0)&&((processed-k.el_sample)<(long long)(2*Fs));
            if(fresh)
            {
                s.el=k.el;
                s.az=k.az;
                s.iono=k.iono;
                s.tropo=k.tropo;
            }
            else
            {
                auto it=sky_now.find(s.sat);
                if(it!=sky_now.end())
                {
                    s.el=it->second.first;
                    s.az=it->second.second;
                }
            }
            s.used=k.in_fix&&sn.fix;
            s.excluded=k.excluded&&sn.fix;
            //(below the elevation mask only if a fix has put it there lately:
            //one left out for another reason (unhealthy, as QZS-7's L1C) never
            //had its elevation against the mask worked out)
            const bool el_lately=(k.el_sample>=0)&&(processed-k.el_sample<(long long)(5*Fs));
            s.masked=(!std::isnan(st.tsv))&&(!k.cn0_in||(have_fix&&el_lately&&!k.el_in));
            if(s.used)s.residual=k.residual;
            if(st.locked)
            {
                s.doppler=st.doppler;
                s.locked_s=st.seconds_locked;
            }
            if((k.last_obs_sample>=0)&&((processed-k.last_obs_sample)<(long long)(2*Fs)))
            {
                s.pseudorange=k.last_obs.C;
                s.carrier=k.last_obs.L;
            }
            const double mv=k.mp.variance(120);
            if(std::isfinite(mv)&&(mv>=0))s.multipath=std::sqrt(mv);
            s.loop=st.pilot_aided?"pilot":st.carrier;
            s.aided=st.aided;
            s.time_from_rx=st.time_from_rx;
            s.nav=k.l1c?k.ch->cnav2_frames_ok():((s.sat.system==System::GPS)?st.subframes:((s.sat.system==System::Galileo)?k.ch->galileo_pages_ok():k.ch->beidou_frames_ok()));
            if(sn.gps_week>0)
            {
                const Ephemeris *e=store.closest(s.sat,sn.gps_week,std::isfinite(sn.gps_tow)?sn.gps_tow:0);
                if(e)
                {
                    s.eph=(e->source=="decoded")?"decoded":((e->source=="state")?"state":"nav file");
                    s.iod=(int)std::lround(e->iode);
                    //(the toe in its system's time: BDT is 14 s behind GPS time)
                    if(std::isfinite(sn.gps_tow))s.eph_age=(sn.gps_tow-system_time_offset(s.sat.system)-e->toe)+604800.0*(sn.gps_week-e->week);
                    s.health=e->health;
                    s.healthy=e->healthy_e1();
                }
            }
            return s;
        };
        std::map<SatId,const Chan*> l1c_of;
        for(const Chan &k:l1c_chans)if(!k.removed)l1c_of[k.ch->sat()]=&k;
        std::set<SatId> with_ca;
        for(const Chan &k:chans)
        {
            if(k.removed)continue;
            ReceiverSnapshot::Sat s=sat_row(k);
            auto it=l1c_of.find(s.sat);
            if(it!=l1c_of.end())
            {
                const ChannelStatus lt=it->second->ch->status();
                s.l1c_state=lt.locked?(std::isnan(lt.tsv)?(lt.code_ok?2:1):3):0;
                if(lt.locked)s.l1c_cn0=lt.cn0;
                //(its L1C channel's own values: the GUI's row of its own)
                const ReceiverSnapshot::Sat l=sat_row(*it->second);
                s.l1c_pr=l.pseudorange;
                s.l1c_carrier=l.carrier;
                s.l1c_doppler=l.doppler;
                s.l1c_locked_s=l.locked_s;
                s.l1c_multipath=l.multipath;
                s.l1c_loop=l.loop;
                s.l1c_aided=l.aided;
                s.l1c_nav=l.nav;
            }
            s.on_l1c=s.used&&k.on_l1c;
            with_ca.insert(s.sat);
            sn.sats.push_back(s);
        }
        for(const auto &kv:l1c_of)
        {
            if(with_ca.count(kv.first))continue;
            ReceiverSnapshot::Sat s=sat_row(*kv.second);
            s.l1c_state=s.state;
            s.l1c_cn0=s.cn0;
            s.l1c_only=true;
            s.on_l1c=s.used;
            sn.sats.push_back(s);
        }
        //(SBAS satellites: where they are from their MT9s, else where they
        //were last run)
        update_sbas_geo();
        double rx_lla[3]={NAN,NAN,NAN};
        if(have_pos)ecef_to_lla(rx_xyz[0],rx_xyz[1],rx_xyz[2],rx_lla[0],rx_lla[1],rx_lla[2]);
        for(const SbasChan &k:sbas_chans)
        {
            if(k.removed)continue;
            const SbasChannel::Status st=k.ch->status();
            ReceiverSnapshot::Sbas b;
            b.prn=k.ch->prn();
            b.cn0=st.cn0;
            b.used=sn.fix&&(sbas_using==b.prn);
            b.locked=st.locked;
            b.holding=st.holding;
            b.seconds=st.seconds;
            b.messages=st.messages;
            if(st.tracking&&std::isfinite(st.freq))b.doppler=cfg.tuner_frequency_offset_for_carrier_aiding-st.freq;
            auto g=sbas_geo.find(b.prn);
            if(g!=sbas_geo.end())
            {
                auto c=sbas_corr.find(b.prn);
                const bool mt9=(c!=sbas_corr.end())&&std::isfinite(c->second.geo_xyz[0])&&((c->second.geo_xyz[0]!=0)||(c->second.geo_xyz[1]!=0));
                b.pos=mt9?"MT9":"state";
                if(have_pos)
                {
                    double range;
                    ecef_to_aer(g->second[0],g->second[1],g->second[2],rx_lla[0],rx_lla[1],rx_lla[2],b.az,b.el,range);
                }
            }
            sn.sbas.push_back(b);
        }
        //(the satellites' data held, and how old: with the time now, above.
        //nav_mutex is held from there on: taking it again here hung the
        //receiver at its first snapshot)
        {
            const bool now_known=(sn.gps_week>0)&&std::isfinite(sn.gps_tow);
            for(const char sc:{'G','E','C','J'})
            {
                ReceiverSnapshot::Held h;
                h.sys=sc;
                auto of=[&](const SatId &id){return (sc=='J')?id.qzss():((sc=='G')?((id.system==System::GPS)&&!id.qzss()):((sc=='E')?(id.system==System::Galileo):(id.system==System::BeiDou)));};
                std::set<SatId> se,sa;
                for(const Ephemeris &e:store.all())
                {
                    if((e.source=="almanac")||!of(e.sat))continue;
                    se.insert(e.sat);
                    if(now_known)
                    {
                        const double age=(sn.gps_tow-e.toe-system_time_offset(e.sat.system))+604800.0*(sn.gps_week-e.week);
                        if(!std::isfinite(h.eph_age)||(std::abs(age)<std::abs(h.eph_age)))h.eph_age=age;
                    }
                }
                for(const Almanac &a:almanac.all())
                {
                    if(!of(a.sat))continue;
                    sa.insert(a.sat);
                    if(now_known)
                    {
                        const double age=(sn.gps_tow-a.toa)+604800.0*(sn.gps_week-a.week);
                        if(!std::isfinite(h.alm_age)||(std::abs(age)<std::abs(h.alm_age)))h.alm_age=age;
                    }
                }
                h.ephemerides=(int)se.size();
                h.almanacs=(int)sa.size();
                sn.held.push_back(h);
            }
        }
        cfg.on_snapshot(sn);
    };
    auto status_line=[&](double t)
    {
        std::string line=fmt("%7.1f s ",t);
        if(have_fix&&((processed-last_sol.sample)<(long long)(2*Fs)))line+=fmt(" %.7f %.7f %.1fm msl %.1fm hdop %.1f %d sats",last_lla[0],last_lla[1],last_lla[2],last_lla[2]-geoid_height_egm96(last_lla[0],last_lla[1]),last_sol.hdop,(int)last_sol.sats.size());
        else line+=" no fix";
        if(cfg.decode_nav)
        {
            std::lock_guard<std::mutex> lock(nav_mutex);
            int eg=0,ee=0,ej=0,ec=0;
            for(const Ephemeris &e:store.all())(e.sat.qzss()?ej:((e.sat.system==System::GPS)?eg:((e.sat.system==System::BeiDou)?ec:ee)))++;
            line+=fmt(" | eph %dG %dE",eg,ee)+(ej?fmt(" %dJ",ej):std::string())+(ec?fmt(" %dC",ec):std::string())+fmt(" alm %dG %dE",almanac.count(System::GPS),almanac.count(System::Galileo));
        }
        line+=" |";
        for(const Chan &k:chans)
        {
            if(k.removed)continue;
            ChannelStatus st=k.ch->status();
            //* in the last fix, + has a time but its code is still being
            //checked, e below the elevation mask, c below the C/N0 mask,
            //. has a time but isn't in the fix (an outlier, or its
            //measurements aren't usable now)
            const char *mark="";
            if(!std::isnan(st.tsv))
            {
                if(!st.code_ok)mark="+";
                else if(k.in_fix)mark="*";
                else if(!k.cn0_in)mark="c";
                else if(have_fix&&!k.el_in)mark="e";
                else mark=".";
            }
            if(st.locked)line+=fmt(" %s %.0f%s",k.ch->sat().str().c_str(),st.cn0,mark);
            else line+=" "+k.ch->sat().str()+(st.searching?" ?":" -");
        }
        //(SBAS: *n its corrections are in the fix, for n satellites' clocks and orbits)
        for(const SbasChan &k:sbas_chans)
        {
            if(k.removed)continue;
            const SbasChannel::Status st=k.ch->status();
            line+=fmt(" S%d ",k.ch->prn())+(std::isfinite(st.cn0)?fmt("%.0f",st.cn0):std::string("-"));
            if(have_fix&&(sbas_using==k.ch->prn()))line+=fmt("*%d",last_sol.sbas_sats);
        }
        say(line);
    };

    //the latest samples, for searching for new satellites and again for ones
    //the searches found (the last recent_keep of recent_buf, trimmed now and
    //then rather than every chunk)
    std::vector<cf> recent_buf;
    const size_t recent_keep=std::max(search_need,(size_t)(Fs/10));
    auto recent_n=[&](){return std::min(recent_buf.size(),recent_keep);};
    auto recent_ptr=[&](){return recent_buf.data()+(recent_buf.size()-recent_n());};
    //Search again close to found satellites on the latest samples: a search
    //takes seconds, and its weak satellites are too weak for a channel's own
    //search of one block. Close to each one's frequency (a bin either way
    //for the search's error, and the Doppler's change since: under 1 Hz a
    //second), every code phase, and the peak where its code has got to
    //(carried forward at its code's rate, (1+(tuner-f)/L1) times the
    //nominal; not another, a stronger satellite's cross-correlation in the
    //same bin). Knowing so nearly where it is, a peak needn't stand out from
    //every other cell's noise, just those few's. A few bins: a tenth of a
    //second. Those found are updated to start from the latest samples
    //(a search's finds, done on a snapshot seconds ago, found again on the
    //latest samples about where they should be now)
    auto refresh_with=[&](const SignalDef &sig,NoncoherentSearch::Settings set,std::vector<Found*> &sys)
    {
        const long long recent_first=processed-(long long)recent_n()+1;
        if(recent_n()<NoncoherentSearch::samples_needed(sig,Fs,set))return;
        const double bin=(double)sig.prns_per_second/set.coherent_prns;
        double lo=INFINITY,hi=-INFINITY,age=0;
        for(const Found *f:sys)
        {
            lo=std::min(lo,f->freq);
            hi=std::max(hi,f->freq);
            age=std::max(age,(recent_first-f->block_start)/Fs);
        }
        const double margin=bin+std::max(0.0,age);
        set.center_hz=0.5*(lo+hi);
        set.half_width_hz=0.5*(hi-lo)+margin;
        NoncoherentSearch ns;
        ns.prepare(sig,Fs,set,recent_ptr(),recent_n(),&pool);
        const int spp=(int)std::lround(Fs/sig.prns_per_second);
        for(Found *f:sys)
        {
            const double d=(double)(recent_first-f->block_start);
            const double code_rate=(set.tuner_hz-f->freq-code_lo_hz)/1575.42e6;
            const double expect=octave_mod((f->chip-1)-d-d*code_rate,(double)spp);
            //(a 20 Hz frequency error moves the code 0.1 samples a second)
            const double tol=6+0.3*d/Fs;
            const double cells=(2*margin/bin+1)*(2*tol+1)*ns.settings().fft_len/spp;
            const double thr=ns.threshold(1e-3,cells);
            for(const NoncoherentSearch::Result &r:ns.peaks(f->id.prn,f->freq,margin,4))
            {
                const double off=std::abs(octave_mod(r.code_phase-expect+spp/2.0,(double)spp)-spp/2.0);
                if((r.stat<thr)||(off>tol))continue;
                f->freq=r.freq;
                f->chip=r.chip;
                f->corr=std::max(r.corr,1e-12);
                f->block_start=recent_first;
                break;
            }
        }
    };
    auto refresh=[&](std::vector<Found*> &these)
    {
        if(these.empty())return;
        for(int s=0;s<3;s++)
        {
            std::vector<Found*> sys;
            for(Found *f:these)if(f->id.system==sys_of(s))sys.push_back(f);
            if(sys.empty())continue;
            refresh_with(signal_for(sys_of(s)),sky_settings(s),sys);
        }
    };
    double first_lock_time=-1;
    //a channel tracking another satellite's signal (its nav data says so, or
    //it's at a much stronger one's Doppler): dropped, with the ephemerides it
    //decoded that are another satellite's orbit, and not added again for 2
    //minutes
    auto drop_impostor=[&](const SatId &id,const std::string &why)
    {
        const double t=(processed-start_sample+1)/Fs;
        bool had=false;
        for(Chan &k:chans)if(!k.removed&&(k.ch->sat()==id))
        {
            k.removed=true;
            had=true;
        }
        dropped_at[id]=t;
        banned_until[id]=t+120;
        int n=0;
        {
            std::lock_guard<std::mutex> lock(nav_mutex);
            const std::vector<Ephemeris> all=store.all();
            n=store.remove_if([&](const Ephemeris &x)
            {
                if(!(x.sat==id)||(x.source!="decoded"))return false;
                for(const Ephemeris &o:all)if(!(o.sat==id)&&same_orbit(x,o))return true;
                const double d=ephemeris_vs_almanac(x,almanac);
                return std::isfinite(d)&&(d>not_its_own_m);
            });
            //(its nav data so far isn't its own either)
            if(id.system==System::Galileo)gal_parsers.erase(id.prn);
            else if(id.system==System::GPS)gps_parsers.erase(id.prn);
        }
        if(had||n)say(id.str()+" "+why+": it's tracking another satellite's signal, so it's dropped"+(n?fmt(" (and %d ephemeris%s it decoded)",n,(n==1)?"":"es"):std::string()));
    };
    //cross-correlations: a satellite's code correlates with another's at
    //about -24 dB (GPS's), so beside a strong one a channel can lock on that
    //one's signal: at its Doppler (or a whole kHz from it, GPS's 1 ms code)
    //and 20 dB or more weaker. One that stays there for 2 s isn't its own
    //satellite, unless the last fix had it where it should be
    std::map<SatId,double> xcorr_since;
    double last_xcorr_check=-1;
    auto check_xcorr=[&]
    {
        const double t=(processed-start_sample+1)/Fs;
        if(t-last_xcorr_check<0.5)return;
        last_xcorr_check=t;
        struct L
        {
            SatId id;
            ChannelStatus s;
            bool own;//(at the Doppler its own orbit says)
        };
        std::vector<L> locked;
        for(const Chan &k:chans)
        {
            if(k.removed)continue;
            const ChannelStatus s=k.ch->status();
            if(!s.locked||!std::isfinite(s.doppler)||(s.cn0<=0))continue;
            const bool own=std::isfinite(k.aid_doppler)&&(t-k.aid_t<2)&&(std::abs(s.doppler-k.aid_doppler)<20);
            locked.push_back({k.ch->sat(),s,own});
        }
        std::set<SatId> in_fix;
        if(have_fix)for(const SatId &x:last_sol.sats)in_fix.insert(x);
        std::set<SatId> now;
        std::vector<std::pair<SatId,std::string>> drop;
        for(const L &a:locked)
        {
            if(in_fix.count(a.id)||a.own)continue;
            for(const L &b:locked)
            {
                if((a.id==b.id)||(a.id.system!=b.id.system)||(b.s.cn0-a.s.cn0<10))continue;
                double df=a.s.doppler-b.s.doppler;
                if(a.id.system==System::GPS)df-=1000*std::round(df/1000);
                if(std::abs(df)>3)continue;
                now.insert(a.id);
                auto it=xcorr_since.find(a.id);
                if(it==xcorr_since.end())xcorr_since[a.id]=t;
                else if(t-it->second>=2)drop.push_back({a.id,fmt("is at %s's Doppler and %.0f dB weaker",b.id.str().c_str(),b.s.cn0-a.s.cn0)});
                break;
            }
        }
        for(auto it=xcorr_since.begin();it!=xcorr_since.end();)
        {
            if(!now.count(it->first))it=xcorr_since.erase(it);
            else ++it;
        }
        for(const auto &x:drop)
        {
            xcorr_since.erase(x.first);
            drop_impostor(x.first,x.second);
        }
    };
    //several GPS channels on one line: two or more PRNs locked within 3 Hz
    //of each other (or whole kHz apart: a line correlates with every C/A
    //code at its 1 kHz lines), within 10 dB, for 5 s, none on its
    //satellite's bits and none with a subframe. Not satellites: another
    //satellite's cross-correlations that no channel is tracking (an
    //RTL-SDR's warm start with its oscillator's offset outside the windows
    //had two GPS channels on one at 20-31 dB-Hz), or an interferer. Each
    //searches again where its orbit and the oscillator's offset put it, or
    //is dropped. (check_xcorr is for one 10 dB or more under the other)
    std::map<SatId,double> line_since;
    double last_line_check=-1;
    auto check_line=[&]
    {
        const double t=(processed-start_sample+1)/Fs;
        if(t-last_line_check<0.5)return;
        last_line_check=t;
        struct L
        {
            Chan *k;
            ChannelStatus s;
        };
        std::vector<L> cand;
        for(Chan &k:chans)
        {
            if(k.removed||(k.ch->sat().system!=System::GPS))continue;
            const ChannelStatus s=k.ch->status();
            if(!s.locked||!std::isfinite(s.doppler)||(s.cn0<=0)||(s.subframes>0)||!std::strcmp(s.carrier,"bits"))continue;
            cand.push_back({&k,s});
        }
        std::set<SatId> now;
        std::vector<std::pair<Chan*,std::string>> act;
        for(const L &a:cand)for(const L &b:cand)
        {
            const SatId ia=a.k->ch->sat(),ib=b.k->ch->sat();
            if((ia==ib)||(std::abs(a.s.cn0-b.s.cn0)>=10))continue;
            double df=a.s.doppler-b.s.doppler;
            df-=1000*std::round(df/1000);
            if(std::abs(df)>3)continue;
            now.insert(ia);
            auto it=line_since.find(ia);
            if(it==line_since.end())line_since[ia]=t;
            else if(t-it->second>=5)act.push_back({a.k,fmt("sits on one line with %s (%.0f Hz, %.0f and %.0f dB-Hz, neither on its bits)",ib.str().c_str(),a.s.doppler,a.s.cn0,b.s.cn0)});
            break;
        }
        for(auto it=line_since.begin();it!=line_since.end();)
        {
            if(!now.count(it->first))it=line_since.erase(it);
            else ++it;
        }
        if(act.empty())return;
        std::vector<PredictedSat> pn;
        if(osc_known)
        {
            std::lock_guard<std::mutex> lock(nav_mutex);
            if(have_fix&&(ss.gps_week>0))pn=predict_sky(store,almanac,ss.gps_week,last_sol.gps_tow+(double)(processed-last_sol.sample)/Fs,last_sol.x,-90);
            else if(have_rx_approx&&(approx_week>0)&&(approx_tow>=0))pn=predict_sky(store,almanac,approx_week,approx_tow+t,rx_approx_xyz,-90);
        }
        for(const auto &x:act)
        {
            Chan &k=*x.first;
            const SatId id=k.ch->sat();
            line_since.erase(id);
            bool again=false;
            for(const PredictedSat &p:pn)if(p.sat==id)
            {
                double v[3];
                rx_velocity(v);
                const double want=p.doppler+own_hz(v,p.azimuth,p.elevation)+osc_offset;
                k.ch->search_again(cfg.tuner_frequency_offset_for_carrier_aiding-want,cfg.warm_window_known_hz,x.second+": not a satellite, searching where its orbit puts it");
                again=true;
            }
            if(again)continue;
            if(k.fixed)
            {
                //(one asked for: its whole window again)
                k.ch->search_again(cfg.tuner_frequency_offset_for_carrier_aiding-(osc_known?osc_offset.load():0.0),cfg.search_max_hz,x.second+": not a satellite, searching again");
                continue;
            }
            k.removed=true;
            dropped_at[id]=t;
            say(id.str()+" "+x.second+": not a satellite, so it's dropped");
        }
    };
    //a satellite the live search found: not one predicted below where
    //satellites are tracked from (with a fix), not one the almanac doesn't
    //have (GPS's and Galileo's, once it has most of them: a false alarm),
    //not one just dropped as an impostor, and not one at a strong tracked
    //satellite's frequency (its code's cross-correlation with that one's:
    //the search can't tell, as it doesn't look for the tracked satellites)
    std::map<SatId,double> el_now;//(with a fix: every satellite's elevation, for the search's finds)
    std::set<SatId> at_freq_said;//(found where its orbit put it, but at a strong one's frequency: said once)
    auto find_wanted=[&](const Found &f)->bool
    {
        const double t=(processed-start_sample+1)/Fs;
        auto b=banned_until.find(f.id);
        if((b!=banned_until.end())&&(t<b->second))return false;
        auto d=dropped_at.find(f.id);
        if((d!=dropped_at.end())&&(t-d->second<hold_off(f.id)))return false;
        for(const Chan &k:chans)
        {
            if(k.removed||(k.ch->sat().system!=f.id.system))continue;
            const ChannelStatus s=k.ch->status();
            if(!s.locked||(s.cn0<40))continue;
            double df=f.freq-s.freq_offset;
            if(f.id.system==System::GPS)df-=1000*std::round(df/1000);
            if(std::abs(df)<60)
            {
                //(one found where its orbit puts it can be at a strong
                //one's frequency by chance too, for a few minutes as their
                //Dopplers move apart: said, to see how often)
                if(f.predicted&&at_freq_said.insert(f.id).second)
                    say(fmt("%s: found where its %s puts it, but within 60 Hz of %s's frequency%s (maybe its cross-correlation): not added yet (not said again)",
                            f.id.str().c_str(),f.from_alm?"almanac":"ephemeris",k.ch->sat().str().c_str(),(f.id.system==System::GPS)?" or a whole kHz from it":""));
                return false;
            }
        }
        if(!have_fix)return true;
        auto e=el_now.find(f.id);
        if(e!=el_now.end())return e->second>=track_from;
        const bool gps=(f.id.system==System::GPS)&&!f.id.qzss();
        if(gps||(f.id.system==System::Galileo))return almanac.count(f.id.system)<20;
        return true;
    };
    //(live: channels dropped are let go at the end of the chunk, their
    //summary and result kept for the end. Over days satellites come and go
    //and are searched for again, and each kept its channel, buffers and all)
    std::vector<std::string> retired_lines;
    std::vector<ChannelResult> retired_results;
    auto summarise=[&](Chan &k)->std::vector<std::string>
    {
        std::vector<std::string> lines;
        auto line=[&](const std::string &x){lines.push_back(x);};
        ChannelResult &cr=k.result;
        cr.tows=k.ch->tows;
        cr.prn_points=k.ch->prn_points;
        cr.logs=k.ch->logs;
        ChannelStatus st=k.ch->status();
        cr.locked=st.locked;
        cr.cn0=st.cn0;
        std::string name=k.ch->sat().str();
        std::string extra=k.removed?" (dropped)":"";
        if(st.side_peak_jumps)extra+=fmt(", moved off a BOC side peak %d time%s",st.side_peak_jumps,(st.side_peak_jumps==1)?"":"s");
        if(st.tlm_slips)extra+=fmt(", %d half cycle slip%s from its TLM or HOW (--ca-half-tlm)",st.tlm_slips,(st.tlm_slips==1)?"":"s");
        if(k.ch->sat().system==System::GPS)
        {
            line(fmt("%s: %d subframes found, %d epochs with a transmission time, C/N0 %.1f dB-Hz",name.c_str(),(int)cr.tows.size(),k.measurement_count,st.cn0)+extra);
        }
        else if(k.ch->sat().system==System::BeiDou)
        {
            const int fo=k.ch->beidou_frames_ok(),fb=k.ch->beidou_frames_bad(),fa=k.ch->beidou_frames_added();
            line(fmt("%s: B1C pilot%s, ",name.c_str(),st.pilot?" PLL":"")+fmt("%d B-CNAV1 frames decoded",fo)+(fb?fmt(" (%d not",fb)+(fa?fmt(": subframe 2 from them added up %d times)",fa):std::string(")")):std::string())+
                fmt(", %d epochs with a transmission time",k.measurement_count)+(st.time_from_rx?" (the receiver's)":"")+fmt(", C/N0 %.1f dB-Hz",st.cn0)+extra);
        }
        else
        {
            cr.galileo=k.ch->galileo_bits();
            std::string inav=fmt("%d I/NAV pages",k.ch->galileo_pages_ok())+fmt(", %d epochs with a transmission time",k.measurement_count);
            if(!k.ch->keep_history)line(fmt("%s: pilot (E1-C)%s, ",name.c_str(),st.pilot?" PLL":"")+inav+fmt(", C/N0 %.1f dB-Hz",st.cn0)+extra);
            else if(!cr.galileo.error.empty())line(name+": "+cr.galileo.error+" to check the secondary code, "+inav+extra);
            else line(fmt("%s: pilot (E1-C) CS25 secondary code found in %d of %d periods, ",name.c_str(),cr.galileo.code_matches,cr.galileo.code_periods)+inav+fmt(", C/N0 %.1f dB-Hz",st.cn0)+extra);
            if(cfg.print_galileo_bits&&cr.galileo.error.empty())
            {
                line("  some data in 25 bit blocks");
                for(const std::string &b:galileo_25_bit_blocks(cr.galileo.bits))line("  "+b);
            }
        }
        return lines;
    };
    auto let_go_dropped=[&]
    {
        if(!live)return;
        bool any=false;
        for(Chan &k:chans)if(k.removed)
        {
            for(const std::string &l:summarise(k))retired_lines.push_back(l);
            k.result.measurements.clear();
            retired_results.push_back(k.result);
            any=true;
        }
        if(any)chans.erase(std::remove_if(chans.begin(),chans.end(),[](const Chan &k){return k.removed;}),chans.end());
    };
    //(every 10 minutes: ephemerides more than a day from now let go, BeiDou's
    //2, as the searches use them that long. Galileo's come every 10 minutes:
    //kept, a day was 1,800 of them, and the sky's worked out from them all
    //every second)
    double last_prune=-1e9;
    auto prune_ephemerides=[&]
    {
        const double t=(processed-start_sample+1)/Fs;
        if((t-last_prune<600)||!have_fix||(ss.gps_week<=0))return;
        last_prune=t;
        const double now=last_sol.gps_tow+(double)(processed-last_sol.sample)/Fs;
        const int week=ss.gps_week;
        int n=0;
        {
            std::lock_guard<std::mutex> lock(nav_mutex);
            n=store.remove_if([&](const Ephemeris &e)
            {
                const double age=std::abs((now-e.toe)+604800.0*(week-e.week));
                return age>((e.sat.system==System::BeiDou)?2*86400.0:86400.0);
            });
        }
        if(n&&cfg.verbose)say(fmt("let go of %d ephemerides more than a day old",n));
    };
    //the state for next time: the nav data (ephemerides from the last day),
    //the almanacs, the fix and the oscillator offset. At the end, and live
    //every 10 minutes too: the mini PC reset three times in a night with no
    //warning, and each run's state went with it (a run of 35 minutes left
    //the state as it was before, with the 21 ephemerides of other
    //satellites' signals it had to leave out at every start). Each file is
    //written beside the old one and renamed over it, so a reset part way
    //through leaves the old file, not half of a new one
    auto save_state=[&](const EphemerisStore &nav,const AlmanacStore &alm,double elapsed)->bool
    {
        std::error_code ec;
        std::filesystem::create_directories(cfg.state_dir,ec);
        int week_now=ss.gps_week;
        double tow_now=have_fix?last_sol.gps_tow+(double)(processed-last_sol.sample)/Fs:((approx_tow>=0)?approx_tow+elapsed:NAN);
        if(!have_fix&&(approx_tow>=0))week_now=approx_week;
        EphemerisStore keep;
        for(const Ephemeris &e:nav.all())
        {
            if(e.source=="almanac")continue;
            if(std::isfinite(tow_now)&&(week_now>0)&&(std::abs((tow_now-e.toe)+604800.0*(week_now-e.week))>86400))continue;
            keep.add(e);
        }
        keep.gps_iono=nav.gps_iono;
        keep.gal_iono=nav.gal_iono;
        keep.gps_utc=nav.gps_utc;
        keep.gal_utc=nav.gal_utc;
        keep.bds_utc=nav.bds_utc;
        keep.ggto=nav.ggto;
        keep.bgto_gps=nav.bgto_gps;
        keep.bgto_gal=nav.bgto_gal;
        keep.bds_iono=nav.bds_iono;
        auto put=[&](const char *name,const std::function<bool(const std::string &)> &write)->bool
        {
            const std::string path=cfg.state_dir+"/"+name,tmp=path+".new";
            std::error_code e2;
            if(!write(tmp))
            {
                std::filesystem::remove(tmp,e2);
                return false;
            }
            sync_file(tmp);
            std::filesystem::rename(tmp,path,e2);
            return !e2;
        };
        bool ok=true;
        //(RINEX 4: each system's messages as they were, BeiDou's BDGIM and
        //BGTO with them. An older state, RINEX 3, still reads)
        if(keep.size()>0)ok&=put("ephemerides.rnx",[&](const std::string &f){std::string err;return write_rinex4_nav(f,keep,err);});
        update_sbas_geo();
        if(!sbas_geo.empty())ok&=put("sbas_geo.txt",[&](const std::string &fn)
        {
            FILE *f=fopen(fn.c_str(),"w");
            if(!f)return false;
            for(const auto &kv:sbas_geo)fprintf(f,"%d %.1f %.1f %.1f\n",kv.first,kv.second[0],kv.second[1],kv.second[2]);
            return fclose(f)==0;
        });
        for(System sys:{System::GPS,System::Galileo,System::BeiDou})
        {
            if(!alm.count(sys))continue;
            const char *name=(sys==System::GPS)?"almanac_gps.txt":((sys==System::Galileo)?"almanac_gal.txt":"almanac_bds.txt");
            ok&=put(name,[&](const std::string &f){return alm.save_yuma(f,sys);});
        }
        const double l1c_b_save=l1c_match.b();
        if(have_fix||osc_known||have_last_fix||isb_hw_known||bds_hw_known||std::isfinite(l1c_b_save))
        {
            ok&=put("last_fix.txt",[&](const std::string &fn)
            {
                FILE *f=fopen(fn.c_str(),"w");
                if(!f)return false;
                const double *lla=have_fix?last_lla:last_fix_lla;
                if(have_fix||have_last_fix)fprintf(f,"position %.9f %.9f %.3f\n",lla[0],lla[1],lla[2]);
                if(have_fix)fprintf(f,"time %d %.3f\n",ss.gps_week,last_sol.gps_tow);
                //(each learned value then when it was measured and from how
                //many, which older receivers leave unread)
                auto when=[](const WhenLearned &w)->std::string
                {
                    if((w.week<=0)||!std::isfinite(w.tow))return "";
                    char b[64];
                    snprintf(b,sizeof(b)," %d %.0f %d",w.week,w.tow,w.n);
                    return b;
                };
                if(osc_known)fprintf(f,"oscillator_offset_hz %.1f%s\n",osc_offset.load(),when(osc_when).c_str());
                if(isb_hw_known)fprintf(f,"galileo_minus_gps_m %.2f %.0f%s\n",isb_hw,cfg.tuner_frequency_offset_for_carrier_aiding,when(isb_hw_when).c_str());
                if(bds_hw_known)fprintf(f,"beidou_minus_gps_m %.2f %.0f%s\n",bds_hw,cfg.tuner_frequency_offset_for_carrier_aiding,when(bds_hw_when).c_str());
                //(the SDR's LO against its sample clock, with its tuning:
                //this run's after 30 s from 4 or more satellites, else the
                //state's)
                {
                    const bool lo_now=(cmc_slopes>=4)&&((double)(processed-start_sample)/Fs>=30);
                    const double lo_save=lo_now?cmc_rate/(SPEED_OF_LIGHT/1575.42e6):lo_state;
                    const WhenLearned lw=(lo_now&&have_fix)?WhenLearned{ss.gps_week,last_sol.gps_tow,cmc_slopes}:lo_when;
                    if(std::isfinite(lo_save))fprintf(f,"lo_minus_sample_clock_hz %.2f %.2f %.0f%s\n",lo_save,cfg.tuner_frequency_offset_for_carrier_aiding,Fs,when(lw).c_str());
                }
                //(QZSS's: this run's once it's had a minute of fixes, else the state's)
                if(qzss_avg_n>=50)fprintf(f,"qzss_minus_gps_m %.3f%s\n",qzss_avg_run,when(qzss_off_when).c_str());
                else if(std::isfinite(qzss_off_state))fprintf(f,"qzss_minus_gps_m %.3f%s\n",qzss_off_state,when(qzss_off_when).c_str());
                if(std::isfinite(l1c_b_save))fprintf(f,"l1c_minus_ca_m %.3f %.0f%s\n",l1c_b_save,cfg.tuner_frequency_offset_for_carrier_aiding,when(l1c_b_when).c_str());
                for(const auto &kv:l1c_match.sat_offsets())fprintf(f,"l1c_satellite_m %s %.3f\n",kv.first.str().c_str(),kv.second);
                return fclose(f)==0;
            });
        }
        //(--rtk-known saved: the place of this run's long static hold; one
        //found wrong since, none)
        if(std::isfinite(rtk_known_lla[0]))ok&=put("rtk_known.txt",[&](const std::string &fn)
        {
            FILE *f=fopen(fn.c_str(),"w");
            if(!f)return false;
            fprintf(f,"position %.9f %.9f %.4f\n",rtk_known_lla[0],rtk_known_lla[1],rtk_known_lla[2]);
            return fclose(f)==0;
        });
        else if(rtk_known_gone)
        {
            std::error_code e2;
            std::filesystem::remove(cfg.state_dir+"/rtk_known.txt",e2);
        }
        return ok;
    };
    //(StreamConfig::on_nav: the ephemeris nearest now of each satellite tracked)
    double last_nav_out=-1e9;
    auto nav_out_now=[&]
    {
        const double t=(processed-start_sample+1)/Fs;
        if(!cfg.on_nav||!have_fix||(ss.gps_week<=0)||(t-last_nav_out<cfg.nav_every_s))return;
        last_nav_out=t;
        const double tw=last_sol.gps_tow+(double)(processed-last_sol.sample)/Fs;
        std::vector<Ephemeris> eph;
        {
            std::lock_guard<std::mutex> lock(nav_mutex);
            auto add=[&](const SatId &id)
            {
                bool dup=false;
                for(const Ephemeris &e:eph)dup|=(e.sat==id);
                if(dup)return;
                const Ephemeris *e=store.closest(id,ss.gps_week,tw-system_time_offset(id.system));
                //(only one that's still good: within 2 hours of now, as the
                //positions use. The nearest a satellite had could be the
                //state's from the day before, and an RTCM base sent G06's,
                //20 hours old, to whoever was listening)
                //(the messages carry LNAV's form: a satellite with CNAV-2's
                //alone, QZS-1R, has it fitted to that)
                if(e&&(e->source!="almanac")&&(std::abs((tw-system_time_offset(id.system)-e->toe)+604800.0*(ss.gps_week-e->week))<=7200))
                    eph.push_back(e->cnav2?lnav_of_cnav2(*e):*e);
            };
            for(const Chan &k:chans)if(!k.removed)add(k.ch->sat());
            for(const Chan &k:l1c_chans)if(!k.removed)add(k.ch->sat());
        }
        cfg.on_nav(eph);
    };
    double last_state_save=0;
    bool said_state_failed=false;
    auto save_state_now=[&]
    {
        const double t=(processed-start_sample+1)/Fs;
        if(!live||cfg.state_dir.empty()||(cfg.state_every_s<=0)||(t-last_state_save<cfg.state_every_s))return;
        last_state_save=t;
        EphemerisStore nav;
        AlmanacStore alm;
        {
            std::lock_guard<std::mutex> lock(nav_mutex);
            nav=store;
            alm=almanac;
        }
        if(!save_state(nav,alm,t)&&!said_state_failed)
        {
            said_state_failed=true;
            say("couldn't save all the state to "+cfg.state_dir);
        }
        else if(cfg.verbose)say("saved the state to "+cfg.state_dir);
    };
    //with a fix, every 5 s: where every satellite is (its ephemeris, else
    //the almanac: one an ephemeris is too old for is still placed), and the
    //channels of ones that have set below where satellites are tracked from
    //dropped (2 degrees under it, but not below the horizon by more than
    //half a degree)
    double last_sky_el=-1e9;
    auto update_sky=[&]
    {
        const double t=(processed-start_sample+1)/Fs;
        if(!have_fix||(ss.gps_week<=0)||(t-last_sky_el<5))return;
        last_sky_el=t;
        {
            std::lock_guard<std::mutex> lock(nav_mutex);
            const double tw=last_sol.gps_tow+(double)(processed-last_sol.sample)/Fs;
            el_now.clear();
            for(const PredictedSat &p:predict_sky(store,almanac,ss.gps_week,tw,last_sol.x,-90))el_now[p.sat]=p.elevation;
        }
        const double drop_below=std::max(track_from-2,-0.5);
        for(Chan &k:chans)
        {
            if(k.removed||k.fixed)continue;
            auto e=el_now.find(k.ch->sat());
            if((e==el_now.end())||(e->second>=drop_below))continue;
            k.removed=true;
            dropped_at[k.ch->sat()]=t;
            say(fmt("dropping %s: it's %.0f degrees up, below the %.0f satellites are tracked from",k.ch->sat().str().c_str(),e->second,track_from));
        }
    };
    //samples dropped as the processing couldn't keep up: said at once the
    //first time, then added up and said at most every 5 s (drop_report.h)
    DropReport drops;
    auto wall_now=[]{return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();};
    auto say_drops=[&](bool all)
    {
        const std::string l=drops.due(wall_now(),all);
        if(!l.empty())say(l);
    };
    auto process_chunk=[&](Chunk &c)
    {
        if(c.gap)
        {
            long long gap_end=c.first+(long long)c.gap-1;
            std::vector<std::string> lost_lock;
            for(Chan &k:chans)
            {
                if(k.removed||(gap_end<k.start))continue;
                long long from=std::max(c.first,k.start);
                if(k.ch->skip_samples((size_t)(gap_end-from+1),true))lost_lock.push_back(k.ch->sat().str());
            }
            for(SbasChan &k:sbas_chans)
            {
                if(k.removed||(gap_end<k.start))continue;
                k.ch->skip((size_t)(gap_end-std::max(c.first,k.start)+1));
            }
            //(and the L1C channels: their samples counted on as if there were
            //none missing put every later measurement the gap out)
            for(Chan &k:l1c_chans)
            {
                if(k.removed||(gap_end<k.start))continue;
                k.ch->skip_samples((size_t)(gap_end-std::max(c.first,k.start)+1),true);
            }
            for(Chan &k:chans)
            {
                k.pref_tail.clear();
                k.pref_tail_lock=-1;
            }
            processed=gap_end;
            recent_buf.clear();
            drops.add(1000.0*c.gap/Fs,lost_lock);
            say_drops(false);
            return;
        }
        //(drops not said yet: said once it's 5 s since the last were)
        say_drops(false);
        const long long n=(long long)c.s.size();
        const long long end=c.first+n-1;
        //(a C/A channel whose satellite's L1C pilot is confirmed, Chan::l1c_ok,
        //takes its carrier from the pilot's measurements over the same
        //samples: it goes after the L1C channels, in a second pass)
        std::map<SatId,Chan*> pilot_of;
        if(cfg.l1c_aiding)for(Chan &k:l1c_chans)if(!k.removed&&k.l1c_ok)pilot_of[k.ch->sat()]=&k;
        std::vector<char> later(chans.size(),0);
        std::vector<Chan*> second;
        for(size_t i=0;i<chans.size();i++)
        {
            Chan &k=chans[i];
            if(k.removed||(end<k.start)||!pilot_of.count(k.ch->sat()))continue;
            later[i]=1;
            second.push_back(&k);
        }
        //(joint_l1c_pll: each L1C channel is given its satellite's C/A
        //channel's code NCO and bit timing before it runs, from the last
        //chunk: its pilot's PLL correlates C/A on the same samples)
        if(cfg.joint_l1c_pll)
        {
            std::map<SatId,Chan*> ca_of;
            for(Chan &k:chans)if(!k.removed)ca_of[k.ch->sat()]=&k;
            for(Chan &k:l1c_chans)
            {
                if(k.removed)continue;
                auto it=ca_of.find(k.ch->sat());
                long long s=0;
                double ph=0,rate=0,cn0=0;
                int place=-1;
                if((it!=ca_of.end())&&it->second->ch->joint_ca_state(s,ph,rate,cn0,place))
                    k.ch->set_joint_ca(s,ph,rate,cn0,place);
                else k.ch->clear_joint_ca();
            }
        }
        pool.run((int)(chans.size()+sbas_chans.size()+l1c_chans.size()),[&](int i)
        {
            if(i>=(int)(chans.size()+sbas_chans.size()))
            {
                Chan &k=l1c_chans[(size_t)i-chans.size()-sbas_chans.size()];
                if(k.removed||(end<k.start))return;
                long long off=std::max(0LL,k.start-c.first);
                k.ch->push(c.s.data()+off,(size_t)(n-off));
                return;
            }
            if(i>=(int)chans.size())
            {
                SbasChan &k=sbas_chans[(size_t)i-chans.size()];
                if(k.removed||(end<k.start))return;
                long long off=std::max(0LL,k.start-c.first);
                k.ch->push(c.s.data()+off,(size_t)(n-off));
                return;
            }
            Chan &k=chans[i];
            if(k.removed||(end<k.start)||later[i])return;
            long long off=std::max(0LL,k.start-c.first);
            k.ch->push(c.s.data()+off,(size_t)(n-off));
        });
        for(Chan &k:l1c_chans)
        {
            if(k.removed)continue;
            const std::vector<Measurement> ms=k.ch->take_measurements();
            k.fresh.insert(k.fresh.end(),ms.begin(),ms.end());
        }
        //(the pilot's points: its usable measurements in the lock it was
        //confirmed in, with the last two from the chunk before for the block
        //that starts there)
        for(Chan *kp:second)
        {
            Chan &k=*kp;
            Chan &p=*pilot_of[k.ch->sat()];
            int lock=-1;
            for(auto it=p.fresh.rbegin();it!=p.fresh.rend();++it)if(it->usable&&it->half_cycle){lock=it->lock_id;break;}
            if((lock>=0)&&(lock!=p.l1c_ok_lock))
            {
                //(a new lock of the pilot: confirmed again before it's used)
                p.l1c_ok=false;
                p.conf_sum=0;
                p.conf_n=0;
                if(cfg.verbose)say(fmt("[%s] its L1C pilot's lock is new: C/A on its own carrier until they agree again",k.ch->sat().str().c_str()));
                lock=-1;
            }
            std::vector<std::pair<long long,double>> pts;
            if(lock>=0)
            {
                if(k.pref_tail_lock==lock)pts=k.pref_tail;
                for(const Measurement &m:p.fresh)if(m.usable&&m.half_cycle&&(m.lock_id==lock))pts.push_back({m.sample,m.carrier});
            }
            if(pts.size()>=2)
            {
                k.ch->set_pilot_ref(pts);
                k.pilot_aided=true;
                k.pref_tail.assign(pts.end()-2,pts.end());
                k.pref_tail_lock=lock;
            }
            else
            {
                k.ch->clear_pilot_ref();
                k.pilot_aided=false;
                k.pref_tail.clear();
                k.pref_tail_lock=-1;
            }
        }
        if(!second.empty())pool.run((int)second.size(),[&](int i)
        {
            Chan &k=*second[(size_t)i];
            long long off=std::max(0LL,k.start-c.first);
            k.ch->push(c.s.data()+off,(size_t)(n-off));
        });
        for(size_t i=0;i<chans.size();i++)
        {
            Chan &k=chans[i];
            if(later[i]||!k.pilot_aided)continue;
            k.ch->clear_pilot_ref();
            k.pilot_aided=false;
            k.pref_tail.clear();
            k.pref_tail_lock=-1;
            k.pilot_bad_s=0;
        }
        //(an aided C/A channel whose own sums stop agreeing with the pilot's
        //phase for 2 s while it's strong enough to tell (25 dB-Hz: a locked
        //PLL has hardly any bad sums there, one on another's phase half), or
        //whose bits are read the other way up from the pilot's half cycle:
        //the pilot isn't confirmed any more)
        for(Chan *kp:second)
        {
            Chan &k=*kp;
            Chan &p=*pilot_of[k.ch->sat()];
            const ChannelStatus st=k.ch->status();
            const bool pol=st.pilot_polarity_errors>k.pilot_pol_errs;
            k.pilot_pol_errs=st.pilot_polarity_errors;
            const bool bad=st.pilot_aided&&!st.pll_ok&&std::isfinite(st.cn0)&&(st.cn0>=25);
            k.pilot_bad_s=bad?k.pilot_bad_s+(double)n/Fs:0;
            if(!pol&&(k.pilot_bad_s<2))continue;
            p.l1c_ok=false;
            p.conf_sum=0;
            p.conf_n=0;
            k.ch->clear_pilot_ref();
            k.pilot_aided=false;
            k.pref_tail.clear();
            k.pref_tail_lock=-1;
            k.pilot_bad_s=0;
            say_aid(k.ch->sat(),1,(double)(end-start_sample)/Fs,fmt("[%s] its C/A doesn't agree with its L1C pilot's carrier",k.ch->sat().str().c_str())+
                    std::string(pol?" (its bits came out the other way up)":" (its sums, for 2 s)")+": C/A on its own carrier again");
        }
        for(SbasChan &k:sbas_chans)if(!k.removed&&k.ch->lost())
        {
            k.removed=true;
            const SbasChannel::Status st=k.ch->status();
            sbas_holds[k.ch->prn()]+=st.holds;
            say(fmt("lost SBAS satellite S%d",k.ch->prn())+(std::isfinite(st.cn0)?fmt(" (C/N0 %.0f dB-Hz",st.cn0):std::string(" (no signal"))+
                fmt(", its phase lock %.2f, for a minute)",std::isfinite(st.pli)?st.pli:0.0));
        }
        //channels tracking another satellite's signal: by their nav data,
        //then by their Doppler; and each one's C/N0 now, for add_ephemeris
        {
            std::vector<std::pair<SatId,std::string>> v;
            {
                std::lock_guard<std::mutex> lock(nav_mutex);
                v.swap(not_own);
            }
            for(const auto &x:v)drop_impostor(x.first,x.second);
        }
        check_xcorr();
        check_line();
        update_sky();
        {
            std::lock_guard<std::mutex> lock(nav_mutex);
            //(the channels there are now: not ones dropped long ago)
            cn0_now.clear();
            for(const Chan &k:chans)if(!k.removed)cn0_now[k.ch->sat()]=k.ch->status().cn0;
        }
        //(a GPS satellite's TLM word and HOW flags for the others)
        {
            std::lock_guard<std::mutex> lock(nav_mutex);
            if(shared_tlm_rev!=shared_tlm_given)
            {
                shared_tlm_given=shared_tlm_rev;
                for(Chan &k:chans)if((k.ch->sat().system==System::GPS)&&!k.ch->sat().qzss())k.ch->set_shared_lnav(shared_tlm,shared_flags);
            }
        }
        processed=end;
        if(want_search)
        {
            recent_buf.insert(recent_buf.end(),c.s.begin(),c.s.end());
            if(recent_buf.size()>2*recent_keep)recent_buf.erase(recent_buf.begin(),recent_buf.end()-recent_keep);
        }

        //the L1C channels: their measurements for the epochs, and which
        //found their satellite's L1C (the pilot within 8 s, else it isn't
        //tried again for 10 minutes; one that loses it for 20 s goes)
        std::set<SatId> ca_sats;
        for(const Chan &k:chans)if(!k.removed)ca_sats.insert(k.ch->sat());
        for(Chan &k:l1c_chans)
        {
            if(k.removed)continue;
            std::vector<Measurement> ms;
            ms.swap(k.fresh);
            k.measurement_count+=(int)ms.size();
            if(!live)k.result.measurements.insert(k.result.measurements.end(),ms.begin(),ms.end());
            k.recent.insert(k.recent.end(),ms.begin(),ms.end());
            for(const Measurement &m:ms)
            {
                k.phase_hist.push_back({m.sample,{m.carrier,2*m.lock_id+(m.half_cycle?1:0)}});
                if(m.usable)k.last_usable=m.sample;
            }
            while(!k.phase_hist.empty()&&(k.phase_hist.front().first<end-(long long)(0.7*Fs)))k.phase_hist.pop_front();
            const ChannelStatus st=k.ch->status();
            const double age=(double)(end-k.start)/Fs,t_now=(double)(end-start_sample)/Fs;
            const SatId id=k.ch->sat();
            const bool pilot=st.locked&&(std::string(st.carrier)=="pilot");
            if(pilot)
            {
                k.last_tracking=end;
                //(said once its C/A's carrier has confirmed it, where there's a
                //C/A channel: a C/A satellite with no L1C can have its pilot
                //lock on something else now and then, live G27, a IIF)
                if(k.l1c_ok||!ca_sats.count(id))
                {
                    if(k.l1c_found)*k.l1c_found=true;
                    if(!l1c_said.count(id))
                    {
                        l1c_said.insert(id);
                        say(id.str()+" sends L1C: tracking its pilot too");
                    }
                }
            }
            else if((k.last_tracking<0)&&(age>(k.l1c_searched?20:8)))
            {
                k.removed=true;
                l1c_absent_until[id]=t_now+600;
                if(cfg.verbose)say(id.str()+": no L1C found (tried again in 10 minutes)");
            }
            else if((k.last_tracking>=0)&&((double)(end-k.last_tracking)/Fs>20))
            {
                k.removed=true;
                say(id.str()+": lost its L1C");
            }
        }
        l1c_chans.erase(std::remove_if(l1c_chans.begin(),l1c_chans.end(),[](const Chan &k){return k.removed;}),l1c_chans.end());
        //measurements to epochs
        for(Chan &k:chans)
        {
            std::vector<Measurement> ms=k.ch->take_measurements();
            k.measurement_count+=(int)ms.size();
            k.recent.insert(k.recent.end(),ms.begin(),ms.end());
            for(const Measurement &m:ms)
            {
                k.phase_hist.push_back({m.sample,{m.carrier,2*m.lock_id+(m.half_cycle?1:0)}});
                if(m.usable)k.last_usable=m.sample;
            }
            while(!k.phase_hist.empty()&&(k.phase_hist.front().first<processed-(long long)(0.7*Fs)))k.phase_hist.pop_front();
            if(!live)k.result.measurements.insert(k.result.measurements.end(),ms.begin(),ms.end());
        }
        while(next_epoch+epoch_wait<=processed)
        {
            long long E=next_epoch;
            next_epoch+=epoch_step;
            late_step(E,false);
            do_epoch(E);
            for(Chan &k:chans)while((k.recent.size()>1)&&(k.recent[1].sample<=E))k.recent.pop_front();
            for(Chan &k:l1c_chans)while((k.recent.size()>1)&&(k.recent[1].sample<=E))k.recent.pop_front();
        }
        //(satellites in view the fix says to add: after the epochs, as the
        //channels move when one's added)
        for(const ToAdd &a:to_add)
        {
            if(!add_channel(a.id,false,false))continue;
            FastChannel &ch=*chans.back().ch;
            ch.set_aiding(a.p.doppler+a.off,a.p.doppler_rate,a.E);
            ch.set_time_hint(a.p.tsv,-(SPEED_OF_LIGHT/1575.42e6)*a.p.doppler,a.E);
            say("adding "+a.id.str()+fmt(" (in view at %.0f degrees, from the fix)",a.p.el));
        }
        to_add.clear();
        for(const ToAdd &a:l1c_to_add)
        {
            Chan *k=add_l1c_channel(a.id);
            if(!k)continue;
            k->ch->set_aiding(a.p.doppler+a.off,a.p.doppler_rate,a.E);
            k->ch->set_time_hint(a.p.tsv,-(SPEED_OF_LIGHT/1575.42e6)*a.p.doppler,a.E);
            if(cfg.verbose)say("trying "+a.id.str()+fmt("'s L1C (%.0f degrees up, from the fix)",a.p.el));
        }
        l1c_to_add.clear();
        let_go_dropped();
        prune_ephemerides();
        save_state_now();
        nav_out_now();

        double t=(processed-start_sample+1)/Fs;
        if(first_lock_time<0)
        {
            for(const Chan &k:chans)if(!k.removed&&k.ch->status().locked)first_lock_time=t;
        }
        //(a live search's measured oscillator offset)
        if(live)take_osc_meas();
        //(StreamConfig::narrow_channel_search: while it isn't measured, a
        //later search's bound on it moves the channels' windows too)
        if(cfg.narrow_channel_search&&!osc_known)
        {
            const double bm=osc_bound_mid.load(),bh=osc_bound_half.load();
            if(std::isfinite(bm)&&((bm!=chan_bound_mid)||(bh!=chan_bound_half)))
            {
                chan_bound_mid=bm;
                chan_bound_half=bh;
                const double c=cfg.tuner_frequency_offset_for_carrier_aiding-bm;
                for(Chan &k:chans)if(!k.removed)k.ch->set_limit_center(c,chan_search_half(k.ch->sat().system));
                for(Chan &k:l1c_chans)if(!k.removed)k.ch->set_limit_center(c,chan_search_half(System::GPS));
            }
        }
        //learn the oscillator offset: the measured minus the predicted
        //Doppler of the satellites tracked on their own bits or pilots,
        //when they agree (3 or more, and most of them: consensus). From the
        //warm start's time and place, or the first fix's (a cold start
        //never learnt it, so it was never saved, and every warm start then
        //searched +-2 kHz rather than +-300 Hz)
        //(and again every minute with a fix: the oscillator moves with its
        //temperature, 205 Hz between two runs on the mini PC 2 hours apart, and
        //the searches and the next run's start go from it)
        //(Not from channels still pulling in: with an RTL-SDR's offset (3.3
        //kHz) beyond the warm start's windows, GPS channels sat on other
        //satellites' cross-correlations at 20-31 dB-Hz, the median of two
        //of them gave 375 Hz, and the state kept it)
        const bool osc_from_fix=have_fix&&(ss.gps_week>0);
        if((!osc_learnt&&((!predicted_doppler.empty()&&(approx_tow>=0)&&have_rx_approx)||osc_from_fix))||(osc_learnt&&osc_from_fix&&(t-osc_learnt_t>=60)))
        {
            std::vector<std::pair<SatId,double>> meas;
            for(const Chan &k:chans)
            {
                if(k.removed)continue;
                ChannelStatus st=k.ch->status();
                if(st.locked&&(st.seconds_locked>1)&&std::isfinite(st.doppler)&&(!std::strcmp(st.carrier,"bits")||!std::strcmp(st.carrier,"pilot")))meas.push_back({k.ch->sat(),st.doppler});
            }
            if(meas.size()>=3)
            {
                std::vector<PredictedSat> now;
                {
                    std::lock_guard<std::mutex> lock(nav_mutex);
                    if(osc_from_fix)now=predict_sky(store,almanac,ss.gps_week,last_sol.gps_tow+(double)(processed-last_sol.sample)/Fs,last_sol.x,-90);
                    else now=predict_sky(store,almanac,approx_week,approx_tow+t,rx_approx_xyz,-90);
                }
                std::vector<double> d;
                //(less the receiver's own Doppler: its fix's velocity)
                double v[3];
                rx_velocity(v);
                for(const auto &m:meas)for(const PredictedSat &p:now)if(p.sat==m.first)d.push_back(m.second-p.doppler-own_hz(v,p.azimuth,p.elevation));
                //(4 in 5 of them, as the search's: predictions from the wrong
                //place, 2200 km off, had 6 of 10 agree 95 Hz out)
                const Consensus c=consensus(d,osc_tol,3);
                if(c.ok&&(5*c.n>=4*c.of))
                {
                    osc_offset=c.value;
                    osc_known=true;
                    osc_measured=true;
                    osc_learnt=true;
                    osc_learnt_t=t;
                    if(osc_from_fix)osc_when={ss.gps_week,last_sol.gps_tow+(double)(processed-last_sol.sample)/Fs,c.n};
                    osc_limits();
                    //(said the first time, then when it's moved 30 Hz)
                    if(!std::isfinite(osc_said)||(std::abs(osc_offset-osc_said)>=30))
                    {
                        say(fmt(std::isfinite(osc_said)?"oscillator offset now %.0f Hz":"oscillator offset %.0f Hz",osc_offset.load())+fmt(" (from %d satellites",c.n)+
                            ((c.n<c.of)?fmt(" of %d",c.of):std::string())+")");
                        osc_said=osc_offset;
                    }
                }
            }
        }
        //the channels not yet on their satellites' bits or pilots, once the
        //oscillator's offset is measured: each where its orbit and the
        //offset put its satellite, or searching there. (A warm start's
        //channel searching where a wrong offset put it locks onto whatever
        //is there, another satellite's cross-correlation say, and holds it)
        if(osc_measured&&(t>=osc_recheck_t))
        {
            osc_recheck_t=t+1;
            std::vector<PredictedSat> now;
            {
                std::lock_guard<std::mutex> lock(nav_mutex);
                if(osc_from_fix)now=predict_sky(store,almanac,ss.gps_week,last_sol.gps_tow+(double)(processed-last_sol.sample)/Fs,last_sol.x,-90);
                else if(have_rx_approx&&(approx_week>0)&&(approx_tow>=0))now=predict_sky(store,almanac,approx_week,approx_tow+t,rx_approx_xyz,-90);
            }
            for(Chan &k:chans)
            {
                if(k.removed||now.empty())continue;
                const ChannelStatus st=k.ch->status();
                if(!st.locked||(st.seconds_locked<1)||!std::isfinite(st.doppler)||!std::strcmp(st.carrier,"bits")||!std::strcmp(st.carrier,"pilot"))continue;
                const SatId id=k.ch->sat();
                for(const PredictedSat &p:now)if(p.sat==id)
                {
                    double v[3];
                    rx_velocity(v);
                    const double want=p.doppler+own_hz(v,p.azimuth,p.elevation)+osc_offset;
                    if(std::abs(st.doppler-want)<=osc_recheck_hz)break;
                    auto it=osc_rechecked.find(id);
                    if((it!=osc_rechecked.end())&&(t-it->second<5))break;
                    osc_rechecked[id]=t;
                    k.ch->search_again(cfg.tuner_frequency_offset_for_carrier_aiding-want,cfg.warm_window_known_hz,
                                       fmt("tracking %.0f Hz from where its orbit and the measured oscillator offset put it: not its satellite, searching there",st.doppler-want));
                    break;
                }
            }
        }
        if((cfg.status_interval>0)&&(t>=next_status))
        {
            status_line(t);
            while(next_status<=t)next_status+=cfg.status_interval;
        }
        if(cfg.on_snapshot&&(cfg.snapshot_interval>0)&&(t>=next_snapshot))
        {
            snapshot(t);
            while(next_snapshot<=t)next_snapshot+=cfg.snapshot_interval;
        }

        //satellites the searches found that haven't tracked for 4 s (a pull
        //in that failed, or a fade): search again close to their last result,
        //as a weak one's own search of one block can't find it. Not with a
        //fix and its ephemeris: the receiver's prediction starts it then
        //(vector tracking)
        if(want_search&&!origin.empty()&&(t>=next_retry))
        {
            next_retry=t+1;
            std::vector<Found> copies;
            std::vector<Chan*> whose;
            copies.reserve(chans.size());
            for(Chan &k:chans)
            {
                if(k.removed||k.fixed)continue;
                auto it=origin.find(k.ch->sat());
                if(it==origin.end())continue;
                const ChannelStatus st=k.ch->status();
                if(st.locked&&(std::strcmp(st.carrier,"search")!=0))
                {
                    k.last_tracking=processed;
                    k.retries=0;
                    continue;
                }
                if((processed-std::max(k.last_tracking,k.start)<(long long)(4*Fs))||(t-k.last_retry<4)||(k.retries>=8))continue;
                if(have_fix)
                {
                    std::lock_guard<std::mutex> lock(nav_mutex);
                    if(store.has(k.ch->sat()))continue;
                }
                k.last_retry=t;
                k.retries++;
                copies.push_back(it->second);
                whose.push_back(&k);
            }
            std::vector<Found*> these;
            for(Found &f:copies)these.push_back(&f);
            refresh(these);
            for(size_t i=0;i<copies.size();i++)
            {
                const Found &f=copies[i];
                if(f.block_start==origin[f.id].block_start)continue;
                origin[f.id]=f;
                whose[i]->ch->set_initial_search_result(f.freq,f.chip,f.corr,f.block_start,true);
                if(cfg.verbose)say(f.id.str()+" searched for again near its last search result: tracking from there");
            }
        }

        {
            //SBAS satellites the searches found
            std::vector<Found> sb;
            {
                std::lock_guard<std::mutex> lock(sky_mutex);
                sb.swap(sbas_found);
            }
            for(const Found &f:sb)add_sbas(f,processed+1);
        }
        if(live)
        {
            //add satellites the searches found
            std::vector<Found> add;
            {
                std::lock_guard<std::mutex> lock(sky_mutex);
                add.swap(sky_found);
            }
            //(with a fix: where every satellite is, for find_wanted)
            el_now.clear();
            if(have_fix&&!add.empty()&&(ss.gps_week>0))
            {
                std::lock_guard<std::mutex> lock(nav_mutex);
                const double tw=last_sol.gps_tow+(double)(processed-last_sol.sample)/Fs;
                for(const PredictedSat &p:predict_sky(store,almanac,ss.gps_week,tw,last_sol.x,-90))el_now[p.sat]=p.elevation;
            }
            //a search takes seconds (on half the threads), longer than a
            //result can be carried forward: search again close to each one.
            //(Satellites with a channel that's still searching, the warm
            //start's, are given what it found too. Held by the channel
            //itself, not by its place in chans: add_channel below can move
            //every channel to new memory, and did, as the 16th, 32nd or 64th
            //came, leaving a later one's pointer to what had been freed)
            std::vector<std::shared_ptr<FastChannel>> waiting(add.size());
            {
                std::vector<Found*> these;
                for(size_t i=0;i<add.size();i++)
                {
                    Found &f=add[i];
                    std::shared_ptr<FastChannel> have;
                    for(Chan &k:chans)if(!k.removed&&(k.ch->sat()==f.id))have=k.ch;
                    if(!have)
                    {
                        if(!f.only_existing)these.push_back(&f);
                    }
                    else
                    {
                        //(or one tracking something else: not yet on its
                        //satellite's bits or pilot, and far from where the
                        //search found it)
                        const ChannelStatus st=have->status();
                        const bool elsewhere=st.locked&&std::strcmp(st.carrier,"bits")&&std::strcmp(st.carrier,"pilot")&&std::isfinite(st.doppler)&&
                                             (std::abs(st.doppler-(cfg.tuner_frequency_offset_for_carrier_aiding-f.freq))>osc_recheck_hz);
                        if(!st.locked||elsewhere)
                        {
                            waiting[i]=have;
                            these.push_back(&f);
                        }
                    }
                }
                refresh(these);
            }
            for(size_t i=0;i<add.size();i++)
            {
                const Found &f=add[i];
                if(waiting[i])
                {
                    const ChannelStatus st=waiting[i]->status();
                    if(!st.locked)waiting[i]->set_initial_search_result(f.freq,f.chip,f.corr,f.block_start,f.sensitive);
                    else if(osc_measured)
                    {
                        //(where the measured offset puts it, if it's predicted)
                        const double d=cfg.tuner_frequency_offset_for_carrier_aiding-f.freq;
                        auto pd=predicted_doppler.find(f.id);
                        auto ps=predicted_sat.find(f.id);
                        const double own=(ps!=predicted_sat.end())?own_hz(rx_v_meas,ps->second.azimuth,ps->second.elevation):0.0;
                        if((pd==predicted_doppler.end())||(std::abs(d-pd->second-own-osc_offset)<=osc_recheck_hz))
                        {
                            waiting[i]->search_again(f.freq,cfg.warm_window_known_hz,fmt("the search found it %.0f Hz from what it's tracking: from there",d-st.doppler));
                            waiting[i]->set_initial_search_result(f.freq,f.chip,f.corr,f.block_start,f.sensitive);
                        }
                    }
                }
                else if(!f.only_existing&&find_wanted(f)&&add_channel(f.id,false,false))
                {
                    chans.back().ch->set_initial_search_result(f.freq,f.chip,f.corr,f.block_start,f.sensitive);
                    origin[f.id]=f;
                    set_window(chans.back());
                    say("adding "+f.id.str()+(f.predicted?(f.from_alm?" (found where its almanac puts it)":" (found where its ephemeris puts it)"):""));
                }
            }
            //(QZSS's satellites with L1C alone the search found: an L1C channel
            //each, from what it found, found again on the latest samples. It
            //finds its overlay's phase among 1800 and takes its time from its
            //own CNAV-2 frames, whose ephemeris it then has)
            {
                std::vector<Found> lf;
                {
                    std::lock_guard<std::mutex> lock(sky_mutex);
                    lf.swap(l1c_found);
                }
                if(!lf.empty())
                {
                    std::vector<Found*> lp;
                    for(Found &f:lf)lp.push_back(&f);
                    NoncoherentSearch::Settings lset=sky_settings(2);
                    lset.fft_len=NoncoherentSearch::fft_len_for(gps_l1c(),Fs);
                    refresh_with(gps_l1c(),lset,lp);
                }
                for(const Found &f:lf)
                {
                    if(!l1c_geo_in_view(f.id.prn))
                    {
                        l1c_implausible++;
                        continue;
                    }
                    Chan *k=add_l1c_channel(f.id);
                    if(!k)continue;
                    k->ch->set_initial_search_result(f.freq,f.chip,f.corr,f.block_start,f.sensitive);
                    k->l1c_searched=true;
                    say("adding "+f.id.str()+"'s L1C (found by the search: it sends no C/A)");
                }
            }
            //look for more every so often
            if(want_search&&(recent_n()>=search_need))
            {
                bool start_search=false;
                {
                    std::lock_guard<std::mutex> lock(sky_mutex);
                    //with a prediction, or a fix, the full search is just for
                    //anything missed or rising (it takes a few seconds of half
                    //the threads)
                    double interval=(warm||have_fix)?std::max(cfg.search_interval,60.0):cfg.search_interval;
                    if(!sky_running&&((t-last_sky_time)>=interval))
                    {
                        sky_running=true;
                        last_sky_time=t;
                        start_search=true;
                    }
                }
                if(start_search)
                {
                    //(the window is the oscillator's offset's, once it's
                    //measured. Until then what the searches found bounds
                    //it; or, when they've found nothing, each search looks
                    //somewhere else: the state's guess, then the whole
                    //window about the tuner offset, then further and
                    //further out (StreamConfig::osc_ppm), round and round.
                    //And where the satellites should be, to measure it)
                    OscHint osc;
                    std::map<SatId,PredictedSat> pred;
                    if(osc_measured)
                    {
                        osc.have=true;
                        osc.lo=osc_offset-300;
                        osc.hi=osc_offset+300;
                    }
                    else
                    {
                        {
                            std::lock_guard<std::mutex> lock(sky_mutex);
                            osc=osc_bound;
                        }
                        if(!osc.have)
                        {
                            const int ps=cfg.search_gps?0:1;
                            const double reach=cfg.osc_ppm*1575.42,half_osc=cfg.search_max_hz-max_doppler[ps],step=2*half_osc;
                            const int J=((half_osc>0)&&(reach>half_osc))?(int)std::ceil((reach-half_osc)/step):0;
                            //(the state's guess first if there's one, then the
                            //whole window about the tuner offset, then the rings)
                            const int k0=osc_known?1:0;
                            const int r=osc_ring++%(2*J+1+k0)-k0;
                            if(r<0)
                            {
                                osc.have=true;
                                osc.lo=osc_offset-1000;
                                osc.hi=osc_offset+1000;
                            }
                            else if(r>0)
                            {
                                const double mid=((r%2)?1:-1)*((r+1)/2)*step;
                                osc.have=true;
                                osc.lo=mid-half_osc;
                                osc.hi=mid+half_osc;
                            }
                        }
                        if(cfg.warm_start)
                        {
                            std::lock_guard<std::mutex> lock(nav_mutex);
                            std::vector<PredictedSat> now;
                            if(have_fix&&(ss.gps_week>0))now=predict_sky(store,almanac,ss.gps_week,last_sol.gps_tow+(double)(processed-last_sol.sample)/Fs,last_sol.x,0);
                            else if(have_rx_approx&&(approx_week>0)&&(approx_tow>=0))now=predict_sky(store,almanac,approx_week,approx_tow+t,rx_approx_xyz,0);
                            for(const PredictedSat &p:now)pred[p.sat]=p;
                        }
                    }
                    std::vector<SatId> tracked;
                    for(const Chan &k:chans)if(!k.removed)tracked.push_back(k.ch->sat());
                    std::vector<cf> snap(recent_ptr(),recent_ptr()+recent_n());
                    //(where the ephemerides or almanacs put the satellites in
                    //view: BeiDou's, searched just there, and GPS's and
                    //Galileo's, there as well as everywhere)
                    std::vector<WindowPred> bp;
                    {
                        const int wk=(ss.gps_week>0)?ss.gps_week:approx_week;
                        const double tw=have_fix?last_sol.gps_tow+(double)(processed-last_sol.sample)/Fs:((approx_tow>=0)?approx_tow+(double)(processed-start_sample)/Fs:-1);
                        if(have_approx)bp=predicted_windows(wk,tw,approx_xyz,osc,false,true);
                    }
                    //(QZSS's satellites with L1C alone, with no L1C channel)
                    std::vector<int> lp;
                    if(l1c_on&&have_fix)
                    {
                        const double t_l=(double)(processed-start_sample)/Fs;
                        std::vector<int> config;
                        {
                            std::lock_guard<std::mutex> lock(nav_mutex);
                            config=qzss_config;
                        }
                        for(int prn:l1c_only_prns)
                        {
                            //(not if QZSS's SV configuration says it isn't in PNT service)
                            const size_t ci=(size_t)(prn-193);
                            if((ci<config.size())&&(config[ci]!=Cnav2Sf3::QZSS_BLOCK_II)&&(config[ci]!=Cnav2Sf3::QZSS_BLOCK_III))continue;
                            SatId id;
                            id.prn=prn;
                            bool have=false;
                            for(const Chan &k:l1c_chans)if(!k.removed&&(k.ch->sat()==id))have=true;
                            auto ab=l1c_absent_until.find(id);
                            if(!have&&((ab==l1c_absent_until.end())||(t_l>=ab->second))&&l1c_geo_in_view(prn))lp.push_back(prn);
                        }
                    }
                    searches.post([&,snap=std::move(snap),first=processed-(long long)recent_n()+1,osc,tracked,bp,lp,pred]{run_sky_search(snap,first,false,osc,tracked,false,bp,lp,pred);});
                }
            }
            //drop satellites the searches found that haven't been locked
            //for a while, or haven't given a usable measurement for a
            //minute. (A search's find counts as a lock while the carrier's
            //pulled in, so one whose carrier can't be held (blocked, or a
            //false detection) went round search, 5 s of pulling in, failing
            //and searching again for good: on the mini PC C43, C56, C27, J03,
            //E33 and C46, 24 times a minute between them, each a search and
            //two lines in the log)
            for(Chan &k:chans)
            {
                if(k.fixed||k.removed)continue;
                const SatId id=k.ch->sat();
                if((k.last_usable>0)&&(processed-k.last_usable<(long long)Fs))idle_drops.erase(id);
                long long ll=k.ch->last_locked_sample();
                double since=(processed-((ll>0)?ll:k.start))/Fs;
                const double idle=(processed-((k.last_usable>0)?k.last_usable:k.start))/Fs;
                if(since>20)
                {
                    k.removed=true;
                    say("dropping "+id.str()+" as it hasn't been locked for 20 s");
                    dropped_at[id]=t;
                }
                else if(idle>60)
                {
                    k.removed=true;
                    idle_drops[id]++;
                    say(fmt("dropping %s: nothing usable from it for a minute (left out for %.0f minutes)",id.str().c_str(),hold_off(id)/60));
                    dropped_at[id]=t;
                }
            }
        }
    };

    auto t_start=std::chrono::steady_clock::now();
    for(Chunk &c:held)process_chunk(c);
    held.clear();
    Chunk c;
    while(!stopping()&&next_chunk(c))process_chunk(c);
    late_step(processed,true);
    //(a live search still going: stopped and waited for, before the
    //summary reads what it writes. A file's ran on this thread)
    search_quit=true;
    searches.drain();
    reader_quit=true;
    queue.close();
    //(an input silent with nothing to say it's ended, stdin or TCP, kept
    //the reader in its read, and the stop waiting, until the other end
    //closed: 255 s on the bug hunt's stalled pipe. Its read gives up now)
    src->interrupt();
    reader.join();
    for(const std::string &l:src->take_notes(true))say(l);
    double dt=std::chrono::duration<double>(std::chrono::steady_clock::now()-t_start).count();
    if(!reader_error.empty()&&cfg.wav_filename.empty())say("input: "+reader_error);
    if(nmea&&(nmea!=stdout))fclose(nmea);
    if(sol_csv)fclose(sol_csv);

    say_drops(true);
    //---- summary
    double seconds=(processed-start_sample+1)/Fs;
    say("--------------------");
    say(fmt("processed %.3f s of signal in %.2f s (%.1fx real time)",seconds,dt,(dt>0)?seconds/dt:0));
    if(dropped>0)say(fmt("dropped %.3f s of samples as the processing couldn't keep up",dropped/Fs));
    if(result.repeats_blanked>0)say(fmt("blanked %.0f ms of the input: %d stretch%s that repeated earlier samples",1000*result.blanked_seconds,result.repeats_blanked,(result.repeats_blanked==1)?"":"es"));
    if(late_n>0)say(fmt("RTK and the obs file %.2g s late: a loss of lock set %lld times at an epoch its channel lost its lock after",(double)late_n/Fs,late_lost));
    //(the channels let go during the run first, then the rest)
    for(const std::string &l:retired_lines)say(l);
    for(size_t i=0;i<retired_results.size();i++)
    {
        result.svs.push_back(retired_results[i].sat);
        result.channels.push_back(retired_results[i]);
    }
    for(Chan &k:chans)
    {
        for(const std::string &l:summarise(k))say(l);
        result.svs.push_back(k.ch->sat());
        result.channels.push_back(k.result);
    }
    for(Chan &k:l1c_chans)result.l1c_channels.push_back(k.result);

    {
        std::lock_guard<std::mutex> lock(nav_mutex);
        result.nav=store;
        result.almanac=almanac;
    }
    if(cfg.decode_nav)
    {
        int eg=0,ee=0,ec=0;
        for(const Ephemeris &e:result.nav.all())if(e.source=="decoded")((e.sat.system==System::GPS)?eg:((e.sat.system==System::BeiDou)?ec:ee))++;
        const int ac=result.almanac.count(System::BeiDou);
        say(fmt("decoded %d new GPS",eg)+fmt(", %d Galileo",ee)+(ec?fmt(" and %d BeiDou",ec):std::string())+" ephemerides, "+
            fmt("%d GPS",result.almanac.count(System::GPS))+fmt(", %d Galileo",result.almanac.count(System::Galileo))+(ac?fmt(" and %d BeiDou",ac):std::string())+" almanacs");
    }
    if(!cfg.nav_out_filename.empty())
    {
        std::string err;
        if(!((cfg.nav_out_version==4)?write_rinex4_nav(cfg.nav_out_filename,result.nav,err):write_rinex3_nav(cfg.nav_out_filename,result.nav,err,true)))say(err);
        else say("wrote "+cfg.nav_out_filename);
    }
    result.first_lock_time=first_lock_time;
    result.first_fix_time=first_fix_time;
    result.code_minus_carrier_rate=cmc_rate;
    result.oscillator_offset=osc_known?osc_offset.load():NAN;
    result.oscillator_measured=osc_measured;
    if(isb_hw_n>=50)result.galileo_minus_gps=isb_hw;
    result.galileo_minus_gps_fixes=isb_hw_n;
    if(qzss_off_n>=50)result.qzss_minus_gps=qzss_off;
    if(bds_hw_n>=50)result.beidou_minus_gps=bds_hw;
    result.l1c_minus_ca=l1c_match.b_run;
    result.l1c_fixes=l1c_fixes;
    result.l1c_both_epochs=l1c_both_n;
    result.l1c_aided_epochs=l1c_aided_n;
    for(const auto &kv:l1c_match.pairs())if(kv.second.n>0)result.l1c_minus_ca_sat[kv.first]=kv.second.mean();
    for(const auto &kv:l1c_phase_sum)result.l1c_phase_vs_ca[kv.first]=std::arg(kv.second)/(2*PI);
    for(const PredictedSat &p:sky)result.predicted.push_back(p.sat);
    if(cfg.base_feed)
    {
        //(RTK: how much was fixed, and the fixes' median and scatter)
        std::string fx;
        if(!rtk_fixed_x.empty())
        {
            std::vector<double> v[3];
            for(const auto &x:rtk_fixed_x)for(int j=0;j<3;j++)v[j].push_back(x[j]);
            double m[3],lla[3];
            for(int j=0;j<3;j++)m[j]=octave_median(v[j]);
            ecef_to_lla(m[0],m[1],m[2],lla[0],lla[1],lla[2]);
            double se=0,sn_=0,su=0;
            for(const auto &x:rtk_fixed_x)
            {
                double e,n,u;
                ecef_to_enu(x[0],x[1],x[2],lla[0],lla[1],lla[2],e,n,u);
                se+=e*e;
                sn_+=n*n;
                su+=u*u;
            }
            const double k=(double)rtk_fixed_x.size();
            fx=fmt("; the fixes' median %.9f %.9f %.3f m (ellipsoid), rms east %.3f north %.3f up %.3f m",lla[0],lla[1],lla[2],std::sqrt(se/k),std::sqrt(sn_/k),std::sqrt(su/k));
            if(cfg.have_reference)
            {
                double e,n,u;
                ecef_to_enu(m[0],m[1],m[2],cfg.reference_lla[0],cfg.reference_lla[1],cfg.reference_lla[2],e,n,u);
                fx+=fmt(", from the reference east %+.3f north %+.3f up %+.3f m",e,n,u);
            }
        }
        say(fmt("RTK: %lld epochs, fixed %lld (%.0f%%), float %lld",rtk_snap.epochs,rtk_snap.fixed,rtk_snap.epochs?100.0*rtk_snap.fixed/rtk_snap.epochs:0.0,rtk_snap.floated)+
            (std::isfinite(rtk_snap.first_fix)?fmt(", the first fix %.0f s in",rtk_snap.first_fix):std::string(", no fix"))+fx+
            (rtk.dropped_holds?fmt("; a held fix found wrong and dropped %lld time%s",rtk.dropped_holds,(rtk.dropped_holds==1)?"":"s"):std::string())+
            (rtk.float_drops?fmt(" (%lld by the unheld filter's float)",rtk.float_drops):std::string())+
            (rtk.far_epochs?fmt("; float only for the base's distance %lld epochs (the limit %g km on one band, %g km on two)",rtk.far_epochs,rtk.max_km_for(false),rtk.max_km_for(true))+
                            (rtk.far_drops?fmt(", the fix held dropped %lld time%s as the limit was crossed",rtk.far_drops,(rtk.far_drops==1)?"":"s"):std::string()):std::string()));
        say(fmt("RTK: positions given out since its first epoch: RTK's %lld, the fix's %lld, from one to the other %lld times",out_rtk,out_fix,out_changes)+
            ((rtk.settings.carry_doppler>0)?fmt(" (RTK's carried on by the Doppler, carry_doppler %g s: %lld)",rtk.settings.carry_doppler,rtk.doppler_carries):std::string()));
        say(rtk_arcs_line());
        if(cfg.rtk_l1c)
        {
            std::string t;
            for(const auto &kv:rtk_l1c.epochs)t+=fmt(" %s",kv.first.str().c_str())+fmt(" %lld",kv.second)+fmt("/%lld",rtk_l1c.phase_dd[kv.first])+fmt("/%lld,",rtk_l1c.code_dd[kv.first]);
            if(!t.empty())t.pop_back();
            say("RTK on L1C (epochs picked/in a phase DD/in a code DD):"+(t.empty()?std::string(" none"):t)+fmt("; arcs gone on from one signal to the other %lld",rtk_l1c.links));
        }
        if(std::isfinite(rtk.settings.known_pos[0]))say(std::string("RTK: the known place ")+(std::isfinite(rtk.known_t)?"held, the phases agreeing with it":"never held")+
                                                        fmt(" (looked at %lld epochs; turned down %lld too few or not coherent, %lld the float away, %lld the peak elsewhere, %lld a place as good near)",rtk.known_tries,rtk.known_no[0],rtk.known_no[1],rtk.known_no[2],rtk.known_no[4]));
    }
    if(dc_block&&(dc_block->removed()>0))say(fmt("a DC offset (up to %.0f dB-Hz as a line) was taken out of %.1f s of the input",dc_block->max_dbhz(),dc_block->removed()/(Fs/std::max(1,cfg.upsample))));
    if(std::abs(cmc_rate)>0.05)say(fmt("code minus carrier grew %.2f m/s on every satellite (the SDR's LO %.1f Hz from where its sample clock puts it): taken out",cmc_rate,cmc_rate/(SPEED_OF_LIGHT/1575.42e6)));
    {
        std::string rx_time;
        for(const Chan &k:chans)if(k.used_rx_time)rx_time+=(rx_time.empty()?"":" ")+k.ch->sat().str();
        if(!rx_time.empty())say("these took their transmission time from the receiver's fix (before they read it from their data, or instead, if too weak): "+rx_time);
    }
    if(!bds_pages.empty())
    {
        std::string t;
        for(const auto &kv:bds_pages)t+=fmt(" %d",kv.second)+fmt(" of type %d,",kv.first);
        t.pop_back();
        if(!bds_bgto_ids.empty())
        {
            t+=" (BGTO:";
            for(const auto &kv:bds_bgto_ids)t+=fmt(" %d",kv.second)+((kv.first==1)?" BDT-GPS":((kv.first==2)?" BDT-GST":((kv.first==0)?" not available":fmt(" GNSS ID %d",kv.first))));
            t+=")";
        }
        if(bds_reduced_at_limit)t+=fmt("; %d reduced almanacs left out with their phase at the end of its range (often wrong)",bds_reduced_at_limit);
        say("BeiDou B-CNAV1 subframe 3 pages:"+t);
    }
    if(isb_hw_n>=50)say(fmt("Galileo is delayed %.2f m against GPS by the receiver (from %d fixes, on top of the broadcast GST-GPS): used for fixes with both systems but too few satellites to work it out",isb_hw,isb_hw_n));
    if(bds_hw_n>=50)say(fmt("BeiDou B1C is delayed %.2f m against GPS by the receiver (from %d fixes, on top of the broadcast BDT-GPS)",bds_hw,bds_hw_n));
    else if(bds_all_n>=50)say(fmt("BeiDou's clock offset from GPS's was %.2f m (from %d fixes; no BDT-GPS (BGTO) decoded to tell the receiver's own delay from it)",bds_all,bds_all_n));
    if(!l1c_match.pairs().empty()||!l1c_fixes.empty())
    {
        //(each satellite tracked on L1C: the fixes it was in on it, and its
        //L1C less C/A)
        std::set<SatId> all;
        for(const auto &kv:l1c_match.pairs())all.insert(kv.first);
        for(const auto &kv:l1c_fixes)all.insert(kv.first);
        //(and each signal's code noise now, from code minus carrier over 2 s)
        std::map<SatId,double> noise_ca,noise_l1c;
        std::map<SatId,std::pair<int,int>> frames;//(its channel's CNAV-2 frames now: decoded, not)
        for(const Chan &k:chans)if(!k.removed&&std::isfinite(k.mp.fast_variance()))noise_ca[k.ch->sat()]=std::sqrt(std::max(0.0,k.mp.fast_variance()));
        for(const Chan &k:l1c_chans)if(!k.removed)
        {
            if(std::isfinite(k.mp.fast_variance()))noise_l1c[k.ch->sat()]=std::sqrt(std::max(0.0,k.mp.fast_variance()));
            frames[k.ch->sat()]={k.ch->cnav2_frames_ok(),k.ch->cnav2_frames_bad()};
        }
        std::string t;
        for(const SatId &id:all)
        {
            auto f=l1c_fixes.find(id);
            auto p=l1c_match.pairs().find(id);
            t+=(t.empty()?" ":"; ")+id.str()+fmt(" in %d fixes",(f!=l1c_fixes.end())?f->second:0)+
               (((p!=l1c_match.pairs().end())&&(p->second.n>0))?fmt(" (its L1C %+.2f m from its C/A over %.0f s, %.2f m rms about that)",p->second.mean(),p->second.span(),p->second.sd()):std::string(" (no C/A)"));
            auto nl=noise_l1c.find(id),nc=noise_ca.find(id);
            if((nl!=noise_l1c.end())&&(nc!=noise_ca.end()))t+=fmt(", code noise %.2f m on L1C and %.2f m on C/A",nl->second,nc->second);
            else if(nl!=noise_l1c.end())t+=fmt(", code noise %.2f m",nl->second);
            auto fr=frames.find(id);
            if(fr!=frames.end())t+=fmt(", CNAV-2 frames %d decoded of %d",fr->second.first,fr->second.first+fr->second.second);
            //(its carrier phase, aligned, against C/A's: 0 if the quarter cycle's right)
            auto ph=l1c_phase_sum.find(id);
            if((ph!=l1c_phase_sum.end())&&(l1c_phase_n[id]>0))
                t+=fmt(", its carrier phase %+.3f cycles from C/A's (%.2f of a cycle steady)",std::arg(ph->second)/(2*PI),std::abs(ph->second)/(double)l1c_phase_n[id]);
            //(and C/A carrier slips its L1C showed, and how much of the time
            //C/A's carrier was its pilot's)
            int slips=0;
            for(const Chan &k:chans)if(k.ch->sat()==id)slips+=k.ca_slips;
            if(slips)t+=fmt(", %d C/A carrier slip%s its L1C showed (loss of lock set)",slips,(slips==1)?"":"s");
            auto bn=l1c_both_n.find(id);
            if(cfg.l1c_aiding&&(bn!=l1c_both_n.end())&&(bn->second>0))t+=fmt(", C/A's carrier on its pilot's %.0f%% of the time",100.0*l1c_aided_n[id]/bn->second);
        }
        say("L1C:"+t);
        if(std::isfinite(l1c_match.b_run))say(fmt("the receiver delays L1C %.2f m against C/A (from %d satellite",l1c_match.b_run,l1c_match.b_sats)+((l1c_match.b_sats>1)?"s":"")+" tracked on both, with their CNAV-2's ISCs)");
    }
    if(first_lock_time>=0)say(fmt("first lock after %.1f s of signal",first_lock_time)+((first_fix_time>=0)?fmt(", first fix after %.1f s",first_fix_time):std::string()));
    if(!cfg.state_dir.empty())
    {
        const bool ok=save_state(result.nav,result.almanac,seconds);
        say(ok?"saved the state to "+cfg.state_dir:"couldn't save all the state to "+cfg.state_dir);
    }
    if(obs_writer.is_open())
    {
        //(the header's approximate position: this run's median, of the
        //fixes with a good geometry if there are any, rather than the one
        //it started from)
        std::vector<double> c[3];
        for(int pass=0;(pass<2)&&c[0].empty();pass++)for(const Solution &s:result.solutions)if(pass||(s.hdop<=4))for(int j=0;j<3;j++)c[j].push_back(s.x[j]);
        if(!c[0].empty())
        {
            const double xyz[3]={octave_median(c[0]),octave_median(c[1]),octave_median(c[2])};
            obs_writer.set_approx_position(xyz);
        }
        obs_writer.close();
        say("wrote "+cfg.obs_filename);
    }
    //SBAS: what each satellite sent, and the fixes that used it
    for(const auto &kv:sbas_corr)
    {
        std::string types;
        for(int ty=0;ty<64;ty++)if(kv.second.type_count[ty])types+=fmt(" MT%d x%d",ty,kv.second.type_count[ty]);
        const double tn=clock_set?(double)ss.gps_week*604800.0+t_rx_of(processed):kv.second.last_t;
        const int used=sbas_fixes.count(kv.first)?sbas_fixes[kv.first]:0;
        int holds=sbas_holds.count(kv.first)?sbas_holds[kv.first]:0;
        for(const SbasChan &k:sbas_chans)if(!k.removed&&(k.ch->prn()==kv.first))holds+=k.ch->status().holds;
        const std::string sys=sbas_system_name(kv.first);
        say(fmt("SBAS S%d",kv.first)+(sys.empty()?std::string():" ("+sys+")")+fmt(": %s (%s); its corrections were in %d of the %d fixes",kv.second.summary(tn).c_str(),types.c_str()+1,used,(int)result.solutions.size())+
            (holds?fmt("; held through %d dips",holds):std::string()));
        result.sbas_messages[kv.first]=kv.second.messages;
        result.sbas_fixes+=used;
    }
    if(sbas_on&&sbas_corr.empty()&&!sbas_chans.empty())say("SBAS: no messages decoded");
    if(sbas_implausible||l1c_implausible)
        say(fmt("the searches' detections that can't be satellites from here, left out: %d SBAS (no satellite in view on the PRN), %d QZSS L1C (geostationary, below the horizon)",
                sbas_implausible,l1c_implausible));
    if(result.solutions.empty())say("no position solutions (they need the time from the nav data and ephemerides for 4 satellites, at least 7 to 12 seconds for GPS and about 30 for Galileo, or a nav file)");
    else
    {
        std::vector<double> lat,lon,h;
        for(auto &lla:result.solutions_lla)
        {
            lat.push_back(lla[0]);
            lon.push_back(lla[1]);
            h.push_back(lla[2]);
        }
        if(cfg.have_reference)for(int j=0;j<3;j++)result.reference_lla[j]=cfg.reference_lla[j];
        else
        {
            result.reference_lla[0]=octave_median(lat);
            result.reference_lla[1]=octave_median(lon);
            result.reference_lla[2]=octave_median(h);
            for(size_t k=0;k<result.solutions.size();k++)
            {
                const Solution &s=result.solutions[k];
                ecef_to_enu(s.x[0],s.x[1],s.x[2],result.reference_lla[0],result.reference_lla[1],result.reference_lla[2],result.solutions_enu[k][0],result.solutions_enu[k][1],result.solutions_enu[k][2]);
            }
        }
        std::vector<double> east,north,up,dist;
        for(auto &enu:result.solutions_enu)
        {
            east.push_back(enu[0]);
            north.push_back(enu[1]);
            up.push_back(enu[2]);
            dist.push_back(std::sqrt(enu[0]*enu[0]+enu[1]*enu[1]+enu[2]*enu[2]));
        }
        double se=octave_std(east),sn=octave_std(north),su=octave_std(up);
        if(cfg.graphic)
        {
            say(fmt("%d position solutions (code and carrier phase filter, %s",(int)result.solutions.size(),cfg.dynamics.c_str())+((graphic.restarts>0)?fmt(", started again %d time%s)",graphic.restarts,(graphic.restarts==1)?"":"s"):std::string(")")));
            const GraphicFilter::Counts &gc=graphic.counts;
            say(fmt("carrier phase: %lld arcs, %lld cycle slips mended, %lld slips and %lld jumps started new arcs",gc.arcs,gc.mended,gc.slips,gc.gated));
        }
        else say(fmt("%d position solutions",(int)result.solutions.size())+(cfg.kalman?fmt(" (navigation filter, %s",cfg.dynamics.c_str())+((nav.restarts>0)?fmt(", started again %d time%s)",nav.restarts,(nav.restarts==1)?"":"s"):std::string(")")):std::string(" (least squares)")));
        for(const auto &kv:outliers)say(fmt("%s was left out of %d positions as an outlier",kv.first.str().c_str(),kv.second));
        if(cfg.multipath_window>0)
        {
            std::string mp;
            for(Chan &k:chans)
            {
                if(k.removed)continue;
                const double v=k.mp.variance(cfg.multipath_min);
                if(!std::isfinite(v))continue;
                result.multipath[k.ch->sat()]=std::sqrt(v);
                mp+=fmt(" %s %.2f",k.ch->sat().str().c_str(),std::sqrt(v));
            }
            if(!mp.empty())say(fmt("multipath (m rms of each smoothed pseudorange, from its code minus carrier over the last %.0f s):",cfg.multipath_window)+mp);
        }
        say(fmt("median solution lat=%.7f lon=%.7f height=%.1fm (%.1fm above sea level, EGM96)",octave_median(lat),octave_median(lon),octave_median(h),octave_median(h)-geoid_height_egm96(octave_median(lat),octave_median(lon))));
        {
            //(a warm start from a few saved ephemerides fixes from the first
            //seconds on just those, which can be poor geometry for most of a
            //short recording)
            std::vector<double> glat,glon,gh,ge,gn,gu;
            for(size_t k=0;k<result.solutions.size();k++)
            {
                if(!(result.solutions[k].hdop<=4))continue;
                glat.push_back(result.solutions_lla[k][0]);
                glon.push_back(result.solutions_lla[k][1]);
                gh.push_back(result.solutions_lla[k][2]);
                ge.push_back(result.solutions_enu[k][0]);
                gn.push_back(result.solutions_enu[k][1]);
                gu.push_back(result.solutions_enu[k][2]);
            }
            if(!glat.empty()&&(glat.size()<result.solutions.size()))
            {
                say(fmt("median of the %d solutions with HDOP 4 or less (of %d): lat=%.7f lon=%.7f height=%.1fm",(int)glat.size(),(int)result.solutions.size(),octave_median(glat),octave_median(glon),octave_median(gh))+
                    (cfg.have_reference?fmt(", offset from reference east=%.1fm north=%.1fm up=%.1fm",octave_median(ge),octave_median(gn),octave_median(gu)):std::string()));
                //(their spread too: a live warm start's first 5 s, from 6
                //satellites at HDOP 18.5 and 200 m out, had made two hours'
                //std up 7.7 m)
                if(glat.size()>=2)say(fmt("std east=%.1fm north=%.1fm up=%.1fm (of those; of all: %.1fm, %.1fm, %.1fm)",octave_std(ge),octave_std(gn),octave_std(gu),se,sn,su));
                else say(fmt("std east=%.1fm north=%.1fm up=%.1fm",se,sn,su));
            }
            else say(fmt("std east=%.1fm north=%.1fm up=%.1fm",se,sn,su));
        }
        if(cfg.have_reference)
        {
            say(fmt("median offset from reference east=%.1fm north=%.1fm up=%.1fm",octave_median(east),octave_median(north),octave_median(up)));
            say(fmt("median solution distance from reference %.1fm",octave_median(dist)));
        }
    }

    if(!cfg.out_dir.empty()&&!live)
    {
        if(!write_receiver_csvs(cfg.out_dir,result,error))return false;
        say("wrote CSV files to "+cfg.out_dir);
    }
    return true;
}

}
