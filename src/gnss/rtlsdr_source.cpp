#include "rtlsdr_source.h"

#ifdef GNSS_HAVE_RTLSDR
#include <rtl-sdr.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <iterator>
#include <mutex>
#include <thread>
#include <vector>
#endif

namespace gnss {

RtlSdrTuning rtlsdr_tuned_centre(uint32_t rf,uint32_t fs,uint32_t tuner_xtal,uint32_t rtl_xtal)
{
    RtlSdrTuning t;
    if(!tuner_xtal||!rtl_xtal)return t;
    //r82xx_set_bandwidth, the bandwidth being the sample rate (librtlsdr
    //passes dev->rate): the tuner's IF
    static const int lp[]={1700000,1600000,1550000,1450000,1200000,900000,700000,550000,450000,350000};
    const int HP1=350000,HP2=380000;
    int bw=(int)fs;
    uint32_t ifq;
    if(bw>6000000)ifq=4570000;
    else if(bw>lp[0]+HP1+HP2)ifq=3570000;
    else
    {
        ifq=2300000;
        int real_bw=0;
        if(bw>lp[0]+HP1)
        {
            bw-=HP2;
            ifq+=HP2;
            real_bw+=HP2;
        }
        if(bw>lp[0])
        {
            bw-=HP1;
            ifq+=HP1;
            real_bw+=HP1;
        }
        unsigned i;
        for(i=0;i<sizeof(lp)/sizeof(lp[0]);++i)if(bw>lp[i])break;
        //(librtlsdr would read before its table: not a rate it handles)
        if(i==0)return t;
        --i;
        real_bw+=lp[i];
        ifq-=(uint32_t)(real_bw/2);
    }
    t.tuner_if_hz=ifq;
    //r82xx_set_pll for the LO, the centre plus the IF: the divider by the kHz,
    //then the VCO's divider vco_div=nint*65536+sdm rounded to nearest
    const uint32_t lo=rf+ifq;
    const uint32_t lo_khz=(lo+500)/1000;
    uint32_t mix_div=2;
    while(mix_div<=64)
    {
        if((lo_khz*mix_div>=1770000)&&(lo_khz*mix_div<3540000))break;
        mix_div<<=1;
    }
    if(mix_div>64)return t;
    const uint64_t vco_freq=(uint64_t)lo*mix_div;
    const uint64_t vco_div=((uint64_t)tuner_xtal+65536*vco_freq)/(2*(uint64_t)tuner_xtal);
    //(exact in a double: under 2^53) and a quarter of a step more: the
    //synthesizer's sigma-delta's own. On the mini PC's R820T the code minus
    //carrier left by the rest was the same 110 Hz at L1 (a quarter step is
    //109.86) whether the rounding was +220, +62 or -55 Hz (2.048 and 2.4 MS/s,
    //1575.42 and 1575.00 MHz)
    const double step=2.0*tuner_xtal/65536.0/mix_div;
    const double lo_true=2.0*tuner_xtal*(double)vco_div/65536.0/mix_div+0.25*step;
    //rtlsdr_set_if_freq: the demodulator's IF, truncated toward zero
    const int32_t if_reg=(int32_t)((ifq*4194304.0)/rtl_xtal*(-1));
    const double if_true=-(double)if_reg*rtl_xtal/4194304.0;
    t.mix_div=(int)mix_div;
    t.lo_error_hz=lo_true-(double)lo;
    t.if_error_hz=if_true-(double)ifq;
    t.centre_hz=(double)rf+t.lo_error_hz-t.if_error_hz;
    return t;
}

#ifdef GNSS_HAVE_RTLSDR

bool rtlsdr_available() {return true;}

std::string rtlsdr_devices()
{
    std::string s;
    const uint32_t n=rtlsdr_get_device_count();
    for(uint32_t i=0;i<n;i++)
    {
        char m[256]={0},p[256]={0},sn[256]={0};
        rtlsdr_get_device_usb_strings(i,m,p,sn);
        s+=std::to_string(i)+": "+m+", "+p+", SN "+sn+"\n";
    }
    return s;
}

struct RtlSdrSource::Impl
{
    rtlsdr_dev_t *dev=nullptr;
    RtlSdrSettings set;
    double fs=0;
    RtlSdrTuning tuning;
    double gain=NAN;
    std::string what;
    bool bias_on=false;
    std::thread th;
    //(the USB thread's buffers, or a run of zeros where some were dropped
    //because the receiver was behind: only the samples count to max_q)
    struct Chunk
    {
        std::vector<uint8_t> b;
        long long zeros=0;
        size_t samples() const {return zeros?(size_t)zeros:b.size()/2;}
    };
    std::mutex m;
    std::condition_variable cv;
    std::deque<Chunk> q;
    size_t q_data=0,max_q=0;
    bool stopping=false,ended=false;
    bool started=false;//(the stream starts at the first read())
    void start();
    //(the longest the receiver went between reads, and when: s from the start)
    std::chrono::steady_clock::time_point last_read,read0;
    double longest_gap=0,longest_at=0;
    long long behind=0;
    //(lost: from the wall clock, each second's fewest samples behind it)
    std::atomic<long long> lost{0};
    long long got=0;
    bool have_t0=false;
    std::chrono::steady_clock::time_point t0,sec_t;
    double sec_min=INFINITY,prev_min=NAN;
    //(what read() is part way through)
    Chunk cur;
    size_t cur_at=0;

    static void callback(unsigned char *buf,uint32_t len,void *ctx)
    {
        Impl &p=*(Impl*)ctx;
        const size_t n=len/2;
        p.check_clock(std::chrono::steady_clock::now(),n);
        Chunk c;
        c.b.assign(buf,buf+2*n);
        std::lock_guard<std::mutex> lk(p.m);
        if(p.stopping)return;
        //(the receiver behind: the oldest samples go, their place kept with zeros)
        while(p.q_data+n>p.max_q)
        {
            auto it=p.q.begin();
            while((it!=p.q.end())&&it->zeros)++it;
            if(it==p.q.end())break;
            const size_t k=it->b.size()/2;
            p.q_data-=k;
            p.behind+=(long long)k;
            std::vector<uint8_t>().swap(it->b);
            it->zeros=(long long)k;
            if((it!=p.q.begin())&&std::prev(it)->zeros)
            {
                std::prev(it)->zeros+=it->zeros;
                p.q.erase(it);
            }
        }
        p.q_data+=n;
        p.q.push_back(std::move(c));
        p.cv.notify_one();
    }

    //each second, the fewest samples behind the wall clock (just after a
    //buffer comes): a step up past the rate's own drift (the crystal's
    //error) is samples the dongle lost
    void check_clock(std::chrono::steady_clock::time_point now,size_t n)
    {
        if(!have_t0)
        {
            have_t0=true;
            t0=sec_t=now;
        }
        got+=(long long)n;
        const double behind_clock=std::chrono::duration<double>(now-t0).count()*fs-(double)got;
        sec_min=std::min(sec_min,behind_clock);
        if(std::chrono::duration<double>(now-sec_t).count()>=1)
        {
            //(more than 2 ms more than the second before)
            if(std::isfinite(prev_min)&&(sec_min-prev_min>0.002*fs))lost+=(long long)std::llround(sec_min-prev_min);
            prev_min=sec_min;
            sec_min=INFINITY;
            sec_t=now;
        }
    }

    //rms (LSB, each of I and Q) and the share at 0 or 255 over 50 ms at a gain
    bool level(int gain_tenths,double &rms,double &clip)
    {
        if(rtlsdr_set_tuner_gain(dev,gain_tenths)<0)return false;
        std::vector<uint8_t> b((size_t)(2*std::llround(0.05*fs))/512*512+512);
        int nr=0;
        rtlsdr_reset_buffer(dev);
        //(the first lot, from before the gain changed, thrown away)
        if((rtlsdr_read_sync(dev,b.data(),(int)b.size(),&nr)<0)||(rtlsdr_read_sync(dev,b.data(),(int)b.size(),&nr)<0)||(nr<=0))return false;
        double ss=0;
        long long c=0;
        for(int i=0;i<nr;i++)
        {
            const double v=b[(size_t)i]-127.5;
            ss+=v*v;
            c+=(b[(size_t)i]==0)||(b[(size_t)i]==255);
        }
        rms=std::sqrt(ss/nr);
        clip=(double)c/nr;
        return true;
    }
};

RtlSdrSource::RtlSdrSource():impl(new Impl) {}
RtlSdrSource::~RtlSdrSource() {close();}

bool RtlSdrSource::open(const RtlSdrSettings &s)
{
    close();
    Impl &p=*impl;
    p.set=s;
    const uint32_t n=rtlsdr_get_device_count();
    if(!n)
    {
        err="no RTL-SDR found (librtlsdr sees no devices: is it plugged in, and the TV driver dvb_usb_rtl28xxu not holding it?)";
        return false;
    }
    int index=s.index;
    if((index<0)&&!s.serial.empty())
    {
        index=rtlsdr_get_index_by_serial(s.serial.c_str());
        if(index<0)
        {
            err="no RTL-SDR with serial "+s.serial+": librtlsdr sees\n"+rtlsdr_devices();
            return false;
        }
    }
    if(index<0)index=0;
    if((uint32_t)index>=n)
    {
        err="no RTL-SDR "+std::to_string(index)+": librtlsdr sees\n"+rtlsdr_devices();
        return false;
    }
    char maker[256]={0},product[256]={0},serial[256]={0};
    rtlsdr_get_device_usb_strings((uint32_t)index,maker,product,serial);
    if(rtlsdr_open(&p.dev,(uint32_t)index)<0)
    {
        p.dev=nullptr;
        err="can't open the RTL-SDR (another program using it, or the TV driver dvb_usb_rtl28xxu holding it: sudo modprobe -r dvb_usb_rtl28xxu with it unplugged)";
        return false;
    }
    const rtlsdr_tuner tt=rtlsdr_get_tuner_type(p.dev);
    const bool r82=(tt==RTLSDR_TUNER_R820T)||(tt==RTLSDR_TUNER_R828D);
    const char *tname=(tt==RTLSDR_TUNER_R820T)?"R820T":((tt==RTLSDR_TUNER_R828D)?"R828D":((tt==RTLSDR_TUNER_E4000)?"E4000":"an unknown"));
    auto fail=[&](const std::string &e)
    {
        err=e;
        rtlsdr_close(p.dev);
        p.dev=nullptr;
        return false;
    };
    if((s.fs<900e3)||(s.fs>3.2e6))return fail("an RTL-SDR's sample rate is 0.9 to 3.2 MS/s (2.4 MS/s is the most without losing samples)");
    if(rtlsdr_set_sample_rate(p.dev,(uint32_t)std::llround(s.fs))<0)return fail("the RTL-SDR won't take that sample rate");
    p.fs=rtlsdr_get_sample_rate(p.dev);
    if((p.fs<1000)||(std::fmod(p.fs,1000)!=0))
    {
        char b[160];
        snprintf(b,sizeof(b),"the RTL-SDR's real sample rate is %.3f S/s, not a whole number of kHz: try 2400000",p.fs);
        return fail(b);
    }
    //(the RTL2832U's own AGC off; no ppm correction: the receiver learns the
    //oscillator's offset itself, and the centre's rounding below is for the
    //crystal as it is)
    rtlsdr_set_agc_mode(p.dev,0);
    rtlsdr_set_freq_correction(p.dev,0);
    const uint32_t rf=(uint32_t)std::llround(s.rf_hz);
    if(rtlsdr_set_center_freq(p.dev,rf)<0)return fail("the RTL-SDR won't tune to that frequency");
    uint32_t rtl_xtal=28800000,tuner_xtal=28800000;
    rtlsdr_get_xtal_freq(p.dev,&rtl_xtal,&tuner_xtal);
    if(r82)p.tuning=rtlsdr_tuned_centre(rf,(uint32_t)p.fs,tuner_xtal,rtl_xtal);
    const bool rounding_known=std::isfinite(p.tuning.centre_hz);
    if(!rounding_known)
    {
        //(another tuner: its rounding isn't known; the receiver's code minus
        //carrier measures what it is)
        p.tuning=RtlSdrTuning();
        p.tuning.centre_hz=rf;
    }
    //the gain: the nearest the tuner has to the one given, or the most for
    //about gain_rms LSB rms without clipping
    rtlsdr_set_tuner_gain_mode(p.dev,1);
    std::vector<int> gains;
    const int ng=rtlsdr_get_tuner_gains(p.dev,nullptr);
    if(ng>0)
    {
        gains.resize((size_t)ng);
        rtlsdr_get_tuner_gains(p.dev,gains.data());
    }
    std::string gain_how;
    if(std::isfinite(s.gain_db)||gains.empty())
    {
        const double want=10*(std::isfinite(s.gain_db)?s.gain_db:40);
        int g=gains.empty()?(int)std::lround(want):gains[0];
        for(int v:gains)if(std::abs(v-want)<std::abs(g-want))g=v;
        rtlsdr_set_tuner_gain(p.dev,g);
        p.gain=g/10.0;
        gain_how="as given";
    }
    else
    {
        //(the gains go up: the most whose rms is under gain_rms with almost no clipping)
        int lo=0,hi=(int)gains.size()-1,pick=0;
        double rms=0,clip=0,rms_pick=NAN;
        while(lo<=hi)
        {
            const int mid=(lo+hi)/2;
            if(!p.level(gains[(size_t)mid],rms,clip))return fail("couldn't read the RTL-SDR's samples to set its gain");
            if((rms<=s.gain_rms)&&(clip<1e-4))
            {
                pick=mid;
                rms_pick=rms;
                lo=mid+1;
            }
            else hi=mid-1;
        }
        if(!std::isfinite(rms_pick)&&!p.level(gains[(size_t)pick],rms_pick,clip))return fail("couldn't read the RTL-SDR's samples to set its gain");
        rtlsdr_set_tuner_gain(p.dev,gains[(size_t)pick]);
        p.gain=gains[(size_t)pick]/10.0;
        char b[96];
        snprintf(b,sizeof(b),"chosen: %.1f LSB rms",rms_pick);
        gain_how=b;
    }
    if(s.bias_t)
    {
#ifdef GNSS_RTLSDR_BIAS_TEE
        if(rtlsdr_set_bias_tee(p.dev,1)<0)return fail("the RTL-SDR won't switch its bias-T on");
        p.bias_on=true;
#else
        return fail("this librtlsdr has no bias-T call (rtlsdr_set_bias_tee): 2.0 or later has");
#endif
    }
    char rounding[128];
    if(rounding_known)snprintf(rounding,sizeof(rounding),"its LO %+.1f Hz, the IF register %+.1f Hz",p.tuning.lo_error_hz,p.tuning.if_error_hz);
    else snprintf(rounding,sizeof(rounding),"its rounding not known");
    char b[640];
    snprintf(b,sizeof(b),"RTL-SDR %s %s, SN %s, %s tuner: centre %.6f MHz (asked %.6f: %s), %.4g MS/s, gain %.1f dB (%s)%s",
             maker,product,serial,tname,p.tuning.centre_hz/1e6,rf/1e6,rounding,p.fs/1e6,p.gain,gain_how.c_str(),p.bias_on?", bias-T on":"");
    p.what=b;
    //(the samples come from the first read() on: the receiver's setup
    //between here and then took 3 to 7 s on the mini PC, which a second's queue
    //turned into zeros)
    p.max_q=(size_t)std::llround(std::max(0.2,s.queue_s)*p.fs);
    p.stopping=false;
    p.ended=false;
    p.started=false;
    return true;
}

void RtlSdrSource::Impl::start()
{
    //librtlsdr's thread, into the queue
    rtlsdr_reset_buffer(dev);
    const uint32_t nb=(uint32_t)std::max(2,set.buffers);
    const uint32_t bl=(uint32_t)std::max(512,set.buffer_bytes/512*512);
    Impl *ip=this;
    th=std::thread([ip,nb,bl]
    {
        rtlsdr_read_async(ip->dev,&Impl::callback,ip,nb,bl);
        std::lock_guard<std::mutex> lk(ip->m);
        ip->ended=true;
        ip->cv.notify_all();
    });
    started=true;
}

void RtlSdrSource::close()
{
    Impl &p=*impl;
    if(!p.dev)return;
    {
        std::lock_guard<std::mutex> lk(p.m);
        p.stopping=true;
    }
    if(p.started)rtlsdr_cancel_async(p.dev);
    if(p.th.joinable())p.th.join();
    p.started=false;
#ifdef GNSS_RTLSDR_BIAS_TEE
    //(librtlsdr leaves it as it was when it closes)
    if(p.bias_on)rtlsdr_set_bias_tee(p.dev,0);
#endif
    p.bias_on=false;
    rtlsdr_close(p.dev);
    p.dev=nullptr;
    p.q.clear();
    p.q_data=0;
}

double RtlSdrSource::sample_rate() const {return impl->fs;}
std::string RtlSdrSource::description() const {return impl->what;}
double RtlSdrSource::centre_hz() const {return impl->tuning.centre_hz;}
RtlSdrTuning RtlSdrSource::tuning() const {return impl->tuning;}
double RtlSdrSource::gain_db() const {return impl->gain;}
long long RtlSdrSource::lost_samples() const {return impl->lost.load();}
long long RtlSdrSource::behind_samples() const
{
    std::lock_guard<std::mutex> lk(impl->m);
    return impl->behind;
}

size_t RtlSdrSource::read(cf *out,size_t n)
{
    Impl &p=*impl;
    if(!p.dev)return 0;
    const auto now=std::chrono::steady_clock::now();
    if(!p.started)
    {
        p.start();
        p.read0=now;
    }
    else
    {
        const double g=std::chrono::duration<double>(now-p.last_read).count();
        if(g>p.longest_gap)
        {
            p.longest_gap=g;
            p.longest_at=std::chrono::duration<double>(now-p.read0).count();
        }
    }
    size_t got=0;
    while(got<n)
    {
        const size_t have=p.cur.samples();
        if(p.cur_at<have)
        {
            const size_t k=std::min(n-got,have-p.cur_at);
            if(p.cur.zeros)std::fill(out+got,out+got+k,cf(0,0));
            else convert_samples(p.cur.b.data()+2*p.cur_at,k,SampleFormat::U8,out+got);
            p.cur_at+=k;
            got+=k;
            continue;
        }
        std::unique_lock<std::mutex> lk(p.m);
        //(5 s with nothing: it's stopped)
        if(!p.cv.wait_for(lk,std::chrono::seconds(5),[&]{return !p.q.empty()||p.ended;}))
        {
            err="no samples from the RTL-SDR for 5 s";
            break;
        }
        if(p.q.empty())
        {
            err="the RTL-SDR stopped sending (unplugged?)";
            break;
        }
        p.cur=std::move(p.q.front());
        p.q.pop_front();
        if(!p.cur.zeros)p.q_data-=p.cur.samples();
        p.cur_at=0;
    }
    p.last_read=std::chrono::steady_clock::now();
    return got;
}

std::string RtlSdrSource::reading() const
{
    char b[160];
    snprintf(b,sizeof(b),"the longest between the receiver's reads %.2f s, %.1f s in",impl->longest_gap,impl->longest_at);
    return b;
}

#else

bool rtlsdr_available() {return false;}
std::string rtlsdr_devices() {return std::string();}

struct RtlSdrSource::Impl {RtlSdrTuning tuning;};
RtlSdrSource::RtlSdrSource():impl(new Impl) {}
RtlSdrSource::~RtlSdrSource()=default;
bool RtlSdrSource::open(const RtlSdrSettings &)
{
    err="this program was built without librtlsdr (install librtlsdr-dev and build again): no --rtlsdr";
    return false;
}
void RtlSdrSource::close() {}
double RtlSdrSource::sample_rate() const {return 0;}
size_t RtlSdrSource::read(cf *,size_t) {return 0;}
std::string RtlSdrSource::description() const {return "RTL-SDR (not built in)";}
double RtlSdrSource::centre_hz() const {return NAN;}
RtlSdrTuning RtlSdrSource::tuning() const {return impl->tuning;}
double RtlSdrSource::gain_db() const {return NAN;}
long long RtlSdrSource::lost_samples() const {return 0;}
long long RtlSdrSource::behind_samples() const {return 0;}
std::string RtlSdrSource::reading() const {return std::string();}

#endif

}
