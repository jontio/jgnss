#include "sdrplay_source.h"
#include "sample_numbering.h"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <mutex>
#include <vector>

#ifdef GNSS_HAVE_SDRPLAY
#include <sdrplay_api.h>
#endif

namespace gnss {

#ifdef GNSS_HAVE_SDRPLAY

bool sdrplay_available() {return true;}

struct SdrplaySource::Impl
{
    SdrplaySettings set;
    sdrplay_api_DeviceT dev{};
    bool api_open=false,selected=false,started=false;
    std::string name;

    //the API's callback thread's samples for read(): chunks of samples, or
    //of zeros for samples it lost
    struct Chunk
    {
        std::vector<cf> s;
        long long zeros=0;
        bool behind=false;//(zeros because read() wasn't keeping up, else the API lost them)
    };
    std::mutex m;
    std::condition_variable cv;
    std::deque<Chunk> q;
    size_t held=0;          //samples in q's chunks (not counting zeros)
    size_t cap=0;           //the most to hold (read() not keeping up beyond that)
    //(read()'s own, outside the lock: the chunk it's taking samples from)
    Chunk cur;
    size_t cur_pos=0;
    //(the callback's own: the API's sample numbers, for the samples it lost,
    //and the samples it's holding back while it decides a jump)
    SampleNumbering numbering{8e6};
    std::vector<SampleNumbering::Piece> ready;
    long long lost=0,lost_times=0;//by the API (its numbers jumped, and the time agreed)
    //(jumps in its numbers that weren't samples lost)
    long long renumbered=0,renumbered_times=0;
    std::string renumbered_first;
    long long behind=0,behind_times=0;//dropped here as read() wasn't keeping up
    bool last_behind=false;
    //(each decision on a jump, for the log as it goes: take_notes())
    NumberingReport report{8e6};
    std::vector<std::string> notes;

    bool stopping=false;
    std::string failure;

    static double steady_now() {return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}

    long long settle=0;//samples still to leave out after the start
    void push(const short *xi,const short *xq,unsigned int n,unsigned int first,bool reset)
    {
        //(the first half second is left out: the RSP's AGC takes it from
        //its starting gain to the set point, 20 dB in 200 ms, which isn't
        //noise a search can take)
        if(settle>0)
        {
            settle-=n;
            numbering.restart();
            return;
        }
        //(the numbers are the callback's own; the samples converted before
        //taking the lock, which read() only holds to take a chunk)
        const double now=steady_now();
        std::vector<cf> s(n);
        const float k=1.0f/32768;
        for(unsigned int i=0;i<n;i++)s[i]=cf(k*xi[i],k*xq[i]);
        ready.clear();
        numbering.add(first,std::move(s),now,reset,ready);
        //(when each decided jump came, in UTC: the system clock now, less
        //how long ago it came by the steady one)
        const double utc=std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
        std::lock_guard<std::mutex> lock(m);
        if(!numbering.made.empty())
        {
            for(const SampleNumbering::Decision &d:numbering.made)report.add(d,utc-(now-d.t));
            numbering.made.clear();
            renumbered=numbering.renumbered;
            renumbered_times=numbering.renumbered_times;
            renumbered_first=numbering.describe_jumps();
        }
        for(std::string &l:report.due(now))notes.push_back(std::move(l));
        for(SampleNumbering::Piece &p:ready)
        {
            //(counted when read() gives the zeros out, not here: the RSP
            //goes on after the receiver has stopped reading)
            if(p.zeros>0)
            {
                Chunk z;
                z.zeros=p.zeros;
                q.push_back(z);
                continue;
            }
            const size_t m_n=p.s.size();
            if(held+m_n>cap)
            {
                //read() isn't keeping up: these become zeros too, so the
                //time after them stays right
                Chunk z;
                z.zeros=(long long)m_n;
                z.behind=true;
                q.push_back(z);
            }
            else
            {
                held+=m_n;
                Chunk c;
                c.s=std::move(p.s);
                q.push_back(std::move(c));
            }
        }
        if(!ready.empty())cv.notify_one();
    }

    static void stream_a(short *xi,short *xq,sdrplay_api_StreamCbParamsT *p,unsigned int n,unsigned int reset,void *ctx)
    {
        static_cast<Impl*>(ctx)->push(xi,xq,n,p->firstSampleNum,reset!=0);
    }
    static void stream_b(short*,short*,sdrplay_api_StreamCbParamsT*,unsigned int,unsigned int,void*) {}
    static void event(sdrplay_api_EventT id,sdrplay_api_TunerSelectT tuner,sdrplay_api_EventParamsT *p,void *ctx)
    {
        Impl *s=static_cast<Impl*>(ctx);
        if(id==sdrplay_api_PowerOverloadChange)
        {
            //(the API wants each overload message acknowledged)
            sdrplay_api_Update(s->dev.dev,tuner,sdrplay_api_Update_Ctrl_OverloadMsgAck,sdrplay_api_Update_Ext1_None);
            fprintf(stderr,"SDRplay: %s\n",(p->powerOverloadParams.powerOverloadChangeType==sdrplay_api_Overload_Detected)?"overload: reduce the gain (--lna)":"overload corrected");
        }
        else if((id==sdrplay_api_DeviceRemoved)||(id==sdrplay_api_DeviceFailure))
        {
            std::lock_guard<std::mutex> lock(s->m);
            s->failure=(id==sdrplay_api_DeviceRemoved)?"the RSP was removed":"the RSP failed";
            s->stopping=true;
            s->cv.notify_all();
        }
    }
};

SdrplaySource::SdrplaySource():impl(new Impl) {}

SdrplaySource::~SdrplaySource()
{
    close();
}

bool SdrplaySource::open(const SdrplaySettings &s)
{
    close();
    Impl &d=*impl;
    {
        std::lock_guard<std::mutex> lock(d.m);
        d.q.clear();
        d.held=0;
        d.cur=Impl::Chunk();
        d.cur_pos=0;
        d.numbering=SampleNumbering(s.fs);
        d.ready.clear();
        d.report=NumberingReport(s.fs);
        d.notes.clear();
        d.lost=d.lost_times=0;
        d.renumbered=d.renumbered_times=0;
        d.renumbered_first.clear();
        d.behind=d.behind_times=0;
        d.last_behind=false;
        d.settle=(long long)(0.5*s.fs);

        d.stopping=false;
        d.failure.clear();
    }
    d.set=s;
    d.cap=(size_t)s.fs;//(a second)
    auto fail=[&](const std::string &what,sdrplay_api_ErrT e)
    {
        err=what+" ("+sdrplay_api_GetErrorString(e)+")";
        close();
        return false;
    };
    sdrplay_api_ErrT e=sdrplay_api_Open();
    if(e!=sdrplay_api_Success)return fail("can't open the SDRplay API: is its service running (systemctl status sdrplay)?",e);
    d.api_open=true;
    float ver=0;
    e=sdrplay_api_ApiVersion(&ver);
    if(e!=sdrplay_api_Success)return fail("can't get the SDRplay API's version",e);
    if(ver!=SDRPLAY_API_VERSION)fprintf(stderr,"SDRplay: the API service is %.2f, this was built with %.2f\n",ver,SDRPLAY_API_VERSION);
    sdrplay_api_LockDeviceApi();
    sdrplay_api_DeviceT devs[SDRPLAY_MAX_DEVICES];
    unsigned int n=0;
    e=sdrplay_api_GetDevices(devs,&n,SDRPLAY_MAX_DEVICES);
    int pick=-1;
    if(e==sdrplay_api_Success)for(unsigned int i=0;i<n;i++)if(s.serial.empty()||(s.serial==devs[i].SerNo))
    {
        pick=(int)i;
        break;
    }
    if(pick<0)
    {
        sdrplay_api_UnlockDeviceApi();
#ifdef _WIN32
        err=s.serial.empty()?"no SDRplay RSP found (is it plugged in, SDRconnect closed, and not shared with WSL: usbipd list says \"Not shared\"?)":"no SDRplay RSP with serial "+s.serial;
#else
        err=s.serial.empty()?"no SDRplay RSP found (with WSL, is it attached: usbipd attach --wsl --busid ...?)":"no SDRplay RSP with serial "+s.serial;
#endif
        close();
        return false;
    }
    d.dev=devs[pick];
    e=sdrplay_api_SelectDevice(&d.dev);
    sdrplay_api_UnlockDeviceApi();
    if(e!=sdrplay_api_Success)return fail("can't select the RSP (is something else using it?)",e);
    d.selected=true;
    const bool rsp1a=(d.dev.hwVer==SDRPLAY_RSP1A_ID)||(d.dev.hwVer==SDRPLAY_RSP1B_ID);
    if(s.bias_t&&!rsp1a)
    {
        err="--bias-t is only done for the RSP1A and RSP1B here";
        close();
        return false;
    }
    sdrplay_api_DeviceParamsT *p=nullptr;
    e=sdrplay_api_GetDeviceParams(d.dev.dev,&p);
    if((e!=sdrplay_api_Success)||!p||!p->rxChannelA)return fail("can't get the RSP's parameters",e);
    p->devParams->fsFreq.fsHz=s.fs;
    p->devParams->mode=s.bulk?sdrplay_api_BULK:sdrplay_api_ISOCH;
    sdrplay_api_RxChannelParamsT *ch=p->rxChannelA;
    ch->tunerParams.rfFreq.rfHz=s.rf_hz;
    ch->tunerParams.bwType=(sdrplay_api_Bw_MHzT)s.bandwidth_khz;
    ch->tunerParams.ifType=sdrplay_api_IF_Zero;
    ch->tunerParams.gain.LNAstate=(unsigned char)std::max(0,s.lna_state);
    if(s.gain_reduction_db>=0)
    {
        ch->tunerParams.gain.gRdB=s.gain_reduction_db;
        ch->ctrlParams.agc.enable=sdrplay_api_AGC_DISABLE;
    }
    else
    {
        ch->tunerParams.gain.gRdB=40;
        ch->ctrlParams.agc.enable=sdrplay_api_AGC_5HZ;
        ch->ctrlParams.agc.setPoint_dBfs=s.agc_setpoint_dbfs;
    }
    ch->ctrlParams.decimation.enable=0;
    ch->ctrlParams.dcOffset.DCenable=1;
    ch->ctrlParams.dcOffset.IQenable=1;
    if(rsp1a)
    {
        ch->rsp1aTunerParams.biasTEnable=s.bias_t?1:0;
        p->devParams->rsp1aParams.rfNotchEnable=0;
        p->devParams->rsp1aParams.rfDabNotchEnable=0;
    }
    sdrplay_api_CallbackFnsT cb{};
    cb.StreamACbFn=Impl::stream_a;
    cb.StreamBCbFn=Impl::stream_b;
    cb.EventCbFn=Impl::event;
    e=sdrplay_api_Init(d.dev.dev,&cb,&d);
    if(e!=sdrplay_api_Success)return fail("can't start the RSP's stream",e);
    d.started=true;
    const char *model=(d.dev.hwVer==SDRPLAY_RSP1A_ID)?"RSP1A":(d.dev.hwVer==SDRPLAY_RSP1B_ID)?"RSP1B":(d.dev.hwVer==SDRPLAY_RSP1_ID)?"RSP1":
                      (d.dev.hwVer==SDRPLAY_RSP2_ID)?"RSP2":(d.dev.hwVer==SDRPLAY_RSPduo_ID)?"RSPduo":"RSPdx";
    char buf[256];
    snprintf(buf,sizeof(buf),"SDRplay %s %s at %.6f MHz, %g MS/s, %d kHz filter, LNA state %d, %s%s",model,d.dev.SerNo,s.rf_hz/1e6,s.fs/1e6,s.bandwidth_khz,s.lna_state,
             (s.gain_reduction_db>=0)?(std::to_string(s.gain_reduction_db)+" dB IF gain reduction").c_str():("AGC to "+std::to_string(s.agc_setpoint_dbfs)+" dBFS").c_str(),
             s.bias_t?", bias-T on":"");
    d.name=buf;
    return true;
}

void SdrplaySource::close()
{
    Impl &d=*impl;
    if(d.started)sdrplay_api_Uninit(d.dev.dev);
    if(d.selected)sdrplay_api_ReleaseDevice(&d.dev);
    if(d.api_open)sdrplay_api_Close();
    d.started=d.selected=d.api_open=false;
    std::lock_guard<std::mutex> lock(d.m);
    d.stopping=true;
    d.cv.notify_all();
}

double SdrplaySource::sample_rate() const {return impl->set.fs;}

size_t SdrplaySource::read(cf *out,size_t n)
{
    Impl &d=*impl;
    size_t got=0;
    while(got<n)
    {
        if(d.cur_pos>=(d.cur.zeros?(size_t)d.cur.zeros:d.cur.s.size()))
        {
            //the next chunk (the lock held just to take it)
            std::unique_lock<std::mutex> lock(d.m);
            //(10 s with nothing and no event from the API (a USB glitch, a
            //laptop's lid closed and opened, the API's service stalled): the
            //input's ended, rather than the receiver waiting for ever with
            //its last position shown as now, and unable to stop)
            if(!d.cv.wait_for(lock,std::chrono::seconds(10),[&]{return !d.q.empty()||d.stopping;}))
            {
                err="no samples from the RSP for 10 s (unplugged? the SDRplay API's service stopped?)";
                break;
            }
            if(d.q.empty())
            {
                if(!d.failure.empty())err=d.failure;
                break;
            }
            d.cur=std::move(d.q.front());
            d.q.pop_front();
            d.held-=d.cur.s.size();
            d.cur_pos=0;
            if(d.cur.zeros)
            {
                //(the same lock guards the counts)
                if(d.cur.behind)
                {
                    //(drops in a row are one time)
                    if(!d.last_behind)d.behind_times++;
                    d.behind+=d.cur.zeros;
                }
                else
                {
                    d.lost+=d.cur.zeros;
                    d.lost_times++;
                }
                d.last_behind=d.cur.behind;
            }
            else d.last_behind=false;
            continue;
        }
        if(d.cur.zeros)
        {
            const size_t k=std::min(n-got,(size_t)d.cur.zeros-d.cur_pos);
            std::fill(out+got,out+got+k,cf(0,0));
            d.cur_pos+=k;
            got+=k;
        }
        else
        {
            const size_t k=std::min(n-got,d.cur.s.size()-d.cur_pos);
            std::copy(d.cur.s.begin()+(long long)d.cur_pos,d.cur.s.begin()+(long long)(d.cur_pos+k),out+got);
            d.cur_pos+=k;
            got+=k;
        }
    }
    return got;
}

std::string SdrplaySource::description() const {return impl->name;}

long long SdrplaySource::lost_samples() const
{
    std::lock_guard<std::mutex> lock(impl->m);
    return impl->lost;
}

long long SdrplaySource::lost_times() const
{
    std::lock_guard<std::mutex> lock(impl->m);
    return impl->lost_times;
}

long long SdrplaySource::behind_samples() const
{
    std::lock_guard<std::mutex> lock(impl->m);
    return impl->behind;
}

long long SdrplaySource::renumbered_samples() const
{
    std::lock_guard<std::mutex> lock(impl->m);
    return impl->renumbered;
}

long long SdrplaySource::renumbered_times() const
{
    std::lock_guard<std::mutex> lock(impl->m);
    return impl->renumbered_times;
}

std::string SdrplaySource::renumbered_first() const
{
    std::lock_guard<std::mutex> lock(impl->m);
    return impl->renumbered_first;
}

std::vector<std::string> SdrplaySource::take_notes(bool all)
{
    std::lock_guard<std::mutex> lock(impl->m);
    if(all)for(std::string &l:impl->report.due(Impl::steady_now(),true))impl->notes.push_back(std::move(l));
    std::vector<std::string> out;
    out.swap(impl->notes);
    return out;
}

#else

bool sdrplay_available() {return false;}

struct SdrplaySource::Impl {};
SdrplaySource::SdrplaySource():impl(new Impl) {}
SdrplaySource::~SdrplaySource() {}
bool SdrplaySource::open(const SdrplaySettings &)
{
    err="this build has no SDRplay support: the SDRplay API wasn't installed when it was built";
    return false;
}
void SdrplaySource::close() {}
double SdrplaySource::sample_rate() const {return 0;}
size_t SdrplaySource::read(cf *,size_t) {return 0;}
std::string SdrplaySource::description() const {return "SDRplay";}
long long SdrplaySource::lost_samples() const {return 0;}
long long SdrplaySource::lost_times() const {return 0;}
long long SdrplaySource::behind_samples() const {return 0;}
long long SdrplaySource::renumbered_samples() const {return 0;}
long long SdrplaySource::renumbered_times() const {return 0;}
std::string SdrplaySource::renumbered_first() const {return std::string();}
std::vector<std::string> SdrplaySource::take_notes(bool) {return {};}

#endif

}
