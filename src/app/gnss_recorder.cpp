//gnss_recorder: records IQ from an SDRplay RSP (the RSP1A) to a 16 bit
//stereo wav file laid out as SDRconnect's IQ recordings are (see
//gnss/wav_iq_writer.h), to play back into gnss_receiver --file. The RSP is
//set up as gnss_receiver --sdrplay sets it up, so a recording is what the
//receiver would have had live.
//
//  gnss_recorder --bias-t --seconds 600
//  gnss_receiver --file gnss_IQ_20261128_114242_1575920000HZ.wav --search all

#include "rtlsdr_source.h"
#include "sdrplay_source.h"
#include "wav_iq_writer.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using namespace gnss;
namespace fs=std::filesystem;

static std::atomic<int> signals(0);

static void on_signal(int)
{
    //(a second Ctrl-C stops at once, leaving the file unfinished: --repair)
    if(++signals>1)std::_Exit(130);
}

static void usage()
{
    printf(
        "usage: gnss_recorder [options]\n"
        "\n"
        "records an SDRplay RSP (the RSP1A) at 8 MS/s to a 16 bit IQ wav file laid out as\n"
        "SDRconnect's (I left, Q right), set up as gnss_receiver --sdrplay sets it up, to play\n"
        "back with gnss_receiver --file. The start (UTC, from this computer's clock) and the\n"
        "centre frequency go in a comment after the samples, so gnss_receiver still has them\n"
        "if the file is renamed. Ctrl-C stops and finishes the file.\n"
        "\n"
        "  --out FILE             the file (default gnss_IQ_YYYYMMDD_HHMMSS_<centre>HZ.wav in\n"
        "                         local time, as SDRconnect names its recordings); never\n"
        "                         written over\n"
        "  --dir DIR              where the default name goes (default the current folder)\n"
        "  --seconds S            how long (default until Ctrl-C or the disk's free space is\n"
        "                         down to --min-free-gb)\n"
        "  --min-free-gb G        the disk space to leave (default 10): a recording that\n"
        "                         wouldn't is refused, and one that gets there is stopped\n"
        "                         (8 MS/s is 32 MB/s, 1.92 GB a minute)\n"
        "  --no-comment           leave the comment out\n"
        "  --buffer S             seconds of samples held for the disk (default 4)\n"
        "  --quiet                no progress lines\n"
        "  --repair FILE          finish a recording that never was (the recorder killed,\n"
        "                         the computer stopped): its sizes from how long it is.\n"
        "                         gnss_receiver plays unfinished ones anyway\n"
        "\n"
        "the RSP, as gnss_receiver --sdrplay\n"
        "  --rf HZ                centre frequency (default 1575.92e6: L1 is 500 kHz below,\n"
        "                         away from the DC spike)\n"
        "  --bias-t               power an active antenna through the RSP's antenna socket\n"
        "  --lna N                LNA state, 0 (most gain) to 8 at L1 (default 3)\n"
        "  --gr DB                fixed IF gain reduction, 20 to 59 dB (default the RSP's AGC,\n"
        "                         at --agc-dbfs, default -30)\n"
        "  --bandwidth KHZ        IF filter: 5000, 6000, 7000 or 8000 (default 8000)\n"
        "  --sdrplay-serial S     which RSP, if there's more than one\n"
        "  --isoch                isochronous USB transfers rather than bulk\n"
        "\n"
        "or an RTL-SDR dongle, as gnss_receiver --rtlsdr: 8 bit unsigned IQ\n"
        "at 2.4 MS/s (4.8 MB/s) to an 8 bit wav file, the true centre (after its tuner's\n"
        "rounding) in the comment\n"
        "  --rtlsdr               record the RTL-SDR rather than an RSP\n"
        "  --rf HZ                centre frequency (default 1575.42e6, L1)\n"
        "  --bias-t               power an active antenna (an RTL-SDR Blog V3/V4's bias-T)\n"
        "  --rtl-gain DB          the tuner's gain (default chosen at the start)\n"
        "  --rtl-rate HZ          sample rate (default 2400000)\n"
        "  --rtl-index N, --rtl-serial S   which dongle\n");
}

static std::string gb(double bytes)
{
    char buf[32];
    snprintf(buf,sizeof(buf),"%.2f GB",bytes/1e9);
    return buf;
}

static std::string hms(double s)
{
    const long long t=(long long)s;
    char buf[32];
    snprintf(buf,sizeof(buf),"%lld:%02lld:%02lld",t/3600,(t/60)%60,t%60);
    return buf;
}

//an RTL-SDR (--rtlsdr): its 8 bit samples as they come to an 8 bit wav file
//(4.8 MB/s at 2.4 MS/s). Apart from the RSP's recording: that's as it was.
//The source holds --buffer seconds for the disk; past that the oldest are
//dropped and counted (an 8 bit file can't hold an exact zero: they're 128)
static int record_rtlsdr(RtlSdrSettings rtl,std::string out_name,const std::string &dir,double seconds,double min_free_gb,
                         bool with_comment,bool quiet,double buffer_s)
{
    if(!rtlsdr_available())
    {
        fprintf(stderr,"this gnss_recorder was built without librtlsdr (install librtlsdr-dev and build again): no --rtlsdr\n");
        return 1;
    }
    if((seconds==0)||(buffer_s<0.5)||(min_free_gb<0))
    {
        fprintf(stderr,"--seconds must be more than 0, --buffer at least 0.5 and --min-free-gb at least 0\n");
        return 1;
    }
    rtl.queue_s=buffer_s;
    if(out_name.empty())
    {
        const std::time_t now=std::time(nullptr);
        char t[32];
        std::strftime(t,sizeof(t),"%Y%m%d_%H%M%S",std::localtime(&now));
        char name[96];
        snprintf(name,sizeof(name),"gnss_IQ_%s_%.0fHZ.wav",t,rtl.rf_hz);
        out_name=dir.empty()?std::string(name):(fs::path(dir)/name).string();
    }
    std::error_code ec;
    if(fs::exists(out_name,ec))
    {
        fprintf(stderr,"%s is there already: not writing over it\n",out_name.c_str());
        return 1;
    }
    const fs::path where=fs::absolute(fs::path(out_name),ec).parent_path();
    if(!fs::is_directory(where,ec))
    {
        fprintf(stderr,"there's no folder %s\n",where.string().c_str());
        return 1;
    }
    const double bytes_per_s=2*rtl.fs,min_free=min_free_gb*1e9;
    auto free_bytes=[&]()->double
    {
        std::error_code e;
        const fs::space_info sp=fs::space(where,e);
        return e?-1.0:(double)sp.available;
    };
    const double free0=free_bytes();
    if(free0<0)
    {
        fprintf(stderr,"can't tell how much room there is in %s\n",where.string().c_str());
        return 1;
    }
    if((seconds>0)?(free0-(seconds*bytes_per_s+1e6)<min_free):(free0-min_free<60*bytes_per_s))
    {
        fprintf(stderr,"there's %s free in %s: not enough for that and --min-free-gb %.1f\n",gb(free0).c_str(),where.string().c_str(),min_free_gb);
        return 1;
    }
    RtlSdrSource src;
    if(!src.open(rtl))
    {
        fprintf(stderr,"%s\n",src.error().c_str());
        return 1;
    }
    const double fs_rtl=src.sample_rate();
    WavIqWriter wav;
    wav.bits=8;
    std::string err;
    if(!wav.open(out_name,fs_rtl,err))
    {
        fprintf(stderr,"%s\n",err.c_str());
        return 1;
    }
    std::signal(SIGINT,on_signal);
    std::signal(SIGTERM,on_signal);
    printf("%s\n",src.description().c_str());
    if(seconds>0)printf("recording %s (%s) to %s, %s free\n",hms(seconds).c_str(),gb(seconds*bytes_per_s).c_str(),out_name.c_str(),gb(free0).c_str());
    else printf("recording to %s until Ctrl-C, %s free\n",out_name.c_str(),gb(free0).c_str());
    fflush(stdout);
    const size_t block=(size_t)(fs_rtl/20);
    const long long target=(seconds>0)?(long long)std::llround(seconds*fs_rtl):-1;
    std::vector<cf> in(block);
    std::vector<uint8_t> b(2*block);
    long long written=0,clipped=0,clipped_all=0;
    double sum_sq=0,last_report=0,last_space=0;
    long long n_sq=0;
    bool have_start=false;
    std::string start_utc,why="stopped";
    while(true)
    {
        if(signals)
        {
            why="stopped (Ctrl-C)";
            break;
        }
        size_t want=block;
        if(target>=0)
        {
            if(written>=target)
            {
                why="done";
                break;
            }
            want=(size_t)std::min<long long>((long long)block,target-written);
        }
        const size_t got=src.read(in.data(),want);
        if(!got)
        {
            why=src.error().empty()?"stopped":"stopped: "+src.error();
            break;
        }
        if(!have_start)
        {
            const auto t=std::chrono::system_clock::now()-std::chrono::microseconds((long long)(1e6*got/fs_rtl));
            const std::time_t tt=std::chrono::system_clock::to_time_t(t);
            const long long ms=(long long)(std::chrono::duration_cast<std::chrono::milliseconds>(t.time_since_epoch()).count()%1000);
            char b1[48],b2[64];
            std::strftime(b1,sizeof(b1),"%Y-%m-%dT%H:%M:%S",std::gmtime(&tt));
            snprintf(b2,sizeof(b2),"%s.%03lldZ",b1,(ms+1000)%1000);
            start_utc=b2;
            have_start=true;
        }
        //(the samples were (b-127.5)/128: back to b exactly)
        for(size_t i=0;i<got;i++)
        {
            const float v[2]={in[i].real(),in[i].imag()};
            for(int k=0;k<2;k++)
            {
                const long x=std::max(0L,std::min(255L,std::lround(v[k]*128.0f+127.5f)));
                b[2*i+k]=(uint8_t)x;
                clipped+=(x==0)||(x==255);
                sum_sq+=(x-127.5)*(x-127.5);
            }
        }
        n_sq+=(long long)got;
        if(!wav.write_u8(b.data(),got,err))
        {
            why="stopped: "+err;
            break;
        }
        written+=(long long)got;
        const double t=written/fs_rtl;
        if(t-last_space>=1)
        {
            last_space=t;
            const double f=free_bytes();
            if((f>=0)&&(f<min_free))
            {
                why="stopped: the disk's free space is down to "+gb(f);
                break;
            }
        }
        if(!quiet&&(t-last_report>=5))
        {
            last_report=t;
            const double rms=std::sqrt(sum_sq/std::max<long long>(1,2*n_sq));
            std::string extra;
            const long long lost=src.lost_samples(),behind=src.behind_samples();
            if(lost||behind)extra+="  lost about "+std::to_string(lost)+", dropped "+std::to_string(behind);
            if(clipped)extra+="  clipped "+std::to_string(clipped);
            printf("%s  %s  level %.1f LSB rms (%.1f dBFS)%s  free %s\n",hms(t).c_str(),gb(WavIqWriter::header_bytes+2.0*written).c_str(),rms,
                   20*std::log10(std::max(rms,1e-9)/128),extra.c_str(),gb(free_bytes()).c_str());
            fflush(stdout);
            clipped_all+=clipped;
            sum_sq=0;
            n_sq=0;
            clipped=0;
        }
    }
    clipped_all+=clipped;
    const long long lost=src.lost_samples(),behind=src.behind_samples();
    const double centre=src.centre_hz(),gain=src.gain_db();
    src.close();
    const long long n=wav.samples();
    if(with_comment)
    {
        char c[400];
        snprintf(c,sizeof(c),"gnss_recorder: start %s, centre %.2f Hz, %.0f S/s, RTL-SDR, 8 bit, gain %.1f dB%s (asked %.0f Hz: the centre is after its tuner's rounding); about %lld samples lost by the dongle (not there), %lld dropped as the disk fell behind (128s)",
                 have_start?start_utc.c_str():"unknown",centre,fs_rtl,gain,rtl.bias_t?", bias-T on":"",rtl.rf_hz,lost,behind);
        wav.comment=c;
    }
    const bool closed=wav.close(err);
    if(!closed)fprintf(stderr,"%s\n",err.c_str());
    printf("%s: %s, %lld samples (%s) in %s%s\n",why.c_str(),hms(n/fs_rtl).c_str(),n,gb(WavIqWriter::header_bytes+2.0*n).c_str(),out_name.c_str(),wav.made_rf64?" (RF64, as it's over 4 GB)":"");
    if(have_start)printf("the first sample at %s (UTC, from this computer's clock)\n",start_utc.c_str());
    if(lost||behind)printf("the dongle lost about %lld samples (%.1f ms, by the wall clock) and %lld (%.1f ms) were dropped as the disk fell behind\n",lost,1000.0*lost/fs_rtl,behind,1000.0*behind/fs_rtl);
    else printf("no samples lost\n");
    if(clipped_all)printf("%lld samples were at 0 or 255 (clipped): less gain (--rtl-gain)\n",clipped_all);
    return closed?0:1;
}

int main(int argc,char **argv)
{
    SdrplaySettings rsp;
    RtlSdrSettings rtl;
    bool use_rtlsdr=false;
    std::string out_name,dir,repair;
    double seconds=-1,min_free_gb=10,buffer_s=4;
    bool with_comment=true,quiet=false;
    for(int i=1;i<argc;i++)
    {
        std::string a=argv[i];
        auto next=[&]()->std::string
        {
            if(i+1>=argc)
            {
                fprintf(stderr,"%s needs a value\n",a.c_str());
                exit(1);
            }
            return argv[++i];
        };
        if((a=="--help")||(a=="-h")){usage();return 0;}
        else if(a=="--out")out_name=next();
        else if(a=="--dir")dir=next();
        else if(a=="--seconds")seconds=atof(next().c_str());
        else if(a=="--min-free-gb")min_free_gb=atof(next().c_str());
        else if(a=="--no-comment")with_comment=false;
        else if(a=="--buffer")buffer_s=atof(next().c_str());
        else if(a=="--quiet")quiet=true;
        else if(a=="--repair")repair=next();
        else if(a=="--rf")
        {
            rsp.rf_hz=atof(next().c_str());
            rtl.rf_hz=rsp.rf_hz;
        }
        else if(a=="--bias-t")
        {
            rsp.bias_t=true;
            rtl.bias_t=true;
        }
        else if(a=="--rtlsdr")use_rtlsdr=true;
        else if(a=="--rtl-gain")rtl.gain_db=atof(next().c_str());
        else if(a=="--rtl-rate")rtl.fs=atof(next().c_str());
        else if(a=="--rtl-index")rtl.index=atoi(next().c_str());
        else if(a=="--rtl-serial")rtl.serial=next();
        else if(a=="--lna")rsp.lna_state=atoi(next().c_str());
        else if(a=="--gr")rsp.gain_reduction_db=atoi(next().c_str());
        else if(a=="--agc-dbfs")rsp.agc_setpoint_dbfs=atoi(next().c_str());
        else if(a=="--bandwidth")rsp.bandwidth_khz=atoi(next().c_str());
        else if(a=="--sdrplay-serial")rsp.serial=next();
        else if(a=="--isoch")rsp.bulk=false;
        else
        {
            fprintf(stderr,"unknown option %s\n\n",a.c_str());
            usage();
            return 1;
        }
    }

    if(!repair.empty())
    {
        long long n=0;
        bool rf64=false;
        std::string err;
        if(!wav_iq_repair(repair,n,rf64,err))
        {
            fprintf(stderr,"%s\n",err.c_str());
            return 1;
        }
        printf("%s: %lld samples (%.1f s at 8 MS/s)%s\n",repair.c_str(),n,n/8e6,rf64?", RF64 as it's over 4 GB":"");
        return 0;
    }
    if(use_rtlsdr)return record_rtlsdr(rtl,out_name,dir,seconds,min_free_gb,with_comment,quiet,buffer_s);

    if((rsp.lna_state<0)||(rsp.lna_state>8)||((rsp.gain_reduction_db>=0)&&((rsp.gain_reduction_db<20)||(rsp.gain_reduction_db>59))))
    {
        fprintf(stderr,"--lna is 0 to 8 and --gr 20 to 59\n");
        return 1;
    }
    if((rsp.bandwidth_khz!=5000)&&(rsp.bandwidth_khz!=6000)&&(rsp.bandwidth_khz!=7000)&&(rsp.bandwidth_khz!=8000))
    {
        fprintf(stderr,"--bandwidth is 5000, 6000, 7000 or 8000\n");
        return 1;
    }
    if((seconds==0)||(buffer_s<0.5)||(min_free_gb<0))
    {
        fprintf(stderr,"--seconds must be more than 0, --buffer at least 0.5 and --min-free-gb at least 0\n");
        return 1;
    }

    //the file: never one that's there already
    if(out_name.empty())
    {
        const std::time_t now=std::time(nullptr);
        char t[32];
        std::strftime(t,sizeof(t),"%Y%m%d_%H%M%S",std::localtime(&now));
        char name[96];
        snprintf(name,sizeof(name),"gnss_IQ_%s_%.0fHZ.wav",t,rsp.rf_hz);
        out_name=dir.empty()?std::string(name):(fs::path(dir)/name).string();
    }
    std::error_code ec;
    if(fs::exists(out_name,ec))
    {
        fprintf(stderr,"%s is there already: not writing over it\n",out_name.c_str());
        return 1;
    }
    const fs::path where=fs::absolute(fs::path(out_name),ec).parent_path();
    if(!fs::is_directory(where,ec))
    {
        fprintf(stderr,"there's no folder %s\n",where.string().c_str());
        return 1;
    }

    //the disk: room for it and --min-free-gb left over
    const double bytes_per_s=4*rsp.fs;
    const double min_free=min_free_gb*1e9;
    auto free_bytes=[&]()->double
    {
        std::error_code e;
        const fs::space_info sp=fs::space(where,e);
        return e?-1.0:(double)sp.available;
    };
    const double free0=free_bytes();
    if(free0<0)
    {
        fprintf(stderr,"can't tell how much room there is in %s\n",where.string().c_str());
        return 1;
    }
    if(seconds>0)
    {
        const double need=seconds*bytes_per_s+1e6;
        if(free0-need<min_free)
        {
            fprintf(stderr,"%.0f s is %s and there's %s free in %s: that would leave less than --min-free-gb %.1f\n",
                    seconds,gb(need).c_str(),gb(free0).c_str(),where.string().c_str(),min_free_gb);
            return 1;
        }
    }
    else if(free0-min_free<60*bytes_per_s)
    {
        fprintf(stderr,"there's %s free in %s: not a minute's recording (%s) before it's down to --min-free-gb %.1f\n",
                gb(free0).c_str(),where.string().c_str(),gb(60*bytes_per_s).c_str(),min_free_gb);
        return 1;
    }

    WavIqWriter wav;
    std::string err;
    if(!wav.open(out_name,rsp.fs,err))
    {
        fprintf(stderr,"%s\n",err.c_str());
        return 1;
    }
    //(Ctrl-C from here on finishes the file)
    std::signal(SIGINT,on_signal);
    std::signal(SIGTERM,on_signal);
    SdrplaySource src;
    if(!src.open(rsp))
    {
        fprintf(stderr,"%s\n",src.error().c_str());
        wav.close(err);
        fs::remove(out_name,ec);
        return 1;
    }
    printf("%s\n",src.description().c_str());
    if(seconds>0)printf("recording %s (%s) to %s, %s free\n",hms(seconds).c_str(),gb(seconds*bytes_per_s).c_str(),out_name.c_str(),gb(free0).c_str());
    else printf("recording to %s until Ctrl-C, %s free: room for %s before it's down to %.1f GB\n",out_name.c_str(),gb(free0).c_str(),
                hms((free0-min_free)/bytes_per_s).c_str(),min_free_gb);
    fflush(stdout);

    //the disk's thread: blocks of samples to write, at most --buffer seconds
    //of them (the RSP's own second after that: then zeros, counted)
    const size_t block=(size_t)(rsp.fs/20);
    const size_t max_blocks=std::max<size_t>(2,(size_t)(buffer_s*20));
    std::mutex m;
    std::condition_variable cv_put,cv_get;
    std::deque<std::vector<int16_t>> q;
    bool no_more=false,write_failed=false;
    std::string write_error;
    std::thread disk([&]
    {
        while(true)
        {
            std::vector<int16_t> b;
            {
                std::unique_lock<std::mutex> lock(m);
                cv_get.wait(lock,[&]{return !q.empty()||no_more;});
                if(q.empty())return;
                b=std::move(q.front());
                q.pop_front();
            }
            cv_put.notify_one();
            std::string e;
            if(!wav.write(b.data(),b.size()/2,e))
            {
                std::lock_guard<std::mutex> lock(m);
                write_failed=true;
                write_error=e;
                q.clear();
                cv_put.notify_one();
                return;
            }
        }
    });

    //a watch for the RSP stopping (no samples for 5 s) or a stop that
    //doesn't come (read() waiting for samples): the RSP closed under it
    std::atomic<bool> watching(true),stalled(false);
    std::atomic<long long> last_block_ms(0);
    auto ms_now=[]{return (long long)std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();};
    last_block_ms=ms_now();
    std::thread watch([&]
    {
        long long stop_seen=-1;
        while(watching)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
            const long long now=ms_now();
            if(signals&&(stop_seen<0))stop_seen=now;
            if((now-last_block_ms>5000)||((stop_seen>=0)&&(now-stop_seen>3000)))
            {
                stalled=now-last_block_ms>5000;
                src.close();
                return;
            }
        }
    });

    const long long target=(seconds>0)?(long long)std::llround(seconds*rsp.fs):-1;
    std::vector<cf> in(block);
    long long written=0;
    bool have_start=false;
    std::string start_utc;
    double sum_sq=0;
    long long n_sq=0,clipped=0,clipped_all=0;
    int peak=0;
    double last_report=0,last_space=0;
    std::string why="stopped";
    while(true)
    {
        if(signals)
        {
            why="stopped (Ctrl-C)";
            break;
        }
        size_t want=block;
        if(target>=0)
        {
            if(written>=target)
            {
                why="done";
                break;
            }
            want=(size_t)std::min<long long>((long long)block,target-written);
        }
        const size_t got=src.read(in.data(),want);
        if(got==0)
        {
            why=stalled?"stopped: no samples from the RSP for 5 s":(!src.error().empty()?"stopped: "+src.error():"stopped");
            break;
        }
        last_block_ms=ms_now();
        if(!have_start)
        {
            //(the first sample came in got samples ago)
            const auto t=std::chrono::system_clock::now()-std::chrono::microseconds((long long)(1e6*got/rsp.fs));
            const std::time_t tt=std::chrono::system_clock::to_time_t(t);
            const long long ms=(long long)(std::chrono::duration_cast<std::chrono::milliseconds>(t.time_since_epoch()).count()%1000);
            char b[48];
            std::strftime(b,sizeof(b),"%Y-%m-%dT%H:%M:%S",std::gmtime(&tt));
            char b2[64];
            snprintf(b2,sizeof(b2),"%s.%03lldZ",b,(ms+1000)%1000);
            start_utc=b2;
            have_start=true;
        }
        //(the API's samples are int16/32768: back to int16 exactly)
        std::vector<int16_t> s(2*got);
        for(size_t i=0;i<got;i++)
        {
            const long v[2]={std::lround(in[i].real()*32768.0f),std::lround(in[i].imag()*32768.0f)};
            for(int k=0;k<2;k++)
            {
                const int x=(int)std::max(-32768L,std::min(32767L,v[k]));
                s[2*i+k]=(int16_t)x;
                const int ax=std::abs(x);
                peak=std::max(peak,ax);
                if(ax>=32767)clipped++;
                sum_sq+=(double)x*x;
            }
        }
        n_sq+=(long long)got;
        {
            std::unique_lock<std::mutex> lock(m);
            cv_put.wait(lock,[&]{return (q.size()<max_blocks)||write_failed;});
            if(write_failed)
            {
                why="stopped: "+write_error;
                break;
            }
            q.push_back(std::move(s));
        }
        cv_get.notify_one();
        written+=(long long)got;
        const double t=written/rsp.fs;
        if(t-last_space>=1)
        {
            last_space=t;
            const double f=free_bytes();
            if((f>=0)&&(f<min_free))
            {
                why="stopped: the disk's free space is down to "+gb(f);
                break;
            }
        }
        //(the RSP's sample numbering: each jump decided, said once)
        for(const std::string &l:src.take_notes())if(!quiet)printf("%s\n",l.c_str());
        if(!quiet&&(t-last_report>=5))
        {
            last_report=t;
            const double rms=std::sqrt(sum_sq/std::max<long long>(1,2*n_sq))/32768;
            std::string extra;
            const long long lost=src.lost_samples(),behind=src.behind_samples();
            if(lost||behind)extra+="  lost "+std::to_string(lost)+", dropped "+std::to_string(behind)+" (zeros)";
            if(clipped)extra+="  clipped "+std::to_string(clipped);
            printf("%s  %s  level %.1f dBFS rms, peak %.1f dBFS%s  free %s\n",hms(t).c_str(),gb(WavIqWriter::header_bytes+4.0*written).c_str(),
                   20*std::log10(std::max(rms,1e-9)),20*std::log10(std::max(peak,1)/32768.0),extra.c_str(),gb(free_bytes()).c_str());
            fflush(stdout);
            clipped_all+=clipped;
            sum_sq=0;
            n_sq=0;
            clipped=0;
            peak=0;
        }
    }
    clipped_all+=clipped;
    watching=false;
    watch.join();
    src.close();
    {
        std::lock_guard<std::mutex> lock(m);
        no_more=true;
    }
    cv_get.notify_one();
    disk.join();

    const long long lost=src.lost_samples(),behind=src.behind_samples(),times=src.lost_times();
    const long long n=wav.samples();
    if(with_comment)
    {
        char c[400];
        snprintf(c,sizeof(c),"gnss_recorder: start %s, centre %.0f Hz, %.0f S/s, SDRplay RSP, %d kHz filter, LNA state %d, %s%s; %lld samples lost by the RSP, %lld dropped as the disk fell behind (both zeros)",
                 have_start?start_utc.c_str():"unknown",rsp.rf_hz,rsp.fs,rsp.bandwidth_khz,rsp.lna_state,
                 (rsp.gain_reduction_db>=0)?(std::to_string(rsp.gain_reduction_db)+" dB IF gain reduction").c_str():("AGC to "+std::to_string(rsp.agc_setpoint_dbfs)+" dBFS").c_str(),
                 rsp.bias_t?", bias-T on":"",lost,behind);
        wav.comment=c;
    }
    const bool closed=wav.close(err);
    if(!closed)fprintf(stderr,"%s\n",err.c_str());
    printf("%s: %s, %lld samples (%s) in %s%s\n",why.c_str(),hms(n/rsp.fs).c_str(),n,gb(WavIqWriter::header_bytes+4.0*n).c_str(),out_name.c_str(),wav.made_rf64?" (RF64, as it's over 4 GB)":"");
    if(have_start)printf("the first sample at %s (UTC, from this computer's clock)\n",start_utc.c_str());
    if(lost||behind)printf("the RSP lost %lld samples (%.1f ms) %lld times and %lld (%.1f ms) were dropped as the disk fell behind: they're zeros, so the time stays right\n",
                           lost,1000.0*lost/rsp.fs,times,behind,1000.0*behind/rsp.fs);
    else printf("no samples lost\n");
    for(const std::string &l:src.take_notes(true))if(!quiet)printf("%s\n",l.c_str());
    if(src.renumbered_times()>0)
        printf("the RSP's sample numbers also jumped %lld times (%.1f ms in all) with no time lost (they went back, or the host's clock said so): the API's numbering, not samples lost, so no zeros were written for them. The first:\n%s",
               src.renumbered_times(),1000.0*src.renumbered_samples()/rsp.fs,src.renumbered_first().c_str());
    if(clipped_all)printf("%lld samples were at full scale (clipped): less gain (--lna, or --agc-dbfs lower)\n",clipped_all);
    return closed?0:1;
}
