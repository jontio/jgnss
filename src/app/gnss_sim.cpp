//gnss_sim: makes a GPS L1 C/A, Galileo E1 and (--beidou) BeiDou B1C IQ
//signal with full navigation data (GPS LNAV subframes 1..5, Galileo I/NAV,
//BeiDou B-CNAV1) for trying out gnss_receiver with no recording or RINEX
//file. The standard scenario is 6 GPS and 4 Galileo satellites over
//Auckland (see gnss/sim.h).
//
//  gnss_sim --out - --realtime | gnss_receiver --raw - --rate 8e6 --search all

#include "gps_time.h"
#include "rinex_writer.h"
#include "sim.h"
#include "wav_iq_writer.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

using namespace gnss;

static void usage()
{
    printf(
        "usage: gnss_sim [options]\n"
        "\n"
        "output (one of, or --list alone)\n"
        "  --out FILE         raw interleaved s16 IQ, - for stdout\n"
        "  --wav FILE         16 bit stereo wav as gnss_recorder's (SDRconnect's layout,\n"
        "                     the start and centre frequency in its comment)\n"
        "  --nav-out FILE     RINEX 3 nav file of the scenario's ephemerides\n"
        "  --truth FILE       CSV of what each satellite's signal is every 0.1 s\n"
        "  --list             print the satellites\n"
        "\n"
        "scenario\n"
        "  --duration S       seconds (default 40)\n"
        "  --rate HZ          sample rate (default 8e6)\n"
        "  --start S          seconds to move the start time by (default 0: 3 s\n"
        "                     before a GPS frame and Galileo sub-frame)\n"
        "  --cn0-offset DB    add to every satellite's C/N0\n"
        "  --gps-only         no Galileo (or BeiDou) satellites\n"
        "  --gal-only         no GPS (or BeiDou) satellites\n"
        "  --beidou N         N BeiDou B1C satellites too (up to 8) with B-CNAV1 (ephemerides,\n"
        "                     BDGIM, BDT-UTC, BGTO, almanacs); the ionosphere is then BDGIM's\n"
        "  --bds-only         BeiDou's satellites alone (6 unless --beidou says)\n"
        "  --no-noise         just the satellites\n"
        "  --no-iono          no ionospheric delay\n"
        "  --klobuchar        the ionosphere from Klobuchar (GPS's coefficients) rather than\n"
        "                     NeQuick G (Galileo's)\n"
        "  --no-tropo         no tropospheric delay\n"
        "  --velocity E,N,U   the receiver moving at this velocity (m/s)\n"
        "  --move-after S     still until then (default 0), --ramp S getting up to speed over S s\n"
        "  --outage FROM,TO[,DB]  every satellite's signal gone (DB down, default 90) from FROM to\n"
        "                     TO s after the start (a bridge, a tunnel); repeatable\n"
        "  --swing A,P        and swinging east-west A m every P s\n"
        "  --sbas PRN[,LON[,CN0]]  an SBAS satellite (sbas.h) over longitude LON (default\n"
        "                     143.5, SouthPAN's) at CN0 dB-Hz (42), with corrections for the\n"
        "                     GPS satellites' clocks and orbits (--sat-errors) and the\n"
        "                     ionosphere's grid\n"
        "  --sat-errors M     each GPS satellite's clock and orbit up to M m out from its\n"
        "                     broadcast ephemeris (random from the seed): for SBAS to correct\n"
        "  --iono-scale X     the ionosphere X times what its model says (default 1)\n"
        "  --multipath SAT,A,D,P  a reflection on SAT (e.g. G30): A times the signal, D m more\n"
        "                     path, its code error going round every P s (repeatable)\n"
        "  --l1c SATS         these GPS satellites (G07,G28, or all) send L1C too, as GPS III\n"
        "                     does: its pilot and data with CNAV-2 (their toe moved to a\n"
        "                     multiple of 1200 s, for LNAV and CNAV-2)\n"
        "  --qzss PRN[,l1c|,l1c-only]  a QZSS satellite (193..202) high over the receiver,\n"
        "                     on C/A, and L1C too or L1C alone (as QZS-1R, 6 and 7); repeatable\n"
        "  --l1c-delay NS     the receiver's L1C NS ns later than its C/A (as a front end\n"
        "                     delays a BOC signal and a BPSK one differently)\n"
        "\nthe SDR\n"
        "  --ppm X            its crystal X ppm fast (the samples' clock and the LO both: every\n"
        "                     carrier about -X*1575.42 Hz off, the codes X ppm slow)\n"
        "  --ppm-drift X      and drifting X ppm a second (as with its temperature)\n"
        "  --lo-error HZ      its LO HZ from where its sample clock puts it (the carriers move,\n"
        "                     the codes don't)\n"
        "  --tuner-offset HZ  L1 is HZ from the centre (default -11000, 0 with --dongle)\n"
        "  --dc I,Q           a DC offset, in the noise's rms on each\n"
        "  --cw HZ,DBHZ       a CW line HZ from the centre, its power DBHZ over the noise's\n"
        "                     density (as a C/N0)\n"
        "  --dongle [RMS]     an RTL-SDR's: 2.4 MS/s (unless --rate), +-1.1 MHz, unsigned 8\n"
        "                     bit samples with the noise at RMS LSB (default 3; --dongle 3),\n"
        "                     and the wav file 8 bit\n"
        "  --seed N           noise seed (default 1)\n"
        "  --realtime         write no faster than real time\n"
        "  --threads N        threads (default all the cores)\n");
}

int main(int argc,char **argv)
{
    std::string out_name,wav_name,nav_name,truth_name;
    bool list=false,realtime=false;
    double duration=-1,rate=-1,start=0,cn0_offset=0;
    int n_bds=0;
    bool gps_only=false,gal_only=false,bds_only=false,no_noise=false,no_iono=false,no_tropo=false,klobuchar_iono=false;
    double vel[3]={0,0,0},swing[2]={0,20};
    double move_after=0,ramp=0;
    std::vector<SimDip> outages;
    int sbas_prn=0;
    double sbas_lon=143.5,sbas_cn0=42,sat_errors=0,iono_scale=1;
    struct Mp
    {
        std::string sat;
        double a,d,p;
    };
    std::vector<Mp> multipath;
    std::string l1c_list;
    struct Qz
    {
        int prn=0;
        bool l1c=false,l1c_only=false;
    };
    std::vector<Qz> qzss;
    double l1c_delay_ns=0;
    unsigned seed=1;
    int threads=0;
    double ppm=0,ppm_drift=0,lo_error=0,tuner_offset=NAN,dc[2]={0,0},cw_hz=0,cw_dbhz=-INFINITY,dongle_rms=-1;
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
        else if(a=="--wav")wav_name=next();
        else if(a=="--nav-out")nav_name=next();
        else if(a=="--truth")truth_name=next();
        else if(a=="--list")list=true;
        else if(a=="--duration")duration=atof(next().c_str());
        else if(a=="--rate")rate=atof(next().c_str());
        else if(a=="--start")start=atof(next().c_str());
        else if(a=="--cn0-offset")cn0_offset=atof(next().c_str());
        else if(a=="--gps-only")gps_only=true;
        else if(a=="--gal-only")gal_only=true;
        else if(a=="--no-noise")no_noise=true;
        else if(a=="--no-iono")no_iono=true;
        else if(a=="--klobuchar")klobuchar_iono=true;
        else if(a=="--no-tropo")no_tropo=true;
        else if(a=="--move-after")move_after=atof(next().c_str());
        else if(a=="--ramp")ramp=atof(next().c_str());
        else if(a=="--outage")
        {
            double f=0,t=0,db=90;
            const std::string v=next();
            if(sscanf(v.c_str(),"%lf,%lf,%lf",&f,&t,&db)<2)
            {
                fprintf(stderr,"--outage needs FROM,TO[,DB]\n");
                return 1;
            }
            outages.push_back({f,t,db});
        }
        else if(a=="--velocity")
        {
            std::string v=next();
            if(sscanf(v.c_str(),"%lf,%lf,%lf",&vel[0],&vel[1],&vel[2])!=3)
            {
                fprintf(stderr,"--velocity needs E,N,U\n");
                return 1;
            }
        }
        else if(a=="--swing")
        {
            std::string v=next();
            if(sscanf(v.c_str(),"%lf,%lf",&swing[0],&swing[1])!=2)
            {
                fprintf(stderr,"--swing needs AMPLITUDE,PERIOD\n");
                return 1;
            }
        }
        else if(a=="--seed")seed=(unsigned)atoi(next().c_str());
        else if(a=="--ppm")ppm=atof(next().c_str());
        else if(a=="--ppm-drift")ppm_drift=atof(next().c_str());
        else if(a=="--lo-error")lo_error=atof(next().c_str());
        else if(a=="--tuner-offset")tuner_offset=atof(next().c_str());
        else if(a=="--dc")
        {
            if(sscanf(next().c_str(),"%lf,%lf",&dc[0],&dc[1])!=2)
            {
                fprintf(stderr,"--dc needs I,Q\n");
                return 1;
            }
        }
        else if(a=="--cw")
        {
            if(sscanf(next().c_str(),"%lf,%lf",&cw_hz,&cw_dbhz)!=2)
            {
                fprintf(stderr,"--cw needs HZ,DBHZ\n");
                return 1;
            }
        }
        else if(a=="--dongle")dongle_rms=((i+1<argc)&&(argv[i+1][0]!='-'))?atof(next().c_str()):3;
        else if(a=="--sbas")
        {
            std::string v=next();
            if(sscanf(v.c_str(),"%d,%lf,%lf",&sbas_prn,&sbas_lon,&sbas_cn0)<1||(sbas_prn<120)||(sbas_prn>158))
            {
                fprintf(stderr,"--sbas needs PRN (120..158)[,LON[,CN0]]\n");
                return 1;
            }
        }
        else if(a=="--sat-errors")sat_errors=atof(next().c_str());
        else if(a=="--iono-scale")iono_scale=atof(next().c_str());
        else if(a=="--multipath")
        {
            std::string v=next();
            Mp m;
            char sat[8]={0};
            if(sscanf(v.c_str(),"%7[^,],%lf,%lf,%lf",sat,&m.a,&m.d,&m.p)!=4)
            {
                fprintf(stderr,"--multipath needs SAT,AMPLITUDE,DELAY,PERIOD\n");
                return 1;
            }
            m.sat=sat;
            multipath.push_back(m);
        }
        else if(a=="--beidou")n_bds=atoi(next().c_str());
        else if(a=="--l1c")l1c_list=next();
        else if(a=="--qzss")
        {
            const std::string v=next();
            Qz q;
            const size_t c=v.find(',');
            q.prn=atoi(v.substr(0,c).c_str());
            const std::string kind=(c==std::string::npos)?"":v.substr(c+1);
            q.l1c=(kind=="l1c");
            q.l1c_only=(kind=="l1c-only");
            if((q.prn<193)||(q.prn>202)||(!kind.empty()&&!q.l1c&&!q.l1c_only))
            {
                fprintf(stderr,"--qzss needs PRN (193..202)[,l1c|,l1c-only]\n");
                return 1;
            }
            qzss.push_back(q);
        }
        else if(a=="--l1c-delay")l1c_delay_ns=atof(next().c_str());
        else if(a=="--bds-only")bds_only=true;
        else if(a=="--realtime")realtime=true;
        else if(a=="--threads")threads=atoi(next().c_str());
        else
        {
            fprintf(stderr,"unknown option %s (--help for help)\n",a.c_str());
            return 1;
        }
    }
    if(out_name.empty()&&wav_name.empty()&&nav_name.empty()&&truth_name.empty()&&!list)
    {
        usage();
        return 1;
    }

    const bool beidou=(n_bds>0)||bds_only;
    if(beidou&&((n_bds<0)||(n_bds>8)))
    {
        fprintf(stderr,"--beidou is 1 to 8\n");
        return 1;
    }
    SimScenario sc=beidou?SimScenario::with_beidou((n_bds>0)?n_bds:6,!bds_only):SimScenario::standard();
    if(beidou)sc.duration=40;
    if(duration>0)sc.duration=duration;
    if(dongle_rms>0)
    {
        sc.Fs=2.4e6;
        sc.band_limit_hz=1.1e6;
        sc.u8=true;
        sc.u8_rms=dongle_rms;
        sc.tuner_offset=0;
    }
    if(rate>0)sc.Fs=rate;
    sc.ppm=ppm;
    sc.ppm_drift=ppm_drift;
    sc.lo_error=lo_error;
    if(std::isfinite(tuner_offset))sc.tuner_offset=tuner_offset;
    sc.dc_offset[0]=dc[0];
    sc.dc_offset[1]=dc[1];
    sc.cw_hz=cw_hz;
    sc.cw_dbhz=cw_dbhz;
    sc.t0+=start;
    sc.seed=seed;
    sc.noise=!no_noise;
    sc.iono_delay=!no_iono;
    if(klobuchar_iono)sc.iono_model="klobuchar";
    sc.tropo_delay=!no_tropo;
    for(int j=0;j<3;j++)sc.rx_vel_enu[j]=vel[j];
    sc.rx_swing=swing[0];
    sc.rx_swing_period=swing[1];
    sc.rx_move_after=move_after;
    sc.rx_ramp=ramp;
    std::vector<SimSat> keep;
    for(SimSat s:sc.sats)
    {
        for(const SimDip &d:outages)s.dips.push_back(d);
        if(gps_only&&(s.eph.sat.system!=System::GPS))continue;
        if(gal_only&&(s.eph.sat.system!=System::Galileo))continue;
        s.cn0+=cn0_offset;
        keep.push_back(s);
    }
    sc.sats=keep;
    //L1C: GPS satellites sending it too (GPS III's), their toe on a multiple
    //of 1200 s for LNAV and CNAV-2; QZSS satellites (C/A, L1C too, or L1C
    //alone as QZS-1R's)
    if(!l1c_list.empty())
    {
        std::string v=l1c_list+",";
        for(size_t a=0,b;(b=v.find(',',a))!=std::string::npos;a=b+1)
        {
            const std::string name=v.substr(a,b-a);
            if(name.empty())continue;
            bool found=false;
            for(SimSat &x:sc.sats)
            {
                if((x.eph.sat.system!=System::GPS)||((name!="all")&&(x.eph.sat.str()!=name)))continue;
                x.l1c=true;
                x.eph.toe=x.eph.toc=std::round(x.eph.toe/1200)*1200;
                found=true;
            }
            if(!found)
            {
                fprintf(stderr,"--l1c: no GPS satellite %s in the scenario\n",name.c_str());
                return 1;
            }
        }
    }
    for(const Qz &q:qzss)sc.add_qzss(q.prn,45+cn0_offset,q.l1c,q.l1c_only);
    if(!qzss.empty())sc.quantize();
    sc.l1c_rx_delay=l1c_delay_ns*1e-9;
    sc.iono_scale=iono_scale;
    sc.sbas_prn=sbas_prn;
    sc.sbas_lon=sbas_lon;
    sc.sbas_cn0=sbas_cn0;
    for(const SimDip &d:outages)sc.sbas_dips.push_back(d);
    if(sat_errors>0)
    {
        std::mt19937 rng(seed+77);
        std::uniform_real_distribution<double> u(-1,1);
        for(SimSat &x:sc.sats)
        {
            if(x.eph.sat.system!=System::GPS)continue;
            x.clock_error=sat_errors*u(rng);
            for(double &o:x.orbit_error)o=sat_errors/std::sqrt(3.0)*u(rng);
        }
    }
    for(const Mp &m:multipath)
    {
        bool found=false;
        for(SimSat &x:sc.sats)if(x.eph.sat.str()==m.sat)
        {
            x.mp_amp=m.a;
            x.mp_delay=m.d;
            x.mp_rate=(m.p>0)?(SPEED_OF_LIGHT/1575.42e6)/m.p:0;
            found=true;
        }
        if(!found)
        {
            fprintf(stderr,"--multipath: no %s in the scenario\n",m.sat.c_str());
            return 1;
        }
    }

    //status goes to stderr as the signal may be going to stdout
    if(list||!out_name.empty()||!wav_name.empty())
    {
        double xyz[3];
        sc.receiver_ecef(xyz);
        fprintf(stderr,"receiver %.4f,%.4f,%.1f  week %d tow %.3f  %.0f s at %.0f Hz\n",sc.rx_lla[0],sc.rx_lla[1],sc.rx_lla[2],sc.week,sc.t0,sc.duration,sc.Fs);
    }

    std::unique_ptr<SimSource> src(new SimSource(sc,threads));
    if(list||!out_name.empty()||!wav_name.empty())
    {
        for(size_t k=0;k<sc.sats.size();k++)
        {
            SimTruth t=src->truth(k,1);
            fprintf(stderr,"%s  el %5.1f az %5.1f  C/N0 %.1f  Doppler %+7.1f Hz  range %.3f km%s\n",sc.sats[k].eph.sat.str().c_str(),t.elevation,t.azimuth,sc.sats[k].cn0,t.doppler,t.tau*SPEED_OF_LIGHT/1000,
                    sc.sats[k].l1c_only?"  L1C alone":(sc.sats[k].l1c?"  L1C too":""));
        }
    }

    if(!nav_name.empty())
    {
        std::string err;
        if(!write_rinex3_nav(nav_name,sc.store(),err))
        {
            fprintf(stderr,"%s\n",err.c_str());
            return 1;
        }
    }

    if(!truth_name.empty())
    {
        FILE *f=fopen(truth_name.c_str(),"w");
        if(!f)
        {
            fprintf(stderr,"can't write %s\n",truth_name.c_str());
            return 1;
        }
        double xyz[3];
        sc.receiver_ecef(xyz);
        fprintf(f,"# receiver ECEF %.4f %.4f %.4f, week %d, t0 %.9f, Fs %.1f\n",xyz[0],xyz[1],xyz[2],sc.week,sc.t0,sc.Fs);
        fprintf(f,"sample,gps_tow,sat,tsv,range_m,iono_m,tropo_m,dtsv_s,ggto_s,doppler_hz,phase_cycles,elevation,azimuth\n");
        long long step=(long long)std::llround(sc.Fs/10);
        for(long long s=1;s<=src->total_samples();s+=step)
        {
            for(size_t k=0;k<sc.sats.size();k++)
            {
                SimTruth t=src->truth(k,s);
                fprintf(f,"%lld,%.9f,%s,%.12f,%.4f,%.4f,%.4f,%.12e,%.12e,%.4f,%.4f,%.3f,%.3f\n",s,src->true_time(s),sc.sats[k].eph.sat.str().c_str(),
                        t.tsv,t.tau*SPEED_OF_LIGHT,t.iono*SPEED_OF_LIGHT,t.tropo*SPEED_OF_LIGHT,t.dtsv,t.ggto,t.doppler,t.phase,t.elevation,t.azimuth);
            }
        }
        fclose(f);
    }

    if(out_name.empty()&&wav_name.empty())return 0;

    //a wav file as gnss_recorder's (SDRconnect's layout), with the start
    //and centre frequency in its comment as gnss_recorder puts them
    WavIqWriter wav;
    FILE *f=nullptr;
    bool to_stdout=false;
    std::string werr;
    if(!wav_name.empty())
    {
        if(sc.u8)wav.bits=8;
        if(!wav.open(wav_name,sc.Fs,werr))
        {
            fprintf(stderr,"%s\n",werr.c_str());
            return 1;
        }
        int Y,M,D,h,m;
        double sec;
        calendar_from_gps_time(sc.week,sc.t0-sc.utc.dt_ls,Y,M,D,h,m,sec);
        char buf[200];
        snprintf(buf,sizeof(buf),"gnss_sim: start %04d-%02d-%02dT%02d:%02d:%06.3fZ, centre %.0f Hz, %.0f S/s, simulated",Y,M,D,h,m,sec,1575.42e6+sc.tuner_offset,sc.Fs);
        wav.comment=buf;
    }
    else if(out_name=="-")
    {
        f=stdout;
        to_stdout=true;
#ifdef _WIN32
        _setmode(_fileno(stdout),_O_BINARY);
#endif
    }
    else f=fopen(out_name.c_str(),"wb");
    if(!f&&!wav.is_open())
    {
        fprintf(stderr,"can't write %s\n",out_name.c_str());
        return 1;
    }

    std::unique_ptr<SampleSource> source=std::move(src);
    if(realtime)source.reset(new PacedSource(std::move(source)));
    size_t chunk=(size_t)std::max(1.0,std::round(sc.Fs/20));
    std::vector<cf> buf(chunk);
    std::vector<int16_t> s16(2*chunk);
    std::vector<uint8_t> u8(sc.u8?2*chunk:0);
    while(true)
    {
        size_t n=source->read(buf.data(),chunk);
        if(n==0)break;
        auto s16_of=[](float x){return (int16_t)std::max(-32768L,std::min(32767L,std::lround(x*32768.0f)));};
        for(size_t i=0;i<n;i++)
        {
            s16[2*i]=s16_of(buf[i].real());
            s16[2*i+1]=s16_of(buf[i].imag());
        }
        //(8 bit: the samples are (b-127.5)/128 exactly)
        if(sc.u8)for(size_t i=0;i<n;i++)
        {
            u8[2*i]=(uint8_t)std::lround(buf[i].real()*128.0f+127.5f);
            u8[2*i+1]=(uint8_t)std::lround(buf[i].imag()*128.0f+127.5f);
        }
        if(wav.is_open()&&sc.u8)
        {
            if(!wav.write_u8(u8.data(),n,werr))
            {
                fprintf(stderr,"%s\n",werr.c_str());
                break;
            }
        }
        else if(wav.is_open())
        {
            if(!wav.write(s16.data(),n,werr))
            {
                fprintf(stderr,"%s\n",werr.c_str());
                break;
            }
        }
        else if(fwrite(s16.data(),4,n,f)!=n)break;//e.g. the reader went away
    }
    if(wav.is_open())
    {
        if(!wav.close(werr))
        {
            fprintf(stderr,"%s\n",werr.c_str());
            return 1;
        }
    }
    else if(!to_stdout)fclose(f);
    else fflush(f);
    return 0;
}
