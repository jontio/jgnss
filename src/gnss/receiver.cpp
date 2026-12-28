#include "receiver.h"
#include "stream_receiver.h"
#include "coords.h"
#include "gps_time.h"
#include "octave_compat.h"
#include "rinex_nav.h"
#include "wav_iq_reader.h"

#include <array>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <filesystem>
#include <regex>

namespace gnss {

static std::string fmt(const char *f,...)
{
    char buf[512];
    va_list ap;
    va_start(ap,f);
    vsnprintf(buf,sizeof(buf),f,ap);
    va_end(ap);
    return buf;
}

//the week number isn't in the subframes we decode so it has to come from
//somewhere else: the setting, else the date in an SDRuno filename
//(SDRuno_20201025_223133Z_1575409kHz.wav), else the most common week in the
//nav file
static int find_gps_week(const ReceiverConfig &config,const EphemerisStore &store,std::string &how)
{
    if(config.gps_week>0)
    {
        how="from the settings";
        return config.gps_week;
    }
    std::smatch match;
    std::regex re("(\\d{4})(\\d{2})(\\d{2})_(\\d{2})(\\d{2})(\\d{2})Z");
    if(std::regex_search(config.filename,match,re))
    {
        int week;
        double sow;
        //filename is UTC. GPS is 18s ahead but that only matters at the week boundary
        gps_time_from_calendar(std::stoi(match[1]),std::stoi(match[2]),std::stoi(match[3]),std::stoi(match[4]),std::stoi(match[5]),std::stoi(match[6])+18,week,sow);
        how="from the wav filename date";
        return week;
    }
    how="from the nav file";
    return store.most_common_week();
}

static bool make_dir(const std::string &dir)
{
    std::error_code ec;
    std::filesystem::create_directories(dir,ec);
    return std::filesystem::is_directory(dir,ec);
}

bool write_receiver_csvs(const std::string &dir,const ReceiverResult &r,std::string &error)
{
    if(!make_dir(dir))
    {
        error="can't make output folder "+dir;
        return false;
    }
    for(const ChannelResult &c:r.channels)
    {
        std::string name=c.sat.str();
        FILE *f=fopen((dir+"/track_"+name+".csv").c_str(),"w");
        if(!f)
        {
            error="can't write to "+dir;
            return false;
        }
        fprintf(f,"time,freq_offset,agc,chip_tracking_error,carrier_phase_error,prn_frequency\n");
        for(size_t k=0;k<c.logs.time.size();k++)fprintf(f,"%.9f,%.9f,%.9f,%.9e,%.9e,%.12f\n",c.logs.time[k],c.logs.freq_offset[k],c.logs.agc[k],c.logs.chip_tracking_error[k],c.logs.carrier_phase_error_signal[k],c.logs.prn_frequency[k]);
        fclose(f);

        f=fopen((dir+"/points_"+name+".csv").c_str(),"w");
        fprintf(f,"real,imag\n");
        for(const cd &p:c.prn_points)fprintf(f,"%.9f,%.9f\n",p.real(),p.imag());
        fclose(f);

        if(!c.measurements.empty())
        {
            f=fopen((dir+"/meas_"+name+".csv").c_str(),"w");
            fprintf(f,"sample,tsv,ftsv\n");
            for(const Measurement &mm:c.measurements)fprintf(f,"%lld,%.12f,%.12f\n",mm.sample,mm.tsv,mm.ftsv);
            fclose(f);
        }

        if(!c.galileo.bits.empty())
        {
            f=fopen((dir+"/bits_"+name+".txt").c_str(),"w");
            for(const std::string &line:galileo_25_bit_blocks(c.galileo.bits))fprintf(f,"%s\n",line.c_str());
            fclose(f);
        }
    }
    if(!r.solutions.empty())
    {
        FILE *f=fopen((dir+"/solutions.csv").c_str(),"w");
        fprintf(f,"sample,time,x,y,z,clock_m,lat,lon,height,east,north,up,nsats\n");
        for(size_t k=0;k<r.solutions.size();k++)
        {
            const Solution &s=r.solutions[k];
            fprintf(f,"%lld,%.6f,%.4f,%.4f,%.4f,%.4f,%.9f,%.9f,%.4f,%.4f,%.4f,%.4f,%d\n",s.sample,(double)(s.sample-r.start_sample)/r.Fs,s.x[0],s.x[1],s.x[2],s.x[3],
                    r.solutions_lla[k][0],r.solutions_lla[k][1],r.solutions_lla[k][2],r.solutions_enu[k][0],r.solutions_enu[k][1],r.solutions_enu[k][2],(int)s.sats.size());
        }
        fclose(f);
    }
    //(RTK's solutions against a base: mode 4 fixed, 5 float, 2 code only)
    if(!r.rtk.empty())
    {
        FILE *f=fopen((dir+"/rtk.csv").c_str(),"w");
        if(f)
        {
            fprintf(f,"sample,time,mode,x,y,z,lat,lon,height,ratio,dd\n");
            for(const ReceiverResult::RtkSol &q:r.rtk)
            {
                double lla[3];
                ecef_to_lla(q.x[0],q.x[1],q.x[2],lla[0],lla[1],lla[2]);
                fprintf(f,"%lld,%.6f,%d,%.4f,%.4f,%.4f,%.9f,%.9f,%.4f,%.2f,%d\n",q.sample,(double)(q.sample-r.start_sample)/r.Fs,q.mode,q.x[0],q.x[1],q.x[2],lla[0],lla[1],lla[2],
                        std::min(q.ratio,1e6),q.dd);
            }
            fclose(f);
        }
    }
    return true;
}

bool run_receiver(const ReceiverConfig &config,ReceiverResult &result,std::string &error,const std::function<void(const std::string&)> &log)
{
    auto say=[&](const std::string &s){if(log)log(s);};
    result=ReceiverResult();

    //read iq samples from wav file and get samplerate
    WavIqReader reader;
    if(!reader.open(config.filename))
    {
        error=reader.error();
        return false;
    }
    const double Fs=reader.sample_rate();
    result.Fs=Fs;
    const long long start_sample=1+std::llround(config.offset_seconds*Fs);
    result.start_sample=start_sample;
    const long long samples_left=reader.total_samples()-start_sample+1;
    long long number_of_samples=samples_left;
    if(std::isfinite(config.seconds))number_of_samples=std::min(samples_left,std::llround(config.seconds*Fs));
    if(number_of_samples<=0)
    {
        error="the offset is past the end of the recording";
        return false;
    }
    say("--------------------");
    say("file "+config.filename);
    say(fmt("sample rate %g Hz, using %.3f s starting at %.3f s",Fs,number_of_samples/Fs,(start_sample-1)/Fs));
    if(Fs!=8000000)say("warning: only tested with 8Ms/s recordings");

    //what svs to use
    std::vector<SatId> svs=config.svs;
    for(int s=0;s<2;s++)
    {
        bool want=(s==0)?config.search_gps:config.search_galileo;
        if(!want)continue;
        System system=(s==0)?System::GPS:System::Galileo;
        say(std::string("--searching all ")+((s==0)?"GPS":"Galileo")+" PRNs for detectable svs--");
        AcquisitionSettings as=AcquisitionSettings::defaults(system);
        as.start_sample=start_sample;
        as.use_pilot=config.galileo_use_pilot;
        auto t0=std::chrono::steady_clock::now();
        AcquisitionResult ar;
        try
        {
            ar=find_detectable_svs(reader,system,as,config.verbose?log:nullptr);
        }
        catch(std::exception &e)
        {
            error=e.what();
            return false;
        }
        double dt=std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count();
        std::string list;
        for(const SatId &id:ar.detected)
        {
            list+=(list.empty()?"":",")+id.str();
            bool have=false;
            for(const SatId &o:svs)have|=(o==id);
            if(!have)svs.push_back(id);
        }
        say(fmt("found %d svs in %.1f s: ",(int)ar.detected.size(),dt)+list);
        result.searches.push_back(ar);
    }
    result.svs=svs;
    if(config.stop_after_search)return true;
    if(svs.empty())
    {
        error="no svs to track";
        return false;
    }

    //a channel per sv. all channels get the same samples
    std::vector<std::unique_ptr<Channel>> channels;
    for(const SatId &id:svs)
    {
        if((id.system==System::GPS)&&(id.prn>32))
        {
            error="GPS PRNs are 1..32";
            return false;
        }
        if((id.system==System::Galileo)&&(id.prn>50))
        {
            error="Galileo PRNs are 1..50";
            return false;
        }
        ChannelSettings cs=ChannelSettings::defaults(id.system,Fs);
        cs.use_carrier_aiding=config.use_carrier_aiding;
        cs.tuner_frequency_offset_for_carrier_aiding=config.tuner_frequency_offset_for_carrier_aiding;
        cs.use_pilot=config.galileo_use_pilot;
        cs.verbose=config.verbose;
        std::unique_ptr<Channel> ch;
        try
        {
            ch.reset(new Channel(id,cs,start_sample));
        }
        catch(std::exception &e)
        {
            error=e.what();
            return false;
        }
        std::string prefix="["+id.str()+"] ";
        ch->log=[log,prefix](const std::string &s){if(log)log(prefix+s);};
        channels.push_back(std::move(ch));
    }

    //run through the recording a chunk at a time
    {
        std::string list;
        for(const SatId &id:svs)list+=(list.empty()?"":",")+id.str();
        say("--------------------");
        say("tracking "+list);
    }
    auto t0=std::chrono::steady_clock::now();
    const long long chunk=(long long)std::max(1.0,std::floor(Fs/10));
    std::vector<cd> buf;
    for(long long done=0;done<number_of_samples;)
    {
        long long n=std::min(chunk,number_of_samples-done);
        if(!reader.read(start_sample+done,(size_t)n,buf))
        {
            error="can't read the wav file";
            return false;
        }
        for(auto &ch:channels)ch->push(buf.data(),buf.size());
        done+=n;
    }
    double dt=std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count();
    say("--------------------");
    say(fmt("tracked %d svs for %.3f s of signal in %.2f s",(int)channels.size(),number_of_samples/Fs,dt));

    std::vector<SatMeasurements> sat_meas;
    for(auto &ch:channels)
    {
        ChannelResult cr;
        cr.sat=ch->sat();
        cr.measurements=ch->measurements;
        cr.tows=ch->tows;
        cr.prn_points=ch->prn_points;
        cr.logs=ch->logs;
        if(cr.sat.system==System::GPS)
        {
            say(fmt("%s: %d subframes found, %d epochs with a transmission time",cr.sat.str().c_str(),(int)cr.tows.size(),(int)cr.measurements.size()));
            if(!cr.measurements.empty())sat_meas.push_back({cr.sat,cr.measurements});
        }
        else
        {
            cr.galileo=ch->galileo_bits();
            if(!config.galileo_use_pilot)
            {
                say(fmt("%s: %d I/NAV symbols on the data signal (E1-B) (without --exact they are decoded)",cr.sat.str().c_str(),(int)cr.prn_points.size()));
            }
            else if(!cr.galileo.error.empty())
            {
                say(fmt("%s: %d prn points, ",cr.sat.str().c_str(),(int)cr.prn_points.size())+cr.galileo.error+" to check the secondary code");
            }
            else
            {
                say(fmt("%s: pilot (E1-C) CS25 secondary code found in %d of %d periods",cr.sat.str().c_str(),cr.galileo.code_matches,cr.galileo.code_periods));
            }
            if(config.print_galileo_bits&&cr.galileo.error.empty())
            {
                say("  some data in 25 bit blocks");
                for(const std::string &line:galileo_25_bit_blocks(cr.galileo.bits))say("  "+line);
            }
        }
        result.channels.push_back(cr);
    }

    //position solutions
    say("--------------------");
    if(config.nav_filename.empty())
    {
        say("no nav file so not calculating position solutions");
    }
    else if(sat_meas.size()<4)
    {
        say(fmt("only %d svs have a transmission time (need a subframe from at least 4 GPS svs) so no position solutions.",(int)sat_meas.size()));
        say("a subframe is sent every 6 seconds so you need a recording of at least 7 to 12 seconds");
    }
    else
    {
        EphemerisStore store;
        if(!read_rinex_nav(config.nav_filename,store,error))return false;
        std::string how;
        SolverSettings ss=config.corrections;
        ss.gps_week=find_gps_week(config,store,how);
        result.gps_week=ss.gps_week;
        say(fmt("using GPS week %d (",ss.gps_week)+how+")");
        std::string warnings;
        result.solutions=solve_positions(sat_meas,store,ss,warnings);
        if(!warnings.empty())say(warnings);
        if(result.solutions.empty())
        {
            say("no epochs with 4 or more svs so no position solutions");
        }
        else
        {
            std::vector<double> lat,lon,h;
            for(const Solution &s:result.solutions)
            {
                std::array<double,3> lla;
                ecef_to_lla(s.x[0],s.x[1],s.x[2],lla[0],lla[1],lla[2]);
                result.solutions_lla.push_back(lla);
                lat.push_back(lla[0]);
                lon.push_back(lla[1]);
                h.push_back(lla[2]);
            }
            if(config.have_reference)
            {
                for(int j=0;j<3;j++)result.reference_lla[j]=config.reference_lla[j];
            }
            else
            {
                result.reference_lla[0]=octave_median(lat);
                result.reference_lla[1]=octave_median(lon);
                result.reference_lla[2]=octave_median(h);
                say("no reference location so using the median solution as the reference");
            }
            std::vector<double> east,north,up,dist;
            for(const Solution &s:result.solutions)
            {
                std::array<double,3> enu;
                ecef_to_enu(s.x[0],s.x[1],s.x[2],result.reference_lla[0],result.reference_lla[1],result.reference_lla[2],enu[0],enu[1],enu[2]);
                result.solutions_enu.push_back(enu);
                east.push_back(enu[0]);
                north.push_back(enu[1]);
                up.push_back(enu[2]);
                dist.push_back(std::sqrt(enu[0]*enu[0]+enu[1]*enu[1]+enu[2]*enu[2]));
            }
            double se=octave_std(east),sn=octave_std(north),su=octave_std(up);
            say(fmt("%d position solutions",(int)result.solutions.size()));
            say(fmt("median solution lat=%.7f lon=%.7f height=%.1fm",octave_median(lat),octave_median(lon),octave_median(h)));
            say(fmt("std east=%.1fm north=%.1fm up=%.1fm",se,sn,su));
            say(fmt("solution standard deviation %.1fm",std::sqrt(se*se+sn*sn+su*su)));
            say(fmt("median offset from reference east=%.1fm north=%.1fm up=%.1fm",octave_median(east),octave_median(north),octave_median(up)));
            say(fmt("median solution distance from reference %.1fm",octave_median(dist)));
        }
    }

    if(!config.out_dir.empty())
    {
        if(!write_receiver_csvs(config.out_dir,result,error))return false;
        say("wrote CSV files to "+config.out_dir);
    }
    return true;
}

}
