#include "channel.h"
#include "gps_time.h"
#include "octave_compat.h"

#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace gnss {

ChannelSettings ChannelSettings::defaults(System system,double Fs)
{
    return defaults(default_signal(system),Fs);
}

ChannelSettings ChannelSettings::defaults(Signal signal,double Fs)
{
    ChannelSettings s;
    s.Fs=Fs;
    if((signal==Signal::B1C)||(signal==Signal::L1C))
    {
        //B1C (and L1C, the same shape): as Galileo, a 10 ms prn a block (fast
        //points every 1 ms for the FLL)
        s.prns_per_correlation=1;
        s.carrier_phase_error_gain=0.18/2;
        s.frequency_offset_gain=0.35;
        s.sub_sample_factor=10;
        s.fast_points_phase_error_gain=0.18/10;
        s.fast_points_lpf_3db_freq=125;
        s.dll_narrow_factor=0.1;
        s.carrier_phase_error_gain_narrow=0.045;
        s.frequency_offset_gain_narrow=0.1;
    }
    else if(signal==Signal::E1)
    {
        //gal_test.m
        s.prns_per_correlation=2;
        s.carrier_phase_error_gain=0.18/2;
        s.frequency_offset_gain=0.35;
        s.sub_sample_factor=4;
        s.fast_points_phase_error_gain=0.18/4;
        s.fast_points_lpf_3db_freq=125;
        //updates every 8 ms with BOC's steeper early minus late: 0.1 makes
        //its bandwidth about GPS's with 0.25 (~0.5 Hz)
        s.dll_narrow_factor=0.1;
        s.carrier_phase_error_gain_narrow=0.045;
        s.frequency_offset_gain_narrow=0.1;
    }
    else
    {
        //track_sv.m
        s.prns_per_correlation=15;
        s.carrier_phase_error_gain=0.18/2;
        s.frequency_offset_gain=0.25*2;
        s.sub_sample_factor=1;
    }
    return s;
}

static std::string fmt(const char *f,double a)
{
    char buf[128];
    snprintf(buf,sizeof(buf),f,a);
    return buf;
}

Channel::Channel(const SatId &sat,const ChannelSettings &settings,long long first)
    :id(sat),sig(signal_for(sat.system)),cfg(settings),first_sample(first)
{
    double sps=cfg.Fs/sig.prns_per_second;
    if(sps!=std::floor(sps))throw std::invalid_argument("sample rate needs to be a multiple of the prn rate");
    samples_per_prn=(int)sps;
    spc=samples_per_prn*cfg.prns_per_correlation;
    if((sig.system==System::GPS)&&(cfg.prns_per_correlation>20))throw std::invalid_argument("for the ambiguity resolution to work we cant have more than 20 prns in a block");
    number_of_samples_per_chip=cfg.Fs/(sig.chips_per_ms*1000);

    //prn nco
    prn_nco.block_len=spc;
    prn_nco.Fs=cfg.Fs;
    prn_nco.set_prn(sig.code(id.prn,sig.has_pilot&&cfg.use_pilot));
    prn_nco.phase=0;
    prn_nco.frequency=sig.chips_per_ms;

    //phase tracker
    carrier_tracker.phase_error_gain=cfg.carrier_phase_error_gain;

    //narrow band GAL. this will sub sample a prn by sub_sample_factor times so
    //that carrier_tracker_fast_points can see if the point is moving
    if(cfg.sub_sample_factor>1)
    {
        carrier_tracker_fast_points.phase_error_gain=cfg.fast_points_phase_error_gain;
        carrier_tracker_fast_points.set_filter(sig.prns_per_second*cfg.sub_sample_factor,cfg.fast_points_lpf_3db_freq,2);
    }

    //2d search
    search_2d.Fs=cfg.Fs;
    search_2d.max_freq_offset_to_try_in_hz=cfg.max_freq_offset_to_try_in_hz;
    search_2d.set_prn_block(prn_nco.next(),samples_per_prn);

    //like the Octave the first block is skipped
    skip=spc;
    buffer.reserve(spc);
}

void Channel::say(const std::string &s)
{
    if(log)log(s);
}

void Channel::set_initial_search_result(double frequency_offset_in_hz,int chip_offset_in_samples,double correlation)
{
    have_initial_search=true;
    initial_freq=frequency_offset_in_hz;
    initial_chip=chip_offset_in_samples;
    initial_corr=correlation;
}

void Channel::push(const cd *samples,size_t n)
{
    size_t i=0;
    if(skip>0)
    {
        size_t k=(size_t)std::min<long long>(skip,(long long)n);
        skip-=k;
        i=k;
    }
    while(i<n)
    {
        size_t k=std::min(n-i,(size_t)spc-buffer.size());
        buffer.insert(buffer.end(),samples+i,samples+i+k);
        i+=k;
        if((int)buffer.size()==spc)
        {
            process_block(buffer);
            buffer.clear();
        }
    }
}

GalileoBits Channel::galileo_bits() const
{
    return gnss::galileo_bits(prn_points,sig.has_pilot&&cfg.use_pilot);
}

void Channel::process_block(const std::vector<cd> &a_org)
{
    m++;
    const long long block_start_sample=first_sample+(long long)spc*m;
    const double block_approx_start_time_wrt_start_of_signal=(double)(block_start_sample-first_sample)/cfg.Fs;
    const double Fs=cfg.Fs;

    //get a block of prn from the prn nco
    prn_nco.next();

    //if not locked
    if(!is_locked)
    {
        //search for signal changing the prn phase given a nominal chip rate
        //and also the carrier freq
        double corr;
        int chip;
        if(have_initial_search)
        {
            freq_offset=initial_freq;
            chip=initial_chip;
            corr=initial_corr;
            have_initial_search=false;
        }
        else
        {
            search_2d.search(a_org);
            freq_offset=search_2d.frequency_offset_in_hz;
            chip=search_2d.chip_offset_in_samples;
            corr=search_2d.correlation;
        }
        //use the search result to adjust the carrier freq,
        //the prn nco phase, and also the agc gain.
        prn_nco.phase=-(chip-1)/number_of_samples_per_chip;
        prn_nco.frequency=sig.chips_per_ms;
        prn_nco.next();
        agc.agc_val=(1/corr);
        carrier_freq_phase_remainder=0;
        carrier_freq_phase_count=0;
        carrier_tracker.phase_offset=0;
        carrier_tracker.frequency_offset=0;
        carrier_tracker_fast_points.phase_offset=0;
        carrier_tracker_fast_points.frequency_offset=0;

        //print the search result
        if(cfg.verbose)
        {
            say("--2d search estimation--");
            say(fmt("frequency_offset_in_hz=%f",freq_offset));
            say(fmt("prn_nco_phase=%f",prn_nco.phase));
            say(fmt("agc_val=%f",agc.agc_val));
        }

        //say we are locked
        is_locked=true;

        //say we haven't got the prn ambi resolved
        ambi_resolved=false;
    }

    //carrier_freq_phase,carrier_freq_phase_remainder and
    //carrier_freq_phase_count are for last sample in a_org
    //after the following is done.
    //a_slow_spinning=a_org.*exp(-2*pi*1i*([1:spc].*(freq_offset/Fs)+carrier_freq_phase_remainder))'
    a_slow_spinning.resize(spc);
    correlated.resize(spc);
    const double f_per_sample=freq_offset/Fs;
    const std::vector<double> &block=prn_nco.block;
    for(int k=0;k<spc;k++)
    {
        double th=(-2.0*PI)*((k+1)*f_per_sample+carrier_freq_phase_remainder);
        a_slow_spinning[k]=a_org[k]*cd(std::cos(th),-std::sin(th));
        correlated[k]=a_slow_spinning[k]*block[k];
    }
    double carrier_freq_phase=spc*f_per_sample+carrier_freq_phase_remainder;
    carrier_freq_phase_remainder=octave_mod(carrier_freq_phase,1);
    carrier_freq_phase_count=carrier_freq_phase_count+std::round(carrier_freq_phase-carrier_freq_phase_remainder);

    //correlate slow spinning signal with prn block and integrate and dump
    //over each prn not crossing prn boundries
    integrate_and_dump.next(correlated,prn_nco.zero_phase_crossing_index);
    //agc for normalized dumped points
    std::vector<cd> normalized(integrate_and_dump.dumps.size());
    for(size_t k=0;k<normalized.size();k++)normalized[k]=integrate_and_dump.dumps[k]/integrate_and_dump.dumps_count[k];
    agc.update(normalized);

    //carrier phase tracking
    std::vector<cd> tracking_output=agc.signal_out;
    carrier_tracker.update(tracking_output);

    //narrow band GAL. this is handy for GAL where prns are 4ms giving a
    //locking bandwidth of +-62.5Hz
    if(cfg.sub_sample_factor>1)
    {
        const int n_points=cfg.sub_sample_factor*cfg.prns_per_correlation;
        const int len=spc/n_points;
        fast_points.resize(n_points);
        for(int p=0;p<n_points;p++)
        {
            cd s=0;
            for(int k=0;k<len;k++)s+=correlated[p*len+k];
            fast_points[p]=agc.agc_val*s/(double)len;
        }
        carrier_tracker_fast_points.update(fast_points);
        carrier_tracker.frequency_offset=carrier_tracker_fast_points.frequency_offset;
    }

    //update carrier frequency (not phase!)
    //unlock if it goes out of bounds
    freq_offset=freq_offset-cfg.frequency_offset_gain*carrier_tracker.frequency_offset;
    if(std::abs(freq_offset)>search_2d.max_freq_offset_to_try_in_hz)
    {
        is_locked=false;
        ambi_resolved=false;
        say(fmt("unlocked at %.3fs due to carrier offset too big",block_approx_start_time_wrt_start_of_signal));
    }

    //calc EL chip error
    cd early=0;
    cd late=0;
    for(int k=0;k<spc;k++)
    {
        early+=a_slow_spinning[k]*block[(k+1==spc)?0:k+1];//circshift(block,-1)
        late+=a_slow_spinning[k]*block[(k==0)?spc-1:k-1];//circshift(block,+1)
    }
    cd chip_tracking_early=early*(agc.agc_val/spc);
    cd chip_tracking_late=late*(agc.agc_val/spc);
    double chip_tracking_error=(std::abs(chip_tracking_early)-std::abs(chip_tracking_late));

    //use EL chip error to adjust chip phase. frequency uses either
    //carrier aiding or EL chip error
    prn_nco.phase=prn_nco.phase+chip_tracking_error*cfg.chip_tracking_error_phase_gain/2;
    if(cfg.use_carrier_aiding)prn_nco.frequency=((cfg.tuner_frequency_offset_for_carrier_aiding-freq_offset)/(1540*1000)+1023)*sig.carrier_aiding_factor;
    else prn_nco.frequency=prn_nco.frequency+chip_tracking_error*cfg.chip_tracking_error_freq_gain;

    if(sig.system==System::GPS)
    {
        //bit sync to find start of bits and create a mod 20 counter for the
        //prns coming in
        if(cfg.verbose)bit_sync.log=log;
        if(cfg.verbose)nav_decoder.log=log;
        bit_sync.update(tracking_output);
        //look through each prn for a subframe
        bool processed_block_contains_start_of_subframe=false;
        for(size_t yy=0;yy<bit_sync.prn_numbers.size();yy++)
        {
            //if prn point has index 0 then we are at the start of a bit
            if(bit_sync.prn_numbers[yy]==0)
            {
                //decode nav bit point
                nav_decoder.update(bit_sync.bit_points[yy]);
                //if we have a subframe
                if(nav_decoder.subframe_bad_word_count<10)
                {
                    //then we have the time of the start of this prn
                    sv_tx_int_tow_counter=nav_decoder.tow;
                    processed_block_contains_start_of_subframe=true;
                    tows.push_back(nav_decoder.tow);
                    if(cfg.verbose)
                    {
                        char buf[128];
                        snprintf(buf,sizeof(buf),"subframe ID=%d TOW %s gps found at %.3fs",nav_decoder.subframe_id,gps_tow_to_str(nav_decoder.tow).c_str(),block_approx_start_time_wrt_start_of_signal);
                        say(buf);
                    }
                }
            }

            //unlock if prn corr goes too low
            if(std::abs(tracking_output[yy])<0.125)
            {
                if(is_locked)say(fmt("unlocked at %.3fs",block_approx_start_time_wrt_start_of_signal));
                is_locked=false;
                ambi_resolved=false;
            }
        }

        //for 1 sec ambi and sync on subframe
        const double prn_len=sig.prn_len;
        if(processed_block_contains_start_of_subframe)
        {
            //phase such that the zero crossing is in the first prn.
            //each tracking output is the dump of a prn that has already
            //finished so prn_numbers(end) is the number of the last finished
            //prn and the nco is now in the one after it, hence the +1. (the
            //writeup didn't have the +1 which made tsv 1ms early for all svs)
            prn_nco.phase=octave_mod(prn_nco.phase,prn_len)+1023*(bit_sync.prn_numbers.back()+1);
            //ambi resolved here for sure
            ambi_resolved=true;
        }
        else
        {
            if(prn_nco.phase>=(50*20*prn_len))sv_tx_int_tow_counter=sv_tx_int_tow_counter+1;//update sec as subframes only happen every 6 secs
            prn_nco.phase=octave_mod(prn_nco.phase,50*20*prn_len);//1sec
        }

        if(ambi_resolved)
        {
            const double prns_per_second=sig.prns_per_second;
            Measurement meas;
            //uncorrected sv time in seconds
            meas.tsv=sv_tx_int_tow_counter+((prn_nco.phase/1023)/prns_per_second);
            //uncorrected fractional sv time in seconds
            meas.ftsv=octave_mod(((prn_nco.phase)/1023)/prns_per_second,1);
            //the nco phase is for the first sample after this block
            meas.sample=block_start_sample+spc;
            measurements.push_back(meas);
            if(cfg.verbose&&((measurements.size()%(size_t)std::lround(prns_per_second/cfg.prns_per_correlation))==1))
            {
                char buf[128];
                snprintf(buf,sizeof(buf),"block=%d tsv=%.9f",m,meas.tsv);
                say(buf);
            }
        }
    }
    else
    {
        //unlock if prn corr goes too low
        for(const cd &p:tracking_output)
        {
            if(std::abs(p)<0.125)
            {
                if(is_locked)say(fmt("unlocked at %.3fs",block_approx_start_time_wrt_start_of_signal));
                is_locked=false;
            }
        }
    }

    //logs
    logs.time.push_back((double)(block_start_sample+spc-first_sample)/Fs);
    logs.agc.push_back(agc.agc_val);
    logs.freq_offset.push_back(freq_offset);
    logs.chip_tracking_error.push_back(chip_tracking_error);
    logs.carrier_phase_error_signal.push_back(carrier_tracker.carrier_phase_error_signal);
    logs.prn_frequency.push_back(prn_nco.frequency);
    prn_points.insert(prn_points.end(),tracking_output.begin(),tracking_output.end());
}

}
