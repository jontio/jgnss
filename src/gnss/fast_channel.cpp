#include "fast_channel.h"
#include "nav_bits.h"
#include "gps_time.h"
#include "octave_compat.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace gnss {

//CS25 as +-1 (1-2*bit of "0011100000001010110110010")
static const double CS25_SIGN[25]={1,1,-1,-1,-1,1,1,1,1,1,1,1,-1,1,-1,1,-1,-1,1,-1,-1,1,1,-1,1};

static std::string fmt(const char *f,double a)
{
    char buf[128];
    snprintf(buf,sizeof(buf),f,a);
    return buf;
}

FastChannel::FastChannel(const SatId &sat,const ChannelSettings &settings,long long first,bool skip_first_block)
    :FastChannel(sat,default_signal(sat.system),settings,first,skip_first_block)
{
}

FastChannel::FastChannel(const SatId &sat,Signal signal,const ChannelSettings &settings,long long first,bool skip_first_block)
    :id(sat),sig(signal_def(signal)),cfg(settings),first_sample(first)
{
    double sps=cfg.Fs/sig.prns_per_second;
    if(sps!=std::floor(sps))throw std::invalid_argument("sample rate needs to be a multiple of the prn rate");
    samples_per_prn=(int)sps;
    spc=samples_per_prn*cfg.prns_per_correlation;
    if((sig.nav==NavKind::LNAV)&&(cfg.prns_per_correlation>20))throw std::invalid_argument("for the ambiguity resolution to work we cant have more than 20 prns in a block");
    number_of_samples_per_chip=cfg.Fs/(sig.chips_per_ms*1000);
    //Galileo is always tracked on the pilot (E1-C) here, with E1-B on a second
    //correlator for the data. cfg.use_pilot is for Channel (--exact) only
    prn=sig.code(id.prn,sig.has_pilot);
    prn_len=(int)prn.size();
    frequency=sig.chips_per_ms;

    if(cfg.sub_sample_factor>1)carrier_tracker_fast_points.phase_error_gain=cfg.fast_points_phase_error_gain;
    carrier_tracker.fll_cross_dot=cfg.fll_cross_dot;
    carrier_tracker_fast_points.fll_cross_dot=cfg.fll_cross_dot;
    carrier_narrow=true;
    set_carrier_loops(false);
    //(a word with bits lost to blanked input can still be read)
    nav_decoder.erasures=true;
    //Galileo searches one 4ms prn rather than the whole block. half the work
    //and the CS25 secondary code flips the pilot between prns about half the
    //time which spoils a coherent search over two of them anyway
    search_len=sig.has_pilot?samples_per_prn:spc;
    //the pilot's secondary code: Galileo's signal is (E1-B*data-E1-C*CS25)/sqrt(2),
    //so its pilot is -CS25 on the composite carrier; BeiDou B1C's pilot is
    //its secondary code (in quadrature with the data: the PLL sits a
    //quarter cycle from the data's carrier, a constant in the carrier phase)
    sec_tab=sig.secondary(id.prn);
    sec_len=(int)sec_tab.size();
    //(the pilot's secondary code can change sign in the one prn searched)
    search_engine.flip_proof=sig.has_pilot;
    search_engine.setup(sig,id.prn,sig.has_pilot,cfg.Fs,search_len,cfg.max_freq_offset_to_try_in_hz);
    //searches are about the tuner offset (where L1 is in the signal)
    win_center=cfg.tuner_frequency_offset_for_carrier_aiding;
    win_half=cfg.max_freq_offset_to_try_in_hz;
    search_engine.set_window(win_center,win_half);
    //BOC side peak check: very early and late half a chip either side
    if(cfg.side_peak_check&&sig.has_pilot)
    {
        very_samples=std::max(1,(int)std::lround(0.5*cfg.Fs/1.023e6));
        sp_window_blocks=std::max(1,(int)std::ceil(0.2*cfg.Fs/spc));
    }

    skip=skip_first_block?spc:0;
    if(skip_first_block)m=0;
    else
    {
        //the first block pushed is block 1
        first_sample-=spc;
    }
    buffer.assign(spc,cf(0,0));
    bit_sync.robust=!cfg.fine_acquisition;
    bit_sync.ml=cfg.fine_acquisition;
    bit_sync.ml_window=1000;//(20 s: several hundred bits are needed at 20 dB-Hz)

    //Galileo: a correlator for the data (E1-B) too
    corr.set_codes(prn,sig.has_pilot?sig.code(id.prn,false):std::vector<double>());
    inav.on_word=[this](const GalileoInavDecoder::Page &p){new_pages.push_back(p);};
    bcnav.prn=id.prn;
    bcnav.on_frame=[this](long long frame,const std::vector<uint8_t> &a,bool ok2,const std::vector<uint8_t> &b,bool ok3,int soh)
    {
        if(cfg.verbose)say(std::string("B-CNAV1 frame decoded (subframe 2 ")+(ok2?"good":"bad")+", subframe 3 "+(ok3?"good":"bad")+
                           ((soh>=0)?fmt(", seconds of the hour %.0f)",soh*18.0):std::string(", subframe 1 not clear)")));
        //(the frame's start in BDT: the hour of the week from subframe 2, the
        //seconds of the hour from subframe 1)
        if(ok2&&(soh>=0))
        {
            const int how=(int)getbitu(a,13,8);
            if(how<168)
            {
                bds_anchor_pending=true;
                bds_anchor_idx=cs_chip0+frame*1800;
                bds_anchor_tow=how*3600.0+soh*18.0;
            }
        }
        if(on_beidou_frame)on_beidou_frame(a,ok2,b,ok3,soh);
    };
    cnav2.on_frame=[this](long long frame,const std::vector<uint8_t> &a,bool ok2,const std::vector<uint8_t> &b,bool ok3,int toi)
    {
        if(cfg.verbose)say(std::string("CNAV-2 frame decoded (subframe 2 ")+(ok2?"good":"bad")+", subframe 3 "+(ok3?"good":"bad")+
                           ((toi>=0)?fmt(", TOI %.0f)",toi):std::string(", subframe 1 not clear)")));
        //(the frame's start in GPS time: subframe 2's ITOW, the 2 hour epoch,
        //and the TOI, the next frame's place in its epoch: a TOI of 0 is the
        //epoch's last frame before it, whose ITOW is still the old one)
        if(ok2&&(toi>=0))
        {
            const int itow=(int)getbitu(a,13,8);
            if(itow<84)
            {
                bds_anchor_pending=true;
                bds_anchor_idx=cs_chip0+frame*sec_len;
                bds_anchor_tow=itow*7200.0+((toi>0)?toi-1:399)*18.0;
            }
        }
        if(on_cnav2_frame)on_cnav2_frame(a,ok2,b,ok3,toi);
    };
    pilot_neg.assign((size_t)sig.prns_per_second,0);
    reset_lock_test(1.0/sig.prns_per_second);
}

void FastChannel::set_search_window(double center_freq_offset_hz,double half_width_hz)
{
    std::lock_guard<std::mutex> lock(search_mutex);
    win_center=center_freq_offset_hz;
    win_half=half_width_hz;
    win_dirty=true;
    win_set=true;
}

void FastChannel::set_limit_center(double freq_offset_hz,double search_half_hz)
{
    limit_center=freq_offset_hz;
    std::lock_guard<std::mutex> lock(search_mutex);
    if(!win_set)
    {
        win_center=freq_offset_hz;
        //(and, given, its own searches only as wide as its satellite can be
        //from there: StreamConfig::narrow_channel_search)
        if(std::isfinite(search_half_hz))win_half=std::min(cfg.max_freq_offset_to_try_in_hz,search_half_hz);
        win_dirty=true;
    }
}

void FastChannel::search_again(double center_freq_offset_hz,double half_width_hz,const std::string &why)
{
    set_search_window(center_freq_offset_hz,half_width_hz);
    if(is_locked)drop_lock(why);
    else say(why);
}

bool FastChannel::fresh_search(const cf *block,long long since,double &f,int &chip,double &corr)
{
    //a search more than max_search_age_s old (a live satellite search, or a
    //channel search that waited behind one, takes seconds). Its frequency is
    //up to half a search bin out (125 Hz on Galileo), which through carrier
    //aiding moves the code up to 0.08 chips a second, so a code phase carried
    //that far can be a chip out, and on Galileo that can land on a BOC side
    //peak. So search this block again close to its frequency: half a bin
    //plus the Doppler's change since (a few ms of work)
    const double age=(double)since/cfg.Fs;
    if(age<=cfg.max_search_age_s)return false;
    double wc,wh;
    {
        std::lock_guard<std::mutex> lock(search_mutex);
        wc=win_center;
        wh=win_half;
        win_dirty=false;
    }
    search_engine.set_window(f,250+2*age);
    search_engine.search(block);
    search_engine.set_window(wc,wh);
    if(cfg.verbose)say(fmt("searched again close to a %.1f s old search",age));
    f=search_engine.frequency_offset_in_hz;
    chip=search_engine.chip_offset_in_samples;
    corr=search_engine.correlation;
    return true;
}

void FastChannel::set_aiding(double doppler_hz,double rate_hz_s,long long sample)
{
    aid_have=true;
    aid_d0=doppler_hz;
    aid_rate=rate_hz_s;
    aid_sample=sample;
}

void FastChannel::clear_aiding()
{
    aid_have=false;
}

void FastChannel::set_pilot_ref(const std::vector<std::pair<long long,double>> &pts)
{
    pref=pts;
    std::sort(pref.begin(),pref.end());
}

void FastChannel::clear_pilot_ref()
{
    pref.clear();
}

void FastChannel::set_joint_ca(long long sample,double phase_chips,double rate_chips_s,double cn0,int bit_place)
{
    if(!(std::isfinite(phase_chips)&&std::isfinite(rate_chips_s)&&std::isfinite(cn0))||
       (bit_place<0)||(bit_place>=20)||(cn0<15)||(sample<0))
    {
        ca_ref=false;
        return;
    }
    if(ca_prn.empty())
    {
        ca_prn=gps_l1ca().code(id.prn,false);
        ca_corr.set_codes(ca_prn,std::vector<double>());
    }
    ca_ref=true;
    ca_ref_sample=sample;
    ca_ref_phase=phase_chips;
    ca_ref_rate=rate_chips_s;
    ca_ref_cn0=cn0;
    ca_ref_place=bit_place;
}

void FastChannel::clear_joint_ca()
{
    ca_ref=false;
}

bool FastChannel::joint_ca_wanted(size_t points) const
{
    //(galileo_pilot_pll takes C/A's prompts only while it's locked
    //(lock_ok), past its warm-up and at 25 dB-Hz or more (cn0_kf, worked out
    //as it does), none of which it changes back while it runs over a
    //block's points: else they're not worked out, the same outputs with a
    //correlation saved)
    const bool waiting=coasting&&aid_active;
    const double cn0_kf=(waiting&&std::isfinite(good_cn0))?good_cn0:st.cn0;
    return lock_ok&&(pll_warmup<(long long)points)&&std::isfinite(cn0_kf)&&(cn0_kf>=25)&&(ca_ref_cn0>0);
}

bool FastChannel::joint_ca_state(long long &sample,double &phase_chips,double &rate_chips_s,double &cn0,int &bit_place) const
{
    //(a C/A channel's code NCO and bit timing, for its satellite's L1C
    //channel: locked, its code checked, its bits' timing known)
    if(sig.nav!=NavKind::LNAV)return false;
    if(!st.locked||!st.code_ok||!std::isfinite(st.cn0)||(st.cn0<15))return false;
    if(!bit_sync.synced()||bit_sync.prn_numbers.empty())return false;
    sample=next_block_start();
    phase_chips=octave_mod(phase,(double)prn_len);
    rate_chips_s=frequency*1000.0;
    cn0=st.cn0;
    bit_place=(bit_sync.prn_numbers.back()+1+nco_prn_ahead())%20;
    return std::isfinite(phase_chips)&&std::isfinite(rate_chips_s);
}

int FastChannel::nco_prn_ahead() const
{
    if(!have_last)return 0;
    const double L=prn_len;
    double ph=octave_mod(phase,L);
    if(ph>=L)ph-=L;
    return ((ph-last_end_mod)<(-L/2))?1:0;
}

bool FastChannel::pref_at(long long s,double &c) const
{
    //(the pilot's measurements are 10 ms apart: one missing is a gap of 20,
    //two aren't bridged; and up to 15 ms (a C/A block) on from either end
    //along the pilot's frequency there)
    const long long gap=(long long)(0.025*cfg.Fs),reach=(long long)(0.015*cfg.Fs);
    const size_t n=pref.size();
    if(n<2)return false;
    auto line=[&](size_t a,size_t b)
    {
        if((pref[b].first-pref[a].first<=0)||(pref[b].first-pref[a].first>gap))return false;
        const double slope=(pref[b].second-pref[a].second)/(double)(pref[b].first-pref[a].first);
        c=pref[a].second+slope*(double)(s-pref[a].first);
        return true;
    };
    if(s<pref.front().first)return (pref.front().first-s<=reach)&&line(0,1);
    if(s>=pref.back().first)return (s-pref.back().first<=reach)&&line(n-2,n-1);
    size_t lo=0,hi=n-1;
    while(hi-lo>1)
    {
        const size_t mid=(lo+hi)/2;
        if(pref[mid].first<=s)lo=mid;
        else hi=mid;
    }
    return line(lo,hi);
}

double FastChannel::pref_pll_phase(long long s) const
{
    //(fill_observables' carrier, N-phi-tuner*(s-1)/Fs with N the NCO's phase
    //one sample on, set to the pilot's and a quarter cycle: this block's NCO
    //started at pref_N0 at pref_s0 and runs at pref_f)
    const double Fs=cfg.Fs;
    double c=0;
    pref_at(s,c);
    const double N=pref_N0+pref_f*(double)(s-pref_s0+1)/Fs;
    return N-cfg.tuner_frequency_offset_for_carrier_aiding*(double)(s-1)/Fs-(c+0.25);
}

void FastChannel::set_time_hint(double tsv,double prr,long long sample)
{
    //(a prediction from a fix, unless set_rough_time says otherwise)
    hint_rough=false;
    hint_have=true;
    hint_tsv=tsv;
    hint_prr=prr;
    hint_sample=sample;
}

void FastChannel::set_rough_time(double tsv,long long sample,int gen)
{
    set_time_hint(tsv,0,sample);
    hint_rough=true;
    hint_rough_gen=gen;
}

bool FastChannel::has_time() const
{
    return (sig.nav==NavKind::LNAV)?ambi_resolved:gal_anchored;
}

void FastChannel::use_time_hint(long long S)
{
    //S is the end of the block: the nco is in the prn after the last one
    //dumped, frac of the way through it
    if(!hint_have)return;
    hint_have=false;
    const double dt=(double)(S-hint_sample)/cfg.Fs;
    if(std::abs(dt)>2)return;
    const double tsv=hint_tsv+dt*(1-hint_prr/SPEED_OF_LIGHT);
    const double plen=prn_len;
    const double frac_chips=octave_mod(phase,plen);
    const double T=1.0/sig.prns_per_second;
    //whole prns from the start of the week to the start of the current one
    const double nf=tsv/T-frac_chips/plen;
    //(the current one's index: one on from the last dumped, or two)
    const long long nco_prn=prn_count+nco_prn_ahead();
    if(hint_rough)
    {
        //A rough time: B1C's secondary code says which 10 ms of its 18 s
        //frame the prn in progress is, and the frames start every 1800 prns
        //from the start of the week, so it's in the frame the rough time is
        //nearest. Taken as the receiver's time: the channel's own B-CNAV1
        //frames check it (a different time is taken when two frames agree)
        hint_rough=false;
        if(!sig.secondary_is_frame||!pilot||gal_anchored)return;
        const long long L=sec_len;
        const long long c_cur=(((nco_prn-cs_chip0)%L)+L)%L;
        const long long per_week=604800LL*sig.prns_per_second;
        long long N=(long long)std::llround((nf-(double)c_cur)/(double)L)*L+c_cur;
        const double off=((double)N-nf)*T;
        N=((N%per_week)+per_week)%per_week;
        const long long per_s=sig.prns_per_second;
        gal_seconds=(double)(N/per_s);
        phase=(double)(N%per_s)*plen+frac_chips;
        gal_anchor_index=nco_prn;
        gal_anchor_tow=(double)N*T;
        gal_anchored=true;
        time_from_rx=true;
        rough_time=true;
        rough_gen=hint_rough_gen;
        say(fmt("its time from the receiver's rough time and its secondary code (%.2f s from the rough time): its B-CNAV1 frames will check it",off));
        return;
    }
    const double n=std::round(nf);
    const double res_us=(nf-n)*T*1e6;
    char buf[160];
    if(std::abs(res_us)>50)
    {
        //the code isn't where the fix says the satellite's is: with weak
        //signals that's a cross-correlation with a strong satellite's code
        //(about as strong as a 20 dB-Hz signal) or a false lock
        if(++hint_misses>=3)
        {
            snprintf(buf,sizeof(buf),"the code is %.0f us from where the receiver's fix puts it: a cross-correlation or a false lock, searching again",res_us);
            drop_lock(buf);
        }
        return;
    }
    hint_misses=0;
    const long long N=(long long)n;
    if(sig.nav==NavKind::LNAV)
    {
        //the bits start every 20 prns
        const int m_cur=(int)(((N%20)+20)%20);
        const int pn_last=bit_sync.prn_numbers.empty()?-1:bit_sync.prn_numbers.back();
        const int ahead=(int)(nco_prn-prn_count);
        if(bit_sync.synced())
        {
            if(((pn_last+1+ahead)%20)!=m_cur)
            {
                if(cfg.verbose)say("the receiver's time puts the bits somewhere else than the bit sync: not using it");
                return;
            }
        }
        else bit_sync.force_place((m_cur+19-ahead)%20);
        sv_tx_int_tow_counter=(double)(N/1000);
        phase=(double)(N%1000)*plen+frac_chips;
        ambi_resolved=true;
    }
    else
    {
        //CS25's periods start with GST's seconds (B1C's secondary code's
        //with BDT's 18 s frames, which start with the week): its chip of the
        //current prn must be N's place in its period
        if(!pilot)return;
        const long long L=sec_len;
        const int c_cur=(int)((((nco_prn-cs_chip0)%L)+L)%L);
        if((int)(((N%L)+L)%L)!=c_cur)
        {
            if(cfg.verbose)say("the receiver's time puts the secondary code somewhere else: not using it");
            //(B1C's phase was picked from 1800 with no prediction: a wrong
            //one. Its carrier again, at the phase the prediction says)
            if(sig.secondary_is_frame)
            {
                say("its secondary code isn't where the receiver's time puts it: finding the carrier again there");
                lock_id++;
                start_acquire((double)(S-first_sample)/cfg.Fs);
            }
            return;
        }
        const long long per_s=sig.prns_per_second;
        gal_seconds=(double)(N/per_s);
        phase=(double)(N%per_s)*plen+frac_chips;
        gal_anchor_index=nco_prn;
        gal_anchor_tow=(double)N*T;
        gal_anchored=true;
    }
    time_from_rx=true;
    if(cfg.verbose)
    {
        snprintf(buf,sizeof(buf),"transmission time from the receiver's fix (the code %.2f us from it)",res_us);
        say(buf);
    }
}

bool FastChannel::hint_sec_phase(long long S,long long &c0) const
{
    //(as use_time_hint, without taking the hint)
    if(!hint_have)return false;
    const double dt=(double)(S-hint_sample)/cfg.Fs;
    if(std::abs(dt)>2)return false;
    const double tsv=hint_tsv+dt*(1-hint_prr/SPEED_OF_LIGHT);
    const double plen=prn_len;
    const double frac_chips=octave_mod(phase,plen);
    const double T=1.0/sig.prns_per_second;
    const double nf=tsv/T-frac_chips/plen;
    const long long N=(long long)std::llround(nf);
    if(std::abs((nf-(double)N)*T*1e6)>50)return false;
    const long long L=sec_len;
    c0=(((prn_count+nco_prn_ahead()-(((N%L)+L)%L))%L)+L)%L;
    return true;
}

void FastChannel::kf_start(double sd_phase,double sd_freq)
{
    kf.q_phase=cfg.kf_q_phase;
    kf.q_freq=cfg.kf_q_freq;
    kf.q_jerk=cfg.kf_q_jerk;
    kf.reset(sd_phase,sd_freq,2);
    nco_rate=0;
}

void FastChannel::drop_lock(const std::string &why)
{
    say(why);
    is_locked=false;
    ambi_resolved=false;
    drop_time();
    st.locked=false;
    aid_active=false;
    coasting=false;
}

void FastChannel::drop_time()
{
    //(ChannelSettings::restart_predicted) a pilot that's lost its lock has no
    //time until it's found again: the receiver's prediction then comes with
    //its next fix, and it waits for that rather than search
    if(!cfg.restart_predicted||(sig.nav==NavKind::LNAV)||!gal_anchored)return;
    gal_anchored=false;
    drop_wait_from=cur_block_end;
}

void FastChannel::set_galileo_coherent_ms(int ms)
{
    //0 for no pilot PLL (the Costas loop all the time)
    //(BeiDou B1C's prns are 10 ms)
    const int per=1000/sig.prns_per_second;
    coherent_points=(ms<=0)?0:std::max(1,std::min(100/per,ms/per));
}

void FastChannel::say(const std::string &s)
{
    if(log)log(s);
}

long long FastChannel::next_block_start() const
{
    return first_sample+(long long)spc*(m+1);
}

bool FastChannel::strong_lock() const
{
    return is_locked&&code_verified&&!coasting&&(lost_at<0)&&std::isfinite(st.cn0)&&(st.cn0>=33)&&
           (code_blocks*(double)spc/cfg.Fs>=cfg.settle_s)&&
           ((mode==Carrier::BitPll)||(mode==Carrier::Pilot)||(mode==Carrier::Costas));
}

double FastChannel::prompt_power(const cf *x,int n,long long first) const
{
    //(the NCOs as process_block would have them at sample first)
    const double Fs=cfg.Fs;
    const double L=prn_len;
    const double d=(double)(first-next_block_start());
    const double chips_per_sample=frequency/(Fs/1000);
    const double f_per_sample=freq_offset/Fs;
    BlockCorrelator c;
    c.set_codes(prn,std::vector<double>());
    BlockCorrelator::Input in;
    in.x=x;
    in.n=n;
    in.carrier_step=f_per_sample;
    in.carrier_phase0=octave_mod(carrier_freq_phase_remainder+d*f_per_sample,1);
    double ph=octave_mod(phase+d*chips_per_sample,L);
    if(ph>=L)ph-=L;
    in.code_phase0=ph;
    in.code_step=chips_per_sample;
    c.run(in);
    //(the prns' sums: a piece ends where a prn ends)
    double pw=0;
    int np=0;
    cd run=0;
    int cnt=0;
    for(const BlockCorrelator::Piece &pc:c.pieces)
    {
        run+=pc.s.p;
        cnt+=pc.end-pc.start;
        if(pc.end<n)
        {
            if(cnt>samples_per_prn/2)
            {
                pw+=std::norm(run/(double)cnt);
                np++;
            }
            run=0;
            cnt=0;
        }
    }
    return (np>0)?pw/np:NAN;
}

ChannelStatus FastChannel::status() const
{
    return st;
}

std::vector<Measurement> FastChannel::take_measurements()
{
    std::vector<Measurement> out;
    out.swap(measurements);
    return out;
}

GalileoBits FastChannel::galileo_bits() const
{
    return gnss::galileo_bits(prn_points,sig.has_pilot);
}

void FastChannel::push(const cf *samples,size_t n)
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
        if((buffer_fill==0)&&((n-i)>=(size_t)spc))
        {
            //whole block straight from the input
            process_block(samples+i);
            i+=spc;
            continue;
        }
        size_t k=std::min(n-i,(size_t)spc-buffer_fill);
        std::memcpy(buffer.data()+buffer_fill,samples+i,k*sizeof(cf));
        buffer_fill+=k;
        i+=k;
        if(buffer_fill==(size_t)spc)
        {
            process_block(buffer.data());
            buffer_fill=0;
        }
    }
}

bool FastChannel::skip_samples(size_t n,bool quiet)
{
    if(skip>0)
    {
        size_t k=(size_t)std::min<long long>(skip,(long long)n);
        skip-=k;
        n-=k;
    }
    if(n==0)return false;
    //drop whole blocks without processing them and pad the part block with
    //zeros. the tracking can't carry on over a gap so search again
    size_t total=buffer_fill+n;
    m+=(long long)(total/spc);
    buffer_fill=total%spc;
    std::fill(buffer.begin(),buffer.begin()+buffer_fill,cf(0,0));
    const bool was=is_locked;
    if(is_locked&&!quiet)say("lost lock as samples were dropped");
    if(is_locked)drop_time();
    //(the wait's from where the samples go on, not from before the gap)
    if(drop_wait_from>=0)drop_wait_from=next_block_start();
    is_locked=false;
    ambi_resolved=false;
    st.locked=false;
    return was;
}

void FastChannel::set_initial_search_result(double frequency_offset_in_hz,int chip_offset_in_samples,double correlation,long long block_start,bool sensitive)
{
    have_initial=true;
    initial_sensitive=sensitive;
    initial_freq=frequency_offset_in_hz;
    initial_chip=chip_offset_in_samples;
    initial_corr=correlation;
    initial_block_start=block_start;
}

void FastChannel::run_pending_search()
{
    std::vector<cf> block;
    {
        std::lock_guard<std::mutex> lock(search_mutex);
        if(!search_pending||search_done)return;
        block.swap(search_block);
        if(win_dirty)
        {
            search_engine.set_window(win_center,win_half);
            win_dirty=false;
        }
    }
    search_engine.search(block.data());
    std::lock_guard<std::mutex> lock(search_mutex);
    search_freq=search_engine.frequency_offset_in_hz;
    search_chip=search_engine.chip_offset_in_samples;
    search_corr=search_engine.correlation;
    search_done=true;
}

void FastChannel::start_tracking(double f,int chip,double corr,long long samples_since)
{
    //use the search result to adjust the carrier freq, the prn nco phase, and
    //also the agc gain. if the search was on an earlier block move the prn
    //phase on to now
    freq_offset=f;
    frequency=sig.chips_per_ms;
    double chips_per_ms=frequency;
    if(cfg.use_carrier_aiding)chips_per_ms=((cfg.tuner_frequency_offset_for_carrier_aiding-freq_offset-code_lo_hz)/(1540*1000)+1023)*sig.carrier_aiding_factor;
    phase=-(chip-1)/number_of_samples_per_chip+samples_since*chips_per_ms/(cfg.Fs/1000);
    if(samples_since)frequency=chips_per_ms;
    agc.agc_val=1/corr;
    agc.skip_zeros=true;
    carrier_freq_phase_remainder=0;
    carrier_tracker.phase_offset=0;
    carrier_tracker.frequency_offset=0;
    carrier_tracker_fast_points.phase_offset=0;
    carrier_tracker_fast_points.frequency_offset=0;
    running=BlockCorrelator::Sums();
    running_count=0;
    have_last=false;
    last_crossing=-(1LL<<60);
    if(cfg.verbose)
    {
        say("--2d search estimation--");
        say(fmt("frequency_offset_in_hz=%f",freq_offset));
        say(fmt("prn_nco_phase=%f",phase));
        say(fmt("agc_val=%f",agc.agc_val));
    }
    is_locked=true;
    ambi_resolved=false;
    locked_blocks=0;
    code_blocks=0;
    code_verified=!very_samples;
    sp_p=sp_ve=sp_vl=0;
    sp_pc=sp_vec=sp_vlc=0;
    sp_blocks=0;
    last_side_ratio=NAN;
    sp_suspect=0;
    sp_extend=0;
    st.searching=false;

    //a new lock: new carrier phase ambiguity, and the Galileo symbol count,
    //CS25 sync and time start again
    lock_id++;
    gps_inverted=-1;
    tow_shift_pending=NAN;
    prn_count=0;
    inav.reset();
    bcnav.forget();
    cnav2.forget();
    bds_anchor_pending=false;
    new_pages.clear();
    cs_hist.clear();
    pilot=false;
    pll_acc=0;
    pll_n=0;
    std::fill(pilot_neg.begin(),pilot_neg.end(),0);
    pilot_neg_count=0;
    gal_anchored=false;
    drop_wait_from=-1;
    reset_lock_test(1.0/sig.prns_per_second);
    set_carrier_loops(false);
    bit_sync.reset();
    //(vector tracking: a new lock takes the prediction's frequency if it
    //agrees with the search's)
    aid_active=false;
    aid_snap=true;
    time_from_rx=false;
    rough_time=false;
    lost_at=-1;
    coasting=false;
    hint_misses=0;
    good_loop_freq_set=false;
    if(cfg.fine_acquisition)start_acquire((double)spc*(double)m/cfg.Fs);
    else
    {
        mode=Carrier::Costas;
        st.carrier="costas";
    }
}

void FastChannel::set_carrier_loops(bool narrow)
{
    narrow=narrow&&(cfg.carrier_phase_error_gain_narrow>0)&&(cfg.frequency_offset_gain_narrow>0);
    if(narrow==carrier_narrow)return;
    carrier_narrow=narrow;
    carrier_tracker.phase_error_gain=narrow?cfg.carrier_phase_error_gain_narrow:cfg.carrier_phase_error_gain;
    if(cfg.sub_sample_factor>1)
    {
        const double lpf=(narrow&&(cfg.fast_points_lpf_3db_freq_narrow>0))?cfg.fast_points_lpf_3db_freq_narrow:cfg.fast_points_lpf_3db_freq;
        carrier_tracker_fast_points.set_filter(sig.prns_per_second*cfg.sub_sample_factor,lpf,2);
    }
}

void FastChannel::reset_lock_test(double unit_seconds)
{
    lock_unit_s=unit_seconds;
    lock_ring.assign((size_t)std::max(5.0,std::round(cfg.lock_window_s/unit_seconds)),{0.0,0.0});
    lock_pos=lock_n=0;
    lock_sd=lock_sp=0;
    lock_fail=0;
    lock_ok=false;
    st.lock_stat=NAN;
}

void FastChannel::update_lock_test(const std::vector<cd> &points,bool &unlocked_now)
{
    //a test over a window rather than of each point: one weak point (a 1 ms
    //point at 35 dB-Hz is often a third of the mean or less) says nothing
    const size_t W=lock_ring.size();
    for(const cd &p:points)
    {
        if(p==cd(0,0))continue;//(blanked input)
        const double d=p.real()*p.real()-p.imag()*p.imag(),q=std::norm(p);
        if(lock_n==W)
        {
            lock_sd-=lock_ring[lock_pos].first;
            lock_sp-=lock_ring[lock_pos].second;
        }
        else lock_n++;
        lock_ring[lock_pos]={d,q};
        lock_sd+=d;
        lock_sp+=q;
        if(++lock_pos==W)
        {
            //add them up again now and then so rounding doesn't build up
            lock_pos=0;
            lock_sd=lock_sp=0;
            for(size_t k=0;k<lock_n;k++)
            {
                lock_sd+=lock_ring[k].first;
                lock_sp+=lock_ring[k].second;
            }
        }
    }
    if(lock_n<W)
    {
        lock_ok=false;
        st.lock_stat=NAN;
        return;
    }
    st.lock_stat=(lock_sp>0)?lock_sd/lock_sp:0;
    const double dt=(double)points.size()*lock_unit_s;
    lock_ok=st.lock_stat>=cfg.lock_threshold;
    if(lock_ok)lock_fail=std::max(0.0,lock_fail-dt);
    else lock_fail+=dt;
    //(on the PLLs' coherent sums twice as long: with weak signals each half
    //second's statistic wanders about, and a PLL that has lost its phase
    //goes back to searching for the carrier anyway)
    if(lock_fail>=cfg.lock_fail_s*((lock_unit_s>=0.0045)?2:1))unlocked_now=true;
}

//C/N0 (dB-Hz) with the moments (M2M4) estimator from about the last second
//of points or sums of T seconds each. it only uses |z| so phase jitter
//doesn't matter. It's biased high when the SNR of each is much more than the
//number of them over 2 (pn, the difference of two big numbers, is too noisy)
static double m2m4_cn0(std::vector<cd> &buf,const std::vector<cd> &add,double T)
{
    buf.insert(buf.end(),add.begin(),add.end());
    size_t keep=(size_t)std::max(20.0,std::round(1.0/T));
    if(buf.size()>keep)buf.erase(buf.begin(),buf.end()-keep);
    if(buf.size()<20)return NAN;
    double m2=0,m4=0;
    for(const cd &p:buf)
    {
        double a2=std::norm(p);
        m2+=a2;
        m4+=a2*a2;
    }
    m2/=buf.size();
    m4/=buf.size();
    double pd=std::sqrt(std::max(2*m2*m2-m4,0.0));//signal power
    double pn=m2-pd;                               //noise power
    if((pn>0)&&(pd>0))return 10*std::log10(pd/(pn*T));
    return 0;
}

void FastChannel::update_cn0(const std::vector<cd> &points_in,const std::vector<cd> &sums_in,double sum_seconds)
{
    //(blanked input left out)
    std::vector<cd> points,sums;
    points.reserve(points_in.size());
    for(const cd &p:points_in)if(p!=cd(0,0))points.push_back(p);
    for(const cd &p:sums_in)if(p!=cd(0,0))sums.push_back(p);
    //from the 1 or 4 ms points and from coherent sums (the PLLs', or GPS's 5
    //ms sums while the carrier's being found): the points' estimate is poor
    //with weak signals (each point's SNR is too low), the sums' with strong
    //ones (a second of them isn't enough)
    const double v=m2m4_cn0(recent_points,points,1.0/sig.prns_per_second);
    if(std::isfinite(v))cn0_points=v;
    if(!sums.empty())
    {
        if(sum_seconds!=cn0_unit_s)
        {
            recent_units.clear();
            cn0_unit_s=sum_seconds;
        }
        const double u=m2m4_cn0(recent_units,sums,sum_seconds);
        if(std::isfinite(u))cn0_units=u;
    }
    //(the points' is good from 30 dB-Hz up; below that it's biased high, so
    //the lower of the two)
    if(std::isfinite(cn0_points)&&((cn0_points>=30)||!std::isfinite(cn0_units)))st.cn0=cn0_points;
    else if(std::isfinite(cn0_units)&&std::isfinite(cn0_points))st.cn0=std::min(cn0_units,cn0_points);
    else if(std::isfinite(cn0_units))st.cn0=cn0_units;
}

void FastChannel::process_block(const cf *a_org)
{
    m++;
    const long long block_start_sample=first_sample+(long long)spc*m;
    cur_block_end=block_start_sample+spc;
    const double Fs=cfg.Fs;
    const double block_approx_start_time_wrt_start_of_signal=(double)(block_start_sample-first_sample)/Fs;
    //(not on a pilot's carrier unless this block is: below)
    if(!is_locked)
    {
        st.pilot_aided=false;
        st.pll_ok=false;
        pref_block=pref_was=false;
    }

    if(!is_locked&&have_initial)
    {
        have_initial=false;
        long long since=block_start_sample-initial_block_start;
        double f=initial_freq,corr=initial_corr;
        int chip=initial_chip;
        const bool carry=initial_sensitive&&((double)since/Fs<=cfg.max_sensitive_age_s);
        if(!carry&&fresh_search(a_org,since,f,chip,corr))since=0;
        start_tracking(f,chip,corr,since);
    }
    if(!is_locked)
    {
        //if locks keep failing don't search every block
        if(block_start_sample<next_search_sample)
        {
            st.searching=false;
            return;
        }
        //vector tracking: with the receiver's prediction of the transmission
        //time (so the code phase, to about a metre) and the Doppler, start
        //there rather than search. A search can't find a signal under about
        //30 dB-Hz (15 or 4 ms coherent over every code phase); the carrier
        //search after this integrates for up to 2.5 s at the one code phase
        if(cfg.fine_acquisition&&hint_have&&aid_have)
        {
            const double age_h=(double)(block_start_sample-hint_sample)/Fs;
            const double age_a=(double)(block_start_sample-aid_sample)/Fs;
            if((std::abs(age_h)<1)&&(age_a<cfg.aid_max_age_s)&&(age_a>-1))
            {
                const double tsv=hint_tsv+age_h*(1-hint_prr/SPEED_OF_LIGHT);
                const double T=1.0/sig.prns_per_second;
                const double into=octave_mod(tsv,T)/T*prn_len;//code units into the prn at the block start
                const int chip=1+(int)std::lround(octave_mod(-into*number_of_samples_per_chip,(double)samples_per_prn));
                const double f=cfg.tuner_frequency_offset_for_carrier_aiding-(aid_d0+aid_rate*age_a);
                //(the AGC from the noise: a prn's average of its samples)
                double p2=0;
                for(int i=0;i<spc;i++)p2+=std::norm(a_org[i]);
                const double corr=std::max(1e-12,std::sqrt(p2/spc/samples_per_prn));
                hint_have=false;
                start_tracking(f,chip,corr,0);
                if(cfg.verbose)say("starting from the receiver's prediction of the code and the Doppler");
            }
        }
    }
    //(restart_predicted: a pilot whose lock's just dropped waits for that,
    //which comes with the receiver's next fix, up to restart_wait_s (0.3 s at
    //0.1 s epochs) while it has a prediction to follow: a search now would be
    //on the blockage's noise as often as not. A file run's search came before
    //the prediction could)
    if(!is_locked&&(drop_wait_from>=0))
    {
        const double age_a=(double)(block_start_sample-aid_sample)/Fs;
        if(cfg.fine_acquisition&&aid_have&&(age_a<cfg.aid_max_age_s)&&(age_a>-1)&&((double)(block_start_sample-drop_wait_from)/Fs<cfg.restart_wait_s))
        {
            st.searching=false;
            return;
        }
        drop_wait_from=-1;
    }
    if(!is_locked)
    {
        //vector tracking: search close to the receiver's prediction
        {
            const double age=(double)(block_start_sample-aid_sample)/Fs;
            if(aid_have&&(age<cfg.aid_max_age_s)&&(age>-1))
            {
                std::lock_guard<std::mutex> lock(search_mutex);
                win_center=cfg.tuner_frequency_offset_for_carrier_aiding-(aid_d0+aid_rate*age);
                win_half=cfg.aided_window_hz;
                win_dirty=true;
            }
        }
        if(request_search)
        {
            //async. ask for a search on this block and carry on with the
            //next blocks until the answer comes back
            bool done=false;
            bool ask=false;
            double f=0,corr=1;
            int chip=0;
            long long start=0;
            {
                std::lock_guard<std::mutex> lock(search_mutex);
                if(search_done)
                {
                    f=search_freq;
                    chip=search_chip;
                    corr=search_corr;
                    start=search_block_start;
                    search_done=false;
                    search_pending=false;
                    done=true;
                }
                else if(!search_pending)
                {
                    search_block.assign(a_org,a_org+search_len);
                    search_block_start=block_start_sample;
                    search_pending=true;
                    ask=true;
                }
            }
            if(!done)
            {
                st.searching=true;
                if(ask)request_search(this);
                return;
            }
            long long since=block_start_sample-start;
            if(fresh_search(a_org,since,f,chip,corr))since=0;
            start_tracking(f,chip,corr,since);
        }
        else
        {
            {
                std::lock_guard<std::mutex> lock(search_mutex);
                if(win_dirty)
                {
                    search_engine.set_window(win_center,win_half);
                    win_dirty=false;
                }
            }
            search_engine.search(a_org);
            start_tracking(search_engine.frequency_offset_in_hz,search_engine.chip_offset_in_samples,search_engine.correlation,0);
        }
    }

    //---- vector tracking: the carrier NCO follows the receiver's prediction
    //of the Doppler and the loops what's left
    {
        const double age=(double)(block_start_sample+spc/2-aid_sample)/Fs;
        if(aid_have&&(age<cfg.aid_max_age_s)&&(age>-1))
        {
            const double f_aid=cfg.tuner_frequency_offset_for_carrier_aiding-(aid_d0+aid_rate*age);
            //(the receiver searches within 150 Hz of the prediction, and a
            //search is up to half a bin out: 33 Hz GPS, 125 Hz Galileo)
            const double diff=freq_offset-f_aid;
            const double tol=sig.has_pilot?300:200;
            if(!aid_active&&is_locked&&(std::abs(diff)>=tol))
            {
                //not the satellite: a cross-correlation with another's code,
                //or a false lock. Search again close to the prediction
                drop_lock(fmt("tracking %.0f Hz from the receiver's Doppler: a cross-correlation or a false lock, searching again",diff));
            }
            else
            {
                if(!aid_active)
                {
                    //a new lock (from a search up to half a bin out) takes the
                    //prediction's frequency, a running one carries on from
                    //where its loops are
                    loop_freq=aid_snap?0:diff;
                    aid_active=true;
                }
                aid_snap=false;
                //waiting for a signal that went: the loops can only walk
                //about on the noise, so they're kept within 2 Hz of where
                //they were when it was there (close enough to pull in when
                //it comes back, the prediction being good to a Hz or so)
                if((lost_at>=0)&&good_loop_freq_set)loop_freq=std::min(good_loop_freq+2,std::max(good_loop_freq-2,loop_freq));
                freq_offset=f_aid+loop_freq;
                coast_freq=f_aid+(good_loop_freq_set?good_loop_freq:0);
            }
        }
        else aid_active=false;
    }
    //---- pilot aiding (set_pilot_ref): the carrier is the satellite's L1C
    //pilot's, a quarter cycle round, while the bit PLL runs and the pilot's
    //phase covers the block: the NCO at the pilot's frequency, and each point
    //turned by its phase (gps_bit_pll), so the bit PLL doesn't steer it
    {
        double c0=0,c1=0;
        pref_block=(sig.nav==NavKind::LNAV)&&cfg.fine_acquisition&&is_locked&&(mode==Carrier::BitPll)&&pll_phase_set&&bit_started&&
                   pref_at(block_start_sample,c0)&&pref_at(block_start_sample+spc,c1);
        if(pref_block)
        {
            //(the carrier's rate is (f-tuner)/Fs a sample, for the NCO's f)
            const double f_new=cfg.tuner_frequency_offset_for_carrier_aiding+(c1-c0)/(double)spc*Fs;
            if(aid_active)loop_freq+=f_new-freq_offset;
            freq_offset=f_new;
        }
        //(on: gps_bit_pll turns the sums it has open to the pilot's phase.
        //And a wait for its signal (it lost its own phase while off the
        //pilot's, in a fade) is over: the pilot has the carrier, and its sums
        //say when its signal's back, lock_ok as ever)
        pref_enter=pref_block&&!pref_was;
        if(pref_enter&&(lost_at>=0))
        {
            lost_at=-1;
            coasting=false;
        }
        if(!pref_block&&pref_was)
        {
            //back on its own loop, from the pilot's phase and frequency. The
            //same carrier arc unless its sums didn't agree with the pilot
            //lately (its half cycle isn't known then) or its bits were read
            //the other way up from the pilot's half (pilot_polarity_errors)
            nco_rate=0;
            if(cfg.carrier_kf)kf_start(0.02,0.5);
            const bool agreed=pll_recent_ok();
            if(!agreed||(gps_inverted!=1))lock_id++;
            if(!agreed)gps_inverted=-1;
            if(!agreed)hb_check=true;//(ca_half_bits: theirs to say again)
            if(cfg.verbose)say(agreed?"its carrier on its own loop again, from its L1C pilot's":"its carrier on its own loop again (it didn't agree with its L1C pilot's lately: a new carrier arc)");
        }
        pref_was=pref_block;
        st.pilot_aided=pref_block;
    }
    if(!is_locked)
    {
        //(dropped above)
        st.locked=false;
        st.pll_ok=false;
        return;
    }

    //---- the correlator: mix, correlate with the prn (prompt, early and
    //late, and the Galileo data), dumps at prn crossings, and the Galileo
    //fast points
    const int n=spc;
    const double L=prn_len;
    const double chips_per_sample=frequency/(Fs/1000);
    const double f_per_sample=freq_offset/Fs;
    const double min_delta=((Fs/1000)*L/frequency)/2;
    double ph0=octave_mod(phase,L);
    if(ph0>=L)ph0-=L;

    const int n_fast=(cfg.sub_sample_factor>1)?cfg.sub_sample_factor*cfg.prns_per_correlation:0;
    const int fast_len=n_fast?n/n_fast:n+1;
    BlockCorrelator::Input in;
    in.x=a_org;
    in.n=n;
    in.carrier_step=f_per_sample;
    in.carrier_phase0=carrier_freq_phase_remainder;
    in.code_phase0=ph0;
    in.code_step=chips_per_sample;
    in.have_prev=have_last;
    in.code_prev=code_last;
    in.data_code_prev=code_last_data;
    in.fast_len=fast_len;
    in.n_fast=n_fast;
    in.very=very_samples;
    //(the NCO at the block's start, for the pilot's phase)
    pref_N0=nco_whole+carrier_freq_phase_remainder;
    pref_s0=block_start_sample;
    pref_f=freq_offset;
    corr.run(in);

    std::vector<cd> dumps,dumps_e,dumps_l,dumps_ve,dumps_vl;
    std::vector<cd> dumps_data,dumps_data_e,dumps_data_l;
    std::vector<double> dumps_count;
    const bool have_data=corr.has_data();
    pt_mid.clear();
    auto crossing=[&](long long sample)
    {
        if((double)(sample-last_crossing)>min_delta)
        {
            //(its middle, for the pilot's phase: it ended the sample before)
            pt_mid.push_back(sample-samples_per_prn/2);
            dumps.push_back(running.p);
            dumps_e.push_back(running.e);
            dumps_l.push_back(running.l);
            dumps_ve.push_back(running.ve);
            dumps_vl.push_back(running.vl);
            dumps_count.push_back(running_count);
            if(have_data)
            {
                dumps_data.push_back(running.pd);
                dumps_data_e.push_back(running.ed);
                dumps_data_l.push_back(running.ld);
            }
            running=BlockCorrelator::Sums();
            running_count=0;
        }
        last_crossing=sample;
    };

    //a crossing right at the start of the block (like the Octave comparing
    //with the last phase of the previous block)
    if(have_last&&((ph0-last_end_mod)<(-L/2)))crossing(block_start_sample);
    for(const BlockCorrelator::Piece &pc:corr.pieces)
    {
        running.p+=pc.s.p;
        running.e+=pc.s.e;
        running.l+=pc.s.l;
        running.pd+=pc.s.pd;
        running.ed+=pc.s.ed;
        running.ld+=pc.s.ld;
        running.ve+=pc.s.ve;
        running.vl+=pc.s.vl;
        running_count+=pc.end-pc.start;
        //the next sample starts a new prn
        if(pc.end<n)crossing(block_start_sample+pc.end);
    }
    //(joint_l1c_pll: C/A's prompts over the same samples, with the same
    //carrier NCO: one correlation a millisecond off its code NCO, whose
    //phase and rate the C/A channel gave (set_joint_ca). Each pilot point
    //takes the biggest run of them inside one of C/A's bits, its bits being
    //20 of them and its bit boundary known from the C/A channel: a bit's
    //sign is decided from the run itself (a Costas loop's), so it's wiped
    //off before the pilot's PLL adds it)
    joint_ca_points.clear();
    joint_ca_seconds.clear();
    if((sig.signal==Signal::L1C)&&cfg.joint_l1c_pll&&ca_ref&&!ca_prn.empty()&&!pt_mid.empty()&&
       (block_start_sample>=ca_ref_sample)&&((double)(block_start_sample-ca_ref_sample)<=0.3*Fs)&&
       ((mode==Carrier::Pilot)||((mode==Carrier::Costas)&&pilot))&&joint_ca_wanted(pt_mid.size()))
    {
        const double d=(double)(block_start_sample-ca_ref_sample)/Fs;
        BlockCorrelator::Input ci;
        ci.x=a_org;
        ci.n=n;
        ci.carrier_step=f_per_sample;
        ci.carrier_phase0=carrier_freq_phase_remainder;
        ci.code_phase0=octave_mod(ca_ref_phase+ca_ref_rate*d,1023.0);
        ci.code_step=ca_ref_rate/Fs;
        //(only its prompts are used)
        ci.prompt_only=true;
        ca_corr.run(ci);
        struct Grp
        {
            int bit=-1000000;
            cd s=0;
            long long ns=0;
        };
        std::vector<Grp> g1(pt_mid.size()),g2(pt_mid.size());
        for(const BlockCorrelator::Piece &pc:ca_corr.pieces)
        {
            if(pc.s.p==cd(0,0))continue;//(blanked input)
            const long long smid=block_start_sample+(pc.start+pc.end)/2;
            size_t k=0;
            while((k+1<pt_mid.size())&&(pt_mid[k+1]<=smid))k++;
            if((k+1<pt_mid.size())&&(std::llabs(pt_mid[k+1]-smid)<std::llabs(smid-pt_mid[k])))k++;
            if(std::llabs(smid-pt_mid[k])>(long long)(samples_per_prn/2))continue;
            //(which of C/A's 1 ms dumps it is, from the code phase: sample
            //time would drift from the code's by the Doppler)
            const double ph=ca_ref_phase+ca_ref_rate*(double)(smid-ca_ref_sample)/Fs;
            const long long dumps=(long long)std::floor(ph/1023.0);
            const int bit=(int)((ca_ref_place+dumps)/20);
            Grp *g=nullptr;
            if((g1[k].bit==bit)||(g1[k].bit==-1000000))g=&g1[k];
            else if((g2[k].bit==bit)||(g2[k].bit==-1000000))g=&g2[k];
            else continue;
            g->bit=bit;
            g->s+=pc.s.p;
            g->ns+=pc.end-pc.start;
        }
        joint_ca_points.assign(pt_mid.size(),cd(0,0));
        joint_ca_seconds.assign(pt_mid.size(),0.0);
        for(size_t k=0;k<pt_mid.size();k++)
        {
            const Grp *g=(g2[k].ns>g1[k].ns)?&g2[k]:&g1[k];
            if(g->ns<=0)continue;
            //(the same scale as the pilot's points: the AGC's gain over the
            //samples the dump was summed over, so the C/N0s' ratio is the
            //amplitudes' ratio)
            const double nsum=((k<dumps_count.size())&&(dumps_count[k]>0))?dumps_count[k]:(double)samples_per_prn;
            joint_ca_points[k]=g->s*(agc.agc_val/nsum);
            joint_ca_seconds[k]=(double)g->ns/Fs;
        }
    }
    std::vector<cd> fast_points=corr.fast;
    cd early=corr.early_total,late=corr.late_total;
    have_last=true;
    last_end_mod=corr.last_code_phase;
    code_last=corr.last_code;
    code_last_data=corr.last_data_code;
    phase=phase+frequency*n/(Fs/1000);
    {
        double carrier_freq_phase=n*f_per_sample+carrier_freq_phase_remainder;
        carrier_freq_phase_remainder=octave_mod(carrier_freq_phase,1);
        nco_whole+=std::round(carrier_freq_phase-carrier_freq_phase_remainder);
    }
    const double block_freq=freq_offset;

    //(the transmission time at the start of this block, for predict_bit)
    block_start_tsv=next_block_tsv;
    next_block_tsv=NAN;

    //---- the rest is per prn and the same as Channel
    std::vector<cd> normalized(dumps.size());
    for(size_t k=0;k<normalized.size();k++)normalized[k]=dumps[k]/dumps_count[k];
    //prns whose samples were all blanked (RepeatFinder): exactly zero. The
    //loops coast over them (the AGC, the PLLs' discriminators and the C/N0
    //and lock checks leave them out) and the block's measurement isn't used
    int blank_prns=0;
    for(const cd &d:dumps)blank_prns+=(d==cd(0,0));
    agc.update(normalized);
    std::vector<cd> tracking_output=agc.signal_out;
    //(pll_fade_freeze, gal_data_pll: the gain each point had, to take it off again)
    if(cfg.pll_fade_freeze||cfg.gal_data_pll)
    {
        fz_gain.assign(normalized.size(),agc.agc_val);
        for(size_t k=0;k<normalized.size();k++)if(std::abs(normalized[k])>0)fz_gain[k]=std::abs(tracking_output[k])/std::abs(normalized[k]);
    }
    std::vector<cd> data_points(dumps_data.size());
    for(size_t k=0;k<data_points.size();k++)data_points[k]=agc.agc_val*dumps_data[k]/dumps_count[k];
    const long long first_index=prn_count;//running prn number of tracking_output[0]
    prn_count+=(long long)tracking_output.size();
    const bool pilot_before=pilot;//this block's points were tracked on the pilot
    const Carrier mode_before=mode;
    const bool gps=sig.nav==NavKind::LNAV;//(C/A: bit sync, Costas loop, the bits' PLL)

    double freq_step=0;
    const std::vector<cd> before=tracking_output;//to know how the carrier tracking turned each point
    bool pull_failed=false;
    std::vector<cd> nav_bits;//GPS bit PLL: each bit that ended, at the first point of the next
    units.clear();
    if(gps&&cfg.fine_acquisition)
    {
        //the bit timing first, from the points as they are (it doesn't need
        //the carrier phase)
        if(cfg.verbose)bit_sync.log=log;
        bit_sync.update(tracking_output);
    }
    switch(mode)
    {
    case Carrier::Acquire:
        if(gps)acquire_gps(tracking_output,block_approx_start_time_wrt_start_of_signal,freq_step,pull_failed);
        else acquire_galileo(tracking_output,first_index,block_approx_start_time_wrt_start_of_signal,freq_step,pull_failed);
        break;
    case Carrier::Hold:
        hold_gps(tracking_output,block_approx_start_time_wrt_start_of_signal,freq_step,pull_failed);
        break;
    case Carrier::BitPll:
        gps_bit_pll(tracking_output,nav_bits,block_approx_start_time_wrt_start_of_signal,freq_step);
        break;
    case Carrier::Pilot:
        galileo_pilot_pll(tracking_output,data_points,first_index,freq_step);
        break;
    case Carrier::Costas:
        if(pilot)
        {
            //(the Octave's pull in: CS25 found by differential detection)
            galileo_pilot_pll(tracking_output,data_points,first_index,freq_step);
            break;
        }
        if(!carrier_narrow&&(locked_blocks*(double)spc/Fs>=cfg.carrier_narrow_after_s))set_carrier_loops(true);
        carrier_tracker.update(tracking_output);
        if(n_fast)
        {
            for(cd &p:fast_points)p=agc.agc_val*p/(double)fast_len;
            carrier_tracker_fast_points.update(fast_points);
            carrier_tracker.frequency_offset=carrier_tracker_fast_points.frequency_offset;
        }
        freq_step=-(carrier_narrow?cfg.frequency_offset_gain_narrow:cfg.frequency_offset_gain)*carrier_tracker.frequency_offset;
        //the data points get the same carrier phase correction as the pilot
        for(size_t k=0;(k<data_points.size())&&(k<before.size());k++)
        {
            if(std::abs(before[k])>0)
            {
                cd r=tracking_output[k]/before[k];
                data_points[k]*=r/std::abs(r);
            }
        }
        break;
    }
    //the code loop waits while the carrier is being searched for, and while
    //waiting for a signal that went (carrier aiding keeps the code moving at
    //the right rate; on noise the code loop and the side peak check would
    //walk it off). With the prediction that's from when the PLL's recent
    //sums say it's going, before the loss is called (half a second on the
    //noise would take the code a few metres off). pll_fade_freeze: from the
    //pilot PLL's first sum that's the noise's (the side peak check had moved
    //the code half a chip on it before that, BOC's half cycle with it)
    const bool fading=aid_active&&((mode_before==Carrier::BitPll)||(mode_before==Carrier::Pilot))&&
                      (((pll_recent_n>=(int)pll_recent.size())&&!pll_recent_ok())||fz_now);
    const bool dll_on=(mode_before!=Carrier::Acquire)&&(mode_before!=Carrier::Hold)&&!(lost_at>=0)&&!fading;

    //(the Kalman filter's frequency rate)
    if(cfg.carrier_kf&&!pll_fast&&((mode==Carrier::BitPll)||(mode==Carrier::Pilot)))freq_step-=nco_rate*(double)spc/Fs;
    else nco_rate=0;
    freq_offset=freq_offset+freq_step;
    if(aid_active)
    {
        loop_freq+=freq_step;
        //tracking something that's moved away from the prediction: not the
        //satellite
        if(((mode==Carrier::BitPll)||(mode==Carrier::Pilot))&&(std::abs(loop_freq)>30))drop_lock(fmt("tracking %.0f Hz from the receiver's Doppler: not the satellite, searching again",loop_freq));
    }
    if(std::abs(freq_offset-(std::isfinite(limit_center)?limit_center:cfg.tuner_frequency_offset_for_carrier_aiding))>cfg.max_freq_offset_to_try_in_hz)
    {
        if(is_locked)drop_time();
        is_locked=false;
        ambi_resolved=false;
        st.lock_losses++;
        say(fmt("unlocked at %.3fs due to carrier offset too big",block_approx_start_time_wrt_start_of_signal+log_offset_s));
    }

    //---- code tracking: early minus late
    if(gps&&!cfg.fine_acquisition)
    {
        //(bit sync first: the DLL uses where the bits are)
        if(cfg.verbose)bit_sync.log=log;
        bit_sync.update(tracking_output);
    }
    double chip_tracking_error=0;
    const bool wiped=(cfg.dll_wipe||very_samples)&&!dumps.empty();
    if(!dll_on)
    {
    }
    else if(wiped)
    {
        //each prn's early and late turned like its prompt by the carrier
        //tracking and wiped of the data bit or CS25 chip, so they add up over
        //the block rather than partly cancelling where the sign changes. The
        //Galileo data (E1-B) adds the other half of the power
        const size_t K=dumps.size();
        std::vector<double> sgn(K,1.0);
        if(sig.nav==NavKind::LNAV)
        {
            //the sign of each bit (the prns of a bit summed). before bit
            //sync the block is taken as one bit (the Octave's way)
            if(bit_sync.synced())
            {
                size_t g0=0;
                for(size_t k=1;k<=K;k++)
                {
                    if((k<K)&&(bit_sync.prn_numbers[k]!=0))continue;
                    cd sum=0;
                    for(size_t j=g0;j<k;j++)sum+=tracking_output[j];
                    for(size_t j=g0;j<k;j++)sgn[j]=(sum.real()<0)?-1:1;
                    g0=k;
                }
            }
        }
        else
        {
            for(size_t k=0;k<K;k++)
            {
                if(pilot_before)sgn[k]=sec_w(first_index+(long long)k,cs_chip0);
                else sgn[k]=(tracking_output[k].real()<0)?-1:1;
            }
        }
        cd E=0,Lt=0,Pw=0,VE=0,VL=0;
        for(size_t k=0;k<K;k++)
        {
            cd r=1;
            if(std::abs(before[k])>0)
            {
                r=tracking_output[k]/before[k];
                if(std::abs(r)>0)r/=std::abs(r);
            }
            const double g=agc.agc_val/dumps_count[k];
            E+=r*(sgn[k]*g)*dumps_e[k];
            Lt+=r*(sgn[k]*g)*dumps_l[k];
            if(have_data&&(k<data_points.size()))
            {
                //(Galileo's E1-B is in phase with the composite carrier; B1C's
                //data is a quarter cycle round from its pilot, which the PLL
                //tracks: turned back, its early and late add to the pilot's)
                const cd q=sig.data_turn;
                double sd=((data_points[k]*q).real()<0)?-1:1;
                //(BeiDou: the symbol the decoded frames predict, where there is one)
                if(frames_predict()&&cfg.predict_bits&&pilot_before)
                {
                    const float p=frame_predicted(first_index+(long long)k);
                    if(p!=0)sd=p;
                }
                E+=r*q*(sd*g)*dumps_data_e[k];
                Lt+=r*q*(sd*g)*dumps_data_l[k];
            }
            if(very_samples)
            {
                Pw+=sgn[k]*tracking_output[k];
                VE+=r*(sgn[k]*g)*dumps_ve[k];
                VL+=r*(sgn[k]*g)*dumps_vl[k];
            }
        }
        const double norm=(double)K*(have_data?2:1);
        if(cfg.dll_wipe)chip_tracking_error=(std::abs(E)-std::abs(Lt))/norm;
        else
        {
            cd chip_tracking_early=early*(agc.agc_val/n);
            cd chip_tracking_late=late*(agc.agc_val/n);
            chip_tracking_error=(std::abs(chip_tracking_early)-std::abs(chip_tracking_late));
        }
        if(very_samples)
        {
            sp_p+=std::abs(Pw)/K;
            sp_pc+=Pw;
            sp_vec+=VE;
            sp_vlc+=VL;
            sp_ve+=std::abs(VE)/K;
            sp_vl+=std::abs(VL)/K;
            sp_blocks++;
        }
    }
    else
    {
        //the Octave's: early and late over the whole block
        cd chip_tracking_early=early*(agc.agc_val/n);
        cd chip_tracking_late=late*(agc.agc_val/n);
        chip_tracking_error=(std::abs(chip_tracking_early)-std::abs(chip_tracking_late));
    }
    //narrower once it's settled (carrier aiding takes out the dynamics)
    double dll_gain=cfg.chip_tracking_error_phase_gain;
    if(code_blocks*(double)spc/Fs>=cfg.dll_narrow_after_s)dll_gain*=cfg.dll_narrow_factor;
    phase=phase+chip_tracking_error*dll_gain/2;

    //---- BOC side peaks. BOC(1,1)'s correlation has side peaks half a chip
    //either side of the main one (half its size, so 6 dB down) and a narrow
    //early minus late can track one of them if it starts more than about a
    //quarter of a chip out. Very early and very late replicas half a chip
    //either side show it: on the main peak they're about half the prompt, on
    //a side peak one of them is on the main peak and about twice the prompt.
    //Then jump half a chip to it. Until a check has passed the measurements
    //aren't used
    //With weak signals the magnitudes of each block's sums are mostly noise,
    //which pushes the ratios towards 1, so with fine_acquisition (the
    //carrier phase locked from the start) the sums are added up coherently
    //over the window, made long enough for a prompt SNR of 100 (20 dB) by
    //the C/N0 (0.2 to 2 s)
    int sp_need=sp_window_blocks;
    if(cfg.fine_acquisition&&(st.cn0>0))sp_need=std::max(sp_need,(int)std::ceil(std::min(2.0,100.0/std::pow(10.0,st.cn0/10))*Fs/spc));
    if(dll_on&&very_samples&&(sp_blocks>=sp_need*(1+sp_extend)))
    {
        double re=sp_ve/std::max(sp_p,1e-12),rl=sp_vl/std::max(sp_p,1e-12);
        if(cfg.fine_acquisition)
        {
            re=std::abs(sp_vec)/std::max(std::abs(sp_pc),1e-12);
            rl=std::abs(sp_vlc)/std::max(std::abs(sp_pc),1e-12);
        }
        last_side_ratio=std::max(re,rl);
        const int dir=(re>rl)?1:-1;
        auto move=[&]()
        {
            phase+=dir*very_samples*chips_per_sample;
            st.side_peak_jumps++;
            code_verified=false;
            code_blocks=0;
            sp_suspect=0;
            char buf[128];
            snprintf(buf,sizeof(buf),"on a BOC side peak (very %s is %.1f times the prompt) at %.3fs: moved the code half a chip",(re>rl)?"early":"late",last_side_ratio,block_approx_start_time_wrt_start_of_signal+log_offset_s);
            say(buf);
        };
        bool done=true;
        //(only while the carrier is locked: a signal fading into noise looks
        //like anything, so then it's neither a side peak nor a pass)
        if(cfg.fine_acquisition&&!lock_ok)
        {
        }
        else if(!cfg.fine_acquisition)
        {
            if(last_side_ratio>cfg.side_peak_ratio)move();
            else code_verified=true;
        }
        else
        {
            //On the main peak the ratio is about 0.5, on a side peak 2. A
            //weak signal's window (up to 2 s) still has the noise to take a
            //main peak's over 1 or a side peak's under, and at 16-18 dB-Hz on
            //the simulator channels moved off the main peak and passed
            //checks on a side peak, giving measurements 146 m out (B1C) in up
            //to 5% of the epochs. So: under 0.8 passes, over 1.25 is a side
            //peak (at once from 30 dB-Hz, else when the next window says so
            //too, the same way, with the measurements held back meanwhile),
            //and in between the window is made longer, up to 4 times, before
            //the plain test
            const double lo=0.8*cfg.side_peak_ratio,hi=1.25*cfg.side_peak_ratio;
            if(last_side_ratio>hi)
            {
                if((st.cn0>=30)||(sp_suspect==dir))move();
                else
                {
                    sp_suspect=dir;
                    code_verified=false;
                }
            }
            else if(last_side_ratio<lo)
            {
                code_verified=true;
                sp_suspect=0;
            }
            else if(sp_extend<3)
            {
                sp_extend++;
                done=false;
            }
            else if(last_side_ratio>cfg.side_peak_ratio)
            {
                if((st.cn0>=30)||(sp_suspect==dir))move();
                else
                {
                    sp_suspect=dir;
                    code_verified=false;
                }
            }
            else
            {
                code_verified=true;
                sp_suspect=0;
            }
        }
        if(done)
        {
            sp_p=sp_ve=sp_vl=0;
            sp_pc=sp_vec=sp_vlc=0;
            sp_blocks=0;
            sp_extend=0;
        }
    }
    //(settling and the narrower code loop count from when it starts. Waiting
    //for a signal that went the code is where it was, so they carry on)
    if(dll_on)code_blocks++;
    else if(!(lost_at>=0)&&!fading)code_blocks=0;
    //(waiting for a lost signal the code loop is off and the code NCO follows
    //the prediction: the carrier loop walks about on the noise, up to 2 Hz,
    //which in 6 s would take the code 2 m from where the signal comes back)
    const double code_fo=((lost_at>=0)&&aid_active&&std::isfinite(coast_freq))?coast_freq:freq_offset;
    if(cfg.use_carrier_aiding)frequency=((cfg.tuner_frequency_offset_for_carrier_aiding-code_fo-code_lo_hz)/(1540*1000)+1023)*sig.carrier_aiding_factor;
    else frequency=frequency+chip_tracking_error*cfg.chip_tracking_error_freq_gain;

    bool unlocked_now=pull_failed;
    if(pull_failed)say(fmt("couldn't find the carrier after %.1f s: searching again",block_approx_start_time_wrt_start_of_signal-mode_start));
    if((mode_before==Carrier::Costas)&&(mode==Carrier::Costas))update_lock_test(tracking_output,unlocked_now);
    else if((mode==Carrier::BitPll)||(mode==Carrier::Pilot))
    {
        //the PLLs: the statistic is worked out (for show) but whether the
        //measurements are usable is from the phase errors of the last half
        //second, which tell a weak signal from none far better. A PLL that
        //loses its phase goes back to finding the carrier, and the channel
        //unlocks if that fails
        bool not_used=false;
        if(!units.empty())update_lock_test(units,not_used);
        lock_ok=pll_recent_ok();
        //(waiting for the signal it has to be clearly back: on the noise a
        //half second with no more bad sums than a locked weak signal has
        //turns up now and then. A strong signal comes back with hardly any,
        //a weak one also needs the lock statistic, which is about 0 on the
        //noise and 0.67 for 20 ms sums at 20 dB-Hz)
        if(lock_ok&&coasting&&aid_active)
        {
            if(good_cn0>=30)lock_ok=pll_recent_count<=0.1*pll_recent_n;
            else lock_ok=std::isfinite(st.lock_stat)&&(st.lock_stat>=0.5);
        }
        //(what the loops had on top of the prediction while locked: when the
        //signal goes they've walked off on the noise by the time that's seen)
        if(lock_ok&&aid_active&&(lost_at<0))
        {
            good_loop_freq=good_loop_freq_set?good_loop_freq+0.05*(loop_freq-good_loop_freq):loop_freq;
            good_loop_freq_set=true;
        }
        if(lock_ok&&(lost_at<0)&&std::isfinite(st.cn0)&&(st.cn0>0))good_cn0=st.cn0;
        //waiting for a signal that went (following the prediction): back,
        //or gone for too long
        if(lost_at>=0)
        {
            if(lock_ok)
            {
                lost_at=-1;
                if(coasting)
                {
                    //back: the lock checks without the noise of the wait,
                    //and a strong signal's C/N0 from it alone (a second of
                    //noise then signal reads as nothing; the points' estimate
                    //is good from 30 dB-Hz with a few of them. A weak one
                    //may not have gone at all, and needs its whole second)
                    coasting=false;
                    //(and the bits from the wait were noise's, unless a
                    //subframe from it has said its half: it was there)
                    if(gps_inverted<0)forget_half(block_approx_start_time_wrt_start_of_signal);
                    if(good_cn0>=30)
                    {
                        recent_points.clear();
                        recent_units.clear();
                    }
                    pll_keep_recent(unit_s);
                }
            }
            else if(block_approx_start_time_wrt_start_of_signal-lost_at>(aid_active?cfg.aided_coast_s:3.0))
            {
                drop_lock(fmt("the signal has been gone for %.0f s: searching again",block_approx_start_time_wrt_start_of_signal-lost_at));
                unlocked_now=true;
            }
        }
    }
    else lock_ok=false;
    if(sig.nav==NavKind::LNAV)
    {
        if(cfg.verbose)nav_decoder.log=log;
        bool processed_block_contains_start_of_subframe=false;
        for(size_t yy=0;yy<bit_sync.prn_numbers.size();yy++)
        {
            if(bit_sync.prn_numbers[yy]==0)
            {
                if(cfg.fine_acquisition)
                {
                    //the bit PLL's bits (none until it's running). Bits that
                    //don't follow on from the last (the PLL lost the phase,
                    //the lock was lost) start the decoder again: with the
                    //bits either side of the gap side by side an old TLM and
                    //HOW could pass with new words and give a time seconds out
                    if((yy>=nav_bits.size())||std::isnan(nav_bits[yy].real()))continue;
                    const long long bit_prn=first_index+(long long)yy;
                    if((last_bit_prn>=0)&&(bit_prn-last_bit_prn!=20))nav_decoder.gap();
                    last_bit_prn=bit_prn;
                    nav_decoder.update(nav_bits[yy]);
                }
                else nav_decoder.update(bit_sync.bit_points[yy]);
                //a subframe that doesn't follow on from the channel's time: a
                //word starting with the preamble a word or more before a
                //subframe's (the words from there on all pass their parity),
                //which happens on every satellite sending the same almanac
                //page at once. Its "HOW" is the real TLM, so its time is
                //Thursday evening, hours out. The channel's own time stands
                //unless the next subframe agrees with this one
                bool follows=true;
                if((nav_decoder.subframe_bad_word_count<10)&&ambi_resolved)
                {
                    //(at the end of the block, as below)
                    const double was=sv_tx_int_tow_counter+(phase/1023)/sig.prns_per_second;
                    const double now_t=nav_decoder.tow+((octave_mod(phase,sig.prn_len)+1023*(bit_sync.prn_numbers.back()+1+nco_prn_ahead()))/1023)/sig.prns_per_second;
                    double d=now_t-was;
                    if(d>302400)d-=604800;
                    else if(d<-302400)d+=604800;
                    //(a subframe that follows on agrees to microseconds: one
                    //a millisecond out, a whole code period, is held too. At
                    //1e-3, as it was, one exactly 1 ms out went either way by
                    //rounding: on the mini PC G22's and J07's subframe 1 was
                    //taken, their pseudoranges were 300 km out for the 12 s
                    //the next two subframes took to put it back)
                    if(std::abs(d)>0.5e-3)
                    {
                        if(std::isfinite(tow_shift_pending)&&(std::abs(d-tow_shift_pending)<0.5e-3))
                        {
                            say(fmt("its time is %.3f s from what it was (two subframes agree): taking it",d));
                            tow_shift_pending=NAN;
                        }
                        else
                        {
                            if(time_from_rx)say(fmt("its own time is %.3f s from the receiver's: waiting for the next subframe",d));
                            else if(cfg.verbose)say(fmt("a subframe %.3f s from the channel's time: not taken unless the next agrees",d));
                            tow_shift_pending=d;
                            follows=false;
                            subframes_rejected++;
                        }
                    }
                    else tow_shift_pending=NAN;
                }
                //the TOW is only taken when word 10 is good too: if a bit was
                //lost or gained in the subframe the TLM and HOW can look fine
                //but the subframe end isn't where it seems
                if(follows&&(nav_decoder.subframe_bad_word_count<10)&&nav_decoder.word_ok[9])
                {
                    time_from_rx=false;
                    sv_tx_int_tow_counter=nav_decoder.tow;
                    processed_block_contains_start_of_subframe=true;
                    tows.push_back(nav_decoder.tow);
                    st.subframes++;
                    //(each subframe, every 6 s a satellite: the Octave's line, now
                    //only with --verbose)
                    if(cfg.verbose)
                    {
                        char buf[128];
                        snprintf(buf,sizeof(buf),"subframe ID=%d TOW %s gps found at %.3fs",nav_decoder.subframe_id,gps_tow_to_str(nav_decoder.tow).c_str(),block_approx_start_time_wrt_start_of_signal+log_offset_s);
                        say(buf);
                    }
                }
                if(follows&&(nav_decoder.subframe_bad_word_count<10))
                {
                    //the polarity of the bits fixes the half cycle of the carrier
                    //phase. if it changed there was a half cycle slip
                    int inv=nav_decoder.inverted?1:0;
                    //(ca_half_reset: word 10's, the polarity at its end. A
                    //slip after the HOW leaves the HOW's half a cycle out)
                    if(cfg.ca_half_reset&&(nav_decoder.end_inverted>=0))inv=nav_decoder.end_inverted;
                    //(on its L1C pilot's phase the bits come out inverted, as
                    //the carrier's convention has them, fill_observables: the
                    //other way up, it isn't its satellite's pilot. A subframe
                    //that started before it went on the pilot's can be half
                    //one way up and half the other: its polarity isn't taken)
                    const bool straddles=pref_block&&(block_approx_start_time_wrt_start_of_signal-pref_on_t<6.5);
                    if(pref_block&&!straddles&&(inv==0))
                    {
                        st.pilot_polarity_errors++;
                        say("its bits came out the other way up from what its L1C pilot's phase puts them");
                    }
                    if(straddles)inv=gps_inverted;
                    //(ca_half_reset: nor one that started before the phase was
                    //taken again, forget_half: its TLM and HOW say the old half.
                    //A half not known isn't taken from the HOW alone)
                    else if(cfg.ca_half_reset&&((block_approx_start_time_wrt_start_of_signal-half_from<6.5)||
                                                ((gps_inverted<0)&&(nav_decoder.end_inverted<0))))inv=gps_inverted;
                    //(ca_half_bits: the same window, or the HOW from before
                    //would put back the half the bits put right)
                    else if((cfg.ca_half_bits>0)&&(block_approx_start_time_wrt_start_of_signal-half_from<6.5))inv=gps_inverted;
                    //(one all from after says it: the bits' half isn't
                    //taken back by a bit now)
                    else hb_prov=false;
                    if((gps_inverted>=0)&&(inv!=gps_inverted)&&(cfg.ca_half_bits>0)&&cfg.verbose)say("its subframe came out the other way up from its half cycle: a new carrier arc");
                    if((gps_inverted>=0)&&(inv!=gps_inverted))lock_id++;
                    //(ca_half_reset: the predicted bits' wipe to the half the
                    //subframe's end says, as ca_half_bits's vote has them
                    //(wipe_pol 1 for inverted). Left on the old one, the
                    //predicted bits from the next TLM pulled the loop back to
                    //it, half a cycle from the half just taken: on the
                    //review's flips (t_boundary mode 2) the new arc came out
                    //half a cycle out, flagged known, for 12 s, until a
                    //subframe all from after said it again)
                    if(cfg.ca_half_reset&&!pref_block&&(wipe_pol!=0)&&(inv>=0)&&(inv!=gps_inverted))wipe_pol=(inv==1)?1:-1;
                    gps_inverted=inv;
                    if(cfg.predict_bits)lnav_predict.add_subframe(nav_decoder.subframe,nav_decoder.word_ok);
                    if(on_gps_subframe)on_gps_subframe(nav_decoder.subframe,nav_decoder.word_ok);
                }
            }
        }

        const double plen=sig.prn_len;
        if(processed_block_contains_start_of_subframe)
        {
            //each tracking output is the dump of a prn that has already
            //finished so prn_numbers(end) is the number of the last finished
            //prn and the nco is now in the one after it, hence the +1 (or
            //the one after that, if the next has finished on the block's last
            //sample and isn't dumped yet: nco_prn_ahead)
            phase=octave_mod(phase,plen)+1023*(bit_sync.prn_numbers.back()+1+nco_prn_ahead());
            ambi_resolved=true;
        }
        else
        {
            if(phase>=(50*20*plen))sv_tx_int_tow_counter=sv_tx_int_tow_counter+1;
            phase=octave_mod(phase,50*20*plen);
        }

        //(a satellite too weak to read its time can have the receiver's)
        if(!ambi_resolved&&is_locked&&((mode==Carrier::BitPll)||(mode==Carrier::Hold)))use_time_hint(block_start_sample+spc);
        if(ambi_resolved&&!unlocked_now&&is_locked)
        {
            const double prns_per_second=sig.prns_per_second;
            Measurement meas;
            meas.tsv=sv_tx_int_tow_counter+((phase/1023)/prns_per_second);
            meas.ftsv=octave_mod(((phase)/1023)/prns_per_second,1);
            next_block_tsv=meas.tsv;
            meas.sample=block_start_sample+spc;
            fill_observables(meas,block_freq,meas.sample);
            meas.usable=code_verified&&lock_ok&&(code_blocks*(double)spc/Fs>=cfg.settle_s)&&(blank_prns==0)&&
                        (!cfg.fine_acquisition||fl_verified);
            measurements.push_back(meas);
            st.tsv=meas.tsv;
        }
    }
    else
    {
        galileo_after_tracking(tracking_output,data_points,first_index,unlocked_now);
        //(restart_predicted: a time from a page or frame that ended in the
        //block the lock dropped in isn't one)
        if(!is_locked)drop_time();
        if(forget_rough)
        {
            forget_rough=false;
            if(rough_time&&time_from_rx)
            {
                gal_anchored=false;
                time_from_rx=false;
            }
            rough_time=false;
        }
        if(!gal_anchored&&is_locked&&pilot)use_time_hint(block_start_sample+spc);
        if(gal_anchored&&!unlocked_now&&is_locked)
        {
            const double prns_per_second=sig.prns_per_second;
            Measurement meas;
            meas.tsv=gal_seconds+phase/(prn_len*prns_per_second);
            meas.ftsv=octave_mod(meas.tsv,1);
            meas.sample=block_start_sample+spc;
            fill_observables(meas,block_freq,meas.sample);
            meas.usable=code_verified&&lock_ok&&(code_blocks*(double)spc/Fs>=cfg.settle_s)&&(blank_prns==0);
            meas.rough_gen=rough_time?rough_gen:-1;
            measurements.push_back(meas);
            st.tsv=meas.tsv;
        }
    }
    if(unlocked_now&&is_locked)
    {
        say(fmt("unlocked at %.3fs",block_approx_start_time_wrt_start_of_signal+log_offset_s));
        drop_time();
        is_locked=false;
        ambi_resolved=false;
        st.lock_losses++;
    }
    if(is_locked)last_locked=block_start_sample+spc;
    else
    {
        //a lock that lasted not much longer than the lock test takes to fail
        //counts as a failed one. after 3 in a row wait half a second a
        //failure (up to 5s) between searches
        //(as does finding no carrier)
        if(pull_failed||(locked_blocks*(double)spc/Fs<cfg.lock_window_s+cfg.lock_fail_s+1.0))failed_locks++;
        else failed_locks=0;
        if(failed_locks>=3)next_search_sample=block_start_sample+spc+(long long)(std::min(failed_locks*0.5,5.0)*Fs);
    }
    if(!is_locked)st.tsv=NAN;

    //status and logs
    locked_blocks=is_locked?locked_blocks+1:0;
    st.locked=is_locked;
    st.freq_offset=freq_offset;
    st.pilot=pilot;
    st.code_ok=is_locked&&code_verified;
    st.side_ratio=last_side_ratio;
    st.aided=aid_active;
    st.pll_ok=((mode==Carrier::BitPll)||(mode==Carrier::Pilot))&&pll_recent_ok();
    st.pll_bandwidth=((mode==Carrier::BitPll)||(mode==Carrier::Pilot))?((cfg.carrier_kf&&!pll_fast)?kf.bandwidth():std::max(cfg.pll_bandwidth_hz,cfg.pll_fast_bandwidth_hz)):NAN;
    st.time_from_rx=time_from_rx&&has_time();
    st.doppler=cfg.tuner_frequency_offset_for_carrier_aiding-freq_offset;
    st.agc=agc.agc_val;
    st.seconds_locked=locked_blocks*(double)spc/Fs;
    update_cn0(before,units,unit_s);
    switch(mode)
    {
    case Carrier::Acquire:st.carrier="search";break;
    case Carrier::Hold:st.carrier="hold";break;
    case Carrier::BitPll:st.carrier="bits";break;
    case Carrier::Pilot:st.carrier="pilot";break;
    case Carrier::Costas:st.carrier=pilot?"pilot":"costas";break;
    }
    if(keep_history)
    {
        logs.time.push_back((double)(block_start_sample+spc-first_sample)/Fs);
        logs.agc.push_back(agc.agc_val);
        logs.freq_offset.push_back(freq_offset);
        logs.chip_tracking_error.push_back(chip_tracking_error);
        logs.carrier_phase_error_signal.push_back(carrier_tracker.carrier_phase_error_signal);
        logs.prn_frequency.push_back(frequency);
        prn_points.insert(prn_points.end(),tracking_output.begin(),tracking_output.end());
    }
}


void FastChannel::galileo_after_tracking(std::vector<cd> &points,std::vector<cd> &data,long long first_index,bool &unlocked_now)
{
    const double plen=prn_len;
    const double per_second=plen*sig.prns_per_second;
    for(size_t k=0;k<points.size();k++)
    {
        const long long idx=first_index+(long long)k;
        if((sig.signal==Signal::E1)&&!pilot&&!unlocked_now&&(coherent_points>0)&&!cfg.fine_acquisition)
        {
            //find CS25 with differential detection: the sign of
            //Re(p[k]*conj(p[k-1])) is CS25[k]*CS25[k-1] whatever the carrier
            //phase, so this works before the phase is locked (weak signals)
            const size_t N=76;
            cs_hist.push_back({idx,points[k]});
            if(cs_hist.size()>N)cs_hist.erase(cs_hist.begin());
            if((cs_hist.size()==N)&&(cs_hist.back().first-cs_hist.front().first==(long long)N-1))
            {
                int d[N];
                for(size_t j=1;j<N;j++)d[j]=((cs_hist[j].second*std::conj(cs_hist[j-1].second)).real()>=0)?1:-1;
                for(int c0=0;c0<25;c0++)
                {
                    int match=0;
                    for(size_t j=1;j<N;j++)
                    {
                        long long i1=cs_hist[j].first,i0=i1-1;
                        int want=(int)(CS25_SIGN[(((i1-c0)%25)+25)%25]*CS25_SIGN[(((i0-c0)%25)+25)%25]);
                        match+=(d[j]==want);
                    }
                    if(match<(int)(0.9*(N-1)))continue;
                    //the carrier phase from the last few points with CS25
                    //wiped off. The signal is (E1-B*data-E1-C*CS25)/sqrt(2)
                    //so the pilot is -CS25 at the composite carrier's phase
                    cd sum=0;
                    for(size_t j=N-10;j<N;j++)sum+=cs_hist[j].second*(-CS25_SIGN[(((cs_hist[j].first-c0)%25)+25)%25]);
                    cs_chip0=c0;
                    pll_phase=carrier_tracker.phase_offset+std::arg(sum)/(2*PI);
                    pll_acc=0;
                    pll_n=0;
                    pll_warmup=sig.prns_per_second/2;
                    pll_prev=0;
                    std::fill(pilot_neg.begin(),pilot_neg.end(),0);
                    pilot_neg_count=0;
                    pilot_neg_pos=0;
                    pilot=true;
                    lock_id++;
                    //the lock test starts again: the points so far were from
                    //the Costas loop, which is much noisier with weak signals
                    reset_lock_test(1.0/sig.prns_per_second);
                    if(cfg.verbose)say("CS25 found, tracking the pilot with a PLL");
                    break;
                }
            }
        }
        if((sig.nav==NavKind::INAV)&&(k<data.size()))inav.add_symbol((float)(data[k]*sig.data_turn).real(),idx);
        //BeiDou: B1C's data symbols, a prn each, by where they are in the
        //18 s frame (which starts with the pilot's secondary code). With the
        //pilot's PLL the data is a quarter cycle round from it
        if(((sig.nav==NavKind::BCNAV1)||(sig.nav==NavKind::CNAV2))&&pilot&&(k<data.size()))
        {
            const long long L=sec_len;
            const long long rel=idx-cs_chip0;
            const long long frame=(rel>=0)?rel/L:-((-rel+L-1)/L);
            const float soft=(float)(data[k]*sig.data_turn).real();
            if(sig.nav==NavKind::CNAV2)cnav2.add(frame,(int)(rel-frame*L),soft);
            else bcnav.add(frame,(int)(rel-frame*L),soft);
        }
    }

    //pages. the TOW in word types 0, 5 and 6 is the GST at the start of the
    //page, which gives the transmission time of the prns
    for(const GalileoInavDecoder::Page &pg:new_pages)
    {
        int tow=-1,wn=0,t=0;
        if(pg.word.type==0)
        {
            if(galileo_parse_wt0(pg.word,wn,t))tow=t;
        }
        else if(pg.word.type==5)
        {
            GalileoIono io;
            double b1,b2;
            int hs;
            if(galileo_parse_wt5(pg.word,io,b1,b2,hs,wn,t))tow=t;
        }
        else if(pg.word.type==6)
        {
            GalileoUtc u;
            if(galileo_parse_wt6(pg.word,u,t))tow=t;
        }
        bool take=(tow>=0)&&(tow<604800);
        if(take&&gal_anchored)
        {
            const double was=gal_seconds+phase/per_second;
            const double now_t=tow+(octave_mod(phase,plen)+plen*(double)(prn_count+nco_prn_ahead()-pg.even_start_index))/per_second;
            double d=now_t-was;
            if(d>302400)d-=604800;
            else if(d<-302400)d+=604800;
            //(a page a whole prn (4 ms) from the time it had, and nothing
            //else: the page's prn count against the nco's phase taken at a
            //prn's edge. Taken only if the next one, within 30 s, says the
            //same; the receiver's time too (its CS25 check can't leave it a
            //prn out). Until 2 December taken at once: live, a Galileo
            //satellite's pseudoranges 4 ms (1199 km) out for 2 to 8 s, until
            //the next page with a time, about once in 2 hours of a receiver's)
            const double T=plen/per_second;
            if((std::abs(d)>0.5*T)&&(std::abs(std::abs(d)-T)<1e-6))
            {
                if(std::isfinite(tow_shift_pending)&&(std::abs(d-tow_shift_pending)<1e-6)&&
                   (pg.even_start_index-gal_shift_index<=(long long)(30*sig.prns_per_second)))
                {
                    say(fmt("its pages say its time is %+.0f ms from what it was (two agree): taking it",d*1e3));
                    tow_shift_pending=NAN;
                }
                else
                {
                    //(said: rare, about once in 2 hours of a receiver's)
                    say(fmt("a page %+.0f ms from the channel's time (a prn): waiting for the next",d*1e3));
                    tow_shift_pending=d;
                    gal_shift_index=pg.even_start_index;
                    take=false;
                }
            }
            else
            {
                tow_shift_pending=NAN;
                //its own time now: it should be what the receiver said
                if(time_from_rx&&(std::abs(d)>1e-3))say(fmt("its own time is %.3f s from the receiver's",d));
            }
        }
        if(take)
        {
            time_from_rx=false;
            //the nco is in the prn after the last one dumped (prn_count-1),
            //or the one after that (nco_prn_ahead)
            phase=octave_mod(phase,plen)+plen*(double)(prn_count+nco_prn_ahead()-pg.even_start_index);
            gal_seconds=tow;
            gal_anchor_index=pg.even_start_index;
            gal_anchor_tow=tow;
            gal_anchored=true;
        }
        double page_gst=-1;
        if(gal_anchored)
        {
            page_gst=gal_anchor_tow+(double)(pg.even_start_index-gal_anchor_index)/sig.prns_per_second;
            if(page_gst>=604800)page_gst-=604800;
        }
        if(on_galileo_page)on_galileo_page(pg.word,page_gst);
    }
    new_pages.clear();
    //BeiDou: its own time from a B-CNAV1 frame (taken if the channel had none,
    //or it follows on from what it had; a different time only when the next
    //frame agrees, as GPS subframes)
    if(bds_anchor_pending)
    {
        bds_anchor_pending=false;
        const double tow=bds_anchor_tow;
        const double now_t=tow+(octave_mod(phase,plen)+plen*(double)(prn_count+nco_prn_ahead()-bds_anchor_idx))/per_second;
        bool take=true;
        if(gal_anchored)
        {
            double d=now_t-(gal_seconds+phase/per_second);
            if(d>302400)d-=604800;
            else if(d<-302400)d+=604800;
            if((std::abs(d)>1e-3)&&rough_time)
            {
                //(a time from the rough time is worth less than a frame that
                //decoded: taken at once)
                say(fmt("its own time (its frames) is %.3f s from the rough time's: taking it",d));
                tow_shift_pending=NAN;
            }
            else if(std::abs(d)>1e-3)
            {
                if(std::isfinite(tow_shift_pending)&&(std::abs(d-tow_shift_pending)<1e-3))
                {
                    say(fmt("its time is %.3f s from what it was (two frames agree): taking it",d));
                    tow_shift_pending=NAN;
                }
                else
                {
                    //(said twice: GPS III's stand-in CNAV-2 frames, whose time
                    //doesn't move on, disagree every frame)
                    if((frame_off_said<2)||cfg.verbose)
                        say(fmt(time_from_rx?"its own time (its frames) is %.3f s from the receiver's: waiting for the next frame":"a frame %.3f s from the channel's time: waiting for the next",d)+
                            ((!cfg.verbose&&(frame_off_said==1))?" (not said again)":""));
                    frame_off_said++;
                    tow_shift_pending=d;
                    take=false;
                }
            }
            else
            {
                tow_shift_pending=NAN;
                if(time_from_rx&&cfg.verbose)say("its own time (its frames) agrees with the receiver's");
            }
        }
        if(take)
        {
            time_from_rx=false;
            rough_time=false;
            phase=octave_mod(phase,plen)+plen*(double)(prn_count+nco_prn_ahead()-bds_anchor_idx);
            gal_seconds=tow;
            gal_anchor_index=bds_anchor_idx;
            gal_anchor_tow=tow;
            gal_anchored=true;
        }
    }
    if(gal_anchored)
    {
        while(phase>=per_second)
        {
            phase-=per_second;
            gal_seconds+=1;
        }
        if(gal_seconds>=604800)gal_seconds-=604800;
    }
}

void FastChannel::galileo_pilot_pll(std::vector<cd> &points,std::vector<cd> &data,long long first_index,double &freq_step)
{
    //second order PLL on the coherent sum of coherent_points wiped pilot
    //points with an atan2 discriminator. the proportional path moves the
    //phase, the integral path the carrier NCO frequency
    //it starts with a 4 ms, 15 Hz loop and an FLL for half a second to pull
    //in what's left of the frequency error from the Costas loop (not after
    //the CS25 and frequency search, which leaves a fraction of a Hz)
    const double zeta=0.7071;
    bool lost=false;
    //(the frequency corrections made in this block turn the rest of its
    //points until the NCO has them, as in gps_bit_pll)
    double ramp=0;
    const double Tp=1.0/sig.prns_per_second;
    //waiting for the signal (following the prediction): no new sum length,
    //and the Kalman filter's gains are for the signal as it was (see
    //coasting)
    const bool waiting=coasting&&aid_active;
    const double cn0_kf=(waiting&&std::isfinite(good_cn0))?good_cn0:st.cn0;
    const bool dd_pll=cfg.gal_data_pll&&(sig.nav==NavKind::INAV)&&cfg.fine_acquisition&&!waiting;
    //(ChannelSettings::joint_l1c_pll, joint_bds_pll: the data's and C/A's
    //prompts summed apart, only for the loop's discriminator, as E1-B's)
    const bool joint_ca=(sig.signal==Signal::L1C)&&cfg.joint_l1c_pll&&ca_ref;
    const bool joint_data=joint_ca||((sig.signal==Signal::B1C)&&cfg.joint_bds_pll);
    for(size_t k=0;k<points.size();k++)
    {
        if(cfg.fine_acquisition)pll_phase+=ramp*Tp;
        const bool warm=pll_warmup>0;
        if(cfg.fine_acquisition&&!warm&&(pll_n==0)&&!waiting&&pll_choose_fast((double)spc*(double)m/cfg.Fs))
        {
            pll_keep_recent((pll_fast?1:coherent_points)/(double)sig.prns_per_second);
            //(back from the fixed loop: the Kalman filter starts again
            //from where it's got the carrier)
            if(cfg.carrier_kf&&!pll_fast)kf_start(0.02,0.5);
        }
        const bool fast=cfg.fine_acquisition&&pll_fast;
        const int ncoh=warm?1:(fast?1:coherent_points);
        const double T=ncoh/(double)sig.prns_per_second;
        const double Bn=warm?15.0:(cfg.fine_acquisition?std::min(fast?std::max(cfg.pll_bandwidth_hz,cfg.pll_fast_bandwidth_hz):(aid_active?cfg.aided_bandwidth_hz:cfg.pll_bandwidth_hz),0.3/T):std::min(10.0,0.2/T));
        const double wn=Bn*8*zeta/(4*zeta*zeta+1);
        const double Kp=2*zeta*wn*T,Ki=(wn*T)*(wn*T);
        const long long idx=first_index+(long long)k;
        const double w=sec_w(idx,cs_chip0);
        const cd rot=std::polar(1.0,-2*PI*pll_phase);
        const cd z=points[k]*w*rot;
        if(k<data.size())data[k]*=rot;
        points[k]=z*w;//with CS25 left on, as the Costas loop gives
        //BeiDou: a data symbol the decoded frames predict is wiped off and
        //the data added to the pilot coherently (a quarter cycle round from
        //it; weighted by their amplitudes, a quarter and 29/44 of the power,
        //for the most signal over the noise: 1.4 dB more than the pilot alone)
        //(after the PLL's turn the data is -j A_d D, and the prediction is D:
        //times j D it's A_d, in line with the pilot's A_p)
        cd zp=z;
        float sd=0;
        if(frames_predict()&&cfg.predict_bits&&(k<data.size()))sd=frame_predicted(idx);
        if(sd!=0)zp+=sig.data_weight*(double)sd*sig.data_turn*data[k];
        if(warm)
        {
            //FLL: the turn from the last point
            if(std::abs(pll_prev)>0)freq_step-=0.1*std::arg(z*std::conj(pll_prev))/(2*PI*T);
            pll_prev=z;
            pll_warmup--;
        }
        //(pll_fade_freeze: the sum as it came, before the AGC, which brings
        //the noise up to the signal's level in a tenth of a second. Each
        //point by its own gain: the data's is the block's)
        if(cfg.pll_fade_freeze)
        {
            if(pll_n==0)fz_acc=0;
            fz_acc+=z/((k<fz_gain.size())?fz_gain[k]:agc.agc_val)+(zp-z)/agc.agc_val;
        }
        //(ChannelSettings::gal_data_pll) Galileo's E1-B, whose symbols aren't
        //predicted, each the way up it is (a Costas loop's): summed apart, as
        //on the noise it adds up to the loop's own phase, and only for the
        //loop, not the lock test, C/N0 or the freeze
        if(cfg.gal_data_pll&&(pll_n==0))pll_dacc=0;
        if(dd_pll&&(k<data.size()))
        {
            const cd d=sig.data_turn*data[k];
            pll_dacc+=(d.real()<0)?-d:d;
            dd_pts[(dd_pts_n++)%32]=z/((k<fz_gain.size())?fz_gain[k]:agc.agc_val);
        }
        //(joint_l1c_pll, joint_bds_pll) the data prompts whose frames haven't
        //been decoded, and C/A's, their signs the prompts' own and their
        //weights by their C/N0s: summed apart, so on the noise (a wrong sign)
        //they can't fake the lock test or the C/N0, and only while the loop's
        //locked. The data's amplitude over the pilot's is data_weight, its
        //symbol's Es/N0 the pilot's C/N0 times that squared over 10 ms
        //(the prompt's own length); a symbol's sign is right erf(sqrt(Es/N0))
        //of the time, so its weight's that. C/A's is (T/10 ms) of it (a
        //shorter run of its 1 ms prompts), its amplitude over the pilot's
        //sqrt of their C/N0s' ratio, and a quarter cycle round: the weight is
        //the same, and at most 0.9 of the pilot between them so the pilot
        //keeps the half cycle
        if(joint_data&&(pll_n==0))pll_jacc=0;
        if(joint_data&&!warm&&lock_ok&&!pll_resnap&&!fz_now&&std::isfinite(cn0_kf)&&(cn0_kf>=25))
        {
            //(the fade gate's amplitude ring: this point before the AGC, as
            //gal_data_pll's)
            dd_pts[(dd_pts_n++)%32]=z/agc.agc_val;
            double wd=0,wc=0;
            cd ca=0;
            if((sd==0)&&(k<data.size())&&(sig.data_weight>0))
            {
                const double p=sig.data_weight*sig.data_weight;
                const double c=std::erf(std::sqrt(std::pow(10.0,cn0_kf/10.0)*Tp*p));
                wd=sig.data_weight*std::min(1.0,c);
            }
            if(joint_ca&&(k<joint_ca_points.size())&&(joint_ca_seconds[k]>0)&&(ca_ref_cn0>0))
            {
                const double tc=joint_ca_seconds[k];
                const double w=std::sqrt(std::pow(10.0,(ca_ref_cn0-cn0_kf)/10.0))*(tc/Tp)*
                               std::min(1.0,std::erf(std::sqrt(std::pow(10.0,ca_ref_cn0/10.0)*tc)));
                //(the quarter cycle: IS-GPS-800J 3.2.1.6.1's L1C in phase
                //with P(Y), C/A in quadrature, as fill_observables' +0.25)
                ca=joint_ca_points[k]*rot*cd(0,1);
                wc=w;
            }
            if(wd+wc>0.9)
            {
                const double f=0.9/(wd+wc);
                wd*=f;
                wc*=f;
            }
            if(wd>0)
            {
                const double sign=((data[k]*sig.data_turn).real()<0)?-1:1;
                pll_jacc+=wd*sign*sig.data_turn*data[k];
            }
            if(wc>0)
            {
                const double sign=(ca.real()<0)?-1:1;
                pll_jacc+=wc*sign*ca;
            }
        }
        pll_acc+=zp;
        if((++pll_n>=ncoh)&&(pll_acc==cd(0,0)))pll_n=0;//(blanked input: nothing to go on)
        else if(pll_n>=ncoh)
        {
            //(joint_l1c_pll, joint_bds_pll) the fade gate, as gal_data_pll's
            //own-amplitude gate: a sum under 0.6 of the pilot's locked
            //amplitude (a sudden fade: a body, a tree, 8 dB down at once) is
            //the data's and C/A's signs from the noise, so they're left out
            //of this sum and the pilot's alone moves the loop. The amplitude
            //is learnt over 0.5 s of locked sums; a whole second of weak ones
            //learns it again (the signal, weaker now), as B5's)
            if(joint_data&&!warm&&lock_ok&&!pll_resnap&&!fz_now&&std::isfinite(cn0_kf))
            {
                const int jg=(int)std::min<long long>(dd_pts_n,std::min(32,std::max(ncoh,(int)std::lround(0.02*sig.prns_per_second))));
                if(jg>0)
                {
                    cd s=0;
                    for(int i=1;i<=jg;i++)s+=dd_pts[(dd_pts_n-i)%32];
                    const double a=std::abs(s)/jg;
                    const double q=((dd_t>=0.5)&&(dd_amp>0))?a/dd_amp:0;
                    if(q>=0.6)dd_weak_t=0;
                    else if(dd_t>=0.5)dd_weak_t+=T;
                    if((dd_t<0.5)||(q>=0.6))
                    {
                        dd_amp=(dd_t>0)?dd_amp+std::min(1.0,T/0.5)*(a-dd_amp):a;
                        dd_t+=T;
                    }
                    else if(dd_weak_t>=1)dd_t=dd_weak_t=0;
                    if((dd_t>=0.5)&&(q<0.6))pll_jacc=0;
                }
            }
            double e=std::arg(pll_acc+pll_jacc)/(2*PI);
            //(gal_data_pll) the loop's turn with E1-B in, weighted by how
            //often a symbol's sign is right, 1-2Pe=erf(sqrt(Es/N0)) (E1-B's
            //power is E1-C's), for the most signal over the noise: 3 dB more
            //than the pilot's alone from about 30 dB-Hz (of E1-C).
            //At most 0.8 of the pilot's (0.05 dB less): past a quarter cycle
            //out the data's against it, and the pilot keeps the half cycle.
            //Only while locked, not after a loss or in a freeze (their phase
            //is the pilot's). The Kalman filter's told the pilot's SNR as
            //before, so its gains (how it follows the antenna) are as without
            //E1-B and only the noise is less: told the sum's, with the sums
            //below in and out its gains went up and down with them, and fading
            //1 dB/s it lost the phase at 20 and 24 dB-Hz against 15 and 17
            //without E1-B (2 seeds of 3).
            //The C/N0's from the last second or so: a sudden fade (a body, a
            //tree) would leave E1-B weighted as before, its symbols' signs
            //the noise's, which adds up to the loop's own phase and lets it
            //walk (the simulator 12 dB down for 3 s, walking: slips of whole
            //cycles the lock test didn't see on 3 of 4 Galileo). So it's by
            //this sum's own amplitude before the AGC against the smoothed
            //one: the C/N0 less what it's down, and out under 0.6 of it (a
            //steady 35 dB-Hz pilot's 20 ms sums are under that 1 time in
            //3e5) until a second of that says it's the signal now (learnt
            //again). Half a second learnt first. The amplitude's over 20 ms
            //at least, the fast loop's 4 ms sums with the points before
            //them: alone, at 35 dB-Hz they'd be under 0.6 1 time in 40, and
            //12 dB down over it on the noise 1 time in 20 (E1-B back in on
            //those, weighted by the C/N0 from before the fade)
            //And only from 30 dB-Hz (E1-C's C/N0), where a symbol's sign is
            //wrong 1 time in 400 (27: 1 in 40, 23: 1 in 10). Under it the
            //gain was little (a fade's loss of the phase 0 to 0.7 dB later)
            //and the folded symbols, partly the noise's, hold the loop back:
            //12 dB down for 3 s walking (35 to 23), E1-B back in once that
            //was learnt again, 2 slips nothing said in 5 runs against none
            //without it at that point. RTK's phases are from 35 dB-Hz
            double ed=NAN;
            const int dd_g=(int)std::min<long long>(dd_pts_n,std::min(32,std::max(ncoh,(int)std::lround(0.02*sig.prns_per_second))));
            if(dd_pll&&!warm&&lock_ok&&!pll_resnap&&!fz_now&&std::isfinite(cn0_kf)&&(dd_g>0))
            {
                cd s=0;
                for(int i=1;i<=dd_g;i++)s+=dd_pts[(dd_pts_n-i)%32];
                const double a=std::abs(s)/dd_g;
                const double q=(dd_t>=0.5)?a/dd_amp:0;
                if(q>=0.6)
                {
                    dd_weak_t=0;
                    if(cn0_kf>=30)
                    {
                        const double r=std::erf(std::sqrt(std::pow(10.0,cn0_kf/10)*std::min(1.0,q*q)*Tp));
                        const double wd=std::min(0.8,r);
                        ed=std::arg(pll_acc+wd*pll_dacc)/(2*PI);
                    }
                }
                else if(dd_t>=0.5)dd_weak_t+=T;
                if((dd_t<0.5)||(q>=0.6))
                {
                    dd_amp=(dd_t>0)?dd_amp+std::min(1.0,T/0.5)*(a-dd_amp):a;
                    dd_t+=T;
                }
                else if(dd_weak_t>=1)dd_t=dd_weak_t=0;
            }
            if(pll_resnap)
            {
                //(after losing the phase: this sum's, as it is)
                pll_phase+=e;
                e=0;
                pll_resnap=false;
                if(cfg.carrier_kf)kf_start(0.05,1);
            }
            //(ChannelSettings::pll_fade_freeze) a sum under 0.3 of the locked
            //signal's amplitude is the noise's: on it the fixed loop's
            //frequency walks 4 Hz a 10 ms sum, 26 Hz rms by the time the loss
            //is called; past 30 Hz the channel's dropped (1 time in 10, 4 in
            //10 within 2 s of a change of loop), and under that the wait's
            //held to good_loop_freq, which has taken some of the walk in. So
            //it says nothing: the loop's left as it is (the Kalman filter
            //only predicts) and the NCO goes on with the prediction, until a
            //sum's over 0.6 of it (Galileo's 4 ms pilot sums on the noise are
            //over 0.3 of it 1 time in 100: one moved it 2.8 Hz). A signal
            //that's still there, weaker (trees), shows as the frozen sums
            //adding up (on the noise |their sum|^2 is about the sum of their
            //powers: past 20 times it 1 in 5e8), unless 26 dB down or more
            //(30 dB down, let go, the loop walked as before and slipped half
            //a cycle at the return); it's then learnt again, as after a
            //second of them with the loss not called. A signal back after
            //0.05 s or more of them (or after the second, or added up 0.15
            //cycle or more from the loop's phase) starts a new carrier arc
            //from its phase as it is: over a stretch the loop didn't see, the
            //prediction can take it whole cycles off (a whole sky gone 0.5 s
            //on the simulator: 1 cycle, 4 times in 7 outages). Not while
            //waiting: a signal coming back has to be pulled in
            bool fz=false;
            double arc=NAN,a=NAN;
            const bool fz_on=cfg.pll_fade_freeze&&cfg.fine_acquisition&&!warm&&aid_active&&!waiting&&!(lost_at>=0);
            if(fz_on)
            {
                a=std::abs(fz_acc)/ncoh;
                //(only where the signal's own sums can't do it: one under 0.3
                //of it then the rest of 0.05 s under 0.6, which is a new arc,
                //under 1 in 1e8 sums. A sum of SNR s=C/N0 T is under x of it
                //about Q((1-x)sqrt(2s)) of the time. From 29 dB-Hz with 20 ms
                //sums, 27 with 40 ms; Galileo at 20 dB-Hz without it: a new
                //arc every 15 s with the signal there all along)
                bool armed=false;
                if(std::isfinite(good_cn0))
                {
                    const double s=std::pow(10.0,good_cn0/10)*T;
                    auto under=[&](double x){return 0.5*std::erfc((1-x)*std::sqrt(s));};
                    armed=under(0.3)*std::pow(under(0.6),std::ceil(0.05/T-1e-9)-1)<1e-8;
                }
                fz=(fz_t>=0.5)&&(fz_now||armed)&&(a<(fz_now?0.6:0.3)*fz_amp);
                if(fz)
                {
                    fz_coh+=fz_acc;
                    fz_pow+=std::norm(fz_acc);
                    fz_gone_t+=T;
                    fz_pts+=ncoh;
                    fz_run.push_back({fz_acc,ncoh});
                    const bool there=(std::norm(fz_coh)>20*fz_pow)&&(std::abs(fz_coh)>0.05*fz_amp*fz_pts);
                    if(there||(fz_gone_t>1))
                    {
                        fz=false;
                        fz_t=0;
                        const double r=std::arg(fz_coh)/(2*PI);
                        //(the arc's kept only if the signal was there all
                        //through: each half of the frozen sums adds up too, the
                        //same way round, to its share of the whole less 3 sd.
                        //A blockage then the signal back weaker has only the
                        //noise in the first half or most of it, and over that
                        //the prediction could take the phase whole cycles off:
                        //0.3 s then 12 dB down, the prediction 3 Hz out over
                        //it, 4 of 8 kept a cycle out without this)
                        bool all=there;
                        if(there)
                        {
                            cd h[2]={0,0};
                            double hp[2]={0,0},hn[2]={0,0};
                            for(const std::pair<cd,int> &x:fz_run)
                            {
                                const int i=(hn[0]<fz_pts/2)?0:1;
                                h[i]+=x.first;
                                hp[i]+=std::norm(x.first);
                                hn[i]+=x.second;
                            }
                            const cd u=fz_coh/std::abs(fz_coh);
                            for(int i=0;i<2;i++)all&=(std::norm(h[i])>5*hp[i])&&(std::abs(std::arg(h[i]))<=0.15*2*PI)&&
                                                     ((h[i]*std::conj(u)).real()>std::abs(fz_coh)*hn[i]/fz_pts-3*std::sqrt(hp[i]/2));
                        }
                        if(!all||(std::abs(r)>0.15))arc=there?r:e;
                        //(kept: the Kalman filter only predicted over the
                        //freeze and its P grew, by 13 Hz over 0.8 s for a car:
                        //started again as for an arc, or one weak sum moves the
                        //frequency hertz)
                        else if(cfg.carrier_kf)kf_start(0.05,1);
                    }
                }
                else if(fz_now&&(fz_gone_t>=0.05))arc=e;
            }
            //(the prediction gone in a freeze: what the loop didn't see ends as
            //at a return)
            else if(fz_now&&(fz_gone_t>=0.05))arc=e;
            if(std::isfinite(arc))
            {
                lock_id++;
                pll_phase+=arc;
                e=0;
                if(cfg.carrier_kf)kf_start(0.05,1);
            }
            if(!fz)
            {
                fz_coh=0;
                fz_pow=fz_gone_t=fz_pts=0;
                fz_run.clear();
            }
            if(fz_on&&!fz&&lock_ok)
            {
                fz_amp=(fz_t>0)?fz_amp+std::min(1.0,T/0.5)*(a-fz_amp):a;
                fz_t+=T;
            }
            fz_now=fz;
            if(cfg.fine_acquisition&&!warm)
            {
                //the coherent sums for the lock test and C/N0, and the
                //phase lock check: with weak signals the 4 ms points are
                //often negative even when locked, the sums hardly ever
                units.push_back(pll_acc);
                unit_s=T;
                const bool gone=pll_bad_add(pll_acc.real()<0,0.25);
                if(!waiting)lost|=gone;
            }
            if(cfg.carrier_kf&&cfg.fine_acquisition&&!warm&&!fast)
            {
                double dp,df,da;
                if(fz)kf.update(0,T,1e9,dp,df,da);
                else kf.update(std::isfinite(ed)?ed:e,T,discriminator_variance(cn0_kf,T,false),dp,df,da);
                pll_phase+=dp;
                freq_step-=df;
                ramp+=df;
                if(!waiting)nco_rate+=da;
            }
            else if(!fz)
            {
                const double el=std::isfinite(ed)?ed:e;
                pll_phase+=Kp*el;
                freq_step-=Ki*el/T;
                ramp+=Ki*el/T;
            }
            carrier_tracker.carrier_phase_error_signal=e;
            pll_acc=0;
            pll_n=0;
            if(warm)pll_prev*=std::polar(1.0,-2*PI*Kp*e);//it's been turned
        }
        if(!cfg.fine_acquisition)
        {
            uint8_t neg=(z.real()<0)?1:0;
            pilot_neg_count+=(int)neg-(int)pilot_neg[pilot_neg_pos];
            pilot_neg[pilot_neg_pos]=neg;
            pilot_neg_pos=(pilot_neg_pos+1)%pilot_neg.size();
        }
    }
    if(lost)
    {
        lock_id++;
        units.clear();
        const double tl=(double)spc*(double)m/cfg.Fs;
        if(aid_active)
        {
            //the prediction keeps the frequency and CS25 is where it was:
            //take the phase from the next sum and wait for the signal
            if(cfg.verbose)say("lost the pilot PLL's phase: following the receiver's Doppler and waiting for the signal");
            if(good_loop_freq_set)loop_freq=good_loop_freq;
            nco_rate=0;
            pll_resnap=true;
            fz_t=fz_gone_t=fz_pow=fz_pts=0;//(pll_fade_freeze: learnt again once it's back)
            dd_t=dd_weak_t=0;//(gal_data_pll too)
            dd_pts_n=0;
            fz_coh=0;
            fz_run.clear();
            fz_now=false;
            pll_bad_reset((pll_fast?1:coherent_points)/(double)sig.prns_per_second);
            if(lost_at<0)lost_at=tl;
            coasting=true;
            return;
        }
        //search for CS25 and the frequency again (the code is still there)
        if(cfg.verbose)say("lost the pilot PLL lock: searching for CS25 and the frequency again");
        start_acquire(tl);
        lost_at=tl;
        return;
    }
    //lost the phase (or CS25 was wrong): back to the Costas loop and look for CS25 again
    if(!cfg.fine_acquisition&&(pilot_neg_count>(int)pilot_neg.size()/4))
    {
        pilot=false;
        carrier_tracker.phase_offset=pll_phase;
        carrier_tracker.frequency_offset=0;
        carrier_tracker_fast_points.phase_offset=0;
        carrier_tracker_fast_points.frequency_offset=0;
        cs_hist.clear();
        lock_id++;
        if(cfg.verbose)say("lost the pilot PLL lock");
    }
}

//---- the carrier pull in for weak signals (ChannelSettings::fine_acquisition)

//the ratio to the noise's mean that the biggest of `cells` noise powers (each
//a sum of k exponentials) passes with probability pfa: P(X>t) for
//X~Gamma(k,1)/k is Q(k,kt)=exp(-kt) sum_{i<k} (kt)^i/i!
static double peak_threshold(int k,double cells,double pfa)
{
    auto logq=[&](double t)
    {
        const double x=k*t;
        double term=1,sum=1;
        for(int i=1;i<k;i++)
        {
            term*=x/i;
            sum+=term;
        }
        return -x+std::log(sum);
    };
    const double target=std::log(pfa/cells);
    double lo=1,hi=80;
    for(int it=0;it<60;it++)
    {
        const double mid=0.5*(lo+hi);
        if(logq(mid)>target)lo=mid;
        else hi=mid;
    }
    return hi;
}

void FastChannel::start_acquire(double t)
{
    coasting=false;
    mode=Carrier::Acquire;
    mode_start=t;
    acq_units.clear();
    acq_pending.clear();
    acq_points.clear();
    acq_first_index=-1;
    acq_power.clear();
    acq_last.clear();
    acq_segments=0;
    acq_try=0;
    acq_c0_pred=-1;
    pilot=false;
    pll_acc=0;
    pll_n=0;
    lock_ok=false;
    st.lock_stat=NAN;
    recent_units.clear();
    cn0_units=NAN;
}

void FastChannel::enter_hold(double t,bool fresh)
{
    //from the search the bit timing starts again (the frequency was out until
    //now). fresh: the time limit for the bit PLL to start starts again too
    //(from the search, or after a bit PLL that ran a while)
    if(mode==Carrier::Acquire)bit_sync.reset();
    coasting=false;
    if(fresh)hold_since=t;
    //finding the bits can take a while with a weak signal, but a bit PLL that
    //lost its phase should be back soon
    hold_limit=(mode==Carrier::Acquire)?cfg.hold_timeout_s:(aid_active?cfg.aided_coast_s:3.0);
    if(mode!=Carrier::Acquire)lost_at=t;
    if(mode==Carrier::Acquire)hold_n=(int)acq_units.size();
    mode=Carrier::Hold;
    mode_start=t;
    acq_pending.clear();
    acq_units.clear();
    hold_have_prev=false;
    lock_ok=false;
    st.lock_stat=NAN;
}

void FastChannel::enter_bit_pll(double t)
{
    mode=Carrier::BitPll;
    mode_start=t;
    bit_pll_since=t;
    pll_acc=0;
    pll_n=0;
    bit_acc=0;
    bit_cnt=0;
    bit_started=false;
    pll_phase_set=false;
    fl_h1=fl_h2=fl_x=0;
    fl_mag=0;
    fl_bits=0;
    fl_verified=false;
    pll_fast=st.cn0>=cfg.pll_fast_cn0;
    pll_fast_since=t;
    lost_at=-1;
    coasting=false;
    nco_rate=0;
    const int Tc=pll_fast?5:((cfg.gps_coherent_ms>=20)?20:((cfg.gps_coherent_ms>=10)?10:5));
    pll_bad_reset(Tc/1000.0);
    pll_recent_max=0.25;
    reset_lock_test(Tc/1000.0);
    lock_id++;
    //(the decoder starts again on its bits: none came in Hold)
    forget_half(NAN);
    if(cfg.verbose)say(fmt("found where the bits start: tracking the carrier with a PLL on %.0f ms sums",Tc));
}

void FastChannel::forget_half(double t)
{
    //(ChannelSettings::ca_half_reset) the bit PLL's phase is taken again
    //modulo half a cycle (close_sum) and settles on either half: the last
    //subframe's polarity says nothing of it, nor does one that started
    //before t (one all after it does, or its L1C pilot's carrier). NAN: the
    //bits from before are gone from the decoder anyway
    //(ca_half_bits alone: the half stands until the bits say, but a subframe
    //from before t can't put theirs back)
    if(sig.nav!=NavKind::LNAV)return;
    if(!cfg.ca_half_reset)
    {
        if((cfg.ca_half_bits>0)&&std::isfinite(t))half_from=t;
        return;
    }
    gps_inverted=-1;
    if(std::isfinite(t))half_from=t;
}

bool FastChannel::pll_choose_fast(double t)
{
    const bool want=pll_fast?!(st.cn0<cfg.pll_fast_cn0-3):(st.cn0>=cfg.pll_fast_cn0);
    if((want==pll_fast)||(t-pll_fast_since<2))return false;
    pll_fast=want;
    pll_fast_since=t;
    return true;
}

void FastChannel::pll_keep_recent(double unit_seconds)
{
    //new sum length: the checks start again but the measurements stay usable
    //(the phase is as good as it was)
    const bool ok=pll_recent_ok();
    pll_bad_reset(unit_seconds);
    if(ok)pll_recent_n=(int)pll_recent.size();
    reset_lock_test(unit_seconds);
}

void FastChannel::pll_bad_reset(double unit_seconds)
{
    pll_bad.assign((size_t)std::max(10.0,std::round(2.0/unit_seconds)),0);
    pll_bad_pos=0;
    pll_bad_count=0;
    pll_bad_n=0;
    pll_recent.assign((size_t)std::max(5.0,std::round(cfg.lock_window_s/unit_seconds)),0);
    pll_recent_pos=0;
    pll_recent_count=0;
    pll_recent_n=0;
}

double FastChannel::bit_snr() const
{
    if((wd_n<50)||(wd_m1<=0))return NAN;
    const double v=wd_m2-wd_m1*wd_m1;
    return (v>0)?wd_m1*wd_m1/v:1e9;
}

bool FastChannel::pll_bad_add(bool bad,double fraction)
{
    if(pll_bad.empty())pll_bad_reset(0.02);
    pll_bad_count+=(int)bad-(int)pll_bad[pll_bad_pos];
    pll_bad[pll_bad_pos]=bad?1:0;
    pll_bad_pos=(pll_bad_pos+1)%pll_bad.size();
    if(pll_bad_n<(int)pll_bad.size())pll_bad_n++;
    pll_recent_count+=(int)bad-(int)pll_recent[pll_recent_pos];
    pll_recent[pll_recent_pos]=bad?1:0;
    pll_recent_pos=(pll_recent_pos+1)%pll_recent.size();
    if(pll_recent_n<(int)pll_recent.size())pll_recent_n++;
    //(once half the window is in), or 40% of the last half second (noise
    //gives half, a locked PLL at 20 dB-Hz about 12%): the PLL's frequency
    //walks off on the noise until it's seen
    if((pll_recent_n>=(int)pll_recent.size())&&(pll_recent_count>0.4*pll_recent_n))return true;
    return (2*pll_bad_n>=(int)pll_bad.size())&&(pll_bad_count>fraction*pll_bad_n);
}

bool FastChannel::pll_recent_ok() const
{
    return (pll_recent_n>=(int)pll_recent.size())&&(pll_recent_count<=pll_recent_max*pll_recent_n);
}

void FastChannel::acquire_gps(const std::vector<cd> &points,double t,double &freq_step,bool &failed)
{
    //with the NCO held at the search's frequency, 5 ms sums of the points
    //(a bit changes sign in at most one of them) squared (which takes the
    //sign off) have a line at twice the frequency error. An FFT finds it to
    //a fraction of a Hz, tried on 0.16, 0.32, 0.64, 1.28 and 2.56 s of sums
    //until the line is clear of the noise
    for(const cd &p:points)
    {
        acq_pending.push_back(p);
        if(acq_pending.size()==5)
        {
            cd sum=0;
            for(const cd &q:acq_pending)sum+=q;
            acq_units.push_back(sum);
            units.push_back(sum);
            unit_s=0.005;
            acq_pending.clear();
        }
    }
    static const int tries[]={32,64,128,256,512};
    const int ntries=5;
    if(acq_try>=ntries)return;
    const int N=tries[acq_try];
    if((int)acq_units.size()<N)return;
    acq_try++;
    const int M=4*N;//zero padded so the peak is found between bins too
    if(acq_fft_size!=M)
    {
        acq_fft.init_mixed_radix(M);
        acq_fft_size=M;
    }
    std::vector<cd> x(M,cd(0,0));
    const size_t first=acq_units.size()-N;
    double scale=0;
    for(int i=0;i<N;i++)scale+=std::norm(acq_units[first+i]);
    scale=(scale>0)?N/scale:1;
    for(int i=0;i<N;i++)x[i]=acq_units[first+i]*acq_units[first+i]*scale;
    acq_fft.fft(x.data(),M);
    std::vector<double> P(M);
    int mb=0;
    for(int i=0;i<M;i++)
    {
        P[i]=std::norm(x[i]);
        if(P[i]>P[mb])mb=i;
    }
    double noise=0;
    int nn=0;
    for(int i=0;i<M;i++)
    {
        int d=std::abs(i-mb);
        d=std::min(d,M-d);
        if(d<=8)continue;
        noise+=P[i];
        nn++;
    }
    noise/=std::max(1,nn);
    const double ratio=P[mb]/std::max(noise,1e-300);
    if(ratio<peak_threshold(1,N,1e-3))
    {
        if(acq_try>=ntries)failed=true;
        return;
    }
    //between bins: a parabola through the magnitudes
    const double a=std::sqrt(P[(mb+M-1)%M]),b=std::sqrt(P[mb]),c=std::sqrt(P[(mb+1)%M]);
    const double den=a-2*b+c;
    const double dm=(den<0)?0.5*(a-c)/den:0;
    double mm=mb+dm;
    if(mm>M/2.0)mm-=M;
    const double delta=0.5*mm*200.0/M;//the squares turn at twice the frequency error (5 ms sums: 200 a second)
    freq_step=-delta;
    if(cfg.verbose)
    {
        char buf[160];
        snprintf(buf,sizeof(buf),"carrier found %.1f Hz from the search's frequency (%.1f dB over the noise in %.2f s)",-delta,10*std::log10(ratio),N*0.005);
        say(buf);
    }
    enter_hold(t+(double)spc/cfg.Fs,true);
}

void FastChannel::hold_gps(const std::vector<cd> &points,double t,double &freq_step,bool &failed)
{
    //the frequency is kept while the bit sync settles by doing the search's
    //FFT again on each new 0.64 s of 5 ms sums (1.28 s if the search needed
    //that long), looking within 15 Hz. An FLL from one sum to the next is far
    //too noisy with weak signals (it wandered 30 Hz at 22 dB-Hz, which spoils
    //the bit sync)
    for(const cd &p:points)
    {
        acq_pending.push_back(p);
        if(acq_pending.size()==5)
        {
            cd sum=0;
            for(const cd &q:acq_pending)sum+=q;
            acq_units.push_back(sum);
            units.push_back(sum);
            unit_s=0.005;
            acq_pending.clear();
        }
    }
    const int N=std::max(128,hold_n);
    if((int)acq_units.size()>=N)
    {
        const int M=4*N;
        if(acq_fft_size!=M)
        {
            acq_fft.init_mixed_radix(M);
            acq_fft_size=M;
        }
        std::vector<cd> x(M,cd(0,0));
        const size_t first=acq_units.size()-N;
        double scale=0;
        for(int i=0;i<N;i++)scale+=std::norm(acq_units[first+i]);
        scale=(scale>0)?N/scale:1;
        for(int i=0;i<N;i++)x[i]=acq_units[first+i]*acq_units[first+i]*scale;
        acq_fft.fft(x.data(),M);
        //(twice the frequency error within 30 Hz)
        const int span=(int)std::ceil(30.0*M/200.0);
        int mb=0;
        double pb=-1,noise=0;
        int nn=0;
        for(int i=-span;i<=span;i++)
        {
            const double pw=std::norm(x[(i+M)%M]);
            if(pw>pb)
            {
                pb=pw;
                mb=i;
            }
        }
        for(int i=0;i<M;i++)
        {
            int d=std::abs(i-((mb+M)%M));
            d=std::min(d,M-d);
            if(d<=8)continue;
            noise+=std::norm(x[i]);
            nn++;
        }
        noise/=std::max(1,nn);
        //(following the receiver's prediction it's not needed, and while
        //waiting for a signal that's gone it'd follow noise)
        if(!aid_active&&(pb/std::max(noise,1e-300)>=peak_threshold(1,0.3*N,1e-2)))
        {
            const double a=std::abs(x[(mb-1+M)%M]),b=std::abs(x[(mb+M)%M]),c=std::abs(x[(mb+1+M)%M]);
            const double den=a-2*b+c;
            const double dm=(den<0)?0.5*(a-c)/den:0;
            freq_step=-0.5*(mb+dm)*200.0/M;
        }
        acq_units.clear();
    }
    if(bit_sync.synced()&&(t-mode_start>=0.3))enter_bit_pll(t+(double)spc/cfg.Fs);
    else if(t-hold_since>hold_limit)failed=true;
    //(a strong signal's bits are found in a second: one that isn't is
    //something else)
    else if((st.cn0>=30)&&(t-hold_since>4)&&!bit_sync.synced())failed=true;
}

void FastChannel::gps_bit_pll(std::vector<cd> &points,std::vector<cd> &nav_bits,double t,double &freq_step)
{
    //second order PLL on sums of gps_coherent_ms points within the bits
    //(whole 20 ms bits by default) with an arctangent (Costas)
    //discriminator, so the bit's sign doesn't matter. A whole bit has 13 dB
    //more SNR than a 1 ms point. The proportional path moves the phase, the
    //integral path the NCO frequency
    const double zeta=0.7071;
    auto setup=[&](int &Tc,double &T,double &Kp,double &Ki)
    {
        Tc=pll_fast?5:((cfg.gps_coherent_ms>=20)?20:((cfg.gps_coherent_ms>=10)?10:5));
        T=Tc/1000.0;
        const double Bn=std::min(pll_fast?std::max(cfg.pll_bandwidth_hz,cfg.pll_fast_bandwidth_hz):(aid_active?cfg.aided_bandwidth_hz:cfg.pll_bandwidth_hz),0.3/T);
        const double wn=Bn*8*zeta/(4*zeta*zeta+1);
        Kp=2*zeta*wn*T;
        Ki=(wn*T)*(wn*T);
    };
    int Tc;
    double T,Kp,Ki;
    setup(Tc,T,Kp,Ki);
    nav_bits.assign(points.size(),cd(NAN,NAN));
    bool lost=false;
    //the frequency corrections made in this block only reach the NCO at its
    //end: until then the points are turned by them here (for a wide loop the
    //delay of up to a block would cost phase margin)
    double ramp=0;
    const double Tp=1.0/sig.prns_per_second;
    //(waiting for the signal: no new sum length, and the gains are for the
    //signal as it was)
    const bool waiting=coasting&&aid_active;
    const double cn0_kf=(waiting&&std::isfinite(good_cn0))?good_cn0:st.cn0;
    //(with the bits known, the slow loop's sums are Tk ms of whole bits)
    const int Tk=std::max(20,std::min(100,20*(cfg.gps_known_coherent_ms/20)));
    bool sum_bits_known=true;//every point of the sum so far has a predicted bit
    cd bit_in_sum=0;//(this bit's points in the sum that's open: a wrong wipe of them is put right)
    //(on its L1C pilot's carrier, set_pilot_ref: each point is turned by the
    //pilot's phase at its middle, and the loop makes none of its own
    //corrections nor loses its phase. Its sums still say how well its signal
    //agrees with the pilot: lock_ok and the status's pll_ok)
    const bool slaved=pref_block&&(pt_mid.size()==points.size());
    auto close_sum=[&]()
    {
        cd B=pll_acc;
        const int n=pll_n;
        const bool kn=sum_known&&(wipe_pol!=0);
        const bool bk=sum_bits_known;
        pll_acc=0;
        pll_n=0;
        bit_in_sum=0;
        sum_known=true;
        sum_bits_known=true;
        //(blanked input: nothing to go on)
        if((n==0)||(B==cd(0,0)))return;
        const double Ts=n/1000.0;
        if(!pll_phase_set)
        {
            //the first sum's phase (but for the half cycle) as it is
            const double e0=std::arg(B*B)/(4*PI);
            pll_phase+=e0;
            B*=std::polar(1.0,-2*PI*e0);
            pll_phase_set=true;
            wipe_pol=0;
            pol_acc=0;
            pol_n=0;
            hb_n=0;
            hb_s1=hb_s2=0;
            hb_par=false;
            hb_check=true;
            hb_prov=false;
            if(cfg.carrier_kf)kf_start(0.05,2);
        }
        else
        {
            //wiped: a full arctangent. Else the Costas loop's, and the
            //predicted bits (if any) show which way up the carrier is
            double e;
            if(kn)
            {
                e=std::arg(B)/(2*PI);
                //(turned over, with bits of 30 dB-Hz or more (their SNR 40):
                //that's a predicted bit that was wrong (a new ephemeris), not
                //noise, which can't turn a sum that strong. So the Costas
                //discriminator, which a sum turned over doesn't move. With the
                //full arctangent each of a wrong bit's four 5 ms sums pushed
                //the 20 Hz loop towards half a cycle out, and it slipped there)
                //(ca_half_tlm: and the TLM or HOW just after a gap, on the SNR
                //from before it, while the SNR now isn't known: there a turned
                //over sum is a slip in the words before, for the TLM check to
                //find, not the loop's to pull back half a cycle in the arc)
                if(B.real()<0)
                {
                    const double r=bit_snr();
                    const bool gap=!std::isfinite(r)&&!slaved&&std::isfinite(bit_tsv)&&
                                   tlm_gap_ref((int)std::floor((bit_tsv-6.0*std::floor(bit_tsv/6.0))/0.6))&&(wd_gap_rho>=40);
                    if((std::isfinite(r)&&(r>=40))||gap)e=std::atan(B.imag()/B.real())/(2*PI);
                }
            }
            else
            {
                e=(B.real()!=0)?std::atan(B.imag()/B.real())/(2*PI):((B.imag()>0)?0.25:-0.25);
                //(ca_vote_after_wait: not on the wait's noise. Voted there
                //it's a coin toss, and a signal back on the other half sat
                //there, every wiped sum turned over: 13 s without
                //measurements after 1.5 s gone, the simulator. Costas
                //until it's back, then voted on it)
                if(bk&&(bit_sym!=0)&&(wipe_pol==0)&&!(waiting&&cfg.ca_vote_after_wait))
                {
                    pol_acc+=B.real()*bit_sym;
                    if(++pol_n>=10)wipe_pol=(pol_acc>0)?1:-1;
                }
            }
            if(slaved)
            {
            }
            else if(cfg.carrier_kf&&!pll_fast)
            {
                double dp,df,da;
                kf.update(e,Ts,discriminator_variance(cn0_kf,Ts,!kn),dp,df,da);
                pll_phase+=dp;
                freq_step-=df;
                ramp+=df;
                if(!waiting)nco_rate+=da;
            }
            else
            {
                double Kp2=Kp,Ki2=Ki;
                if(n!=Tc)
                {
                    const double Bn=std::min(aid_active?cfg.aided_bandwidth_hz:cfg.pll_bandwidth_hz,0.3/Ts);
                    const double wn=Bn*8*zeta/(4*zeta*zeta+1);
                    Kp2=2*zeta*wn*Ts;
                    Ki2=(wn*Ts)*(wn*Ts);
                }
                pll_phase+=Kp2*e;
                freq_step-=Ki2*e/Ts;
                ramp+=Ki2*e/Ts;
            }
            carrier_tracker.carrier_phase_error_signal=e;
            //lost the phase: errors over 45 degrees (Costas; 90 wiped) in
            //more than 35% of the sums (half when there's no lock, 12% at 20
            //dB-Hz locked)
            //(already waiting for the signal: it keeps going, and the
            //recent sums say when it's back)
            const bool gone=pll_bad_add(kn?(B.real()<0):(std::abs(e)>0.125),0.35);
            if(!waiting&&!slaved)lost|=gone;
        }
        units.push_back(B);
        unit_s=Ts;
    };
    for(size_t k=0;k<points.size();k++)
    {
        if(slaved)
        {
            const double p=pref_pll_phase(pt_mid[k]);
            if(pref_enter&&(k==0))
            {
                //(the sums open so far turned to the pilot's phase, and the
                //bits' wipe the other way up if that's half a cycle round.
                //Then the bits come out inverted, fill_observables' way. The
                //carrier goes on in the same arc if its own measurement had
                //that half cycle and was within 0.15 cycles of the pilot's,
                //its whole cycles counted on from its own)
                const double own=pll_phase+ramp*Tp;
                pref_k=std::round(p-(own-((gps_inverted==0)?0.5:0.0)));
                const double d0=p-pref_k-own;
                const double d=d0-std::round(d0);
                const cd r=std::polar(1.0,-2*PI*d0);
                pll_acc*=r;
                bit_acc*=r;
                bit_in_sum*=r;
                fl_h1*=r;
                fl_h2*=r;
                const bool flip=std::abs(d)>0.25;
                if(flip)
                {
                    wipe_pol=-wipe_pol;
                    pol_acc=-pol_acc;
                }
                const double rest=d-(flip?((d>0)?0.5:-0.5):0.0);
                const bool same=(gps_inverted>=0)&&((gps_inverted==1)!=flip)&&(std::abs(rest)<0.15);
                if(!same)lock_id++;
                gps_inverted=1;
                pref_on_t=t;
                fl_verified=true;
                nco_rate=0;
                if(cfg.verbose)say(fmt("its carrier follows its L1C pilot's, %+.3f cycles from its own",d)+(same?std::string(""):std::string(" (a new carrier arc)")));
            }
            pll_phase=p-pref_k;
        }
        else pll_phase+=ramp*Tp;
        const int pn=(k<bit_sync.prn_numbers.size())?bit_sync.prn_numbers[k]:-1;
        if(pn==0)
        {
            //the new bit's predicted symbol (its middle is about 9.5 ms after
            //the start of this point)
            bit_sym=0;
            bit_tsv=std::isfinite(block_start_tsv)?block_start_tsv+((double)k+9.5)*1e-3:NAN;
            if(std::isfinite(bit_tsv)&&pll_phase_set)
            {
                int b=0;
                if(predict_bit)b=predict_bit(bit_tsv);
                else if(cfg.predict_bits)b=lnav_predict.symbol(bit_tsv);
                //(not in a word whose wiped bits have come out wrong)
                if((b!=0)&&!predict_bit&&((long long)std::floor(bit_tsv/0.6)==wd_distrust))b=0;
                bit_sym=(b>0)?1:((b<0)?-1:0);
            }
            //(a sum of whole wiped bits goes on while the bits are known)
            if(pll_n>0)
            {
                const bool go_on=!pll_fast&&sum_known&&(wipe_pol!=0)&&(bit_sym!=0)&&(pll_n+20<=Tk);
                if(!go_on)close_sum();
            }
            //(the sum length changes at the start of a bit)
            if((pll_n==0)&&pll_phase_set&&!waiting&&pll_choose_fast(t))
            {
                setup(Tc,T,Kp,Ki);
                pll_keep_recent(T);
                if(cfg.carrier_kf&&!pll_fast)kf_start(0.02,0.5);
            }
            if(bit_started&&(bit_cnt==20))nav_bits[k]=bit_acc/20.0;
            bit_acc=0;
            bit_cnt=0;
            bit_in_sum=0;
            if(!bit_started)
            {
                pll_acc=0;
                pll_n=0;
                sum_known=sum_bits_known=true;
            }
            bit_started=true;
        }
        const cd z=points[k]*std::polar(1.0,-2*PI*pll_phase);
        points[k]=z;
        if(!bit_started)continue;
        bit_acc+=z;
        bit_cnt++;
        //(the false lock check: each bit's halves)
        if(pn>=0)
        {
            if(pn<10)fl_h1+=z;
            else fl_h2+=z;
            if(pn==19)
            {
                //(the prediction: each word's wiped bits)
                if((bit_sym!=0)&&(wipe_pol!=0)&&std::isfinite(bit_tsv)&&!waiting)
                {
                    const long long wi=(long long)std::floor(bit_tsv/0.6);
                    if(wi!=wd_index)
                    {
                        wd_index=wi;
                        wd_bits=wd_bad=0;
                    }
                    wd_bits++;
                    const double s_wiped=bit_acc.real()*bit_sym*wipe_pol;
                    const bool wrong=s_wiped<0;
                    if(wrong)wd_bad++;
                    //(one that came out the other way up further than noise
                    //goes but 1 time in 4300 (0.7% of words) is the
                    //prediction's: the rest of the word isn't wiped, so a sum
                    //of 5 bits isn't turned over by the next ones. That's
                    //-(3.5/sqrt(SNR)-1) times a bit's size: any wrong one from
                    //25 dB-Hz up, from half way at 21, and a wrong prediction
                    //is seen 84% of the time at 21 dB-Hz, half at 19. Any bit
                    //the wrong way up, from 21 dB-Hz by the C/N0 estimate, was
                    //noise 1 time in 75 at 21: a third of a weak satellite's
                    //words lost their known bits)
                    //(an SNR from before a gap in the predicted bits isn't
                    //now's: on a fading signal it was 4 dB too high. Kept,
                    //with its bits' size, for ca_half_tlm's TLM and HOW)
                    if(!std::isfinite(wd_last_tsv)||(bit_tsv<wd_last_tsv)||(bit_tsv-wd_last_tsv>2))
                    {
                        wd_gap_rho=bit_snr();
                        wd_gap_m1=wd_m1;
                        wd_gap_len=std::isfinite(wd_last_tsv)?(bit_tsv-wd_last_tsv):INFINITY;
                        wd_n=0;
                    }
                    wd_last_tsv=bit_tsv;
                    const double rho=bit_snr();
                    //(ChannelSettings::ca_half_tlm: the TLM and HOW just after
                    //a gap of a subframe or less, judged on the bits' SNR and
                    //size from before it. A slip in words 3-10 is taken for a
                    //new ephemeris and the rest of the subframe forgotten, so
                    //the next TLM is where it shows, with the SNR started
                    //again: there the full arctangent pulled the loop back half
                    //a cycle within two bits (either way: a whole cycle can be
                    //left), in the same arc, before the SNR came back)
                    const double in_sf=bit_tsv-6.0*std::floor(bit_tsv/6.0);
                    const int word_now=(int)std::floor(in_sf/0.6);
                    const int bit_now=(int)std::floor((in_sf-0.6*word_now)/0.02);
                    const bool gap_ref=tlm_gap_ref(word_now)&&!slaved&&!std::isfinite(rho);
                    const double rho_x=gap_ref?wd_gap_rho:rho,m1_x=gap_ref?wd_gap_m1:wd_m1;
                    const double tau=std::isfinite(rho_x)?std::max(0.0,3.5/std::sqrt(rho_x)-1.0):0;
                    const bool distrusted=wrong&&std::isfinite(rho_x)&&(s_wiped<-tau*m1_x);
                    //(ChannelSettings::ca_half_bits: the predicted symbols are
                    //the bits as sent, so ca_half_bits of them in a row the
                    //way up wipe_pol has them, with the PLL's sums lately
                    //locked, are the signal on that half: inverted (the
                    //decoder's 1 for a sent 0) for wipe_pol 1. Once after the
                    //phase was taken again (the wait's bits don't count: the
                    //run starts with the signal back). A half from before
                    //that was wrong: a new arc. The run has a word's D25: a
                    //stale word before (a new ephemeris) can turn D1-D24 over
                    //together, D25 is the D29 before's)
                    //(and only with the run's bits' SNR what the C/N0 makes it,
                    //3 dB. A new ephemeris's stale words since the gap pull
                    //the loop round, its bits all sizes: the simulator had
                    //runs of 20 there with the loop half a cycle out. Not
                    //bit_snr's: a few bits on the return keep it 10 dB low for
                    //seconds)
                    //(until a subframe all from after says it, a predicted bit
                    //the other way up takes it back, a new arc: there the
                    //simulator had it half a cycle out 4 s of 10 so flagged.
                    //The bits don't say it again till a subframe or the
                    //phase's taken again)
                    //(on its L1C pilot's phase the pilot has the half)
                    if(slaved)
                    {
                        hb_n=0;
                        hb_s1=hb_s2=0;
                        hb_par=hb_prov=false;
                    }
                    else if(cfg.ca_half_bits>0)
                    {
                        const int wb=(int)std::floor((bit_tsv-6.0*std::floor(bit_tsv/6.0))/0.02)%30;
                        hb_n=wrong?0:hb_n+1;
                        hb_par=!wrong&&(hb_par||(wb==24));
                        if(wrong)hb_s1=hb_s2=0;
                        else
                        {
                            hb_s1+=s_wiped;
                            hb_s2+=s_wiped*s_wiped;
                        }
                        const double m=hb_s1/std::max(hb_n,1),v=hb_s2/std::max(hb_n,1)-m*m;
                        const bool snr_ok=std::isfinite(st.cn0)&&(m*m>=((v>0)?v:0.0)*0.02*std::pow(10.0,st.cn0/10));
                        if(hb_prov&&wrong)
                        {
                            if(cfg.verbose)say("a predicted bit came out the other way up before a subframe said the half cycle the bits gave: not known (a new carrier arc)");
                            lock_id++;
                            gps_inverted=-1;
                            half_from=t;
                            hb_prov=false;
                        }
                        if((hb_n>=cfg.ca_half_bits)&&hb_par&&hb_check&&snr_ok&&pll_recent_ok())
                        {
                            const int h=(wipe_pol>0)?1:0;
                            if(gps_inverted!=h)
                            {
                                if(gps_inverted>=0)lock_id++;
                                if(cfg.verbose)say(fmt("its half cycle from %.0f predicted bits in a row: ",hb_n)+std::string((h==1)?"inverted":"not inverted")+
                                                   ((gps_inverted>=0)?std::string(" (the other way up from before: a new carrier arc)"):std::string("")));
                                gps_inverted=h;
                            }
                            hb_check=false;
                            hb_prov=true;
                        }
                    }
                    //(the SNR from the bits it doesn't distrust)
                    if(!distrusted)
                    {
                        const double a=1.0/std::min(wd_n+1,100);
                        wd_m1+=a*(s_wiped-wd_m1);
                        wd_m2+=a*(s_wiped*s_wiped-wd_m2);
                        wd_n++;
                    }
                    if(distrusted)
                    {
                        wd_distrust=wi;
                        //(and this bit's wipe is put right in the sum that's
                        //open, with what it came out as: its points in it so far
                        //are bit_in_sum, 19 goes in below with bit_sym. Left
                        //wiped the wrong way it turned the sum)
                        const double sgn=(double)(bit_sym*wipe_pol);
                        pll_acc-=2.0*sgn*bit_in_sum;
                        bit_in_sum=0;
                        bit_sym=-bit_sym;
                    }
                    //(ChannelSettings::ca_half_tlm: the TLM word's preamble is
                    //sent the same way up always (bits 23 and 24 of word 10
                    //make its D30 0), whatever the ephemeris or the TLM
                    //message: one of its bits the other way up past noise,
                    //with the bits' SNR 25 dB-Hz's or more, then the next bit
                    //checked (the rest of a word with one distrusted isn't:
                    //the HOW's first) too, are the carrier half a cycle out.
                    //(Not from the TLM message's bits or the HOW alone: a new
                    //TLM message can turn the TLM's D30, so the HOW's D1-D24,
                    //over.) A slip: a new arc, its half not known, and the
                    //wipe turned over to the half it's on now (the prediction
                    //kept, this bit's as predicted). Left to the rest, the
                    //word was forgotten as stale and the loop pulled back half
                    //a cycle once the bits' SNR started again, with the
                    //measurements in between flagged known. After a gap,
                    //judged on the SNR from before it: tlm_gap_ref)
                    if(cfg.ca_half_tlm&&!predict_bit&&!slaved&&(word_now<2))
                    {
                        const bool out=distrusted&&std::isfinite(rho_x)&&(rho_x>=12.6);
                        if(!out)tlm_wrong=0;
                        else if(tlm_wrong>0)tlm_wrong++;
                        else if((word_now==0)&&(bit_now<8))tlm_wrong=1;
                        if(tlm_wrong>=2)
                        {
                            say("its TLM or HOW came out the other way up: a half cycle slip (a new carrier arc, its half cycle not known)");
                            lock_id++;
                            wipe_pol=-wipe_pol;
                            bit_sym=-bit_sym;
                            gps_inverted=-1;
                            half_from=t;
                            hb_n=0;
                            hb_s1=hb_s2=0;
                            hb_par=hb_prov=false;
                            hb_check=true;
                            wd_distrust=-1;
                            wd_bad=0;
                            tlm_wrong=0;
                            st.tlm_slips++;
                            //(the bits' SNR from here: the turned over bits
                            //aren't in it, nor the gap's before)
                            wd_n=0;
                            wd_gap_rho=NAN;
                        }
                    }
                    else tlm_wrong=0;
                    //(the word's prediction is forgotten, and the rest of its
                    //subframe's: when 40% are wrong, or from word 3 on when one
                    //is distrusted with bits of 25 dB-Hz or more (SNR 12.6),
                    //where they're read again in the next frame, further out
                    //than noise goes but 1 time in 3.5 million. A new
                    //ephemeris (every 2 hours) changes words 3 to 10, their
                    //parity and the next words' polarity, and 3 wrong bits in
                    //a 100 ms sum of 5 turn it over, which the PLL follows:
                    //with only the 40%, as it was, on the mini PC every GPS
                    //satellite's carrier had 3-9 cycles a second of jitter
                    //from then on. The TLM word and the HOW don't change with
                    //it, and forgetting them forgets every word (they're
                    //predicted from word 1 on): at 1, 2 and 3 wrong bits from
                    //30, 25 and 21 dB-Hz by the C/N0 estimate, a fading
                    //satellite lost a fifth of its usable measurements)
                    const int word=(int)std::floor((bit_tsv-6.0*std::floor(bit_tsv/6.0))/0.6);
                    const bool sure=distrusted&&(word>=2)&&(rho>=12.6)&&(s_wiped<-std::max(0.0,5.0/std::sqrt(rho)-1.0)*wd_m1);
                    if(((wd_bad>=12)||sure)&&!predict_bit)
                    {
                        if(cfg.verbose)say(fmt("the predicted bits of the word at TOW %.1f were wrong: forgotten",bit_tsv));
                        lnav_predict.forget(bit_tsv);
                        wd_bad=-1000;
                    }
                }
                //(the 5 ms sums' faster loop doesn't sit still there; nor
                //can the pilot's phase be on C/A's false lock)
                if(pll_fast||slaved)fl_verified=true;
                else if(pll_phase_set&&!waiting)
                {
                    //(the first half second added up, then averaged over
                    //about a second)
                    const double keep=(fl_bits<25)?1.0:0.98;
                    fl_x=fl_x*keep+fl_h2*std::conj(fl_h1);
                    fl_mag=fl_mag*keep+std::abs(fl_h2)*std::abs(fl_h1);
                    fl_bits++;
                }
                fl_h1=fl_h2=0;
                //(25 Hz turns the halves 90 degrees: over 45 it's out by more
                //than 12.5 Hz, so it's on the false lock)
                if(!slaved&&(fl_bits>=25)&&(std::abs(fl_x)>0))
                {
                    const double f_err=std::arg(fl_x)/(2*PI*0.010);
                    if(std::abs(f_err)<=12.5)fl_verified=true;
                    //(only with a signal: the sums look locked and the
                    //products agree. On noise the angle is anything, and the
                    //phase lock checks see it's gone)
                    else if(pll_recent_ok()&&(std::abs(fl_x)>=0.4*fl_mag))
                    {
                        if(cfg.verbose)say(fmt("the bit PLL is %.0f Hz out (a false lock): moved the carrier there",f_err));
                        freq_step-=f_err;
                        pll_phase_set=false;
                        nco_rate=0;
                        fl_x=0;
                        fl_mag=0;
                        fl_bits=0;
                        fl_verified=false;
                        pll_bad_reset(T);
                        reset_lock_test(T);
                        lock_id++;
                        forget_half(t);
                    }
                }
            }
        }
        const bool wiped=(bit_sym!=0)&&(wipe_pol!=0);
        pll_acc+=wiped?z*(double)(bit_sym*wipe_pol):z;
        bit_in_sum+=z;
        if(!wiped)sum_known=false;
        if(bit_sym==0)sum_bits_known=false;
        pll_n++;
        //a sum ends with Tc points (5 or 20, within a bit) or, wiped on the
        //slow loop, with Tk ms of whole bits
        const bool long_sum=!pll_fast&&sum_known&&(wipe_pol!=0)&&(Tk>20);
        if(long_sum?((pn==19)&&(pll_n>=Tk)):((pll_n==Tc)&&((pn%Tc)==Tc-1)))close_sum();
    }
    if(lost)
    {
        units.clear();
        lock_id++;
        if(aid_active)
        {
            //the prediction keeps the frequency and the bits are where they
            //were: take the phase from the next sum and wait for the signal
            if(cfg.verbose)say("lost the bit PLL's phase: following the receiver's Doppler and waiting for the signal");
            if(good_loop_freq_set)loop_freq=good_loop_freq;
            nco_rate=0;
            pll_phase_set=false;
            pll_bad_reset(T);
            if(lost_at<0)lost_at=t;
            coasting=true;
            forget_half(t);
        }
        else
        {
            if(cfg.verbose)say("lost the bit PLL's phase lock: holding the frequency to start it again");
            enter_hold(t,(t-bit_pll_since)>2);
        }
    }
}

void FastChannel::acquire_galileo(const std::vector<cd> &points,long long first_index,double t,double &freq_step,bool &failed)
{
    //with the NCO held at the search's frequency: the pilot is -CS25 on the
    //carrier, so wiped with each of CS25's 25 phases its 4 ms points are
    //coherent over CS25's 100 ms, and an FFT of those 25 points (zero padded
    //to 64) covers +-125 Hz, the search's error. The powers add up over the
    //100 ms segments, tried after 0.3, 0.6, 1.2 and 2.4 s. The peak gives the
    //CS25 phase, the frequency and the carrier phase: no squaring loss
    //(BeiDou B1C: 10 ms points, so 20 of them make 200 ms (+-25 Hz with
    //the prediction's frequency); its secondary code's 1800 phases, or just
    //the one the receiver's prediction puts it at)
    const bool bds=sig.secondary_is_frame;
    const int L=sig.acq_segment_prns,F=64;
    if(bds&&(acq_c0_pred<0))
    {
        long long c0;
        if(hint_sec_phase(cur_block_end,c0))acq_c0_pred=c0;
    }
    const int P=(bds&&(acq_c0_pred>=0))?1:sec_len;//phases tried
    auto phase_of=[&](int q)->long long{return (P==1)?acq_c0_pred:q;};
    if(acq_first_index<0)acq_first_index=first_index;
    acq_points.insert(acq_points.end(),points.begin(),points.end());
    if((int)acq_power.size()!=P*F)
    {
        //(restart_predicted: B1C's or L1C's phase from a prediction that came
        //after the start, as one does after a start from the prediction
        //(which used up its hint): tried from 3 segments, as one there from
        //the start, not from the 12 that all 1800 need)
        if(cfg.restart_predicted&&(P==1))acq_try=0;
        acq_power.assign(P*F,0);
        acq_last.assign(P*F,cd(0,0));
        acq_segments=0;
        acq_points.erase(acq_points.begin(),acq_points.end()-std::min(acq_points.size(),points.size()));
        acq_first_index=first_index;
    }
    if(acq_fft_size!=F)
    {
        acq_fft.init_mixed_radix(F);
        acq_fft_size=F;
    }
    std::vector<cd> y(F);
    while((int)acq_points.size()-L*acq_segments>=L)
    {
        const int s0=L*acq_segments;
        const long long idx0=acq_first_index+s0;
        for(int q=0;q<P;q++)
        {
            const long long c0=phase_of(q);
            std::fill(y.begin(),y.end(),cd(0,0));
            for(int j=0;j<L;j++)y[j]=acq_points[s0+j]*sec_w(idx0+j,c0);
            acq_fft.fft(y.data(),F);
            for(int i=0;i<F;i++)
            {
                acq_power[q*F+i]+=std::norm(y[i]);
                acq_last[q*F+i]=y[i];
            }
        }
        acq_last_index=idx0;
        acq_segments++;
    }
    static const int tries[]={3,6,12,24};
    //(all 1800 of B1C's secondary code phases, with no prediction: 20 of
    //its chips fit a wrong phase too well, so 12 segments at least)
    if((P>25)&&(acq_try==0))acq_try=2;
    if(acq_try>=4)return;
    if(acq_segments<tries[acq_try])return;
    acq_try++;
    //(a lost signal that the NCO follows the prediction for is waited for:
    //the search starts again)
    const bool waiting=aid_active&&(lost_at>=0)&&(t-lost_at<cfg.aided_coast_s);
    int best=0;
    for(int i=1;i<P*F;i++)if(acq_power[i]>acq_power[best])best=i;
    const int qb=best/F,mb=best%F;
    const long long c0=phase_of(qb);
    double noise=0;
    int nn=0;
    for(int i=0;i<P*F;i++)
    {
        if(i/F==qb)
        {
            int d=std::abs(i%F-mb);
            d=std::min(d,F-d);
            if(d<=4)continue;
        }
        noise+=acq_power[i];
        nn++;
    }
    noise/=std::max(1,nn);
    double ratio=acq_power[best]/std::max(noise,1e-300);
    //(all of B1C's 1800 phases: the best has to stand out from the best of
    //every other phase too, 3 dB, or it isn't sure)
    if(P>25)
    {
        double other=0;
        for(int i=0;i<P*F;i++)if(i/F!=qb)other=std::max(other,acq_power[i]);
        if(acq_power[best]<2*other)ratio=0;
    }
    //(the phases by about L independent frequencies)
    if(ratio<peak_threshold(acq_segments,(double)P*L,1e-3))
    {
        if(acq_try>=4)
        {
            if(waiting)
            {
                const double keep=lost_at;
                start_acquire(t+(double)spc/cfg.Fs);
                lost_at=keep;
            }
            else failed=true;
        }
        return;
    }
    const double a=std::sqrt(acq_power[qb*F+(mb+F-1)%F]),b=std::sqrt(acq_power[best]),c=std::sqrt(acq_power[qb*F+(mb+1)%F]);
    const double den=a-2*b+c;
    const double dm=(den<0)?0.5*(a-c)/den:0;
    const double ms=(mb>=F/2)?mb-F:mb;
    const double T4=1.0/sig.prns_per_second;
    const double delta=(ms+dm)/(F*T4);//Hz
    //the carrier phase: the last segment's sum at the peak bin is
    //A exp(i(phi0+12a)) sin(25a/2)/sin(a/2) with a=2 pi (delta T4-ms/F) and
    //phi0 the phase of its first point. From there it turns at delta, and
    //from the next block the frequency is put right
    const double aa=2*PI*(delta*T4-ms/F);
    const double phi0=std::arg(acq_last[best])-0.5*(L-1)*aa;
    const long long next_idx=first_index+(long long)points.size();
    const double phi_next=phi0+2*PI*delta*T4*(double)(next_idx-acq_last_index);
    freq_step=-delta;
    cs_chip0=c0;
    if(cfg.verbose)
    {
        char buf[160];
        snprintf(buf,sizeof(buf),"%s and the carrier found %.1f Hz from the search's frequency (%.1f dB over the noise in %.1f s)",bds?"the secondary code":"CS25",-delta,10*std::log10(ratio),acq_segments*L*T4);
        say(buf);
    }
    const double t_next=t+(double)spc/cfg.Fs;
    lock_id++;
    lost_at=-1;
    coasting=false;
    if(coherent_points>0)
    {
        pilot=true;
        mode=Carrier::Pilot;
        mode_start=t_next;
        if(cfg.carrier_kf)kf_start(0.05,1);
        pll_phase=phi_next/(2*PI);
        pll_acc=0;
        pll_n=0;
        pll_warmup=0;
        pll_prev=0;
        fz_t=fz_gone_t=fz_pow=fz_pts=0;
        dd_t=dd_weak_t=0;
        dd_pts_n=0;
        fz_coh=0;
        fz_run.clear();
        fz_now=false;
        pll_fast=st.cn0>=cfg.pll_fast_cn0;
        pll_fast_since=t_next;
        pll_bad_reset((pll_fast?1:coherent_points)*T4);
        pll_recent_max=0.2;
        reset_lock_test((pll_fast?1:coherent_points)*T4);
    }
    else
    {
        //only the Costas loop (--gal-coherent-ms 0)
        mode=Carrier::Costas;
        mode_start=t_next;
        carrier_tracker.phase_offset=phi_next/(2*PI);
        carrier_tracker.frequency_offset=0;
        carrier_tracker_fast_points.phase_offset=0;
        carrier_tracker_fast_points.frequency_offset=0;
        set_carrier_loops(true);
        reset_lock_test(T4);
    }
}

void FastChannel::fill_observables(Measurement &meas,double block_freq,long long sample) const
{
    //the received carrier phase at baseband is theta=phi-N where N is the
    //carrier NCO phase (the mixer multiplies by exp(2 pi i N)) and phi the
    //tracker's phase. The tuner offset is taken off so it's relative to L1,
    //and RINEX phase has the sign of the range: L=-theta-tuner*t
    const double Fs=cfg.Fs;
    const double tuner=cfg.tuner_frequency_offset_for_carrier_aiding;
    const double N=nco_whole+carrier_freq_phase_remainder+block_freq/Fs;
    double phi;
    bool half=false;
    if(sig.has_pilot)
    {
        phi=pilot?pll_phase:carrier_tracker.phase_offset;
        half=pilot;
    }
    else
    {
        //the Costas loop (or the bit PLL, which has the same half cycle
        //ambiguity) is half a cycle out when the bits aren't inverted (the
        //replica is +1 for a 1 chip, a bit is 1 if its sum is positive).
        //Real satellites bear it out: on the 26 November recording G01's,
        //G28's and J03's L1C pilots (in phase with P(Y)) were a quarter cycle
        //from C/A's the way RINEX 3.04 Table A23 has it (+1/4 aligns L1L to
        //L1C) within 0.002 cycles; taken the other way round they were half a
        //cycle out
        phi=(mode==Carrier::BitPll)?pll_phase:carrier_tracker.phase_offset;
        if(gps_inverted==0)phi-=0.5;
        half=(gps_inverted>=0)&&((mode==Carrier::BitPll)||(mode==Carrier::Costas));
        //(on its L1C pilot's carrier, set_pilot_ref: the pilot's phase a
        //quarter cycle round, its half cycle known)
        double c=0;
        if(pref_block&&pref_at(sample,c))
        {
            phi=N-tuner*(double)(sample-1)/Fs-(c+0.25)-pref_k;
            half=true;
            meas.pilot_carrier=true;
        }
    }
    meas.carrier=N-phi-tuner*(double)(sample-1)/Fs;
    meas.doppler=tuner-block_freq;
    meas.cn0=st.cn0;
    meas.lock_id=lock_id;
    meas.half_cycle=half;
}

}
