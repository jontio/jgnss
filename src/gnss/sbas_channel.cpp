#include "sbas_channel.h"
#include "signal_def.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace gnss {

//the Costas loop's error: the symbol's phase from the real axis either way up
static double costas(cd s)
{
    if(s==cd(0,0))return 0;
    double e=std::atan2(s.imag(),s.real());
    if(e>PI/2)e-=PI;
    else if(e<-PI/2)e+=PI;
    return e;
}

SbasChannel::SbasChannel(int prn,double Fs,double tuner_hz,long long first_sample):
    prn_(prn),Fs(Fs),tuner(tuner_hz),next_sample(first_sample)
{
    spc=(int)std::lround(Fs*0.004);
    buf.resize((size_t)spc);
    const std::vector<int> c=cacode(prn);
    std::vector<double> code_pm(c.size());
    for(size_t i=0;i<c.size();i++)code_pm[i]=2.0*(c[i]-0.5);
    corr.set_codes(code_pm,{});
    dec.on_message=[this](const std::vector<uint8_t> &bits,long long end_symbol)
    {
        long long s=-1;
        for(const auto &e:sym_end)if(e.first==end_symbol)
        {
            s=e.second;
            break;
        }
        messages++;
        if(on_message)on_message(bits,s);
    };
}

void SbasChannel::start(double f0,int chip,long long block_start)
{
    f=f0;
    f_int=f0;
    carr=0;
    const double doppler=tuner-f;
    code_rate=(1.023e6+(doppler-code_lo)/1540.0)/Fs;
    double c=std::fmod((double)(next_sample-(block_start+chip-1))*code_rate,1023.0);
    if(c<0)c+=1023;
    code=c;
    started=true;
    lost_=false;
    start_sample=next_sample;
    fill=0;
    have_prev=false;
    rp=re=rl=0;
    dumps=0;
    have_prev_p=false;
    pair_e[0]=pair_e[1]=0;
    pairing=-1;
    sym=0;
    sym_n=0;
    blk_err=0;
    blk_err_n=0;
    fll_err=0;
    fll_n=0;
    dll_e=dll_l=0;
    dll_n=0;
    syms.clear();
    cn0=pli=NAN;
    scale=0;
    bad_since=-1;
    was_locked=false;
    holding=false;
    repull=false;
    unlocked_since=-1;
    holds=0;
    dec.reset();
    sym_end.clear();
}

void SbasChannel::push(const cf *x,size_t n)
{
    if(!started||lost_)
    {
        next_sample+=(long long)n;
        return;
    }
    size_t i=0;
    while(i<n)
    {
        if(fill==0)buf_first=next_sample+(long long)i;
        const size_t k=std::min(n-i,(size_t)spc-fill);
        std::memcpy(buf.data()+fill,x+i,k*sizeof(cf));
        fill+=k;
        i+=k;
        if(fill==(size_t)spc)
        {
            process_block(buf.data(),buf_first);
            fill=0;
            if(lost_)break;
        }
    }
    next_sample+=(long long)n;
}

void SbasChannel::skip(size_t n)
{
    next_sample+=(long long)n;
    if(started)lost_=true;
}

void SbasChannel::process_block(const cf *a,long long first)
{
    const double f_blk=f,rate_blk=code_rate;
    BlockCorrelator::Input in;
    in.x=a;
    in.n=spc;
    in.carrier_step=f_blk/Fs;
    in.carrier_phase0=carr;
    in.code_phase0=code;
    in.code_step=rate_blk;
    in.have_prev=have_prev;
    in.code_prev=code_prev;
    in.fast_len=spc+1;
    in.n_fast=0;
    in.very=0;
    corr.run(in);
    //(a code period that started right at the block's first sample)
    if(have_prev&&((code-last_end_mod)<-1023.0/2))dump(first);
    for(const BlockCorrelator::Piece &pc:corr.pieces)
    {
        rp+=pc.s.p;
        re+=pc.s.e;
        rl+=pc.s.l;
        if(pc.end<spc)dump(first+pc.end);
    }
    have_prev=true;
    last_end_mod=corr.last_code_phase;
    code_prev=corr.last_code;
    //the NCOs on by the block, at the rates it had
    carr+=f_blk/Fs*spc;
    carr-=std::floor(carr);
    code=std::fmod(code+rate_blk*spc,1023.0);

    //---- the carrier: FLL to pull in, then the PLL (with a little FLL)
    const double t=seconds();
    //(the FLL only to pull in, the first 2 s: after that its 1 ms products
    //are mostly noise under about 35 dB-Hz, and at 31 dB-Hz kicked the
    //frequency about by a hertz a second, until the PLL lost its phase with
    //the signal still there. In a dip the frequency's held: the PLL's
    //integrator stays where it was, its proportional part following the
    //phase. With the signal there but the phase lost, the PLL pulls in again
    //with its wide bandwidth)
    if((fll_n>0)&&(t<2))
    {
        const double fe=fll_err/fll_n;
        const double g=(t<fll_s)?0.03:0.005;
        f_int-=g*fe;
        f=f_int;
    }
    if((t>=fll_s)&&(blk_err_n>0))
    {
        const double e=blk_err/blk_err_n;
        const double bn=((t<2)||repull)?pll_wide:pll_narrow;
        const double wn=bn/0.53,T=spc/Fs;
        const double kp=2*0.707*wn/(2*PI),ki=wn*wn*T/(2*PI);
        if(!holding)f_int-=ki*e;
        f=f_int-kp*e;
    }
    blk_err=0;
    blk_err_n=0;
    fll_err=0;
    fll_n=0;
    //---- the code: follows the carrier, and early minus late every 20 ms
    //(a sample either side: 0.25 chips apart at 8 MS/s)
    code_rate=(1.023e6+(tuner-f-code_lo)/1540.0)/Fs;
    if(dll_n>=20)
    {
        //(held in a dip: the code follows the carrier, a GEO's hardly changes)
        if(!holding&&(dll_e+dll_l>0))
        {
            const double d=(dll_e-dll_l)/(dll_e+dll_l);//>0: the signal is earlier
            code+=0.1*d*code_rate;
            if(code<0)code+=1023;
            if(code>=1023)code-=1023;
        }
        dll_e=dll_l=0;
        dll_n=0;
    }

    //---- C/N0 and lock from the last second of symbols, every 0.5 s
    if((syms.size()>=250)&&((dumps%500)<4))
    {
        double m2=0,m4=0,si=0,sq=0;
        for(const cd &s:syms)
        {
            const double p=std::norm(s);
            m2+=p;
            m4+=p*p;
            si+=s.real()*s.real();
            sq+=s.imag()*s.imag();
        }
        m2/=syms.size();
        m4/=syms.size();
        const double pd=std::sqrt(std::max(2*m2*m2-m4,0.0)),pn=m2-pd;
        cn0=((pd>0)&&(pn>0))?10*std::log10(pd/(pn*0.002)):NAN;
        pli=(si+sq>0)?(si-sq)/(si+sq):NAN;
        //before it's locked: lost when low for 3 s (after the first 3).
        //After: held while low (faded), pulled in again when the signal's
        //there (its C/N0, from the symbols' size, whatever their phase) but
        //the phase has gone for 2 s; lost after hold_s of either
        if(pli>=0.5)was_locked=true;
        const bool weak=!(cn0>=hold_cn0),unlocked=!(pli>=hold_pli);
        const bool bad=was_locked?(weak||unlocked):(!(cn0>=lost_cn0)||!(pli>=lost_pli));
        if(!bad)
        {
            bad_since=-1;
            unlocked_since=-1;
            holding=repull=false;
        }
        else
        {
            if(bad_since<0)bad_since=t;
            if(was_locked)
            {
                if(!weak)
                {
                    if(unlocked_since<0)unlocked_since=t;
                    if(t-unlocked_since>=2)repull=true;
                }
                else
                {
                    unlocked_since=-1;
                    repull=false;
                }
                if(!holding&&!repull)holds++;
                holding=!repull;
            }
            if((t>3)&&(t-bad_since>(was_locked?hold_s:3)))lost_=true;
        }
    }
}

void SbasChannel::dump(long long end_sample)
{
    const cd p=rp,e=re,l=rl;
    rp=re=rl=0;
    const long long k=dumps++;
    dll_e+=std::abs(e);
    dll_l+=std::abs(l);
    dll_n++;
    if(have_prev_p)
    {
        //the frequency from this period and the last, squared (the data
        //doesn't change it): 2 x 2 pi f x 1 ms
        cd x=p*std::conj(prev_p);
        x*=x;
        if(x!=cd(0,0))
        {
            fll_err+=std::arg(x)/(2*2*PI*0.001);
            fll_n++;
        }
        //the power of the pair (k-1, k), a symbol of pairing (k-1)&1
        const int par=(int)((k-1)&1);
        pair_e[par]=pair_e[par]*0.998+std::norm(p+prev_p);
    }
    prev_p=p;
    have_prev_p=true;
    //the symbols' edges: after 0.6 s (at 32 dB-Hz the right pairing has 1.3
    //to 1.6 times the power), and again every half second if the other
    //pairing has clearly more
    if((pairing<0)&&(dumps>=600))pairing=(pair_e[0]>=pair_e[1])?0:1;
    else if((pairing>=0)&&(dumps%500==0)&&!holding&&(pair_e[1-pairing]>1.3*pair_e[pairing]))
    {
        pairing=1-pairing;
        sym_n=0;
    }
    if(pairing<0)
    {
        blk_err+=costas(p);
        blk_err_n++;
        return;
    }
    if((int)(k&1)==pairing)
    {
        sym=p;
        sym_n=1;
    }
    else if(sym_n==1)
    {
        sym+=p;
        sym_n=0;
        symbol(sym,end_sample);
    }
}

void SbasChannel::symbol(cd s,long long end_sample)
{
    blk_err+=costas(s);
    blk_err_n++;
    syms.push_back(s);
    if(syms.size()>500)syms.pop_front();
    //the decoder's symbols about 1 (it's a sum of products, so the scale
    //only matters for floats)
    const double pw=std::norm(s);
    scale=(scale==0)?pw:0.99*scale+0.01*pw;
    const float soft=(float)(s.real()/std::sqrt(std::max(scale,1e-300)));
    sym_end.push_back({dec.symbols(),end_sample});
    if(sym_end.size()>1500)sym_end.pop_front();
    dec.add_symbol(soft);
}

SbasChannel::Status SbasChannel::status() const
{
    Status s;
    s.tracking=started&&!lost_;
    s.locked=s.tracking&&(pli>=0.5);
    s.cn0=cn0;
    s.pli=pli;
    s.freq=f;
    s.messages=messages;
    s.seconds=started?seconds():0;
    s.holding=holding;
    s.holds=holds;
    return s;
}

}
