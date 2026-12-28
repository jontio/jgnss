#include "sample_numbering.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace gnss {

SampleNumbering::Step SampleNumbering::step(unsigned int first,unsigned int n,double now,bool reset)
{
    if(!started)
    {
        started=true;
        t0=now;
        accounted=0;
        have_next=false;
        base=0;
        base_have=false;
        sec_have=false;
        pending=false;
    }
    Step st;
    //(the lag of what's been received behind the time, before these samples)
    auto lag=[&]{return (now-t0)*fs-(double)accounted;};
    //(whether the clock leaves room for the samples the jump says were lost:
    //the time's stayed ahead by at least half of it. A jump of at most four
    //callbacks is about the clock's resolution: the numbers are taken as
    //they are)
    auto clock_agrees=[&]{return (pend.jump<=4LL*(long long)pend.n)||(pend_min>=0.5*(double)pend.jump);};
    if(reset)
    {
        //(after a reset the API's numbers start again: a jump being decided
        //is, by what's been seen)
        if(pending)decide(clock_agrees(),false,st);
        have_next=false;
    }
    if(pending)
    {
        //(how far past the old count, mod 2^32)
        const long long past_old=(long long)(unsigned int)(first-pend_old_next);
        if(first==next_num)
        {
            //(the jumped count goes on)
            pend_min=std::min(pend_min,lag()-base);
            if(!clock_agrees())decide(false,false,st);
            else if(now-pend.t>=window_s)decide(true,false,st);
        }
        else if(past_old<pend.jump)
        {
            //back to the old count (and any further jump is from there)
            decide(false,true,st);
            next_num=pend_old_next;
        }
        else decide(clock_agrees(),false,st);//(a jump on from the jumped count, or back past the old one: this one decided by what's been seen)
    }
    if(have_next&&(first!=next_num))
    {
        //(unsigned: the numbers wrap round at 2^32, 9 minutes at 8 MS/s)
        const long long jump=(long long)(unsigned int)(first-next_num);
        //(a jump of more than 10 s, or back, is the numbers starting again)
        if(jump<(long long)(10*fs))
        {
            pend=Decision();
            pend.t=now;
            pend.t_start=now-t0;
            pend.first=first;
            pend.expected=next_num;
            pend.n=n;
            pend.jump=jump;
            pend_old_next=next_num;
            pend_min=lag()-base;
            //(the clock can say no at once; yes takes the callbacks after)
            if(clock_agrees())pending=true;
            else decide(false,false,st);
        }
    }
    if(pending)
    {
        st.hold=true;
        pend_old_next+=n;
    }
    //(the lag as it is without the samples lost: once a jump's decided)
    else follow(now,lag());
    next_num=first+n;
    have_next=true;
    accounted+=(long long)n;
    return st;
}

void SampleNumbering::decide(bool fill,bool went_back,Step &st)
{
    pending=false;
    st.release=true;
    pend.filled=fill;
    pend.went_back=went_back;
    pend.ahead=pend_min;
    if(fill)
    {
        st.fill+=pend.jump;
        accounted+=pend.jump;
        filled_times++;
        filled+=pend.jump;
    }
    else
    {
        renumbered_times++;
        renumbered+=pend.jump;
        if(first_jumps.size()<12)first_jumps.push_back(pend);
    }
    made.push_back(pend);
}

void SampleNumbering::add(unsigned int first,std::vector<std::complex<float>> &&s,double now,bool reset,std::vector<Piece> &ready)
{
    const Step st=step(first,(unsigned int)s.size(),now,reset);
    if(st.release)
    {
        //(the zeros where the samples went missing: before the jump's callback)
        if(st.fill>0)
        {
            Piece z;
            z.zeros=st.fill;
            ready.push_back(std::move(z));
        }
        for(Piece &p:held)ready.push_back(std::move(p));
        held.clear();
    }
    Piece p;
    p.s=std::move(s);
    if(st.hold)held.push_back(std::move(p));
    else ready.push_back(std::move(p));
}

void SampleNumbering::flush(std::vector<Piece> &ready)
{
    for(Piece &p:held)ready.push_back(std::move(p));
    held.clear();
    pending=false;
}

long long SampleNumbering::held_samples() const
{
    long long k=0;
    for(const Piece &p:held)k+=(long long)p.s.size();
    return k;
}

void SampleNumbering::restart()
{
    have_next=false;
    started=false;
    pending=false;
    held.clear();
}

void SampleNumbering::follow(double now,double lag)
{
    //(down at once: the samples can't be handed over sooner than they're
    //made, so a lag less than the baseline is the baseline. A run's first
    //callbacks set it: the API hands a USB transfer's worth over at once,
    //the first of them a transfer later than the last)
    if(!base_have||(lag<base))
    {
        base=lag;
        base_have=true;
    }
    if(!sec_have)
    {
        sec_have=true;
        sec_t=now;
        sec_min=lag;
        return;
    }
    sec_min=std::min(sec_min,lag);
    const double dt=now-sec_t;
    if(dt>=1)
    {
        //(up towards this second's least, at most a drift's worth)
        const double step=follow_ppm*1e-6*fs*dt;
        base+=std::max(0.0,std::min(step,sec_min-base));
        sec_t=now;
        sec_min=lag;
    }
}

std::string SampleNumbering::describe_jumps() const
{
    std::string s;
    char buf[300];
    for(const Decision &j:first_jumps)
    {
        if(j.went_back)snprintf(buf,sizeof(buf),"  at %.3f s: sample number %u where %u was next (%u in the callback): a jump of %.1f ms, not filled: the numbers went back to the old count\n",
                                j.t_start,j.first,j.expected,j.n,1000.0*j.jump/fs);
        else snprintf(buf,sizeof(buf),"  at %.3f s: sample number %u where %u was next (%u in the callback): a jump of %.1f ms, not filled: the host's clock had the time only %.1f ms ahead\n",
                      j.t_start,j.first,j.expected,j.n,1000.0*j.jump/fs,1000.0*j.ahead/fs);
        s+=buf;
    }
    return s;
}

//---- NumberingReport

void NumberingReport::add(const SampleNumbering::Decision &d,double utc)
{
    Sum &s=d.filled?lost:kept;
    if(s.times==0)
    {
        s.from=utc;
        s.least=s.most=d.jump;
    }
    s.times++;
    s.samples+=d.jump;
    s.least=std::min(s.least,d.jump);
    s.most=std::max(s.most,d.jump);
    s.to=utc;
    if(d.went_back)s.went_back++;
}

std::string NumberingReport::when(double t) const
{
    char buf[64];
    if(since_start)snprintf(buf,sizeof(buf),"%.3f s into the input",t);
    else
    {
        //(UTC from the seconds since 1970: no time zone, no gmtime and its
        //shared buffer in the SDR's callback thread)
        const long long d=(long long)std::floor(t);
        const long long sod=((d%86400)+86400)%86400;
        snprintf(buf,sizeof(buf),"%02lld:%02lld:%02lld UTC",sod/3600,(sod/60)%60,sod%60);
    }
    return buf;
}

std::vector<std::string> NumberingReport::due(double now,bool all)
{
    std::vector<std::string> out;
    if((kept.times==0)&&(lost.times==0))return out;
    if(!all&&said_any&&(now-said_at<every_s))return out;
    auto ms=[&](long long samples)
    {
        const double v=1000.0*(double)samples/fs;
        char b[32];
        snprintf(b,sizeof(b),(v>=10)?"%.0f":(v>=1)?"%.1f":"%.2f",v);
        return std::string(b);
    };
    if(kept.times==1)
    {
        out.push_back(who+"'s sample numbering jumped by "+ms(kept.samples)+" ms at "+when(kept.from)+" but no time was lost: not filled ("+
                      (kept.went_back?"it went back to its count)":"by the host's clock)"));
    }
    else if(kept.times>1)
    {
        std::string by=(kept.least==kept.most)?"by "+ms(kept.most)+" ms each":"by "+ms(kept.least)+" to "+ms(kept.most)+" ms";
        out.push_back(who+"'s sample numbering jumped "+std::to_string(kept.times)+" times, "+by+", from "+when(kept.from)+" to "+when(kept.to)+
                      " but no time was lost: not filled ("+std::to_string(kept.went_back)+" went back to its count, "+
                      std::to_string(kept.times-kept.went_back)+" by the host's clock)");
    }
    if(lost.times==1)out.push_back(who+" lost "+ms(lost.samples)+" ms of samples at "+when(lost.from)+" (its numbering jumped and the host's clock agrees): filled with zeros");
    else if(lost.times>1)out.push_back(who+" lost "+ms(lost.samples)+" ms of samples in "+std::to_string(lost.times)+" gaps from "+when(lost.from)+" to "+when(lost.to)+
                                       " (its numbering jumped and the host's clock agrees): filled with zeros");
    said_any=true;
    said_at=now;
    kept=Sum();
    lost=Sum();
    return out;
}

}
