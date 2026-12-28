#include "input_check.h"

#include <algorithm>
#include <cstring>

namespace gnss {

static inline uint32_t sample_key(const cf &x)
{
    const float *f=reinterpret_cast<const float*>(&x);
    uint32_t a,b;
    std::memcpy(&a,f,4);
    std::memcpy(&b,f+1,4);
    uint64_t h=(((uint64_t)a<<32)|b)*0x9E3779B97F4A7C15ull;
    return (uint32_t)(h>>32);
}

RepeatFinder::RepeatFinder(double Fs,double max_lag_s,double min_len_s)
{
    max_lag=(long long)(max_lag_s*Fs+0.5);
    min_len=(long long)(min_len_s*Fs+0.5);
    //(room for a copy as long as the lag and the check windows)
    size_t want=(size_t)(2*max_lag+(1<<16));
    size_t size=1;
    while(size<want)size<<=1;
    hist.assign(size,cf(0,0));
    keys.assign(size,0);
    mask=size-1;
}

void RepeatFinder::reset()
{
    started=false;
    seen.clear();
    open.clear();
    covered_until=-1;
}

bool RepeatFinder::same(long long a,long long b) const
{
    const cf &x=at(a),&y=at(b);
    return std::memcmp(&x,&y,sizeof(cf))==0;
}

void RepeatFinder::close(const Open &o)
{
    if(o.end-o.first>=min_len)found.push_back({o.first,o.end-o.first,o.lag});
}

void RepeatFinder::look_at_anchor(long long a)
{
    uint64_t fp=0xcbf29ce484222325ull;
    for(int k=0;k<8;k++)fp=(fp^keys[(size_t)(a+k)&mask])*0x100000001b3ull;
    auto it=seen.find(fp);
    const bool inside=a<covered_until;
    if(!inside&&(it!=seen.end()))
    {
        const long long j=it->second;
        const long long L=a-j;
        if((L>=64)&&(L<=max_lag)&&(j>=oldest))
        {
            bool ok=true,varied=false;
            for(int k=0;(k<64)&&ok;k++)
            {
                ok=same(a+k,j+k);
                if(!same(a+k,a))varied=true;
            }
            //(a run of one value, zeros from a program that zero fills, is
            //not a copy)
            if(ok&&varied)
            {
                long long s0=a;
                while((s0-1-L>=oldest)&&same(s0-1,s0-1-L))s0--;
                long long e=a+64;
                while((e<next)&&same(e,e-L))e++;
                Open o{s0,e,L};
                if(e<next)close(o);
                else open.push_back(o);
                covered_until=e;
            }
        }
    }
    seen[fp]=a;
}

void RepeatFinder::add(const cf *x,size_t n,long long first)
{
    if(!started||(first!=next))
    {
        reset();
        started=true;
        next=first;
        oldest=first;
        last_prune=first;
    }
    const long long cap=(long long)hist.size();
    for(size_t j=0;j<n;j++)
    {
        const long long s=next;
        hist[(size_t)s&mask]=x[j];
        keys[(size_t)s&mask]=sample_key(x[j]);
        next++;
        if(next-oldest>cap)oldest=next-cap;
        //copies being followed
        for(size_t i=0;i<open.size();)
        {
            Open &o=open[i];
            if((o.end==s)&&same(s,s-o.lag)&&(o.end-o.first<cap/2))
            {
                o.end++;
                covered_until=std::max(covered_until,o.end);
                i++;
            }
            else if(o.end<=s)
            {
                close(o);
                open.erase(open.begin()+(long long)i);
            }
            else i++;
        }
        //the anchor 63 samples back now has its whole check window
        const long long a=s-63;
        if((a>=oldest)&&((keys[(size_t)a&mask]&1023u)==0))look_at_anchor(a);
    }
    if(next-last_prune>max_lag)
    {
        const long long too_old=next-max_lag-128;
        for(auto it=seen.begin();it!=seen.end();)
        {
            if(it->second<too_old)it=seen.erase(it);
            else ++it;
        }
        last_prune=next;
    }
}

void RepeatFinder::finish()
{
    for(const Open &o:open)close(o);
    open.clear();
}

long long RepeatFinder::final_before() const
{
    //a copy found from now on starts within an anchor spacing or so of where
    //the anchors are looked at (63 samples back), and blanks its earlier copy
    //up to max_lag before that
    long long f=next-63-8192-max_lag;
    for(const Open &o:open)f=std::min(f,o.first-o.lag);
    return f;
}

}
