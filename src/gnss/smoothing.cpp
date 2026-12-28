#include "smoothing.h"
#include "types.h"

#include <algorithm>
#include <cmath>

namespace gnss {

double HatchFilter::update(double C,double L,int lock_id,bool half_cycle,double t_rx,long long sample,double Fs,
                           int max_n,long long max_step,double common_rate,double iono_rate,double reset_m,
                           double shift_m,double shift_s)
{
    const double lambda=SPEED_OF_LIGHT/1575.42e6;
    double Cs=C;
    const bool usable=(max_n>1)&&std::isfinite(L);
    bool restart=!usable||!std::isfinite(C_s)||(lock!=lock_id)||(half!=half_cycle)||
                 (sample_last<0)||((sample-sample_last)>max_step);
    if(!restart)
    {
        const double dt=(double)(sample-sample_last)/Fs;
        const double jump=(t_rx-t_rx_last)-dt;
        double pred=C_s+lambda*(L-L_last)+SPEED_OF_LIGHT*jump+common_rate*dt;
        if(std::isfinite(iono_rate))pred+=2*iono_rate*dt;
        if(std::abs(C-pred)>reset_m)restart=true;
        else
        {
            //(the code moved against the carrier and stayed: the smoothing
            //starts again, from the raw pseudoranges now. Shortening it
            //instead kept the old level for long: the window grows again
            //at once, so a third of it was left 10 s on)
            const double a=(shift_s>0)?std::min(1.0,dt/shift_s):0;
            d_mean+=a*((C-pred)-d_mean);
            if((shift_s>0)&&(std::abs(d_mean)>shift_m)&&(n*dt>shift_s))
            {
                restart=true;
                shifts++;
            }
            else
            {
                n=std::min(n+1,max_n);
                Cs=C/n+pred*(n-1.0)/n;
            }
        }
    }
    if(restart)
    {
        n=1;
        d_mean=0;
    }
    C_s=usable?Cs:NAN;
    L_last=L;
    t_rx_last=t_rx;
    sample_last=sample;
    lock=lock_id;
    half=half_cycle;
    return Cs;
}

void CmcMonitor::reset()
{
    lock=-1;
    half=false;
    t_last=NAN;
    y_ref=NAN;
    common_acc=0;
    iono_acc=0;
    s=NAN;
    n=0;
    next_t=NAN;
    pts.clear();
    raw.clear();
    next_fast=NAN;
}

void CmcMonitor::update(double C,double L,int lock_id,bool half_cycle,double t,int max_n,double max_gap_s,
                        double common_rate,double iono_rate,double window_s)
{
    const double lambda=SPEED_OF_LIGHT/1575.42e6;
    const bool restart=(lock!=lock_id)||(half!=half_cycle)||!std::isfinite(t_last)||(t-t_last>max_gap_s)||(t<t_last);
    if(!std::isfinite(C)||!std::isfinite(L))
    {
        reset();
        return;
    }
    if(restart)
    {
        reset();
        lock=lock_id;
        half=half_cycle;
    }
    else
    {
        const double dt=t-t_last;
        common_acc+=common_rate*dt;
        if(std::isfinite(iono_rate))iono_acc+=2*iono_rate*dt;
    }
    t_last=t;
    const double y_raw=C-lambda*L-common_acc-iono_acc;
    if(!std::isfinite(y_ref))y_ref=y_raw;
    double y=y_raw-y_ref;
    //(a gross error: start again. A big multipath swing or a slip the lock
    //id missed is left in, to show as variance and lower its weight)
    if(std::isfinite(s)&&(std::abs(y-s)>300))
    {
        reset();
        lock=lock_id;
        half=half_cycle;
        t_last=t;
        y_ref=C-lambda*L;
        y=0;
    }
    //(the noise: the change over 2 s and over 30 s, every second)
    raw.push_back({t,y});
    while(!raw.empty()&&(raw.front().first<t-31))raw.pop_front();
    if(!std::isfinite(next_fast)||(t>=next_fast))
    {
        next_fast=t+1;
        auto add=[&](double lag,int keep,double &s2,int &n)
        {
            for(const auto &r:raw)
            {
                const double back=t-r.first;
                if(back<lag-0.5)break;
                if(back>lag+0.5)continue;
                const double d=y-r.second;
                n=std::min(n+1,keep);
                s2=(n==1)?0.5*d*d:s2+(0.5*d*d-s2)/n;
                break;
            }
        };
        add(2,60,fast_s2,fast_n);
        add(30,300,slow_s2,slow_n);
    }
    const int full=std::max(max_n,1);
    n=std::min(n+1,full);
    s=(n==1)?y:s+(y-s)/n;
    if(n<full)return;
    if(!std::isfinite(next_t)||(t>=next_t))
    {
        pts.push_back({t,s});
        next_t=t+1;
    }
    while(!pts.empty()&&(pts.front().first<t-window_s))pts.pop_front();
}

double CmcMonitor::span() const
{
    return (pts.size()<2)?0:pts.back().first-pts.front().first;
}

double CmcMonitor::variance(double min_s) const
{
    const size_t N=pts.size();
    if((N<10)||(span()<min_s))return NAN;
    //a straight line fit about the middle
    const double t0=pts.front().first;
    double st=0,sy=0,stt=0,sty=0;
    for(const auto &p:pts)
    {
        const double tt=p.first-t0;
        st+=tt;
        sy+=p.second;
        stt+=tt*tt;
        sty+=tt*p.second;
    }
    const double den=N*stt-st*st;
    if(den<=0)return NAN;
    const double b=(N*sty-st*sy)/den,a=(sy-b*st)/N;
    double ss=0;
    for(const auto &p:pts)
    {
        const double r=p.second-(a+b*(p.first-t0));
        ss+=r*r;
    }
    return ss/(N-2);
}

}
