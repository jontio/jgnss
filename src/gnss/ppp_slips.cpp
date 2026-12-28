#include "ppp_slips.h"
#include "types.h"

#include <algorithm>
#include <cmath>

namespace gnss {

static const double GF_BASE=0.05;              //(m, the geometry-free threshold at the zenith)
static const double GF_CAP=0.16;               //(m, its low-elevation limit, 3.2 times the base)
static const double GF_GLITCH=5.0;             //(m, beyond this a geometry-free difference is a data glitch)
static const double MW_MIN_CYCLES=4.0;         //(wide-lane cycles, the MW threshold's floor)
static const double MW_SIGMA=4.0;              //(multiples of the MW window's scatter)
static const int MW_MIN_COUNT=3;               //(values in the window before the MW test runs)
static const double MW_RESTART_SETTLE=300.0;   //(s after a module restart that the codes are still
                                               //settling: the design's five minutes, four observed)

//(the geometry-free phase's threshold at elevation el_deg, m: GF_BASE at
//the zenith, growing as 1/sin(el) as the elevation falls since the
//ionosphere and multipath do, and no more than GF_CAP from 18 degrees down.
//the cap is what keeps a one cycle L1 slip (0.190 m) above the threshold at
//every elevation, so no satellite loses a small slip because it is low.
//unknown elevation (NaN) takes the base: a missed slip corrupts its whole
//arc, while a false break costs only that arc's data. an elevation at or
//below the horizon takes the cap)
static double gf_threshold(double el_deg)
{
    if(!std::isfinite(el_deg))return GF_BASE;
    const double s=std::sin(el_deg*PI/180.0);
    if(!(s>0))return GF_CAP;
    return std::min(GF_CAP,std::max(GF_BASE,GF_BASE/s));
}

//(Melbourne-Wubbena, wide-lane cycles: the wide-lane phase less the
//narrow-lane code over the wide-lane wavelength. the codes' ionosphere and
//geometry cancel the phases' (Blewitt 1990, 3))
static double melbourne_wubbena(double l1,double l2,double c1,double c2,double f1,double f2)
{
    const double lw=(f1*l1-f2*l2)/(f1-f2);
    const double pw=(f1*c1+f2*c2)/(f1+f2);
    return lw-pw*(f1-f2)/SPEED_OF_LIGHT;
}

void PppSlips::clear()
{
    have_prev=false;
    half_prev=false;
    t_prev=0;
    gf_prev=0;
    gf_prev2=0;
    gf_n=0;
    mw_n=0;
    mw_pos=0;
}

void PppSlips::reset()
{
    clear();
}

void PppSlips::mw_push(double mw)
{
    mw_hist[mw_pos]=mw;
    mw_pos=(mw_pos+1)%MW_N;
    if(mw_n<MW_N)mw_n++;
}

double PppSlips::mw_mean() const
{
    const int first=(mw_n<MW_N)?0:mw_pos;
    double sum=0;
    for(int k=0;k<mw_n;k++)sum+=mw_hist[(first+k)%MW_N];
    return sum/mw_n;
}

double PppSlips::mw_scatter(double mean) const
{
    if(mw_n<2)return 0;
    const int first=(mw_n<MW_N)?0:mw_pos;
    double ss=0;
    for(int k=0;k<mw_n;k++)
    {
        const double d=mw_hist[(first+k)%MW_N]-mean;
        ss+=d*d;
    }
    return std::sqrt(ss/(mw_n-1));
}

bool PppSlips::at(const PppSlipInput &in)
{
    //(without both phases and two different finite frequencies no
    //combination exists. the arc ends here and the next usable epoch starts
    //it: the state is cleared rather than started, so a missing band can't
    //bridge two arcs)
    if(!std::isfinite(in.t)||!std::isfinite(in.l1)||!std::isfinite(in.l2)||
       !std::isfinite(in.f1)||!std::isfinite(in.f2)||(in.f1<=0)||(in.f2<=0)||(in.f1==in.f2))
    {
        clear();
        return true;
    }
    const double gf=(SPEED_OF_LIGHT/in.f1)*in.l1-(SPEED_OF_LIGHT/in.f2)*in.l2;
    const double interval=(std::isfinite(in.interval)&&(in.interval>0))?in.interval:30.0;
    const bool have_mw=std::isfinite(in.c1)&&std::isfinite(in.c2);
    const double mw=have_mw?melbourne_wubbena(in.l1,in.l2,in.c1,in.c2,in.f1,in.f2):0;
    //(the codes' jump after a module restart: while they settle the MW test
    //is off. NAN (no restart known) leaves it on, the old behaviour)
    const bool mw_settled=!std::isfinite(in.since_restart)||(in.since_restart>=MW_RESTART_SETTLE);
    const bool half_change=have_prev&&(in.half_cycle!=half_prev);
    bool start=false,glitch=false;
    if(!have_prev)
    {
        start=true;
    }
    else if(in.lli||half_change||!(in.t>t_prev)||(in.t-t_prev>1.5*interval))
    {
        //(the receiver's own flags (loss of lock, or a changed half-cycle
        //ambiguity), a time that doesn't advance (a duplicate or restored
        //epoch), or a gap longer than 1.5 nominal epochs)
        start=true;
    }
    else
    {
        //(geometry-free: the last two epochs' trend predicts this one, so
        //the smooth ionosphere and the receiver antenna's phase centre
        //variation cancel. two values are needed, so the first two epochs
        //after a break only build the trend and the third is the first
        //tested)
        if(gf_n>=2)
        {
            const double jump=gf-(gf_prev+(gf_prev-gf_prev2));
            if(std::fabs(jump)>GF_GLITCH)glitch=true;
            else if(std::fabs(jump)>gf_threshold(in.el_deg))start=true;
        }
        //(Melbourne-Wubbena: only a jump too big for code noise, and the
        //window's own scatter says how big that is. suspended while the
        //codes are still settling after a module restart)
        if(!start&&!glitch&&have_mw&&mw_settled&&(mw_n>=MW_MIN_COUNT))
        {
            const double mean=mw_mean();
            const double scatter=mw_scatter(mean);
            if(std::fabs(mw-mean)>std::max(MW_MIN_CYCLES,MW_SIGMA*scatter))start=true;
        }
    }
    if(glitch)
    {
        //(a data glitch, not a slip to measure: the arc breaks, but this
        //epoch's phase is not trusted as the new arc's first, so clearing
        //keeps it from splitting the new arc again through the trend)
        clear();
        return true;
    }
    if(start)
    {
        have_prev=true;
        t_prev=in.t;
        gf_prev=gf;
        gf_prev2=0;
        gf_n=1;
        mw_n=0;
        mw_pos=0;
    }
    else
    {
        gf_prev2=gf_prev;
        gf_prev=gf;
        if(gf_n<2)gf_n++;
        t_prev=in.t;
    }
    //(the new arc's first wide-lane value, or the next of the window's.
    //unsettled codes empty the window instead, so no value from before a
    //restart's jump survives to break the arc once the codes are trusted)
    if(have_mw&&mw_settled)mw_push(mw);
    else if(!mw_settled){mw_n=0;mw_pos=0;}
    half_prev=in.half_cycle;
    return start;
}

}
