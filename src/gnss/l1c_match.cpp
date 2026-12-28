#include "l1c_match.h"
#include "octave_compat.h"

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <vector>

namespace gnss {

static std::string fmt(const char *f,...)
{
    char buf[256];
    va_list ap;
    va_start(ap,f);
    vsnprintf(buf,sizeof(buf),f,ap);
    va_end(ap);
    return buf;
}

//(a satellite's CNAV-2 ephemeris for its ISCs and health: the closest, if
//its toe is within a day: not one from a stand-in message, or long ago)
const Ephemeris *L1cMatch::cnav2_of(const EphemerisStore &store,const SatId &sat,int week,double tow)
{
    const Ephemeris *c=store.closest_of(sat,true,week,tow);
    if(c&&!(std::abs((c->week-week)*604800.0+c->toe-tow)<=86400))c=nullptr;
    return c;
}

bool L1cMatch::pair(const SatId &sat,double d,double t,bool counts)
{
    Pair &p=pairs_[sat];
    if(!(std::abs(d)<=50))
    {
        if(!std::isfinite(p.far_since))p.far_since=t;
        return false;
    }
    p.far_since=NAN;
    if(counts)
    {
        p.sum+=d;
        p.sum2+=d*d;
        p.n++;
        if(!std::isfinite(p.t0))p.t0=t;
        p.t1=t;
    }
    return true;
}

double L1cMatch::far_for(const SatId &sat,double t) const
{
    auto it=pairs_.find(sat);
    return ((it!=pairs_.end())&&std::isfinite(it->second.far_since))?t-it->second.far_since:0.0;
}

void L1cMatch::update(const EphemerisStore &store,int week,double tow)
{
    //(each satellite weighted by how long it's had both, up to 30 minutes: a
    //satellite just risen has its C/A's multipath in it, metres over its
    //first minutes. Live on the mini PC, J02 risen with 20 s of both was 3 m from
    //J07 with 13 minutes, and their median moved b 1.5 m, coming back over
    //20 minutes. The state's b counts as 10 minutes of a satellite. b is the
    //weighted mean of those within 1.5 m of their weighted median)
    std::vector<std::pair<double,double>> vw;
    for(const auto &kv:pairs_)
    {
        if(kv.second.span()<pair_s)continue;
        const Ephemeris *c=cnav2_of(store,kv.first,week,tow);
        if(!c||!std::isfinite(c->isc_l1cp))continue;
        const double l1ca=kv.first.qzss()?0.0:c->isc_l1ca;
        if(std::isfinite(l1ca))vw.push_back({kv.second.mean()+SPEED_OF_LIGHT*(c->isc_l1cp-l1ca),std::min(kv.second.span(),1800.0)});
    }
    if(vw.empty())return;
    b_sats=(int)vw.size();
    if(std::isfinite(b_state))vw.push_back({b_state,600.0});
    std::sort(vw.begin(),vw.end());
    double W=0;
    for(const auto &x:vw)W+=x.second;
    double med=vw.back().first,c=0;
    for(const auto &x:vw)
    {
        c+=x.second;
        if(c>=0.5*W)
        {
            med=x.first;
            break;
        }
    }
    double sw=0,swv=0;
    for(const auto &x:vw)if(std::abs(x.first-med)<=1.5)
    {
        sw+=x.second;
        swv+=x.second*x.first;
    }
    b_run=(sw>0)?swv/sw:med;
}

L1cMatch::Shift L1cMatch::shift(const SatId &sat,const EphemerisStore &store,int week,double tow) const
{
    Shift out;
    auto pi=pairs_.find(sat);
    const Pair *p=((pi!=pairs_.end())&&(pi->second.span()>=pair_s))?&pi->second:nullptr;
    double isc=NAN,isc_ca=NAN;
    const Ephemeris *c=cnav2_of(store,sat,week,tow);
    if(c)
    {
        isc=c->isc_l1cp;
        isc_ca=sat.qzss()?0.0:c->isc_l1ca;
        //(its CNAV-2's L1C health bit: an L1C-only satellite's ephemeris says
        //so to the solvers too)
        if(c->health!=0)
        {
            out.unhealthy=true;
            return out;
        }
    }
    const double b_now=b();
    //(its ISCs, unless what it has of both says they're out)
    if(std::isfinite(isc)&&std::isfinite(b_now))
    {
        const double r=p?p->mean()+SPEED_OF_LIGHT*(isc-(std::isfinite(isc_ca)?isc_ca:0.0))-b_now:0.0;
        if(std::abs(r)<1.5)
        {
            out.m=SPEED_OF_LIGHT*isc-b_now;
            out.how=fmt("its ISC_L1CP %.2f ns and the receiver's L1C delay %.2f m",isc*1e9,b_now);
            return out;
        }
        out.isc_out=r;
    }
    if(p)
    {
        out.m=-p->mean();
        out.how=fmt("its own L1C less C/A, %.2f m over %.0f s",p->mean(),p->span());
        return out;
    }
    if(std::isfinite(b_now))
    {
        auto st=sat_state.find(sat);
        if(st!=sat_state.end())
        {
            out.m=-b_now-st->second;
            out.how=fmt("the state's offset %.2f m and the receiver's L1C delay %.2f m",st->second,b_now);
        }
    }
    return out;
}

std::map<SatId,double> L1cMatch::sat_offsets() const
{
    std::map<SatId,double> m=sat_state;
    const double b_now=b();
    if(std::isfinite(b_now))for(const auto &kv:pairs_)if(kv.second.span()>=60)m[kv.first]=kv.second.mean()-b_now;
    return m;
}

}
