#include "ephemeris.h"

#include <algorithm>

#include <cmath>

namespace gnss {

void EphemerisStore::add(const Ephemeris &e)
{
    eph[e.sat].push_back(e);
    if((e.sat.system==System::BeiDou)&&std::isfinite(e.tgd_b1cp))
    {
        const double t=604800.0*e.week+e.toe;
        auto it=b1c.find(e.sat);
        if((it==b1c.end())||(t>=it->second.first))b1c[e.sat]={t,e.tgd_b1cp};
    }
}

void EphemerisStore::clear()
{
    eph.clear();
    b1c.clear();
    gps_iono=IonoParams();
}

double EphemerisStore::b1c_tgd(const SatId &sat) const
{
    auto it=b1c.find(sat);
    return (it==b1c.end())?NAN:it->second.second;
}

size_t EphemerisStore::size() const
{
    size_t n=0;
    for(auto &kv:eph)n+=kv.second.size();
    return n;
}

const Ephemeris *EphemerisStore::closest(const SatId &sat,int week,double tow) const
{
    auto it=eph.find(sat);
    if((it==eph.end())||it->second.empty())return nullptr;
    //(GPS and QZSS: their LNAV ephemerides, which SBAS corrects and RTCM
    //and RINEX 3 carry, over their CNAV-2 ones from L1C while they have a
    //recent one; CNAV-2 for the satellites without)
    const Ephemeris *lnav=closest_of(sat,false,week,tow);
    if(lnav&&(std::abs((tow-lnav->toe)+(604800.0*((double)week-lnav->week)))<=4*3600))return lnav;
    //same as min(abs((towreq-toe)+(604800*(weekreq-week)))) in satposcalulator_class.m
    const Ephemeris *best=nullptr;
    double best_d=INFINITY;
    for(const Ephemeris &e:it->second)
    {
        double d=std::abs((tow-e.toe)+(604800.0*((double)week-e.week)));
        //(BeiDou: one from B-CNAV1, with B1C's group delay, over a nav
        //file's B1I one of the same time)
        if((d<best_d)||((d==best_d)&&best&&!std::isfinite(best->tgd_b1cp)&&std::isfinite(e.tgd_b1cp)))
        {
            best_d=d;
            best=&e;
        }
    }
    return best;
}

const Ephemeris *EphemerisStore::closest_of(const SatId &sat,bool cnav2,int week,double tow) const
{
    auto it=eph.find(sat);
    if(it==eph.end())return nullptr;
    const Ephemeris *best=nullptr;
    double best_d=INFINITY;
    for(const Ephemeris &e:it->second)
    {
        if(e.cnav2!=cnav2)continue;
        const double d=std::abs((tow-e.toe)+(604800.0*((double)week-e.week)));
        if((d<best_d)||((d==best_d)&&best&&!std::isfinite(best->tgd_b1cp)&&std::isfinite(e.tgd_b1cp)))
        {
            best_d=d;
            best=&e;
        }
    }
    return best;
}

const Ephemeris *EphemerisStore::with_iode(const SatId &sat,int iode,int week,double tow) const
{
    auto it=eph.find(sat);
    if(it==eph.end())return nullptr;
    const Ephemeris *best=nullptr;
    double best_d=INFINITY;
    for(const Ephemeris &e:it->second)
    {
        if((int)std::lround(e.iode)!=iode)continue;
        double d=std::abs((tow-e.toe)+(604800.0*((double)week-e.week)));
        if(d<best_d)
        {
            best_d=d;
            best=&e;
        }
    }
    return best;
}

std::vector<Ephemeris> EphemerisStore::all() const
{
    std::vector<Ephemeris> out;
    for(auto &kv:eph)out.insert(out.end(),kv.second.begin(),kv.second.end());
    return out;
}

bool EphemerisStore::add_if_new(const Ephemeris &e)
{
    auto it=eph.find(e.sat);
    if(it!=eph.end())
    {
        for(const Ephemeris &o:it->second)
        {
            if((o.week==e.week)&&(o.toe==e.toe)&&(o.iode==e.iode)&&(o.cnav2==e.cnav2))return false;
        }
    }
    add(e);
    return true;
}

int EphemerisStore::remove_if(const std::function<bool(const Ephemeris&)> &pick)
{
    int n=0;
    for(auto it=eph.begin();it!=eph.end();)
    {
        std::vector<Ephemeris> &v=it->second;
        const size_t before=v.size();
        v.erase(std::remove_if(v.begin(),v.end(),pick),v.end());
        n+=(int)(before-v.size());
        if(v.empty())it=eph.erase(it);
        else ++it;
    }
    return n;
}

double BgtoParams::offset(int gps_week,double gps_tow) const
{
    //BDT is GPS time less 14 s; BDT weeks are GPS weeks less 1356
    double t=gps_tow-14;
    int wk=gps_week-1356;
    if(t<0)
    {
        t+=604800;
        wk--;
    }
    const double dt=t-t0+604800.0*(wk-wn0);
    return A0+A1*dt+A2*dt*dt;
}

void EphemerisStore::set_cnav2_iscs(const SatId &sat,double l1ca,double l2c,double l5i5,double l5q5)
{
    auto it=eph.find(sat);
    if(it==eph.end())return;
    for(Ephemeris &e:it->second)if(e.cnav2)
    {
        e.isc_l1ca=l1ca;
        e.isc_l2c=l2c;
        e.isc_l5i5=l5i5;
        e.isc_l5q5=l5q5;
    }
}

int UtcParams::leap_at(int week,double tow,bool *in_leap) const
{
    if(in_leap)*in_leap=false;
    if((dt_lsf==dt_ls)||(dn<1)||(dn>7))return dt_ls;
    int dw=((wn_lsf-week)%256+256)%256;
    if(dw>=128)dw-=256;
    //(UTC midnight at the end of day dn, on GPS's week and second count: GPS
    //time is dt_ls ahead of it then; from dt_lsf after it, UTC's next day)
    const double t=604800.0*week+tow;
    const double t_mid=604800.0*(week+dw)+86400.0*dn;
    if(t>=t_mid+dt_lsf)return dt_lsf;
    if(in_leap&&(dt_lsf>dt_ls)&&(t>=t_mid+dt_ls))*in_leap=true;
    return dt_ls;
}

void EphemerisStore::set_health(const SatId &sat,int health)
{
    auto it=eph.find(sat);
    if(it==eph.end())return;
    for(Ephemeris &e:it->second)e.health=health;
}

int EphemerisStore::set_health_bits(const SatId &sat,bool cnav2,int mask,int health)
{
    auto it=eph.find(sat);
    if(it==eph.end())return 0;
    int n=0;
    for(Ephemeris &e:it->second)
    {
        if(e.cnav2!=cnav2)continue;
        const int h=(e.health&~mask)|(health&mask);
        if(h!=e.health)
        {
            e.health=h;
            n++;
        }
    }
    return n;
}

double GgtoParams::offset(int week,double tow) const
{
    //WN0G is the GST week mod 64
    int gst_week=week-1024;
    int dw=((gst_week-wn0G)%64+64)%64;
    if(dw>=32)dw-=64;
    return A0G+A1G*(tow-t0G+604800.0*dw);
}

int EphemerisStore::most_common_week() const
{
    std::map<int,int> count;
    for(auto &kv:eph)for(auto &e:kv.second)count[e.week]++;
    int best=0,best_n=-1;
    for(auto &kv:count)if(kv.second>best_n)
    {
        best_n=kv.second;
        best=kv.first;
    }
    return best;
}

double ura_metres(System system,int n)
{
    if(system==System::Galileo)
    {
        if((n<0)||(n>125))return -1;
        if(n<50)return 0.01*n;
        if(n<75)return 0.5+0.02*(n-50);
        if(n<100)return 1+0.04*(n-75);
        return 2+0.16*(n-100);
    }
    if(n<0)n=0;
    if(n>15)n=15;
    if(n<=6)return std::round(10*std::pow(2.0,1+n/2.0))/10;
    return std::pow(2.0,n-2);
}

int ura_index(System system,double m)
{
    if(system==System::Galileo)
    {
        if(m<0)return 255;
        for(int n=0;n<=125;n++)if(ura_metres(system,n)>=m-1e-6)return n;
        return 255;
    }
    for(int n=0;n<15;n++)if(ura_metres(system,n)>=m-1e-6)return n;
    return 15;
}

}
