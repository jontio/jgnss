#include "rtk.h"

namespace gnss {

//(a GPS or QZSS satellite's L1-band observation: C/A's or L1C's)
static bool rtk_l1c_sat(const RtkObs &o)
{
    return (o.sat.system==System::GPS)&&!rtk_is_band2(o.sat);
}

void RtkL1c::pick(RtkEpoch &rover,RtkEpoch &base)
{
    struct Two
    {
        const RtkObs *c=nullptr,*l=nullptr;
    };
    std::map<SatId,Two> r,b;
    for(const RtkObs &o:rover.obs)if(rtk_l1c_sat(o))(o.l1c?r[o.sat].l:r[o.sat].c)=&o;
    for(const RtkObs &o:base.obs)if(rtk_l1c_sat(o))(o.l1c?b[o.sat].l:b[o.sat].c)=&o;
    auto phase=[](const RtkObs *o){return o&&std::isfinite(o->C)&&std::isfinite(o->L)&&!o->half&&(o->arc>=0);};
    //(a receiver's L1C less C/A now, the whole cycles d and what's left: NAN
    //without both. Aligned, one carrier's, the SDR's and LINZ's 0 within
    //0.005, 0.023 once)
    auto frac=[&](const Two &t,double &d)
    {
        if(!phase(t.c)||!phase(t.l))return (double)NAN;
        d=std::round(t.l->L-t.c->L);
        return t.l->L-t.c->L-d;
    };
    std::map<SatId,RtkObs> rp,bp;//(each satellite's picked, the rover's and the base's)
    //(the rover's satellites)
    for(const auto &kv:r)
    {
        const SatId &s=kv.first;
        const Two x=kv.second;
        auto ib=b.find(s);
        const Two y=(ib!=b.end())?ib->second:Two();
        Sat &q=sats[s];
        double dr=0,db=0;
        const double fr=frac(x,dr),fb=frac(y,db);
        //(an L1C arc checked against C/A's, until they disagree: the base's
        //within 0.1 cycle of whole cycles, one not aligned as RINEX's Table
        //A23 has it keeping C/A; the rover's of whole or half cycles, its
        //C/A's half cycle out, but not a quarter (a pilot on C/A's signal
        //leaking into its channel), nor one that wanders)
        if(std::isfinite(fr))q.ok[0]=(std::abs(2*fr-std::round(2*fr))<=0.2)?x.l->arc:-1;
        if(std::isfinite(fb))q.ok[1]=(std::abs(fb)<=0.1)?y.l->arc:-1;
        if(x.c&&x.l&&std::isfinite(x.c->C)&&std::isfinite(x.l->C))q.dc[0]=x.c->C-x.l->C;
        if(y.c&&y.l&&std::isfinite(y.c->C)&&std::isfinite(y.l->C))q.dc[1]=y.c->C-y.l->C;
        //(a link's: whole cycles within 0.05 at both)
        const bool both=(std::abs(fr)<=0.05)&&(std::abs(fb)<=0.05);
        //(L1C where both have its phase, each checked; chosen while both
        //have the satellite, else as it was)
        const bool l1c=(y.c||y.l)?(phase(x.l)&&phase(y.l)&&(q.ok[0]==x.l->arc)&&(q.ok[1]==y.l->arc)):q.l1c;
        bool changed=(l1c!=q.l1c);
        if(changed&&(q.r>=0)&&(q.b>=0))
        {
            //(its arc goes on in the other signal, its phase moved by the
            //whole cycles between the two: C/A to L1C at an epoch with both
            //at both, the C/A arcs going on; L1C to C/A by the last such
            //epoch, neither's arcs new since)
            if(l1c&&both&&(x.c->arc==q.r_in)&&(y.c->arc==q.b_in))
            {
                q.kl[0]=q.kc[0]+dr;
                q.kl[1]=q.kc[1]+db;
                q.r_in=x.l->arc;
                q.b_in=y.l->arc;
                changed=false;
                links++;
            }
            else if(!l1c&&q.both&&(q.both_l[0]==q.r_in)&&(q.both_l[1]==q.b_in)&&x.c&&y.c&&(x.c->arc==q.both_c[0])&&(y.c->arc==q.both_c[1]))
            {
                q.kc[0]=q.kl[0]-q.d[0];
                q.kc[1]=q.kl[1]-q.d[1];
                q.r_in=x.c->arc;
                q.b_in=y.c->arc;
                changed=false;
                links++;
            }
        }
        double *k=l1c?q.kl:q.kc;
        if(changed)k[0]=k[1]=0;
        if(both)
        {
            q.both=true;
            q.d[0]=dr;
            q.d[1]=db;
            q.both_c[0]=x.c->arc;
            q.both_c[1]=y.c->arc;
            q.both_l[0]=x.l->arc;
            q.both_l[1]=y.l->arc;
        }
        //(an arc goes on while its signal and the arc given do)
        auto arc=[&](const RtkObs *o,long long &in,long long &out,double kk,double dc,std::map<SatId,RtkObs> &to)
        {
            if(!o)
            {
                if(changed)out=-1;
                return;
            }
            RtkObs v=*o;
            v.L-=kk;
            if(v.l1c)v.ca_dC=dc;
            if(v.arc>=0)
            {
                if(changed||(out<0)||(v.arc!=in))out=next_arc++;
                in=v.arc;
                v.arc=out;
            }
            else in=out=-1;
            to[s]=v;
        };
        arc(l1c?x.l:x.c,q.r_in,q.r,k[0],q.dc[0],rp);
        arc(l1c?y.l:y.c,q.b_in,q.b,k[1],q.dc[1],bp);
        q.l1c=l1c;
        if(l1c&&y.l)epochs[s]++;
    }
    //(each satellite's picked where its C/A was (else its L1C), the others
    //as they were: in the same order as without L1C, the sums the same. The
    //base's satellites the rover hasn't, their C/A's)
    std::vector<RtkObs> ro,bo;
    for(const RtkObs &o:rover.obs)
    {
        if(!rtk_l1c_sat(o))ro.push_back(o);
        else
        {
            const Two &t=r[o.sat];
            auto it=rp.find(o.sat);
            if((&o==(t.c?t.c:t.l))&&(it!=rp.end()))ro.push_back(it->second);
        }
    }
    for(const RtkObs &o:base.obs)
    {
        if(!rtk_l1c_sat(o))bo.push_back(o);
        else if(!r.count(o.sat))
        {
            if(!o.l1c)bo.push_back(o);
        }
        else
        {
            const Two &t=b[o.sat];
            auto it=bp.find(o.sat);
            if((&o==(t.c?t.c:t.l))&&(it!=bp.end()))bo.push_back(it->second);
        }
    }
    rover.obs=ro;
    base.obs=bo;
}

void RtkL1c::carry(RtkEpoch &rover) const
{
    std::vector<RtkObs> out;
    for(const RtkObs &o:rover.obs)
    {
        if(!rtk_l1c_sat(o))
        {
            out.push_back(o);
            continue;
        }
        auto it=sats.find(o.sat);
        const bool l1c=(it!=sats.end())&&it->second.l1c;
        if(o.l1c!=l1c)continue;
        RtkObs v=o;
        if(it!=sats.end())v.L-=l1c?it->second.kl[0]:it->second.kc[0];
        v.arc=((it!=sats.end())&&(o.arc>=0)&&(o.arc==it->second.r_in))?it->second.r:-1;
        out.push_back(v);
    }
    rover.obs=out;
}

//(RtkFilter::last_res: the last update's DD rows, if it got that far)
void rtk_l1c_used(RtkL1c &p,const RtkEpoch &rover,const RtkFilter &f,const RtkResult &r)
{
    if(r.mode<RtkResult::Dgnss)return;
    for(const RtkObs &o:rover.obs)if(o.l1c)
    {
        bool ph=false,co=false;
        for(const RtkFilter::Res &q:f.last_res)if((q.sat==o.sat)||(q.ref==o.sat))(q.phase?ph:co)=true;
        if(ph)p.phase_dd[o.sat]++;
        if(co)p.code_dd[o.sat]++;
    }
}

}
