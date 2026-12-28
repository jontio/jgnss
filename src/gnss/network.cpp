#include "network.h"
#include "coords.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace gnss {

namespace {

const double C=SPEED_OF_LIGHT;

//A (n x n, symmetric positive definite) inverted by Cholesky
bool spd_inv(const std::vector<double> &A,size_t n,std::vector<double> &Ai)
{
    std::vector<double> L(n*n,0.0);
    for(size_t j=0;j<n;j++)
    {
        double s=A[j*n+j];
        for(size_t k=0;k<j;k++)s-=L[j*n+k]*L[j*n+k];
        if(!(s>0))return false;
        L[j*n+j]=std::sqrt(s);
        for(size_t i=j+1;i<n;i++)
        {
            double t=A[i*n+j];
            for(size_t k=0;k<j;k++)t-=L[i*n+k]*L[j*n+k];
            L[i*n+j]=t/L[j*n+j];
        }
    }
    std::vector<double> Li(n*n,0.0);
    for(size_t i=0;i<n;i++)
    {
        Li[i*n+i]=1/L[i*n+i];
        for(size_t j=0;j<i;j++)
        {
            double s=0;
            for(size_t k=j;k<i;k++)s-=L[i*n+k]*Li[k*n+j];
            Li[i*n+j]=s/L[i*n+i];
        }
    }
    Ai.assign(n*n,0.0);
    for(size_t i=0;i<n;i++)for(size_t j=0;j<=i;j++)
    {
        double s=0;
        for(size_t k=i;k<n;k++)s+=Li[k*n+i]*Li[k*n+j];
        Ai[i*n+j]=Ai[j*n+i]=s;
    }
    return true;
}

//the EKF's measurement update: m measurements, innovations v, H (m x n), R (m x m)
bool ekf_update(std::vector<double> &x,std::vector<double> &P,const std::vector<double> &H,const std::vector<double> &v,const std::vector<double> &R,size_t m)
{
    const size_t n=x.size();
    if(!m||!n)return false;
    std::vector<double> PHt(n*m,0.0);
    for(size_t i=0;i<n;i++)for(size_t k=0;k<m;k++)
    {
        double s=0;
        for(size_t j=0;j<n;j++)s+=P[i*n+j]*H[k*n+j];
        PHt[i*m+k]=s;
    }
    std::vector<double> S(m*m);
    for(size_t a=0;a<m;a++)for(size_t b=0;b<m;b++)
    {
        double s=R[a*m+b];
        for(size_t j=0;j<n;j++)s+=H[a*n+j]*PHt[j*m+b];
        S[a*m+b]=s;
    }
    std::vector<double> Si;
    if(!spd_inv(S,m,Si))return false;
    std::vector<double> K(n*m,0.0);
    for(size_t i=0;i<n;i++)for(size_t b=0;b<m;b++)
    {
        double s=0;
        for(size_t a=0;a<m;a++)s+=PHt[i*m+a]*Si[a*m+b];
        K[i*m+b]=s;
    }
    for(size_t i=0;i<n;i++)
    {
        double s=0;
        for(size_t k=0;k<m;k++)s+=K[i*m+k]*v[k];
        x[i]+=s;
    }
    for(size_t i=0;i<n;i++)for(size_t j=0;j<n;j++)
    {
        double s=0;
        for(size_t k=0;k<m;k++)s+=K[i*m+k]*PHt[j*m+k];
        P[i*n+j]-=s;
    }
    for(size_t i=0;i<n;i++)for(size_t j=0;j<i;j++)P[i*n+j]=P[j*n+i]=0.5*(P[i*n+j]+P[j*n+i]);
    return true;
}

//a plane through the master (0 there) and the bases' values V at (E,N),
//at (e,n); one base: along its line
bool plane(const std::vector<double> &E,const std::vector<double> &N,const std::vector<double> &V,double e,double n,double &v)
{
    const size_t k=E.size();
    if(!k)return false;
    if(k==1)
    {
        const double d=E[0]*E[0]+N[0]*N[0];
        if(d<1)return false;
        v=V[0]*(E[0]*e+N[0]*n)/d;
        return true;
    }
    double a11=0,a12=0,a22=0,b1=0,b2=0;
    for(size_t i=0;i<k;i++)
    {
        a11+=E[i]*E[i];
        a12+=E[i]*N[i];
        a22+=N[i]*N[i];
        b1+=E[i]*V[i];
        b2+=N[i]*V[i];
    }
    const double det=a11*a22-a12*a12;
    if(!(det>1e-3*a11*a22))return false;  //(the bases in a line with the master)
    const double A=(a22*b1-a12*b2)/det,B=(a11*b2-a12*b1)/det;
    v=A*e+B*n;
    return true;
}

}

int net_group(const SatId &s)
{
    if(s.system==System::Galileo)return 1;
    if(s.system==System::BeiDou)return 3;
    if(s.system==System::GPS)return s.qzss()?2:0;
    return -1;
}

//---- a base's RINEX files

bool NetRinexSource::next(NetEpoch &e)
{
    e=NetEpoch();
    while(true)
    {
        if(!is_open)
        {
            if(fi>=files.size())return false;
            std::string err;
            //(BeiDou's B1C alone, the SDR rover's: never B1I in its place,
            //which a system the network hasn't corrected would take to the
            //virtual base as the master's own L1. GeoNet's 15 minute files
            //have B1I alone, so no BeiDou then)
            r.bds_l1=RinexObsReader::BdsL1::B1C;
            if(!r.open(files[fi],err))
            {
                fprintf(stderr,"%s\n",err.c_str());
                fi++;
                continue;
            }
            if(!head)
            {
                for(int j=0;j<3;j++)xyz[j]=r.approx_xyz[j];
                head=true;
            }
            is_open=true;
        }
        int w;
        double tw;
        std::vector<ObsValue> v,v2;
        if(!r.next(w,tw,v,&v2))
        {
            is_open=false;
            fi++;
            continue;
        }
        e.week=w;
        e.t=tw;
        const double ta=w*604800.0+tw;
        for(const ObsValue &o:v)
        {
            if(o.l1c||(net_group(o.sat)<0))continue;
            //(the second band: GPS's and QZSS's L2, Galileo's E5a. Not
            //BeiDou's B2a, which the reader has too: the network's bands
            //are L1 and L2 for any system but Galileo (f2, and the groups'
            //in update), so BeiDou has its L1 alone, as before the reader
            //gave B2a)
            const ObsValue *b=nullptr;
            if(o.sat.system!=System::BeiDou)for(const ObsValue &q:v2)if(q.sat==o.sat)b=&q;
            NetObs x;
            x.sat=o.sat;
            x.C1=o.C;
            x.L1=o.L;
            x.S1=o.S;
            if((o.sat.system==System::BeiDou)&&std::isfinite(r.bds_l1_freq))x.f1=r.bds_l1_freq;
            x.half=(o.lli&2)!=0;
            if(b)
            {
                x.C2=b->C;
                x.L2=b->L;
                x.f2=(o.sat.system==System::Galileo)?1176.45e6:1227.60e6;
            }
            const int lli=o.lli|(b?b->lli:0);
            auto it=last.find(o.sat);
            if((lli&1)||(it==last.end())||!(std::isfinite(prev)&&(std::abs(it->second-prev)<1e-6)))arc[o.sat]=next_arc++;
            last[o.sat]=ta;
            x.arc=arc[o.sat];
            e.obs.push_back(x);
        }
        prev=ta;
        return true;
    }
}

//---- the network

std::map<SatId,VrsNetwork::Geo> VrsNetwork::geo_of(const NetEpoch &e,const double x[3],const EphemerisStore &store,const PvtSettings &ps,const std::map<SatId,double> *code) const
{
    std::map<SatId,double> cc;
    std::vector<PvtObs> po;
    for(const NetObs &o:e.obs)
    {
        double c=o.C1;
        if(code)
        {
            auto it=code->find(o.sat);
            if(it==code->end())continue;
            c=it->second;
        }
        if(!std::isfinite(c))continue;
        PvtObs p;
        p.sat=o.sat;
        p.tsv=e.t-c/C-((o.sat.system==System::BeiDou)?14.0:0.0);
        if(p.tsv<0)p.tsv+=604800;
        p.cn0=o.S1;
        po.push_back(p);
        cc[o.sat]=c;
    }
    PvtSettings q=ps;
    q.sbas=nullptr;
    q.corrections.gps_week=e.week;
    std::vector<PvtSat> sv=pvt_satellites(po,e.t,store,q);
    bool di=false;
    pvt_corrections(sv,x,store,q,di);
    std::map<SatId,Geo> g;
    for(const PvtSat &s:sv)
    {
        double S[3],V[3];
        pvt_rotated(s,x,true,S,V);
        Geo k;
        k.g=std::sqrt((S[0]-x[0])*(S[0]-x[0])+(S[1]-x[1])*(S[1]-x[1])+(S[2]-x[2])*(S[2]-x[2]));
        k.T=s.tropo;
        k.el=s.el;
        k.az=s.az;
        k.clk=s.rho-cc[s.sat];
        g[s.sat]=k;
    }
    return g;
}

void VrsNetwork::add_state(Baseline &b,double v,double var)
{
    const size_t n=b.x.size();
    std::vector<double> P((n+1)*(n+1),0.0);
    for(size_t i=0;i<n;i++)for(size_t j=0;j<n;j++)P[i*(n+1)+j]=b.P[i*n+j];
    P[n*(n+1)+n]=var;
    b.P.swap(P);
    b.x.push_back(v);
}

void VrsNetwork::remove_state(Baseline &b,int r)
{
    const size_t n=b.x.size();
    if((r<1)||((size_t)r>=n))return;
    std::vector<double> P((n-1)*(n-1));
    for(size_t i=0,ii=0;i<n;i++)
    {
        if((int)i==r)continue;
        for(size_t j=0,jj=0;j<n;j++)
        {
            if((int)j==r)continue;
            P[ii*(n-1)+jj]=b.P[i*n+j];
            jj++;
        }
        ii++;
    }
    b.P.swap(P);
    b.x.erase(b.x.begin()+r);
    for(auto &kv:b.sd)
    {
        if(kv.second.i==r)kv.second.i=-1;
        else if(kv.second.i>r)kv.second.i--;
    }
}

void VrsNetwork::reset_sd(Baseline &b,Sd &s)
{
    if(s.i>=0)remove_state(b,s.i);
    s=Sd();
}

void VrsNetwork::update(const std::vector<const NetEpoch*> &eps,const EphemerisStore &store,const PvtSettings &ps)
{
    if(eps.empty()||!eps[0]||stations.empty())return;
    if(bl.empty()&&(stations.size()>1))
    {
        ecef_to_lla(stations[0].xyz[0],stations[0].xyz[1],stations[0].xyz[2],master_lla[0],master_lla[1],master_lla[2]);
        for(size_t k=1;k<stations.size();k++)
        {
            Baseline b;
            b.a=(int)k;
            double u;
            ecef_to_enu(stations[k].xyz[0],stations[k].xyz[1],stations[k].xyz[2],master_lla[0],master_lla[1],master_lla[2],b.en[0],b.en[1],u);
            b.km=std::sqrt(b.en[0]*b.en[0]+b.en[1]*b.en[1]+u*u)/1000;
            b.x.assign(1,0.0);
            b.P.assign(1,settings.zwd_sd*settings.zwd_sd);
            bl.push_back(b);
        }
    }
    if(!have_master)ecef_to_lla(stations[0].xyz[0],stations[0].xyz[1],stations[0].xyz[2],master_lla[0],master_lla[1],master_lla[2]);
    master=*eps[0];
    have_master=true;
    master_geo=geo_of(master,stations[0].xyz,store,ps);
    const double t=master.week*604800.0+master.t;
    for(Baseline &b:bl)
    {
        const NetEpoch *e=((size_t)b.a<eps.size())?eps[b.a]:nullptr;
        if(!e)
        {
            for(auto &kv:b.sd)kv.second.now=false;
            continue;
        }
        process(b,*e,geo_of(*e,stations[b.a].xyz,store,ps),t);
    }
}

void VrsNetwork::process(Baseline &b,const NetEpoch &e,const std::map<SatId,Geo> &ga,double t)
{
    const double dt=std::isfinite(b.last_t)?std::max(0.0,t-b.last_t):1.0;
    b.last_t=t;
    b.P[0]+=settings.zwd_q*dt;
    for(auto &kv:b.sd)
    {
        kv.second.now=false;
        kv.second.ep=kv.second.ec=NAN;
    }
    //(gone a minute: dropped)
    for(auto it=b.sd.begin();it!=b.sd.end();)
    {
        if(t-it->second.last_t>60)
        {
            if(it->second.i>=0)remove_state(b,it->second.i);
            it=b.sd.erase(it);
        }
        else ++it;
    }

    //---- each satellite both have, both bands: its single differences
    //(this base less the master), the geometry and troposphere model off
    for(const NetObs &om:master.obs)
    {
        if(net_group(om.sat)<0)continue;
        if(!std::isfinite(om.f2)||!std::isfinite(om.C1)||!std::isfinite(om.L1)||!std::isfinite(om.C2)||!std::isfinite(om.L2)||om.half)continue;
        const NetObs *oa=nullptr;
        for(const NetObs &q:e.obs)if(q.sat==om.sat)oa=&q;
        if(!oa||!std::isfinite(oa->C1)||!std::isfinite(oa->L1)||!std::isfinite(oa->C2)||!std::isfinite(oa->L2)||oa->half)continue;
        auto gm=master_geo.find(om.sat);
        auto gaa=ga.find(om.sat);
        if((gm==master_geo.end())||(gaa==ga.end()))continue;
        if((gm->second.el<settings.mask)||(gaa->second.el<settings.mask))continue;
        Sd &s=b.sd[om.sat];
        auto restart=[&]()
        {
            reset_sd(b,s);
            s.arc_m=om.arc;
            s.arc_a=oa->arc;
            s.last_t=t;
        };
        if((s.arc_m!=om.arc)||(s.arc_a!=oa->arc)||(t-s.last_t>settings.max_gap))
        {
            if(s.arc_m!=-2)b.slips++;
            restart();
        }
        s.last_t=t;
        const double f1=om.f1,f2=om.f2,l1=C/f1,l2=C/f2;
        const Geo &kM=gm->second,&kA=gaa->second;
        auto oc=[](const Geo &k,double obs_m)->double{return obs_m+k.clk-k.g-k.T;};
        s.F1=oc(kA,l1*oa->L1)-oc(kM,l1*om.L1);
        s.F2=oc(kA,l2*oa->L2)-oc(kM,l2*om.L2);
        s.P1=oc(kA,oa->C1)-oc(kM,om.C1);
        s.P2=oc(kA,oa->C2)-oc(kM,om.C2);
        const double a1=f1*f1/(f1*f1-f2*f2),a2=f2*f2/(f1*f1-f2*f2);
        s.Fif=a1*s.F1-a2*s.F2;
        s.el=kM.el;
        const double se=std::max(0.1,std::sin(s.el*M_PI/180));
        //(the wet troposphere's mapping: Chao's)
        s.m=1/(se+0.00035/(std::tan(s.el*M_PI/180)+0.017));
        s.var=2*(a1*a1+a2*a2)*(settings.phase_sd/se)*(settings.phase_sd/se);
        //(slips: the geometry free combination's step, the Melbourne-Wubbena's)
        const double gf=s.F1-s.F2;
        if(std::isfinite(s.gf_last)&&(std::abs(gf-s.gf_last)>settings.gf_jump*std::max(1.0,t-s.gf_t)))
        {
            b.slips++;
            restart();
        }
        s.gf_last=gf;
        s.gf_t=t;
        const double lwl=C/(f1-f2);
        const double mw=((f1*s.F1-f2*s.F2)/(f1-f2)-(f1*s.P1+f2*s.P2)/(f1+f2))/lwl;
        if((s.mw_n>20)&&(std::abs(mw-s.mw_mean)>settings.wl_jump))
        {
            b.slips++;
            restart();
            s.gf_last=gf;
            s.gf_t=t;
        }
        s.mw_n++;
        const double d=mw-s.mw_mean;
        s.mw_mean+=d/s.mw_n;
        s.mw_m2+=d*(mw-s.mw_mean);
        s.now=true;
    }

    //---- each system: the ionosphere-free filter, the wide lanes and L1 fixed
    std::map<int,std::vector<SatId>> grp;
    for(auto &kv:b.sd)if(kv.second.now)grp[net_group(kv.first)].push_back(kv.first);
    for(auto &gk:grp)
    {
        const int g=gk.first;
        const double f1=1575.42e6,f2=(g==1)?1176.45e6:1227.60e6;
        const double l1=C/f1,l2=C/f2,lnl=C/(f1+f2),kap=C*f2/(f1*f1-f2*f2);
        const double gam=(f1*f1)/(f2*f2);
        std::vector<SatId> &sats=gk.second;
        //(a reference: one with a state, fixed first, then the highest)
        auto pick_ref=[&](SatId &ref)->bool
        {
            bool have=false;
            int best=-1;
            double bel=-1;
            for(const SatId &s:sats)
            {
                const Sd &q=b.sd[s];
                if(!q.now||(q.i<0))continue;
                const int rank=q.nl_fixed?1:0;
                if((rank>best)||((rank==best)&&(q.el>bel)))
                {
                    best=rank;
                    bel=q.el;
                    ref=s;
                    have=true;
                }
            }
            return have;
        };
        SatId ref;
        bool have_ref=pick_ref(ref);
        for(const SatId &s:sats)
        {
            Sd &q=b.sd[s];
            if(q.i>=0)continue;
            double v=q.Fif;
            if(have_ref)
            {
                const Sd &r=b.sd[ref];
                v=b.x[r.i]+(q.Fif-r.Fif)-(q.m-r.m)*b.x[0];
            }
            add_state(b,v,1.0);
            q.i=(int)b.x.size()-1;
            if(!have_ref)
            {
                ref=s;
                have_ref=true;
            }
        }
        if(sats.size()<2)continue;
        //(a DD far from what the filter expects: a slip missed. Most of them:
        //the reference's)
        {
            const size_t n=b.x.size();
            const Sd &r=b.sd[ref];
            std::vector<SatId> bad;
            int rows=0;
            for(const SatId &s:sats)
            {
                if(s==ref)continue;
                const Sd &q=b.sd[s];
                const double h0=q.m-r.m;
                const double v=(q.Fif-r.Fif)-(h0*b.x[0]+b.x[q.i]-b.x[r.i]);
                const double S=h0*h0*b.P[0]+b.P[(size_t)q.i*n+q.i]+b.P[(size_t)r.i*n+r.i]-2*b.P[(size_t)q.i*n+r.i]
                               +2*h0*(b.P[(size_t)q.i]-b.P[(size_t)r.i])+q.var+r.var;
                rows++;
                if(std::abs(v)>std::max(0.05,5*std::sqrt(std::max(0.0,S))))bad.push_back(s);
            }
            if((rows>=3)&&(2*(int)bad.size()>rows))bad.assign(1,ref);
            for(const SatId &s:bad)
            {
                Sd &q=b.sd[s];
                b.slips++;
                const long long am=q.arc_m,aa=q.arc_a;
                reset_sd(b,q);
                q.arc_m=am;
                q.arc_a=aa;
                q.last_t=t;
            }
            if(!bad.empty())
            {
                sats.erase(std::remove_if(sats.begin(),sats.end(),[&](const SatId &s){return !b.sd[s].now||(b.sd[s].i<0);}),sats.end());
                if(!pick_ref(ref)||(sats.size()<2))continue;
            }
        }
        //(the update: a DD each against the reference, the reference's noise
        //in all of them)
        {
            const size_t n=b.x.size();
            const Sd &r=b.sd[ref];
            std::vector<SatId> rs;
            for(const SatId &s:sats)if(!(s==ref))rs.push_back(s);
            const size_t m=rs.size();
            std::vector<double> H(m*n,0.0),v(m),R(m*m,r.var);
            for(size_t k=0;k<m;k++)
            {
                const Sd &q=b.sd[rs[k]];
                const double h0=q.m-r.m;
                H[k*n+0]=h0;
                H[k*n+(size_t)q.i]=1;
                H[k*n+(size_t)r.i]=-1;
                v[k]=(q.Fif-r.Fif)-(h0*b.x[0]+b.x[q.i]-b.x[r.i]);
                R[k*m+k]+=q.var;
            }
            ekf_update(b.x,b.P,H,v,R,m);
        }
        //(the wide lanes: each one's average against a fixed one's, the
        //first of them its own rounded)
        auto wl_sd=[&](const Sd &q)->double
        {
            if(q.mw_n<2)return 1e9;
            return std::sqrt(q.mw_m2/(q.mw_n-1)*std::max(1.0,settings.wl_corr_s)/q.mw_n);
        };
        Sd *wa=nullptr;
        for(const SatId &s:sats)
        {
            Sd &q=b.sd[s];
            if(q.wl_fixed&&(q.mw_n>=settings.wl_min_n)&&(!wa||(q.mw_n>wa->mw_n)))wa=&q;
        }
        for(const SatId &s:sats)
        {
            Sd &q=b.sd[s];
            if(!q.wl_fixed||!wa||(&q==wa)||(q.mw_n<settings.wl_min_n))continue;
            //(still a wide lane's worth from what it was fixed to: unfixed)
            if(std::abs((q.mw_mean-wa->mw_mean)-(q.wl-wa->wl))>0.5)
            {
                q.wl_fixed=false;
                if(q.nl_fixed)
                {
                    q.nl_fixed=false;
                    b.unfixed++;
                    if(q.i>=0)remove_state(b,q.i);
                }
            }
        }
        if(!wa)
        {
            for(const SatId &s:sats)
            {
                Sd &q=b.sd[s];
                if((q.mw_n>=settings.wl_min_n)&&(q.el>=15)&&(wl_sd(q)<=settings.wl_max_sd)&&(!wa||(q.mw_n>wa->mw_n)))wa=&q;
            }
            if(wa)
            {
                for(const SatId &s:sats)b.sd[s].wl_fixed=false;
                wa->wl=std::floor(wa->mw_mean+0.5);
                wa->wl_fixed=true;
            }
        }
        if(wa)for(const SatId &s:sats)
        {
            Sd &q=b.sd[s];
            if(q.wl_fixed||(q.mw_n<settings.wl_min_n))continue;
            const double d=q.mw_mean-wa->mw_mean,k=std::floor(d+0.5);
            const double sd=std::hypot(wl_sd(q),wl_sd(*wa));
            if((std::abs(d-k)<=settings.wl_max_frac)&&(sd<=settings.wl_max_sd))
            {
                q.wl=wa->wl+k;
                q.wl_fixed=true;
            }
        }
        //(L1: the ionosphere-free ambiguities' float against a fixed one's,
        //in the narrow lane, once the wide lanes are known)
        auto nl_float=[&](const Sd &q,const Sd &k,double &f,double &sd)
        {
            const size_t n=b.x.size();
            f=((b.x[q.i]-b.x[k.i])-kap*(q.wl-k.wl))/lnl;
            const double v=b.P[(size_t)q.i*n+q.i]+b.P[(size_t)k.i*n+k.i]-2*b.P[(size_t)q.i*n+k.i];
            sd=std::sqrt(std::max(0.0,v))/lnl;
        };
        const size_t n=b.x.size();
        Sd *na=nullptr;
        for(const SatId &s:sats)
        {
            Sd &q=b.sd[s];
            if(q.nl_fixed&&(q.i>=0)&&(!na||(b.P[(size_t)q.i*n+q.i]<b.P[(size_t)na->i*n+na->i])))na=&q;
        }
        //(the fixed ones' check: the ionosphere-free DD's residual with the
        //integers, past check for check_n epochs: unfixed, started again)
        if(na)for(const SatId &s:sats)
        {
            Sd &q=b.sd[s];
            if(!q.nl_fixed||(&q==na))continue;
            const double res=(q.Fif-na->Fif)-(q.m-na->m)*b.x[0]-(lnl*(q.n1-na->n1)+kap*(q.wl-na->wl));
            q.chk_n++;
            const double w=1.0/std::min<double>(q.chk_n,std::max(1.0,settings.check_s));
            q.chk+=w*(res-q.chk);
            if(((q.chk_n>=settings.check_s/2)&&(std::abs(q.chk)>settings.check))||(std::abs(res)>settings.jump))
            {
                q.nl_fixed=false;
                q.chk=0;
                q.chk_n=0;
                b.unfixed++;
                remove_state(b,q.i);
            }
        }
        if(!na)
        {
            //(the first: the wide lane fixed one known best, once another's
            //float against it is good enough)
            Sd *k0=nullptr;
            const size_t n1=b.x.size();
            for(const SatId &s:sats)
            {
                Sd &q=b.sd[s];
                if(q.wl_fixed&&(q.i>=0)&&(q.el>=settings.fix_mask)&&(!k0||(b.P[(size_t)q.i*n1+q.i]<b.P[(size_t)k0->i*n1+k0->i])))k0=&q;
            }
            if(k0)for(const SatId &s:sats)
            {
                Sd &q=b.sd[s];
                if(!q.wl_fixed||(q.i<0)||(&q==k0))continue;
                double f,sd;
                nl_float(q,*k0,f,sd);
                if((sd<=settings.nl_max_sd)&&(std::abs(f-std::floor(f+0.5))<=settings.nl_max_frac))
                {
                    k0->n1=std::floor((b.x[k0->i]-kap*k0->wl)/lnl+0.5);
                    k0->nl_fixed=true;
                    k0->fixed_t=t;
                    na=k0;
                    break;
                }
            }
        }
        if(na)
        {
            std::vector<Sd*> fixed;
            const size_t n2=b.x.size();
            for(const SatId &s:sats)
            {
                Sd &q=b.sd[s];
                if(q.nl_fixed||!q.wl_fixed||(q.i<0)||(q.el<settings.fix_mask))continue;
                double f,sd;
                nl_float(q,*na,f,sd);
                const double k=std::floor(f+0.5);
                if((sd<=settings.nl_max_sd)&&(std::abs(f-k)<=settings.nl_max_frac))
                {
                    q.n1=na->n1+k;
                    q.nl_fixed=true;
                    q.fixed_t=t;
                    q.chk=0;
                    q.chk_n=0;
                    fixed.push_back(&q);
                    if(!std::isfinite(b.first_nl_t))b.first_nl_t=t;
                }
            }
            //(as constraints: the filter holds them)
            if(!fixed.empty())
            {
                const size_t m=fixed.size();
                std::vector<double> H(m*n2,0.0),v(m),R(m*m,0.0);
                for(size_t k=0;k<m;k++)
                {
                    const Sd &q=*fixed[k];
                    H[k*n2+(size_t)q.i]=1;
                    H[k*n2+(size_t)na->i]=-1;
                    v[k]=(lnl*(q.n1-na->n1)+kap*(q.wl-na->wl))-(b.x[q.i]-b.x[na->i]);
                    R[k*m+k]=1e-6;
                }
                ekf_update(b.x,b.P,H,v,R,m);
            }
        }
        //(the fixed ones' atmosphere: L1's troposphere less ionosphere, and
        //the code's troposphere plus ionosphere, the group's common part in)
        for(const SatId &s:sats)
        {
            Sd &q=b.sd[s];
            if(!q.nl_fixed||!q.wl_fixed||(q.el<settings.fix_mask)||!(t-q.fixed_t>=settings.confirm_s))continue;
            const double n2v=q.n1-q.wl;
            const double I=((q.F1-l1*q.n1)-(q.F2-l2*n2v))/(gam-1);
            q.ep=q.F1-l1*q.n1;
            q.ec=q.ep+2*I;
        }
    }
}

bool VrsNetwork::virtual_epoch(const double x[3],const EphemerisStore &store,const PvtSettings &ps,RtkEpoch &oe)
{
    oe=RtkEpoch();
    if(!have_master)return false;
    oe.week=master.week;
    oe.t=master.t;
    const double t=master.week*604800.0+master.t;
    double ve,vn,vu;
    ecef_to_enu(x[0],x[1],x[2],master_lla[0],master_lla[1],master_lla[2],ve,vn,vu);
    const double *xm=stations[0].xyz;
    const double dist_km=std::sqrt((x[0]-xm[0])*(x[0]-xm[0])+(x[1]-xm[1])*(x[1]-xm[1])+(x[2]-xm[2])*(x[2]-xm[2]))/1000;
    //(the geometry there: twice, the second from the virtual pseudoranges,
    //for its own transmission times)
    std::map<SatId,double> code;
    for(const NetObs &o:master.obs)if(std::isfinite(o.C1))code[o.sat]=o.C1;
    std::map<SatId,Geo> gv=geo_of(master,x,store,ps,&code);
    for(auto &kv:code)
    {
        auto a=gv.find(kv.first),bm=master_geo.find(kv.first);
        if((a!=gv.end())&&(bm!=master_geo.end()))kv.second+=a->second.g-bm->second.g;
    }
    gv=geo_of(master,x,store,ps,&code);
    const int need=std::min<int>(2,(int)bl.size());
    //(each system's satellites the bases have fixed)
    std::map<int,std::vector<SatId>> can;
    std::map<int,bool> present;
    for(const NetObs &o:master.obs)
    {
        const int g=net_group(o.sat);
        if(g<0)continue;
        present[g]=true;
        int nb=0;
        for(const Baseline &b:bl)
        {
            auto it=b.sd.find(o.sat);
            if((it!=b.sd.end())&&it->second.now&&it->second.nl_fixed&&std::isfinite(it->second.ep))nb++;
        }
        auto a=gv.find(o.sat);
        if((need>0)&&(nb>=need)&&(a!=gv.end())&&(a->second.el>=settings.mask))can[g].push_back(o.sat);
    }
    std::map<SatId,bool> given;
    corrected=uncorrected=0;
    for(const auto &pg:present)
    {
        const int g=pg.first;
        Group &G=groups[g];
        std::vector<SatId> &c=can[g];
        bool restart=false;
        const bool ref_ok=G.have_ref&&(std::find(c.begin(),c.end(),G.ref)!=c.end());
        if(!ref_ok)
        {
            //(a new reference: one corrected last time first, for the
            //corrections to go on from where they were; else the highest)
            SatId r;
            bool found=false,was=false;
            double bel=-1;
            for(const SatId &s:c)
            {
                auto it=out.find(s);
                const double el=gv[s].el;
                const bool lw=(it!=out.end())&&it->second.corrected&&it->second.was_given;
                if(!found||(lw&&!was)||((lw==was)&&(el>bel)))
                {
                    r=s;
                    found=true;
                    was=lw;
                    bel=el;
                }
            }
            if(found)
            {
                if(G.have_ref&&G.corrected&&was)
                {
                    G.off_p=out[r].pc;
                    G.off_c=out[r].cc;
                    ref_changes++;
                }
                else
                {
                    G.off_p=G.off_c=0;
                    restart=G.corrected;
                }
                G.ref=r;
                G.have_ref=true;
            }
            else G.have_ref=false;
        }
        std::map<SatId,std::pair<double,double>> corr;
        std::map<SatId,unsigned> basis;
        if(G.have_ref)for(const SatId &s:c)
        {
            if(s==G.ref)
            {
                corr[s]={G.off_p,G.off_c};
                continue;
            }
            std::vector<double> E,N,VP,VC;
            unsigned bs=0;
            for(size_t bi=0;bi<bl.size();bi++)
            {
                const Baseline &b=bl[bi];
                auto i=b.sd.find(s),j=b.sd.find(G.ref);
                if((i==b.sd.end())||(j==b.sd.end()))continue;
                const Sd &qi=i->second,&qj=j->second;
                if(!qi.now||!qj.now||!qi.nl_fixed||!qj.nl_fixed||!std::isfinite(qi.ep)||!std::isfinite(qj.ep))continue;
                E.push_back(b.en[0]);
                N.push_back(b.en[1]);
                VP.push_back(qi.ep-qj.ep);
                VC.push_back(qi.ec-qj.ec);
                bs|=1u<<bi;
            }
            if((int)E.size()<need)continue;
            double vp,vc;
            if(!plane(E,N,VP,ve,vn,vp)||!plane(E,N,VC,ve,vn,vc))continue;
            corr[s]={vp+G.off_p,vc+G.off_c};
            basis[s]=bs;
        }
        const bool now_corr=G.have_ref&&((int)corr.size()>=settings.min_corrected);
        if(now_corr!=G.corrected)
        {
            restart=true;
            G.corrected=now_corr;
            if(now_corr&&!std::isfinite(first_corrected_t))first_corrected_t=t;
        }
        if(!now_corr)
        {
            G.have_ref=false;
            G.off_p=G.off_c=0;
        }
        if(restart)restarts++;
        //(the system's satellites at the virtual base)
        for(const NetObs &o:master.obs)
        {
            if(net_group(o.sat)!=g)continue;
            Out &q=out[o.sat];
            auto a=gv.find(o.sat),bm=master_geo.find(o.sat);
            if((a==gv.end())||(bm==master_geo.end())||!std::isfinite(o.C1)||(a->second.el<settings.mask))continue;
            bool is_corr=false;
            double pc=0,cc=0;
            if(G.corrected)
            {
                auto it=corr.find(o.sat);
                if(it==corr.end())continue;
                is_corr=true;
                pc=it->second.first;
                cc=it->second.second;
            }
            //(new arcs also when the bases its corrections come from change:
            //a plane through others isn't the same, by centimetres)
            const unsigned bs=is_corr?basis[o.sat]:0;
            if(restart||(q.m_arc!=o.arc)||(q.corrected!=is_corr)||!q.was_given||(q.basis!=bs))q.arc=next_arc++;
            q.basis=bs;
            q.m_arc=o.arc;
            q.corrected=is_corr;
            q.pc=pc;
            q.cc=cc;
            given[o.sat]=true;
            const double dg=a->second.g-bm->second.g,dT=a->second.T-bm->second.T;
            RtkObs r;
            r.sat=o.sat;
            r.freq=o.f1;
            r.S=o.S1;
            r.half=o.half;
            r.arc=q.arc;
            r.C=o.C1+dg+dT+cc;
            r.L=std::isfinite(o.L1)?o.L1+(dg+dT+pc)*o.f1/C:NAN;
            r.atmo_km=is_corr?settings.corrected_km:dist_km;
            oe.obs.push_back(r);
            (is_corr?corrected:uncorrected)++;
        }
    }
    for(auto &kv:out)kv.second.was_given=given.count(kv.first)>0;
    return !oe.obs.empty();
}

std::vector<VrsNetwork::Line> VrsNetwork::lines() const
{
    std::vector<Line> v;
    for(const Baseline &b:bl)
    {
        Line l;
        l.name=stations[b.a].name;
        l.km=b.km;
        for(const auto &kv:b.sd)
        {
            if(!kv.second.now)continue;
            l.sats++;
            l.wl+=kv.second.wl_fixed;
            l.nl+=kv.second.nl_fixed;
        }
        l.zwd=b.x.empty()?NAN:b.x[0];
        l.slips=b.slips;
        l.unfixed=b.unfixed;
        l.first_nl_t=b.first_nl_t;
        v.push_back(l);
    }
    return v;
}

}
