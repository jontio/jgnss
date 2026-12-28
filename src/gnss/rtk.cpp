#include "rtk.h"
#include "coords.h"
#include "sbas.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <set>

namespace gnss {

namespace {

//---- small dense matrices (row major)

//the inverse of a symmetric positive definite A (n x n), by Cholesky
bool spd_inverse(const std::vector<double> &A,int n,std::vector<double> &Ai)
{
    std::vector<double> L(A);
    for(int j=0;j<n;j++)
    {
        double d=L[(size_t)j*n+j];
        for(int k=0;k<j;k++)d-=L[(size_t)j*n+k]*L[(size_t)j*n+k];
        if(!(d>0))return false;
        d=std::sqrt(d);
        L[(size_t)j*n+j]=d;
        for(int i=j+1;i<n;i++)
        {
            double v=L[(size_t)i*n+j];
            for(int k=0;k<j;k++)v-=L[(size_t)i*n+k]*L[(size_t)j*n+k];
            L[(size_t)i*n+j]=v/d;
        }
    }
    std::vector<double> Li((size_t)n*n,0.0);
    for(int i=0;i<n;i++)
    {
        Li[(size_t)i*n+i]=1/L[(size_t)i*n+i];
        for(int j=0;j<i;j++)
        {
            double v=0;
            for(int k=j;k<i;k++)v-=L[(size_t)i*n+k]*Li[(size_t)k*n+j];
            Li[(size_t)i*n+j]=v/L[(size_t)i*n+i];
        }
    }
    Ai.assign((size_t)n*n,0.0);
    for(int i=0;i<n;i++)for(int j=0;j<=i;j++)
    {
        double v=0;
        for(int k=i;k<n;k++)v+=Li[(size_t)k*n+i]*Li[(size_t)k*n+j];
        Ai[(size_t)i*n+j]=Ai[(size_t)j*n+i]=v;
    }
    return true;
}

//A X = B (A n x n, B n x m), Gaussian elimination with partial pivoting
bool solve(std::vector<double> A,int n,std::vector<double> B,int m,std::vector<double> &X)
{
    for(int c=0;c<n;c++)
    {
        int p=c;
        for(int r=c+1;r<n;r++)if(std::abs(A[(size_t)r*n+c])>std::abs(A[(size_t)p*n+c]))p=r;
        if(std::abs(A[(size_t)p*n+c])<1e-12)return false;
        if(p!=c)
        {
            for(int k=0;k<n;k++)std::swap(A[(size_t)p*n+k],A[(size_t)c*n+k]);
            for(int k=0;k<m;k++)std::swap(B[(size_t)p*m+k],B[(size_t)c*m+k]);
        }
        for(int r=0;r<n;r++)if(r!=c)
        {
            const double f=A[(size_t)r*n+c]/A[(size_t)c*n+c];
            if(f==0)continue;
            for(int k=c;k<n;k++)A[(size_t)r*n+k]-=f*A[(size_t)c*n+k];
            for(int k=0;k<m;k++)B[(size_t)r*m+k]-=f*B[(size_t)c*m+k];
        }
    }
    X.assign((size_t)n*m,0.0);
    for(int r=0;r<n;r++)for(int k=0;k<m;k++)X[(size_t)r*m+k]=B[(size_t)r*m+k]/A[(size_t)r*n+r];
    return true;
}

//---- LAMBDA

inline double rnd(double x){return std::floor(x+0.5);}
inline double sgn(double x){return (x<=0)?-1.0:1.0;}

//Q = L^T diag(D) L, L unit lower triangular
bool ld(int n,const std::vector<double> &Q,std::vector<double> &L,std::vector<double> &D)
{
    std::vector<double> A(Q);
    L.assign((size_t)n*n,0.0);
    D.assign((size_t)n,0.0);
    for(int i=n-1;i>=0;i--)
    {
        D[i]=A[(size_t)i*n+i];
        if(!(D[i]>0))return false;
        const double a=std::sqrt(D[i]);
        for(int j=0;j<=i;j++)L[(size_t)i*n+j]=A[(size_t)i*n+j]/a;
        for(int j=0;j<=i-1;j++)for(int k=0;k<=j;k++)A[(size_t)j*n+k]-=L[(size_t)i*n+k]*L[(size_t)i*n+j];
        for(int j=0;j<=i;j++)L[(size_t)i*n+j]/=L[(size_t)i*n+i];
    }
    return true;
}

//(the integer Gauss transformation and the permutation of the reduction)
void gauss(int n,std::vector<double> &L,std::vector<double> &Z,int i,int j)
{
    const double mu=rnd(L[(size_t)i*n+j]);
    if(mu==0)return;
    for(int k=i;k<n;k++)L[(size_t)k*n+j]-=mu*L[(size_t)k*n+i];
    for(int k=0;k<n;k++)Z[(size_t)k*n+j]-=mu*Z[(size_t)k*n+i];
}

void perm(int n,std::vector<double> &L,std::vector<double> &D,int j,double del,std::vector<double> &Z)
{
    const double eta=D[j]/del,lam=D[j+1]*L[(size_t)(j+1)*n+j]/del;
    D[j]=eta*D[j+1];
    D[j+1]=del;
    for(int k=0;k<=j-1;k++)
    {
        const double a0=L[(size_t)j*n+k],a1=L[(size_t)(j+1)*n+k];
        L[(size_t)j*n+k]=-L[(size_t)(j+1)*n+j]*a0+a1;
        L[(size_t)(j+1)*n+k]=eta*a0+lam*a1;
    }
    L[(size_t)(j+1)*n+j]=lam;
    for(int k=j+2;k<n;k++)std::swap(L[(size_t)k*n+j],L[(size_t)k*n+j+1]);
    for(int k=0;k<n;k++)std::swap(Z[(size_t)k*n+j],Z[(size_t)k*n+j+1]);
}

void reduction(int n,std::vector<double> &L,std::vector<double> &D,std::vector<double> &Z)
{
    int j=n-2,k=n-2;
    while(j>=0)
    {
        if(j<=k)for(int i=j+1;i<n;i++)gauss(n,L,Z,i,j);
        const double del=D[j]+L[(size_t)(j+1)*n+j]*L[(size_t)(j+1)*n+j]*D[j+1];
        if(del+1e-6<D[j+1])
        {
            perm(n,L,D,j,del,Z);
            k=j;
            j=n-2;
        }
        else j--;
    }
}

//the m integer vectors nearest zs (in the metric of L, D), zn column major
//(n x m), s their squared distances, ascending
bool search(int n,int m,const std::vector<double> &L,const std::vector<double> &D,const std::vector<double> &zs,std::vector<double> &zn,std::vector<double> &s)
{
    std::vector<double> S((size_t)n*n,0.0),dist(n,0.0),zb(n,0.0),z(n,0.0),step(n,0.0);
    zn.assign((size_t)n*m,0.0);
    s.assign((size_t)m,0.0);
    int nn=0,imax=0;
    double maxdist=1e99;
    int k=n-1;
    zb[k]=zs[k];
    z[k]=rnd(zb[k]);
    double y=zb[k]-z[k];
    step[k]=sgn(y);
    for(long c=0;c<10000000;c++)
    {
        const double newdist=dist[k]+y*y/D[k];
        if(newdist<maxdist)
        {
            if(k!=0)
            {
                dist[--k]=newdist;
                for(int i=0;i<=k;i++)S[(size_t)k*n+i]=S[(size_t)(k+1)*n+i]+(z[k+1]-zb[k+1])*L[(size_t)(k+1)*n+i];
                zb[k]=zs[k]+S[(size_t)k*n+k];
                z[k]=rnd(zb[k]);
                y=zb[k]-z[k];
                step[k]=sgn(y);
            }
            else
            {
                if(nn<m)
                {
                    if((nn==0)||(newdist>s[imax]))imax=nn;
                    for(int i=0;i<n;i++)zn[(size_t)nn*n+i]=z[i];
                    s[nn++]=newdist;
                }
                else
                {
                    if(newdist<s[imax])
                    {
                        for(int i=0;i<n;i++)zn[(size_t)imax*n+i]=z[i];
                        s[imax]=newdist;
                        imax=0;
                        for(int i=0;i<m;i++)if(s[imax]<s[i])imax=i;
                    }
                    maxdist=s[imax];
                }
                z[0]+=step[0];
                y=zb[0]-z[0];
                step[0]=-step[0]-sgn(step[0]);
            }
        }
        else
        {
            if(k==n-1)break;
            k++;
            z[k]+=step[k];
            y=zb[k]-z[k];
            step[k]=-step[k]-sgn(step[k]);
        }
    }
    if(nn<m)return false;
    for(int i=0;i<m-1;i++)for(int j=i+1;j<m;j++)
    {
        if(s[i]<s[j])continue;
        std::swap(s[i],s[j]);
        for(int q=0;q<n;q++)std::swap(zn[(size_t)i*n+q],zn[(size_t)j*n+q]);
    }
    return true;
}

}

bool lambda(int n,int m,const std::vector<double> &a,const std::vector<double> &Q,std::vector<double> &F,std::vector<double> &s)
{
    if((n<1)||(m<1))return false;
    std::vector<double> L,D,Z((size_t)n*n,0.0);
    for(int i=0;i<n;i++)Z[(size_t)i*n+i]=1;
    if(!ld(n,Q,L,D))return false;
    reduction(n,L,D,Z);
    //(z = Z^T a)
    std::vector<double> z(n,0.0);
    for(int i=0;i<n;i++)for(int k=0;k<n;k++)z[i]+=Z[(size_t)k*n+i]*a[k];
    std::vector<double> E;
    if(!search(n,m,L,D,z,E,s))return false;
    //(F = Z^-T E: Z^T F = E, E's columns as rows of a row major n x m)
    std::vector<double> Zt((size_t)n*n),Er((size_t)n*m);
    for(int i=0;i<n;i++)for(int k=0;k<n;k++)Zt[(size_t)i*n+k]=Z[(size_t)k*n+i];
    for(int j=0;j<m;j++)for(int i=0;i<n;i++)Er[(size_t)i*m+j]=E[(size_t)j*n+i];
    if(!solve(Zt,n,Er,m,F))return false;
    for(double &f:F)f=rnd(f);
    return true;
}

double lambda_success(int n,const std::vector<double> &Q)
{
    //(bootstrapping's: each decorrelated ambiguity's conditional sigma, the
    //chance it rounds right, all of them together)
    if(n<1)return 0;
    std::vector<double> L,D,Z((size_t)n*n,0.0);
    for(int i=0;i<n;i++)Z[(size_t)i*n+i]=1;
    if(!ld(n,Q,L,D))return 0;
    reduction(n,L,D,Z);
    double p=1;
    for(int i=0;i<n;i++)p*=std::erf(1/(2*std::sqrt(2*std::max(D[(size_t)i],1e-30))));
    return p;
}

namespace {
//(wl_mw's log, for looking into it: GNSS_RTK_MWDUMP names a file, appended
//to; the main filter's only, never the shadow's)
FILE *mw_log()
{
    static FILE *f=nullptr;
    static bool tried=false;
    if(!tried)
    {
        tried=true;
        const char *p=getenv("GNSS_RTK_MWDUMP");
        if(p&&*p)f=fopen(p,"a");
    }
    return f;
}
//(wl_mw: a geostationary satellite's code multipath doesn't average out:
//its line of sight hardly moves. QZSS's QZS-3, -6 and -7 (qzss_geo_slot) and
//BeiDou's GEOs (C01-C05, C59-C63). On two GeoNet stations a few km apart, geodetic
//antennas and receivers both ends, all 5 wrong wide lanes of 65 were QZS-3's
//(J07), its MW 1.1 to 1.25 cycles off for hours, its batches' scatter small)
bool rtk_geo(const SatId &s)
{
    double lon=0;
    if(s.qzss())return qzss_geo_slot(s.prn,lon);
    if(s.system==System::BeiDou)return (s.prn<=5)||((s.prn>=59)&&(s.prn<=63));
    return false;
}
}

//---- the whole-cycle search (RtkSettings::search)
namespace {

struct AfTerms
{
    std::vector<float> f,de,dn,du;
    size_t size() const {return f.size();}
};
struct AfPeak
{
    double v=-2,e=0,n=0,u=0;
};

double af_at(const AfTerms &t,double e,double n,double u)
{
    double s=0;
    for(size_t i=0;i<t.size();i++)s+=std::cos(2*M_PI*((double)t.f[i]+t.de[i]*e+t.dn[i]*n+t.du[i]*u));
    return s/(double)t.size();
}

//a peak climbed from where it is, in steps down to 2.5 mm; one that may
//not come within far of (ae, an, au) (far > 0) stays where it is rather
void af_climb(const AfTerms &t,AfPeak &p,double far,double ae,double an,double au)
{
    p.v=af_at(t,p.e,p.n,p.u);
    for(double step=0.01;step>0.002;step*=0.5)
    {
        for(int it=0;it<20;it++)
        {
            AfPeak b=p;
            for(int a=-1;a<=1;a++)for(int c=-1;c<=1;c++)for(int d=-1;d<=1;d++)
            {
                if(!a&&!c&&!d)continue;
                const double e=p.e+a*step,n=p.n+c*step,u=p.u+d*step;
                if((far>0)&&(std::sqrt((e-ae)*(e-ae)+(n-an)*(n-an)+(u-au)*(u-au))<=far))continue;
                const double v=af_at(t,e,n,u);
                if(v>b.v)
                {
                    b.v=v;
                    b.e=e;
                    b.n=n;
                    b.u=u;
                }
            }
            if(b.v<=p.v)break;
            p=b;
        }
    }
}

//over the box (he m east and north of its centre, hv up and down, a point
//every step): the top best of them, 2 steps apart at least, each climbed to
//its peak; the best of those, and the best of them over far m from it
bool af_search(const AfTerms &t,double he,double hv,double step,double far,int top,AfPeak &best,AfPeak &next)
{
    const size_t m=t.size();
    if(!m||!(step>0))return false;
    static std::vector<float> tab;
    if(tab.empty())
    {
        tab.resize(4096);
        for(int i=0;i<4096;i++)tab[(size_t)i]=(float)std::cos(2*M_PI*(i+0.5)/4096.0);
    }
    const int ke=(int)std::floor(he/step),ku=(int)std::floor(hv/step);
    const int ne=2*ke+1,nu=2*ku+1;
    std::vector<float> A((size_t)ne*ne*nu,0.0f);
    auto fixed=[](double x)->uint32_t
    {
        x-=std::floor(x);
        if(!(x<1))x=0;
        return (uint32_t)(x*4294967296.0);
    };
    std::vector<uint32_t> st(m);
    for(size_t i=0;i<m;i++)st[i]=fixed((double)t.du[i]*step);
    for(int ie=0;ie<ne;ie++)for(int in=0;in<ne;in++)
    {
        const double e=(ie-ke)*step,n=(in-ke)*step,u0=-ku*step;
        float *acc=&A[((size_t)ie*ne+in)*nu];
        for(size_t i=0;i<m;i++)
        {
            uint32_t p=fixed((double)t.f[i]+t.de[i]*e+t.dn[i]*n+t.du[i]*u0);
            const uint32_t s=st[i];
            for(int iu=0;iu<nu;iu++)
            {
                acc[iu]+=tab[p>>20];
                p+=s;
            }
        }
    }
    auto at=[&](size_t k,AfPeak &p)
    {
        const int iu=(int)(k%nu),in=(int)((k/nu)%ne),ie=(int)(k/((size_t)nu*ne));
        p.e=(ie-ke)*step;
        p.n=(in-ke)*step;
        p.u=(iu-ku)*step;
        p.v=A[k]/(double)m;
    };
    //(the best points, 2 steps apart at least: each a peak to climb. A
    //point every 3 cm can be 2.6 cm from a peak, a fifth of its height
    //gone: the best one isn't told from the points alone)
    std::vector<size_t> order(A.size());
    for(size_t k=0;k<order.size();k++)order[k]=k;
    const size_t keep=std::min(order.size(),(size_t)4000);
    std::partial_sort(order.begin(),order.begin()+(long)keep,order.end(),[&](size_t a,size_t b){return A[a]>A[b];});
    std::vector<AfPeak> cand;
    for(size_t q=0;(q<keep)&&((int)cand.size()<std::max(2,top));q++)
    {
        AfPeak p;
        at(order[q],p);
        bool near=false;
        for(const AfPeak &c:cand)if((std::abs(c.e-p.e)<=2*step+1e-9)&&(std::abs(c.n-p.n)<=2*step+1e-9)&&(std::abs(c.u-p.u)<=2*step+1e-9))near=true;
        if(!near)cand.push_back(p);
    }
    if(cand.empty())return false;
    for(AfPeak &c:cand)af_climb(t,c,0,0,0,0);
    best=cand[0];
    for(const AfPeak &c:cand)if(c.v>best.v)best=c;
    //(the best elsewhere: of the climbed ones over far from it; none: the
    //best point over far from it, climbed without coming nearer)
    next=AfPeak();
    for(const AfPeak &c:cand)
    {
        const double d=std::sqrt((c.e-best.e)*(c.e-best.e)+(c.n-best.n)*(c.n-best.n)+(c.u-best.u)*(c.u-best.u));
        if((d>far)&&(c.v>next.v))next=c;
    }
    if(next.v<-1)
    {
        for(size_t q=0;q<keep;q++)
        {
            AfPeak p;
            at(order[q],p);
            if(std::sqrt((p.e-best.e)*(p.e-best.e)+(p.n-best.n)*(p.n-best.n)+(p.u-best.u)*(p.u-best.u))<=far)continue;
            next=p;
            af_climb(t,next,far,best.e,best.n,best.u);
            break;
        }
    }
    return true;
}

}

//---- the filter

void RtkFilter::reset()
{
    x.clear();
    P.clear();
    have_pos=false;
    cb=-1;
    code_n=0;
    last_t=NAN;
    amb.clear();
    fixed_run=0;
    base_band2=false;        //(the base's bands are learned again: it may have changed)
    base_band2_lost=0;
    //(the distance guard's state is kept: dist_on, dist_now and the bands
    //it goes by. Reset while too far (a wrong hold dropped without a
    //shadow, the base antenna's calibration changed, another base station),
    //it stays float only until max_km_back inside the limit, as without the
    //reset; cleared, it fixed at once inside the limit (9.5 km out on one
    //band): no hysteresis. The next epoch's distance, the base's then, ends
    //it as ever)
    for(int k=0;k<8;k++)
    {
        base_sig[k]=false;
        base_sig_lost[k]=0;
    }
    base_short_now=0;
    held.clear();
    held_now=0;
    fixes.clear();
    others.clear();
    prev_phase.clear();
    prev_phase_t=NAN;
    x_t=NAN;
    for(int j=0;j<9;j++)kept_cov[j]=0;
    still_n=0;
    still_hist.clear();
    search_held=false;
    search_wrong=false;
    known_held=false;
    known_run=0;
    search_eps.clear();
    riv_eps.clear();
    search_bests.clear();
    search_p0[0]=NAN;
    prev_vel[0]=NAN;
    last_vel[0]=NAN;
    gap_try_until=NAN;
    far_n=0;
    far_reset_due=false;
    shadow.reset();
    constrained=false;
    doubt_n=0;
    float_doubt_n=0;
    last_out=RtkResult();
    last_out_t=NAN;
    mp.clear();
    confirm_ints.clear();
    confirm_n=0;
    confirm_t=NAN;
    pref_last.clear();
    rejoin.clear();
    rejoin_bad_t.clear();
    share_since=NAN;
    held_drop_t=NAN;
    held_drop_pause=NAN;
    held_drop_last.clear();
    held_out.clear();
    //(long_km: the next epoch says, from the base it has then)
    ion.clear();
    long_on=false;
    //(wl_mw: the arcs learned again)
    mw.clear();
    wl_ref.clear();
    wl_n.clear();
}

void RtkFilter::adopt(const RtkFilter &o)
{
    x=o.x;
    P=o.P;
    have_pos=o.have_pos;
    cb=o.cb;
    last_t=o.last_t;
    amb=o.amb;
    mp=o.mp;
    ion=o.ion;
    long_on=o.long_on;
    //(wl_mw: the shadow's, the same epochs')
    mw=o.mw;
    wl_ref=o.wl_ref;
    wl_n=o.wl_n;
    fixed_run=0;
    held.clear();
    held_now=0;
    search_held=false;
    search_wrong=false;
    known_held=false;
    known_run=0;
    search_eps.clear();
    riv_eps.clear();
    search_bests.clear();
    search_p0[0]=NAN;
    still_hist.clear();
    fixes=o.fixes;
    others.clear();
    code_n=o.code_n;
    prev_phase=o.prev_phase;
    prev_phase_t=o.prev_phase_t;
    x_t=o.x_t;
    for(int j=0;j<9;j++)kept_cov[j]=o.kept_cov[j];
    for(int j=0;j<3;j++)
    {
        prev_vel[j]=o.prev_vel[j];
        last_vel[j]=o.last_vel[j];
    }
    last_vel_t=o.last_vel_t;
    prev_vel_var=o.prev_vel_var;
    still_n=o.still_n;
    gap_try_until=o.gap_try_until;
    far_n=0;
    far_reset_due=false;
    constrained=false;
    doubt_n=0;
    float_doubt_n=0;
    //(the integers being confirmed were the old state's)
    confirm_ints.clear();
    confirm_n=0;
    confirm_t=NAN;
    pref_last=o.pref_last;
    rejoin.clear();
    rejoin_bad_t.clear();
    //(share_hi: not after a wrong hold, until the float starts again)
    share_since=NAN;
    held_drop_t=NAN;
    held_drop_pause=NAN;
    held_drop_last.clear();
    held_out.clear();
}

//the satellites of an epoch's observations: each band's apart (a second
//band's as rtk_band2's satellite), from pvt_satellites and pvt_corrections
//at x; the Dopplers on L1's wavelength (with_doppler), as they take them;
//the ionosphere model's on each signal's own frequency (B1I's, L5's)
static std::vector<PvtSat> rtk_sats(const RtkEpoch &e,const double x[3],const EphemerisStore &store,const PvtSettings &ps,bool with_doppler,bool no_sbas)
{
    const double c=SPEED_OF_LIGHT,f1=1575.42e6;
    std::vector<PvtSat> out;
    for(int band=0;band<2;band++)
    {
        std::vector<PvtObs> po;
        std::map<SatId,double> freq;
        for(const RtkObs &o:e.obs)
        {
            if((rtk_is_band2(o.sat)!=(band==1))||!std::isfinite(o.C))continue;
            PvtObs p;
            p.sat=rtk_real(o.sat);
            p.tsv=e.t-o.C/c-((p.sat.system==System::BeiDou)?14.0:0.0);
            if(p.tsv<0)p.tsv+=604800;
            p.cn0=o.S;
            if(with_doppler)p.doppler=(std::isfinite(o.freq)&&(o.freq>0)&&(o.freq!=f1))?o.D*f1/o.freq:o.D;
            po.push_back(p);
            freq[p.sat]=o.freq;
        }
        if(po.empty())continue;
        PvtSettings q=ps;
        if(no_sbas)q.sbas=nullptr;
        q.corrections.gps_week=e.week;
        std::vector<PvtSat> sv=pvt_satellites(po,e.t,store,q);
        bool di=false;
        pvt_corrections(sv,x,store,q,di);
        for(PvtSat &s:sv)
        {
            const double f=freq[s.sat];
            if(std::isfinite(f)&&(f>0)&&(f!=f1))
            {
                const double k=(f1/f)*(f1/f);
                s.iono*=k;
                s.iono_rate*=k;
            }
            if(band==1)s.sat=rtk_band2(s.sat);
            out.push_back(s);
        }
    }
    return out;
}

double RtkFilter::max_km_for(bool two) const
{
    const double v=two?settings.max_km2:settings.max_km;
    if(!(v>0))return 0;//(not a number above 0: never fixed)
    return std::min(v,rtk_max_km_limit);
}

RtkResult RtkFilter::update(const RtkEpoch &rover,const RtkEpoch &base,const double bx[3],const EphemerisStore &store,const PvtSettings &ps,const double approx[3])
{
    //---- the distance guard (RtkSettings::max_km): the base's distance from
    //the filter's own position (the rover's fix before it has one), against
    //the limit for the bands its double differences have (the rover's and
    //the base's second band's phases, latched as base_band2 is); float only
    //beyond it, and until it's max_km_back back inside. A fix held as the
    //limit is crossed is dropped: the filter's state has its integers in it,
    //so it carries on from the shadow's, which never held (as a wrong hold's
    //drop does); without a shadow (check_hold off), from the start (reset()
    //keeps the guard's state, so its hysteresis holds across every reset)
    {
        auto has2=[](const RtkEpoch &e)
        {
            for(const RtkObs &o:e.obs)if(rtk_is_band2(o.sat)&&std::isfinite(o.L))return true;
            return false;
        };
        auto latch=[](bool now,bool &on,int &lost)
        {
            if(now)
            {
                on=true;
                lost=0;
            }
            else if(on&&(++lost>=30))
            {
                on=false;
                lost=0;
            }
        };
        latch(has2(rover),dist_r2,dist_r2_lost);
        latch(has2(base),dist_b2,dist_b2_lost);
    }
    const bool two=two_bands();
    const double lim=max_km_for(two);
    const double resume=std::max(0.0,lim-(std::isfinite(settings.max_km_back)?std::max(0.0,settings.max_km_back):0.0));
    double gkm=NAN;
    {
        const double *p=(have_pos&&(x.size()>=3)&&std::isfinite(x[0]))?x.data():approx;
        if(std::isfinite(p[0])&&std::isfinite(p[1])&&std::isfinite(p[2])&&std::isfinite(bx[0])&&std::isfinite(bx[1])&&std::isfinite(bx[2]))
            gkm=std::sqrt((p[0]-bx[0])*(p[0]-bx[0])+(p[1]-bx[1])*(p[1]-bx[1])+(p[2]-bx[2])*(p[2]-bx[2]))/1000;
    }
    if(std::isfinite(gkm))
    {
        if(!dist_on&&(gkm>lim))
        {
            dist_on=true;
            far_starts++;
        }
        else if(dist_on&&(gkm<resume))
        {
            dist_on=false;
            far_ends++;
        }
    }
    bool far_dropped=false;
    if(dist_on&&constrained)
    {
        far_drops++;
        far_dropped=true;
        if(shadow)adopt(*shadow);
        else reset();//(the guard's state kept)
    }
    dist_now=dist_on;
    if(dist_on)far_epochs++;
    const bool far=dist_on;
    //(float_only: no shadow either, and nothing to check)
    const bool checking=!settings.float_only&&settings.check_hold&&settings.hold&&(!settings.kinematic||settings.kinematic_hold);
    for(int j=0;j<3;j++)last_bx[j]=bx[j];
    const double tw=rover.week*604800.0+rover.t;
    auto keep=[&](const RtkResult &r0)->RtkResult
    {
        RtkResult r=r0;
        r.base_km=gkm;
        r.max_km=lim;
        r.resume_km=resume;
        r.bands=two?2:1;
        r.too_far=far;
        r.too_far_dropped=far_dropped;
        if(far_dropped)r.holding=holding();
        last_out=r;
        last_out_t=tw;
        //(wl_mw's log: a fixed epoch's integers, each DD against its reference)
        if(settings.wl_mw&&!is_shadow&&(r.mode==RtkResult::Fixed))
        {
            FILE *f=mw_log();
            if(f)for(const auto &kv:fix_ints)fprintf(f,"F %.1f %s %s %.0f\n",tw,kv.first.first.str().c_str(),kv.first.second.str().c_str(),kv.second);
        }
        return r;
    };
    //(rejoin_alarm: this epoch's satellites back off whole cycles with
    //those before, rejoin_alarm_s s back; rejoin_alarm of them, and held)
    auto rejoin_alarmed=[&]()->bool
    {
        for(int k=0;k<rejoin_bad_now;k++)rejoin_bad_t.push_back(tw);
        while(!rejoin_bad_t.empty()&&!(tw-rejoin_bad_t.front()<=settings.rejoin_alarm_s))rejoin_bad_t.pop_front();
        return (rejoin_bad_now>0)&&(settings.rejoin_alarm>0)&&((int)rejoin_bad_t.size()>=settings.rejoin_alarm)&&constrained;
    };
    if(!checking)
    {
        shadow.reset();
        doubt_n=0;
        float_doubt_n=0;
        RtkResult r=update_one(rover,base,bx,store,ps,approx);
        if(search_wrong)
        {
            //(nothing to carry on from: started again)
            const long long sd=search_drops+1,dh=dropped_holds+1;
            reset();
            search_drops=sd;
            dropped_holds=dh;
            r.dropped_hold=true;
            r.mode=std::min(r.mode,(int)RtkResult::Single);
            r.holding=false;
        }
        else if(rejoin_alarmed())
        {
            const long long rd=rejoin_drops+1,dh=dropped_holds+1;
            reset();
            rejoin_drops=rd;
            dropped_holds=dh;
            r.dropped_hold=true;
            r.by_rejoin=true;
            r.mode=std::min(r.mode,(int)RtkResult::Single);
            r.holding=false;
        }
        return keep(r);
    }
    //(the shadow: as this one, but never held, and each fix on its own.
    //Until this one holds, the two floats are the same)
    if(!shadow)shadow.reset(new RtkFilter);
    shadow->is_shadow=true;
    RtkSettings &q=shadow->settings;
    q=settings;
    q.hold=false;
    q.check_hold=false;
    q.search=false;//(the shadow: the ratio test's fixes only)
    q.known_pos[0]=NAN;
    q.bie=false;//(its positions aren't given out)
    q.cluster_n=std::numeric_limits<int>::max();
    q.first_ratio=std::max(settings.first_ratio,settings.check_ratio);
    q.kinematic_first_ratio=std::max(settings.kinematic_first_ratio,settings.check_ratio);
    shadow->float_check=(settings.check_float_n>0);//(its largest sets kept: check_float_n)
    q.share_hi=0;//(check_ratio for its every set: no share_ratio)
    //(check_ratio_only: the ratio test's fixes alone, its vetoes kept)
    if(settings.check_ratio_only)
    {
        q.post=0;
        q.post_lock_s=-1;
        q.coherent=0;
        q.coherent_few=0;
        q.coherent_evidence=0;
        q.coherent_rivals=0;
        q.rival_epochs=0;
        q.fix_success=0;
    }
    //(the distance guard's float only is the shadow's too: nothing it fixes
    //then is checked against, and its float goes on beside this one's, the
    //same, for when fixing starts again)
    shadow->dist_now=dist_now;
    const RtkResult sr=shadow->update_one(rover,base,bx,store,ps,approx);
    last_shadow=sr;
    RtkResult res=update_one(rover,base,bx,store,ps,approx);
    if(search_wrong)
    {
        //(what the search held was wrong, it says itself: carrying on from
        //the shadow's, which holds nothing)
        search_drops++;
        dropped_holds++;
        adopt(*shadow);
        RtkResult out=sr;
        out.dropped_hold=true;
        out.rejoin_off=rejoin_bad_now;
        out.holding=holding();
        return keep(out);
    }
    //(rejoin_n: satellites back off whole cycles where what's held puts
    //the antenna (pilots'), rejoin_alarm of them drop it; and each a
    //check_float_n epoch against it, below)
    if(rejoin_alarmed())
    {
        dropped_holds++;
        rejoin_drops++;
        adopt(*shadow);
        RtkResult out=sr;
        out.dropped_hold=true;
        out.by_rejoin=true;
        out.rejoin_off=rejoin_bad_now;
        out.holding=holding();
        return keep(out);
    }
    //(ref_age: the shadow's reference X may be one not held here, its DD
    //then each f(a,X) less a's held integer, the same for all of them on X
    //(X's own) as they're right: against the middle one, those off it)
    auto on_x=[&](const std::map<SatId,std::vector<double>> &v,int &with,int &against)
    {
        for(const auto &x:v)
        {
            if(x.second.size()<2)continue;
            std::vector<double> d=x.second;
            std::sort(d.begin(),d.end());
            const double m=d[(d.size()-1)/2];
            for(double e:d)if(std::abs(e-m)>0.5)against++;else with++;
            with--;//(the middle one itself)
        }
    };
    //(check_float_n: the shadow's largest set, this epoch's, against what's
    //held: static, or still check_float_still epochs, its float moving the
    //poor one (its phases' states white) and just stopped still that)
    if((settings.check_float_n>0)&&constrained&&!held.empty()&&(!settings.kinematic||(still()&&(still_n>=settings.check_float_still)))&&!shadow->float_ints.empty())
    {
        std::map<SatId,double> sd;
        for(const auto &h:held)
        {
            sd[h.first.first]=h.second;
            sd[h.first.second]=0;
        }
        const bool dbg=(getenv("GNSS_RTK_FLOATDBG")!=nullptr);
        int with=0,against=0;
        std::string away;
        std::map<SatId,std::vector<double>> xs;
        for(const auto &f:shadow->float_ints)
        {
            const auto a=sd.find(f.first.first),b=sd.find(f.first.second);
            if(settings.ref_age&&(a!=sd.end())&&(b==sd.end()))xs[f.first.second].push_back(f.second-a->second);
            if((a==sd.end())||(b==sd.end()))continue;
            const double d=f.second-(a->second-b->second);
            if(std::abs(d)>0.5)
            {
                against++;
                if(dbg)
                {
                    char b3[48];
                    snprintf(b3,sizeof(b3)," %s/%s%+.0f",f.first.first.str().c_str(),f.first.second.str().c_str(),d);
                    away+=b3;
                }
            }
            else with++;
        }
        on_x(xs,with,against);
        if(against>=std::max(1,settings.check_float_differ))
        {
            //(a run of them: one more than check_float_gap s after the last
            //starts it again)
            float_away++;
            if((float_doubt_n>0)&&!(tw-float_doubt_t<=settings.check_float_gap))float_doubt_n=0;
            float_doubt_n++;
            float_doubt_t=tw;
        }
        else if(with&&!against)
        {
            float_with++;
            float_doubt_n=0;
        }
        //(rejoin_n's pilots back off whole cycles: after this epoch's for,
        //which doesn't undo them)
        if(rejoin_bad_now>0)
        {
            if((float_doubt_n>0)&&!(tw-float_doubt_t<=settings.check_float_gap))float_doubt_n=0;
            float_doubt_n+=rejoin_bad_now;
            float_doubt_t=tw;
        }
        if(dbg)fprintf(stderr,"FCHK %.0f na %zu of %d ratio %.2f: %d with, %d against%s; doubt %d\n",rover.t,shadow->float_ints.size(),shadow->float_m,shadow->float_ratio,with,against,away.c_str(),float_doubt_n);
        if(float_doubt_n>=settings.check_float_n)
        {
            //(what was held was wrong: started again from the shadow's)
            dropped_holds++;
            float_drops++;
            adopt(*shadow);
            RtkResult out=sr;
            out.dropped_hold=true;
            out.by_float=true;
            out.rejoin_off=rejoin_bad_now;
            out.holding=holding();
            return keep(out);
        }
    }
    if(sr.mode!=RtkResult::Fixed)return keep(res);
    shadow_fixed++;
    if(!constrained||(res.mode<RtkResult::Dgnss))return keep(res);
    //(the shadow's integers against those held: each held DD's integer
    //against its reference, so any two of them; one hold's are against a
    //reference a system)
    int with=0,against=0;
    {
        std::map<SatId,double> sd;
        for(const auto &h:held)
        {
            sd[h.first.first]=h.second;
            sd[h.first.second]=0;
        }
        std::map<SatId,std::vector<double>> xs;
        for(const auto &f:shadow->fix_ints)
        {
            const auto a=sd.find(f.first.first),b=sd.find(f.first.second);
            if(settings.ref_age&&(a!=sd.end())&&(b==sd.end()))xs[f.first.second].push_back(f.second-a->second);
            if((a==sd.end())||(b==sd.end()))continue;
            if(std::abs((a->second-b->second)-f.second)>0.5)against++;
            else with++;
        }
        on_x(xs,with,against);
    }
    //(none of them held: by position, this one's fixed or float)
    if(!against&&!with)
    {
        double la,lo,h,e,n,u;
        ecef_to_lla(sr.x[0],sr.x[1],sr.x[2],la,lo,h);
        ecef_to_enu(res.x[0],res.x[1],res.x[2],la,lo,h,e,n,u);
        if((std::hypot(e,n)>settings.check_h)||(std::abs(u)>settings.check_v))against=1;
        else if((std::hypot(e,n)<=settings.cluster_h)&&(std::abs(u)<=settings.cluster_v))with=1;
    }
    if(!against)
    {
        if(with)
        {
            shadow_with++;
            doubt_n=0;
        }
        return keep(res);
    }
    shadow_away++;
    if(++doubt_n<settings.check_n)return keep(res);
    //(what was held was wrong: started again from the shadow's)
    dropped_holds++;
    adopt(*shadow);
    RtkResult out=sr;
    out.dropped_hold=true;
    out.rejoin_off=rejoin_bad_now;
    out.holding=holding();
    return keep(out);
}

void RtkFilter::add_state(double v,double var)
{
    const size_t n=x.size();
    std::vector<double> Q((n+1)*(n+1),0.0);
    for(size_t i=0;i<n;i++)for(size_t j=0;j<n;j++)Q[i*(n+1)+j]=P[i*n+j];
    Q[n*(n+1)+n]=var;
    P.swap(Q);
    x.push_back(v);
}

void RtkFilter::remove_states(std::vector<int> v)
{
    std::sort(v.begin(),v.end(),std::greater<int>());
    for(int r:v)if(r>=0)remove_state(r);
}

void RtkFilter::remove_state(int r)
{
    const size_t n=x.size();
    std::vector<double> Q((n-1)*(n-1));
    for(size_t i=0,a=0;i<n;i++)
    {
        if((int)i==r)continue;
        for(size_t j=0,b=0;j<n;j++)
        {
            if((int)j==r)continue;
            Q[a*(n-1)+b]=P[i*n+j];
            b++;
        }
        a++;
    }
    P.swap(Q);
    x.erase(x.begin()+r);
    for(auto &kv:amb)if(kv.second.i>r)kv.second.i--;
    for(auto &kv:mp)
    {
        if(kv.second.i>r)kv.second.i--;
        if(kv.second.j>r)kv.second.j--;
        if(kv.second.p>r)kv.second.p--;
        if(kv.second.a>r)kv.second.a--;
    }
    for(auto &kv:ion)if(kv.second.i>r)kv.second.i--;
}

bool RtkFilter::wl_fixed(const SatId &s,SatId &ref,int &n) const
{
    auto w=wl_n.find(s);
    auto a=mw.find(s);
    if((w==wl_n.end())||(a==mw.end()))return false;
    auto r=wl_ref.find(a->second.group);
    if(r==wl_ref.end())return false;
    ref=r->second;
    n=w->second;
    return true;
}

//(wl_mw) this epoch's MW: each satellite's arc on (or started again, its
//wide lane unfixed), each system's reference (the highest of the long arcs,
//kept while it's there), and each double difference's mean and its sigma from its own
//batches' scatter and the run's: those sure enough fixed, those fixed that
//have moved unfixed
void RtkFilter::wl_epoch(const std::vector<MwIn> &in,double tw)
{
    FILE *lg=is_shadow?nullptr:mw_log();
    const double B=std::max(1.0,settings.wl_batch);
    std::set<int> broken;//(groups whose reference's arc ended: their fixes go)
    std::set<SatId> now;
    auto is_ref=[&](const SatId &s,int g){auto r=wl_ref.find(g);return (r!=wl_ref.end())&&(r->second==s);};
    auto unfix=[&](const SatId &s,const char *why)
    {
        auto w=wl_n.find(s);
        if(w==wl_n.end())return;
        if(lg)fprintf(lg,"U %.1f %s %d %s\n",tw,s.str().c_str(),w->second,why);
        wl_n.erase(w);
        wl_unfixes++;
    };
    for(const MwIn &m:in)
    {
        if(!std::isfinite(m.v))continue;
        now.insert(m.sat);
        MwArc &a=mw[m.sat];
        bool same=(a.group==m.group);
        for(int j=0;j<4;j++)same=same&&(a.arcs[j]==m.arcs[j]);
        if(!same)
        {
            if(!a.t.empty()&&is_ref(m.sat,a.group))broken.insert(a.group);
            if(wl_n.count(m.sat))unfix(m.sat,"arc");
            a=MwArc();
            for(int j=0;j<4;j++)a.arcs[j]=m.arcs[j];
            a.group=m.group;
        }
        //(two hours at most: a live run's)
        if(a.t.size()>=7200)
        {
            a.t.erase(a.t.begin(),a.t.begin()+600);
            a.v.erase(a.v.begin(),a.v.begin()+600);
        }
        a.t.push_back(tw);
        a.v.push_back(m.v);
        a.last_t=tw;
        a.el=m.el;
        if(lg)fprintf(lg,"M %.1f %s %d %.1f %lld %lld %lld %lld %.4f %.4f %.4f\n",tw,m.sat.str().c_str(),m.group,m.el,
                      m.arcs[0],m.arcs[1],m.arcs[2],m.arcs[3],m.v,m.gfp,m.gfc);
    }
    for(auto it=mw.begin();it!=mw.end();)
    {
        if(tw-it->second.last_t>60)
        {
            if(is_ref(it->first,it->second.group))broken.insert(it->second.group);
            if(wl_n.count(it->first))unfix(it->first,"gone");
            it=mw.erase(it);
        }
        else ++it;
    }
    for(int g:broken)
    {
        std::vector<SatId> v;
        for(const auto &kv:wl_n)
        {
            auto a=mw.find(kv.first);
            if((a==mw.end())||(a->second.group==g))v.push_back(kv.first);
        }
        for(const SatId &s:v)unfix(s,"reference");
        wl_ref.erase(g);
    }
    //(each group's reference: kept while it's here; else one of the long
    //arcs here (below), the fixes put against it if it had one itself, else
    //unfixed)
    std::map<int,std::vector<SatId>> grp;
    for(const SatId &s:now)grp[mw[s].group].push_back(s);
    for(auto &g:grp)
    {
        auto r=wl_ref.find(g.first);
        if((r!=wl_ref.end())&&now.count(r->second))continue;
        //(of those whose arcs are four fifths of the longest's at least, the
        //highest: a low one's code multipath is in every DD against it)
        size_t longest=0;
        for(const SatId &s:g.second)longest=std::max(longest,mw[s].t.size());
        SatId best=g.second[0];
        bool have=false;
        for(const SatId &s:g.second)
        {
            if(5*mw[s].t.size()<4*longest)continue;
            if(!have||(mw[s].el>mw[best].el))best=s;
            have=true;
        }
        if(r!=wl_ref.end())
        {
            const SatId old=r->second;
            auto nb=wl_n.find(best);
            if(nb!=wl_n.end())
            {
                const int d=nb->second;
                std::map<SatId,int> moved;
                for(const auto &kv:wl_n)
                {
                    auto a=mw.find(kv.first);
                    if((a!=mw.end())&&(a->second.group==g.first)&&(kv.first!=best))moved[kv.first]=kv.second-d;
                }
                if(mw.count(old))moved[old]=-d;
                for(auto it=wl_n.begin();it!=wl_n.end();)
                {
                    auto a=mw.find(it->first);
                    if((a!=mw.end())&&(a->second.group==g.first))it=wl_n.erase(it);
                    else ++it;
                }
                for(const auto &kv:moved)wl_n[kv.first]=kv.second;
            }
            else
            {
                std::vector<SatId> v;
                for(const auto &kv:wl_n)
                {
                    auto a=mw.find(kv.first);
                    if((a!=mw.end())&&(a->second.group==g.first))v.push_back(kv.first);
                }
                for(const SatId &s:v)unfix(s,"reference");
            }
        }
        wl_ref[g.first]=best;
        if(lg)fprintf(lg,"R %.1f %d %s\n",tw,g.first,best.str().c_str());
    }
    //(each DD at the epochs both have: its completed batches' means)
    struct St
    {
        SatId s,ref;
        double mean=0,s2=0;
        int nb=0;
    };
    std::vector<St> st;
    double pool_d2=0,pool_lag=0;
    int pool_dof=0;
    //(and at longer scales: blocks of 2, 4, 8 ... batches, their means'
    //scatter pooled the same way: a code's multipath and its antenna's delay
    //with elevation change over tens of minutes, and a mean over an arc is no
    //surer than its halves agree)
    std::map<int,std::pair<double,int>> pool_k;
    for(const auto &g:grp)
    {
        auto r=wl_ref.find(g.first);
        if(r==wl_ref.end())continue;
        const MwArc &ar=mw[r->second];
        for(const SatId &s:g.second)
        {
            if(s==r->second)continue;
            const MwArc &as=mw[s];
            //(the epochs both have, merged; batches of B s from the first)
            std::vector<double> bm;
            std::vector<long long> bk;
            double t0=NAN,sum=0,step=1e9;
            long long k_cur=-1;
            int cnt=0;
            size_t i=0,j=0;
            //(a batch counts if its epochs cover half of it: at 1 Hz 30 of 60;
            //a 30 s RINEX's every epoch is 30 s of it. The step: the
            //satellite's arc's mean, from one epoch to the next)
            if(as.t.size()>=2)step=(as.t.back()-as.t.front())/(double)(as.t.size()-1);
            if(!(step>=0.05)||!(step<1e8))step=1;
            auto close=[&]()
            {
                if((k_cur>=0)&&(cnt*step>=B/2-1e-6))
                {
                    bm.push_back(sum/cnt);
                    bk.push_back(k_cur);
                }
            };
            while((i<as.t.size())&&(j<ar.t.size()))
            {
                if(as.t[i]<ar.t[j]-1e-3){i++;continue;}
                if(ar.t[j]<as.t[i]-1e-3){j++;continue;}
                if(!std::isfinite(t0))t0=as.t[i];
                const long long k=(long long)std::floor((as.t[i]-t0)/B+1e-9);
                if(k!=k_cur)
                {
                    close();
                    k_cur=k;
                    sum=0;
                    cnt=0;
                }
                sum+=as.v[i]-ar.v[j];
                cnt++;
                i++;
                j++;
            }
            //(the last batch only once it's whole)
            if(std::isfinite(t0)&&(k_cur>=0)&&((long long)std::floor((tw-t0)/B+1e-9)>k_cur))close();
            St q;
            q.s=s;
            q.ref=r->second;
            q.nb=(int)bm.size();
            if(q.nb>0)
            {
                double m=0;
                for(double v:bm)m+=v;
                m/=q.nb;
                q.mean=m;
                if(q.nb>=2)
                {
                    double d2=0,lag=0;
                    for(size_t b=0;b<bm.size();b++)
                    {
                        d2+=(bm[b]-m)*(bm[b]-m);
                        if((b+1<bm.size())&&(bk[b+1]==bk[b]+1))lag+=(bm[b]-m)*(bm[b+1]-m);
                    }
                    q.s2=d2/(q.nb-1);
                    pool_d2+=d2;
                    pool_lag+=lag;
                    pool_dof+=q.nb-1;
                    //(blocks of k batches whole: k consecutive batches)
                    for(int k=2;2*k<=q.nb;k*=2)
                    {
                        std::map<long long,std::pair<double,int>> blk;
                        for(size_t b=0;b<bm.size();b++)
                        {
                            auto &e=blk[bk[b]/k];
                            e.first+=bm[b];
                            e.second++;
                        }
                        std::vector<double> mk;
                        for(const auto &e:blk)if(e.second.second==k)mk.push_back(e.second.first/k);
                        if(mk.size()<2)continue;
                        double mm=0,dd=0;
                        for(double v:mk)mm+=v;
                        mm/=mk.size();
                        for(double v:mk)dd+=(v-mm)*(v-mm);
                        pool_k[k].first+=dd;
                        pool_k[k].second+=(int)mk.size()-1;
                    }
                }
            }
            st.push_back(q);
        }
    }
    //(the run's pooled scatter of a batch mean, and its batches' lag-one
    //correlation: the variance of a mean of nb batches is the scatter times
    //(1 + rho) / (1 - rho) over nb)
    const double s2pool=(pool_dof>0)?pool_d2/pool_dof:NAN;
    const double rho=(pool_d2>0)?pool_lag/pool_d2:0.0;
    const double gain=(rho>0)?std::min(20.0,(1+rho)/(1-std::min(rho,0.95))):1.0;
    struct Cand
    {
        SatId s,ref;
        double mean,sd,p;
        int nb;
    };
    std::vector<Cand> cand;
    for(const St &q:st)
    {
        if(q.nb<std::max(2,settings.wl_min_batches))
        {
            if(wl_n.count(q.s)&&(q.nb<2))unfix(q.s,"short");
            continue;
        }
        double s2=q.s2;
        if(std::isfinite(s2pool)&&(settings.wl_prior_dof>0))s2=std::max(s2,(settings.wl_prior_dof*s2pool+(q.nb-1)*q.s2)/(settings.wl_prior_dof+q.nb-1));
        double v=std::max(s2,1e-12)*gain/q.nb;
        //(a mean of nb batches no surer than k-batch blocks' scatter over nb/k
        //of them, at every scale up to half the arc, the run's pooled: once
        //the errors stop averaging down, that's what's left)
        for(const auto &pk:pool_k)if((2*pk.first<=q.nb)&&(pk.second.second>=3))v=std::max(v,pk.second.first/pk.second.second*pk.first/q.nb);
        const double sd=std::sqrt(v);
        //(the log: each DD's mean and sigma every 10 s, for trying the rules
        //on it afterwards)
        if(lg&&(std::fmod(tw,10.0)<0.5))fprintf(lg,"S %.1f %s %s %.3f %.3f %d %.3f\n",tw,q.s.str().c_str(),q.ref.str().c_str(),q.mean,sd,q.nb,std::sqrt(std::max(q.s2,0.0)));
        auto w=wl_n.find(q.s);
        if(w!=wl_n.end())
        {
            const double d=std::abs(q.mean-w->second);
            if((d>0.25)&&(d>settings.wl_drop_z*sd))unfix(q.s,"moved");
            continue;
        }
        const double nn=std::round(q.mean);
        if(std::abs(q.mean-nn)>std::min(settings.wl_frac_max,3*sd))continue;
        cand.push_back({q.s,q.ref,q.mean,sd,std::erf(0.5/(sd*std::sqrt(2.0))),q.nb});
    }
    std::sort(cand.begin(),cand.end(),[](const Cand &a,const Cand &b){return a.sd<b.sd;});
    double prod=1;
    for(const Cand &k:cand)
    {
        if(prod*k.p<settings.wl_success)break;
        prod*=k.p;
        wl_n[k.s]=(int)std::lround(k.mean);
        wl_fixes++;
        if(!std::isfinite(wl_first_t))wl_first_t=tw;
        if(lg)fprintf(lg,"W %.1f %s %s %ld %.3f %.3f %d %.6f s2pool %.3f rho %.2f\n",tw,k.s.str().c_str(),k.ref.str().c_str(),std::lround(k.mean),k.mean,k.sd,k.nb,k.p,s2pool,rho);
    }
}

RtkResult RtkFilter::update_one(const RtkEpoch &rover,const RtkEpoch &base,const double bx[3],const EphemerisStore &store,const PvtSettings &ps_in,const double approx[3])
{
    RtkResult res;
    fix_ints.clear();
    float_ints.clear();//(this epoch's only, if it returns early)
    float_ratio=NAN;
    float_m=0;
    rejoin_bad_now=0;
    const double c=SPEED_OF_LIGHT;
    for(int j=0;j<3;j++)res.x[j]=approx[j];
    res.mode=RtkResult::Single;
    //(as they were, if it returns early)
    res.still=still();
    res.holding=holding();
    const double age=(rover.week-base.week)*604800.0+(rover.t-base.t);
    res.age=age;
    if(!std::isfinite(age)||(std::abs(age)>settings.max_age)||!std::isfinite(approx[0]))return res;
    epochs++;
    //(a base with a second band's observations (rtk_band2) is a two-band
    //base: a one-band base's sets are kept slow and safe. 30 base epochs in
    //a row without one unlatch it, so a base switched to a one-band one in
    //the same run is caught)
    {
        bool has2=false;
        for(const RtkObs &o:base.obs)if(rtk_is_band2(o.sat)){has2=true;break;}
        if(has2){base_band2=true;base_band2_lost=0;}
        else if(base_band2&&(++base_band2_lost>=30)){base_band2=false;base_band2_lost=0;}
    }
    //(and a system at a time, base_short: a band the rover tracks whose
    //carrier phases the base never sends while it sends that system's other
    //band. GeoNet's RINEX has BeiDou's B1I and B2I, not B2a: against it an
    //LC29H's BeiDou is on one band, its B2a phases in no double difference.
    //Latched as base_band2: 30 base epochs in a row without unlatch a band)
    {
        bool bs[8]={false,false,false,false,false,false,false,false},rs[8]={false,false,false,false,false,false,false,false};
        for(const RtkObs &o:base.obs)
        {
            const int k=rtk_sig_index(o.sat);
            if((k>=0)&&std::isfinite(o.L))bs[k]=true;
        }
        for(const RtkObs &o:rover.obs)
        {
            const int k=rtk_sig_index(o.sat);
            if((k>=0)&&std::isfinite(o.L))rs[k]=true;
        }
        base_short_now=0;
        for(int k=0;k<8;k++)
        {
            if(bs[k]){base_sig[k]=true;base_sig_lost[k]=0;}
            else if(base_sig[k]&&(++base_sig_lost[k]>=30)){base_sig[k]=false;base_sig_lost[k]=0;}
        }
        for(int k=0;k<8;k++)if(rs[k]&&!base_sig[k]&&base_sig[k^4])base_short_now|=1<<k;
    }
    //(the ambiguities a fix by the candidates' weights needs, this epoch)
    const int post_n_now=post_n_need();
    //(the satellites' orbits and clocks as the rover's fixes have them, SBAS's
    //corrections left out: they'd cancel, if they were the same at both)
    PvtSettings ps=ps_in;
    ps.sbas=nullptr;
    //(the rover's time on through the weeks: every time kept is in it. Until
    //2 December the ambiguities' were the time of week, and a run through
    //GPS's Sunday 00:00 (Sunday afternoon in New Zealand) fixed none of the
    //arcs from before it until they slipped)
    const double tw=rover.week*604800.0+rover.t;
    const double dt=std::isfinite(last_t)?std::max(0.0,(tw-last_t)):1.0;
    last_confirm_epoch=last_t;
    const double t_before=last_t;//(rejoin_n: the epoch before this one's)
    last_t=tw;

    //---- the satellites at each receiver
    auto sats_of=[&](const RtkEpoch &e,const double *xr)->std::vector<PvtSat>
    {
        return rtk_sats(e,xr,store,ps,false,false);
    };
    //---- time update
    if(!have_pos)
    {
        x.assign(4,0.0);
        P.assign(16,0.0);
        for(int j=0;j<3;j++)
        {
            x[j]=approx[j];
            P[(size_t)j*4+j]=100*100;
        }
        //(the troposphere: the model's at each station's height, its
        //error at the rover's zenith a state, as the base and
        //the rover can be at different heights)
        P[3*4+3]=settings.tropo_sd*settings.tropo_sd;
        //(code_bias_sd: the codes' shared error, a position's worth)
        cb=-1;
        if(settings.code_bias_sd>0)
        {
            cb=(int)x.size();
            const double s0=std::max(settings.code_bias_sd,settings.code_bias_sd0);
            for(int j=0;j<3;j++)add_state(0,s0*s0);
        }
        have_pos=true;
        float_since=tw;
        share_since=tw;
    }
    //(kinematic: kept where it was across a gap, still, and no fix since in
    //still_gap_try s: it had moved. Started again, and what it learnt there
    //with it: the ambiguities started since the gap were started at the
    //wrong place, and the TDCP from the last phases, worked out there, would
    //carry it back to it)
    if(settings.kinematic&&((std::isfinite(gap_try_until)&&(tw>gap_try_until))||far_reset_due))
    {
        if(!far_reset_due)gaps_moved++;
        far_reset_due=false;
        gap_try_until=NAN;
        far_n=0;
        still_n=0;
        code_n=0;
        fixes.clear();
        others.clear();
        held.clear();
        held_now=0;
        fixed_run=0;
        constrained=false;
        doubt_n=0;
        float_doubt_n=0;
        while(!amb.empty())
        {
            const int i=amb.begin()->second.i;
            amb.erase(amb.begin());
            remove_state(i);
        }
        while(!mp.empty())
        {
            const Mp m=mp.begin()->second;
            mp.erase(mp.begin());
            remove_states({m.i,m.j,m.p,m.a});
        }
        //(long_km's ionosphere states, as the code's: started again with it)
        while(!ion.empty())
        {
            const int i=ion.begin()->second.i;
            ion.erase(ion.begin());
            remove_state(i);
        }
        prev_phase.clear();
        prev_phase_t=NAN;
        prev_vel[0]=NAN;
        last_vel[0]=NAN;
        for(int j=0;j<3;j++)
        {
            x[j]=approx[j];
            for(size_t k=0;k<x.size();k++)P[(size_t)j*x.size()+k]=P[k*x.size()+j]=0;
            P[(size_t)j*x.size()+j]=30*30;
        }
    }
    const size_t n0=x.size();
    //(keep_prev_phase: as it was before this epoch's step, for an epoch with
    //nothing to update it with to be undone)
    //(and what the time update added to the position's covariance, for the
    //phases kept across it; restarted: from the rover's own fix, nothing
    //from before to keep)
    struct Undo
    {
        bool on=false,by_doppler=false,still=false,restarted=false;
        double x_t=NAN,step[3]={0,0,0},cov[9]={0,0,0,0,0,0,0,0,0},prev_vel[3]={NAN,NAN,NAN},prev_vel_var=NAN,last_vel[3]={NAN,NAN,NAN},last_vel_t=NAN;
        int still_n=0,far_n=0;
        long long code_n=0;
    } undo;
    bool carried=false;//(rejoin_n: kinematic, this epoch's place by the Doppler, or across a gap)
    if(settings.keep_prev_phase)
    {
        undo.still_n=still_n;
        undo.far_n=far_n;
        undo.code_n=code_n;
        undo.x_t=x_t;
        for(int j=0;j<3;j++)
        {
            undo.prev_vel[j]=prev_vel[j];
            undo.last_vel[j]=last_vel[j];
        }
        undo.prev_vel_var=prev_vel_var;
        undo.last_vel_t=last_vel_t;
    }
    if(settings.kinematic)
    {
        //(moved on by the rover's time differenced carrier phase, what the
        //filter knows kept; else started again from the rover's own fix:
        //the carrier phase, through the ambiguities, then puts it)
        double step[3],cov[9];
        bool by_doppler=false;
        gap_carried=false;
        const bool tdok=settings.kinematic_tdcp&&tdcp(rover,store,ps,step,cov,by_doppler);
        carried=!tdok||by_doppler;
        for(int j=0;j<3;j++)step_taken[j]=0;
        still_ended=false;
        if(!tdok)step_taken[0]=1e9;//(no step to be had: the search's epochs aren't this place's any more)
        if(tdok)
        {
            tdcp_ok++;
            if(by_doppler)doppler_steps++;
            //(gap_carry: what was being confirmed was from before the gap, as
            //when started again)
            if(gap_carried)
            {
                gap_carries++;
                fixes.clear();
                others.clear();
            }
            //(still: the step nothing, past still_move and three sigma, for
            //still_epochs in a row: held where it is, as static, but for
            //still_q; moving on: what static's fixes said, gone. The
            //Doppler's step: still stays still while it's under still_move,
            //a mass loss of lock not taking what it knew away)
            const double sd=std::sqrt((cov[0]+cov[4]+cov[8])/3);
            const double len=std::sqrt(step[0]*step[0]+step[1]*step[1]+step[2]*step[2]);
            if(by_doppler&&(len<settings.still_move)){}
            else if(!by_doppler&&(len<std::max(settings.still_move,3*sd)))still_n++;
            else
            {
                if(still_n>=settings.still_epochs)
                {
                    still_fixes=fixes;
                    still_others=others;
                    still_n_before=still_n;
                    fixes.clear();
                    others.clear();
                    still_ends++;
                    still_ended=true;
                }
                still_n=0;
            }
            if(still())still_epochs_n++;
            //(still_q_held: while fixes are held the position is the
            //phases' anyway, and may creep)
            if(still())
            {
                const double q=((holding()&&(settings.still_q_held>settings.still_q))?settings.still_q_held:settings.still_q)*dt;
                for(int j=0;j<3;j++)P[(size_t)j*n0+j]+=q;
                if(settings.keep_prev_phase)
                {
                    undo.on=!still_ended;
                    undo.still=true;
                    for(int j=0;j<3;j++)undo.cov[j*4]=q;
                }
            }
            else
            {
                //(keep_prev_phase: a step from phases kept across epochs,
                //their time updates' covariance with it)
                if(settings.keep_prev_phase&&!by_doppler)for(int j=0;j<9;j++)cov[j]+=kept_cov[j];
                for(int j=0;j<3;j++)
                {
                    x[j]+=step[j];
                    step_taken[j]=step[j];
                }
                for(int a=0;a<3;a++)for(int b=0;b<3;b++)P[(size_t)a*n0+b]+=cov[a*3+b];
                if(settings.keep_prev_phase)
                {
                    undo.on=!still_ended;
                    for(int j=0;j<3;j++)undo.step[j]=step[j];
                    for(int j=0;j<9;j++)undo.cov[j]=cov[j];
                }
            }
            undo.by_doppler=by_doppler;
        }
        else
        {
            //(a gap in the rover's epochs, or most of its satellites lost at
            //once, and no step to be had. Still before: still, kept where it
            //was with still_gap_sd's give, as static would, for still_gap_try
            //s: if it's where it was, the new carrier phases fix there at once
            //(the integers fit); if not, they don't, and it starts again. Its
            //own fix is no help: 12 m out just after, on 7 satellites. Until 2
            //December started again: a still antenna's 22 s without epochs, 20
            //minutes to fix again)
            const double gap=std::isfinite(prev_phase_t)?tw-prev_phase_t:1e9;
            fixes.clear();
            others.clear();
            prev_vel[0]=NAN;
            last_vel[0]=NAN;
            if(still()&&(gap<=settings.still_gap))
            {
                gaps_bridged++;
                //(from when its new carrier phases can be fixed: none for
                //min_lock_s. Until 2 December still_gap_try from the gap,
                //which then never fixed in time)
                gap_try_until=tw+settings.min_lock_s+settings.still_gap_try;
                for(int j=0;j<3;j++)P[(size_t)j*n0+j]+=settings.still_gap_sd*settings.still_gap_sd;
                for(int j=0;j<3;j++)undo.cov[j*4]=settings.still_gap_sd*settings.still_gap_sd;
                if(std::isfinite(share_since))share_since=tw;
            }
            else
            {
                undo.restarted=true;
                tdcp_fail++;
                if(still())still_ends++;
                still_n=0;
                code_n=0;
                float_since=tw;
                share_since=tw;
                for(int j=0;j<3;j++)
                {
                    x[j]=approx[j];
                    for(size_t k=0;k<n0;k++)P[(size_t)j*n0+k]=P[k*n0+j]=0;
                    P[(size_t)j*n0+j]=30*30;
                }
            }
        }
        x_t=tw;
    }
    else for(int j=0;j<3;j++)P[(size_t)j*n0+j]+=1e-8*dt;
    //(share_hi: moving, its share_after from when it's still again)
    if(settings.kinematic&&!still()&&std::isfinite(share_since))share_since=tw;
    //(moving, phase_tau_moving 0: the carrier phase's error as before, new
    //each epoch: its states left out. With them, the position free from
    //one epoch to the next traded off against them, and held fixes sat 5
    //to 8 cm out for minutes, the antenna taken to be moving)
    const bool phase_white_now=settings.kinematic&&!still()&&!(settings.phase_tau_moving>0);
    if(debug_hold_pos&&std::isfinite(debug_pos[0]))for(int j=0;j<3;j++)
    {
        x[j]=debug_pos[j];
        for(size_t k=0;k<n0;k++)P[(size_t)j*n0+k]=P[k*n0+j]=0;
        P[(size_t)j*n0+j]=1e-8;
    }
    //(long_km, the far model on: the troposphere left a Gauss-Markov state,
    //long_tropo_sd at the zenith at most; else tropo_q's random walk)
    if(long_on&&(settings.long_tropo_sd>0))
    {
        const double f=std::exp(-dt/std::max(1.0,settings.long_tropo_tau));
        for(size_t k=0;k<n0;k++)
        {
            P[3*n0+k]*=f;
            P[k*n0+3]*=f;
        }
        P[3*n0+3]+=settings.long_tropo_sd*settings.long_tropo_sd*(1-f*f);
        x[3]*=f;
    }
    else P[3*n0+3]+=settings.tropo_q*dt;
    //(and each satellite's ionosphere state: its memory, and what's new)
    if(long_on)for(const auto &kv:ion)
    {
        const size_t s=(size_t)kv.second.i;
        const double f=std::exp(-dt/std::max(1.0,settings.long_iono_tau));
        for(size_t k=0;k<n0;k++)
        {
            P[s*n0+k]*=f;
            P[k*n0+s]*=f;
        }
        P[s*n0+s]+=kv.second.sd*kv.second.sd*(1-f*f);
        x[s]*=f;
    }
    //(code_bias_sd: on by dt, its memory and what's new)
    if(cb>=0)
    {
        const double f=std::exp(-dt/std::max(1.0,settings.code_bias_tau));
        for(int j=0;j<3;j++)
        {
            const size_t q=(size_t)(cb+j);
            for(size_t k=0;k<n0;k++)
            {
                P[q*n0+k]*=f;
                P[k*n0+q]*=f;
            }
            P[q*n0+q]+=settings.code_bias_sd*settings.code_bias_sd*(1-f*f);
            x[q]*=f;
        }
    }
    for(auto &kv:amb)P[(size_t)kv.second.i*n0+kv.second.i]+=settings.amb_q*dt;
    //(code_tau: each code error state on by dt: its memory, and what's new)
    if((settings.code_tau>0)||(settings.phase_tau>0)||(settings.iono_tau>0))
    {
        auto decay=[&](int s,double tau,double sd)
        {
            if(s<0)return;
            const double f=std::exp(-dt/std::max(0.1,tau));
            for(size_t k=0;k<n0;k++)
            {
                P[(size_t)s*n0+k]*=f;
                P[k*n0+(size_t)s]*=f;
            }
            P[(size_t)s*n0+s]+=sd*sd*(1-f*f);
            x[(size_t)s]*=f;
        };
        const double tau=(settings.kinematic&&!still())?settings.code_tau_moving:settings.code_tau;
        const double ptau=(settings.kinematic&&!still())?((settings.phase_tau_moving>0)?settings.phase_tau_moving:settings.phase_tau):settings.phase_tau;
        for(const auto &kv:mp)
        {
            decay(kv.second.i,tau,kv.second.sd);
            decay(kv.second.j,settings.code_slow_tau,settings.code_slow_sd);
            decay(kv.second.p,ptau,kv.second.psd);
            decay(kv.second.a,settings.iono_tau,kv.second.asd);
        }
    }

    double xr[3]={x[0],x[1],x[2]};
    const double xu[3]={x[0],x[1],x[2]};//(keep_prev_phase: where the time update put it)
    const std::vector<PvtSat> svr=sats_of(rover,xr),svb=sats_of(base,bx);
    //(kinematic, TDCP: this epoch's rover carrier phases, for the next's
    //step; at every return from here on, as the position's been moved on)
    auto keep_phases=[&]()
    {
        if(!settings.kinematic||!settings.kinematic_tdcp)return;
        //(keep_prev_phase: none this epoch, last epoch's kept, their time
        //with them; their ranges moved by what the update moved it, so the
        //next step from them takes the place of this epoch's time update's
        //and leaves its measurements' in)
        std::map<SatId,PrevPhase> was;
        if(settings.keep_prev_phase)was.swap(prev_phase);
        const double was_t=prev_phase_t;
        prev_phase.clear();
        prev_phase_t=tw;
        const double p[3]={x[0],x[1],x[2]};
        for(const PvtSat &sv:svr)
        {
            const RtkObs *ro=nullptr;
            for(const RtkObs &o:rover.obs)if(o.sat==sv.sat)ro=&o;
            if(!ro||!std::isfinite(ro->L)||!std::isfinite(ro->C)||ro->half||(ro->arc<0))continue;
            double S[3],V[3];
            pvt_rotated(sv,p,true,S,V);
            PrevPhase q;
            q.arc=ro->arc;
            q.phi=(c/ro->freq)*ro->L+(sv.rho-ro->C);
            q.g=std::sqrt((S[0]-p[0])*(S[0]-p[0])+(S[1]-p[1])*(S[1]-p[1])+(S[2]-p[2])*(S[2]-p[2]));
            for(int j=0;j<3;j++)q.e[j]=(S[j]-p[j])/q.g;
            q.tropo=sv.tropo;
            q.iono=sv.iono;
            prev_phase[sv.sat]=q;
        }
        //(too few this epoch for a step from them (phase_step's six) and
        //more last time: last time's. Not after a restart from the rover's
        //own fix: moved by its update, they'd carry that fix's error on. The
        //step from them then has this epoch's time update's covariance as
        //well: with the update's correction kept, its error is the
        //position's now less that step's, which the update didn't take
        //out (all of it, the code's gain near 1))
        if(!settings.keep_prev_phase)return;
        if((prev_phase.size()<6)&&(was.size()>prev_phase.size())&&std::isfinite(was_t)&&!undo.restarted)
        {
            const double u[3]={x[0]-xu[0],x[1]-xu[1],x[2]-xu[2]};
            for(auto &kv:was)kv.second.g-=kv.second.e[0]*u[0]+kv.second.e[1]*u[1]+kv.second.e[2]*u[2];
            prev_phase.swap(was);
            prev_phase_t=was_t;
            for(int j=0;j<9;j++)kept_cov[j]+=undo.cov[j];
            phases_kept++;
        }
        else for(int j=0;j<9;j++)kept_cov[j]=0;
    };
    struct One
    {
        SatId sat;
        int group=0;
        int pgroup=0;        //(its phase's: all on L1 together, inter_system)
        double isb=0;        //(its phase's bias against GPS's, cycles, inter_system)
        const RtkObs *r=nullptr,*b=nullptr;
        const PvtSat *sr=nullptr,*sb=nullptr;
        double lambda=0;
        bool phase=false;
        double el=0;
        double var_c=0,var_p=0;
        double gm_sd=0;      //(code_tau: its code error state's sigma)
        double pgm_sd=0;     //(phase_tau: its phase error state's)
        double agm_sd=0;     //(iono_tau: its ionosphere error state's)
        double var_p_all=0;  //(its phase's whole variance, the state's part too: the fixes' residuals' check)
        bool code=true;      //(code_cn0_mask: its code in)
        double bant=0;       //(base_antenna: its range correction at the base, m, taken off its code and phase)
        double mu=1;         //(long_km: its satellite's ionosphere state on this signal, (1575.42 / its MHz)^2)
        double ion_sd=0;     //(and that state's sigma, m at L1's frequency)
        double ion_all=0;    //(long_km: its whole ionosphere sigma, the state's and the white part's, m at L1's frequency: long_iono_k's)
    };
    const double bl=std::sqrt((x[0]-bx[0])*(x[0]-bx[0])+(x[1]-bx[1])*(x[1]-bx[1])+(x[2]-bx[2])*(x[2]-bx[2]));
    //---- (long_km) the far model: on beyond long_km with both receivers'
    //second band's phases this epoch, off 1 km back inside. Coming on: the
    //troposphere's sigma up to its bound (each satellite's ionosphere state
    //starts as it's seen, below); going: the ionosphere states taken out
    //(what they knew forgotten), the troposphere left as it is
    if(settings.long_km>0)
    {
        const double km=bl/1000;
        bool two=false;
        for(const RtkObs &o:rover.obs)
        {
            if(two||!rtk_is_band2(o.sat)||!std::isfinite(o.L))continue;
            for(const RtkObs &b:base.obs)if((b.sat==o.sat)&&std::isfinite(b.L)){two=true;break;}
        }
        if(!long_on&&two&&(km>settings.long_km))
        {
            long_on=true;
            long_starts++;
            const size_t n=x.size();
            const double s2=settings.long_tropo_sd*settings.long_tropo_sd;
            if(P[3*n+3]<s2)P[3*n+3]=s2;
        }
        else if(long_on&&(km<settings.long_km-1))
        {
            long_on=false;
            long_ends++;
            std::vector<int> v;
            for(const auto &kv:ion)v.push_back(kv.second.i);
            ion.clear();
            remove_states(v);
        }
    }
    else if(long_on)
    {
        long_on=false;
        std::vector<int> v;
        for(const auto &kv:ion)v.push_back(kv.second.i);
        ion.clear();
        remove_states(v);
    }
    if(long_on)long_epochs++;
    res.long_model=long_on;
    res.long_base_km=bl/1000;
    std::vector<One> all;
    for(const PvtSat &a:svr)
    {
        const RtkObs *ro=nullptr,*bo=nullptr;
        const PvtSat *bs=nullptr;
        for(const RtkObs &o:rover.obs)if(o.sat==a.sat)ro=&o;
        for(const RtkObs &o:base.obs)if(o.sat==a.sat)bo=&o;
        for(const PvtSat &b:svb)if(b.sat==a.sat)bs=&b;
        if(!ro||!bo||!bs)continue;
        if((a.el<settings.elevation_mask)||(std::isfinite(ro->S)&&(ro->S<settings.cn0_mask)))continue;
        if((std::abs(ro->freq-bo->freq)>1)||(ro->l1c!=bo->l1c))continue;
        //(a second band's, rtk_band2: its own groups, each system's DD
        //against its own reference on that band)
        const bool b2=rtk_is_band2(a.sat);
        if(b2&&!settings.band2)continue;
        const SatId rs=rtk_real(a.sat);
        One o;
        o.sat=a.sat;
        o.group=((rs.system==System::Galileo)?1:((rs.system==System::BeiDou)?3:(rs.qzss()?2:0)))+(b2?4:0);
        o.pgroup=o.group;
        if(settings.inter_system&&(std::abs(ro->freq-1575.42e6)<1))
        {
            //(a system whose isb_ is NAN kept apart, or out of inter_system_mask)
            const double b=(o.group==1)?settings.isb_gal:((o.group==2)?settings.isb_qzss:((o.group==3)?settings.isb_bds:0));
            const int bit=(o.group==1)?1:((o.group==2)?2:((o.group==3)?4:0));
            if(std::isfinite(b)&&(!bit||(settings.inter_system_mask&bit)))
            {
                o.pgroup=-1;
                o.isb=b;
            }
        }
        //(GPS's and QZSS's L1C pilot, RtkObs::l1c: its code against an L1C
        //reference, l1c_apart its phase too)
        if(ro->l1c)
        {
            o.group+=8;
            if(settings.l1c_apart)o.pgroup=o.group;
        }
        o.r=ro;
        o.b=bo;
        o.sr=&a;
        o.sb=bs;
        o.lambda=c/ro->freq;
        //(the base antenna's phase centre offset and variation on this
        //signal, where the base sees it: its observations made its
        //reference point's)
        if(settings.base_antenna)
        {
            const double d=rtk_antenna_range(*settings.base_antenna,rs,bo->freq,bs->el,bs->az);
            if(std::isfinite(d))o.bant=d;
        }
        o.el=a.el;
        o.phase=std::isfinite(ro->L)&&std::isfinite(bo->L)&&!ro->half&&!bo->half&&(ro->arc>=0)&&(bo->arc>=0)&&
                (!std::isfinite(ro->S)||(ro->S>=settings.phase_cn0));
        const double se=std::max(0.1,std::sin(a.el*M_PI/180));
        //(the ionosphere's on this signal's frequency: L5's 1.79 times L1's)
        const double fk=(std::isfinite(ro->freq)&&(ro->freq>0))?(1575.42e6/ro->freq)*(1575.42e6/ro->freq):1.0;
        const double iono_all=fk*1e-6*settings.iono_ppm*(std::isfinite(bo->atmo_km)?1000*bo->atmo_km:bl)/se;
        //(iono_tau: iono_white of it new each epoch, the rest a state)
        //(long_km, the far model on: long_iono_white of it new each epoch, the
        //rest its satellite's state, both bands', at L1's frequency)
        double iono=iono_all;
        if(long_on)
        {
            const double w=std::min(1.0,std::max(0.0,settings.long_iono_white));
            o.mu=fk;
            o.ion_sd=std::sqrt(1-w*w)*iono_all/fk;
            o.ion_all=iono_all/fk;
            iono=w*iono_all;
        }
        else if(settings.iono_tau>0)
        {
            const double w=std::min(1.0,std::max(0.0,settings.iono_white));
            o.agm_sd=std::sqrt(1-w*w)*iono_all;
            iono=w*iono_all;
        }
        o.var_p=2*(settings.phase_sd/se)*(settings.phase_sd/se)+iono*iono;
        o.var_p_all=2*(settings.phase_sd/se)*(settings.phase_sd/se)+iono_all*iono_all;
        //(phase_tau: phase_white of it new each epoch, the rest a state;
        //moving with phase_tau_moving 0, as before)
        if((settings.phase_tau>0)&&!phase_white_now)
        {
            const double w=std::min(1.0,std::max(0.0,settings.phase_white)),sp=std::sqrt(2.0)*settings.phase_sd/se;
            o.pgm_sd=std::sqrt(1-w*w)*sp;
            o.var_p=(w*sp)*(w*sp)+iono*iono;
        }
        double rc=settings.code_sd/se;
        if((settings.code_cn0>0)&&std::isfinite(ro->S))rc=settings.code_sd*std::pow(10.0,(settings.code_cn0-ro->S)/settings.code_cn0_db);
        if(settings.code_el_pow!=1)rc*=std::pow(1/se,settings.code_el_pow-1);
        o.var_c=rc*rc+(settings.base_code_sd/se)*(settings.base_code_sd/se)+iono*iono;
        //(code_tau: the rover's code error a state, code_white of it new
        //each epoch; else code_epochs' rule, and kinematic while it's
        //carried on by the TDCP: code_n starts again with it)
        if(settings.code_tau>0)
        {
            const double w=std::min(1.0,std::max(0.0,settings.code_white));
            o.gm_sd=std::sqrt(1-w*w)*rc;
            o.var_c=(w*rc)*(w*rc)+(settings.base_code_sd/se)*(settings.base_code_sd/se)+iono*iono;
        }
        else if(!settings.kinematic||settings.kinematic_tdcp)o.var_c*=std::max(1.0,(double)code_n/settings.code_epochs);
        o.code=!std::isfinite(ro->S)||(ro->S>=settings.code_cn0_mask);
        if(!o.code&&!o.phase)continue;
        all.push_back(o);
    }

    //---- (code_tau) each satellite's code error states: new ones at their
    //steady sigma; dropped after a minute unseen
    std::vector<SatId> reopen;
    if((settings.code_tau>0)||(settings.phase_tau>0)||(settings.iono_tau>0))
    {
        for(const One &o:all)
        {
            auto it=mp.find(o.sat);
            if(it==mp.end())
            {
                Mp m;
                if(settings.code_tau>0)
                {
                    m.i=(int)x.size();
                    add_state(0,o.gm_sd*o.gm_sd);
                    if(settings.code_slow_sd>0)
                    {
                        m.j=(int)x.size();
                        add_state(0,settings.code_slow_sd*settings.code_slow_sd);
                    }
                }
                if(settings.phase_tau>0)
                {
                    m.p=(int)x.size();
                    add_state(0,o.pgm_sd*o.pgm_sd);
                }
                if((settings.iono_tau>0)&&!long_on)
                {
                    m.a=(int)x.size();
                    add_state(0,o.agm_sd*o.agm_sd);
                }
                m.l1c=o.r->l1c;
                it=mp.emplace(o.sat,m).first;
            }
            //(phase_reopen: its phase's error state was left out until
            //now, the antenna not taken to be still)
            else if(settings.phase_reopen&&(it->second.p>=0)&&(it->second.psd<=0)&&(o.pgm_sd>0))reopen.push_back(o.sat);
            //(its signal changed, C/A's to L1C's or back, RtkL1c: its code's
            //error states another's, started again at their steady sigmas)
            if(it->second.l1c!=o.r->l1c)
            {
                const size_t n=x.size();
                for(const int q:{it->second.i,it->second.j})if(q>=0)
                {
                    for(size_t k=0;k<n;k++)P[(size_t)q*n+k]=P[k*n+(size_t)q]=0;
                    x[(size_t)q]=0;
                    P[(size_t)q*n+(size_t)q]=(q==it->second.i)?o.gm_sd*o.gm_sd:settings.code_slow_sd*settings.code_slow_sd;
                }
                it->second.l1c=o.r->l1c;
            }
            it->second.sd=o.gm_sd;
            it->second.psd=o.pgm_sd;
            it->second.asd=o.agm_sd;
            it->second.last_t=tw;
        }
        for(auto it=mp.begin();it!=mp.end();)
        {
            if(tw-it->second.last_t>60)
            {
                const Mp m=it->second;
                it=mp.erase(it);
                remove_states({m.i,m.j,m.p,m.a});
            }
            else ++it;
        }
    }
    //---- (long_km) each satellite's ionosphere state, its two bands' one:
    //new ones at their sigma (iono_ppm by the baseline, over sin(el)), each
    //one's sigma as it is now for the next time update; dropped after a
    //minute unseen
    if(long_on)
    {
        for(const One &o:all)
        {
            const SatId rs=rtk_real(o.sat);
            auto it=ion.find(rs);
            if(it==ion.end())
            {
                Ion q;
                q.i=(int)x.size();
                add_state(0,o.ion_sd*o.ion_sd);
                it=ion.emplace(rs,q).first;
            }
            it->second.sd=o.ion_sd;
            it->second.last_t=tw;
        }
        for(auto it=ion.begin();it!=ion.end();)
        {
            if(tw-it->second.last_t>60)
            {
                const int i=it->second.i;
                it=ion.erase(it);
                remove_state(i);
            }
            else ++it;
        }
    }
    //(a satellite's ambiguity starting again, or gone: its held DDs go. Those
    //that had it as their reference are put against another of them, not
    //dropped: the filter's states still hold them so, each held satellite's
    //SD ambiguity tied to every other's through the reference's. Until 3
    //December a reference's slip cost every satellite of its system its
    //hold, and moving, the lower ratio fixes had with one)
    auto unhold=[&](const SatId &s)
    {
        std::vector<std::pair<SatId,double>> on;//(a, N_a - N_s)
        for(const auto &h:held)if(h.first.second==s)on.push_back({h.first.first,h.second});
        for(auto h=held.begin();h!=held.end();)
        {
            if((h->first.first==s)||(h->first.second==s))h=held.erase(h);
            else ++h;
        }
        if(on.size()>=2)
        {
            const SatId c=on[0].first;
            const double nc=on[0].second;
            for(size_t k=1;k<on.size();k++)held[{on[k].first,c}]=on[k].second-nc;
            rebased++;
        }
    };
    //---- the ambiguities: started (again) where a carrier phase isn't
    //continuous at either receiver, dropped after a minute unseen
    for(One &o:all)
    {
        if(!o.phase)continue;
        auto it=amb.find(o.sat);
        const bool same=(it!=amb.end())&&(it->second.rover_arc==o.r->arc)&&(it->second.base_arc==o.b->arc)&&(it->second.lambda==o.lambda);
        double n=(o.r->L-o.b->L)-(o.r->C-o.b->C)/o.lambda-o.isb;
        //(an L1C's, its phase DD against C/A's: from C/A's code, not its own,
        //the receivers' L1C less C/A codes 1.8 m apart, RtkObs::ca_dC)
        if(o.r->l1c&&std::isfinite(o.r->ca_dC)&&std::isfinite(o.b->ca_dC))n=(o.r->L-o.b->L)-((o.r->C+o.r->ca_dC)-(o.b->C+o.b->ca_dC))/o.lambda-o.isb;
        if(!same)
        {
            if(it!=amb.end())remove_state(it->second.i);
            Amb a;
            a.rover_arc=o.r->arc;
            a.base_arc=o.b->arc;
            a.lambda=o.lambda;
            a.start_t=tw;
            a.i=(int)x.size();
            //(amb_var_code: as unsure as the code it's from, where that's more)
            double v0=settings.amb_var0;
            if(settings.amb_var_code>0)
            {
                const double sl=((settings.code_tau>0)&&(settings.code_slow_sd>0))?settings.code_slow_sd:0.0;
                v0=std::max(v0,settings.amb_var_code*(o.var_c+o.gm_sd*o.gm_sd+sl*sl)/(o.lambda*o.lambda));
            }
            //(code_cn0_mask: its code out, so none of it in the start either:
            //190 m, as good as unknown, the phase rows and the position place
            //it, else the code the mask took out counts here at 1.9 m)
            if(!o.code)v0=std::max(v0,1e6);
            add_state(n,v0);
            inits++;
            amb[o.sat]=a;
            //(its held fixes go)
            unhold(o.sat);
        }
        amb[o.sat].last_t=tw;
    }
    for(auto it=amb.begin();it!=amb.end();)
    {
        if(tw-it->second.last_t>60)
        {
            unhold(it->first);
            remove_state(it->second.i);
            it=amb.erase(it);
        }
        else ++it;
    }

    //---- (wl_mw) the Melbourne-Wubbena combination, each satellite with
    //both bands' code and phase at both receivers: its wide lanes kept and
    //fixed (wl_epoch), whatever the distance (the far model is where they're
    //used: below)
    if(settings.wl_mw)
    {
        std::vector<MwIn> in;
        for(const One &o:all)
        {
            if(rtk_is_band2(o.sat)||!o.phase||o.r->l1c||o.b->l1c||rtk_geo(o.sat))continue;
            const One *o2=nullptr;
            for(const One &q:all)if(q.sat==rtk_band2(o.sat)){o2=&q;break;}
            if(!o2||!o2->phase||!o.code||!o2->code)continue;
            const double f1=o.r->freq,f2=o2->r->freq;
            if(!(f1>f2)||!std::isfinite(o.r->C)||!std::isfinite(o.b->C)||!std::isfinite(o2->r->C)||!std::isfinite(o2->b->C))continue;
            const double lw=c/(f1-f2);
            //(each receiver's: L1 less L2 in cycles, less the narrow lane's
            //code in wide-lane cycles; the base's antenna's range correction
            //off its code and phase, as in sd_of)
            auto mw_of=[&](double L1,double L2,double C1,double C2,double b1,double b2)
            {
                return ((L1-b1/(c/f1))-(L2-b2/(c/f2)))-(f1*(C1-b1)+f2*(C2-b2))/(f1+f2)/lw;
            };
            MwIn m;
            m.sat=o.sat;
            m.group=o.group;
            m.el=o.el;
            m.lw=lw;
            m.v=mw_of(o.r->L,o2->r->L,o.r->C,o2->r->C,0,0)-mw_of(o.b->L,o2->b->L,o.b->C,o2->b->C,o.bant,o2->bant);
            m.gfp=((c/f1)*o.r->L-(c/f2)*o2->r->L)-((c/f1)*o.b->L-o.bant-((c/f2)*o2->b->L-o2->bant));
            m.gfc=(o2->r->C-o.r->C)-((o2->b->C-o2->bant)-(o.b->C-o.bant));
            m.arcs[0]=o.r->arc;
            m.arcs[1]=o2->r->arc;
            m.arcs[2]=o.b->arc;
            m.arcs[3]=o2->b->arc;
            in.push_back(m);
        }
        wl_epoch(in,tw);
    }
    //(phase_reopen: those whose phase error states come in now, with
    //ambiguities from before: the state at its whole sigma, the ambiguity
    //unsure by as much, their sum as it was)
    for(const SatId &sat:reopen)
    {
        auto ia=amb.find(sat);
        auto im=mp.find(sat);
        if((ia==amb.end())||(im==mp.end())||(im->second.p<0)||!(ia->second.start_t<tw)||!(ia->second.lambda>0))continue;
        bool is_held=false;
        for(const auto &h:held)is_held=is_held||(h.first.first==sat)||(h.first.second==sat);
        if(is_held)continue;
        const size_t n=x.size(),qa=(size_t)ia->second.i,qm=(size_t)im->second.p;
        const double sg=im->second.psd,lam=ia->second.lambda;
        for(size_t k=0;k<n;k++)P[qm*n+k]=P[k*n+qm]=0;
        x[qm]=0;
        P[qm*n+qm]=sg*sg;
        P[qa*n+qa]+=sg*sg/(lam*lam);
        P[qa*n+qm]=P[qm*n+qa]=-sg*sg/lam;
    }
    //(the held DD whose satellites both have their phases in now: the last
    //hold's, less those slipped or gone a minute; kinematic's later fixes
    //need its lower ratio while min_fix of them are. Until 2 December every
    //hold's were kept, a new reference's beside the old's, and those below
    //the masks counted too)
    auto count_held=[&]()
    {
        held_now=0;
        for(const auto &h:held)
        {
            bool a=false,b=false;
            for(const One &o:all)if(o.phase)
            {
                a=a||(o.sat==h.first.first);
                b=b||(o.sat==h.first.second);
            }
            held_now+=a&&b;
        }
    };
    count_held();

    //---- the double differences
    auto geometry=[&](const PvtSat &s,const double *p,double e[3])->double
    {
        double S[3],V[3];
        pvt_rotated(s,p,true,S,V);
        const double d[3]={S[0]-p[0],S[1]-p[1],S[2]-p[2]};
        const double g=std::sqrt(d[0]*d[0]+d[1]*d[1]+d[2]*d[2]);
        for(int j=0;j<3;j++)e[j]=d[j]/g;
        return g;
    };
    //(each satellite's rover less base, the geometry, troposphere and
    //ionosphere models taken off: what's left is the receivers' clocks,
    //and for the phase the ambiguity)
    auto sd_of=[&](const One &o,const double *p,double e[3],double &sd_code,double &sd_phase)
    {
        double eb[3];
        const double gr=geometry(*o.sr,p,e),gb=geometry(*o.sb,bx,eb);
        const double yc_r=o.sr->rho-gr-o.sr->tropo-o.sr->iono,yc_b=o.sb->rho-gb-o.sb->tropo-o.sb->iono-o.bant;
        sd_code=yc_r-yc_b;
        sd_phase=NAN;
        if(o.phase)
        {
            const double yp_r=o.lambda*o.r->L+(o.sr->rho-o.r->C)-gr-o.sr->tropo+o.sr->iono;
            const double yp_b=o.lambda*o.b->L+(o.sb->rho-o.b->C)-gb-o.sb->tropo+o.sb->iono-o.bant;
            sd_phase=yp_r-yp_b-o.lambda*o.isb;
        }
    };
    //(a reference satellite each system: the highest with phase, else code)
    //(code_cn0_mask: the code's one with its code in)
    //(and, inter_system, one for the phase of all of them)
    std::map<int,int> ref,pref;
    //(ref_age: and then one whose ambiguity is old enough to fix, before
    //one that isn't. As the fix loop's ml, but before the gate: an epoch a
    //burst of slips takes holding() away after it, one 5 to 15 s old here
    //leaves its system's DD untried that epoch)
    const double ml_ref=(holding()&&(settings.min_lock_held_s>0))?std::min(settings.min_lock_s,settings.min_lock_held_s):settings.min_lock_s;
    std::set<SatId> held_sats;
    for(const auto &h:held){held_sats.insert(h.first.first);held_sats.insert(h.first.second);}
    auto age_rank=[&](const One &o)
    {
        auto a=amb.find(o.sat);
        return ((a!=amb.end())&&(tw-a->second.start_t>=ml_ref))?1:0;
    };
    for(int ph=0;ph<2;ph++)
    {
        std::map<int,int> &R=ph?pref:ref;
        //(a phase reference: one not young before one that is, and one
        //found out by its group's phases, ref_avoid, after the others)
        auto rank=[&](const One &o)
        {
            if(!o.phase)return 0;
            int k=3;
            if(ph&&o.r&&o.r->young)k=1;
            else if(ph)
            {
                auto av=ref_avoid.find(o.sat);
                if((av!=ref_avoid.end())&&(tw<av->second))k=2;
            }
            return (ph&&settings.ref_age)?2*k+age_rank(o):k;
        };
        for(size_t i=0;i<all.size();i++)
        {
            if(!ph&&!all[i].code)continue;
            const int g=ph?all[i].pgroup:all[i].group;
            auto it=R.find(g);
            if(it==R.end()){R[g]=(int)i;continue;}
            const One &r=all[(size_t)it->second];
            if((rank(all[i])>rank(r))||((rank(all[i])==rank(r))&&(all[i].el>r.el)))it->second=(int)i;
        }
        //(ref_age: among those as good as the highest, ref_keep_el up and
        //no more than ref_keep_dl under it, one held first, then last
        //epoch's, then the highest: each change of reference starts
        //first_confirm's count again, and a DD's tests blame its satellite,
        //not the reference, so not one low, held or kept)
        if(ph&&settings.ref_age)for(auto &g:R)
        {
            auto l=pref_last.find(g.first);
            const One &b=all[(size_t)g.second];
            auto pick=[&](const One &o){return 2*(int)held_sats.count(o.sat)+((l!=pref_last.end())&&(o.sat==l->second));};
            int c=g.second;
            for(size_t i=0;i<all.size();i++)
            {
                const One &o=all[i];
                if((o.pgroup!=g.first)||!o.phase||(rank(o)!=rank(b))||(o.el<settings.ref_keep_el)||(o.el<b.el-settings.ref_keep_dl))continue;
                const One &q=all[(size_t)c];
                if((pick(o)>pick(q))||((pick(o)==pick(q))&&(o.el>q.el)))c=(int)i;
            }
            g.second=c;
            pref_last[g.first]=all[(size_t)c].sat;
        }
    }
    struct Row
    {
        int i,k;            //satellite, its reference (in all)
        bool phase;
        double v;
        std::vector<double> h;
    };
    auto build=[&](const double *p,std::vector<Row> &rows)
    {
        rows.clear();
        const size_t n=x.size();
        for(size_t i=0;i<all.size();i++)
        {
            const One &a=all[i];
            double ea[3],ca,pa;
            sd_of(a,p,ea,ca,pa);
            for(int ph=0;ph<2;ph++)
            {
                //(the code against its system's reference; the phase its
                //phase's, the same unless inter_system)
                const std::map<int,int> &R=ph?pref:ref;
                auto rf=R.find(ph?a.pgroup:a.group);
                if((rf==R.end())||(rf->second==(int)i))continue;
                const One &k=all[(size_t)rf->second];
                if(ph&&!(a.phase&&k.phase))continue;
                //(a phase DD only between one wavelength: the two receivers'
                //phase offsets don't cancel across frequencies, and its
                //"integer" isn't one. No input gives one system two band-1
                //frequencies today (B1I on some BeiDou satellites, B1C on
                //others, say), but the coherence, search and rival code all
                //checked it and the DD here didn't)
                if(ph&&(std::abs(a.lambda-k.lambda)>1e-9*k.lambda))continue;
                if(!ph&&!a.code)continue;
                double ek[3],ck,pk;
                sd_of(k,p,ek,ck,pk);
                Row r;
                r.i=(int)i;
                r.k=rf->second;
                r.phase=ph;
                r.h.assign(n,0.0);
                for(int j=0;j<3;j++)r.h[j]=-ea[j]+ek[j];
                //(the troposphere left: its zenith value mapped, 1/sin(el))
                auto map=[](double el){return 1/std::sin(std::max(5.0,el)*M_PI/180);};
                r.h[3]=map(a.el)-map(k.el);
                if(ph)
                {
                    const int ia=amb[a.sat].i,ik=amb[k.sat].i;
                    r.v=(pa-pk)-(a.lambda*x[ia]-k.lambda*x[ik])-r.h[3]*x[3];
                    r.h[ia]=a.lambda;
                    r.h[ik]=-k.lambda;
                    //(phase_tau: less each satellite's phase error state)
                    auto ma=mp.find(a.sat),mk=mp.find(k.sat);
                    if(!phase_white_now&&(ma!=mp.end())&&(mk!=mp.end())&&(ma->second.p>=0)&&(mk->second.p>=0))
                    {
                        r.h[(size_t)ma->second.p]+=1;
                        r.h[(size_t)mk->second.p]-=1;
                        r.v-=x[(size_t)ma->second.p]-x[(size_t)mk->second.p];
                    }
                    //(iono_tau: its ionosphere error state, the phase advanced by it)
                    if(!long_on&&(ma!=mp.end())&&(mk!=mp.end())&&(ma->second.a>=0)&&(mk->second.a>=0))
                    {
                        r.h[(size_t)ma->second.a]-=1;
                        r.h[(size_t)mk->second.a]+=1;
                        r.v+=x[(size_t)ma->second.a]-x[(size_t)mk->second.a];
                    }
                    //(long_km: its satellite's ionosphere state, both bands'
                    //one, the phase advanced by (1575.42 / its MHz)^2 of it)
                    if(long_on)
                    {
                        auto ia2=ion.find(rtk_real(a.sat)),ik2=ion.find(rtk_real(k.sat));
                        if((ia2!=ion.end())&&(ik2!=ion.end()))
                        {
                            r.h[(size_t)ia2->second.i]-=a.mu;
                            r.h[(size_t)ik2->second.i]+=k.mu;
                            r.v+=a.mu*x[(size_t)ia2->second.i]-k.mu*x[(size_t)ik2->second.i];
                        }
                    }
                }
                else
                {
                    r.v=ca-ck-r.h[3]*x[3];
                    //(code_bias_sd: the codes' shared error, seen as the
                    //position is)
                    if(cb>=0)for(int j=0;j<3;j++)
                    {
                        r.h[(size_t)(cb+j)]=r.h[(size_t)j];
                        r.v-=r.h[(size_t)j]*x[(size_t)(cb+j)];
                    }
                    //(code_tau: less each satellite's code error state)
                    auto ma=mp.find(a.sat),mk=mp.find(k.sat);
                    if((ma!=mp.end())&&(mk!=mp.end()))
                    {
                        for(const int s2:{ma->second.i,ma->second.j})if(s2>=0)
                        {
                            r.h[(size_t)s2]+=1;
                            r.v-=x[(size_t)s2];
                        }
                        for(const int s2:{mk->second.i,mk->second.j})if(s2>=0)
                        {
                            r.h[(size_t)s2]-=1;
                            r.v+=x[(size_t)s2];
                        }
                        //(iono_tau: its ionosphere error state, the code delayed by it)
                        if(!long_on&&(ma->second.a>=0)&&(mk->second.a>=0))
                        {
                            r.h[(size_t)ma->second.a]+=1;
                            r.h[(size_t)mk->second.a]-=1;
                            r.v-=x[(size_t)ma->second.a]-x[(size_t)mk->second.a];
                        }
                    }
                    //(long_km: its satellite's ionosphere state, the code
                    //delayed by it)
                    if(long_on)
                    {
                        auto ia2=ion.find(rtk_real(a.sat)),ik2=ion.find(rtk_real(k.sat));
                        if((ia2!=ion.end())&&(ik2!=ion.end()))
                        {
                            r.h[(size_t)ia2->second.i]+=a.mu;
                            r.h[(size_t)ik2->second.i]-=k.mu;
                            r.v-=a.mu*x[(size_t)ia2->second.i]-k.mu*x[(size_t)ik2->second.i];
                        }
                    }
                }
                rows.push_back(r);
            }
        }
    };
    //(for looking into it: each satellite's rover less base phase and code
    //with the geometry at debug_pos, models off, no filter)
    last_raw.clear();
    if(std::isfinite(debug_pos[0]))for(const One &o:all)
    {
        double e[3],cd,pd;
        sd_of(o,debug_pos,e,cd,pd);
        last_raw.push_back({o.sat,o.phase?pd:NAN,cd,o.el,o.sr->az,o.r->arc,o.b->arc,-o.lambda*o.r->D});
    }
    //---- (still_sum_move) still, and a slow move
    if(!settings.kinematic||!(settings.still_sum_move>0)||!(still()||(still_ended&&(step_taken[0]<1e8))))still_hist.clear();
    else
    {
        //(the step that ended it was taken: the old epochs' places are before it)
        const double before[3]={xr[0]-(still_ended?step_taken[0]:0.0),xr[1]-(still_ended?step_taken[1]:0.0),xr[2]-(still_ended?step_taken[2]:0.0)};
        StillEp now;
        now.t=tw;
        for(int j=0;j<3;j++)now.p[j]=xr[j];
        for(const One &o:all)if(o.phase)
        {
            StillPh q;
            double cd;
            sd_of(o,xr,q.e,cd,q.sd);
            q.ra=o.r->arc;
            q.ba=o.b->arc;
            q.group=o.pgroup;
            q.el=o.el;
            now.ph[o.sat]=q;
        }
        while(!still_hist.empty()&&(tw-still_hist.front().t>settings.still_sum_epochs+0.5))still_hist.pop_front();
        if(!still_hist.empty()&&(tw-still_hist.front().t>=(still_ended?0.5:2.5)))
        {
            //(each satellite continuous since: its change, the old one's worked
            //out here = -e . the move + its group's clock)
            const StillEp &then=still_hist.front();
            struct Eq
            {
                double y,e[3],w;
                int g;
            };
            std::vector<Eq> eq;
            std::map<int,int> gi;
            for(const auto &kv:now.ph)
            {
                auto it=then.ph.find(kv.first);
                if((it==then.ph.end())||(it->second.ra!=kv.second.ra)||(it->second.ba!=kv.second.ba))continue;
                Eq e;
                double old=it->second.sd;
                for(int j=0;j<3;j++)old+=it->second.e[j]*(before[j]-then.p[j]);
                //(now's is at xr: put at the same place as the old one's)
                double cur=kv.second.sd;
                for(int j=0;j<3;j++)cur+=kv.second.e[j]*(before[j]-xr[j]);
                e.y=cur-old;
                for(int j=0;j<3;j++)e.e[j]=kv.second.e[j];
                const double se=std::max(0.1,std::sin(kv.second.el*M_PI/180));
                e.w=se*se;
                //(one clock for them all: over a few seconds only the two
                //receivers' clocks change, the same metres on every signal.
                //A clock each system and band, as their phases' biases
                //would need, left the move 2 to 5 cm of noise)
                e.g=0;
                eq.push_back(e);
            }
            double d[3]={0,0,0},rms=NAN;
            bool solved=false,said=false;
            for(int pass=0;pass<6;pass++)
            {
                gi.clear();
                std::map<int,int> cnt;
                for(const Eq &e:eq)cnt[e.g]++;
                //(a group of one says nothing: left out)
                std::vector<Eq> use;
                for(const Eq &e:eq)if(cnt[e.g]>=2)use.push_back(e);
                for(const Eq &e:use)if(!gi.count(e.g)){const int k=(int)gi.size();gi[e.g]=k;}
                const int nu=3+(int)gi.size();
                if((int)use.size()<nu+4)break;
                std::vector<double> Nm((size_t)nu*nu,0.0),b((size_t)nu,0.0),Ni;
                auto hrow=[&](const Eq &e,std::vector<double> &h)
                {
                    h.assign((size_t)nu,0.0);
                    for(int j=0;j<3;j++)h[(size_t)j]=-e.e[j];
                    h[(size_t)(3+gi[e.g])]=1;
                };
                std::vector<double> h;
                for(const Eq &e:use)
                {
                    hrow(e,h);
                    for(int i=0;i<nu;i++)
                    {
                        b[(size_t)i]+=h[(size_t)i]*e.w*e.y;
                        for(int j=0;j<nu;j++)Nm[(size_t)i*nu+j]+=h[(size_t)i]*e.w*h[(size_t)j];
                    }
                }
                if(!spd_inverse(Nm,nu,Ni))break;
                std::vector<double> z((size_t)nu,0.0);
                for(int i=0;i<nu;i++)for(int j=0;j<nu;j++)z[(size_t)i]+=Ni[(size_t)i*nu+j]*b[(size_t)j];
                double worst=0,s2=0;
                size_t wi=0;
                for(size_t q=0;q<use.size();q++)
                {
                    hrow(use[q],h);
                    double r=use[q].y;
                    for(int i=0;i<nu;i++)r-=h[(size_t)i]*z[(size_t)i];
                    s2+=r*r;
                    if(std::abs(r)>worst)
                    {
                        worst=std::abs(r);
                        wi=q;
                    }
                }
                //(one out by over 3 cm: a slip unseen, left out)
                if(worst>0.03)
                {
                    eq=use;
                    eq.erase(eq.begin()+(long)wi);
                    continue;
                }
                for(int j=0;j<3;j++)d[j]=z[(size_t)j];
                rms=std::sqrt(s2/(double)use.size());
                solved=true;
                break;
            }
            //(across, and up or down)
            double la,lo,hh;
            ecef_to_lla(xr[0],xr[1],xr[2],la,lo,hh);
            const double up=std::cos(la*M_PI/180)*std::cos(lo*M_PI/180)*d[0]+std::cos(la*M_PI/180)*std::sin(lo*M_PI/180)*d[1]+std::sin(la*M_PI/180)*d[2];
            const double len=std::sqrt(d[0]*d[0]+d[1]*d[1]+d[2]*d[2]);
            const double across=std::sqrt(std::max(0.0,len*len-up*up));
            if(getenv("GNSS_RTK_STILLDBG")&&solved)fprintf(stderr,"STILL %.0f over %.0f s: %zu sats, across %.3f up %.3f, rms %.4f%s\n",rover.t,tw-then.t,eq.size(),across,up,rms,still_ended?" (a step ended still)":"");
            const bool good=solved&&(rms<0.02);
            //(said again: this epoch's move within 2.5 cm of the last one's,
            //or still going: no shorter, and the same way to 45 degrees.
            //Until 4 December only the first, and a move of 2.5 cm/s or
            //more that the single steps didn't show (each under still_move
            //or its own three sigma, which among weak signals is several
            //cm) was never said twice the same: a hand's slide of 30 cm in
            //10 s on the ladder's recording left the held fix where it was,
            //24 cm behind, then lost it)
            auto again=[&](const double *m)
            {
                if(!std::isfinite(still_cand[0]))return false;
                const double dc=std::sqrt((m[0]-still_cand[0])*(m[0]-still_cand[0])+(m[1]-still_cand[1])*(m[1]-still_cand[1])+(m[2]-still_cand[2])*(m[2]-still_cand[2]));
                if(dc<0.025)return true;
                const double lm=std::sqrt(m[0]*m[0]+m[1]*m[1]+m[2]*m[2]),lc=std::sqrt(still_cand[0]*still_cand[0]+still_cand[1]*still_cand[1]+still_cand[2]*still_cand[2]);
                const double dot=m[0]*still_cand[0]+m[1]*still_cand[1]+m[2]*still_cand[2];
                return (lm>=lc)&&(dot>=0.7*lm*lc);
            };
            if(still_ended)
            {
                //(the move since then in place of the one step, if they're
                //within 20 cm of each other: the step's own part is in it)
                const double c[3]={d[0]-(xr[0]-before[0]),d[1]-(xr[1]-before[1]),d[2]-(xr[2]-before[2])};
                if(good&&(across<=settings.still_sum_move)&&(std::abs(up)<=2.5*settings.still_sum_move))
                {
                    //(no move: the step was noise. Put back, still as it was)
                    for(int j=0;j<3;j++)
                    {
                        x[(size_t)j]=before[j];
                        xr[j]=before[j];
                        step_taken[j]=0;
                    }
                    still_n=still_n_before+1;
                    fixes=still_fixes;
                    others=still_others;
                    still_ends--;
                    still_ended=false;
                }
                else if(good&&(std::sqrt(c[0]*c[0]+c[1]*c[1]+c[2]*c[2])<0.2))
                {
                    for(int j=0;j<3;j++)
                    {
                        x[(size_t)j]+=c[j];
                        xr[j]=x[(size_t)j];
                        step_taken[j]+=c[j];
                    }
                }
            }
            else if(good&&((across>settings.still_sum_move)||(std::abs(up)>2.5*settings.still_sum_move))&&!again(d))
            {
                //(once: said again next epoch, within 2.5 cm or further the
                //same way, and it's a move)
                for(int j=0;j<3;j++)still_cand[j]=d[j];
                said=true;
            }
            else if(good&&((across>settings.still_sum_move)||(std::abs(up)>2.5*settings.still_sum_move)))
            {
                slow_moves++;
                const size_t n=x.size();
                for(int j=0;j<3;j++)
                {
                    x[(size_t)j]+=d[j];
                    xr[j]=x[(size_t)j];
                    step_taken[j]+=d[j];
                    P[(size_t)j*n+j]+=0.01*0.01;
                }
                if(still_n>=settings.still_epochs)
                {
                    fixes.clear();
                    others.clear();
                    still_ends++;
                }
                still_n=0;
                still_hist.clear();
                now.ph.clear();
            }
            if(!said)still_cand[0]=NAN;
        }
        if(still_ended)still_hist.clear();
        else if(!now.ph.empty())still_hist.push_back(now);
    }
    std::vector<Row> rows;
    build(xr,rows);
    auto var_of=[&](const Row &r,const Row &q)->double
    {
        //(DD variance: the satellite's and its reference's; DD sharing a
        //reference share its)
        const One &a=all[(size_t)r.i],&k=all[(size_t)r.k];
        if(r.phase!=q.phase)return 0;
        double v=0;
        if(&r==&q)v+=r.phase?a.var_p:a.var_c;
        if(r.k==q.k)v+=r.phase?k.var_p:k.var_c;
        return v;
    };
    //(code_robust: the codes that sit far from where the others agree
    //weigh less this epoch)
    if(settings.code_robust>0)
    {
        std::vector<size_t> cr;
        std::map<int,int> gi;
        for(size_t q=0;q<rows.size();q++)if(!rows[q].phase)
        {
            cr.push_back(q);
            gi.emplace(rows[q].k,(int)gi.size());
        }
        const int m=3+(int)gi.size();
        if((int)cr.size()>=m+6)
        {
            std::vector<double> sig(cr.size()),w(cr.size(),1.0),r(cr.size(),0.0);
            for(size_t c=0;c<cr.size();c++)
            {
                const One &o=all[(size_t)rows[cr[c]].i];
                sig[c]=std::sqrt(std::max(1e-6,o.var_c+o.gm_sd*o.gm_sd));
            }
            double scale=1;
            bool ok=true;
            for(int it=0;(it<8)&&ok;it++)
            {
                std::vector<double> A((size_t)m*m,0.0),B((size_t)m,0.0),X;
                for(size_t c=0;c<cr.size();c++)
                {
                    const Row &rw=rows[cr[c]];
                    double h[64]={0};
                    for(int j=0;j<3;j++)h[j]=rw.h[(size_t)j];
                    const int g=3+gi[rw.k];
                    if(g<64)h[g]=1;
                    const double ww=w[c]/(sig[c]*sig[c]);
                    for(int a2=0;a2<m;a2++)
                    {
                        if(h[a2]==0)continue;
                        B[(size_t)a2]+=ww*h[a2]*rw.v;
                        for(int b2=0;b2<m;b2++)if(h[b2]!=0)A[(size_t)a2*m+b2]+=ww*h[a2]*h[b2];
                    }
                }
                //(a group with few codes: its offset held near none)
                for(int a2=3;a2<m;a2++)A[(size_t)a2*m+a2]+=1e-4;
                if((m>64)||!solve(A,m,B,1,X))
                {
                    ok=false;
                    break;
                }
                std::vector<double> t(cr.size());
                for(size_t c=0;c<cr.size();c++)
                {
                    const Row &rw=rows[cr[c]];
                    double v=rw.v;
                    for(int j=0;j<3;j++)v-=rw.h[(size_t)j]*X[(size_t)j];
                    v-=X[(size_t)(3+gi[rw.k])];
                    r[c]=v;
                    t[c]=std::abs(v)/sig[c];
                }
                std::vector<double> ts=t;
                std::nth_element(ts.begin(),ts.begin()+(long)(ts.size()/2),ts.end());
                scale=std::max(0.2,1.4826*ts[ts.size()/2]);
                for(size_t c=0;c<cr.size();c++)
                {
                    const double u=t[c]/scale;
                    w[c]=(u<=1.5)?1.0:1.5/u;
                }
            }
            if(ok&&getenv("GNSS_RTK_ROBDBG"))
            {
                //(the fit's own position: where the codes alone put it)
                std::vector<double> A((size_t)m*m,0.0),B((size_t)m,0.0),X;
                for(size_t c=0;c<cr.size();c++)
                {
                    const Row &rw=rows[cr[c]];
                    double h[64]={0};
                    for(int j=0;j<3;j++)h[j]=rw.h[(size_t)j];
                    h[3+gi[rw.k]]=1;
                    const double ww=w[c]/(sig[c]*sig[c]);
                    for(int a2=0;a2<m;a2++)
                    {
                        if(h[a2]==0)continue;
                        B[(size_t)a2]+=ww*h[a2]*rw.v;
                        for(int b2=0;b2<m;b2++)if(h[b2]!=0)A[(size_t)a2*m+b2]+=ww*h[a2]*h[b2];
                    }
                }
                for(int a2=3;a2<m;a2++)A[(size_t)a2*m+a2]+=1e-4;
                if(solve(A,m,B,1,X))
                {
                    double la,lo,hh,l0,o0,h0;
                    ecef_to_lla(xr[0]+X[0],xr[1]+X[1],xr[2]+X[2],la,lo,hh);
                    ecef_to_lla(xr[0],xr[1],xr[2],l0,o0,h0);
                    fprintf(stderr,"ROBFIT %.0f rows %zu groups %zu scale %.2f codes' place %.9f %.9f %.3f filter's %.9f %.9f %.3f\n",rover.t,cr.size(),gi.size(),scale,la,lo,hh,l0,o0,h0);
                }
            }
            if(ok)for(size_t c=0;c<cr.size();c++)
            {
                const double u=std::abs(r[c])/(sig[c]*scale);
                if((u>settings.code_robust)&&(std::abs(r[c])>settings.code_robust_m))
                {
                    all[(size_t)rows[cr[c]].i].var_c+=r[c]*r[c];
                    code_downweighted++;
                    if(getenv("GNSS_RTK_ROBDBG"))fprintf(stderr,"ROB %.0f %s%s el %.0f: %+.1f m from the others' fit (%.1f of the spread %.2f)\n",rover.t,all[(size_t)rows[cr[c]].i].sat.str().c_str(),(all[(size_t)rows[cr[c]].i].lambda>0.2)?"/5":"",all[(size_t)rows[cr[c]].i].el,r[c],u,scale);
                }
            }
        }
    }
    //(left out: a DD far outside what the filter expects. A phase one's
    //satellite's ambiguity starts again next epoch)
    last_gated.clear();
    int code_rows=0,code_gated=0;
    {
        const size_t n=x.size();
        std::vector<char> out(rows.size(),0);
        std::vector<double> sdv(rows.size(),0.0);
        for(size_t q=0;q<rows.size();q++)
        {
            const Row &r=rows[q];
            double s=var_of(r,r);
            for(size_t i=0;i<n;i++)if(r.h[i]!=0)for(size_t j=0;j<n;j++)if(r.h[j]!=0)s+=r.h[i]*P[i*n+j]*r.h[j];
            sdv[q]=std::sqrt(std::max(0.0,s));
            //(a half cycle possible: GPS's and QZSS's L1, by the system as
            //before, and any data channel's by its signal, rover's or base's)
            auto data_of=[&](int j){const One &o=all[(size_t)j];return (o.r&&o.r->data)||(o.b&&o.b->data);};
            const bool ca=r.phase&&((!rtk_is_band2(all[(size_t)r.i].sat)&&((all[(size_t)r.i].sat.system==System::GPS)||(all[(size_t)r.k].sat.system==System::GPS)))||
                                    data_of(r.i)||data_of(r.k));
            const double pg=ca?std::min(settings.phase_gate,settings.phase_gate_ca):settings.phase_gate;
            out[q]=(r.v*r.v>settings.gate*settings.gate*s)&&(!r.phase||(std::abs(r.v)>pg));
        }
        //(a reference's slip, or its phase's outlier: two thirds or more of
        //its (three or more) phase DDs out, by the same amount within 5 cm.
        //Its ambiguity starts again and its system's phase DDs sit this epoch
        //out, the others' ambiguities kept. Until 3 December the gate blamed
        //each DD's satellite, every one of its system's started again)
        std::set<int> ref_out;
        {
            std::map<int,std::vector<double>> by_ref;//(reference: its gated DDs' innovations)
            std::map<int,int> n_ref;
            for(size_t q=0;q<rows.size();q++)if(rows[q].phase)
            {
                n_ref[rows[q].k]++;
                if(out[q])by_ref[rows[q].k].push_back(rows[q].v);
            }
            for(const auto &g:by_ref)
            {
                const int tot=n_ref[g.first];
                if((tot<3)||(3*(int)g.second.size()<2*tot))continue;
                std::vector<double> v=g.second;
                std::sort(v.begin(),v.end());
                if(v.back()-v.front()<=0.05)ref_out.insert(g.first);
            }
        }
        for(const int k:ref_out)
        {
            amb[all[(size_t)k].sat].rover_arc=-3;
            ref_slips++;
            last_gated.push_back({all[(size_t)k].sat,all[(size_t)k].sat,NAN,NAN});
        }
        std::vector<Row> keep;
        for(size_t q=0;q<rows.size();q++)
        {
            const Row &r=rows[q];
            if(!r.phase)code_rows++;
            if(r.phase&&ref_out.count(r.k))continue;
            if(out[q])
            {
                if(r.phase)
                {
                    amb[all[(size_t)r.i].sat].rover_arc=-3;
                    gated_phase++;
                    last_gated.push_back({all[(size_t)r.i].sat,all[(size_t)r.k].sat,r.v,sdv[q]});
                }
                else
                {
                    gated_code++;
                    code_gated++;
                }
                continue;
            }
            keep.push_back(r);
        }
        rows.swap(keep);
    }
    //(kinematic: most of the code DDs left out three epochs running: the
    //position's far from where the code puts it (a wrong step carried on, a
    //move while taken to be still), and the gate keeps out what would bring
    //it back, each new ambiguity's innovation the code's. Started again from
    //the rover's own fix at the next epoch, as after a gap it had moved
    //across. Until 3 December nothing did, and RTK stayed single)
    if(settings.kinematic&&(code_rows>=4)&&(2*code_gated>code_rows))
    {
        if(++far_n>=3)
        {
            far_n=0;
            far_resets++;
            far_reset_due=true;
        }
    }
    else far_n=0;
    //(the held DDs counted again with only those left in: a burst of slips
    //gated them, and the unheld left would otherwise fix at held's lower
    //ratio, unconfirmed)
    if(!last_gated.empty())
    {
        std::set<SatId> in;
        for(const Row &r:rows)if(r.phase)
        {
            in.insert(all[(size_t)r.i].sat);
            in.insert(all[(size_t)r.k].sat);
        }
        held_now=0;
        for(const auto &h:held)held_now+=in.count(h.first.first)&&in.count(h.first.second);
    }
    int n_phase=0;
    for(const Row &r:rows)n_phase+=r.phase;
    code_n++;
    if(rows.size()<3)
    {
        //(keep_prev_phase, moved on or still and nothing to update it with
        //(live's epochs in the 2 s after its last fix, at a total loss): the
        //step undone, and the speeds and counts as they were, as if the
        //epoch hadn't come: the next one's steps from the last with
        //something in it, and its phases kept; still, a gap past 3 s the
        //still gap's bridge, as a replay's. The time since the last epoch,
        //and the troposphere's and ambiguities' wander in it, stay: the
        //next's add up to the replay's, but a confirmation going on starts
        //again)
        if(undo.on)
        {
            for(int j=0;j<3;j++)x[j]-=undo.step[j];
            for(int a=0;a<3;a++)for(int b=0;b<3;b++)P[(size_t)a*x.size()+b]-=undo.cov[a*3+b];
            x_t=undo.x_t;
            for(int j=0;j<3;j++)
            {
                prev_vel[j]=undo.prev_vel[j];
                last_vel[j]=undo.last_vel[j];
            }
            prev_vel_var=undo.prev_vel_var;
            last_vel_t=undo.last_vel_t;
            still_n=undo.still_n;
            far_n=undo.far_n;
            code_n=undo.code_n;
            tdcp_ok--;
            if(undo.by_doppler)doppler_steps--;
            if(undo.still)still_epochs_n--;
            phases_kept++;
            res.mode=RtkResult::Single;
            return res;
        }
        keep_phases();
        res.mode=RtkResult::Single;
        return res;
    }

    //---- the float update
    auto ekf=[&](const std::vector<Row> &rw,const std::vector<double> &R)->bool
    {
        const size_t n=x.size(),m=rw.size();
        std::vector<double> PH(n*m,0.0),S(m*m,0.0);
        for(size_t i=0;i<n;i++)for(size_t k=0;k<m;k++)
        {
            double v=0;
            for(size_t j=0;j<n;j++)if(rw[k].h[j]!=0)v+=P[i*n+j]*rw[k].h[j];
            PH[i*m+k]=v;
        }
        for(size_t a=0;a<m;a++)for(size_t b=0;b<m;b++)
        {
            double v=R[a*m+b];
            for(size_t j=0;j<n;j++)if(rw[a].h[j]!=0)v+=rw[a].h[j]*PH[j*m+b];
            S[a*m+b]=v;
        }
        std::vector<double> Si;
        if(!spd_inverse(S,(int)m,Si))return false;
        std::vector<double> K(n*m,0.0);
        for(size_t i=0;i<n;i++)for(size_t b=0;b<m;b++)
        {
            double v=0;
            for(size_t a=0;a<m;a++)v+=PH[i*m+a]*Si[a*m+b];
            K[i*m+b]=v;
        }
        for(size_t i=0;i<n;i++)
        {
            double v=0;
            for(size_t b=0;b<m;b++)v+=K[i*m+b]*rw[b].v;
            x[i]+=v;
        }
        //(P - K H P, then symmetric)
        std::vector<double> Pn(P);
        for(size_t i=0;i<n;i++)for(size_t j=0;j<n;j++)
        {
            double v=0;
            for(size_t b=0;b<m;b++)v+=K[i*m+b]*PH[j*m+b];
            Pn[i*n+j]-=v;
        }
        for(size_t i=0;i<n;i++)for(size_t j=0;j<i;j++)Pn[i*n+j]=Pn[j*n+i]=0.5*(Pn[i*n+j]+Pn[j*n+i]);
        P.swap(Pn);
        return true;
    };
    {
        const size_t m=rows.size();
        std::vector<double> R(m*m,0.0);
        for(size_t a=0;a<m;a++)for(size_t b=0;b<m;b++)R[a*m+b]=var_of(rows[a],rows[b]);
        if(!ekf(rows,R))
        {
            keep_phases();
            res.mode=RtkResult::Single;
            return res;
        }
    }
    for(int j=0;j<3;j++)
    {
        res.x[j]=x[j];
        xr[j]=x[j];
    }
    //(the phase DD residuals after it)
    {
        std::vector<Row> post;
        build(xr,post);
        last_res.clear();
        for(const Row &r:post)
        {
            const One &a=all[(size_t)r.i],&k=all[(size_t)r.k];
            last_res.push_back({a.sat,k.sat,r.v,a.el,a.r->S,k.el,k.r->S,r.phase});
        }
    }
    res.mode=n_phase?RtkResult::Float:RtkResult::Dgnss;
    res.n_dd=n_phase;
    {
        std::vector<SatId> s;
        for(const Row &r:rows){s.push_back(all[(size_t)r.i].sat);s.push_back(all[(size_t)r.k].sat);}
        std::sort(s.begin(),s.end());
        s.erase(std::unique(s.begin(),s.end()),s.end());
        res.sats=s;
        //(satellites, each once: a second band's isn't another)
        std::vector<SatId> real;
        for(const SatId &x:s)real.push_back(rtk_real(x));
        std::sort(real.begin(),real.end());
        real.erase(std::unique(real.begin(),real.end()),real.end());
        res.n_sats=(int)real.size();
    }

    //---- (rival_epochs) this epoch's phases kept, for the rivals' test
    //over several epochs; started again when the antenna moves
    if(settings.rival_epochs>0)
    {
        const bool moved=(settings.kinematic&&!still())||still_ended||(step_taken[0]!=0)||(step_taken[1]!=0)||(step_taken[2]!=0)||holding();
        if(moved)riv_eps.clear();
        else
        {
            auto map=[](double el){return 1/std::sin(std::max(5.0,el)*M_PI/180);};
            RivEp ep;
            ep.t=tw;
            for(int j=0;j<3;j++)ep.p0[j]=x[(size_t)j];
            for(size_t i=0;i<all.size();i++)
            {
                const One &a2=all[i];
                if(!a2.phase||a2.r->young)continue;
                auto rf=pref.find(a2.pgroup);
                if((rf==pref.end())||(rf->second==(int)i))continue;
                const One &k2=all[(size_t)rf->second];
                if(!k2.phase||k2.r->young||(std::abs(a2.lambda-k2.lambda)>1e-9))continue;
                double ea[3],ek[3],ca,pa,ck,pk;
                sd_of(a2,ep.p0,ea,ca,pa);
                sd_of(k2,ep.p0,ek,ck,pk);
                const double cyc=((pa-pk)-(map(a2.el)-map(k2.el))*x[3])/a2.lambda;
                RivTerm q;
                q.f=cyc-std::round(cyc);
                for(int j=0;j<3;j++)q.g[j]=(ea[j]-ek[j])/a2.lambda;
                q.grp=rf->second*4+((a2.lambda>0.2)?1:0);
                ep.terms.push_back(q);
            }
            riv_eps.push_back(ep);
            while(!riv_eps.empty()&&(((int)riv_eps.size()>settings.rival_epochs)||(tw-riv_eps.front().t>settings.rival_span)))riv_eps.pop_front();
        }
    }
    //(their coherence at a place, those epochs together: plain, and free of
    //each reference's own error (as coh_at's))
    auto riv_coh=[&](const double *xp,double &res_out)->double
    {
        double cs=0,rs=0;
        int n=0,rn=0;
        for(const RivEp &ep:riv_eps)
        {
            std::map<int,std::array<double,3>> grp;
            const double d[3]={xp[0]-ep.p0[0],xp[1]-ep.p0[1],xp[2]-ep.p0[2]};
            for(const RivTerm &q:ep.terms)
            {
                const double ph=2*M_PI*(q.f+q.g[0]*d[0]+q.g[1]*d[1]+q.g[2]*d[2]);
                cs+=std::cos(ph);
                n++;
                std::array<double,3> &g=grp[q.grp];
                g[0]+=std::cos(ph);
                g[1]+=std::sin(ph);
                g[2]+=1;
            }
            for(const auto &g:grp)
            {
                rs+=std::sqrt((g.second[0]+1)*(g.second[0]+1)+g.second[1]*g.second[1]);
                rn+=(int)g.second[2]+1;
            }
        }
        res_out=rn?rs/rn:NAN;
        return n?cs/n:NAN;
    };
    //---- the integer ambiguities
    //(two bands: the wide lanes first; the search below then on the float
    //with them as known, xa and Pa)
    const std::vector<double> *xa=&x,*Pa=&P;
    std::vector<double> x_wl,P_wl;
    //(float_only, or the distance guard's float only this epoch (dist_now):
    //none of the integer work below. The float's own covariance for the
    //position's sigma: with the fixes' widths left out, Pa is P)
    double pcov[9];
    {
        const size_t n=x.size();
        for(int a=0;a<3;a++)for(int b=0;b<3;b++)pcov[(size_t)a*3+b]=(*Pa)[(size_t)a*n+(size_t)b];
    }
    //(display only: the best-ratio candidate tried this epoch, kept for a
    //Float's diagnosis (which set it was, its phases' coherence, why it
    //didn't fix). Never used by the fix)
    double cand_ratio=-1;
    int cand_na=0,cand_of=0,cand_why=RtkCandNone;
    double cand_coh=NAN;
    if(!settings.float_only&&!dist_now)
    {
    //(wl_mw, the far model on: the wide lanes the MW fixed, as known to the
    //search: each one's s1 - r1 - s5 + r5 of the filter's ambiguities, on
    //the arcs the MW's were kept over, its integer to 0.02 of a cycle (as
    //wide_lane's below: exactly, its two bands' integers would be one
    //unknown and the search's covariance singular))
    if(settings.wl_mw&&long_on&&!wl_n.empty()&&(n_phase>=settings.min_fix)&&!(gap_carried&&!holding()))
    {
        struct Wc
        {
            int s1,r1,s5,r5;
            double n;
        };
        std::vector<Wc> wc;
        auto on_arcs=[&](const SatId &s,const MwArc &m)->bool
        {
            auto a1=amb.find(s),a2=amb.find(rtk_band2(s));
            return (a1!=amb.end())&&(a2!=amb.end())&&(a1->second.rover_arc==m.arcs[0])&&(a2->second.rover_arc==m.arcs[1])&&
                   (a1->second.base_arc==m.arcs[2])&&(a2->second.base_arc==m.arcs[3]);
        };
        for(const auto &kv:wl_n)
        {
            auto ms=mw.find(kv.first);
            if(ms==mw.end())continue;
            auto rf=wl_ref.find(ms->second.group);
            if(rf==wl_ref.end())continue;
            auto mr=mw.find(rf->second);
            if((mr==mw.end())||!on_arcs(kv.first,ms->second)||!on_arcs(rf->second,mr->second))continue;
            wc.push_back({amb[kv.first].i,amb[rf->second].i,amb[rtk_band2(kv.first)].i,amb[rtk_band2(rf->second)].i,(double)kv.second});
        }
        const size_t n=x.size(),na=wc.size();
        if(na>0)
        {
            std::vector<double> PD(n*na),a(na),Qr(na*na),Qai;
            for(size_t k=0;k<na;k++)
            {
                const Wc &w=wc[k];
                a[k]=x[(size_t)w.s1]-x[(size_t)w.r1]-x[(size_t)w.s5]+x[(size_t)w.r5];
                for(size_t i=0;i<n;i++)PD[i*na+k]=P[i*n+(size_t)w.s1]-P[i*n+(size_t)w.r1]-P[i*n+(size_t)w.s5]+P[i*n+(size_t)w.r5];
            }
            for(size_t k=0;k<na;k++)for(size_t l=0;l<na;l++)
            {
                const Wc &w=wc[k];
                Qr[k*na+l]=PD[(size_t)w.s1*na+l]-PD[(size_t)w.r1*na+l]-PD[(size_t)w.s5*na+l]+PD[(size_t)w.r5*na+l]+((k==l)?0.02*0.02:0.0);
            }
            if(spd_inverse(Qr,(int)na,Qai))
            {
                //(K = PD (Qa + R)^-1: x - K (a - N), P - K PD^T)
                std::vector<double> K(n*na,0.0);
                for(size_t i=0;i<n;i++)for(size_t l=0;l<na;l++)
                {
                    double v=0;
                    for(size_t k=0;k<na;k++)v+=PD[i*na+k]*Qai[k*na+l];
                    K[i*na+l]=v;
                }
                x_wl=x;
                P_wl=P;
                for(size_t i=0;i<n;i++)
                {
                    double v=0;
                    for(size_t k=0;k<na;k++)v+=K[i*na+k]*(a[k]-wc[k].n);
                    x_wl[i]-=v;
                }
                for(size_t i=0;i<n;i++)for(size_t j=0;j<n;j++)
                {
                    double v=0;
                    for(size_t k=0;k<na;k++)v+=K[i*na+k]*PD[j*na+k];
                    P_wl[i*n+j]-=v;
                }
                xa=&x_wl;
                Pa=&P_wl;
                res.n_wl=(int)na;
                wl_epochs++;
            }
        }
    }
    else if(settings.wide_lane&&(!(settings.wl_float_success>0)||long_on)&&(n_phase>=settings.min_fix)&&!(gap_carried&&!holding()))
    {
        const double ml=(holding()&&(settings.min_lock_held_s>0))?std::min(settings.min_lock_s,settings.min_lock_held_s):settings.min_lock_s;
        std::map<SatId,const One*> ph;
        for(const One &o:all)if(o.phase&&amb.count(o.sat)&&(tw-amb[o.sat].start_t>=ml))ph[o.sat]=&o;
        //(each L1 DD whose satellite and reference both have their second
        //band's too: its state indices, s1 - r1 - s5 + r5)
        struct Wl
        {
            int s1,r1,s5,r5;
            double el;
        };
        std::vector<Wl> wl;
        for(const Row &r:rows)
        {
            if(!r.phase)continue;
            const SatId s=all[(size_t)r.i].sat,ref=all[(size_t)r.k].sat;
            if(rtk_is_band2(s)||!ph.count(s)||!ph.count(ref)||!ph.count(rtk_band2(s))||!ph.count(rtk_band2(ref)))continue;
            wl.push_back({amb[s].i,amb[ref].i,amb[rtk_band2(s)].i,amb[rtk_band2(ref)].i,all[(size_t)r.i].el});
        }
        std::sort(wl.begin(),wl.end(),[](const Wl &p,const Wl &q){return p.el>q.el;});
        const size_t n=x.size();
        while((int)wl.size()>=settings.min_fix)
        {
            const size_t na=wl.size();
            //(PD = P D^T, n x na; a = D x; Qa = D P D^T)
            std::vector<double> PD(n*na),a(na),Qa(na*na);
            for(size_t k=0;k<na;k++)
            {
                const Wl &w=wl[k];
                a[k]=x[(size_t)w.s1]-x[(size_t)w.r1]-x[(size_t)w.s5]+x[(size_t)w.r5];
                for(size_t i=0;i<n;i++)PD[i*na+k]=P[i*n+(size_t)w.s1]-P[i*n+(size_t)w.r1]-P[i*n+(size_t)w.s5]+P[i*n+(size_t)w.r5];
            }
            for(size_t k=0;k<na;k++)for(size_t l=0;l<na;l++)
            {
                const Wl &w=wl[k];
                Qa[k*na+l]=PD[(size_t)w.s1*na+l]-PD[(size_t)w.r1*na+l]-PD[(size_t)w.s5*na+l]+PD[(size_t)w.r5*na+l];
            }
            std::vector<double> F,s;
            if(!lambda((int)na,2,a,Qa,F,s))break;
            const double ratio=(s[0]>0)?s[1]/s[0]:1e9;
            if(getenv("GNSS_RTK_WLDBG"))fprintf(stderr,"WL %.0f na %zu ratio %.2f s0 %.2f\n",rover.t,na,ratio,s[0]);
            //(taken as known to 0.02 of a cycle, not exactly: exactly, each
            //pair's L1 and second band integers are one unknown, the search's
            //covariance below singular (3 December: ratios of thousands on
            //the live data, fixes that wandered 35 cm in height; on the
            //simulator no fix at all))
            std::vector<double> Qr=Qa,Qai;
            for(size_t k=0;k<na;k++)Qr[k*na+k]+=0.02*0.02;
            //(wl_float_success: and the set's bootstrapped success rate that
            //much at least, by the float's own covariance)
            const double wl_p=(settings.wl_float_success>0)?lambda_success((int)na,Qa):1.0;
            if((ratio>=settings.wl_ratio)&&(wl_p>=settings.wl_float_success)&&(s[0]<=settings.near_float*na)&&spd_inverse(Qr,(int)na,Qai))
            {
                if((settings.wl_float_success>0)&&!is_shadow)
                {
                    FILE *lg=mw_log();
                    if(lg)fprintf(lg,"V %.1f na %zu ratio %.2f success %.6f\n",tw,na,ratio,wl_p);
                }
                //(K = PD (Qa + R)^-1: x - K (a - F), P - K PD^T)
                std::vector<double> K(n*na,0.0);
                for(size_t i=0;i<n;i++)for(size_t l=0;l<na;l++)
                {
                    double v=0;
                    for(size_t k=0;k<na;k++)v+=PD[i*na+k]*Qai[k*na+l];
                    K[i*na+l]=v;
                }
                x_wl=x;
                P_wl=P;
                for(size_t i=0;i<n;i++)
                {
                    double v=0;
                    for(size_t k=0;k<na;k++)v+=K[i*na+k]*(a[k]-F[k*2]);
                    x_wl[i]-=v;
                }
                for(size_t i=0;i<n;i++)for(size_t j=0;j<n;j++)
                {
                    double v=0;
                    for(size_t k=0;k<na;k++)v+=K[i*na+k]*PD[j*na+k];
                    P_wl[i*n+j]-=v;
                }
                xa=&x_wl;
                Pa=&P_wl;
                res.n_wl=(int)na;
                break;
            }
            wl.pop_back();
        }
    }
    {
        const size_t n=x.size();
        for(int a=0;a<3;a++)for(int b=0;b<3;b++)pcov[a*3+b]=(*Pa)[(size_t)a*n+b];
    }
    last_ar.clear();
    //(post, bie: the largest set's candidates this epoch)
    size_t post_na=0;
    int outliers_dropped=0;  //(drop_outlier: this epoch)
    bool held_drop_done=false;//(drop_held_offender: this epoch's one)
    bool bie_ok=false;
    double bie_w=NAN,bie_x[3]={0,0,0},bie_cov[9]={0,0,0,0,0,0,0,0,0};
    //(bie_apart: the ordinary try's first set big enough and near the float,
    //as it was tried: its double differences, their float and covariance,
    //the position's covariance with them, and its best integers. Worked out
    //once the tries are done, if none fixed; bie_na: the set's size, then)
    struct BieSet
    {
        std::vector<std::pair<int,int>> dd;
        std::vector<double> a,Qa,Qpa,F;
    } bie_set;
    size_t bie_na=0;
    //(gap_carry: no integers from a place carried across a gap, but for
    //those held)
    if((n_phase>=settings.min_fix)&&!(gap_carried&&!holding()))
    {
        //(the phase DD: satellite, reference, and the lowest first to go)
        //(post: first a try by the candidates' weights only (post_lock_s:
        //with every phase old enough for it, the young ones too; drop_outlier
        //in it); then the ordinary one, the other rules on the sets they've
        //always had, if that didn't fix nor has a candidate waiting to be
        //confirmed. Until fixes are held)
        const double ml=(holding()&&(settings.min_lock_held_s>0))?std::min(settings.min_lock_s,settings.min_lock_held_s):settings.min_lock_s;
        const bool ext_try=(settings.post>0)&&!holding();
        bool ext_pending=false;
        //(check_float_n: the phase DD there are, coh_at's: those not young,
        //the references left out)
        if(float_check)for(size_t i=0;i<all.size();i++)
        {
            const One &a2=all[i];
            if(!a2.phase||a2.r->young)continue;
            auto rf=pref.find(a2.pgroup);
            if((rf==pref.end())||(rf->second==(int)i))continue;
            const One &k2=all[(size_t)rf->second];
            if(!k2.phase||k2.r->young||(std::abs(a2.lambda-k2.lambda)>1e-9))continue;
            float_m++;
        }
        //(rejoin_n: a satellite back, its ambiguity younger than ml, against
        //a reference held: its DD's phase where the held fixes pin the
        //position, the same whole cycle rejoin_epochs epochs running, and
        //it's in the set to fix now with that integer; off whole cycles as
        //long, said, and against what's held. Not at a place carried on
        //(but those joined and held kept in the set there).
        //The phases themselves, not its ambiguity's float: a satellite held
        //before it went has its phase error state from then, which under a
        //wrong hold took up its misfit, and its float came back on the
        //wrong hold's whole cycles (rtk1 with one injected, 0.44 m off:
        //within 0.03 of a cycle))
        std::map<int,double> rj;
        const bool rj_dbg=(getenv("GNSS_RTK_REJOINDBG")!=nullptr);
        for(auto it=rejoin.begin();it!=rejoin.end();)
        {
            auto a2=amb.find(it->first);
            if((a2==amb.end())||!(a2->second.start_t==it->second.start_t)||!(tw-it->second.t<=60))it=rejoin.erase(it);
            else ++it;
        }
        //(off whole cycles: while anything's held, min_fix; the sigma has
        //the position's. A wrong hold isn't held again, and its DDs go as
        //their satellites do)
        if((settings.rejoin_n>0)&&holding()&&constrained)
        {
            std::set<SatId> hs,hr;
            for(const auto &h:held){hs.insert(h.first.first);hs.insert(h.first.second);hr.insert(h.first.second);}
            const bool pin=(held_now>=settings.rejoin_n)&&((int)hr.size()>=settings.rejoin_groups);
            const size_t n=x.size();
            auto map=[](double el){return 1/std::sin(std::max(5.0,el)*M_PI/180);};
            //(the float's place, the held fixes in it. Not where the held DDs'
            //phases alone put it: on the simulator a wrong hold's then plain
            //(0.5 m east, 0.8 m down: those back 0.36 to 0.46 off, dropped at
            //163 s), but on rtk1, held right, those DDs' multipath (0.1 of a
            //cycle on some) put it 4 to 7 cm from the float's, and with three
            //satellites back at once (G23, E15, C38) two pilots were 0.26 to
            //0.50 off there: a right hold dropped. From the float's, a wrong
            //hold's are less off (its place between that and the truth): a
            //tenth to a third of a cycle on the simulator)
            const double xp[3]={(*xa)[0],(*xa)[1],(*xa)[2]},tp=(*xa)[3];
            for(const Row &r:rows)
            {
                if(!r.phase)continue;
                const One &o=all[(size_t)r.i],&k=all[(size_t)r.k];
                const Amb &A=amb[o.sat],&K=amb[k.sat];
                if((tw-A.start_t>=ml)||(tw-K.start_t<ml)||!hs.count(k.sat)||o.r->young||k.r->young||(std::abs(o.lambda-k.lambda)>1e-9))continue;
                //(joined and held: in the set as the others held are, its
                //integer theirs to keep or not; at a place carried on too)
                auto qi=rejoin.find(o.sat);
                if((qi!=rejoin.end())&&(qi->second.start_t==A.start_t)&&qi->second.joined&&hs.count(o.sat))
                {
                    if(rj_dbg)fprintf(stderr,"REJOIN %.0f %s/%s el %.0f age %.0f: held%s\n",rover.t,o.sat.str().c_str(),k.sat.str().c_str(),o.el,tw-A.start_t,carried?" (carried)":"");
                    qi->second.t=tw;
                    rj[r.i]=NAN;
                    continue;
                }
                if(carried)continue;
                //(Galileo's and BeiDou's phases are their pilots': no half
                //cycle. GPS's and QZSS's too where it's their L1C pilot's
                //(RtkObs::l1c, --rtk-l1c). Not a data channel's, rover's or
                //base's, whatever its system: an LC29H's B1I, RtkObs::data)
                const bool pilot=!rtk_is_band2(o.sat)&&((o.sat.system==System::Galileo)||(o.sat.system==System::BeiDou)||o.r->l1c)&&
                                 !o.r->data&&!o.b->data;
                double eo[3],ek[3],co,po,ck,pk;
                sd_of(o,xp,eo,co,po);
                sd_of(k,xp,ek,ck,pk);
                const double f=((po-pk)-(map(o.el)-map(k.el))*tp)/o.lambda;
                //(its sigma: the two phases' and the position's)
                double v=o.var_p_all+k.var_p_all;
                for(int a2=0;a2<3;a2++)for(int b2=0;b2<3;b2++)v+=(ek[a2]-eo[a2])*(*Pa)[(size_t)a2*n+(size_t)b2]*(ek[b2]-eo[b2]);
                const double sd=std::sqrt(std::max(0.0,v))/o.lambda;
                const double nn=std::round(f),fr=std::abs(f-nn);
                Rejoin &q=rejoin[o.sat];
                if(!(q.start_t==A.start_t))
                {
                    q=Rejoin();
                    q.start_t=A.start_t;
                }
                //(the epoch before this one, against the same reference)
                const bool next=std::isfinite(q.t)&&(q.t==t_before);
                const bool same=(q.ref==k.sat)&&(q.n==nn);
                if(pin&&(sd<=settings.rejoin_sd)&&(fr<=settings.rejoin_frac)&&(pilot||(tw-A.start_t>=settings.rejoin_ca_s)))
                {
                    q.run=(next&&(q.run>0)&&same)?q.run+1:1;
                    q.bad=0;
                }
                else if(pin&&(sd<=settings.rejoin_sd)&&(fr>=std::max(settings.rejoin_bad,3*sd))&&(o.el>=settings.rejoin_bad_el))
                {
                    q.bad=(next&&(q.bad>0)&&(q.ref==k.sat))?q.bad+1:1;
                    q.run=0;
                }
                else q.run=q.bad=0;
                q.t=tw;
                q.ref=k.sat;
                q.n=nn;
                if(rj_dbg)fprintf(stderr,"REJOIN %.0f %s/%s el %.0f age %.0f float %+.3f sd %.3f: run %d bad %d\n",rover.t,o.sat.str().c_str(),k.sat.str().c_str(),o.el,tw-A.start_t,f-nn,sd,q.run,q.bad);
                if((q.run>=std::max(1,settings.rejoin_epochs))&&(tw-A.start_t>=settings.rejoin_min_s))rj[r.i]=nn;
                //(a pilot that high, pinned, not joined in rejoin_epochs+1
                //tries: a wrong hold's mostly are (from its float's place
                //only a tenth to a third of a cycle off), but low multipath
                //and noise too. Only counted)
                if(pin&&pilot&&(o.el>=settings.rejoin_bad_el)&&(tw-A.start_t>=settings.rejoin_min_s)&&!q.joined&&!q.slow&&!rj.count(r.i)&&(++q.tries>std::max(1,settings.rejoin_epochs)))
                {
                    q.slow=true;
                    rejoin_slow++;
                    if(rj_dbg)fprintf(stderr,"REJOINSLOW %.0f %s/%s %+.2f sd %.3f\n",rover.t,o.sat.str().c_str(),k.sat.str().c_str(),f-nn,sd);
                }
                if((q.bad>=std::max(1,settings.rejoin_epochs))&&!q.said&&!q.joined)
                {
                    q.said=true;
                    if(pilot)
                    {
                        rejoin_fails++;
                        rejoin_bad_now++;
                    }
                    else rejoin_fails_ca++;
                    if(rj_dbg)fprintf(stderr,"REJOINOFF %.0f %s/%s %+.2f sd %.3f%s\n",rover.t,o.sat.str().c_str(),k.sat.str().c_str(),f-nn,sd,pilot?": against what's held":" (C/A: its half cycle, maybe)");
                }
            }
        }
        res.rejoin_off=rejoin_bad_now;
        for(int pass=ext_try?0:1;(pass<2)&&(res.mode!=RtkResult::Fixed)&&!ext_pending;pass++)
        {
            const bool ext=(pass==0);
            outliers_dropped=0;
            std::vector<std::pair<int,int>> dd;
            const bool ext_young=ext&&(settings.post_lock_s>=0)&&(settings.post_lock_s<ml);
            for(const Row &r:rows)
            {
                if(!r.phase)continue;
                const double age=std::min(tw-amb[all[(size_t)r.i].sat].start_t,tw-amb[all[(size_t)r.k].sat].start_t);
                const bool yg=all[(size_t)r.i].r->young||all[(size_t)r.k].r->young;
                if(((age<(ext_young?settings.post_lock_s:ml))&&(ext||!rj.count(r.i)))||(yg&&!ext_young))continue;
                //(drop_held_offender: one left out twice within 60 s, for 60 s)
                if(!held_out.empty())
                {
                    auto ho=held_out.find(all[(size_t)r.i].sat);
                    if((ho!=held_out.end())&&(tw<ho->second))continue;
                }
                dd.push_back({r.i,r.k});
            }
            //(held_first: those held first, so the partial fixes leave out the
            //satellites not yet fixed before them; drop_held_offender's too)
            std::set<SatId> hs;
            if(settings.held_first||(settings.drop_held_offender>0))for(const auto &h:held){hs.insert(h.first.first);hs.insert(h.first.second);}
            auto is_held=[&](const std::pair<int,int> &p){return hs.count(all[(size_t)p.first].sat)&&hs.count(all[(size_t)p.second].sat);};
            std::sort(dd.begin(),dd.end(),[&](const std::pair<int,int> &p,const std::pair<int,int> &q)
            {
                const bool hp=settings.held_first&&is_held(p),hq=settings.held_first&&is_held(q);
                if(hp!=hq)return hp;
                return all[(size_t)p.first].el>all[(size_t)q.first].el;
            });
            //(first_share_min, share_hi: M, the phase double differences
            //there are, as coh_at counts them; the ordinary try's)
            int share_m=0;
            if(!ext&&((settings.first_share_min>0)||(settings.share_hi>0)))for(size_t i=0;i<all.size();i++)
            {
                const One &a2=all[i];
                if(!a2.phase)continue;
                auto rf=pref.find(a2.pgroup);
                if((rf==pref.end())||(rf->second==(int)i))continue;
                const One &k2=all[(size_t)rf->second];
                if(!k2.phase||(std::abs(a2.lambda-k2.lambda)>1e-9)||a2.r->young||k2.r->young)continue;
                share_m++;
            }
            while((int)dd.size()>=settings.min_fix)
            {
                const size_t n=x.size(),na=dd.size();
                //(a = D x, Qa = D P D^T, Qpa = P_pos D^T)
                //(D's rows have two entries, +1 and -1: each row's kept as its
                //two (state, entry), the lower state first, and the products
                //below summed over those alone, in that order: the same sums
                //to the bit as over every state with the zeros skipped, which
                //took na n n steps a try (n 250 with the far model's states:
                //a set shrunk a DD at a time, 60 tries an epoch, 0.1 s of it))
                std::vector<std::array<std::pair<size_t,double>,2>> Dn(na);
                std::vector<double> a(na),Qa(na*na),Qpa(3*na);
                for(size_t k=0;k<na;k++)
                {
                    const int ia=amb[all[(size_t)dd[k].first].sat].i,ik=amb[all[(size_t)dd[k].second].sat].i;
                    const std::pair<size_t,double> pa{(size_t)ia,1.0},pk{(size_t)ik,-1.0};
                    Dn[k]=(ia<ik)?std::array<std::pair<size_t,double>,2>{pa,pk}:std::array<std::pair<size_t,double>,2>{pk,pa};
                    a[k]=(*xa)[(size_t)ia]-(*xa)[(size_t)ik];
                }
                std::vector<double> DP(na*n,0.0);
                for(size_t k=0;k<na;k++)for(size_t j=0;j<n;j++)
                {
                    double v=0;
                    for(const auto &e:Dn[k])v+=e.second*(*Pa)[e.first*n+j];
                    DP[k*n+j]=v;
                }
                for(size_t k=0;k<na;k++)for(size_t l=0;l<na;l++)
                {
                    double v=0;
                    for(const auto &e:Dn[l])v+=DP[k*n+e.first]*e.second;
                    Qa[k*na+l]=v;
                }
                for(int p=0;p<3;p++)for(size_t k=0;k<na;k++)Qpa[(size_t)p*na+k]=DP[k*n+(size_t)p];
                std::vector<double> F,s;
                if(!lambda((int)na,2,a,Qa,F,s))break;
                //(rejoin_n: one joining sooner whose integer here isn't the
                //one it showed: left out, the rest tried again)
                if(!ext&&!rj.empty())
                {
                    long off=-1;
                    for(size_t k=0;k<na;k++)
                    {
                        auto it=rj.find(dd[k].first);
                        if((it!=rj.end())&&std::isfinite(it->second)&&(F[k*2]!=it->second))off=(long)k;
                    }
                    if(off>=0)
                    {
                        if(rj_dbg)fprintf(stderr,"REJOIN %.0f %s: the set's integer isn't the one it showed, left out\n",rover.t,all[(size_t)dd[(size_t)off].first].sat.str().c_str());
                        rejoin_differ++;
                        rj.erase(dd[(size_t)off].first);
                        dd.erase(dd.begin()+off);
                        continue;
                    }
                }
                const double ratio=(s[0]>0)?s[1]/s[0]:1e9;
                //(bie_apart: kept as it is, the tries going on as without it)
                if(settings.bie&&settings.bie_apart&&!ext&&bie_set.dd.empty()&&!constrained&&((int)na>=std::max(settings.min_fix,settings.bie_n))
                   &&(s[0]<=std::max(std::max(settings.near_float,settings.coherent_near),settings.post_near)*na))
                {
                    bie_set.dd=dd;
                    bie_set.a=a;
                    bie_set.Qa=Qa;
                    bie_set.Qpa=Qpa;
                    bie_set.F.resize(na);
                    for(size_t k=0;k<na;k++)bie_set.F[k]=F[k*2];
                }
                if(last_ar.empty()||(na>=last_ar.size()))
                {
                    last_ar.clear();
                    for(size_t k=0;k<na;k++)last_ar.push_back({all[(size_t)dd[k].first].sat,all[(size_t)dd[k].second].sat,a[k],std::sqrt(Qa[k*na+k]),F[k*2]});
                    last_s0=s[0];
                    last_ratio=ratio;
                }
                //(check_float_n: the largest set as it wants, the ordinary
                //rules' try only)
                if(!ext&&float_check&&float_ints.empty()&&((double)na>=settings.check_float_share*float_m)&&(ratio>=settings.check_float_ratio))
                {
                    for(size_t k=0;k<na;k++)float_ints[{all[(size_t)dd[k].first].sat,all[(size_t)dd[k].second].sat}]=F[k*2];
                    float_ratio=ratio;
                }
                //(and the best near the float: its distance s[0] is the float's
                //disagreement with it, about na if they agree)
                //(kinematic: kinematic_ratio. On the static antenna's 2-hour live
                //run worked as kinematic, every fix at 3 to 7 was 0.5 m out (the
                //float itself 0.4 m out, the code's multipath), and none came at 10)
                //(share_hi: a large set's first fix, still, at share_ratio, the
                //ratio test's at least)
                const bool share_tier=!ext&&(settings.share_hi>0)&&!holding()&&(!settings.kinematic||still())&&((int)na>=settings.share_n)&&((double)na>=settings.share_hi*share_m)
                                      &&std::isfinite(share_since)&&(tw-share_since>=settings.share_after);
                const double share_r=std::max(settings.ratio,settings.share_ratio);
                const double need=ext?1e30:(share_tier?std::min(ratio_needed(),share_r):ratio_needed());
                //(fix_success: a set as sure as that, its float's own covariance
                //says, at the ratio test's least ratio)
                const bool ps_ok=!ext&&(settings.fix_success>0)&&(ratio>=settings.ratio)&&(lambda_success((int)na,Qa)>=settings.fix_success);
                //(coherent: or one whose phases, all of them, sit on whole cycles
                //at its place)
                //(coherent_evidence: at a ratio the set's size allows)
                double coh_ratio=settings.ratio;
                if(settings.coherent_evidence>0)coh_ratio=std::min(settings.ratio,std::max(settings.coherent_ratio_min,1+settings.coherent_evidence/(double)na));
                //(long_km, the far model on: not by the phases' coherence
                //alone, nor by the rivals' (which look at it): those take
                //whole cycles at the antenna's place for granted, and the
                //ionosphere left there is a tenth to a fifth of a cycle)
                const bool try_coh=!ext&&(settings.coherent>0)&&(ratio>=coh_ratio)&&!long_on;
                const bool cand_dbg=(getenv("GNSS_RTK_CANDDBG")!=nullptr)&&(ratio>=1.2);
                //(drop_misfit: the candidate's worst fitting ambiguity, cycles)
                double misfit=0;
                long misfit_k=-1;
                const bool try_rivals=!ext&&(settings.coherent>0)&&(settings.coherent_rivals>1)&&(ratio>=1.05)&&((int)na>=std::min(settings.coherent_n,12))&&!long_on;
                //(near the float: the ratio's paths within near_float a DD; the
                //coherent ones, which look at the phases themselves, within
                //coherent_near where that's more)
                const bool near_ok=s[0]<=settings.near_float*na;
                const bool near_coh=near_ok||((settings.coherent>0)&&(settings.coherent_near>settings.near_float)&&(s[0]<=settings.coherent_near*na));
                //(post: by the candidates' weights)
                //(post_share: of all the phase double differences there are; a
                //smaller set only for the estimate, bie, the first try's)
                const bool post_share_ok=((double)na>=settings.post_share*(double)n_phase);
                const bool want_post=ext&&(settings.post>0)&&((int)na>=std::max(settings.min_fix,post_n_now))&&post_share_ok;
                const bool want_bie=settings.bie&&!settings.bie_apart&&(post_na==0)&&((int)na>=std::max(settings.min_fix,settings.bie_n));
                const bool try_post=(want_post||want_bie)&&(s[0]<=std::max(std::max(settings.near_float,settings.coherent_near),settings.post_near)*na);
                if((((ratio>=need)||ps_ok||(settings.drop_misfit>0))&&near_ok)||((try_coh||try_rivals||cand_dbg)&&near_coh)||try_post)
                {
                    //(display only: whether, of the candidates tried, this is
                    //the best ratio's so far; the coherence veto fired for it)
                    bool cand_this_best=false,veto_refused=false;
                    //(the position with the ambiguities fixed, and its phase DD
                    //residuals: each must be small)
                    std::vector<double> Qai,da(na);
                    if(!spd_inverse(Qa,(int)na,Qai))break;
                    for(size_t k=0;k<na;k++)da[k]=a[k]-F[k*2];
                    double xf[3];
                    for(int p=0;p<3;p++)
                    {
                        double v=0;
                        for(size_t k=0;k<na;k++)for(size_t l=0;l<na;l++)v+=Qpa[(size_t)p*na+k]*Qai[k*na+l]*da[l];
                        xf[p]=(*xa)[p]-v;
                    }
                    //(long_km, the far model on: the candidate's own atmosphere,
                    //the troposphere and each satellite's ionosphere as its
                    //integers put them (the float's moved by them, as xf is),
                    //taken off its phases where they're looked at (coh_at) and
                    //in its residuals. The ionosphere left at the antenna's
                    //place is a tenth to a fifth of a cycle at 20 to 50 km, and
                    //every phase's coherence there was 0.5 to 0.7 with it in)
                    std::vector<double> xcd;
                    const std::vector<double> *coh_atm=nullptr;
                    if(long_on)
                    {
                        std::vector<double> u(na,0.0);
                        for(size_t k=0;k<na;k++)for(size_t l=0;l<na;l++)u[k]+=Qai[k*na+l]*da[l];
                        xcd=*xa;
                        auto cond=[&](size_t j)
                        {
                            double v=0;
                            for(size_t k=0;k<na;k++)v+=DP[k*n+j]*u[k];
                            xcd[j]=(*xa)[j]-v;
                        };
                        cond(3);
                        for(const auto &kv:ion)cond((size_t)kv.second.i);
                        coh_atm=&xcd;
                    }
                    //(a DD's atmosphere there, m, its phase less it: the
                    //troposphere (mapped), less the ionosphere's (each
                    //satellite's, on its frequency))
                    auto atm_of=[&](const One &a2,const One &k2)->double
                    {
                        auto mapf=[](double el){return 1/std::sin(std::max(5.0,el)*M_PI/180);};
                        double v=(mapf(a2.el)-mapf(k2.el))*(*coh_atm)[3];
                        auto ia=ion.find(rtk_real(a2.sat)),ik=ion.find(rtk_real(k2.sat));
                        if((ia!=ion.end())&&(ik!=ion.end()))v-=a2.mu*(*coh_atm)[(size_t)ia->second.i]-k2.mu*(*coh_atm)[(size_t)ik->second.i];
                        return v;
                    };
                    double coh=NAN;
                    int coh_n=0;
                    std::vector<double> coh_f;//(each one's distance from a whole cycle)
                    //(the phases' coherence at a place: every phase double
                    //difference there, in the set or not)
                    const bool coh_dbg=(getenv("GNSS_RTK_COHDBG")!=nullptr)&&(na>=last_ar.size());
                    double coh_res=NAN;//(coh_at's other measure, of its last call)
                    struct GrpOff
                    {
                        int ref;
                        double off,agree;
                    };
                    std::vector<GrpOff> grp_off;//(and, of its last call for the best candidate, each group's offset from its reference)
                    //(coh_trim: the phases in the set this candidate is from,
                    //which coh_at counts; one that's young or slipped and out
                    //of it doesn't count. A small set's counts every phase
                    //there is, as coh_trim off does)
                    const bool trim=settings.coh_trim&&!few_set((int)na,settings.coh_trim_n);
                    std::set<int> ddfirst;
                    if(trim)for(const auto &p:dd)ddfirst.insert(p.first);
                    auto coh_at=[&](const double *xp,int &n_out,std::vector<double> *fr)->double
                    {
                        auto map=[](double el){return 1/std::sin(std::max(5.0,el)*M_PI/180);};
                        double cs=0;
                        n_out=0;
                        std::map<int,std::array<double,3>> grp;//(reference: sum of cos, of sin, how many)
                        for(size_t i=0;i<all.size();i++)
                        {
                            const One &a2=all[i];
                            if(!a2.phase)continue;
                            auto rf=pref.find(a2.pgroup);
                            if((rf==pref.end())||(rf->second==(int)i))continue;
                            const One &k2=all[(size_t)rf->second];
                            if(!k2.phase||(std::abs(a2.lambda-k2.lambda)>1e-9))continue;
                            if(!ext_young&&(a2.r->young||k2.r->young))continue;
                            //(coh_trim: only a phase in the set: one drop_outlier,
                            //or the age or a held offender, left out isn't counted)
                            if(trim&&!ddfirst.count((int)i))continue;
                            double ea[3],ek[3],ca,pa,ck,pk;
                            sd_of(a2,xp,ea,ca,pa);
                            sd_of(k2,xp,ek,ck,pk);
                            //(long_km: less the candidate's own atmosphere)
                            const double cyc=coh_atm?((pa-pk)-atm_of(a2,k2))/a2.lambda:((pa-pk)-(map(a2.el)-map(k2.el))*(*xa)[3])/a2.lambda;
                            cs+=std::cos(2*M_PI*cyc);
                            {
                                std::array<double,3> &g=grp[rf->second*4+((a2.lambda>0.2)?1:0)];
                                g[0]+=std::cos(2*M_PI*cyc);
                                g[1]+=std::sin(2*M_PI*cyc);
                                g[2]+=1;
                            }
                            if(fr)fr->push_back(std::abs(cyc-std::round(cyc)));
                            if(fr&&coh_dbg)fprintf(stderr,"COH %.0f %s%s el %.0f cn0 %.0f age %.0f frac %+.2f\n",rover.t,a2.sat.str().c_str(),(a2.lambda>0.2)?"/5":"",a2.el,a2.r->S,tw-amb[a2.sat].start_t,cyc-std::round(cyc));
                            n_out++;
                        }
                        //(the same with each reference's own phase error taken
                        //out: its group's phases, the reference's among them at
                        //none, as arrows round a circle; how long their sum is.
                        //A reference a fifth of a cycle out puts every one of its
                        //double differences a fifth out, and the plain mean down
                        //to 0.3 where this still says 0.9)
                        double rs=0;
                        int rn=0;
                        if(fr)grp_off.clear();
                        for(const auto &g:grp)
                        {
                            rs+=std::sqrt((g.second[0]+1)*(g.second[0]+1)+g.second[1]*g.second[1]);
                            rn+=(int)g.second[2]+1;
                            //(the others' mean offset from this reference, cycles,
                            //and how well they agree on it)
                            if(fr&&(g.second[2]>=4))grp_off.push_back({g.first/4,std::atan2(g.second[1],g.second[0])/(2*M_PI),std::sqrt(g.second[0]*g.second[0]+g.second[1]*g.second[1])/g.second[2]});
                        }
                        coh_res=rn?rs/rn:NAN;
                        return n_out?cs/n_out:NAN;
                    };
                    const bool rivals=!ext&&(settings.coherent>0)&&(settings.coherent_rivals>1)&&(ratio<coh_ratio)&&((int)na>=std::min(settings.coherent_n,12))&&!long_on;
                    if(try_coh||rivals||cand_dbg||try_post||(((settings.coherent_veto>0)||(settings.coherent_veto_small>0))&&((ratio>=need)||ps_ok))||((settings.ratio_success_min>0)&&((ratio>=need)||ps_ok)))coh=coh_at(xf,coh_n,&coh_f);
                    const double coh_r=coh_res;
                    //(ref_bias: a reference whose group's phases agree with each
                    //other (0.8) on being ref_bias of a cycle or more from it, at
                    //a candidate that's coherent without it: it's the one that's
                    //out. Seen ref_bias_n epochs of the last 2 ref_bias_n: another
                    //is the reference for ref_bias_s)
                    if((settings.ref_bias>0)&&std::isfinite(coh_r)&&(coh_r>=0.75)&&(na>=last_ar.size())&&!(ref_bias_t==tw))
                    {
                        ref_bias_t=tw;
                        for(const GrpOff &g:grp_off)
                        {
                            if((std::abs(g.off)<settings.ref_bias)||(g.agree<0.8))continue;
                            const SatId sat=all[(size_t)g.ref].sat;
                            std::vector<double> &seen=ref_bias_seen[sat];
                            seen.push_back(tw);
                            while(!seen.empty()&&(tw-seen.front()>2.0*settings.ref_bias_n))seen.erase(seen.begin());
                            if((int)seen.size()>=settings.ref_bias_n)
                            {
                                if(!ref_avoid.count(sat)||(tw>=ref_avoid[sat]))ref_biased++;
                                ref_avoid[sat]=tw+settings.ref_bias_s;
                                if(cand_dbg)fprintf(stderr,"REFBIAS %.0f %s%s: its group %.2f of a cycle from it (agreeing %.2f): not the reference for %.0f s\n",rover.t,sat.str().c_str(),(all[(size_t)g.ref].lambda>0.2)?"/5":"",g.off,g.agree,settings.ref_bias_s);
                            }
                        }
                    }
                    //(coherent_res: the measure free of the references' own
                    //phase errors counts as the plain one coherent_res higher)
                    auto eff=[&](double plain,double res){return ((settings.coherent_res>0)&&std::isfinite(res)&&std::isfinite(plain))?std::max(plain,res-settings.coherent_res):plain;};
                    const double coh_plain=coh;
                    coh=eff(coh,coh_r);
                    //(coherent_rivals: the ratio's too low, but is the second
                    //best another place at all? The best few candidates, each
                    //one's place and its phases' coherence there: those within
                    //rival_m of the best's place are the same answer with a
                    //cycle more or less on a satellite that says little, and no
                    //rival. The best's coherence must beat every rival's by
                    //coherent_margin, and the nearest rival by the float be
                    //coherent_ratio_min times as far from it)
                    bool rival_ok=false;
                    double rival_coh=NAN,rival_ratio=NAN;
                    int rival_n=0;
                    //(coherent_n of them in the set, or, with fewer to be had (one
                    //band, half a sky), 55% of those there are, 12 at least)
                    //(with fewer than coherent_n to be had at all, a base's one
                    //band: not this way. An LC29H against an RSP1A's caster, 14
                    //phases, 12 needed: live, 4 December, a fix 54 s after a
                    //cold start, 13 ambiguities at a ratio of 3.6 and 0.82
                    //coherent, 1.9 m from the antenna, held for 200 s)
                    const int coh_need=((coh_n<settings.coherent_n)||(settings.coherent_reduce<=0))?settings.coherent_n:std::min(settings.coherent_n,std::max(settings.coherent_reduce_n,(int)std::ceil(settings.coherent_reduce*coh_n)));
                    if(rivals&&std::isfinite(coh)&&(coh>=settings.coherent))
                    {
                        const int K=settings.coherent_rivals;
                        std::vector<double> FK,sK;
                        if(lambda((int)na,K,a,Qa,FK,sK)&&((int)sK.size()>=K))
                        {
                            rival_coh=-1;
                            //(variants: the best's place but for a few cm, with a
                            //cycle more or less on one or two satellites: those
                            //satellites are what's unsure, and are left out)
                            std::set<size_t> unsure;
                            int variants=0;
                            std::vector<std::array<double,3>> rival_x;//(the rivals' places)
                            for(int c=1;c<K;c++)
                            {
                                double xc[3];
                                for(int p2=0;p2<3;p2++)
                                {
                                    double v=0;
                                    for(size_t k=0;k<na;k++)
                                    {
                                        double q=0;
                                        for(size_t l=0;l<na;l++)q+=Qai[k*na+l]*(a[l]-FK[l*(size_t)K+(size_t)c]);
                                        v+=Qpa[(size_t)p2*na+k]*q;
                                    }
                                    xc[p2]=(*xa)[p2]-v;
                                }
                                const double d=std::sqrt((xc[0]-xf[0])*(xc[0]-xf[0])+(xc[1]-xf[1])*(xc[1]-xf[1])+(xc[2]-xf[2])*(xc[2]-xf[2]));
                                std::vector<size_t> differ;
                                for(size_t k=0;k<na;k++)if(FK[k*(size_t)K+(size_t)c]!=FK[k*(size_t)K])differ.push_back(k);
                                int nn=0;
                                double cc=NAN;
                                if(cand_dbg&&getenv("GNSS_RTK_RIVALDBG"))
                                {
                                    cc=coh_at(xc,nn,nullptr);
                                    std::string who;
                                    for(size_t q=0;(q<differ.size())&&(q<8);q++)
                                    {
                                        const size_t k=differ[q];
                                        char b3[64];
                                        snprintf(b3,sizeof(b3)," %s%s%+.0f",all[(size_t)dd[k].first].sat.str().c_str(),(all[(size_t)dd[k].first].lambda>0.2)?"/5":"",FK[k*(size_t)K+(size_t)c]-FK[k*(size_t)K]);
                                        who+=b3;
                                    }
                                    double l1,o1,h1,e2,n2,u2;
                                    ecef_to_lla(xf[0],xf[1],xf[2],l1,o1,h1);
                                    ecef_to_enu(xc[0],xc[1],xc[2],l1,o1,h1,e2,n2,u2);
                                    fprintf(stderr,"RIVALC %.0f na %zu #%d: s %.1f (best %.1f), %.1f cm away (E %+.1f N %+.1f U %+.1f), coherence %.3f / %.3f (best %.3f), %zu differ:%s\n",rover.t,na,c,sK[(size_t)c],sK[0],d*100,e2*100,n2*100,u2*100,cc,coh_res,coh_plain,differ.size(),who.c_str());
                                }
                                if(d<=settings.rival_m)continue;//(the same answer)
                                //(by satellites: one's two bands a cycle each is
                                //one satellite unsure)
                                std::set<std::pair<int,int>> dsats;
                                for(size_t k:differ)
                                {
                                    const SatId b0=rtk_real(all[(size_t)dd[k].first].sat);
                                    dsats.insert({(int)b0.system,b0.prn});
                                }
                                if((int)dsats.size()<=settings.rival_variant)
                                {
                                    variants++;
                                    for(size_t k:differ)unsure.insert(k);
                                    continue;
                                }
                                cc=coh_at(xc,nn,nullptr);
                                cc=eff(cc,coh_res);
                                if(!rival_n)rival_ratio=(sK[0]>0)?sK[(size_t)c]/sK[0]:1e9;
                                rival_n++;
                                if(std::isfinite(cc)&&(cc>rival_coh))rival_coh=cc;
                                rival_x.push_back({xc[0],xc[1],xc[2]});
                            }
                            //(none another place among them: the last one's
                            //distance is the least a rival's could be)
                            if(!rival_n)rival_ratio=(sK[0]>0)?sK[(size_t)K-1]/sK[0]:1e9;
                            bool beaten=(rival_ratio>=settings.coherent_ratio_min)&&(!rival_n||(coh-rival_coh>=settings.coherent_margin));
                            //(rival_epochs: or over the last epochs together)
                            if(!beaten&&(rival_ratio>=settings.coherent_ratio_min)&&(settings.rival_epochs>0)&&((int)riv_eps.size()>=settings.rival_epochs))
                            {
                                double rb=NAN;
                                const double cb=eff(riv_coh(xf,rb),rb);
                                double cr_max=-1;
                                for(const auto &xc:rival_x)
                                {
                                    double rr=NAN;
                                    const double cr=eff(riv_coh(xc.data(),rr),rr);
                                    if(std::isfinite(cr))cr_max=std::max(cr_max,cr);
                                }
                                beaten=std::isfinite(cb)&&(cb>=settings.coherent)&&(cb-cr_max>=settings.rival_margin);
                                if(cand_dbg)fprintf(stderr,"RIVALS %.0f na %zu: over %zu epochs the best %.3f, its rivals' best %.3f: %s\n",rover.t,na,riv_eps.size(),cb,cr_max,beaten?"beaten":"no");
                            }
                            if(cand_dbg)fprintf(stderr,"RIVAL %.0f na %zu ratio %.2f coh %.3f: %d rivals and %d variants (%zu unsure) of %d, the nearest rival's ratio %.2f, their best coherence %.3f: %s\n",rover.t,na,ratio,coh,rival_n,variants,unsure.size(),K-1,rival_ratio,rival_coh,!beaten?"no":(unsure.empty()?"passes":"again without the unsure"));
                            if(beaten&&!unsure.empty()&&((int)(na-unsure.size())>=std::max(settings.min_fix,coh_need)))
                            {
                                //(the rest tried again, this epoch)
                                for(auto it=unsure.rbegin();it!=unsure.rend();++it)dd.erase(dd.begin()+(long)*it);
                                res.ratio=std::max(res.ratio,ratio);
                                continue;
                            }
                            rival_ok=beaten&&unsure.empty();
                        }
                    }
                    //(post: the best candidate's weight among the post_k best)
                    bool post_ok=false;
                    double post_pf=NAN;
                    //(post_sum: while the first fixes are being confirmed, an epoch
                    //counts from post_loose)
                    const bool confirming=(settings.first_confirm>1)&&!holding()&&((settings.kinematic&&!still())||((int)fixes.size()<settings.cluster_n));
                    const double post_lim=((settings.post_sum>0)&&confirming)?std::max(settings.post,settings.post_loose):settings.post;
                    if(try_post)
                    {
                        const int K=std::max(2,settings.post_k);
                        std::vector<double> FK,sK;
                        if(lambda((int)na,K,a,Qa,FK,sK)&&((int)sK.size()>=K)&&(sK[0]>0))
                        {
                            const double nu=std::max(0.0,settings.post_dof);
                            std::vector<double> w((size_t)K,1.0);
                            double W=1;
                            for(int c=1;c<K;c++)
                            {
                                w[(size_t)c]=std::exp(-0.5*(nu+(double)na)*std::log((nu+sK[(size_t)c])/(nu+sK[0])));
                                W+=w[(size_t)c];
                            }
                            //(those not looked at: as many again, as far as the last)
                            const double tail=K*w[(size_t)K-1];
                            W+=tail;
                            double fail=tail;
                            std::set<size_t> unsure;
                            //(each one's place: for the estimate, and the debug)
                            double xb[3]={xf[0],xf[1],xf[2]},cov_b[9]={0,0,0,0,0,0,0,0,0};
                            std::vector<std::array<double,3>> xcs((size_t)K);
                            xcs[0]={xf[0],xf[1],xf[2]};
                            for(int c=1;c<K;c++)
                            {
                                double xc[3];
                                for(int p2=0;p2<3;p2++)
                                {
                                    double v=0;
                                    for(size_t k=0;k<na;k++)
                                    {
                                        double q=0;
                                        for(size_t l=0;l<na;l++)q+=Qai[k*na+l]*(a[l]-FK[l*(size_t)K+(size_t)c]);
                                        v+=Qpa[(size_t)p2*na+k]*q;
                                    }
                                    xc[p2]=(*xa)[p2]-v;
                                    xb[p2]+=w[(size_t)c]*(xc[p2]-xf[p2])/W;
                                }
                                xcs[(size_t)c]={xc[0],xc[1],xc[2]};
                                std::vector<size_t> differ;
                                std::set<std::pair<int,int>> dsats;
                                for(size_t k=0;k<na;k++)if(FK[k*(size_t)K+(size_t)c]!=FK[k*(size_t)K])
                                {
                                    differ.push_back(k);
                                    const SatId b0=rtk_real(all[(size_t)dd[k].first].sat);
                                    dsats.insert({(int)b0.system,b0.prn});
                                }
                                //(a satellite or two's cycle unsure, with a weight
                                //worth counting: left out, not held against it)
                                if(((int)dsats.size()<=settings.rival_variant)&&(w[(size_t)c]/W>=0.25*settings.post))for(size_t k:differ)unsure.insert(k);
                                else fail+=w[(size_t)c];
                            }
                            const double pf=fail/W;
                            if(na>=post_na)
                            {
                                //(the largest set's: for the result, and the estimate)
                                post_na=na;
                                res.post_fail=pf;
                                bie_ok=(tail/W<=settings.bie_tail)&&((settings.bie_coh<=0)||(std::isfinite(coh)&&(coh>=settings.bie_coh)));
                                bie_w=1/W;
                                for(int p2=0;p2<3;p2++)bie_x[p2]=xb[p2];
                                //(its covariance: the places' spread about it, on
                                //the fixed solution's own)
                                for(int c=0;c<K;c++)for(int p2=0;p2<3;p2++)for(int q2=0;q2<3;q2++)cov_b[p2*3+q2]+=(w[(size_t)c]/W)*(xcs[(size_t)c][(size_t)p2]-xb[p2])*(xcs[(size_t)c][(size_t)q2]-xb[q2]);
                                for(int p2=0;p2<3;p2++)for(int q2=0;q2<3;q2++)
                                {
                                    double v=0;
                                    for(size_t k=0;k<na;k++)for(size_t l=0;l<na;l++)v+=Qpa[(size_t)p2*na+k]*Qai[k*na+l]*Qpa[(size_t)q2*na+l];
                                    bie_cov[p2*3+q2]=(*Pa)[(size_t)p2*n+(size_t)q2]-v+cov_b[p2*3+q2];
                                }
                            }
                            if(cand_dbg)
                            {
                                double dmax=0;
                                for(int c=1;c<K;c++)if(w[(size_t)c]/W>=0.25*settings.post)dmax=std::max(dmax,std::sqrt((xcs[(size_t)c][0]-xf[0])*(xcs[(size_t)c][0]-xf[0])+(xcs[(size_t)c][1]-xf[1])*(xcs[(size_t)c][1]-xf[1])+(xcs[(size_t)c][2]-xf[2])*(xcs[(size_t)c][2]-xf[2])));
                                const double terr=std::isfinite(debug_pos[0])?100*std::sqrt((xf[0]-debug_pos[0])*(xf[0]-debug_pos[0])+(xf[1]-debug_pos[1])*(xf[1]-debug_pos[1])+(xf[2]-debug_pos[2])*(xf[2]-debug_pos[2])):NAN;
                                fprintf(stderr,"POST %.0f na %zu ratio %.2f s0 %.1f: wrong %.2e (the best's weight %.4f, those not looked at %.2e), %zu unsure, the furthest that counts %.1f cm off, s2..: %.1f %.1f %.1f .. %.1f; coh %.3f of %d; from the given place %.1f cm\n",rover.t,na,ratio,sK[0],pf,1/W,tail/W,unsure.size(),dmax*100,sK[1],sK[2],sK[3],sK[(size_t)K-1],coh,coh_n,terr);
                            }
                            const bool post_fit=want_post&&((settings.post_coh<=0)||(std::isfinite(coh)&&(coh>=settings.post_coh)));
                            if((pf<=post_lim)&&post_fit&&!unsure.empty()&&((int)(na-unsure.size())>=std::max(settings.min_fix,post_n_now))&&((double)(na-unsure.size())>=settings.post_share*(double)n_phase))
                            {
                                //(the rest tried again, this epoch)
                                for(auto it=unsure.rbegin();it!=unsure.rend();++it)dd.erase(dd.begin()+(long)*it);
                                res.ratio=std::max(res.ratio,ratio);
                                continue;
                            }
                            post_ok=(pf<=post_lim)&&unsure.empty()&&post_fit;
                            post_pf=pf;
                        }
                    }
                    bool coh_ok=(try_coh||rival_ok)&&std::isfinite(coh)&&(coh>=settings.coherent)&&(coh_n>=coh_need)&&((int)na>=coh_need);
                    //(coherent_few: with too few phases for that (a base with one
                    //band: 10 or so), at the ratio test's ratio where they're
                    //more coherent still and nearly all of them are in the set)
                    if(!coh_ok&&!long_on&&(settings.coherent_few>0)&&(coh_n<coh_need)&&(ratio>=std::max(settings.ratio,settings.coherent_few_ratio))&&std::isfinite(coh)&&(coh>=settings.coherent_few)
                       &&(coh_n>=settings.coherent_few_n)&&((int)na>=std::max(settings.coherent_few_n,coh_n-2)))coh_ok=true;
                    if(cand_dbg)
                    {
                        double l2,o2,h2;
                        ecef_to_lla(xf[0],xf[1],xf[2],l2,o2,h2);
                        std::sort(coh_f.begin(),coh_f.end());
                        int i10=0,i15=0,i25=0;
                        for(double f:coh_f){i10+=f<=0.10;i15+=f<=0.15;i25+=f<=0.25;}
                        double trim=0;
                        const size_t keep=coh_f.size()-coh_f.size()/5;
                        for(size_t q=0;q<keep;q++)trim+=std::cos(2*M_PI*coh_f[q]);
                        if(std::isfinite(debug_pos[0]))
                        {
                            //(looking into it: the coherence at a given place, GNSS_LC29H_POS)
                            int n3=0;
                            const double c3=coh_at(debug_pos,n3,nullptr);
                            fprintf(stderr,"CANDPOS %.0f na %zu: at the given place %.3f / %.3f; at the candidate's %.3f / %.3f, %.1f cm from it\n",rover.t,na,c3,coh_res,coh_plain,coh_r,
                                    100*std::sqrt((xf[0]-debug_pos[0])*(xf[0]-debug_pos[0])+(xf[1]-debug_pos[1])*(xf[1]-debug_pos[1])+(xf[2]-debug_pos[2])*(xf[2]-debug_pos[2])));
                        }
                        fprintf(stderr,"CAND %.0f na %zu ratio %.2f need %.1f coh %.3f of %d at %.9f %.9f %.3f in10 %d in15 %d in25 %d trim %.3f med %.3f res %.3f\n",rover.t,na,ratio,need,coh_plain,coh_n,l2,o2,h2,i10,i15,i25,keep?trim/keep:0.0,coh_f.empty()?0.0:coh_f[coh_f.size()/2],coh_r);
                    }
                    bool good=(((ratio>=need)||ps_ok)&&near_ok)||coh_ok||post_ok;
                    //(coherent_veto: not by the ratio alone where the phases
                    //there say no)
                    //(and a set of under half the phases there are, what's left
                    //when the low ones have gone, only where they're coherent
                    //as a coherent fix's are)
                    const double veto_small=(settings.coherent_veto_small>0)?settings.coherent_veto_small:((settings.coherent_veto>0)?settings.coherent:0.0);
                    if(good&&!coh_ok&&std::isfinite(coh)&&(((settings.coherent_veto>0)&&(((coh_n>=12)&&(coh<settings.coherent_veto))||((coh_n>=5)&&(coh_n<12)&&(coh<std::max(settings.coherent_veto,settings.coherent_veto_few)))))
                                                          ||((coh_n>=12)&&(2*(int)na<coh_n)&&(coh<veto_small))))
                    {
                        good=false;
                        veto_refused=true;
                        if(cand_dbg)fprintf(stderr,"VETO %.0f na %zu ratio %.2f coh %.3f of %d\n",rover.t,na,ratio,coh,coh_n);
                    }
                    //(the ratio test alone, from a set too small for its
                    //phases to check the place: the float's own covariance
                    //must make the integers near-certain)
                    if(good&&!coh_ok&&!post_ok&&(settings.ratio_success_min>0)&&((int)na<settings.coherent_n))
                    {
                        const double ls=lambda_success((int)na,Qa);
                        if(!(ls>=settings.ratio_success_min))
                        {
                            good=false;
                            if(cand_dbg)fprintf(stderr,"RATIOWEAK %.0f na %zu ratio %.2f ls %.4f (need %.4f): refused\n",rover.t,na,ratio,ls,settings.ratio_success_min);
                        }
                    }
                    //(first_share_min: until held, not from a small set; with fewer than
                    //first_share_more_n phases, not from half of them either)
                    bool share_low=false;
                    if(good&&!ext&&(settings.first_share_min>0)&&!holding()&&(((double)na<settings.first_share_min*share_m)||((share_m<settings.first_share_more_n)&&(2*(int)na<=share_m))))
                    {
                        good=false;
                        share_low=true;
                        if(cand_dbg)fprintf(stderr,"SHARE %.0f na %zu of %d ratio %.2f\n",rover.t,na,share_m,ratio);
                    }
                    //(first_min_na: until held, a first fix needs this many DDs
                    //at least, whatever the share; a hold's own set may be
                    //smaller. Night 5-6 December: the SDR's one true
                    //wrong-integer first fix was 6-7 DDs; this tests a floor)
                    bool first_small=false;
                    if(good&&!ext&&(settings.first_min_na>0)&&!holding()&&((int)na<settings.first_min_na))
                    {
                        good=false;
                        first_small=true;
                        if(cand_dbg)fprintf(stderr,"FIRSTMIN %.0f na %zu of %d (min %d) ratio %.2f\n",rover.t,na,share_m,settings.first_min_na,ratio);
                    }
                    //(long_iono_k, the far model on: each DD's ionosphere as the
                    //candidate's integers put it (xcd: the float conditioned on
                    //them), against the model's own prior for it, the two
                    //satellites' ion_all; the worst pair past long_iono_k sigma
                    //is left out, both bands' DDs of it, and the rest tried
                    //again. The place can't see such a pair: (3,4) on L1/L5 is
                    //6 mm away there, 0.565 m away in the ionosphere.
                    //GNSS_RTK_IONOCHK: every candidate taken so far, its worst)
                    static const bool ion_dbg=getenv("GNSS_RTK_IONOCHK")!=nullptr;
                    if(good&&coh_atm&&((settings.long_iono_k>0)||ion_dbg))
                    {
                        double zw=0,iw=0,sw=0;
                        long kw=-1;
                        for(size_t k=0;k<na;k++)
                        {
                            const One &o=all[(size_t)dd[k].first],&r=all[(size_t)dd[k].second];
                            auto io=ion.find(rtk_real(o.sat)),ir=ion.find(rtk_real(r.sat));
                            if((io==ion.end())||(ir==ion.end()))continue;
                            const double sd=std::sqrt(o.ion_all*o.ion_all+r.ion_all*r.ion_all);
                            if(!(sd>0))continue;
                            const double di=xcd[(size_t)io->second.i]-xcd[(size_t)ir->second.i];
                            const double z=std::abs(di)/sd;
                            if(z>zw)
                            {
                                zw=z;
                                iw=di;
                                sw=sd;
                                kw=(long)k;
                            }
                        }
                        const bool out=(settings.long_iono_k>0)&&(kw>=0)&&(zw>settings.long_iono_k);
                        if(ion_dbg&&(kw>=0))fprintf(stderr,"IONOCHK %.0f na %zu ratio %.2f held %d: worst %s/%s ionosphere %+.3f m sigma %.3f m z %.1f%s\n",rover.t,na,ratio,holding()?1:0,
                                                    all[(size_t)dd[(size_t)kw].first].sat.str().c_str(),all[(size_t)dd[(size_t)kw].second].sat.str().c_str(),iw,sw,zw,out?": left out":"");
                        if(out)
                        {
                            const SatId wa=rtk_real(all[(size_t)dd[(size_t)kw].first].sat),wk=rtk_real(all[(size_t)dd[(size_t)kw].second].sat);
                            long long m=0;
                            for(size_t k=0;k<dd.size();)
                            {
                                const SatId qa=rtk_real(all[(size_t)dd[k].first].sat),qk=rtk_real(all[(size_t)dd[k].second].sat);
                                if(((qa==wa)&&(qk==wk))||((qa==wk)&&(qk==wa)))
                                {
                                    dd.erase(dd.begin()+(long)k);
                                    m++;
                                }
                                else k++;
                            }
                            long_iono_drops+=m;
                            long_iono_sets++;
                            //(display only: this set wasn't taken)
                            if(ratio>cand_ratio){cand_ratio=ratio;cand_na=(int)na;cand_of=share_m;cand_coh=coh;cand_why=RtkCandOther;}
                            res.ratio=std::max(res.ratio,ratio);
                            continue;
                        }
                    }
                    const bool good_before=good;
                    std::vector<size_t> offenders;
                    double off_c=0;//(drop_held_offender: the last one's, cycles)
                    //(creep_h: where these phases alone, with these integers,
                    //put the antenna this epoch, from xf: least squares)
                    double cN[9]={0,0,0,0,0,0,0,0,0},cb[3]={0,0,0};
                    for(size_t k=0;k<na;k++)
                    {
                        const One &o=all[(size_t)dd[k].first],&r=all[(size_t)dd[k].second];
                        double e1[3],e2[3],c1,p1,c2,p2;
                        sd_of(o,xf,e1,c1,p1);
                        sd_of(r,xf,e2,c2,p2);
                        //(the reference's SD ambiguity as the float has it: only
                        //the DD's integer matters)
                        //(long_km: less the candidate's own atmosphere)
                        const double v=(p1-p2)-(o.lambda*((*xa)[(size_t)amb[r.sat].i]+F[k*2])-r.lambda*(*xa)[(size_t)amb[r.sat].i])-(coh_atm?atm_of(o,r):0.0);
                        {
                            auto mapf=[](double el){return 1/std::sin(std::max(5.0,el)*M_PI/180);};
                            const double hx[3]={-e1[0]+e2[0],-e1[1]+e2[1],-e1[2]+e2[2]};
                            const double vt=coh_atm?v:v-(mapf(o.el)-mapf(r.el))*(*xa)[3];
                            for(int a2=0;a2<3;a2++)
                            {
                                cb[a2]+=hx[a2]*vt;
                                for(int b2=0;b2<3;b2++)cN[a2*3+b2]+=hx[a2]*hx[b2];
                            }
                        }
                        if(std::abs(v)/o.lambda>misfit)
                        {
                            misfit=std::abs(v)/o.lambda;
                            misfit_k=(long)k;
                        }
                        //(at most fix_res_max of a cycle whatever the sigma: a low
                        //satellite's 4 sigma let a DD half a cycle out through)
                        if(std::abs(v)>std::min(4*std::sqrt(o.var_p_all+r.var_p_all)+0.01,settings.fix_res_max*o.lambda))
                        {
                            if(cand_dbg&&good_before)fprintf(stderr,"RES %.0f na %zu ratio %.2f: %s%s %.2f cycles (limit %.2f)\n",rover.t,na,ratio,o.sat.str().c_str(),(o.lambda>0.2)?"/5":"",v/o.lambda,std::min(4*std::sqrt(o.var_p_all+r.var_p_all)+0.01,settings.fix_res_max*o.lambda)/o.lambda);
                            good=false;
                            offenders.push_back(k);
                            off_c=std::abs(v)/o.lambda;
                        }
                    }
                    //(drop_held_offender: while held, a set that passes but for
                    //one held DD, min_fix held ones left without it: it's left
                    //out and started again, the rest tried now. Two held ones
                    //failing: none this epoch. Unheld ones failing too: they
                    //go from the end first, as before)
                    if(good_before&&!good&&!ext&&(settings.drop_held_offender>0)&&holding()&&!held_drop_done)
                    {
                        int nh=0;
                        for(size_t q:offenders)nh+=is_held(dd[q]);
                        if(nh>1)held_drop_done=true;
                        else if((nh==1)&&(offenders.size()==1)&&!(tw<held_drop_pause))
                        {
                            const size_t w=offenders[0];
                            const SatId ws=all[(size_t)dd[w].first].sat;
                            int left=0;
                            for(size_t k=0;k<na;k++)left+=(k!=w)&&is_held(dd[k]);
                            if(left<settings.min_fix)
                            {
                                if(cand_dbg)fprintf(stderr,"HELDOUT %.0f na %zu ratio %.2f: %s, %d held left: not\n",rover.t,na,ratio,ws.str().c_str(),left);
                            }
                            //(a second one within 30 s: none for 60 s, Float as before)
                            else if(std::isfinite(held_drop_t)&&(tw-held_drop_t<=30)&&(ws!=held_drop_sat))
                            {
                                held_drop_pause=tw+60;
                                if(cand_dbg)fprintf(stderr,"HELDOUT %.0f na %zu ratio %.2f: %s after %s %.0f s before: none for 60 s\n",rover.t,na,ratio,ws.str().c_str(),held_drop_sat.str().c_str(),tw-held_drop_t);
                            }
                            else
                            {
                                //(its second within 60 s: out of the sets 60 s, not
                                //held again and again half a cycle out)
                                auto hl=held_drop_last.find(ws);
                                const bool again=(hl!=held_drop_last.end())&&(tw-hl->second<=60);
                                if(again)held_out[ws]=tw+60;
                                held_drop_last[ws]=tw;
                                if(cand_dbg)fprintf(stderr,"HELDOUT %.0f na %zu ratio %.2f: %s %.2f cycles, left out and started again%s\n",rover.t,na,ratio,ws.str().c_str(),off_c,again?", out of the sets 60 s":"");
                                dd.erase(dd.begin()+(long)w);
                                amb[ws].rover_arc=-3;
                                held_drop_sat=ws;
                                held_drop_t=tw;
                                held_drop_done=true;
                                held_dropped++;
                                //(display only: a residual failed this set)
                                if(ratio>cand_ratio){cand_ratio=ratio;cand_na=(int)na;cand_of=share_m;cand_coh=coh;cand_why=RtkCandResiduals;}
                                res.ratio=std::max(res.ratio,ratio);
                                continue;
                            }
                        }
                    }
                    //(drop_offender: a set that passes but for one or two of its
                    //phases' residuals: tried again without them, now)
                    if(good_before&&!good&&(settings.drop_offender>0)&&((int)offenders.size()<=settings.drop_offender)&&((int)(na-offenders.size())>=settings.min_fix))
                    {
                        for(size_t q=offenders.size();q-->0;)dd.erase(dd.begin()+(long)offenders[q]);
                        offenders_dropped++;
                        //(display only: a residual failed this set)
                        if(ratio>cand_ratio){cand_ratio=ratio;cand_na=(int)na;cand_of=share_m;cand_coh=coh;cand_why=RtkCandResiduals;}
                        res.ratio=std::max(res.ratio,ratio);
                        continue;
                    }
                    if(cand_dbg&&((ratio>=need)||ps_ok||coh_ok||post_ok))fprintf(stderr,"PASS %.0f na %zu ratio %.2f coh %.3f%s: %s\n",rover.t,na,ratio,coh,(post_ok&&!coh_ok&&!((ratio>=need)&&near_ok))?" (by the weights)":"",good?"good":(good_before?"residuals":(share_low?"share":(first_small?"first min":"veto"))));
                    //(display only: the best-ratio candidate so far, and why it
                    //didn't fix: none (it may yet, or be held back), a share
                    //floor, the coherence veto, a residual, the ratio)
                    if(ratio>cand_ratio)
                    {
                        cand_ratio=ratio;
                        cand_na=(int)na;
                        cand_of=share_m;
                        cand_coh=coh;
                        cand_this_best=true;
                        cand_why=good?RtkCandNone
                                     :(!good_before?(veto_refused?RtkCandCoherence:(share_low?RtkCandShare:(ratio<need?RtkCandRatio:RtkCandOther)))
                                                   :RtkCandResiduals);
                    }
                    //(creep_h: kinematic, still, its fixes held: the filter
                    //holds the antenna where it was (still_q), and the phases,
                    //their integers known, say each second where it is. Past
                    //creep_h across or creep_v in height from the filter's,
                    //creep_n epochs running and all the same way: it has crept,
                    //slower than the moves' checks see (under 4 cm in 10 s), and
                    //the filter's place is put there. A still antenna's stays
                    //as smooth as the filter makes it)
                    if(good&&(settings.creep_h>0)&&settings.kinematic&&still()&&holding()&&(na>=8)&&!(creep_t==tw))
                    {
                        std::vector<double> X;
                        if(solve(std::vector<double>(cN,cN+9),3,std::vector<double>(cb,cb+3),1,X))
                        {
                            double l1,o1,h1,ce,cn,cu;
                            ecef_to_lla(xf[0],xf[1],xf[2],l1,o1,h1);
                            ecef_to_enu(xf[0]+X[0],xf[1]+X[1],xf[2]+X[2],l1,o1,h1,ce,cn,cu);
                            if(!(std::isfinite(creep_t)&&(tw-creep_t<=1.5)))creep_hist.clear();
                            creep_t=tw;
                            if((std::hypot(ce,cn)>settings.creep_h)||(std::abs(cu)>settings.creep_v))creep_hist.push_back({X[0],X[1],X[2]});
                            else creep_hist.clear();
                            if((int)creep_hist.size()>=settings.creep_n)
                            {
                                bool same=true;
                                const std::array<double,3> &l=creep_hist.back();
                                const double ll=std::sqrt(l[0]*l[0]+l[1]*l[1]+l[2]*l[2]);
                                for(const auto &c:creep_hist)
                                {
                                    const double lc=std::sqrt(c[0]*c[0]+c[1]*c[1]+c[2]*c[2]);
                                    if(c[0]*l[0]+c[1]*l[1]+c[2]*l[2]<0.7*lc*ll)same=false;
                                }
                                if(same&&(ll<0.3))
                                {
                                    const size_t n=x.size();
                                    for(int j=0;j<3;j++)
                                    {
                                        x[(size_t)j]+=l[(size_t)j];
                                        xr[j]+=l[(size_t)j];
                                        xf[j]+=l[(size_t)j];
                                        step_taken[j]+=l[(size_t)j];
                                        P[(size_t)j*n+(size_t)j]+=0.005*0.005;
                                    }
                                    creeps++;
                                    fixes.clear();
                                    others.clear();
                                    if(getenv("GNSS_RTK_STILLDBG"))fprintf(stderr,"CREEP %.0f: %.3f east %.3f north %.3f up\n",rover.t,ce,cn,cu);
                                }
                                creep_hist.clear();
                            }
                        }
                    }
                    if(!good)rejected++;
                    //(first_share_min: nor a smaller set this epoch)
                    if(share_low)
                    {
                        res.ratio=std::max(res.ratio,ratio);
                        break;
                    }
                    //(static, and kinematic while it's still: the first ones need
                    //a bigger ratio, then each must be with the others)
                    if(good&&(!settings.kinematic||still()))
                    {
                        const bool have=(int)fixes.size()>=settings.cluster_n;
                        if(!have&&(ratio<(share_tier?std::min(settings.first_ratio,share_r):settings.first_ratio))&&!ps_ok&&!coh_ok&&!post_ok)good=false;
                        else if(have)
                        {
                            std::vector<double> c[3];
                            for(const auto &f:fixes)for(int j=0;j<3;j++)c[j].push_back(f[j]);
                            double m[3];
                            for(int j=0;j<3;j++)
                            {
                                std::nth_element(c[j].begin(),c[j].begin()+c[j].size()/2,c[j].end());
                                m[j]=c[j][c[j].size()/2];
                            }
                            double la,lo,hh,e,nn,u;
                            ecef_to_lla(m[0],m[1],m[2],la,lo,hh);
                            ecef_to_enu(xf[0],xf[1],xf[2],la,lo,hh,e,nn,u);
                            if(((std::hypot(e,nn)>settings.cluster_h)||(std::abs(u)>settings.cluster_v))&&settings.kinematic&&holding())
                            {
                                //(kinematic, still, its fixes held: the antenna
                                //has crept, slower than the moves' checks see
                                //(under 4 cm in 10 s). The held integers are
                                //what say it's the same solution: the others
                                //start again from here. Until 4 December it was
                                //turned down as a static antenna's would be, and
                                //a slide of 10 cm in a minute went float while
                                //its position stayed right)
                                fixes.clear();
                                others.clear();
                                crept++;
                            }
                            else if((std::hypot(e,nn)>settings.cluster_h)||(std::abs(u)>settings.cluster_v))
                            {
                                good=false;
                                //(display only: apart from the fixes so far)
                                if(cand_this_best)cand_why=RtkCandOther;
                                away++;
                                //(a long run that agrees with itself and not
                                //with them: they were wrong)
                                if(!others.empty())
                                {
                                    double e2,n2,u2,l2,o2,h2;
                                    ecef_to_lla(others.back()[0],others.back()[1],others.back()[2],l2,o2,h2);
                                    ecef_to_enu(xf[0],xf[1],xf[2],l2,o2,h2,e2,n2,u2);
                                    if((std::hypot(e2,n2)>settings.cluster_h)||(std::abs(u2)>settings.cluster_v))others.clear();
                                }
                                //(once an epoch: the partial fixes' tries in
                                //one epoch counted each, and cluster_reset was
                                //reached in a few epochs)
                                if(!(others_t==tw))others.push_back({xf[0],xf[1],xf[2]});
                                others_t=tw;
                                if((int)others.size()>=settings.cluster_reset)
                                {
                                    fixes=others;
                                    others.clear();
                                    restarts++;
                                    good=true;
                                }
                            }
                            else others.clear();
                        }
                    }
                    //(first_confirm: until fixes are held, and static's agree, a
                    //fix only once its integers have come out first_confirm
                    //epochs in a row, every DD of them in common the same)
                    if(good&&(settings.first_confirm>1)&&!holding()&&((settings.kinematic&&!still())||((int)fixes.size()<settings.cluster_n)))
                    {
                        std::map<std::pair<SatId,SatId>,double> now;
                        for(size_t k=0;k<na;k++)now[{all[(size_t)dd[k].first].sat,all[(size_t)dd[k].second].sat}]=F[k*2];
                        int common=0;
                        bool same=true;
                        for(const auto &kv:now)
                        {
                            auto it=confirm_ints.find(kv.first);
                            if(it==confirm_ints.end())continue;
                            common++;
                            same=same&&(it->second==kv.second);
                        }
                        if(cand_dbg)fprintf(stderr,"CONF %.0f na %zu: same %d common %d last epoch %d, was %d\n",rover.t,na,(int)same,common,(int)(confirm_t==last_confirm_epoch),confirm_n);
                        //(confirm_gap: epochs with none passing between them allowed)
                        const bool recent=(confirm_t==last_confirm_epoch)||((settings.confirm_gap>0)&&std::isfinite(confirm_t)&&(tw-confirm_t<=settings.confirm_gap+1.5)&&(tw>confirm_t));
                        confirm_n=(same&&(common>=settings.min_fix)&&recent)?confirm_n+1:1;
                        confirm_ints=now;
                        confirm_t=tw;
                        const bool only_post=post_ok&&!coh_ok&&!(((ratio>=need)||ps_ok)&&near_ok);
                        //(post_sum: what this epoch brings, on what those before it did)
                        const double brings=(post_ok&&std::isfinite(post_pf))?std::min(settings.post_cap,-std::log10(std::max(1e-300,post_pf))):0.0;
                        post_acc=(confirm_n>1)?post_acc+brings:brings;
                        if(only_post&&(settings.post_sum>0))
                        {
                            if(cand_dbg)fprintf(stderr,"SUM %.0f na %zu: this epoch %.1f, so far %.1f of %.1f\n",rover.t,na,brings,post_acc,settings.post_sum);
                            if(post_acc<settings.post_sum)
                            {
                                ext_pending=ext;
                                unconfirmed++;
                                //(display only: it passed, but not confirmed yet)
                                if(cand_this_best)cand_why=RtkCandConfirm;
                                res.ratio=std::max(res.ratio,ratio);
                                break;
                            }
                        }
                        else
                        {
                            int confirm_need=((only_post&&(settings.post_confirm>0))?settings.post_confirm:settings.first_confirm);
                            if((settings.first_confirm_small>0)&&few_set((int)na,settings.first_confirm_n))confirm_need=settings.first_confirm_small;
                            if(confirm_n<confirm_need)
                            {
                                ext_pending=ext;
                                //(not yet: and not a smaller set this epoch either)
                                unconfirmed++;
                                //(display only: it passed, but not confirmed yet)
                                if(cand_this_best)cand_why=RtkCandConfirm;
                                res.ratio=std::max(res.ratio,ratio);
                                break;
                            }
                        }
                    }
                    if(good)
                    {
                        if(!settings.kinematic||still())
                        {
                            fixes.push_back({xf[0],xf[1],xf[2]});
                            if(fixes.size()>3600)fixes.erase(fixes.begin());
                        }
                        res.mode=RtkResult::Fixed;
                        res.ratio=ratio;
                        res.n_fixed=(int)na;
                        if(coh_ok&&!((ratio>=need)&&near_ok))
                        {
                            res.coherence=coh;
                            res.coherence_n=coh_n;
                        }
                        res.by_post=post_ok&&!coh_ok&&!(((ratio>=need)||ps_ok)&&near_ok);
                        if(res.by_post)res.post_fail=post_pf;
                        for(size_t k=0;k<na;k++)fix_ints[{all[(size_t)dd[k].first].sat,all[(size_t)dd[k].second].sat}]=F[k*2];
                        //(rejoin_n: those fixed sooner, an arc each; for looking
                        //into it, the young ones' integers, whichever way)
                        if(rj_dbg&&settings.hold)for(size_t k=0;k<na;k++)if(tw-amb[all[(size_t)dd[k].first].sat].start_t<settings.min_lock_s+5)
                            fprintf(stderr,"FIXINT %.0f %s/%s %+.0f started %.0f\n",rover.t,all[(size_t)dd[k].first].sat.str().c_str(),all[(size_t)dd[k].second].sat.str().c_str(),F[k*2],rover.t-(tw-amb[all[(size_t)dd[k].first].sat].start_t));
                        if(!ext)for(size_t k=0;k<na;k++)if(rj.count(dd[k].first))
                        {
                            Rejoin &q=rejoin[all[(size_t)dd[k].first].sat];
                            q.fixes++;
                            if(q.joined)continue;
                            q.joined=true;
                            rejoins++;
                            if(rj_dbg)fprintf(stderr,"REJOINED %.0f %s/%s %+.0f at %.0f s\n",rover.t,all[(size_t)dd[k].first].sat.str().c_str(),all[(size_t)dd[k].second].sat.str().c_str(),F[k*2],tw-amb[all[(size_t)dd[k].first].sat].start_t);
                        }
                        for(int p=0;p<3;p++)res.x[p]=xf[p];
                        for(int p=0;p<3;p++)for(int q=0;q<3;q++)
                        {
                            double v=0;
                            for(size_t k=0;k<na;k++)for(size_t l=0;l<na;l++)v+=Qpa[(size_t)p*na+k]*Qai[k*na+l]*Qpa[(size_t)q*na+l];
                            pcov[p*3+q]-=v;
                        }
                        //(held: after hold_after in a row, the integers go back
                        //into the float filter; a one-band base's sets and a
                        //set under hold_after_n after hold_after_small)
                        fixed_run++;
                        const int hold_after=hold_after_for((int)na);
                        if(settings.hold&&(!settings.kinematic||settings.kinematic_hold)&&(fixed_run>=hold_after))
                        {
                            if(std::isfinite(debug_wrong_hold[0]))
                            {
                                const double xw[3]={xf[0]+debug_wrong_hold[0],xf[1]+debug_wrong_hold[1],xf[2]+debug_wrong_hold[2]};
                                for(size_t k=0;k<na;k++)
                                {
                                    const One &o=all[(size_t)dd[k].first],&r=all[(size_t)dd[k].second];
                                    double e[3],c1,p1,c2,p2,c1w,p1w,c2w,p2w;
                                    sd_of(o,xf,e,c1,p1);
                                    sd_of(r,xf,e,c2,p2);
                                    sd_of(o,xw,e,c1w,p1w);
                                    sd_of(r,xw,e,c2w,p2w);
                                    F[k*2]+=std::round(((p1w-p2w)-(p1-p2))/o.lambda);
                                }
                                debug_wrong_hold[0]=NAN;
                            }
                            //(rejoin_n: one joining sooner held only once
                            //rejoin_hold_n fixes have had it; fixed till then)
                            auto not_yet=[&](size_t k)->bool
                            {
                                if(ext)return false;
                                const auto it=rj.find(dd[k].first);
                                return (it!=rj.end())&&std::isfinite(it->second)&&(rejoin[all[(size_t)dd[k].first].sat].fixes<settings.rejoin_hold_n);
                            };
                            std::vector<Row> hr;
                            for(size_t k=0;k<na;k++)
                            {
                                if(not_yet(k))continue;
                                Row r;
                                r.i=dd[k].first;
                                r.k=dd[k].second;
                                r.phase=true;
                                r.h.assign(n,0.0);
                                const int ia=amb[all[(size_t)r.i].sat].i,ik=amb[all[(size_t)r.k].sat].i;
                                r.h[(size_t)ia]=1;
                                r.h[(size_t)ik]=-1;
                                r.v=F[k*2]-(x[(size_t)ia]-x[(size_t)ik]);
                                hr.push_back(r);
                            }
                            const size_t nh=hr.size();
                            std::vector<double> R(nh*nh,0.0);
                            for(size_t k=0;k<nh;k++)R[k*nh+k]=0.001*0.001;
                            //(the update checked, as hold_at's is: one whose
                            //innovations' covariance wasn't positive definite
                            //changed nothing, and taking the fix as held then
                            //(constrained, held) would have lowered the next
                            //ratio needed for integers the filter hasn't got.
                            //The fix stands, unheld; the next epoch tries again)
                            if(!ekf(hr,R))
                            {
                                hold_fails++;
                                break;
                            }
                            constrained=true;
                            //(those held, this hold's: kinematic's later fixes need its
                            //lower ratio while min_fix of them are; a slip, or a satellite
                            //gone, takes its out)
                            //(the old hold's doubts aren't this one's: but only
                            //if it is another one. Until 4 December they went
                            //every epoch it was held again with the same integers,
                            //so the shadow's fixes against a wrong hold never
                            //came to check_n and it was never dropped: an RSP1A,
                            //live, fixed 2.5 m south on its first minute's
                            //metres-out codes and held there)
                            {
                                std::map<SatId,double> sd;
                                for(const auto &h:held)
                                {
                                    sd[h.first.first]=h.second;
                                    sd[h.first.second]=0;
                                }
                                int common=0,differ=0;
                                for(size_t k=0;k<na;k++)
                                {
                                    const auto ia=sd.find(all[(size_t)dd[k].first].sat),ik=sd.find(all[(size_t)dd[k].second].sat);
                                    if((ia==sd.end())||(ik==sd.end()))continue;
                                    common++;
                                    differ+=std::abs((ia->second-ik->second)-F[k*2])>0.5;
                                }
                                if(differ||!common)doubt_n=0;
                                //(check_float_n's: a hold from none only; another
                                //one's integers each epoch's check sees)
                                if(!common)
                                {
                                    float_doubt_n=0;
                                    rejoin_bad_t.clear();
                                }
                            }
                            held.clear();
                            for(size_t k=0;k<na;k++)if(!not_yet(k))held[{all[(size_t)dd[k].first].sat,all[(size_t)dd[k].second].sat}]=F[k*2];
                            count_held();
                            share_since=NAN;//(share_hi: first fixes only)
                        }
                        break;
                    }
                }
                res.ratio=std::max(res.ratio,ratio);
                if(getenv("GNSS_RTK_DIFFDBG")&&(F.size()==na*2))
                {
                    fprintf(stderr,"DIFF %.0f na %zu ratio %.2f s0 %.1f s1 %.1f:",rover.t,na,ratio,s[0],s[1]);
                    for(size_t k=0;k<na;k++)if(F[k*2]!=F[k*2+1])fprintf(stderr," %s%s(el %.0f, float %+.2f sd %.2f, %+.0f)",all[(size_t)dd[k].first].sat.str().c_str(),(all[(size_t)dd[k].first].lambda>0.2)?"/5":"",all[(size_t)dd[k].first].el,a[k]-F[k*2],std::sqrt(Qa[k*na+k]),F[k*2+1]-F[k*2]);
                    fprintf(stderr,"\n");
                }
                //(what's left out next: those the two best differ in, else the last)
                bool dropped=false;
                //(drop_outlier: the one that's out, by its share of the best's
                //distance from the float)
                //(with post: only in its try, and only while the set left can still
                //pass it: the other rules' sets are as they were, the lowest left out)
                const bool outlier_try=(settings.post>0)?(ext&&((int)na-1>=std::max(settings.min_fix,post_n_now))&&((double)(na-1)>=settings.post_share*(double)n_phase)):true;
                if((settings.drop_outlier>0)&&outlier_try&&(outliers_dropped<settings.drop_outlier_n)&&((int)na-1>=settings.min_fix)&&(s[0]>(double)na+3*std::sqrt(2.0*(double)na)))
                {
                    std::vector<double> Qi;
                    if(spd_inverse(Qa,(int)na,Qi))
                    {
                        double wmax=0;
                        long kmax=-1;
                        for(size_t k=0;k<na;k++)
                        {
                            double u=0;
                            for(size_t l=0;l<na;l++)u+=Qi[k*na+l]*(a[l]-F[l*2]);
                            const double w=std::abs(u)/std::sqrt(std::max(1e-12,Qi[k*na+k]));
                            if(w>wmax)
                            {
                                wmax=w;
                                kmax=(long)k;
                            }
                        }
                        if(getenv("GNSS_RTK_CANDDBG")&&(kmax>=0))fprintf(stderr,"OUTLIER %.0f na %zu s0 %.1f: %s%s w %.1f%s\n",rover.t,na,s[0],all[(size_t)dd[(size_t)kmax].first].sat.str().c_str(),(all[(size_t)dd[(size_t)kmax].first].lambda>0.2)?"/5":"",wmax,(wmax>=settings.drop_outlier)?": left out":"");
                        if((kmax>=0)&&(wmax>=settings.drop_outlier))
                        {
                            dd.erase(dd.begin()+kmax);
                            dropped=true;
                            outliers_dropped++;
                        }
                    }
                }
                if(!dropped&&(settings.drop_differing>0)&&(F.size()==na*2))
                {
                    std::vector<size_t> diff;
                    for(size_t k=0;k<na;k++)if(F[k*2]!=F[k*2+1])diff.push_back(k);
                    if(!diff.empty()&&((int)diff.size()<=settings.drop_differing)&&((int)(na-diff.size())>=settings.min_fix))
                    {
                        for(size_t q=diff.size();q-->0;)dd.erase(dd.begin()+(long)diff[q]);
                        dropped=true;
                    }
                }
                if(getenv("GNSS_RTK_CANDDBG")&&(settings.drop_misfit>0))fprintf(stderr,"MISFIT %.0f na %zu ratio %.2f s0 %.1f (near %.1f): worst %.2f cycles, %s\n",rover.t,na,ratio,s[0],settings.near_float*na,misfit,(misfit_k>=0)?all[(size_t)dd[(size_t)misfit_k].first].sat.str().c_str():"-");
                if(!dropped&&(settings.drop_misfit>0)&&(misfit_k>=0)&&(misfit>settings.drop_misfit)&&((int)na-1>=settings.min_fix))
                {
                    dd.erase(dd.begin()+misfit_k);
                    dropped=true;
                }
                if(!dropped)dd.pop_back();
            }
        }
    }
    //(bie_apart: none fixed, nothing held in the filter: the estimate from
    //the set kept, as the weights' pass works it out. Each of LAMBDA's
    //post_k best candidates' places, weighed by its distance from the float
    //(Student's t over the set's size, post_dof), as many again as the last
    //for those not looked at; and the phases' coherence at the best's place
    //as coh_at has it (every phase double difference there, or the set's
    //with coh_trim). It reads the filter and touches nothing else)
    if(settings.bie&&settings.bie_apart&&!bie_set.dd.empty()&&(res.mode==RtkResult::Float)&&!constrained)
    {
        const size_t n=x.size(),na=bie_set.dd.size();
        const std::vector<double> &a=bie_set.a,&Qa=bie_set.Qa,&Qpa=bie_set.Qpa;
        const int K=std::max(2,settings.post_k);
        std::vector<double> Qai,FK,sK;
        if(spd_inverse(Qa,(int)na,Qai)&&lambda((int)na,K,a,Qa,FK,sK)&&((int)sK.size()>=K)&&(sK[0]>0))
        {
            const double nu=std::max(0.0,settings.post_dof);
            std::vector<double> w((size_t)K,1.0);
            double W=1;
            for(int c=1;c<K;c++)
            {
                w[(size_t)c]=std::exp(-0.5*(nu+(double)na)*std::log((nu+sK[(size_t)c])/(nu+sK[0])));
                W+=w[(size_t)c];
            }
            const double tail=K*w[(size_t)K-1];
            W+=tail;
            //(each one's place: the float's, moved to its integers)
            std::vector<std::array<double,3>> xcs((size_t)K);
            for(int c=0;c<K;c++)for(int p2=0;p2<3;p2++)
            {
                double v=0;
                for(size_t k=0;k<na;k++)
                {
                    double q=0;
                    for(size_t l=0;l<na;l++)q+=Qai[k*na+l]*(a[l]-FK[l*(size_t)K+(size_t)c]);
                    v+=Qpa[(size_t)p2*na+k]*q;
                }
                xcs[(size_t)c][(size_t)p2]=(*xa)[(size_t)p2]-v;
            }
            double xb[3],cov_b[9]={0,0,0,0,0,0,0,0,0};
            for(int p2=0;p2<3;p2++)
            {
                xb[p2]=xcs[0][(size_t)p2];
                for(int c=1;c<K;c++)xb[p2]+=w[(size_t)c]*(xcs[(size_t)c][(size_t)p2]-xcs[0][(size_t)p2])/W;
            }
            for(int c=0;c<K;c++)for(int p2=0;p2<3;p2++)for(int q2=0;q2<3;q2++)
                cov_b[p2*3+q2]+=(w[(size_t)c]/W)*(xcs[(size_t)c][(size_t)p2]-xb[p2])*(xcs[(size_t)c][(size_t)q2]-xb[q2]);
            //(the phases' coherence at the best's place)
            double coh=NAN;
            int coh_n=0;
            {
                auto map=[](double el){return 1/std::sin(std::max(5.0,el)*M_PI/180);};
                const bool trim=settings.coh_trim&&!few_set((int)na,settings.coh_trim_n);
                std::set<int> firsts;
                if(trim)for(const auto &p:bie_set.dd)firsts.insert(p.first);
                double cs=0;
                std::map<int,std::array<double,3>> grp;
                for(size_t i=0;i<all.size();i++)
                {
                    const One &a2=all[i];
                    if(!a2.phase)continue;
                    auto rf=pref.find(a2.pgroup);
                    if((rf==pref.end())||(rf->second==(int)i))continue;
                    const One &k2=all[(size_t)rf->second];
                    if(!k2.phase||(std::abs(a2.lambda-k2.lambda)>1e-9)||a2.r->young||k2.r->young)continue;
                    if(trim&&!firsts.count((int)i))continue;
                    double ea[3],ek[3],ca,pa,ck,pk;
                    sd_of(a2,xcs[0].data(),ea,ca,pa);
                    sd_of(k2,xcs[0].data(),ek,ck,pk);
                    const double cyc=((pa-pk)-(map(a2.el)-map(k2.el))*(*xa)[3])/a2.lambda;
                    cs+=std::cos(2*M_PI*cyc);
                    std::array<double,3> &g=grp[rf->second*4+((a2.lambda>0.2)?1:0)];
                    g[0]+=std::cos(2*M_PI*cyc);
                    g[1]+=std::sin(2*M_PI*cyc);
                    g[2]+=1;
                    coh_n++;
                }
                coh=coh_n?cs/coh_n:NAN;
                //(coherent_res: free of each reference's own error, as coh_at's)
                if((settings.coherent_res>0)&&std::isfinite(coh))
                {
                    double rs=0;
                    int rn=0;
                    for(const auto &g:grp)
                    {
                        rs+=std::sqrt((g.second[0]+1)*(g.second[0]+1)+g.second[1]*g.second[1]);
                        rn+=(int)g.second[2]+1;
                    }
                    if(rn)coh=std::max(coh,rs/rn-settings.coherent_res);
                }
            }
            //(bie_after: the float's age; bie_best: the best's weight. Not a
            //test of the best's distance from the float by its covariance,
            //drop_outlier's: the SDR's best candidates sit 4 to 16 of it a DD
            //away (s0 over na), right ones too, and 3 sigmas of it refused
            //all but 0.1% of the epochs)
            const bool age_ok=(settings.bie_after<=0)||(std::isfinite(float_since)&&(tw-float_since>=settings.bie_after));
            const bool best_ok=(settings.bie_best<=0)||(1/W>=settings.bie_best);
            //(the base near enough: the distance guard's, which does none of
            //this beyond its limit; until 8 December bie_km's own here)
            bie_ok=(tail/W<=settings.bie_tail)&&((settings.bie_coh<=0)||(std::isfinite(coh)&&(coh>=settings.bie_coh)))&&age_ok&&best_ok;
            bie_w=1/W;
            for(int p2=0;p2<3;p2++)bie_x[p2]=xb[p2];
            for(int p2=0;p2<3;p2++)for(int q2=0;q2<3;q2++)
            {
                double v=0;
                for(size_t k=0;k<na;k++)for(size_t l=0;l<na;l++)v+=Qpa[(size_t)p2*na+k]*Qai[k*na+l]*Qpa[(size_t)q2*na+l];
                bie_cov[p2*3+q2]=(*Pa)[(size_t)p2*n+(size_t)q2]-v+cov_b[p2*3+q2];
            }
            bie_na=na;
            if(getenv("GNSS_RTK_BIEDBG"))
            {
                //(and its move from the float by the float's covariance, as bie_gate's)
                double m=NAN;
                std::vector<double> Pp(9),Pi;
                for(int a2=0;a2<3;a2++)for(int b2=0;b2<3;b2++)Pp[(size_t)a2*3+b2]=P[(size_t)a2*n+(size_t)b2];
                if(spd_inverse(Pp,3,Pi))
                {
                    const double d[3]={xb[0]-x[0],xb[1]-x[1],xb[2]-x[2]};
                    double m2=0;
                    for(int a2=0;a2<3;a2++)for(int b2=0;b2<3;b2++)m2+=d[a2]*Pi[(size_t)a2*3+b2]*d[b2];
                    m=std::sqrt(std::max(0.0,m2));
                }
                fprintf(stderr,"BIE %.0f na %zu s0 %.1f ratio %.2f: the best's weight %.4f, those not looked at %.2e, coh %.3f of %d, %.1f sigmas from the float: %s\n",
                        rover.t,na,sK[0],sK[1]/sK[0],1/W,tail/W,coh,coh_n,m,bie_ok?"ok":"no");
            }
        }
    }
    //(bie: not fixed, and the candidates looked at have nearly all the
    //weight: the position is theirs, weighed)
    //(bie_gate: its move from the float, by the float's covariance)
    if(settings.bie&&bie_ok&&(settings.bie_gate>0)&&std::isfinite(bie_x[0]))
    {
        const size_t n=x.size();
        std::vector<double> Pp(9),Pi;
        for(int a2=0;a2<3;a2++)for(int b2=0;b2<3;b2++)Pp[(size_t)a2*3+b2]=P[(size_t)a2*n+(size_t)b2];
        if(spd_inverse(Pp,3,Pi))
        {
            const double d[3]={bie_x[0]-x[0],bie_x[1]-x[1],bie_x[2]-x[2]};
            double m2=0;
            for(int a2=0;a2<3;a2++)for(int b2=0;b2<3;b2++)m2+=d[a2]*Pi[(size_t)a2*3+b2]*d[b2];
            if(m2>settings.bie_gate*settings.bie_gate)bie_ok=false;
            if((bie_na>0)&&!bie_ok&&getenv("GNSS_RTK_BIEDBG"))fprintf(stderr,"BIEGATE %.0f: %.1f of the float's sigmas from it\n",rover.t,std::sqrt(m2));
        }
        else bie_ok=false;
    }
    if(settings.bie&&(res.mode==RtkResult::Float)&&bie_ok&&((post_na>0)||(bie_na>0))&&std::isfinite(bie_x[0]))
    {
        //(looking into it, GNSS_RTK_BIEDBG: the float's place and the one given out)
        if((bie_na>0)&&getenv("GNSS_RTK_BIEDBG"))
        {
            double fl,fo,fh,bl2,bo,bh;
            ecef_to_lla(res.x[0],res.x[1],res.x[2],fl,fo,fh);
            ecef_to_lla(bie_x[0],bie_x[1],bie_x[2],bl2,bo,bh);
            fprintf(stderr,"BIEOUT %.1f float %.9f %.9f %.4f bie %.9f %.9f %.4f w %.4f\n",rover.t,fl,fo,fh,bl2,bo,bh,bie_w);
        }
        for(int j=0;j<3;j++)res.x[j]=bie_x[j];
        for(int j=0;j<9;j++)pcov[j]=bie_cov[j];
        res.bie=true;
        res.bie_w=bie_w;
    }
    if(getenv("GNSS_RTK_CODEDBG")&&(res.mode==RtkResult::Fixed))
    {
        for(const Row &r:rows)
        {
            const One &o=all[(size_t)r.i],&k=all[(size_t)r.k];
            double e1[3],e2[3],c1,p1,c2,p2;
            sd_of(o,res.x,e1,c1,p1);
            sd_of(k,res.x,e2,c2,p2);
            if(!r.phase)fprintf(stderr,"CODE %.0f %s %d el %.0f ref %s el %.0f res %.3f sd %.3f\n",rover.t,o.sat.str().c_str(),(o.lambda>0.2)?5:1,o.el,k.sat.str().c_str(),k.el,c1-c2,std::sqrt(o.var_c+k.var_c));
        }
    }
    //(the whole-cycle search, if it's on: not while the far model is
    //(long_km), as the ionosphere puts the antenna's place's phases a tenth
    //to a fifth of a cycle off whole ones; 9 of its 27 first fixes from 40
    //km up were wrong on 7 December)
    const bool search_on=settings.search&&!long_on;
    //(what the search held still pins the position: fixed, though this
    //epoch's own set didn't pass)
    if(search_held)
    {
        count_held();
        if((!search_on&&!known_held)||!constrained||(held_now<std::max(settings.min_fix,settings.search_held_min)))search_held=false;
        else if(res.mode==RtkResult::Float)
        {
            res.mode=RtkResult::Fixed;
            res.n_fixed=held_now;
            //(a Fixed's position is the filter's, never the candidates' weighed)
            res.bie=false;
            res.bie_w=NAN;
            for(int j=0;j<3;j++)res.x[j]=x[j];
            const size_t n=x.size();
            for(int a2=0;a2<3;a2++)for(int b2=0;b2<3;b2++)pcov[a2*3+b2]=P[(size_t)a2*n+b2];
            fixed_run++;
        }
    }
    if(!search_held)known_held=false;
    //---- the whole-cycle search (RtkSettings::search), where the ratio
    //test didn't fix
    //(kinematic: its epochs are one place's. The steps taken since they were
    //kept: 2 cm of them and they're not, started again. Until the evening of
    //3 December started again whenever it wasn't still, which one noisy
    //step makes it for five epochs: on one run the first search came 228 s
    //in, static's 76)
    if(settings.kinematic)
    {
        for(int j=0;j<3;j++)search_disp[j]+=step_taken[j];
        if(std::sqrt(search_disp[0]*search_disp[0]+search_disp[1]*search_disp[1]+search_disp[2]*search_disp[2])>0.02)
        {
            search_eps.clear();
            search_bests.clear();
            search_p0[0]=NAN;
            for(int j=0;j<3;j++)search_disp[j]=0;
        }
    }
    //(east, north and up at the float, axes())
    double E[3]={0,0,0},N[3]={0,0,0},U[3]={0,0,0};
    auto axes=[&]()
    {
        double la,lo,hh;
        ecef_to_lla(x[0],x[1],x[2],la,lo,hh);
        const double sl=std::sin(la*M_PI/180),cl=std::cos(la*M_PI/180),so=std::sin(lo*M_PI/180),co=std::cos(lo*M_PI/180);
        E[0]=-so;
        E[1]=co;
        E[2]=0;
        N[0]=-sl*co;
        N[1]=-sl*so;
        N[2]=cl;
        U[0]=cl*co;
        U[1]=cl*so;
        U[2]=sl;
    };
    auto map=[](double el){return 1/std::sin(std::max(5.0,el)*M_PI/180);};
    //(a double difference at a place: its phase less the range's and
    //the models' there (tz m of troposphere left at the zenith), cycles,
    //and its change a metre east, north, up)
    struct Dd
    {
        int i,k;
        double v,de,dn,du;
    };
    auto dds=[&](const double *p,std::vector<Dd> &out,double tz)
    {
        out.clear();
        for(size_t i=0;i<all.size();i++)
        {
            const One &a=all[i];
            if(!a.phase)continue;
            auto rf=pref.find(a.pgroup);
            if((rf==pref.end())||(rf->second==(int)i))continue;
            const One &k=all[(size_t)rf->second];
            if(!k.phase||(std::abs(a.lambda-k.lambda)>1e-9))continue;
            if(a.r->young||k.r->young)continue;
            double ea[3],ek[3],ca,pa,ck,pk;
            sd_of(a,p,ea,ca,pa);
            sd_of(k,p,ek,ck,pk);
            Dd d;
            d.i=(int)i;
            d.k=rf->second;
            d.v=((pa-pk)-(map(a.el)-map(k.el))*tz)/a.lambda;
            const double g[3]={(ea[0]-ek[0])/a.lambda,(ea[1]-ek[1])/a.lambda,(ea[2]-ek[2])/a.lambda};
            d.de=g[0]*E[0]+g[1]*E[1]+g[2]*E[2];
            d.dn=g[0]*N[0]+g[1]*N[1]+g[2]*N[2];
            d.du=g[0]*U[0]+g[1]*U[1]+g[2]*U[2];
            out.push_back(d);
        }
    };
    //(a place's integers held: the double differences there within
    //search_inlier of a whole cycle, continuous ml s or more, held at it
    //with 2 cm; max(min_fix, search_min_inliers) of them and a share of those
    //continuous (of) at least (the search's half). The search's place's, and
    //known_pos. How many held, 0 none)
    auto hold_at=[&](const double *xs,double tz,double ml,double share,int &of,double margin=NAN)->int
    {
        std::vector<Dd> now;
        dds(xs,now,tz);
        std::vector<Row> hr;
        std::vector<double> ints;
        of=0;
        const size_t n=x.size();
        for(const Dd &d:now)
        {
            const One &a=all[(size_t)d.i],&k=all[(size_t)d.k];
            if((tw-amb[a.sat].start_t<ml)||(tw-amb[k.sat].start_t<ml))continue;
            of++;
            const double F=std::round(d.v);
            if(std::abs(d.v-F)>settings.search_inlier)continue;
            Row r;
            r.i=d.i;
            r.k=d.k;
            r.phase=true;
            r.h.assign(n,0.0);
            const int ia=amb[a.sat].i,ik=amb[k.sat].i;
            r.h[(size_t)ia]=1;
            r.h[(size_t)ik]=-1;
            r.v=F-(x[(size_t)ia]-x[(size_t)ik]);
            hr.push_back(r);
            ints.push_back(F);
        }
        if(((int)hr.size()<std::max(settings.min_fix,settings.search_min_inliers))||((double)hr.size()<share*of))return 0;
        //(a small set has to stand out more: the margin this place has over
        //the next best, against the one its own size needs; and, if asked,
        //not from a set under search_min_n at all. The known place's call
        //passes no margin and is not the search)
        if(std::isfinite(margin))
        {
            const int n_fix=(int)hr.size();
            if((settings.search_min_n>0)&&(n_fix<settings.search_min_n))return 0;
            double margin_need=settings.search_margin;
            if((settings.search_margin_small>0)&&(settings.search_n_small>0)&&(n_fix<settings.search_n_small))
            {
                const double m_small=std::max(settings.search_margin,settings.search_margin_small);
                margin_need=m_small+(settings.search_margin-m_small)*(double)n_fix/(double)settings.search_n_small;
            }
            if(margin<margin_need-1e-12)return 0;
        }
        const size_t na=hr.size();
        std::vector<double> R(na*na,0.0);
        for(size_t q=0;q<na;q++)R[q*na+q]=0.02*0.02;
        if(!ekf(hr,R))return 0;
        constrained=true;
        held.clear();
        doubt_n=0;
        float_doubt_n=0;
        for(size_t q=0;q<na;q++)
        {
            const SatId sa=all[(size_t)hr[q].i].sat,sk=all[(size_t)hr[q].k].sat;
            held[{sa,sk}]=ints[q];
            fix_ints[{sa,sk}]=ints[q];
        }
        count_held();
        share_since=NAN;
        for(int j=0;j<3;j++)
        {
            res.x[j]=x[j];
            xr[j]=x[j];
        }
        for(int a2=0;a2<3;a2++)for(int b2=0;b2<3;b2++)pcov[a2*3+b2]=P[(size_t)a2*n+b2];
        res.mode=RtkResult::Fixed;
        res.n_fixed=(int)na;
        //(the epoch's BIE, given out before this hold, isn't its position now)
        res.bie=false;
        res.bie_w=NAN;
        fixes.push_back({x[0],x[1],x[2]});
        if(fixes.size()>3600)fixes.erase(fixes.begin());
        fixed_run=std::max(fixed_run+1,hold_after_for((int)na));
        search_held=true;
        return (int)na;
    };
    //---- known_pos (RtkSettings): a first fix where the antenna's known to
    //be, if its phases say so
    if(std::isfinite(settings.known_pos[0])&&!std::isfinite(first_fix_t)&&(res.mode==RtkResult::Float)&&!constrained&&n_phase&&(!settings.kinematic||still()))
    {
        known_tries++;
        axes();
        const double *kp=settings.known_pos;
        //(the troposphere's model's: the float's left at the zenith is
        //all but free until it's fixed, and moved the low ones' fractions
        //a third of a cycle in 40 s)
        std::vector<Dd> at;
        dds(kp,at,0);
        //(those continuous min_lock_s: how coherent there)
        AfTerms t;
        double cs=0;
        for(const Dd &d:at)
        {
            const One &a=all[(size_t)d.i],&k=all[(size_t)d.k];
            if((tw-amb[a.sat].start_t<settings.min_lock_s)||(tw-amb[k.sat].start_t<settings.min_lock_s))continue;
            cs+=std::cos(2*M_PI*d.v);
            if(getenv("GNSS_RTK_KNOWNDBG"))fprintf(stderr,"KNOWNDD %.0f %s-%s el %.0f age %.0f frac %+.3f d %.3f %.3f %.3f\n",rover.t,a.sat.str().c_str(),k.sat.str().c_str(),a.el,tw-amb[a.sat].start_t,d.v-std::round(d.v),d.de,d.dn,d.du);
            t.f.push_back((float)(d.v-std::floor(d.v)));
            t.de.push_back((float)d.de);
            t.dn.push_back((float)d.dn);
            t.du.push_back((float)d.du);
        }
        const int kn=(int)t.size();
        const double kc=kn?cs/kn:NAN;
        int why=0;
        double m2=NAN,pk=NAN;
        AfPeak best,next;
        if(kn>=settings.known_n)
        {
            //(the float within known_gate sigma of it)
            const size_t n=x.size();
            std::vector<double> Pp(9),Pi;
            for(int a2=0;a2<3;a2++)for(int b2=0;b2<3;b2++)Pp[(size_t)a2*3+b2]=P[(size_t)a2*n+(size_t)b2]+((a2==b2)?settings.known_sd*settings.known_sd:0.0);
            if(spd_inverse(Pp,3,Pi))
            {
                const double d[3]={kp[0]-x[0],kp[1]-x[1],kp[2]-x[2]};
                m2=0;
                for(int a2=0;a2<3;a2++)for(int b2=0;b2<3;b2++)m2+=d[a2]*Pi[(size_t)a2*3+b2]*d[b2];
            }
            //(the best place in the box about it: one a few cm off has its
            //peak that far from it. Within known_peak across, known_peak_v
            //up and down: the height's the troposphere's too, the model's
            //here)
            if(af_search(t,settings.known_box,settings.known_box,settings.search_step,2*settings.known_peak,settings.search_top,best,next))
                pk=std::sqrt((best.e*best.e+best.n*best.n)/(settings.known_peak*settings.known_peak)+best.u*best.u/(settings.known_peak_v*settings.known_peak_v));
        }
        if((kn<settings.known_n)||!(kc>=settings.known_coh))why=1;
        else if(!(m2<=settings.known_gate*settings.known_gate))why=2;
        else if(!(pk<=1))why=3;
        //(its peak ahead of all in the wide box: the best there, known_margin
        //over the best search_far from it; another as good, its margin over
        //this one, not above 0)
        double wm=NAN;
        AfPeak wb;
        if(!why&&(settings.known_wide_h>0))
        {
            AfPeak wn;
            if(af_search(t,settings.known_wide_h,settings.known_wide_v,settings.search_step,settings.search_far,settings.search_top,wb,wn))
            {
                const double de=wb.e-best.e,dn=wb.n-best.n,du=wb.u-best.u;
                wm=(std::sqrt(de*de+dn*dn+du*du)<=settings.search_far)?wb.v-wn.v:std::min(0.0,best.v-wb.v);
            }
            if(!(wm>=settings.known_margin))why=5;
        }
        known_run=why?0:known_run+1;
        if(!why&&(known_run>=settings.known_confirm))
        {
            int of=0;
            if(hold_at(kp,0,settings.min_lock_s,settings.known_share,of))
            {
                known_held=true;
                known_t=rover.t;
                known_with=shadow_with;
            }
            else why=4;
        }
        if(why)known_no[why-1]++;
        if(getenv("GNSS_RTK_KNOWNDBG"))fprintf(stderr,"KNOWN %.0f n %d coh %.3f gate %.1f peak %+.3f %+.3f %+.3f %.3f (%.3f; next %.3f) wide %+.2f %+.2f %+.2f %.3f margin %+.3f run %d%s\n",rover.t,kn,kc,std::sqrt(m2),best.e,best.n,best.u,pk,best.v,next.v,
                                                wb.e,wb.n,wb.u,wb.v,wm,known_run,
                                                why?((why==1)?": too few or not coherent":((why==2)?": the float away":((why==3)?": the peak elsewhere":((why==4)?": not held":": a place as good near")))):(known_held?": held":""));
    }
    else known_run=0;
    if(!search_on&&!known_held)
    {
        search_eps.clear();
        search_bests.clear();
        search_p0[0]=NAN;
    }
    else if(n_phase&&(!settings.kinematic||still())&&(((res.mode==RtkResult::Float)&&search_on)||search_held))
    {
        //(what it held, checked: no new hold from it meanwhile)
        const bool checking_held=search_held;
        axes();
        //(the box's centre: where the float was when the first epoch was
        //kept, moved to the float (the fractions with it) once that's
        //30 cm from it; started again past 5 m, or a minute without one)
        if(std::isfinite(search_p0[0]))
        {
            const double d[3]={x[0]-search_p0[0],x[1]-search_p0[1],x[2]-search_p0[2]};
            const double dist=std::sqrt(d[0]*d[0]+d[1]*d[1]+d[2]*d[2]);
            if((dist>5)||(!search_eps.empty()&&(tw-search_eps.back().t>60+settings.search_every)))
            {
                search_eps.clear();
                search_bests.clear();
                search_p0[0]=NAN;
            }
            else if(dist>0.3)
            {
                const double de=d[0]*E[0]+d[1]*E[1]+d[2]*E[2],dn=d[0]*N[0]+d[1]*N[1]+d[2]*N[2],du=d[0]*U[0]+d[1]*U[1]+d[2]*U[2];
                for(SearchEp &se:search_eps)for(SearchTerm &q:se.terms)
                {
                    double f=(double)q.f+q.de*de+q.dn*dn+q.du*du;
                    q.f=(float)(f-std::floor(f));
                }
                for(int j=0;j<3;j++)search_p0[j]=x[j];
            }
        }
        if(!std::isfinite(search_p0[0]))for(int j=0;j<3;j++)search_p0[j]=x[j];
        std::vector<Dd> now;
        bool added=false;
        //(none kept until the float's search_after less a minute and a half
        //old: the first search is then when it may be taken)
        //(search_early: kept from search_early_after less that, for a place
        //that stands out to be taken sooner)
        const double keep_from=(settings.search_early_after>0)?std::min(settings.search_after,settings.search_early_after)-90:settings.search_after-90;
        const bool late=checking_held||(std::isfinite(float_since)&&(tw-float_since>=keep_from));
        if(late&&(search_eps.empty()||(tw-search_eps.back().t>=settings.search_every-1e-6)))
        {
            dds(search_p0,now,x[3]);
            if((int)now.size()>=settings.min_fix)
            {
                SearchEp se;
                se.t=tw;
                for(const Dd &d:now)
                {
                    se.terms.push_back({(float)(d.v-std::floor(d.v)),(float)d.de,(float)d.dn,(float)d.du});
                    se.n2+=rtk_is_band2(all[(size_t)d.i].sat)?1:0;
                }
                search_eps.push_back(se);
                added=true;
                while(!search_eps.empty()&&(tw-search_eps.front().t>settings.search_span))search_eps.pop_front();
                //(too many: the one nearest its neighbours in time goes, so
                //those kept spread over longer and longer)
                while((int)search_eps.size()>std::max(2,settings.search_epochs))
                {
                    size_t worst=1;
                    double gap=1e300;
                    for(size_t q=1;q+1<search_eps.size();q++)
                    {
                        const double g=search_eps[q+1].t-search_eps[q-1].t;
                        if(g<gap)
                        {
                            gap=g;
                            worst=q;
                        }
                    }
                    search_eps.erase(search_eps.begin()+(long)worst);
                }
            }
        }
        if(added&&((int)search_eps.size()>=settings.search_min_epochs)&&(!std::isfinite(search_next_t)||(tw>=search_next_t)))
        {
            AfTerms t;
            for(const SearchEp &se:search_eps)for(const SearchTerm &q:se.terms)
            {
                t.f.push_back(q.f);
                t.de.push_back(q.de);
                t.dn.push_back(q.dn);
                t.du.push_back(q.du);
            }
            AfPeak best,next;
            const auto c0=std::chrono::steady_clock::now();
            const bool ok=af_search(t,checking_held?settings.search_check_h:settings.search_h,checking_held?settings.search_check_v:settings.search_v,settings.search_step,settings.search_far,settings.search_top,best,next);
            search_cost_s=std::chrono::duration<double>(std::chrono::steady_clock::now()-c0).count();
            //(a slow computer: a fifth of its time at most)
            search_next_t=tw+5*search_cost_s;
            searches++;
            if(ok)
            {
                const double xs[3]={search_p0[0]+best.e*E[0]+best.n*N[0]+best.u*U[0],search_p0[1]+best.e*E[1]+best.n*N[1]+best.u*U[1],search_p0[2]+best.e*E[2]+best.n*N[2]+best.u*U[2]};
                const double margin=best.v-next.v;
                last_search[0]=best.v;
                last_search[1]=margin;
                {
                    const double d[3]={xs[0]-x[0],xs[1]-x[1],xs[2]-x[2]};
                    last_search[2]=d[0]*E[0]+d[1]*E[1]+d[2]*E[2];
                    last_search[3]=d[0]*N[0]+d[1]*N[1]+d[2]*N[2];
                    last_search[4]=d[0]*U[0]+d[1]*U[1]+d[2]*U[2];
                }
                last_search_terms=(int)t.size();
                //(the last searches' bests within 3 cm of this one)
                int agree=0;
                for(auto it=search_bests.rbegin();it!=search_bests.rend();++it)
                {
                    const double d=std::sqrt(((*it)[0]-xs[0])*((*it)[0]-xs[0])+((*it)[1]-xs[1])*((*it)[1]-xs[1])+((*it)[2]-xs[2])*((*it)[2]-xs[2]));
                    if(d>0.03)break;
                    agree++;
                }
                search_bests.push_back({xs[0],xs[1],xs[2]});
                if(search_bests.size()>20)search_bests.erase(search_bests.begin());
                search_run_sum=(agree?search_run_sum:0.0)+std::max(0.0,margin);
                if(getenv("GNSS_RTK_SEARCHDBG"))
                {
                    double l2,o2,h2;
                    ecef_to_lla(xs[0],xs[1],xs[2],l2,o2,h2);
                    fprintf(stderr,"SEARCH %.0f eps %zu terms %zu best %.3f next %.3f margin %.3f agree %d sum %.2f at %.9f %.9f %.3f (%.2f s) next %+.2f %+.2f %+.2f from it\n",rover.t,search_eps.size(),t.size(),best.v,next.v,margin,agree,search_run_sum,l2,o2,h2,search_cost_s,next.e-best.e,next.n-best.n,next.u-best.u);
                }
                //(static, with fixes to go by: only with them)
                bool with=true;
                if((int)fixes.size()>=settings.cluster_n)
                {
                    std::vector<double> c[3];
                    for(const auto &f:fixes)for(int j=0;j<3;j++)c[j].push_back(f[j]);
                    double m[3];
                    for(int j=0;j<3;j++)
                    {
                        std::nth_element(c[j].begin(),c[j].begin()+(long)(c[j].size()/2),c[j].end());
                        m[j]=c[j][c[j].size()/2];
                    }
                    double l2,o2,h2,e2,n2,u2;
                    ecef_to_lla(m[0],m[1],m[2],l2,o2,h2);
                    ecef_to_enu(xs[0],xs[1],xs[2],l2,o2,h2,e2,n2,u2);
                    with=(std::hypot(e2,n2)<=settings.cluster_h)&&(std::abs(u2)<=settings.cluster_v);
                }
                const bool spread=!search_eps.empty()&&(search_eps.back().t-search_eps.front().t>=settings.search_min_span);
                const bool old=std::isfinite(float_since)&&(tw-float_since>=settings.search_after);
                const bool clear=(margin>=settings.search_margin)&&(agree+1>=settings.search_confirm);
                const bool steady=(settings.search_sum>0)&&(search_run_sum>=settings.search_sum)&&(margin>=settings.search_sum_margin);
                //(search_early: before search_after, a place that stands
                //out: its peak search_early_peak, search_early_margin over
                //the best elsewhere, the same place search_confirm searches
                //running)
                //(and search_early_n of an epoch's double differences on
                //the second band: one band's dozen have peaks like that
                //elsewhere)
                long long n2=0;
                for(const SearchEp &se2:search_eps)n2+=se2.n2;
                const bool early=(settings.search_early_after>0)&&std::isfinite(float_since)&&(tw-float_since>=settings.search_early_after)
                                 &&(best.v>=settings.search_early_peak)&&(margin>=settings.search_early_margin)&&(agree+1>=settings.search_confirm)
                                 &&!search_eps.empty()&&(n2>=(long long)settings.search_early_n*(long long)search_eps.size());
                if(checking_held)
                {
                    //(another place, well ahead, search after search, its
                    //epochs spread over minutes: what's held was wrong)
                    const double off=std::sqrt((xs[0]-x[0])*(xs[0]-x[0])+(xs[1]-x[1])*(xs[1]-x[1])+(xs[2]-x[2])*(xs[2]-x[2]));
                    if((off>settings.search_drop)&&(best.v>=settings.search_peak)&&clear&&spread)search_wrong=true;
                }
                else if(with&&(best.v>=settings.search_peak)&&((old&&(clear||steady))||early))
                {
                    //(the double differences now, at that place: those within
                    //search_inlier of a whole cycle, continuous long enough,
                    //held at it)
                    const double ml=(settings.min_lock_held_s>0)?std::min(settings.min_lock_s,settings.min_lock_held_s):settings.min_lock_s;
                    int of=0;
                    const int na=hold_at(xs,x[3],ml,0.5,of,margin);
                    if(na)
                    {
                        res.searched=true;
                        res.search_peak=best.v;
                        res.search_margin=margin;
                        res.search_in=na;
                        res.search_of=of;
                        search_fixes++;
                        //(its epochs kept: the check's, over the big box)
                        search_bests.clear();
                    }
                }
            }
        }
    }
    }   //(end: not float_only, nor the distance guard's)
    if(res.mode!=RtkResult::Fixed)fixed_run=0;
    if(res.mode==RtkResult::Fixed)
    {
        gap_try_until=NAN;//(kept where it was across a gap, and it fixed: it hadn't moved)
        fixed++;
        if(!std::isfinite(first_fix_t))first_fix_t=rover.t;
    }
    else if(res.mode==RtkResult::Float)floated++;

    //---- (kinematic, TDCP) this epoch's rover carrier phases for the next
    keep_phases();

    //---- the result: ENU from the base
    res.still=still();
    res.holding=holding();
    double lat,lon,h;
    ecef_to_lla(bx[0],bx[1],bx[2],lat,lon,h);
    ecef_to_enu(res.x[0],res.x[1],res.x[2],lat,lon,h,res.enu[0],res.enu[1],res.enu[2]);
    res.baseline=std::sqrt(res.enu[0]*res.enu[0]+res.enu[1]*res.enu[1]+res.enu[2]*res.enu[2]);
    {
        const double la=lat*M_PI/180,lo=lon*M_PI/180;
        const double Rm[9]={-std::sin(lo),std::cos(lo),0,
                            -std::sin(la)*std::cos(lo),-std::sin(la)*std::sin(lo),std::cos(la),
                            std::cos(la)*std::cos(lo),std::cos(la)*std::sin(lo),std::sin(la)};
        for(int a=0;a<3;a++)
        {
            double v=0;
            for(int i=0;i<3;i++)for(int j=0;j<3;j++)v+=Rm[a*3+i]*pcov[i*3+j]*Rm[a*3+j];
            res.sigma_enu[a]=std::sqrt(std::max(0.0,v));
        }
        res.cov_en=0;
        for(int i=0;i<3;i++)for(int j=0;j<3;j++)res.cov_en+=Rm[i]*pcov[i*3+j]*Rm[3+j];
        //(looking into it, GNSS_RTK_EPDBG: the float each epoch, its own
        //sigmas, the codes' shared error as the filter has it, and what's
        //given out)
        if(getenv("GNSS_RTK_EPDBG"))
        {
            const size_t n=x.size();
            double fl,fo,fh,ol,oo,oh,sd[3],be[3]={NAN,NAN,NAN};
            ecef_to_lla(x[0],x[1],x[2],fl,fo,fh);
            ecef_to_lla(res.x[0],res.x[1],res.x[2],ol,oo,oh);
            for(int a=0;a<3;a++)
            {
                double v=0;
                for(int i=0;i<3;i++)for(int j=0;j<3;j++)v+=Rm[a*3+i]*P[(size_t)i*n+(size_t)j]*Rm[a*3+j];
                sd[a]=std::sqrt(std::max(0.0,v));
                if(cb>=0)
                {
                    be[a]=0;
                    for(int i=0;i<3;i++)be[a]+=Rm[a*3+i]*x[(size_t)(cb+i)];
                }
            }
            if(getenv("GNSS_RTK_ARDBG"))for(const Ar &q:last_ar)
            {
                double el=0;
                for(const One &o:all)if(o.sat==q.sat)el=o.el;
                fprintf(stderr,"AR %.0f %s%s ref %s el %.0f a-z %+.3f sd %.3f age %.0f still %d\n",rover.t,q.sat.str().c_str(),rtk_is_band2(q.sat)?"":"",q.ref.str().c_str(),el,q.a-q.z,q.sd,tw-amb[q.sat].start_t,(int)still());
            }
            fprintf(stderr,"EP %.0f mode %d dd %d na %zu s0 %.1f ratio %.2f float %.9f %.9f %.3f sd %.3f %.3f %.3f bias %.2f %.2f %.2f out %.9f %.9f %.3f still %d tropo %.4f\n",rover.t,res.mode,res.n_dd,last_ar.size(),last_s0,last_ratio,
                    fl,fo,fh,sd[0],sd[1],sd[2],be[0],be[1],be[2],ol,oo,oh,(int)still(),x[3]);
        }
    }
    //(display only: a Float keeps the best-ratio candidate it tried, and why
    //it didn't fix; fixed, or not a Float, clears them. Never used by the fix)
    if(res.mode==RtkResult::Float)
    {
        res.cand_na=cand_na;
        res.cand_of=cand_of;
        res.cand_coh=cand_coh;
        res.cand_why=cand_why;
    }
    else
    {
        res.cand_na=0;
        res.cand_of=0;
        res.cand_coh=NAN;
        res.cand_why=RtkCandNone;
    }
    return res;
}

//the rover's Doppler velocity at p (ECEF, m/s) and its variance (a
//direction's, m^2/s^2): each satellite's range rate, its own clock's drift
//off, = e . (its velocity - ours) + our clock's drift; least squares, the
//worst out past 4 sigma while six are left. vel stays NAN with fewer than
//six (until 11 December inside RtkFilter::tdcp; carry_doppler's too)
static void rtk_doppler_velocity(const std::vector<PvtSat> &sv,const double p[3],double elevation_mask,double vel[3],double &vel_var)
{
    double N[16]={0},b[4]={0};
    int m=0;
    std::vector<std::array<double,6>> rows;//(h0..h3, y, w)
    for(const PvtSat &s:sv)
    {
        if((s.el<elevation_mask)||!std::isfinite(s.rate)||!std::isfinite(s.rate_var))continue;
        double S[3],V[3];
        pvt_rotated(s,p,true,S,V);
        const double d[3]={S[0]-p[0],S[1]-p[1],S[2]-p[2]};
        const double g=std::sqrt(d[0]*d[0]+d[1]*d[1]+d[2]*d[2]);
        const double e[3]={d[0]/g,d[1]/g,d[2]/g};
        const double se=std::max(0.1,std::sin(s.el*M_PI/180));
        rows.push_back({-e[0],-e[1],-e[2],1.0,s.rate-(e[0]*V[0]+e[1]*V[1]+e[2]*V[2]),se*se/s.rate_var});
    }
    for(int pass=0;pass<4;pass++)
    {
        m=(int)rows.size();
        if(m<6)break;
        for(int i=0;i<16;i++)N[i]=0;
        for(int i=0;i<4;i++)b[i]=0;
        for(const auto &r:rows)for(int i=0;i<4;i++)
        {
            b[i]+=r[i]*r[5]*r[4];
            for(int j=0;j<4;j++)N[i*4+j]+=r[i]*r[5]*r[j];
        }
        std::vector<double> Ni;
        if(!spd_inverse(std::vector<double>(N,N+16),4,Ni))break;
        double z[4];
        for(int i=0;i<4;i++)
        {
            z[i]=0;
            for(int j=0;j<4;j++)z[i]+=Ni[(size_t)i*4+j]*b[j];
        }
        double worst=0,chi=0;
        size_t wi=0;
        for(size_t k=0;k<rows.size();k++)
        {
            double r=rows[k][4];
            for(int i=0;i<4;i++)r-=rows[k][i]*z[i];
            chi+=r*r*rows[k][5];
            const double bad=std::abs(r)*std::sqrt(rows[k][5])/4;
            if(bad>worst)
            {
                worst=bad;
                wi=k;
            }
        }
        if(worst>1)
        {
            rows.erase(rows.begin()+(long)wi);
            continue;
        }
        const double s0=std::max(1.0,chi/std::max(1.0,(double)rows.size()-4));
        for(int i=0;i<3;i++)vel[i]=z[i];
        vel_var=(Ni[0]+Ni[5]+Ni[10])/3*s0;
        break;
    }
}

bool RtkFilter::tdcp(const RtkEpoch &rover,const EphemerisStore &store,const PvtSettings &ps,double step[3],double cov[9],bool &by_doppler)
{
    //(the rover's satellites now, worked out at its position last epoch)
    by_doppler=false;
    const double tw=rover.week*604800.0+rover.t;
    if(!std::isfinite(prev_phase_t)||prev_phase.empty()||(tw-prev_phase_t>std::max(10.0,settings.tdcp_max_gap))||(tw<=prev_phase_t))return false;
    const double dt=tw-prev_phase_t;
    //(keep_prev_phase: the phases may be from before the last epoch, the
    //position isn't: the Doppler's step from it)
    const double dd=(settings.keep_prev_phase&&std::isfinite(x_t)&&(x_t>prev_phase_t)&&(x_t<tw))?tw-x_t:dt;
    const double p[3]={x[0],x[1],x[2]};
    std::vector<PvtSat> sv=rtk_sats(rover,p,store,ps,true,false);
    //(the Doppler velocity now, for this epoch's step if the carrier phase
    //can't, and the next's)
    double vel[3]={NAN,NAN,NAN},vel_var=NAN;
    rtk_doppler_velocity(sv,p,settings.elevation_mask,vel,vel_var);
    const double pv[3]={prev_vel[0],prev_vel[1],prev_vel[2]};
    const double pvv=prev_vel_var;
    for(int i=0;i<3;i++)prev_vel[i]=vel[i];
    prev_vel_var=vel_var;
    //(the carrier phase not continuous enough to say, most of the
    //satellites' lost at once (an SDR's samples missing, a bridge): still
    //before, and a short gap, still now, a little give; else the Doppler's
    //step, the average of then and now (a few cm), if it's with how fast it
    //was going; else at that speed, the acceleration's give (a metre or so);
    //else started again. Until 2 December started again: on a still
    //antenna's run, 20 minutes to fix again after one such)
    //(gap_carry_acc, or the change from v0's speed to now's over dd if
    //more: the give's from what it could have done in between)
    auto carry_acc=[&](const double *v0)->double
    {
        const double d=std::sqrt((vel[0]-v0[0])*(vel[0]-v0[0])+(vel[1]-v0[1])*(vel[1]-v0[1])+(vel[2]-v0[2])*(vel[2]-v0[2]));
        return std::max(settings.gap_carry_acc,d/dd);
    };
    auto doppler_step=[&]()->bool
    {
        //(still: still, unless the Doppler says it's moving (picked up),
        //then its step)
        bool moving=false;
        //(no Doppler speed either: still only while the last measured
        //speed or step is under 10 s old. Until 3 December still for as
        //long as that lasted, driving off or not)
        if(still()&&(dd<=3)&&(std::isfinite(vel[0])||(std::isfinite(last_vel_t)&&(tw-last_vel_t<=10))))
        {
            const double sp=std::isfinite(vel[0])?std::sqrt(vel[0]*vel[0]+vel[1]*vel[1]+vel[2]*vel[2]):0;
            moving=std::isfinite(vel_var)&&(sp>=std::max(0.2,3*std::sqrt(vel_var)));
            if(!moving)
            {
                if(std::isfinite(vel[0]))
                {
                    for(int i=0;i<3;i++)last_vel[i]=vel[i];
                    last_vel_t=tw;
                }
                for(int i=0;i<3;i++)
                {
                    step[i]=0;
                    for(int j=0;j<3;j++)cov[i*3+j]=0;
                }
                by_doppler=true;
                return true;
            }
        }
        //(the last speed measured within 3 s: dt is only the time since the
        //last epoch, and a speed carried on epoch after epoch from one long
        //gone kept a car that had braked to a stop going at its old speed)
        const bool was=std::isfinite(last_vel[0])&&(dd<=3)&&std::isfinite(last_vel_t)&&(tw-last_vel_t<=3);
        //(the Doppler's speed taken unless it's further from the last than a
        //car's braking or speeding up (8 m/s^2) could have made it: until 3
        //December 2 m/s^2, which a car's ordinary stop went past)
        if(std::isfinite(vel[0])&&(dd<=(moving?3:2))&&(moving||!was||(std::sqrt((vel[0]-last_vel[0])*(vel[0]-last_vel[0])+(vel[1]-last_vel[1])*(vel[1]-last_vel[1])+
                                                                     (vel[2]-last_vel[2])*(vel[2]-last_vel[2]))<8*dd+1)))
        {
            const bool both=std::isfinite(pv[0])&&!moving;
            //(keep_prev_phase, across a gap or live's empty epoch: the give
            //of the speed's change in it as gap_carry's, as the speeds
            //either end are a walk's stride's (0.1 to 0.2 m/s off its
            //mean): 5 cm at 2 s was a still antenna's)
            const double gb=(settings.keep_prev_phase&&both&&(dd>1.5))?std::max(0.05,carry_acc(pv)*dd*dd/4):0.05;
            for(int i=0;i<3;i++)
            {
                step[i]=(both?0.5*(vel[i]+pv[i]):vel[i])*dd;
                for(int j=0;j<3;j++)cov[i*3+j]=0;
                const double v=(both?0.25*(vel_var+pvv):vel_var)*dd*dd+(both?gb*gb:0.3*0.3);
                cov[i*3+i]=v;
                //(the speed now, for the next's check: else an old one turns
                //down a car's speeding up through a run of these)
                last_vel[i]=vel[i];
            }
            last_vel_t=tw;
            by_doppler=true;
            return true;
        }
        //(gap_carry: moving, a total loss of up to gap_carry s, every arc
        //new: the average of the speeds either side, if a walk could have
        //gone from one to the other, and the give of its speeding up or
        //slowing down in between, rather than started again from its own
        //fix (0.5 to 2.6 m out on rtk1, a new first fix after))
        if((settings.gap_carry>0)&&!still()&&(dd>2)&&(dd<=settings.gap_carry)&&std::isfinite(vel[0]))
        {
            const bool fresh=std::isfinite(last_vel[0])&&std::isfinite(last_vel_t)&&(tw-last_vel_t<=dd+1);
            const double *v0=std::isfinite(pv[0])?pv:(fresh?last_vel:nullptr);
            const double v0_var=std::isfinite(pv[0])?pvv:vel_var;
            if(v0&&std::isfinite(vel_var)&&std::isfinite(v0_var)&&
               (std::sqrt((vel[0]-v0[0])*(vel[0]-v0[0])+(vel[1]-v0[1])*(vel[1]-v0[1])+(vel[2]-v0[2])*(vel[2]-v0[2]))<1.5*dd+0.5))
            {
                const double g=std::max(0.05,carry_acc(v0)*dd*dd/4);
                const double v=0.25*(vel_var+v0_var)*dd*dd+g*g;
                for(int i=0;i<3;i++)
                {
                    step[i]=0.5*(vel[i]+v0[i])*dd;
                    for(int j=0;j<3;j++)cov[i*3+j]=(i==j)?v:0;
                }
                for(int i=0;i<3;i++)last_vel[i]=vel[i];
                last_vel_t=tw;
                by_doppler=true;
                gap_carried=true;
                return true;
            }
        }
        if(was)
        {
            const double g=std::max(0.3,0.5*4.0*dd*dd);//(4 m/s^2, its give)
            for(int i=0;i<3;i++)
            {
                step[i]=last_vel[i]*dd;
                for(int j=0;j<3;j++)cov[i*3+j]=(i==j)?g*g:0;
            }
            //(the Doppler's speed, turned down this once, is the next one's
            //to be checked against: one bad Doppler costs an epoch, and a
            //speed that's really changed is taken the next)
            if(std::isfinite(vel[0]))for(int i=0;i<3;i++)last_vel[i]=vel[i];
            by_doppler=true;
            return true;
        }
        return false;
    };
    if(phase_step(rover,sv,dt,step,cov))
    {
        for(int i=0;i<3;i++)last_vel[i]=step[i]/dd;
        last_vel_t=tw;
        return true;
    }
    return doppler_step();
}

bool RtkFilter::phase_step(const RtkEpoch &rover,const std::vector<PvtSat> &sv,double dt,double step[3],double cov[9],double *fit_cov) const
{
    //each satellite with its carrier phase continuous since then: its
    //change less the range's (the satellite's move) = -e . step + the
    //receiver clock's change. Linearized about p0, the last position plus
    //the step so far: a second's step is solved at once, a long gap's (tens
    //of seconds of driving: hundreds of metres) again from where the first
    //put it, until it stops moving
    const double c=SPEED_OF_LIGHT;
    const double p[3]={x[0],x[1],x[2]};
    struct Eq
    {
        double h[4],y,w;
    };
    //(past 10 s: tdcp_gap_min satellites at least, and its sigma growing
    //with the gap)
    const size_t need=(dt>10)?(size_t)std::max(6,settings.tdcp_gap_min):6;
    const double drift=(dt>2)?settings.tdcp_gap_drift*(dt-2):0.0;
    double acc[3]={0,0,0};
    for(int it=0;it<4;it++)
    {
        const double p0[3]={p[0]+acc[0],p[1]+acc[1],p[2]+acc[2]};
        std::vector<Eq> eq;
        for(const PvtSat &s:sv)
        {
            if(s.el<settings.elevation_mask)continue;
            const RtkObs *ro=nullptr;
            for(const RtkObs &o:rover.obs)if(o.sat==s.sat)ro=&o;
            if(!ro||!std::isfinite(ro->L)||!std::isfinite(ro->C)||ro->half||(ro->arc<0))continue;
            if(std::isfinite(ro->S)&&(ro->S<settings.phase_cn0))continue;
            auto pit=prev_phase.find(s.sat);
            if((pit==prev_phase.end())||(pit->second.arc!=ro->arc))continue;
            double S[3],V[3];
            pvt_rotated(s,p0,true,S,V);
            const double d[3]={S[0]-p0[0],S[1]-p0[1],S[2]-p0[2]};
            const double g=std::sqrt(d[0]*d[0]+d[1]*d[1]+d[2]*d[2]);
            const double phi=(c/ro->freq)*ro->L+(s.rho-ro->C);
            Eq e;
            for(int j=0;j<3;j++)e.h[j]=-d[j]/g;
            e.h[3]=1;
            //(the model's ionosphere left out: in a second it changes by
            //nothing, but for a jump when its broadcast parameters do (BDGIM's
            //every 2 hours), the same at every satellite's carrier)
            e.y=(phi-pit->second.phi)-(g-pit->second.g)-(s.tropo-pit->second.tropo);
            const double se=std::max(0.1,std::sin(s.el*M_PI/180));
            const double sd=std::sqrt(2.0)*settings.phase_sd/se;
            e.w=1/(sd*sd);
            eq.push_back(e);
        }
        //(least squares; the worst out while one's past 4 sigma or 2 cm and
        //six are left: a slip the arcs didn't see)
        bool solved=false;
        double z[4]={0,0,0,0};
        std::vector<double> Ni;
        double s0=1;
        for(int pass=0;pass<4;pass++)
        {
            if(eq.size()<need)return false;
            double N[16]={0},b[4]={0};
            for(const Eq &e:eq)for(int i=0;i<4;i++)
            {
                b[i]+=e.h[i]*e.w*e.y;
                for(int j=0;j<4;j++)N[i*4+j]+=e.h[i]*e.w*e.h[j];
            }
            if(!spd_inverse(std::vector<double>(N,N+16),4,Ni))return false;
            for(int i=0;i<4;i++)
            {
                z[i]=0;
                for(int j=0;j<4;j++)z[i]+=Ni[(size_t)i*4+j]*b[j];
            }
            double worst=0,chi=0;
            size_t wi=0;
            for(size_t k=0;k<eq.size();k++)
            {
                double r=eq[k].y;
                for(int i=0;i<4;i++)r-=eq[k].h[i]*z[i];
                chi+=r*r*eq[k].w;
                const double sd=1/std::sqrt(eq[k].w);
                const double bad=std::abs(r)/std::max(4*sd,0.02);
                if(bad>worst)
                {
                    worst=bad;
                    wi=k;
                }
            }
            if(worst>1)
            {
                eq.erase(eq.begin()+(long)wi);
                continue;
            }
            s0=std::max(1.0,chi/std::max(1.0,(double)eq.size()-4));
            solved=true;
            break;
        }
        if(!solved)return false;
        for(int j=0;j<3;j++)acc[j]+=z[j];
        //(the step's moved the linearization's point by under a cm: done)
        if((std::sqrt(z[0]*z[0]+z[1]*z[1]+z[2]*z[2])>0.01)&&(it<3))continue;
        //(its covariance, scaled by how well it hung together, at least
        //tdcp_sd, and a long gap's drift)
        for(int i=0;i<3;i++)
        {
            step[i]=acc[i];
            for(int j=0;j<3;j++)cov[i*3+j]=Ni[(size_t)i*4+j]*s0+((i==j)?settings.tdcp_sd*settings.tdcp_sd+drift*drift:0);
            if(fit_cov)for(int j=0;j<3;j++)fit_cov[i*3+j]=Ni[(size_t)i*4+j]*s0;
        }
        return true;
    }
    return false;
}

bool RtkFilter::carry(const RtkEpoch &rover,const EphemerisStore &store,const PvtSettings &ps,RtkResult &out) const
{
    const double tw=rover.week*604800.0+rover.t;
    if((last_out.mode<RtkResult::Dgnss)||!std::isfinite(last_out_t)||(tw<last_out_t-1e-6)||(tw-last_out_t>settings.carry_max))return false;
    out=last_out;
    out.dropped_hold=false;
    out.by_float=false;
    out.by_rejoin=false;
    out.rejoin_off=0;
    const double dt=tw-last_out_t;
    out.age=last_out.age+dt;
    //(kinematic: its carrier phase's move since, still or not: still is
    //the last epoch's say, and one that's just started moving goes on
    //being it until the next is solved, a second or two. Until 2 December
    //still was where it was: a still antenna's positions changed once a
    //second, and one starting off was that far behind. Static, where it
    //was. Without the TDCP it can't say: moving, none; still, where it was)
    if(settings.kinematic&&(dt>1e-6))
    {
        //(carry_doppler: the carrier phase can't say and it isn't still (a
        //weak sky's few phases in arc): moved on by its Doppler velocity now,
        //for up to carry_doppler s, as tdcp's doppler_step takes it (under
        //0.2 m/s or 3 sigma: not moving). Without it, none: the receiver gave
        //out its own fix between solved epochs, and with a base held and
        //solved at once each second (the compact radio link's) the positions
        //went from RTK's to the fix's, metres apart, every second (11
        //December))
        auto by_doppler=[&](const std::vector<PvtSat> *have)->bool
        {
            if(!(settings.carry_doppler>0)||(dt>settings.carry_doppler))return false;
            const double p[3]={x[0],x[1],x[2]};
            const std::vector<PvtSat> sv=have?*have:rtk_sats(rover,p,store,ps,true,true);
            double vel[3]={NAN,NAN,NAN},vel_var=NAN;
            rtk_doppler_velocity(sv,p,settings.elevation_mask,vel,vel_var);
            if(!std::isfinite(vel[0])||!std::isfinite(vel_var))return false;
            const double sp=std::sqrt(vel[0]*vel[0]+vel[1]*vel[1]+vel[2]*vel[2]);
            if(sp>=std::max(0.2,3*std::sqrt(vel_var)))for(int j=0;j<3;j++)out.x[j]+=vel[j]*dt;
            doppler_carries++;
            return finish_carry(out);
        };
        if(!settings.kinematic_tdcp||!std::isfinite(prev_phase_t)||(std::abs(prev_phase_t-last_out_t)>1e-6)||prev_phase.empty())
        {
            if(still())return finish_carry(out);
            return by_doppler(nullptr);
        }
        const double p[3]={x[0],x[1],x[2]};
        std::vector<PvtSat> sv=rtk_sats(rover,p,store,ps,true,true);
        double step[3],cov[9],fc[9];
        //(no step: still, where it was, but only for a second and a half: a
        //car pulling away with its phases' arcs too few was given out where
        //it had stopped, Fixed, until the next epoch was solved)
        if(!phase_step(rover,sv,dt,step,cov,fc))
        {
            if(still()&&(dt<=1.5))return finish_carry(out);
            return by_doppler(&sv);
        }
        //(still: where it was unless that says it's moved, past its own
        //noise (its fit's covariance, at least 1 mm a direction: the step's
        //chi-square past carry_still, 3 directions), then all of it. Until 2
        //December's evening every step, still or not: a still antenna's
        //positions jittered 1.5 mm (95%: 4 mm) each 0.1 s at --fix-rate 10,
        //its fixes' own moving a tenth of a mm a second)
        bool moved=!still();
        if(!moved)
        {
            std::vector<double> C(fc,fc+9),Ci;
            for(int j=0;j<3;j++)C[(size_t)j*3+j]+=1e-6;
            if(spd_inverse(C,3,Ci))
            {
                double d2=0;
                for(int a=0;a<3;a++)for(int b=0;b<3;b++)d2+=step[a]*Ci[(size_t)a*3+b]*step[b];
                moved=d2>settings.carry_still;
            }
        }
        if(moved)for(int j=0;j<3;j++)out.x[j]+=step[j];
    }
    return finish_carry(out);
}

bool RtkFilter::finish_carry(RtkResult &out) const
{
    double lat,lon,h;
    ecef_to_lla(last_bx[0],last_bx[1],last_bx[2],lat,lon,h);
    ecef_to_enu(out.x[0],out.x[1],out.x[2],lat,lon,h,out.enu[0],out.enu[1],out.enu[2]);
    out.baseline=std::sqrt(out.enu[0]*out.enu[0]+out.enu[1]*out.enu[1]+out.enu[2]*out.enu[2]);
    return true;
}

void BaseFeed::push(const RtkEpoch &e)
{
    std::lock_guard<std::mutex> l(m);
    q.push_back(e);
    q.back().gen=gen_;
    if(q.size()>max_queue)q.erase(q.begin());
}

std::vector<RtkEpoch> BaseFeed::take()
{
    std::lock_guard<std::mutex> l(m);
    std::vector<RtkEpoch> o;
    o.swap(q);
    return o;
}

void BaseFeed::push_ephemeris(const Ephemeris &e,double t)
{
    std::lock_guard<std::mutex> l(m);
    eq.push_back({t,e});
    //(no rover taking them: not kept without end. A file's are all pushed
    //before its rover starts: a day of them fits)
    if(eq.size()>200000)eq.erase(eq.begin(),eq.begin()+100000);
}

void BaseFeed::set_hold(double hold_s,int every)
{
    std::lock_guard<std::mutex> lock(m);
    hold_s_=hold_s;
    hold_every_=every;
}

void BaseFeed::hold(double &hold_s,int &every) const
{
    std::lock_guard<std::mutex> lock(m);
    hold_s=hold_s_;
    every=hold_every_;
}

int BaseFeed::align(double t_rover)
{
    std::lock_guard<std::mutex> l(m);
    if(!recorded||aligned||!std::isfinite(t_rover))return 0;
    aligned=true;
    //(the base's epoch nearest the rover's first, by the base's own time)
    double best=INFINITY,tb=NAN;
    for(const RtkEpoch &e:q)
    {
        const double t=(double)e.week*604800.0+e.t;
        if(std::abs(t-t_rover)<best)
        {
            best=std::abs(t-t_rover);
            tb=t;
        }
    }
    if(!std::isfinite(tb))return 0;
    const int k=(int)std::lround((t_rover-tb)/604800.0);
    if(!k)return 0;
    for(RtkEpoch &e:q)e.week+=k;
    //(those filed before its first epoch, at 0, as they were)
    for(auto &p:eq)if(p.first>0)p.first+=(double)k*604800.0;
    return k;
}

std::vector<Ephemeris> BaseFeed::take_ephemerides(double from,double to)
{
    std::lock_guard<std::mutex> l(m);
    std::vector<Ephemeris> o;
    std::vector<std::pair<double,Ephemeris>> later;
    for(auto &p:eq)
    {
        if(p.first>to)later.push_back(std::move(p));
        else if(p.first>=from)o.push_back(std::move(p.second));
    }
    eq.swap(later);
    return o;
}

//(the note set_station's look-up leaves: what's applied, or why not)
static std::string antenna_note(const AntexEntry *e,const std::string &type,const std::string &antex,const std::string &err)
{
    if(type.empty())return "no antenna named (RTCM 1033): its phase centre offset not applied";
    if(antex.empty())return "no ANTEX file (--antex: igs20.atx, the PPP products cache's): its phase centre offset not applied";
    if(!e)return err+": its phase centre offset not applied";
    char b[200];
    const auto g=e->band.find("G01");
    snprintf(b,sizeof(b),"phase centre offset and variation applied (ANTEX: L1 %+.1f mm up)",(g!=e->band.end())?1000*g->second.pco[2]:NAN);
    return b;
}

std::shared_ptr<const AntexEntry> BaseFeed::antenna_model(std::string *note) const
{
    std::lock_guard<std::mutex> l(m);
    if(note)*note=model_note_;
    return model_;
}

void BaseFeed::set_station(const double xyz[3],int id,const std::string &name,const std::string &antenna)
{
    //(the antenna's calibration, looked up once for each type it's given,
    //outside the lock: igs20.atx is 60 MB to read past)
    std::string type,file;
    bool look=false;
    {
        std::lock_guard<std::mutex> l(m);
        file=antex;
        look=!model_done_||(antenna!=model_type_);
        type=antenna;
    }
    if(look)
    {
        std::string err;
        std::shared_ptr<AntexEntry> e;
        while(!type.empty()&&(type.back()==' '))type.pop_back();
        if(!type.empty()&&!file.empty())
        {
            e=std::make_shared<AntexEntry>();
            if(!AntexReader::read_receiver(file,type,*e,err)||!e->band.count("G01"))
            {
                if(err.empty())err="its ANTEX entry has no GPS L1";
                e.reset();
            }
        }
        const std::string note=antenna_note(e.get(),type,file,err);
        std::lock_guard<std::mutex> l(m);
        model_type_=antenna;
        model_done_=true;
        model_=e;
        model_note_=note;
    }
    std::lock_guard<std::mutex> l(m);
    //(another station, or this one moved over 2 cm (RtcmToBase pins it
    //within that): the epochs pushed before aren't solved with this
    //position, and RTK starts again. The first position, and the first
    //after clear_station, take the epochs pushed since)
    if(have_station&&!cleared_)
    {
        const double d=std::sqrt((xyz[0]-xyz_[0])*(xyz[0]-xyz_[0])+(xyz[1]-xyz_[1])*(xyz[1]-xyz_[1])+(xyz[2]-xyz_[2])*(xyz[2]-xyz_[2]));
        if((id!=id_)||(d>0.02))gen_++;
    }
    cleared_=false;
    for(int j=0;j<3;j++)xyz_[j]=xyz[j];
    id_=id;
    name_=name;
    antenna_=antenna;
    have_station=true;
}

double RtkFilter::ratio_needed() const
{
    //(kinematic: still, as static, its fixes checked against each other;
    //moving, kinematic_ratio once fixes are held, else kinematic_first_ratio)
    if(settings.kinematic&&!still())
        return std::max(settings.ratio,holding()?settings.kinematic_ratio:std::max(settings.kinematic_ratio,settings.kinematic_first_ratio));
    return ((int)fixes.size()>=settings.cluster_n)?settings.ratio:std::max(settings.ratio,settings.first_ratio);
}

bool BaseFeed::station(double xyz[3],int &id,std::string &name,std::string &antenna,int *gen) const
{
    std::lock_guard<std::mutex> l(m);
    for(int j=0;j<3;j++)xyz[j]=xyz_[j];
    id=id_;
    name=name_;
    antenna=antenna_;
    if(gen)*gen=gen_;
    return have_station;
}

void BaseFeed::clear_station()
{
    std::lock_guard<std::mutex> l(m);
    have_station=false;
    cleared_=true;
    gen_++;
}

void BaseFeed::set_datum(const std::string &d)
{
    std::lock_guard<std::mutex> l(m);
    datum_=d;
}

std::string BaseFeed::datum() const
{
    std::lock_guard<std::mutex> l(m);
    return datum_.empty()?said_:datum_;
}

int BaseFeed::said_datum(const std::string &d)
{
    std::lock_guard<std::mutex> l(m);
    if(!datum_.empty())return -1;
    if(said_==d)return 0;
    said_=d;
    return 1;
}

void BaseFeed::set_caster(bool connected,long long bytes,const std::string &state)
{
    std::lock_guard<std::mutex> l(m);
    connected_=connected;
    bytes_=bytes;
    state_=state;
}

void BaseFeed::caster(bool &connected,long long &bytes,std::string &state) const
{
    if(status)
    {
        status(connected,bytes,state);
        return;
    }
    std::lock_guard<std::mutex> l(m);
    connected=connected_;
    bytes=bytes_;
    state=state_;
}

std::string rtk_antenna_band(const AntexEntry &a,const SatId &sat,double freq)
{
    auto near=[&](double f){return std::abs(freq-f)<1e3;};
    const bool l5=near(1176.45e6);
    std::string want;
    if(sat.qzss())want=l5?"J05":"J01";
    else if(sat.system==System::GPS)want=l5?"G05":(near(1227.60e6)?"G02":"G01");
    else if(sat.system==System::Galileo)want=l5?"E05":"E01";
    else if(sat.system==System::BeiDou)want=l5?"C05":(near(1561.098e6)?"C02":"C01");
    if(!want.empty()&&a.band.count(want))return want;
    //(GPS's of the same band, else its L1's: one band's offset for another
    //is a few mm, where none at all is the whole offset)
    const std::string g=l5?"G05":"G01";
    if(a.band.count(g))return g;
    if(a.band.count("G01"))return "G01";
    return std::string();
}

double rtk_antenna_range(const AntexEntry &a,const SatId &sat,double freq,double el,double az)
{
    const std::string b=rtk_antenna_band(a,sat,freq);
    if(b.empty())return NAN;
    const AntexBand &ab=a.band.at(b);
    const double ce=std::cos(el*M_PI/180),se=std::sin(el*M_PI/180);
    const double ca=std::cos(az*M_PI/180),sa=std::sin(az*M_PI/180);
    //(ANTEX's offset north, east, up; the line of sight east, north, up)
    const double pco_los=ab.pco[0]*ca*ce+ab.pco[1]*sa*ce+ab.pco[2]*se;
    return -pco_los+a.pcv(b,90.0-el,(az<0)?az+360:az);
}

bool rtk_data_channel(System system,const std::string &code)
{
    if(code.size()!=2)return false;
    //(RINEX 3's attributes: GPS's and QZSS's C/A 1C, P(Y) W/P/Y (its data
    //on it too), L1C-D 1S, L2C-M 2S, L5-I 5I; Galileo's E1-B 1B, E5a-I 5I,
    //E5b-I 7I, E5 8I, E6-B 6B; BeiDou's B1I and B3I (2 and 6: no pilot at
    //all), B2I 7I/7Q/7X, and the data halves B1C-D 1D, B2a-D 5D, B2b-D 7D)
    static const char *const gps[]={"1C","1S","1W","1P","1Y","2C","2S","2W","2P","2Y","2D","5I"};
    static const char *const gal[]={"1B","5I","7I","8I","6B"};
    static const char *const bds[]={"2I","2Q","2X","6I","6Q","6X","7I","7Q","7X","1D","5D","7D"};
    auto in=[&](const char *const *v,size_t n){for(size_t i=0;i<n;i++)if(code==v[i])return true;return false;};
    if(system==System::GPS)return in(gps,sizeof(gps)/sizeof(gps[0]));
    if(system==System::Galileo)return in(gal,sizeof(gal)/sizeof(gal[0]));
    if(system==System::BeiDou)return in(bds,sizeof(bds)/sizeof(bds[0]));
    return false;
}

std::string rtk_long_words(const RtkResult &r)
{
    char b[400];
    if(r.long_model)
        snprintf(b,sizeof(b),"RTK: the base %.1f km away on two bands: the ionosphere estimated (a state each satellite, both bands', L5's 1.79 times L1's) "
                             "and the troposphere (bounded); fixes by the float's covariance only (no fix by the phases' coherence alone, no whole-cycle search)",r.long_base_km);
    else snprintf(b,sizeof(b),"RTK: the base %.1f km away: the atmosphere taken as the models have it again",r.long_base_km);
    return b;
}

std::string rtk_far_words(const RtkResult &r)
{
    char b[256];
    const char *bands=(r.bands==2)?"two bands":"one band";
    if(r.too_far)
        snprintf(b,sizeof(b),"RTK: float only: the base %.1f km away, limit %g km on %s (fixing again within %g km)%s",
                 r.base_km,r.max_km,bands,r.resume_km,r.too_far_dropped?"; the fix held is dropped":"");
    else snprintf(b,sizeof(b),"RTK: fixing again: the base %.1f km away, within the %g km limit on %s",r.base_km,r.max_km,bands);
    return b;
}

std::string rtk_limits_words(const RtkSettings &s)
{
    auto lim=[](double v){return (v>0)?std::min(v,rtk_max_km_limit):0.0;};
    char b[256];
    snprintf(b,sizeof(b),"RTK fixes only within %g km of the base on one band, %g km on two (beyond: float only)",lim(s.max_km),lim(s.max_km2));
    return b;
}

bool rtk_max_km_parse(const std::string &s,double v[2])
{
    std::vector<std::string> w;
    size_t a=0;
    for(size_t b;(b=s.find(',',a))!=std::string::npos;a=b+1)w.push_back(s.substr(a,b-a));
    w.push_back(s.substr(a));
    if(w.size()>2)return false;
    double k[2]={NAN,NAN};
    for(size_t i=0;i<w.size();i++)
    {
        char *end=nullptr;
        k[i]=strtod(w[i].c_str(),&end);
        if(w[i].empty()||!end||*end||!(k[i]>0)||!(k[i]<=rtk_max_km_limit))return false;
    }
    v[0]=k[0];
    v[1]=(w.size()==2)?k[1]:k[0];
    return true;
}

bool rtk_set(RtkSettings &q,const std::string &name,double v)
{
    if(name=="amb_q")q.amb_q=v;
    else if(name=="phase_sd")q.phase_sd=v;
    else if(name=="code_sd")q.code_sd=v;
    else if(name=="code_cn0")q.code_cn0=v;
    else if(name=="code_el_pow")q.code_el_pow=v;
    else if(name=="code_robust")q.code_robust=v;
    else if(name=="phase_reopen")q.phase_reopen=(v!=0);
    else if(name=="drop_outlier")q.drop_outlier=v;
    else if(name=="drop_outlier_n")q.drop_outlier_n=(int)v;
    else if(name=="rival_epochs")q.rival_epochs=(int)v;
    else if(name=="rival_span")q.rival_span=v;
    else if(name=="rival_margin")q.rival_margin=v;
    else if(name=="coherent_veto_small")q.coherent_veto_small=v;
    else if(name=="post")q.post=v;
    else if(name=="post_lock_s")q.post_lock_s=v;
    else if(name=="post_share")q.post_share=v;
    else if(name=="post_sum")q.post_sum=v;
    else if(name=="post_loose")q.post_loose=v;
    else if(name=="post_cap")q.post_cap=v;
    else if(name=="post_coh")q.post_coh=v;
    else if(name=="post_k")q.post_k=(int)v;
    else if(name=="post_dof")q.post_dof=v;
    else if(name=="post_n")q.post_n=(int)v;
    else if(name=="post_n_short")q.post_n_short=(int)v;
    else if(name=="post_near")q.post_near=v;
    else if(name=="post_confirm")q.post_confirm=(int)v;
    else if(name=="coh_trim_n")q.coh_trim_n=(int)v;
    else if(name=="coh_trim")q.coh_trim=(v!=0);
    else if(name=="bie")q.bie=(v!=0);
    else if(name=="bie_tail")q.bie_tail=v;
    else if(name=="bie_n")q.bie_n=(int)v;
    else if(name=="bie_coh")q.bie_coh=v;
    else if(name=="bie_gate")q.bie_gate=v;
    else if(name=="bie_apart")q.bie_apart=(v!=0);
    else if(name=="bie_after")q.bie_after=v;
    //(no bie_km since 8 December: BIE goes by the distance guard's max_km)
    else if(name=="bie_best")q.bie_best=v;
    else if(name=="code_bias_sd")q.code_bias_sd=v;
    else if(name=="code_bias_tau")q.code_bias_tau=v;
    else if(name=="code_bias_sd0")q.code_bias_sd0=v;
    else if(name=="code_robust_m")q.code_robust_m=v;
    else if(name=="held_first")q.held_first=(v!=0);
    else if(name=="float_only")q.float_only=(v!=0);
    //(the distance guard: km, at most rtk_max_km_limit whatever is set)
    else if(name=="max_km")q.max_km=v;
    else if(name=="max_km2")q.max_km2=v;
    else if(name=="max_km_back")q.max_km_back=v;
    //(the DD ionosphere left, mm a km of baseline at the zenith: until 8
    //December not one of these names, so --rtk-set iono_ppm=3 was turned
    //down: gnss_postproc warned and ran the default, gnss_receiver refused)
    else if(name=="iono_ppm")q.iono_ppm=v;
    else if(name=="code_cn0_db")q.code_cn0_db=v;
    else if(name=="code_epochs")q.code_epochs=v;
    else if(name=="near_float")q.near_float=v;
    else if(name=="ratio")q.ratio=v;
    else if(name=="phase_cn0")q.phase_cn0=v;
    else if(name=="cn0_mask")q.cn0_mask=v;
    else if(name=="code_cn0_mask")q.code_cn0_mask=v;
    else if(name=="amb_var0")q.amb_var0=v;
    else if(name=="amb_var_code")q.amb_var_code=v;
    else if(name=="band2")q.band2=(v!=0);
    else if(name=="wide_lane")q.wide_lane=(v!=0);
    //(the cascade's wide lanes, from the Melbourne-Wubbena combination)
    else if(name=="wl_mw")q.wl_mw=(v!=0);
    else if(name=="wl_float_success")q.wl_float_success=v;
    else if(name=="wl_batch")q.wl_batch=v;
    else if(name=="wl_min_batches")q.wl_min_batches=(int)v;
    else if(name=="wl_success")q.wl_success=v;
    else if(name=="wl_prior_dof")q.wl_prior_dof=v;
    else if(name=="wl_drop_z")q.wl_drop_z=v;
    else if(name=="wl_frac_max")q.wl_frac_max=v;
    else if(name=="coherent")q.coherent=v;
    else if(name=="coherent_n")q.coherent_n=(int)v;
    else if(name=="coherent_evidence")q.coherent_evidence=v;
    else if(name=="coherent_ratio_min")q.coherent_ratio_min=v;
    else if(name=="coherent_veto")q.coherent_veto=v;
    else if(name=="coherent_veto_few")q.coherent_veto_few=v;
    else if(name=="ratio_success_min")q.ratio_success_min=v;
    else if(name=="coherent_near")q.coherent_near=v;
    else if(name=="coherent_res")q.coherent_res=v;
    else if(name=="ref_bias")q.ref_bias=v;
    else if(name=="ref_bias_n")q.ref_bias_n=(int)v;
    else if(name=="ref_bias_s")q.ref_bias_s=v;
    else if(name=="coherent_few")q.coherent_few=v;
    else if(name=="coherent_few_n")q.coherent_few_n=(int)v;
    else if(name=="coherent_reduce")q.coherent_reduce=v;
    else if(name=="coherent_reduce_n")q.coherent_reduce_n=(int)v;
    else if(name=="coherent_few_ratio")q.coherent_few_ratio=v;
    else if(name=="search_early_n")q.search_early_n=(int)v;
    else if(name=="coherent_rivals")q.coherent_rivals=(int)v;
    else if(name=="coherent_margin")q.coherent_margin=v;
    else if(name=="rival_m")q.rival_m=v;
    else if(name=="rival_variant")q.rival_variant=(int)v;
    else if(name=="confirm_gap")q.confirm_gap=(int)v;
    else if(name=="drop_differing")q.drop_differing=(int)v;
    else if(name=="drop_misfit")q.drop_misfit=v;
    else if(name=="drop_offender")q.drop_offender=(int)v;
    else if(name=="drop_held_offender")q.drop_held_offender=(int)v;
    else if(name=="search")q.search=(v!=0);
    else if(name=="search_h")q.search_h=v;
    else if(name=="search_v")q.search_v=v;
    else if(name=="search_step")q.search_step=v;
    else if(name=="search_every")q.search_every=v;
    else if(name=="search_span")q.search_span=v;
    else if(name=="search_epochs")q.search_epochs=(int)v;
    else if(name=="search_min_epochs")q.search_min_epochs=(int)v;
    else if(name=="search_confirm")q.search_confirm=(int)v;
    else if(name=="search_peak")q.search_peak=v;
    else if(name=="search_margin")q.search_margin=v;
    else if(name=="search_margin_small")q.search_margin_small=v;
    else if(name=="search_n_small")q.search_n_small=(int)v;
    else if(name=="search_min_n")q.search_min_n=(int)v;
    else if(name=="search_far")q.search_far=v;
    else if(name=="search_inlier")q.search_inlier=v;
    else if(name=="search_min_inliers")q.search_min_inliers=(int)v;
    else if(name=="search_sum")q.search_sum=v;
    else if(name=="search_early_after")q.search_early_after=v;
    else if(name=="search_early_peak")q.search_early_peak=v;
    else if(name=="search_early_margin")q.search_early_margin=v;
    else if(name=="search_sum_margin")q.search_sum_margin=v;
    else if(name=="search_held_min")q.search_held_min=(int)v;
    else if(name=="known_coh")q.known_coh=v;
    else if(name=="known_gate")q.known_gate=v;
    else if(name=="known_sd")q.known_sd=v;
    else if(name=="known_box")q.known_box=v;
    else if(name=="known_peak")q.known_peak=v;
    else if(name=="known_peak_v")q.known_peak_v=v;
    else if(name=="known_n")q.known_n=(int)v;
    else if(name=="known_confirm")q.known_confirm=(int)v;
    else if(name=="known_wide_h")q.known_wide_h=v;
    else if(name=="known_wide_v")q.known_wide_v=v;
    else if(name=="known_margin")q.known_margin=v;
    else if(name=="known_share")q.known_share=v;
    else if(name=="search_top")q.search_top=(int)v;
    else if(name=="search_drop")q.search_drop=v;
    else if(name=="search_min_span")q.search_min_span=v;
    else if(name=="search_after")q.search_after=v;
    else if(name=="search_check_h")q.search_check_h=v;
    else if(name=="search_check_v")q.search_check_v=v;
    else if(name=="still_sum_move")q.still_sum_move=v;
    else if(name=="still_sum_epochs")q.still_sum_epochs=(int)v;
    else if(name=="wl_ratio")q.wl_ratio=v;
    else if(name=="min_lock_s")q.min_lock_s=v;
    else if(name=="min_lock_held_s")q.min_lock_held_s=v;
    else if(name=="ref_age")q.ref_age=(v!=0);
    else if(name=="ref_keep_el")q.ref_keep_el=v;
    else if(name=="ref_keep_dl")q.ref_keep_dl=v;
    else if(name=="rejoin_n")q.rejoin_n=(int)v;
    else if(name=="rejoin_frac")q.rejoin_frac=v;
    else if(name=="rejoin_sd")q.rejoin_sd=v;
    else if(name=="rejoin_bad")q.rejoin_bad=v;
    else if(name=="rejoin_bad_el")q.rejoin_bad_el=v;
    else if(name=="rejoin_epochs")q.rejoin_epochs=(int)v;
    else if(name=="rejoin_ca_s")q.rejoin_ca_s=v;
    else if(name=="rejoin_min_s")q.rejoin_min_s=v;
    else if(name=="rejoin_groups")q.rejoin_groups=(int)v;
    else if(name=="rejoin_hold_n")q.rejoin_hold_n=(int)v;
    else if(name=="rejoin_alarm")q.rejoin_alarm=(int)v;
    else if(name=="rejoin_alarm_s")q.rejoin_alarm_s=v;
    else if(name=="elevation_mask")q.elevation_mask=v;
    else if(name=="hold_after")q.hold_after=(int)v;
    else if(name=="hold_after_n")q.hold_after_n=(int)v;
    else if(name=="hold_after_small")q.hold_after_small=(int)v;
    else if(name=="base_band_gate")q.base_band_gate=(v!=0);
    else if(name=="first_ratio")q.first_ratio=v;
    else if(name=="first_share_min")q.first_share_min=v;
    else if(name=="first_share_more_n")q.first_share_more_n=(int)v;
    else if(name=="first_min_na")q.first_min_na=(int)v;
    else if(name=="share_hi")q.share_hi=v;
    else if(name=="share_ratio")q.share_ratio=v;
    else if(name=="share_n")q.share_n=(int)v;
    else if(name=="share_after")q.share_after=v;
    else if(name=="max_age")q.max_age=v;
    else if(name=="kinematic_ratio")q.kinematic_ratio=v;
    else if(name=="kinematic_hold")q.kinematic_hold=(v!=0);
    else if(name=="kinematic_first_ratio")q.kinematic_first_ratio=v;
    else if(name=="still_epochs")q.still_epochs=(int)v;
    else if(name=="still_move")q.still_move=v;
    else if(name=="still_q")q.still_q=v;
    else if(name=="still_q_held")q.still_q_held=v;
    else if(name=="creep_h")q.creep_h=v;
    else if(name=="creep_v")q.creep_v=v;
    else if(name=="creep_n")q.creep_n=(int)v;
    else if(name=="still_gap")q.still_gap=v;
    else if(name=="still_gap_sd")q.still_gap_sd=v;
    else if(name=="still_gap_try")q.still_gap_try=v;
    else if(name=="gap_carry")q.gap_carry=v;
    else if(name=="gap_carry_acc")q.gap_carry_acc=v;
    else if(name=="keep_prev_phase")q.keep_prev_phase=(v!=0);
    else if(name=="kinematic_tdcp")q.kinematic_tdcp=(v!=0);
    else if(name=="tdcp_sd")q.tdcp_sd=v;
    else if(name=="tdcp_max_gap")q.tdcp_max_gap=v;
    else if(name=="phase_gate_ca")q.phase_gate_ca=v;
    else if(name=="fix_res_max")q.fix_res_max=v;
    else if(name=="tdcp_gap_min")q.tdcp_gap_min=(int)v;
    else if(name=="tdcp_gap_drift")q.tdcp_gap_drift=v;
    else if(name=="tropo_sd")q.tropo_sd=v;
    else if(name=="tropo_q")q.tropo_q=v;
    else if(name=="check_hold")q.check_hold=(v!=0);
    else if(name=="check_ratio")q.check_ratio=v;
    else if(name=="check_ratio_only")q.check_ratio_only=(v!=0);
    else if(name=="check_n")q.check_n=(int)v;
    else if(name=="check_float_n")q.check_float_n=(int)v;
    else if(name=="check_float_share")q.check_float_share=v;
    else if(name=="check_float_ratio")q.check_float_ratio=v;
    else if(name=="check_float_differ")q.check_float_differ=(int)v;
    else if(name=="check_float_still")q.check_float_still=(int)v;
    else if(name=="check_float_gap")q.check_float_gap=v;
    else if(name=="inter_system")q.inter_system=(v!=0);
    else if(name=="isb_gal")q.isb_gal=v;
    else if(name=="isb_qzss")q.isb_qzss=v;
    else if(name=="isb_bds")q.isb_bds=v;
    else if(name=="l1c_apart")q.l1c_apart=(v!=0);
    else if(name=="inter_system_mask")q.inter_system_mask=(int)v;
    else if(name=="carry_max")q.carry_max=v;
    else if(name=="carry_still")q.carry_still=v;
    else if(name=="carry_doppler")q.carry_doppler=v;
    else if(name=="code_tau")q.code_tau=v;
    else if(name=="code_white")q.code_white=v;
    else if(name=="code_tau_moving")q.code_tau_moving=v;
    else if(name=="code_slow_sd")q.code_slow_sd=v;
    else if(name=="code_slow_tau")q.code_slow_tau=v;
    else if(name=="phase_tau")q.phase_tau=v;
    else if(name=="iono_tau")q.iono_tau=v;
    else if(name=="iono_white")q.iono_white=v;
    //(the far model, two bands: long_km's)
    else if(name=="long_km")q.long_km=v;
    else if(name=="long_iono_tau")q.long_iono_tau=v;
    else if(name=="long_iono_white")q.long_iono_white=v;
    else if(name=="long_tropo_sd")q.long_tropo_sd=v;
    else if(name=="long_tropo_tau")q.long_tropo_tau=v;
    else if(name=="long_iono_k")q.long_iono_k=v;
    else if(name=="phase_white")q.phase_white=v;
    else if(name=="phase_tau_moving")q.phase_tau_moving=v;
    else if(name=="first_confirm")q.first_confirm=(int)v;
    else if(name=="first_confirm_small")q.first_confirm_small=(int)v;
    else if(name=="first_confirm_n")q.first_confirm_n=(int)v;
    else if(name=="fix_success")q.fix_success=v;
    else return false;
    return true;
}

}
