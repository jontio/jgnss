#include "ppp_ar.h"
#include "rtk.h"

#include <algorithm>
#include <cmath>

namespace gnss {

double ppp_ar_tau(const std::vector<double> &x,int max_lag)
{
    const size_t n=x.size();
    if(n<4)return 1;
    double m=0;
    for(double v:x)m+=v;
    m/=(double)n;
    double var=0;
    for(double v:x)var+=(v-m)*(v-m);
    var/=(double)n;
    if(!(var>0))return 1;
    double sum=0;
    const int lmax=std::min(max_lag,(int)n-2);
    for(int l=1;l<=lmax;l++)
    {
        double c=0;
        for(size_t i=0;i+(size_t)l<n;i++)c+=(x[i]-m)*(x[i+(size_t)l]-m);
        const double rho=c/(double)n/var;
        if(rho<0.05)break;
        sum+=rho;
    }
    return 1+2*sum;
}

double ppp_ar_tau0(const std::vector<double> &x,int max_lag)
{
    const size_t n=x.size();
    if(n<4)return 1;
    double var=0;
    for(double v:x)var+=v*v;
    var/=(double)n;
    if(!(var>0))return 1;
    double sum=0;
    const int lmax=std::min(max_lag,(int)n-2);
    for(int l=1;l<=lmax;l++)
    {
        double c=0;
        for(size_t i=0;i+(size_t)l<n;i++)c+=x[i]*x[i+(size_t)l];
        const double rho=c/(double)n/var;
        if(rho<0.05)break;
        sum+=rho;
    }
    return 1+2*sum;
}

PppArMw ppp_ar_mw(const std::vector<double> &mw,double outlier_sd)
{
    PppArMw r;
    std::vector<double> v;
    for(double x:mw)if(std::isfinite(x))v.push_back(x);
    auto stats=[&](double &mean,double &sd)
    {
        mean=0;
        for(double x:v)mean+=x;
        mean/=(double)v.size();
        double ss=0;
        for(double x:v)ss+=(x-mean)*(x-mean);
        sd=(v.size()>1)?std::sqrt(ss/(double)(v.size()-1)):0.0;
    };
    if(v.empty())return r;
    double mean=0,sd=0;
    stats(mean,sd);
    //(twice: the values beyond outlier_sd sds of the mean go, in time order kept)
    for(int pass=0;(pass<2)&&(v.size()>=3)&&(sd>0);pass++)
    {
        std::vector<double> keep;
        for(double x:v)if(std::fabs(x-mean)<=outlier_sd*sd)keep.push_back(x);
        if(keep.size()==v.size()||keep.size()<3)break;
        v.swap(keep);
        stats(mean,sd);
    }
    r.n=(int)v.size();
    r.mean=mean;
    r.sd=sd;
    r.tau=ppp_ar_tau(v);
    const double neff=(double)r.n/r.tau;
    r.sigma=(neff>0)?sd/std::sqrt(neff):NAN;
    return r;
}

double ppp_ar_circular_mean(const std::vector<double> &v,const std::vector<double> &w,double *resultant)
{
    double s=0,c=0,ws=0;
    for(size_t i=0;i<v.size();i++)
    {
        const double wi=(i<w.size())?w[i]:1.0;
        if(!std::isfinite(v[i])||!(wi>0))continue;
        s+=wi*std::sin(2*M_PI*v[i]);
        c+=wi*std::cos(2*M_PI*v[i]);
        ws+=wi;
    }
    if(resultant)*resultant=(ws>0)?std::sqrt(s*s+c*c)/ws:0.0;
    if(!(ws>0))return NAN;
    double m=std::atan2(s,c)/(2*M_PI);
    if(m<=-0.5)m+=1;
    return m;
}

double ppp_ar_widelanes(std::vector<PppArWlArc> &arcs,double max_dev,double max_sigma)
{
    //(the fraction from the precise arcs, then again from those of them
    //within max_dev of the first: one arc a third of a cycle off, as a
    //receiver's satellite-specific code bias makes, would otherwise pull
    //every other arc's deviation)
    double frac=NAN;
    for(int pass=0;pass<2;pass++)
    {
        std::vector<double> v,w;
        for(const PppArWlArc &a:arcs)
        {
            if(!std::isfinite(a.mean)||!std::isfinite(a.sigma)||(a.sigma>max_sigma))continue;
            if(pass==1)
            {
                const double d=a.mean-frac;
                if(std::fabs(d-std::round(d))>max_dev)continue;
            }
            v.push_back(a.mean);
            const double s=std::max(a.sigma,1e-3);
            w.push_back(1/(s*s));
        }
        if(v.empty())break;
        frac=ppp_ar_circular_mean(v,w);
    }
    for(PppArWlArc &a:arcs)
    {
        a.fixed=false;
        if(!std::isfinite(frac)||!std::isfinite(a.mean))
        {
            a.dev=NAN;
            continue;
        }
        a.nwl=std::lround(a.mean-frac);
        a.dev=a.mean-frac-(double)a.nwl;
        a.fixed=(std::fabs(a.dev)<=max_dev)&&std::isfinite(a.sigma)&&(a.sigma<=max_sigma);
    }
    return frac;
}

std::vector<PppArEdge> ppp_ar_tree(const std::vector<PppArSpan> &arcs,double min_overlap)
{
    const int n=(int)arcs.size();
    std::vector<PppArEdge> edges;
    if(n<2)return edges;
    auto ov=[&](int i,int j){return std::max(0.0,std::min(arcs[i].t1,arcs[j].t1)-std::max(arcs[i].t0,arcs[j].t0));};
    std::vector<char> in(n,0);
    int left=n;
    while(left>0)
    {
        //(a component's root: the arc outside overlapping the others most)
        int root=-1;
        double best=-1;
        for(int i=0;i<n;i++)
        {
            if(in[i])continue;
            double s=0;
            for(int j=0;j<n;j++)if((j!=i)&&!in[j]&&(ov(i,j)>=min_overlap))s+=ov(i,j);
            if(s>best){best=s;root=i;}
        }
        in[root]=1;
        left--;
        for(;;)
        {
            int bi=-1,bj=-1;
            double bo=-1;
            for(int j=0;j<n;j++)
            {
                if(in[j])continue;
                for(int i=0;i<n;i++)
                {
                    if(!in[i])continue;
                    const double o=ov(i,j);
                    if((o>=min_overlap)&&(o>bo)){bo=o;bi=i;bj=j;}
                }
            }
            if(bj<0)break;
            in[bj]=1;
            left--;
            PppArEdge e;
            e.a=bj;
            e.b=bi;
            e.overlap=bo;
            edges.push_back(e);
        }
    }
    return edges;
}

//(the inverse of a small symmetric positive definite matrix by Cholesky;
//false if it isn't)
static bool spd_inverse_small(int n,const std::vector<double> &Q,std::vector<double> &inv)
{
    std::vector<double> L(Q);
    for(int j=0;j<n;j++)
    {
        double d=L[(size_t)j*n+j];
        for(int k=0;k<j;k++)d-=L[(size_t)j*n+k]*L[(size_t)j*n+k];
        if(!(d>0))return false;
        d=std::sqrt(d);
        L[(size_t)j*n+j]=d;
        for(int i=j+1;i<n;i++)
        {
            double s=L[(size_t)i*n+j];
            for(int k=0;k<j;k++)s-=L[(size_t)i*n+k]*L[(size_t)j*n+k];
            L[(size_t)i*n+j]=s/d;
        }
    }
    inv.assign((size_t)n*n,0.0);
    std::vector<double> z(n),x(n);
    for(int c=0;c<n;c++)
    {
        for(int i=0;i<n;i++)
        {
            double s=(i==c)?1.0:0.0;
            for(int k=0;k<i;k++)s-=L[(size_t)i*n+k]*z[k];
            z[i]=s/L[(size_t)i*n+i];
        }
        for(int i=n-1;i>=0;i--)
        {
            double s=z[i];
            for(int k=i+1;k<n;k++)s-=L[(size_t)k*n+i]*x[k];
            x[i]=s/L[(size_t)i*n+i];
        }
        for(int i=0;i<n;i++)inv[(size_t)i*n+c]=x[i];
    }
    return true;
}

//(one search with partial fixing over the candidates cand of in (in.a and
//in.Q, n x n): out.ok with the subset fixed and its integers)
static PppArNlOut nl_round(const PppArNlIn &in,std::vector<int> cand,const PppArOpts &o)
{
    PppArNlOut out;
    const int n=(int)in.a.size();
    out.candidates=(int)cand.size();
    for(;;)
    {
        const int m=(int)cand.size();
        if(m==0)
        {
            out.why=out.dropped?"no narrow lane passed the tests":"no narrow lane is precise enough to search";
            return out;
        }
        std::vector<double> a(m),Q((size_t)m*m);
        for(int i=0;i<m;i++)
        {
            a[i]=in.a[cand[i]];
            for(int j=0;j<m;j++)Q[(size_t)i*m+j]=in.Q[(size_t)cand[i]*n+cand[j]];
        }
        std::vector<double> F,s;
        if(!lambda(m,2,a,Q,F,s))
        {
            out.why="the search failed (the covariance isn't positive definite)";
            return out;
        }
        out.ratio=(s[0]>0)?s[1]/s[0]:1e9;
        out.success=lambda_success(m,Q);
        if((out.ratio>=o.ratio)&&(out.success>=o.success))
        {
            out.ok=true;
            out.index=cand;
            out.value.resize(m);
            for(int i=0;i<m;i++)out.value[i]=std::lround(F[(size_t)i*2+0]);
            return out;
        }
        if((o.max_drop>=0)&&(out.dropped>=o.max_drop))
        {
            out.why="the narrow lanes failed the ratio or success-rate test";
            return out;
        }
        //(which one goes. A short success rate is a precision problem: the
        //largest conditional variance goes. A short ratio is a consistency
        //one: the floats aren't all near their best integers, and the SD
        //furthest from its own in sigmas goes, the one a half cycle off
        //(that the second best flips) or a biased one (that makes the best's
        //own distance large). The design's "largest conditional variance"
        //alone was measured on one day not to touch the SDs that
        //failed the ratio: 0.13 to 0.5 cycles off at sigmas of 0.03)
        std::vector<double> qi;
        if(!spd_inverse_small(m,Q,qi))
        {
            out.why="the narrow lanes' covariance isn't positive definite";
            return out;
        }
        int count[3]={0,0,0};
        for(int i=0;i<m;i++)
        {
            const int sy=in.system[cand[i]];
            if((sy>=0)&&(sy<3))count[sy]++;
        }
        const bool by_ratio=(out.success>=o.success)&&!o.drop_by_variance;
        int pick=-1;
        double pv=-1,pel=1e9,pov=1e300;
        for(int i=0;i<m;i++)
        {
            const int sy=in.system[cand[i]];
            if((sy>=0)&&(sy<3)&&(count[sy]<=o.min_keep))continue;
            const double v=by_ratio?std::fabs(a[i]-F[(size_t)i*2+0])/std::sqrt(Q[(size_t)i*m+i])
                                   :1.0/qi[(size_t)i*m+i];
            const double el=in.el.empty()?0.0:in.el[cand[i]];
            const double ov=in.overlap.empty()?0.0:in.overlap[cand[i]];
            //(the largest; equal ones to the lowest elevation, then the
            //shortest overlap)
            const bool better=(v>pv*(1+1e-9))||
                              ((std::fabs(v-pv)<=1e-9*pv)&&((el<pel)||((el==pel)&&(ov<pov))));
            if((pick<0)||better)
            {
                pick=i;
                pv=v;
                pel=el;
                pov=ov;
            }
        }
        if(pick<0)
        {
            out.why="the narrow lanes failed the tests with none left to drop";
            return out;
        }
        cand.erase(cand.begin()+pick);
        out.dropped++;
    }
}

PppArNlOut ppp_ar_narrowlanes(const PppArNlIn &in,const PppArOpts &o)
{
    PppArNlOut out;
    const int n=(int)in.a.size();
    std::vector<char> fixed((size_t)n,0);
    std::vector<long> fval((size_t)n,0);
    //(the floats of this round: the first the input's, then the ones not
    //yet fixed conditioned on those that are)
    PppArNlIn cur=in;
    double success=1;
    for(int round=0;round<o.max_rounds;round++)
    {
        std::vector<int> cand;
        for(int i=0;i<n;i++)
        {
            if(fixed[(size_t)i])continue;
            const double q=cur.Q[(size_t)i*n+i];
            if(!std::isfinite(cur.a[i])||!std::isfinite(q)||!(q>0)||(std::sqrt(q)>o.nl_sigma))continue;
            //(the float itself near its integer, PRIDE's decision; and a
            //conditioned float rounding to that same integer)
            const double frac=in.a[i]-std::round(in.a[i]);
            if((o.nl_dev>0)&&(o.nl_dev<0.5)&&(std::fabs(frac)>o.nl_dev))continue;
            if(std::lround(cur.a[i])!=std::lround(in.a[i]))continue;
            cand.push_back(i);
        }
        if(round==0)out.candidates=(int)cand.size();
        if(cand.empty())
        {
            if(round==0)out.why="no narrow lane is precise enough to search";
            break;
        }
        const PppArNlOut r=nl_round(cur,cand,o);
        out.dropped+=r.dropped;
        if(round==0)
        {
            out.ratio=r.ratio;
            out.success=r.success;
        }
        if(!r.ok)
        {
            if(round==0)out.why=r.why;
            break;
        }
        //(a further round's set passed its own ratio and success rate: the
        //result's are the weakest ratio and the product of the rates)
        out.ratio=round?std::min(out.ratio,r.ratio):r.ratio;
        success*=r.success;
        out.success=success;
        for(size_t k=0;k<r.index.size();k++)
        {
            fixed[(size_t)r.index[k]]=1;
            fval[(size_t)r.index[k]]=r.value[k];
        }
        out.rounds=round+1;
        //(the rest conditioned on all fixed so far, from the input's floats:
        //a_R - Q_RF Q_FF^-1 (a_F - z_F), Q_RR - Q_RF Q_FF^-1 Q_FR. Fixing a
        //set pins the position and troposphere they share)
        std::vector<int> F,R;
        for(int i=0;i<n;i++)(fixed[(size_t)i]?F:R).push_back(i);
        if(R.empty())break;
        const int nf=(int)F.size();
        std::vector<double> QFF((size_t)nf*nf),QFFi;
        for(int i=0;i<nf;i++)
            for(int j=0;j<nf;j++)QFF[(size_t)i*nf+j]=in.Q[(size_t)F[i]*n+F[j]];
        if(!spd_inverse_small(nf,QFF,QFFi))break;
        std::vector<double> d(nf);
        for(int i=0;i<nf;i++)d[i]=in.a[F[i]]-(double)fval[(size_t)F[i]];
        //(G = Q_RF Q_FF^-1, row per remaining SD)
        std::vector<double> G((size_t)R.size()*nf,0.0);
        for(size_t r2=0;r2<R.size();r2++)
            for(int j=0;j<nf;j++)
            {
                double s=0;
                for(int k=0;k<nf;k++)s+=in.Q[(size_t)R[r2]*n+F[k]]*QFFi[(size_t)k*nf+j];
                G[r2*nf+j]=s;
            }
        for(int i=0;i<n;i++)cur.a[i]=NAN;
        for(size_t r2=0;r2<R.size();r2++)
        {
            double s=0;
            for(int j=0;j<nf;j++)s+=G[r2*nf+j]*d[j];
            cur.a[R[r2]]=in.a[R[r2]]-s;
            for(size_t c2=0;c2<R.size();c2++)
            {
                double t=0;
                for(int j=0;j<nf;j++)t+=G[r2*nf+j]*in.Q[(size_t)F[j]*n+R[c2]];
                cur.Q[(size_t)R[r2]*n+R[c2]]=in.Q[(size_t)R[r2]*n+R[c2]]-t;
            }
        }
    }
    for(int i=0;i<n;i++)
        if(fixed[(size_t)i])
        {
            out.index.push_back(i);
            out.value.push_back(fval[(size_t)i]);
        }
    out.ok=!out.index.empty();
    return out;
}

double ppp_ar_step(const std::vector<double> &r,int window,int *at)
{
    const int n=(int)r.size();
    if(at)*at=-1;
    if((window<1)||(n<2*window))return 0;
    std::vector<double> S((size_t)n+1,0.0);
    for(int i=0;i<n;i++)S[(size_t)i+1]=S[(size_t)i]+r[(size_t)i];
    double best=0;
    for(int j=window;j<=n-window;j++)
    {
        const double before=(S[(size_t)j]-S[(size_t)(j-window)])/(double)window;
        const double after=(S[(size_t)(j+window)]-S[(size_t)j])/(double)window;
        const double d=after-before;
        if(std::fabs(d)>std::fabs(best))
        {
            best=d;
            if(at)*at=j;
        }
    }
    return best;
}

std::string ppp_ar_block(const std::string &t)
{
    auto has=[&](const char *s){return t.find(s)!=std::string::npos;};
    if(has("BLOCK III"))return "III";
    if(has("BLOCK IIF"))return "IIF";
    if(has("BLOCK IIR"))return "IIR";
    if(has("BLOCK IIA"))return "IIA";
    if(has("GALILEO-1"))return "IOV";
    if(has("GALILEO-2"))return "FOC";
    if(has("GALILEO-0"))return "GIOVE";
    if(has("CAST"))return "CAST";
    if(has("SECM"))return "SECM";
    return t;
}

}
