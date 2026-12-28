#include "acquisition.h"
#include "fast_search.h"
#include "octave_compat.h"
#include "prn_block_nco.h"
#include "search_2d.h"
#include "signal_def.h"
#include "thread_pool.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>
#include <stdexcept>

namespace gnss {

AcquisitionSettings AcquisitionSettings::defaults(System system)
{
    AcquisitionSettings s;
    if(system==System::Galileo)
    {
        s.prns_per_correlation=1;
        s.number_of_blocks=2;
    }
    else
    {
        s.prns_per_correlation=5;
        s.number_of_blocks=6;
    }
    return s;
}

//detected signals are the outliers, more than 3 scaled median absolute
//deviations above the median (isoutlier in matlab)
static void pick_outliers(System system,AcquisitionResult &result)
{
    const double ac=1.482602218505602;//-1/(sqrt(2)*erfcinv(3/2))
    double med=octave_median(result.correlation);
    std::vector<double> dev(result.correlation.size());
    for(size_t k=0;k<dev.size();k++)dev[k]=std::abs(result.correlation[k]-med);
    double mad=octave_median(dev);
    std::vector<int> svs;
    for(int sv=1;sv<=(int)result.correlation.size();sv++)if((result.correlation[sv-1]-med)>3*ac*mad)svs.push_back(sv);
    //strongest first
    std::stable_sort(svs.begin(),svs.end(),[&](int a,int b){return result.correlation[a-1]>result.correlation[b-1];});
    result.detected.clear();
    for(int sv:svs)
    {
        SatId id;
        id.system=system;
        id.prn=sv;
        result.detected.push_back(id);
    }
}

size_t acquisition_samples_needed(double Fs,System system,const AcquisitionSettings &settings)
{
    const SignalDef &sig=signal_for(system);
    return (size_t)(Fs/sig.prns_per_second)*settings.prns_per_correlation*settings.number_of_blocks;
}

AcquisitionResult find_detectable_svs_fast(const std::complex<float> *samples,size_t n,double Fs,System system,const AcquisitionSettings &settings,ParallelFor *pool)
{
    const SignalDef &sig=signal_for(system);
    const int samples_per_correlation=(int)(Fs/sig.prns_per_second)*settings.prns_per_correlation;
    if(n<acquisition_samples_needed(Fs,system,settings))throw std::runtime_error("not enough signal for the search");
    AcquisitionResult result;
    result.correlation.assign(sig.max_search_prn,0);
    result.best_freq.assign(sig.max_search_prn,0);
    result.best_chip.assign(sig.max_search_prn,1);
    result.best_corr.assign(sig.max_search_prn,0);
    result.best_block_offset.assign(sig.max_search_prn,0);
    auto one=[&](int i)
    {
        int sv=i+1;
        FastSearch fs;
        fs.setup(sig,sv,sig.has_pilot&&settings.use_pilot,Fs,samples_per_correlation,settings.max_freq_offset_to_try_in_hz);
        fs.set_window(settings.center_freq_offset_in_hz,settings.max_freq_offset_to_try_in_hz);
        double abs_corr_sum=0;
        for(int m=0;m<settings.number_of_blocks;m++)
        {
            fs.search(samples+(size_t)samples_per_correlation*m);
            abs_corr_sum+=fs.correlation;
            if(fs.correlation>result.best_corr[i])
            {
                result.best_corr[i]=fs.correlation;
                result.best_freq[i]=fs.frequency_offset_in_hz;
                result.best_chip[i]=fs.chip_offset_in_samples;
                result.best_block_offset[i]=(long long)samples_per_correlation*m;
            }
        }
        result.correlation[sv-1]=abs_corr_sum;
    };
    if(pool)pool->run(sig.max_search_prn,one);
    else for(int i=0;i<sig.max_search_prn;i++)one(i);
    pick_outliers(system,result);
    return result;
}

AcquisitionResult find_detectable_svs(WavIqReader &reader,System system,const AcquisitionSettings &settings,const std::function<void(const std::string&)> &log)
{
    const SignalDef &sig=signal_for(system);
    const double Fs=reader.sample_rate();
    const int samples_per_prn=(int)(Fs/sig.prns_per_second);
    const int samples_per_correlation=samples_per_prn*settings.prns_per_correlation;
    if((settings.start_sample-1+(long long)samples_per_correlation*settings.number_of_blocks)>reader.total_samples())throw std::runtime_error("not enough signal for the search");

    //read the blocks once
    std::vector<std::vector<cd>> blocks(settings.number_of_blocks);
    for(int m=0;m<settings.number_of_blocks;m++)
    {
        if(!reader.read(settings.start_sample+(long long)samples_per_correlation*m,samples_per_correlation,blocks[m]))throw std::runtime_error("can't read the wav file");
    }

    // prn nco
    PrnBlockNco prn_nco;
    prn_nco.block_len=samples_per_correlation;
    prn_nco.Fs=Fs;

    // 2d search
    Search2D search_2d;
    search_2d.Fs=Fs;
    search_2d.max_freq_offset_to_try_in_hz=settings.max_freq_offset_to_try_in_hz;

    AcquisitionResult result;
    const int max_sv=sig.max_search_prn;
    result.correlation.assign(max_sv,0);
    for(int sv=1;sv<=max_sv;sv++)
    {
        //set sv number to try
        prn_nco.set_prn(sig.code(sv,sig.has_pilot&&settings.use_pilot));
        prn_nco.phase=0;
        prn_nco.frequency=sig.chips_per_ms;
        search_2d.set_prn_block(prn_nco.next(),samples_per_prn);

        //look through a few blocks and add them up.
        //we know we can get a big reduction in corr so this will help
        //to avoid that issue.
        double abs_corr_sum=0;
        for(int m=0;m<settings.number_of_blocks;m++)
        {
            search_2d.search(blocks[m]);
            abs_corr_sum=abs_corr_sum+search_2d.correlation;
        }

        //print and save corr to array
        if(log)
        {
            char buf[64];
            snprintf(buf,sizeof(buf),"sv=%d corr=%f",sv,abs_corr_sum);
            log(buf);
        }
        result.correlation[sv-1]=abs_corr_sum;
    }

    pick_outliers(system,result);
    return result;
}

static std::string fmt_floor(int searched,int found,double floor,int kept)
{
    char b[200];
    snprintf(b,sizeof(b),"(%d of the %d PRNs searched were found: the noise isn't like noise, so only the %d above %.2f, standing out from the rest, are kept)",found,searched,kept,floor);
    return b;
}

std::vector<std::vector<NoncoherentSearch::Result>> sky_peaks(const NoncoherentSearch &ns,ParallelFor *pool,const std::vector<bool> &skip,const std::atomic<bool> *stop)
{
    typedef NoncoherentSearch::Result R;
    const int n=ns.signal().max_search_prn;
    const bool cross=ns.signal().signal==Signal::L1CA;
    std::vector<std::vector<R>> peaks(n);
    auto one=[&](int i)
    {
        if((i<(int)skip.size())&&skip[i])return;
        if(stop&&stop->load())return;
        peaks[i]=ns.peaks(i+1,ns.settings().center_hz,ns.settings().half_width_hz,cross?4:1);
    };
    if(pool)pool->run(n,one);
    else for(int i=0;i<n;i++)one(i);
    return peaks;
}

std::vector<NoncoherentSearch::Result> sky_select(const NoncoherentSearch &ns,const std::vector<std::vector<NoncoherentSearch::Result>> &peaks,
                                                  const std::vector<bool> &skip,const std::vector<NoncoherentSearch::Result> &interferers,
                                                  const std::function<void(const std::string&)> &log,SkyNoise *noise)
{
    typedef NoncoherentSearch::Result R;
    if(noise)*noise=SkyNoise();
    const int n=(int)peaks.size();
    const bool cross=ns.signal().signal==Signal::L1CA;
    //strongest first: a peak a chosen satellite (or another signal found) at
    //least 10 dB stronger explains (with half as much again for the
    //prediction being a little low) gives way to its PRN's next
    const double thr=ns.threshold();
    std::vector<R> chosen;
    std::vector<size_t> at(n,0);
    std::vector<char> done(n,0);
    while(true)
    {
        int bi=-1;
        double bp=-1;
        for(int i=0;i<n;i++)
        {
            if(done[i])continue;
            while((at[i]<peaks[i].size())&&!peaks[i][at[i]].detected)at[i]++;
            if(at[i]>=peaks[i].size())
            {
                done[i]=1;
                continue;
            }
            if(peaks[i][at[i]].power>bp)
            {
                bp=peaks[i][at[i]].power;
                bi=i;
            }
        }
        if(bi<0)break;
        const R &c=peaks[bi][at[bi]];
        double xc=0;
        if(cross)
        {
            for(const R &st:chosen)if(st.power>=10*c.power)xc=std::max(xc,1.5*ns.cross_snr(st,c));
            for(const R &st:interferers)if(st.power>=10*c.power)xc=std::max(xc,1.5*ns.cross_snr(st,c));
        }
        if(c.stat-xc<thr)
        {
            at[bi]++;
            continue;
        }
        chosen.push_back(c);
        done[bi]=1;
    }
    //(with more than half the PRNs searched still detected, the noise isn't
    //like noise: an RSP1A capture had every GPS PRN's best peak at k kHz plus
    //566 Hz, the cross-correlations of a strong QZSS satellite (when the
    //search didn't have QZSS codes). At most 12 or so of 32 GPS PRNs can be
    //in view, so then only those standing out from the PRNs' peaks as a
    //whole are kept: over their median by 5 times their spread)
    int searched=0;
    std::vector<double> best;
    for(int i=0;i<n;i++)
    {
        if((i<(int)skip.size())&&skip[i])continue;
        searched++;
        if(!peaks[i].empty())best.push_back(peaks[i][0].stat);
    }
    if((searched>=8)&&(2*(int)chosen.size()>searched)&&(best.size()>=8))
    {
        std::vector<double> v=best;
        std::nth_element(v.begin(),v.begin()+v.size()/2,v.end());
        const double med=v[v.size()/2];
        for(double &x:v)x=std::abs(x-med);
        std::nth_element(v.begin(),v.begin()+v.size()/2,v.end());
        const double floor=med+5*1.4826*v[v.size()/2];
        std::vector<R> kept;
        for(const R &c:chosen)if(c.stat>floor)kept.push_back(c);
        if(log)log(fmt_floor(searched,(int)chosen.size(),floor,(int)kept.size()));
        chosen.swap(kept);
        if(noise)
        {
            noise->not_noise=true;
            noise->median=med;
            noise->floor=floor;
        }
    }
    return chosen;
}

std::vector<NoncoherentSearch::Result> search_sky(const NoncoherentSearch &ns,ParallelFor *pool,const std::vector<bool> &skip,const std::function<void(const std::string&)> &log,
                                                  SkyNoise *noise,const std::atomic<bool> *stop)
{
    return sky_select(ns,sky_peaks(ns,pool,skip,stop),skip,{},log,noise);
}

std::vector<NoncoherentSearch::Result> search_predicted(const NoncoherentSearch &ns,const std::vector<SearchWindow> &windows,
                                                        const std::vector<NoncoherentSearch::Result> &chosen,
                                                        const std::vector<NoncoherentSearch::Result> &interferers,
                                                        const SkyNoise *noise,double false_alarm)
{
    typedef NoncoherentSearch::Result R;
    const bool cross=ns.signal().signal==Signal::L1CA;
    const int max_prn=ns.signal().max_search_prn;
    double thr=ns.threshold(false_alarm);
    if(noise&&noise->not_noise&&std::isfinite(noise->median))thr=std::max(thr,noise->median);
    //each window's highest few peaks (a PRN once; not one chosen already)
    std::set<int> have;
    for(const R &c:chosen)have.insert(c.prn);
    std::vector<std::vector<R>> peaks;
    for(const SearchWindow &w:windows)
    {
        if((w.prn<1)||(w.prn>max_prn)||!(w.half_hz>0)||have.count(w.prn))continue;
        have.insert(w.prn);
        peaks.push_back(ns.peaks(w.prn,w.center_hz,w.half_hz,cross?4:1));
    }
    //strongest first, as sky_select: a peak that a satellite 10 dB or more
    //stronger explains (chosen, found here or another signal; with half as
    //much again for the prediction being a little low) gives way to its
    //PRN's next
    std::vector<R> known=chosen;
    known.insert(known.end(),interferers.begin(),interferers.end());
    std::vector<R> found;
    std::vector<size_t> at(peaks.size(),0);
    std::vector<char> done(peaks.size(),0);
    while(true)
    {
        int bi=-1;
        double bp=-1;
        for(size_t i=0;i<peaks.size();i++)
        {
            if(done[i])continue;
            while((at[i]<peaks[i].size())&&!(peaks[i][at[i]].stat>thr))at[i]++;
            if(at[i]>=peaks[i].size())
            {
                done[i]=1;
                continue;
            }
            if(peaks[i][at[i]].power>bp)
            {
                bp=peaks[i][at[i]].power;
                bi=(int)i;
            }
        }
        if(bi<0)break;
        R c=peaks[bi][at[bi]];
        double xc=0;
        if(cross)for(const R &st:known)if(st.power>=10*c.power)xc=std::max(xc,1.5*ns.cross_snr(st,c));
        if(c.stat-xc<thr)
        {
            at[bi]++;
            continue;
        }
        c.detected=true;
        found.push_back(c);
        known.push_back(c);
        done[bi]=1;
    }
    return found;
}

std::vector<NoncoherentSearch::Result> search_ca_others(const NoncoherentSearch &ns,ParallelFor *pool,const std::vector<int> &prns,double center_hz,double half_width_hz,
                                                        const std::vector<NoncoherentSearch::Result> &gps)
{
    typedef NoncoherentSearch::Result R;
    std::vector<std::vector<R>> peaks(prns.size());
    auto one=[&](int i)
    {
        if(cacode_prn_ok(prns[i]))peaks[i]=ns.peaks(prns[i],center_hz,half_width_hz,4);
    };
    if(pool)pool->run((int)prns.size(),one);
    else for(int i=0;i<(int)prns.size();i++)one(i);
    //strongest first, as sky_select
    const double thr=ns.threshold(1e-4);
    std::vector<R> chosen;
    std::vector<size_t> at(prns.size(),0);
    std::vector<char> done(prns.size(),0);
    while(true)
    {
        int bi=-1;
        double bp=-1;
        for(size_t i=0;i<prns.size();i++)
        {
            if(done[i])continue;
            while((at[i]<peaks[i].size())&&!(peaks[i][at[i]].stat>thr))at[i]++;
            if(at[i]>=peaks[i].size())
            {
                done[i]=1;
                continue;
            }
            if(peaks[i][at[i]].power>bp)
            {
                bp=peaks[i][at[i]].power;
                bi=(int)i;
            }
        }
        if(bi<0)break;
        const R &c=peaks[(size_t)bi][at[(size_t)bi]];
        double xc=0;
        for(const R &st:gps)if(st.power>=10*c.power)xc=std::max(xc,1.5*ns.cross_snr(st,c));
        for(const R &st:chosen)if(st.power>=10*c.power)xc=std::max(xc,1.5*ns.cross_snr(st,c));
        if(c.stat-xc<thr)
        {
            at[(size_t)bi]++;
            continue;
        }
        chosen.push_back(c);
        done[(size_t)bi]=1;
    }
    return chosen;
}

bool oscillator_window(const std::vector<NoncoherentSearch::Result> &found,double tuner,double max_doppler,double &lo,double &hi)
{
    lo=-INFINITY;
    hi=INFINITY;
    for(const NoncoherentSearch::Result &r:found)
    {
        const double d=tuner-r.freq;
        lo=std::max(lo,d-max_doppler);
        hi=std::min(hi,d+max_doppler);
    }
    return !found.empty()&&(lo<=hi);
}

Consensus consensus(std::vector<double> v,double tol,int min_n)
{
    Consensus c;
    v.erase(std::remove_if(v.begin(),v.end(),[](double x){return !std::isfinite(x);}),v.end());
    c.of=(int)v.size();
    if(v.empty())return c;
    std::sort(v.begin(),v.end());
    //the most within 2 tol of each other (the tighter of equals)
    size_t best_i=0,best_j=0;
    for(size_t i=0,j=0;i<v.size();i++)
    {
        if(j<i)j=i;
        while((j+1<v.size())&&(v[j+1]-v[i]<=2*tol))j++;
        if(((j-i)>(best_j-best_i))||(((j-i)==(best_j-best_i))&&(v[j]-v[i]<v[best_j]-v[best_i])))
        {
            best_i=i;
            best_j=j;
        }
    }
    //its median, and those within tol of that
    const size_t n0=best_j-best_i+1;
    const double med=((n0%2)?v[best_i+n0/2]:0.5*(v[best_i+n0/2-1]+v[best_i+n0/2]));
    std::vector<double> g;
    for(double x:v)if(std::abs(x-med)<=tol)g.push_back(x);
    const size_t m=g.size();
    c.value=(m%2)?g[m/2]:0.5*(g[m/2-1]+g[m/2]);
    c.n=(int)m;
    for(double x:g)c.spread=std::max(c.spread,std::abs(x-c.value));
    c.ok=(c.n>=min_n)&&(2*c.n>c.of);
    return c;
}

OscVelocity osc_velocity_fit(const std::vector<std::array<double,3>> &rows,double tol,int min_n,double max_speed)
{
    OscVelocity f;
    const double lambda=299792458.0/1575.42e6;
    std::vector<std::array<double,3>> r;
    for(const auto &x:rows)if(std::isfinite(x[2]))r.push_back(x);
    f.of=(int)r.size();
    const size_t n=r.size();
    if(n<3)return f;
    //(a x = d: x the offset and the velocity over lambda)
    auto solve3=[](double A[3][3],double b[3],double x[3])->bool
    {
        double M[3][4];
        for(int i=0;i<3;i++){for(int j=0;j<3;j++)M[i][j]=A[i][j];M[i][3]=b[i];}
        for(int c=0;c<3;c++)
        {
            int p=c;
            for(int i=c+1;i<3;i++)if(std::abs(M[i][c])>std::abs(M[p][c]))p=i;
            if(std::abs(M[p][c])<1e-6)return false;
            for(int j=0;j<4;j++)std::swap(M[c][j],M[p][j]);
            for(int i=0;i<3;i++)if(i!=c)
            {
                const double k=M[i][c]/M[c][c];
                for(int j=c;j<4;j++)M[i][j]-=k*M[c][j];
            }
        }
        for(int i=0;i<3;i++)x[i]=M[i][3]/M[i][i];
        return true;
    };
    auto res=[&](const double x[3],size_t i){return r[i][2]-(x[0]+r[i][0]*x[1]+r[i][1]*x[2]);};
    auto fits=[&](const double x[3],std::vector<size_t> &in,double &ss)
    {
        in.clear();
        ss=0;
        for(size_t i=0;i<n;i++)
        {
            const double e=res(x,i);
            if(std::abs(e)<=tol)
            {
                in.push_back(i);
                ss+=e*e;
            }
        }
    };
    double best[3]={0,0,0};
    size_t best_n=0;
    double best_ss=INFINITY;
    std::vector<size_t> in;
    for(size_t a=0;a<n;a++)for(size_t b=a+1;b<n;b++)for(size_t c=b+1;c<n;c++)
    {
        double A[3][3]={{1,r[a][0],r[a][1]},{1,r[b][0],r[b][1]},{1,r[c][0],r[c][1]}},d[3]={r[a][2],r[b][2],r[c][2]},x[3];
        if(!solve3(A,d,x))continue;
        if(std::hypot(x[1],x[2])*lambda>max_speed)continue;
        double ss;
        fits(x,in,ss);
        if((in.size()>best_n)||((in.size()==best_n)&&(ss<best_ss)))
        {
            best_n=in.size();
            best_ss=ss;
            for(int k=0;k<3;k++)best[k]=x[k];
        }
    }
    if(best_n<3)return f;
    //(least squares over those that fit, twice)
    double x[3]={best[0],best[1],best[2]};
    for(int it=0;it<2;it++)
    {
        double ss;
        fits(x,in,ss);
        if(in.size()<3)return f;
        double A[3][3]={{0}},b[3]={0,0,0};
        for(size_t i:in)
        {
            const double h[3]={1,r[i][0],r[i][1]};
            for(int j=0;j<3;j++){b[j]+=h[j]*r[i][2];for(int k=0;k<3;k++)A[j][k]+=h[j]*h[k];}
        }
        double y[3];
        if(!solve3(A,b,y))break;
        for(int k=0;k<3;k++)x[k]=y[k];
    }
    double ss;
    fits(x,in,ss);
    f.osc=x[0];
    f.v[0]=x[1]*lambda;
    f.v[1]=x[2]*lambda;
    f.n=(int)in.size();
    f.rms=in.empty()?0:std::sqrt(ss/(double)in.size());
    f.ok=(f.n>=min_n)&&(2*f.n>f.of)&&(std::hypot(f.v[0],f.v[1])<=max_speed);
    return f;
}

bool oscillator_bound(const std::vector<NoncoherentSearch::Result> &found,double tuner,double max_doppler,int min_n,double &lo,double &hi,int *n_out)
{
    std::vector<double> x;
    for(const NoncoherentSearch::Result &r:found)x.push_back(tuner-r.freq);
    std::sort(x.begin(),x.end());
    size_t bi=0,bj=0;
    for(size_t i=0,j=0;i<x.size();i++)
    {
        if(j<i)j=i;
        while((j+1<x.size())&&(x[j+1]-x[i]<=2*max_doppler))j++;
        if((j-i)>(bj-bi))
        {
            bi=i;
            bj=j;
        }
    }
    const int n=x.empty()?0:(int)(bj-bi+1);
    if(n_out)*n_out=n;
    if(x.empty()||(n<min_n)||(2*n<=(int)x.size()))return false;
    lo=x[bj]-max_doppler;
    hi=x[bi]+max_doppler;
    return lo<=hi;
}

}
