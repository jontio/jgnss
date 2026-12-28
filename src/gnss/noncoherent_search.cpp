#include "noncoherent_search.h"
#include "octave_compat.h"
#include "thread_pool.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace gnss {

static const double L1_HZ=1575.42e6;

static long long floor_div(long long a,long long b)
{
    long long q=a/b;
    if((a%b!=0)&&((a<0)!=(b<0)))q--;
    return q;
}

int NoncoherentSearch::fft_len_for(const SignalDef &sig,double Fs)
{
    const double want=(sig.boc?4.096e6:2.048e6)/sig.prns_per_second;//(BOC(1,1): both lobes)
    const int spp=(int)std::lround(Fs/sig.prns_per_second);
    int L=4;
    while((2*L<=spp)&&(2*L<=want+0.5))L*=2;
    return L;
}

size_t NoncoherentSearch::samples_needed(const SignalDef &sig,double Fs,const Settings &s)
{
    const size_t spp=(size_t)std::lround(Fs/sig.prns_per_second);
    return spp*(size_t)std::max(1,s.coherent_prns)*(size_t)std::max(1,s.blocks);
}

//the loops over the batches are also built for AVX2 and the CPU's best is
//picked when the program starts (as JFFTBatch)
#if defined(__GNUC__)&&!defined(__clang__)&&defined(__x86_64__)&&defined(__linux__)
#define NC_CLONES __attribute__((target_clones("avx2","default")))
#else
#define NC_CLONES
#endif

static const int B=JFFTBatch::B;

//a batch's input: for each of the B blocks side by side (lane l), point p is
//conj(x)*C[p] (x the block's bin for the frequency's shift) times
//exp(i*ph[l]*a), a the signed frequency of point p: the code Doppler's move
//of the correlation in that block, put back
NC_CLONES static void fill_batch(float *re,float *im,const float *sre,const float *sim,long long e0,long long mp,const float *cr,const float *ci,int Lc,const double *ph)
{
    float rr[B],ri[B],wr[B],wi[B];
    for(int l=0;l<B;l++)
    {
        wr[l]=(float)std::cos(ph[l]);
        wi[l]=(float)std::sin(ph[l]);
        rr[l]=1;
        ri[l]=0;
    }
    for(int p=0;p<Lc;p++)
    {
        const long long a=(p<Lc/2)?p:p-Lc;
        if(((p&511)==0)||(p==Lc/2))
        {
            //(the rotors exactly again now and then)
            for(int l=0;l<B;l++)
            {
                rr[l]=(float)std::cos(ph[l]*(double)a);
                ri[l]=(float)std::sin(ph[l]*(double)a);
            }
        }
        const float *xr=sre+e0+a*mp,*xi=sim+e0+a*mp;
        const float c_r=cr[p],c_i=ci[p];
        float *o_r=re+(size_t)p*B,*o_i=im+(size_t)p*B;
        #pragma omp simd
        for(int l=0;l<B;l++)
        {
            const float yr=xr[l]*c_r+xi[l]*c_i;
            const float yi=xr[l]*c_i-xi[l]*c_r;
            o_r[l]=yr*rr[l]-yi*ri[l];
            o_i[l]=yr*ri[l]+yi*rr[l];
            const float nr=rr[l]*wr[l]-ri[l]*wi[l];
            ri[l]=rr[l]*wi[l]+ri[l]*wr[l];
            rr[l]=nr;
        }
    }
}

NC_CLONES static void add_power(float *accv,const float *re,const float *im,size_t n)
{
    #pragma omp simd
    for(size_t i=0;i<n;i++)accv[i]+=re[i]*re[i]+im[i]*im[i];
}

void NoncoherentSearch::prepare(const SignalDef &sig_,double Fs_,const Settings &s,const cf *samples,size_t n,ParallelFor *pool)
{
    sig=&sig_;
    set=s;
    Fs=Fs_;
    {
        //(the code spectra kept are for the last signal and rate)
        std::lock_guard<std::mutex> lock(replica_mutex);
        replicas.clear();
    }
    L_full=(int)std::lround(Fs/sig->prns_per_second);
    K=std::max(1,s.coherent_prns);
    M=std::max(1,s.blocks);
    Mp=(M+B-1)/B*B;
    N_full=K*L_full;
    Lc=s.fft_len;
    if((Lc<4)||(Lc>L_full)||(Lc&(Lc-1)))throw std::invalid_argument("NoncoherentSearch: fft_len must be a power of 2 and at most a PRN's samples");
    bfft.init(Lc);
    codes=(s.data_too&&sig->has_pilot)?2:1;
    if(n<samples_needed(*sig,Fs,s))throw std::invalid_argument("NoncoherentSearch: not enough samples");
    T_block=(double)K/sig->prns_per_second;
    hz_per_bin=Fs/N_full;
    s_lo=(int)std::floor((s.center_hz-s.half_width_hz)/hz_per_bin);
    s_hi=(int)std::ceil((s.center_hz+s.half_width_hz)/hz_per_bin);
    //shift s uses bins K*a-s for a in -Lc/2..Lc/2-1: with s=K*q+t that's
    //residue (K-t)%K, row a-q-(t>0)
    j0=-Lc/2-floor_div(s_hi,K)-1;
    const long long j_max=Lc/2-1-floor_div(s_lo,K);
    rows=(int)(j_max-j0+1);
    spec_re.assign((size_t)K*rows*Mp,0.0f);
    spec_im.assign((size_t)K*rows*Mp,0.0f);
    //each block over its own noise power (the samples' mean power: the
    //signals are far under the noise), so the sums' statistics hold when the
    //noise power changes between blocks: an SDR's AGC settling just after it
    //starts, a gain step, a burst of interference. (Blanked blocks stay zero)
    block_power.assign(M,0.0);
    auto one=[&](int m)
    {
        std::vector<cd> x(N_full);
        const cf *in=samples+(size_t)m*N_full;
        double pw=0;
        for(int k=0;k<N_full;k++)
        {
            x[k]=cd(in[k]);
            pw+=std::norm(x[k]);
        }
        pw/=N_full;
        block_power[m]=pw;
        const double scale=(pw>0)?1/std::sqrt(pw):0;
        for(cd &v:x)v*=scale;
        JFFT f;
        f.init_mixed_radix(N_full);
        f.fft(x.data(),N_full);
        for(int r=0;r<K;r++)
        {
            for(int j=0;j<rows;j++)
            {
                long long b=((long long)K*(j+j0)+r)%N_full;
                if(b<0)b+=N_full;
                const size_t e=((size_t)r*rows+j)*Mp+m;
                spec_re[e]=(float)x[(size_t)b].real();
                spec_im[e]=(float)x[(size_t)b].imag();
            }
        }
    };
    if(pool)pool->run(M,one);
    else for(int m=0;m<M;m++)one(m);
    //(the amplitudes in the results are back in the samples' units)
    double sum=0;
    int used=0;
    for(double pw:block_power)if(pw>0)
    {
        sum+=pw;
        used++;
    }
    amp_scale=used?std::sqrt(sum/used):1;
}

std::shared_ptr<const NoncoherentSearch::Spectrum> NoncoherentSearch::replica(int prn,bool pilot) const
{
    const std::pair<int,bool> key(prn,pilot);
    {
        std::lock_guard<std::mutex> lock(replica_mutex);
        auto it=replicas.find(key);
        if(it!=replicas.end())return it->second;
    }
    //(worked out outside the lock: two threads asking for the same one at
    //once both work it out, the same numbers, and the first kept is used)
    auto s=std::make_shared<Spectrum>();
    replica_fft(prn,pilot,*s);
    std::lock_guard<std::mutex> lock(replica_mutex);
    return replicas.emplace(key,std::move(s)).first->second;
}

void NoncoherentSearch::replica_fft(int prn,bool pilot,Spectrum &out) const
{
    //one PRN at the full rate as the channels make it, and the bins within
    //Lc/2 of its centre in FFT order
    const std::vector<double> code=sig->code(prn,pilot);
    const double chips_per_sample=sig->chips_per_ms/(Fs/1000);
    std::vector<cd> c(L_full);
    for(int j=0;j<L_full;j++)c[j]=code[(size_t)std::fmod(std::floor(j*chips_per_sample),(double)sig->prn_len)];
    JFFT f;
    f.init_mixed_radix(L_full);
    f.fft(c.data(),L_full);
    out.re.resize(Lc);
    out.im.resize(Lc);
    for(int a=0;a<Lc;a++)
    {
        const cd v=(a<Lc/2)?c[a]:c[L_full-Lc+a];
        out.re[a]=(float)v.real();
        out.im[a]=(float)v.imag();
    }
}

NoncoherentSearch::Result NoncoherentSearch::search(int prn) const
{
    return search(prn,set.center_hz,set.half_width_hz);
}

NoncoherentSearch::Result NoncoherentSearch::search(int prn,double f_center,double f_half_width) const
{
    std::vector<Result> p=peaks(prn,f_center,f_half_width,1);
    if(p.empty())
    {
        Result r;
        r.prn=prn;
        return r;
    }
    return p[0];
}

std::vector<NoncoherentSearch::Result> NoncoherentSearch::peaks(int prn,double f_center,double f_half_width,int max_peaks) const
{
    std::vector<Result> out;
    if(!sig||spec_re.empty())return out;
    //the codes' spectra. Not conjugated: with the conjugate of the signal's
    //a forward FFT gives the conjugate of the correlation (Lc times it), and
    //only its size matters
    std::shared_ptr<const Spectrum> C[2];
    C[0]=replica(prn,sig->has_pilot);
    if(codes==2)C[1]=replica(prn,false);
    const int a_lo=std::max(s_lo,(int)std::floor((f_center-f_half_width)/hz_per_bin));
    const int a_hi=std::min(s_hi,(int)std::ceil((f_center+f_half_width)/hz_per_bin));
    if(a_lo>a_hi)return out;
    std::vector<float> re((size_t)Lc*B),im((size_t)Lc*B),accv((size_t)Lc*B);
    //the sum of shift s's blocks at every code phase of the first block
    //(by position in bfft's output order)
    auto bin_sum=[&](int s,std::vector<double> &acc)
    {
        std::fill(accv.begin(),accv.end(),0.0f);
        const double f=s*hz_per_bin;
        //the code's rate is (1+(tuner-f)/L1) times the nominal (as the
        //channels' carrier aiding), so a code epoch comes (tuner-f)/L1 of a
        //block's samples sooner each block: dk samples of the correlation
        const double dk=(f-set.tuner_hz)/L1_HZ*((double)K*Lc);
        const long long q=floor_div(s,K);
        const int t=(int)(s-q*K);
        const int r=t?K-t:0;
        const long long base=-q-(t?1:0)-j0;
        const long long e_row=((long long)r*rows+base)*Mp;
        for(int c=0;c<codes;c++)
        {
            for(int m0=0;m0<M;m0+=B)
            {
                //moving block m's correlation on by m*dk is a phase of
                //-2*pi*a*m*dk/Lc at frequency a
                double ph[B];
                for(int l=0;l<B;l++)ph[l]=-2*PI*(double)(m0+l)*dk/Lc;
                fill_batch(re.data(),im.data(),spec_re.data(),spec_im.data(),e_row+m0,Mp,C[c]->re.data(),C[c]->im.data(),Lc,ph);
                bfft.fft(re.data(),im.data());
                add_power(accv.data(),re.data(),im.data(),accv.size());
            }
        }
        acc.resize(Lc);
        for(int p=0;p<Lc;p++)
        {
            double v=0;
            for(int l=0;l<B;l++)v+=accv[(size_t)p*B+l];
            acc[p]=v;
        }
    };
    auto mean_of=[&](const std::vector<double> &acc)
    {
        double sum=0;
        for(double v:acc)sum+=v;
        return sum/Lc;
    };

    //the code phases at the output positions, and the positions of them
    const std::vector<int> &kat=bfft.order();
    std::vector<int> pos(Lc);
    for(int p=0;p<Lc;p++)pos[kat[p]]=p;
    //the peaks: the few highest of every bin (a few code phases apart), the
    //same peak in the next bin (its frequency between them) counted once
    struct Peak
    {
        double stat,acc;
        int s,p;
        double minus,plus;//the neighbouring bins at the same code phase (-1 not yet)
        double early,late;//the code phases either side in its bin
    };
    const int keep=std::max(1,max_peaks);
    std::vector<Peak> best;
    const int apart=3;//search samples (about 1.5 GPS chips)
    auto close_k=[&](int k1,int k2){int d=std::abs(k1-k2);d=std::min(d,Lc-d);return d<=apart;};
    std::vector<double> acc,prev;
    std::vector<double> floors;
    floors.reserve(a_hi-a_lo+1);
    std::vector<char> taken(Lc);
    for(int s=a_lo;s<=a_hi;s++)
    {
        bin_sum(s,acc);
        const double fl=mean_of(acc);
        floors.push_back(fl);
        for(Peak &pk:best)if(pk.s==s-1)pk.plus=acc[pk.p];
        if(fl<=0)
        {
            prev.swap(acc);
            continue;
        }
        //this bin's highest few
        std::fill(taken.begin(),taken.end(),0);
        for(int c=0;c<keep;c++)
        {
            int pm=-1;
            double mx=-1;
            for(int p=0;p<Lc;p++)if(!taken[p]&&(acc[p]>mx)){mx=acc[p];pm=p;}
            if(pm<0)break;
            const int km=kat[pm];
            for(int d=-apart;d<=apart;d++)taken[pos[((km+d)%Lc+Lc)%Lc]]=1;
            Peak np{mx/fl,mx,s,pm,(s>a_lo)?prev[pm]:-1.0,-1.0,acc[pos[(km+Lc-1)%Lc]],acc[pos[(km+1)%Lc]]};
            //the same peak as one kept from the last bin: the higher one
            bool merged=false;
            for(Peak &pk:best)
            {
                if((std::abs(pk.s-s)<=1)&&close_k(kat[pk.p],km))
                {
                    if(np.stat>pk.stat)pk=np;
                    merged=true;
                    break;
                }
            }
            if(!merged)best.push_back(np);
            std::sort(best.begin(),best.end(),[](const Peak &x,const Peak &y){return x.stat>y.stat;});
            if((int)best.size()>keep+2)best.resize(keep+2);
        }
        prev.swap(acc);
    }
    if((int)best.size()>keep)best.resize(keep);
    //the noise floor from all the bins (a strong signal's own sidelobes
    //raise its bin's)
    std::vector<double> fs=floors;
    std::nth_element(fs.begin(),fs.begin()+fs.size()/2,fs.end());
    const double gfloor=fs[fs.size()/2];
    const double n=(double)terms();
    const double thr=threshold();
    for(Peak &pk:best)
    {
        //(the neighbours of a peak at the end of the range)
        if((pk.minus<0)&&(pk.s-1>=s_lo))
        {
            bin_sum(pk.s-1,acc);
            pk.minus=acc[pk.p];
        }
        if((pk.plus<0)&&(pk.s+1<=s_hi))
        {
            bin_sum(pk.s+1,acc);
            pk.plus=acc[pk.p];
        }
        Result res;
        res.prn=prn;
        const double e0=std::max(0.0,pk.acc-gfloor);
        //between the bins: a tone u bins from a bin's centre has sinc(u)^2
        //of its power there and sinc(1-u)^2 in the next, so the square
        //root of their ratio is u/(1-u)
        double u=0;
        if(e0>0)
        {
            const double em=std::max(0.0,pk.minus-gfloor),ep=std::max(0.0,pk.plus-gfloor);
            const double rho=std::sqrt(std::max(em,ep)/e0);
            u=std::min(0.5,rho/(1+rho));
            if(em>ep)u=-u;
        }
        res.stat=std::max(0.0,pk.stat);
        res.freq=(pk.s+u)*hz_per_bin;
        //the code phase between the samples: the correlation's sides are
        //straight (BPSK: a triangle; for BOC near enough over a sample),
        //so from the size of the peak and its neighbours
        const int k=kat[pk.p];
        double dkf=0;
        {
            const double a0=std::sqrt(std::max(0.0,pk.acc-gfloor));
            const double am=std::sqrt(std::max(0.0,pk.early-gfloor)),ap=std::sqrt(std::max(0.0,pk.late-gfloor));
            const double lo=std::min(am,ap);
            if(a0>lo)dkf=std::max(-0.5,std::min(0.5,0.5*(ap-am)/(a0-lo)));
        }
        res.code_phase=octave_mod(((double)k+dkf)*L_full/Lc,(double)L_full);
        res.chip=(int)(std::llround(res.code_phase)%L_full)+1;
        res.corr=amp_scale*std::sqrt(e0/n)/((double)N_full*L_full);
        res.power=e0/n;
        res.noise=gfloor/n;
        const double snr=std::max(1e-6,e0/std::max(gfloor,1e-300));//per block and code
        res.cn0=10*std::log10(snr/T_block*(sig->has_pilot?2:1));
        res.detected=res.stat>thr;
        out.push_back(res);
    }
    return out;
}

double NoncoherentSearch::cross_snr(const Result &st,const Result &w) const
{
    if(!sig||(w.noise<=0))return 0;
    //with the codes repeating every PRN, a frequency difference of m PRN
    //rates moves one's spectrum m bins (of a PRN's spectrum) along the
    //other's. The correlation of code p at code phase k (search samples)
    //with code s at its phase ds is sum over a of
    //C_s[a]*exp(-2i*pi*a*ds/L)*conj(C_p[a+m])*exp(2i*pi*(a+m)*k/Lc), for
    //every k with one FFT (of the conjugate, as only the size matters)
    const double rate=sig->prns_per_second;
    const int m=(int)std::lround((w.freq-st.freq)/rate);
    const double resid=(w.freq-st.freq)-m*rate;
    const std::shared_ptr<const Spectrum> S=replica(st.prn,sig->has_pilot);
    const std::shared_ptr<const Spectrum> P=replica(w.prn,sig->has_pilot);
    auto at=[&](const Spectrum &s,int a){const int p=(a<0)?a+Lc:a;return cd(s.re[p],s.im[p]);};
    std::vector<cd> x(Lc,cd(0,0));
    double den=0;
    const double ds=st.code_phase;
    for(int a=-Lc/2;a<Lc/2;a++)
    {
        const cd cs=at(*S,a);
        den+=std::norm(cs);
        const int b=a+m;
        if((b<-Lc/2)||(b>=Lc/2))continue;
        const double th=-2*PI*(double)a*ds/L_full;
        //(at FFT position b, conjugated for the forward FFT)
        x[(b<0)?b+Lc:b]=std::conj(cs*std::conj(at(*P,b))*cd(std::cos(th),std::sin(th)));
    }
    if(den<=0)return 0;
    JFFT f;
    f.init_mixed_radix(Lc);
    f.fft(x.data(),Lc);
    const long long kw=std::llround(w.code_phase*Lc/L_full);
    double best=0;
    for(int d=-1;d<=1;d++)best=std::max(best,std::norm(x[(size_t)(((kw+d)%Lc+Lc)%Lc)]));
    //(and the part of a bin they are apart over a block, less the search's
    //quarter bin)
    const double x0=PI*std::max(0.0,std::abs(resid)-0.25*hz_per_bin)*T_block;
    const double sinc=(x0<1e-9)?1:std::sin(x0)/x0;
    return best/(den*den)*sinc*sinc*st.power/w.noise;
}

//the chance a sum of n unit exponentials is more than x: exp(-x) times the
//sum over k<n of x^k/k!, in logs (x is up to a few hundred)
static double gamma_tail(int n,double x)
{
    if(x<=0)return 1;
    std::vector<double> l(n);
    double lt=0,lmax=0;
    for(int k=0;k<n;k++)
    {
        if(k)lt+=std::log(x/k);
        l[k]=lt;
        lmax=std::max(lmax,lt);
    }
    double s=0;
    for(int k=0;k<n;k++)s+=std::exp(l[k]-lmax);
    return std::exp(lmax+std::log(s)-x);
}

double NoncoherentSearch::threshold(double false_alarm) const
{
    //(on noise the neighbouring code phases, half a chip apart or less, are
    //close enough to independent: the largest of a PRN's search is as the
    //largest of that many independent cells; twice as many, as GPS's
    //largest has a little longer a tail)
    return threshold(false_alarm,2*(double)Lc*(double)bins());
}

double NoncoherentSearch::threshold(double false_alarm,double cells) const
{
    const int n=terms();
    cells=std::max(1.0,cells);
    double lo=1,hi=100;
    for(int it=0;it<60;it++)
    {
        const double t=0.5*(lo+hi);
        if(cells*gamma_tail(n,n*t)>false_alarm)lo=t;
        else hi=t;
    }
    return hi;
}

}
