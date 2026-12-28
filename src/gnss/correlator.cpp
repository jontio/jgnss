#include "correlator.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

//the reductions vectorize with omp simd (-fopenmp-simd, no OpenMP runtime)
#if defined(__GNUC__)||defined(__clang__)
#define GNSS_SIMD(x) _Pragma(x)
#else
#define GNSS_SIMD(x)
#endif

//The hot loops are built twice on x86-64 with GCC, for AVX2 and for the
//baseline (SSE2), and the CPU's best is picked when the program runs:
//Windows (MinGW) builds too, where target_clones can't be used (it needs
//ifunc, which only ELF has). The two are the same loops (bodies inlined into
//each), so each gives the numbers target_clones' copy for it did. The
//environment variable GNSS_NO_AVX2 (any value) keeps to the baseline, for
//comparing the two
#if defined(__GNUC__)&&!defined(__clang__)&&defined(__x86_64__)
#define GNSS_AVX2_DISPATCH 1
#include <immintrin.h>
#endif
#if defined(__GNUC__)||defined(__clang__)
#define GNSS_HOT static inline __attribute__((always_inline))
#else
#define GNSS_HOT static inline
#endif

namespace gnss {

void BlockCorrelator::set_codes(const std::vector<double> &c_in,const std::vector<double> &d_in)
{
    code.assign(c_in.begin(),c_in.end());
    code_d.assign(d_in.begin(),d_in.end());
    L=(int)code.size();
    //two PRNs long, and the data interleaved with the code. (And 16 floats
    //more: the AVX2 code samples load 8 floats from where the compares load 3)
    code2.assign(2*(size_t)L+16,0.0f);
    for(int i=0;i<2*L;i++)code2[i]=code[i%L];
    pair2.clear();
    if(!code_d.empty())
    {
        pair2.assign(4*(size_t)L+16,0.0f);
        for(int i=0;i<2*L;i++)
        {
            pair2[2*i]=code[i%L];
            pair2[2*i+1]=code_d[i%L];
        }
    }
}

bool BlockCorrelator::uses_avx2()
{
#ifdef GNSS_AVX2_DISPATCH
    static const bool h=[]
    {
        __builtin_cpu_init();
        return __builtin_cpu_supports("avx2")&&!std::getenv("GNSS_NO_AVX2");
    }();
    return h;
#else
    return false;
#endif
}

namespace {
struct FSums
{
    float pr,pi,er,ei,lr,li;
    float dpr,dpi,der,dei,dlr,dli;
    float vepr,vepi,vlpr,vlpi;
};
}

//The code at samples j=0..total-1: table[(int)(base+j*step)-off] (pairs:
//the code and data code interleaved, two floats an entry). A gather a sample
//is slow, but with step under 2/7 (GPS 0.13, Galileo's BOC halves 0.26 at 8
//MS/s) 8 samples span at most 3 entries: those are loaded once and each
//sample picks one with compares, which vectorizes. The offsets are sums in
//double like the gather's (a code phase a hair past a chip's start at a
//sample goes the same way)
GNSS_HOT void code_samples_body(const float *table,bool pairs,double base,double step,int off,int total,float *c,float *d)
{
    const int i00=(int)base;
    const double fr=base-i00;
    const float *t=table+(size_t)(pairs?2:1)*(i00-off);
    int j=0;
    if(step<2.0/7)for(;j+8<=total;j+=8)
    {
        const double s0=fr+(double)j*step;
        const int i0=(int)s0;
        const double g0=s0-i0;
        float *oc=c+j;
        if(pairs)
        {
            const float *q=t+2*i0;
            const float v0=q[0],v1=q[2],v2=q[4],w0=q[1],w1=q[3],w2=q[5];
            float *od=d+j;
            GNSS_SIMD("omp simd")
            for(int l=0;l<8;l++)
            {
                const int k=(int)(g0+(double)l*step);
                oc[l]=(k==0)?v0:((k==1)?v1:v2);
                od[l]=(k==0)?w0:((k==1)?w1:w2);
            }
        }
        else
        {
            const float v0=t[i0],v1=t[i0+1],v2=t[i0+2];
            GNSS_SIMD("omp simd")
            for(int l=0;l<8;l++)
            {
                const int k=(int)(g0+(double)l*step);
                oc[l]=(k==0)?v0:((k==1)?v1:v2);
            }
        }
    }
    for(;j<total;j++)
    {
        const int k=(int)(base+(double)j*step)-off;
        if(pairs)
        {
            c[j]=table[2*k];
            d[j]=table[2*k+1];
        }
        else c[j]=table[k];
    }
}

//sums over samples a..b-1 of a piece, each sample mixed with the rotor (the
//table times the piece's start, cr+i*ci) as it's used. c[j] is the code at
//sample j (so c[j+1] is the early and c[j-1] the late replica, c[j+V] and
//c[j-V] the very early and very late). The mix is in the sums' loop, rather
//than a loop of its own writing the mixed samples out for this one to read
//back: the same arithmetic in the same order (the sums vectorize the same
//way), with half the memory traffic. EL false: the prompt alone (each sum is
//its own reduction, so the prompt's is the same)
template<bool DATA,bool VERY,bool EL>
GNSS_HOT void segment_mixed_body(const float *x,const float *w_r,const float *w_i,float cr,float ci,const float *c,const float *d,int V,int a,int b,FSums &o)
{
    float pr=0,pi=0,er=0,ei=0,lr=0,li=0;
    float dpr=0,dpi=0,der=0,dei=0,dlr=0,dli=0;
    float vepr=0,vepi=0,vlpr=0,vlpi=0;
    GNSS_SIMD("omp simd reduction(+:pr,pi,er,ei,lr,li,dpr,dpi,der,dei,dlr,dli,vepr,vepi,vlpr,vlpi)")
    for(int j=a;j<b;j++)
    {
        const float rr=cr*w_r[j]-ci*w_i[j];
        const float ri=cr*w_i[j]+ci*w_r[j];
        const float ar=x[2*j],ai=x[2*j+1];
        const float r=ar*rr-ai*ri;
        const float i=ar*ri+ai*rr;
        const float cp=c[j];
        pr+=r*cp;
        pi+=i*cp;
        if(EL)
        {
            const float ce=c[j+1],cl=c[j-1];
            er+=r*ce;
            ei+=i*ce;
            lr+=r*cl;
            li+=i*cl;
        }
        if(DATA)
        {
            const float dp=d[j],de=d[j+1],dl=d[j-1];
            dpr+=r*dp;
            dpi+=i*dp;
            der+=r*de;
            dei+=i*de;
            dlr+=r*dl;
            dli+=i*dl;
        }
        if(VERY)
        {
            const float cve=c[j+V],cvl=c[j-V];
            vepr+=r*cve;
            vepi+=i*cve;
            vlpr+=r*cvl;
            vlpi+=i*cvl;
        }
    }
    o={pr,pi,er,ei,lr,li,dpr,dpi,der,dei,dlr,dli,vepr,vepi,vlpr,vlpi};
}

//the baseline's copies
static void code_samples_base(const float *table,bool pairs,double base,double step,int off,int total,float *c,float *d)
{
    code_samples_body(table,pairs,base,step,off,total,c,d);
}
template<bool DATA,bool VERY,bool EL>
static void segment_mixed_base(const float *x,const float *w_r,const float *w_i,float cr,float ci,const float *c,const float *d,int V,int a,int b,FSums &o)
{
    segment_mixed_body<DATA,VERY,EL>(x,w_r,w_i,cr,ci,c,d,V,a,b,o);
}

#ifdef GNSS_AVX2_DISPATCH
//AVX2's: the sums as above, and the code samples with one table permute
//(vpermps) a sample in place of the compares and blends: k=(int)(g0+l*step)
//in double as above (l*step the same products), so each sample picks the
//same entry
template<bool DATA,bool VERY,bool EL>
__attribute__((target("avx2"))) static void segment_mixed_avx2(const float *x,const float *w_r,const float *w_i,float cr,float ci,const float *c,const float *d,int V,int a,int b,FSums &o)
{
    segment_mixed_body<DATA,VERY,EL>(x,w_r,w_i,cr,ci,c,d,V,a,b,o);
}

__attribute__((target("avx2"))) static void code_samples_avx2(const float *table,bool pairs,double base,double step,int off,int total,float *c,float *d)
{
    const int i00=(int)base;
    const double fr=base-i00;
    const float *t=table+(size_t)(pairs?2:1)*(i00-off);
    int j=0;
    if(step<2.0/7)
    {
        const __m256d lo0=_mm256_set_pd(3.0*step,2.0*step,1.0*step,0.0*step);
        const __m256d lo1=_mm256_set_pd(7.0*step,6.0*step,5.0*step,4.0*step);
        const __m256i one=_mm256_set1_epi32(1);
        for(;j+8<=total;j+=8)
        {
            const double s0=fr+(double)j*step;
            const int i0=(int)s0;
            const double g0=s0-i0;
            const __m256d g=_mm256_set1_pd(g0);
            const __m128i k0=_mm256_cvttpd_epi32(_mm256_add_pd(g,lo0));
            const __m128i k1=_mm256_cvttpd_epi32(_mm256_add_pd(g,lo1));
            const __m256i k=_mm256_inserti128_si256(_mm256_castsi128_si256(k0),k1,1);
            if(pairs)
            {
                //(entry k's code at 2k, its data code at 2k+1)
                const __m256 v=_mm256_loadu_ps(t+2*i0);
                const __m256i kc=_mm256_add_epi32(k,k);
                _mm256_storeu_ps(c+j,_mm256_permutevar8x32_ps(v,kc));
                _mm256_storeu_ps(d+j,_mm256_permutevar8x32_ps(v,_mm256_add_epi32(kc,one)));
            }
            else _mm256_storeu_ps(c+j,_mm256_permutevar8x32_ps(_mm256_loadu_ps(t+i0),k));
        }
    }
    for(;j<total;j++)
    {
        const int k=(int)(base+(double)j*step)-off;
        if(pairs)
        {
            c[j]=table[2*k];
            d[j]=table[2*k+1];
        }
        else c[j]=table[k];
    }
}
#endif

static void code_samples(bool avx2,const float *table,bool pairs,double base,double step,int off,int total,float *c,float *d)
{
#ifdef GNSS_AVX2_DISPATCH
    if(avx2)
    {
        code_samples_avx2(table,pairs,base,step,off,total,c,d);
        return;
    }
#else
    (void)avx2;
#endif
    code_samples_base(table,pairs,base,step,off,total,c,d);
}

template<bool DATA,bool VERY,bool EL=true>
static void segment_mixed(bool avx2,const float *x,const float *w_r,const float *w_i,float cr,float ci,const float *c,const float *d,int V,int a,int b,FSums &o)
{
#ifdef GNSS_AVX2_DISPATCH
    if(avx2)
    {
        segment_mixed_avx2<DATA,VERY,EL>(x,w_r,w_i,cr,ci,c,d,V,a,b,o);
        return;
    }
#else
    (void)avx2;
#endif
    segment_mixed_base<DATA,VERY,EL>(x,w_r,w_i,cr,ci,c,d,V,a,b,o);
}

void BlockCorrelator::run(const Input &in)
{
    const int n=in.n;
    const double step=in.code_step;
    const bool data=!code_d.empty();
    const int V=std::max(0,in.very);
    const int P=std::max(1,V);//code samples either side of a piece
    const bool avx2=uses_avx2();
    //(Input::prompt_only: the early and late sums left out)
    const bool el=!(in.prompt_only&&!data&&!V);
    pieces.clear();
    fast.assign((size_t)std::max(in.n_fast,0),cd(0,0));
    early_total=late_total=0;
    if((n<=0)||(L<=0))return;

    //at most one new PRN in a piece
    int chunk=1024;
    int half_prn=(int)(L/step/2)-2*P;
    if(half_prn<chunk)chunk=std::max(16,half_prn);

    //rotor for 0..chunk-1 samples. a recursion in double is good to ~1e-13
    //over 1024 steps
    if((in.carrier_step!=table_step)||(chunk!=table_len))
    {
        wr.resize(chunk);
        wi.resize(chunk);
        const double sr=std::cos(2*PI*in.carrier_step),si=std::sin(2*PI*in.carrier_step);
        double rr=1,ri=0;
        for(int j=0;j<chunk;j++)
        {
            wr[j]=(float)rr;
            wi[j]=(float)ri;
            double t=rr*sr-ri*si;
            ri=rr*si+ri*sr;
            rr=t;
        }
        table_step=in.carrier_step;
        table_len=chunk;
    }
    c.resize(chunk+2*P);
    if(data)cdat.resize(chunk+2*P);

    const int fast_end=(in.n_fast>0)?in.n_fast*in.fast_len:0;
    Piece piece;
    piece.start=0;
    auto add=[&](const FSums &f,int sample)
    {
        cd p(f.pr,f.pi),e(f.er,f.ei),l(f.lr,f.li);
        piece.s.p+=p;
        piece.s.e+=e;
        piece.s.l+=l;
        if(data)
        {
            piece.s.pd+=cd(f.dpr,f.dpi);
            piece.s.ed+=cd(f.der,f.dei);
            piece.s.ld+=cd(f.dlr,f.dli);
        }
        if(V)
        {
            piece.s.ve+=cd(f.vepr,f.vepi);
            piece.s.vl+=cd(f.vlpr,f.vlpi);
        }
        early_total+=e;
        late_total+=l;
        if(sample<fast_end)fast[sample/in.fast_len]+=p;
    };

    for(int k0=0;k0<n;k0+=chunk)
    {
        const int m=std::min(chunk,n-k0);

        //the rotor at the piece's start (the samples are mixed with it and
        //the table in the sums' loop)
        float cr,ci;
        {
            double cyc=(k0+1)*in.carrier_step+in.carrier_phase0;
            cyc-=std::floor(cyc);
            cr=(float)std::cos(2*PI*cyc);
            ci=(float)std::sin(2*PI*cyc);
        }
        const float *xk=reinterpret_cast<const float*>(in.x+k0);

        //code at samples k0-P..k0+m+P-1 (c[j] is sample k0-P+j). the phase is
        //offset by L so it's never negative before sample 0, and the tables
        //are two PRNs long so a piece (less than half a PRN) needs no wrapping
        int wrap=-1;//index into the piece where a new PRN starts, if any
        {
            const int total=m+2*P;
            const double base=in.code_phase0+L+(double)(k0-P)*step;
            const int off=((int)base/L)*L;
            float *cc=c.data();
            if(data)code_samples(avx2,pair2.data(),true,base,step,off,total,cc,cdat.data());
            else code_samples(avx2,code2.data(),false,base,step,off,total,cc,nullptr);
            if((k0==0)&&in.have_prev)
            {
                //sample -1 from the last block's code NCO (the late replica at
                //sample 0, like the Octave)
                c[P-1]=in.code_prev;
                if(data)cdat[P-1]=in.data_code_prev;
            }
            //the first j past the end of the PRN (the same sums as above so
            //exactly where the tables went into the second PRN)
            auto past=[&](int j){return ((int)(base+(double)j*step)-off)>=L;};
            if(past(total-1))
            {
                int lo=0,hi=total-1;//lo before, hi after
                while(hi-lo>1)
                {
                    int mid=(lo+hi)/2;
                    if(past(mid))hi=mid;
                    else lo=mid;
                }
                //sample k0-P+hi starts a new PRN. it's this piece's if it's in
                //k0..k0+m-1, and a PRN starting at sample 0 isn't counted
                //(the caller compares with the last block for that)
                const int s=k0-P+hi;
                if((s>=k0)&&(s<k0+m)&&(s>=1))wrap=s-k0;
            }
        }

        //segments between the new PRN and the fast point boundaries
        const float *cp=c.data()+P;
        const float *dp=data?cdat.data()+P:nullptr;
        const float *wrp=wr.data(),*wip=wi.data();
        int a=0;
        while(a<m)
        {
            if(a==wrap)
            {
                piece.end=k0+a;
                pieces.push_back(piece);
                piece=Piece();
                piece.start=k0+a;
            }
            int b=m;
            if((wrap>a)&&(wrap<b))b=wrap;
            const int s=k0+a;
            if(s<fast_end)
            {
                int next_fast=(s/in.fast_len+1)*in.fast_len;
                if(next_fast-k0<b)b=next_fast-k0;
            }
            FSums f;
            if(data&&V)segment_mixed<true,true>(avx2,xk,wrp,wip,cr,ci,cp,dp,V,a,b,f);
            else if(data)segment_mixed<true,false>(avx2,xk,wrp,wip,cr,ci,cp,dp,V,a,b,f);
            else if(V)segment_mixed<false,true>(avx2,xk,wrp,wip,cr,ci,cp,nullptr,V,a,b,f);
            else if(el)segment_mixed<false,false>(avx2,xk,wrp,wip,cr,ci,cp,nullptr,V,a,b,f);
            else segment_mixed<false,false,false>(avx2,xk,wrp,wip,cr,ci,cp,nullptr,V,a,b,f);
            add(f,s);
            a=b;
        }
        if(k0+m==n)
        {
            last_code=cp[m-1];
            last_data_code=data?dp[m-1]:0;
        }
    }
    piece.end=n;
    pieces.push_back(piece);
    {
        double u=in.code_phase0+L+(double)(n-1)*step;
        last_code_phase=u-std::floor(u/L)*L;
        if(last_code_phase>=L)last_code_phase-=L;
    }
}

}
