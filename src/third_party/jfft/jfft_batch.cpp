#include "jfft_batch.h"

#include <cmath>
#include <stdexcept>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

//the butterflies are also built for AVX2 and the CPU's best is picked when
//the program starts (GCC on x86-64 Linux; about 1.5 times as fast as SSE2)
#if defined(__GNUC__)&&!defined(__clang__)&&defined(__x86_64__)&&defined(__linux__)
#define JFFT_BATCH_CLONES __attribute__((target_clones("avx2","default")))
#else
#define JFFT_BATCH_CLONES
#endif

void JFFTBatch::init(int size)
{
    if((size<4)||(size&(size-1)))throw std::invalid_argument("JFFTBatch: the size must be a power of 2, at least 4");
    n=size;
    stages.clear();
    //radix 4 stages from the whole length down, and a last radix 2 stage
    //(no twiddles) for odd powers of 2
    std::vector<int> radices;
    for(int len=n;len>1;)
    {
        Stage st;
        st.radix=((len%4)==0)?4:2;
        st.m=len/st.radix;
        const double w=-2.0*M_PI/len;
        if(st.radix==4)
        {
            st.tw.resize((size_t)6*st.m);
            for(int j=0;j<st.m;j++)
            {
                for(int q=1;q<=3;q++)
                {
                    st.tw[(size_t)6*j+2*(q-1)]=(float)std::cos(w*j*q);
                    st.tw[(size_t)6*j+2*(q-1)+1]=(float)std::sin(w*j*q);
                }
            }
        }
        else
        {
            st.tw.resize((size_t)2*st.m);
            for(int j=0;j<st.m;j++)
            {
                st.tw[(size_t)2*j]=(float)std::cos(w*j);
                st.tw[(size_t)2*j+1]=(float)std::sin(w*j);
            }
        }
        radices.push_back(st.radix);
        stages.push_back(st);
        len/=st.radix;
    }
    //where each output ends up: a sub transform at offset o of length len
    //whose outputs are frequencies base+stride*k puts the sub transform for
    //its outputs radix*k+q in its q-th part
    perm.assign(n,0);
    struct Fill
    {
        const std::vector<int> &r;
        std::vector<int> &perm;
        void go(size_t s,int o,int len,int stride,int base)
        {
            if(len==1)
            {
                perm[o]=base;
                return;
            }
            const int p=r[s],m=len/p;
            for(int q=0;q<p;q++)go(s+1,o+q*m,m,stride*p,base+stride*q);
        }
    };
    Fill f{radices,perm};
    f.go(0,0,n,1,0);
}

JFFT_BATCH_CLONES void JFFTBatch::stage4(const Stage &st,float *re,float *im,int o_begin,int o_end) const
{
    const int m=st.m,len=4*m;
    //(the radix 4 sums: q0=t0+t2, q1=t1-i*t3, q2=t0-t2, q3=t1+i*t3 with
    //t0=a+c, t1=a-c, t2=b+d, t3=b-d; then q_k times w^(jk))
    for(int o=o_begin;o<o_end;o+=len)
    {
        for(int j=0;j<m;j++)
        {
            float *ar=re+(size_t)(o+j)*B,*ai=im+(size_t)(o+j)*B;
            float *br=ar+(size_t)m*B,*bi=ai+(size_t)m*B;
            float *cr=br+(size_t)m*B,*ci=bi+(size_t)m*B;
            float *dr=cr+(size_t)m*B,*di=ci+(size_t)m*B;
            const float *w=st.tw.data()+(size_t)6*j;
            const float w1r=w[0],w1i=w[1],w2r=w[2],w2i=w[3],w3r=w[4],w3i=w[5];
            if(m==1)
            {
                #pragma omp simd
                for(int l=0;l<B;l++)
                {
                    const float t0r=ar[l]+cr[l],t0i=ai[l]+ci[l],t1r=ar[l]-cr[l],t1i=ai[l]-ci[l];
                    const float t2r=br[l]+dr[l],t2i=bi[l]+di[l],t3r=br[l]-dr[l],t3i=bi[l]-di[l];
                    ar[l]=t0r+t2r;ai[l]=t0i+t2i;
                    br[l]=t1r+t3i;bi[l]=t1i-t3r;
                    cr[l]=t0r-t2r;ci[l]=t0i-t2i;
                    dr[l]=t1r-t3i;di[l]=t1i+t3r;
                }
                continue;
            }
            #pragma omp simd
            for(int l=0;l<B;l++)
            {
                const float t0r=ar[l]+cr[l],t0i=ai[l]+ci[l],t1r=ar[l]-cr[l],t1i=ai[l]-ci[l];
                const float t2r=br[l]+dr[l],t2i=bi[l]+di[l],t3r=br[l]-dr[l],t3i=bi[l]-di[l];
                const float q1r=t1r+t3i,q1i=t1i-t3r;
                const float q2r=t0r-t2r,q2i=t0i-t2i;
                const float q3r=t1r-t3i,q3i=t1i+t3r;
                ar[l]=t0r+t2r;ai[l]=t0i+t2i;
                br[l]=q1r*w1r-q1i*w1i;bi[l]=q1r*w1i+q1i*w1r;
                cr[l]=q2r*w2r-q2i*w2i;ci[l]=q2r*w2i+q2i*w2r;
                dr[l]=q3r*w3r-q3i*w3i;di[l]=q3r*w3i+q3i*w3r;
            }
        }
    }
}

JFFT_BATCH_CLONES void JFFTBatch::stage2(const Stage &st,float *re,float *im,int o_begin,int o_end) const
{
    const int m=st.m,len=2*m;
    for(int o=o_begin;o<o_end;o+=len)
    {
        for(int j=0;j<m;j++)
        {
            float *ar=re+(size_t)(o+j)*B,*ai=im+(size_t)(o+j)*B;
            float *br=ar+(size_t)m*B,*bi=ai+(size_t)m*B;
            const float wr=st.tw[(size_t)2*j],wi=st.tw[(size_t)2*j+1];
            #pragma omp simd
            for(int l=0;l<B;l++)
            {
                const float sr=ar[l]+br[l],si=ai[l]+bi[l];
                const float dr=ar[l]-br[l],di=ai[l]-bi[l];
                ar[l]=sr;ai[l]=si;
                br[l]=dr*wr-di*wi;bi[l]=dr*wi+di*wr;
            }
        }
    }
}

void JFFTBatch::run(size_t s,int o,float *re,float *im) const
{
    if(s>=stages.size())return;
    const Stage &st=stages[s];
    const int len=st.radix*st.m;
    //depth first while a sub transform is bigger than the L1 cache (32 kB:
    //256 points of 8), so the later stages work in it rather than the L2
    if((size_t)len*B*2*sizeof(float)<=32768)
    {
        for(size_t k=s;k<stages.size();k++)
        {
            if(stages[k].radix==4)stage4(stages[k],re,im,o,o+len);
            else stage2(stages[k],re,im,o,o+len);
        }
        return;
    }
    if(st.radix==4)stage4(st,re,im,o,o+len);
    else stage2(st,re,im,o,o+len);
    for(int q=0;q<st.radix;q++)run(s+1,o+q*st.m,re,im);
}

void JFFTBatch::fft(float *re,float *im) const
{
    run(0,0,re,im);
}
