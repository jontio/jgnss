#include "fast_search.h"

#include <cmath>
#include <stdexcept>

namespace gnss {

int FastSearch::decimation_for(const SignalDef &sig,double Fs,int samples_per_prn)
{
    //aim for about 4 samples a chip for GPS (2 loses weak satellites) and 8
    //for Galileo (the BOC(1,1) correlation peak is narrow so decimating at
    //8Ms/s loses weak ones)
    double chips_per_s=sig.boc?1.023e6*8:1.023e6*4;
    int D=(int)std::lround(Fs/chips_per_s);
    if(D<1)D=1;
    while((D>1)&&(samples_per_prn%D))D--;
    return D;
}

void FastSearch::setup(const SignalDef &sig,int prn,bool pilot,double Fs,int len,double max_freq_offset_to_try_in_hz,int decimation)
{
    const int samples_per_prn=(int)std::lround(Fs/sig.prns_per_second);
    if(len%samples_per_prn)throw std::invalid_argument("FastSearch: block must be a whole number of prns");
    D=(decimation>0)?decimation:decimation_for(sig,Fs,samples_per_prn);
    if(samples_per_prn%D)throw std::invalid_argument("FastSearch: decimation must divide the samples per prn");
    block_len=len;
    const int n=len/D;
    const int L=samples_per_prn/D;

    //replica at the low rate. each low rate sample is the average of D full
    //rate samples so sample it in the middle of them
    std::vector<double> code=sig.code(prn,pilot);
    const double chips_per_sample=sig.chips_per_ms/(Fs/1000);
    std::vector<double> replica(n);
    for(int j=0;j<n;j++)
    {
        double phase=(j*(double)D+(D-1)/2.0)*chips_per_sample;
        replica[j]=code[(size_t)std::fmod(std::floor(phase),(double)sig.prn_len)];
    }
    s2d.Fs=Fs/D;
    s2d.max_freq_offset_to_try_in_hz=max_freq_offset_to_try_in_hz;
    s2d.center_freq_offset_in_hz=0;
    premix=0;
    Fs_full=Fs;
    half_width=max_freq_offset_to_try_in_hz;
    dec.resize(n);
    split=flip_proof&&pilot&&(n==L);
    this->L=L;
    if(split)
    {
        fft_2L.init_mixed_radix(2*L);
        R2.assign(2*L,cd(0,0));
        for(int j=0;j<L;j++)R2[j]=replica[j];
        fft_2L.fft(R2.data(),2*L);
        for(cd &v:R2)v=std::conj(v);
        S2.resize(2*L);
        Y2.resize(2*L);
        half_bins=false;
        return;
    }
    s2d.set_prn_block(replica,L);
    //(BeiDou B1C's search block is one 10 ms prn: its 100 Hz bins can leave
    //the carrier 50 Hz out, where the channel's 10 ms points lose 4 dB and
    //its carrier search (+-50 Hz) can't tell; so a second search half a bin
    //over)
    half_bins=sig.search_half_bins;
}

void FastSearch::set_window(double center,double half_width)
{
    //the signal is mixed down by the centre before it's averaged down, so
    //the averaging (a low pass) doesn't take out signals far from 0 Hz (an
    //SDR tuned well away from L1), and the 2D search is about 0
    premix=center;
    s2d.center_freq_offset_in_hz=0;
    s2d.max_freq_offset_to_try_in_hz=half_width;
    this->half_width=half_width;
}

void FastSearch::search(const cf *signal)
{
    search_at(signal,premix);
    if(!half_bins)return;
    const double f1=frequency_offset_in_hz,c1=correlation;
    const int k1=chip_offset_in_samples;
    search_at(signal,premix+0.5*Fs_full/block_len);
    if(correlation<c1)
    {
        frequency_offset_in_hz=f1;
        correlation=c1;
        chip_offset_in_samples=k1;
    }
}

void FastSearch::search_at(const cf *signal,double premix)
{
    const int n=block_len/D;
    if(premix==0)
    {
        for(int j=0;j<n;j++)
        {
            cd s=0;
            for(int d=0;d<D;d++)s+=cd(signal[j*D+d]);
            dec[j]=s;
        }
    }
    else
    {
        //mixed with exp(2i*pi*premix*k/Fs) (the channels' convention: a
        //frequency offset is what the samples are mixed with), the rotor
        //exact every 1024 samples
        const double step=premix/Fs_full;
        const cd w(std::cos(2*PI*step),std::sin(2*PI*step));
        cd r=1;
        for(int j=0;j<n;j++)
        {
            cd s=0;
            for(int d=0;d<D;d++)
            {
                const int k=j*D+d;
                if((k&1023)==0)
                {
                    double c=k*step;
                    c-=std::floor(c);
                    r=cd(std::cos(2*PI*c),std::sin(2*PI*c));
                }
                s+=cd(signal[k])*r;
                r*=w;
            }
            dec[j]=s;
        }
    }
    if(split)
    {
        search_split();
        frequency_offset_in_hz+=premix;
        return;
    }
    s2d.search(dec);
    frequency_offset_in_hz=s2d.frequency_offset_in_hz+premix;
    chip_offset_in_samples=(s2d.chip_offset_in_samples-1)*D+1;
    correlation=s2d.correlation/D;
}

void FastSearch::search_split()
{
    //The signal (one prn, L samples) and the replica zero padded to 2L: the
    //circular correlation's lag t is the part of the signal from t on
    //against the replica's start (the prn that starts at t), and lag t+L
    //the part before t against the replica's end (the prn before it). The
    //secondary code's chip can change at t: sum or difference, whichever
    //is bigger. Frequency shifts are bins of Fs/(2L), as Search2D's (the
    //samples mixed with the frequency)
    const int M=2*L;
    for(int j=0;j<L;j++)S2[j]=dec[j];
    for(int j=L;j<M;j++)S2[j]=0;
    fft_2L.fft(S2.data(),M);
    const double hz_per_bin=(Fs_full/D)/M;
    const int smax=(int)std::ceil(half_width/hz_per_bin);
    double best2=-1;
    int best_s=0,best_t=0;
    for(int s=-smax;s<=smax;s++)
    {
        long long idx=(-(long long)s)%M;
        if(idx<0)idx+=M;
        for(int a=0;a<M;a++)
        {
            Y2[a]=S2[idx]*R2[a];
            if(++idx>=M)idx=0;
        }
        fft_2L.fft(Y2.data(),M,JFFT::INVERSE);
        for(int t=0;t<L;t++)
        {
            const cd after=Y2[t],before=Y2[t+L];
            const double v2=std::max(std::norm(before+after),std::norm(before-after));
            if(v2>best2)
            {
                best2=v2;
                best_s=s;
                best_t=t;
            }
        }
    }
    //(JFFT's inverse is scaled by 1/M, so these are plain sums over the
    //samples: the amplitude relative to the replica, as Search2D's)
    frequency_offset_in_hz=best_s*hz_per_bin;
    chip_offset_in_samples=best_t*D+1;
    correlation=std::sqrt(std::max(0.0,best2))/L/D;
}

}
