#include "search_2d.h"

#include <cmath>
#include <stdexcept>

namespace gnss {

void Search2D::set_prn_block(const std::vector<double> &prn_block,int prn_len)
{
    if((prn_len<=0)||(prn_block.size()%prn_len))throw std::invalid_argument("number of prns in prn_block needs to be a whole number");
    N=(int)prn_block.size();
    L=prn_len;
    K=N/L;
    fft_N.init_mixed_radix(N);
    fft_L.init_mixed_radix(L);
    cB.resize(L);
    for(int i=0;i<L;i++)cB[i]=prn_block[i];
    fft_L.fft(cB.data(),L);
    for(auto &v:cB)v=std::conj(v);
    A.resize(N);
    Y.resize(L);
}

void Search2D::search(const std::vector<cd> &signal)
{
    if((int)signal.size()!=N)throw std::invalid_argument("signal and prn block should be same lengths");

    //calc shift in freq domain for freq offset
    double hz_per_bin=Fs/N;
    int max_freq_shift_to_try=(int)std::ceil(max_freq_offset_to_try_in_hz/hz_per_bin);
    if(max_freq_shift_to_try<0)throw std::invalid_argument("max_freq_shift_to_try should not be negative");

    A=signal;
    fft_N.fft(A.data(),N);

    //something to save the best correlation and the freq offset of it
    double maxcorr=0;
    int maxcorr_freq_shift=0;
    int maxcorr_chip_shift=0;

    //the 2d search itself. compare squared magnitudes and only take the
    //square root of the best
    double maxcorr2=0;
    const int s0=(int)std::lround(center_freq_offset_in_hz/hz_per_bin);
    for(int s=s0-max_freq_shift_to_try;s<=s0+max_freq_shift_to_try;s++)
    {
        //circshift(A,s) at bins K*a times conj(fft(prn))
        long long idx=(-(long long)s)%N;
        if(idx<0)idx+=N;
        for(int a=0;a<L;a++)
        {
            Y[a]=A[idx]*cB[a];
            idx+=K;
            if(idx>=N)idx-=N;
        }
        fft_L.fft(Y.data(),L,JFFT::INVERSE);
        //we dont have to go any further than one prn as the prn repeats after that
        for(int k=0;k<L;k++)
        {
            double v2=std::norm(Y[k]);
            if(v2>maxcorr2)
            {
                maxcorr2=v2;
                maxcorr=std::abs(Y[k]);
                maxcorr_freq_shift=s;
                maxcorr_chip_shift=k+1;
            }
        }
    }

    //calc best freq, chip offsets, and correlation
    frequency_offset_in_hz=maxcorr_freq_shift*hz_per_bin;
    chip_offset_in_samples=maxcorr_chip_shift;
    correlation=maxcorr/N;
}

}
