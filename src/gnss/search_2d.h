#ifndef GNSS_SEARCH_2D_H
#define GNSS_SEARCH_2D_H

#include "types.h"
#include "jfft.h"

#include <vector>

namespace gnss {

//search for prn in chip phase and carrier frequency.
//port of search_2d_for_prn_class.m
//
//The Octave version does, for each frequency shift s,
//   ifft(circshift(fft(signal),s).*conj(fft(prn_block)))
//with N point FFTs and keeps the first PRN of the result. The prn block is K
//copies of one PRN of L samples (N=K*L) so its spectrum is zero except every
//Kth bin, which means the same result comes from an L point IFFT of just those
//bins. Same frequency bins, same correlation, K times less work.
class Search2D
{
public:
    double max_freq_offset_to_try_in_hz=10000;
    double center_freq_offset_in_hz=0;//the search is +-max_freq_offset_to_try_in_hz about this
    double Fs=8000000;

    //outputs of search()
    double frequency_offset_in_hz=0;
    int chip_offset_in_samples=0;//1 based like Octave
    double correlation=1;

    //prn_block is K whole PRNs of prn_len samples each. only the first PRN
    //is used as they are all the same
    void set_prn_block(const std::vector<double> &prn_block,int prn_len);

    //signal must be the same length as the prn block
    void search(const std::vector<cd> &signal);

    int block_len() const {return N;}

private:
    int N=0;//block length
    int L=0;//prn length
    int K=0;//prns per block
    std::vector<cd> cB;//conj(fft_L(one prn))
    std::vector<cd> A;
    std::vector<cd> Y;
    JFFT fft_N;
    JFFT fft_L;
};

}

#endif
