#ifndef GNSS_FAST_SEARCH_H
#define GNSS_FAST_SEARCH_H

#include "search_2d.h"
#include "signal_def.h"
#include "types.h"

#include <complex>
#include <vector>

namespace gnss {

typedef std::complex<float> cf;

//2D search on a decimated copy of the signal. The search doesn't need 8
//samples a chip, so the signal is averaged down by a factor D (GPS 2 at 8Ms/s
//giving 4 samples a chip; Galileo isn't decimated at 8Ms/s as the narrow
//BOC(1,1) peak needs the samples) and the replica is made at the lower rate.
//Same frequency bins as the full rate search but the FFTs are D times smaller.
class FastSearch
{
public:
    //A pilot with a secondary code (Galileo E1-C's CS25, BeiDou B1C's 1800
    //chips) changes sign between prns about half the time, and a block of
    //one prn has a prn boundary in it wherever the code is: a sign change
    //near its middle cancels the right frequency and puts the power in the
    //bins either side (250 Hz on Galileo), so the search finds the wrong
    //frequency. With flip_proof (set before setup, for a block of one prn)
    //each code phase's correlation is worked out in two parts, before and
    //after the prn boundary, and the better of their sum and difference is
    //taken. The zero padding that does that halves the frequency bins too
    //(125 Hz on Galileo, 50 on BeiDou)
    bool flip_proof=false;

    //block_len samples at Fs, a whole number of prns
    //decimation 0 picks one for the signal
    void setup(const SignalDef &sig,int prn,bool pilot,double Fs,int block_len,double max_freq_offset_to_try_in_hz,int decimation=0);

    //search +-half_width Hz about center Hz (setup sets 0 and +-max_freq_offset_to_try_in_hz)
    void set_window(double center,double half_width);

    //signal is block_len samples at Fs
    void search(const cf *signal);

    //results in full rate terms like Search2D
    double frequency_offset_in_hz=0;
    int chip_offset_in_samples=0;//1 based full rate sample
    double correlation=1;        //like Search2D (amplitude of the signal relative to the replica)

    int decimation() const {return D;}
    static int decimation_for(const SignalDef &sig,double Fs,int samples_per_prn);

private:
    int D=1;
    int block_len=0;
    double premix=0;  //Hz the signal is mixed with before it's averaged down (the window's centre)
    bool half_bins=false;//search again half a bin over and keep the better
    void search_at(const cf *signal,double premix);
    void search_split();
    double Fs_full=0;
    std::vector<cd> dec;
    Search2D s2d;
    //flip_proof: the replica and the signal zero padded to two prns
    bool split=false;
    int L=0;                //samples a prn (at the low rate)
    double half_width=0;    //Hz
    JFFT fft_2L;
    std::vector<cd> R2;     //conj(fft(replica, zero padded))
    std::vector<cd> S2,Y2;
};

}

#endif
