#ifndef GNSS_NONCOHERENT_SEARCH_H
#define GNSS_NONCOHERENT_SEARCH_H

#include "signal_def.h"
#include "types.h"
#include "jfft.h"
#include "jfft_batch.h"

#include <complex>
#include <map>
#include <memory>
#include <mutex>
#include <vector>

namespace gnss {

typedef std::complex<float> cf;
class ParallelFor;

//A sensitive search for satellites (the satellite search). Each PRN's
//correlation at every code phase and frequency over a coherent block (GPS 10
//ms, so a data bit edge spoils at most half of one; Galileo one 4 ms code) is
//squared and added up over many blocks, so a satellite far too weak to stand
//out of one block's noise stands out of their sum: 20 GPS blocks find
//satellites about 8 dB weaker than one 15 ms block. Over 200 ms the code
//moves on by up to a few samples (its Doppler, and an SDR's oscillator error
//moves its sample clock too), so each block's correlation is moved back by
//the code Doppler of the frequency tried before it's added.
//
//Each block's FFT is taken once at the full rate for all the PRNs (prepare),
//so the PRNs can then be searched on several threads at once. A frequency
//tried is that FFT moved by a whole number of its bins (1/block apart), and
//the correlation is the inverse FFT of just the fft_len bins about the code's
//centre (GPS 2048, within 1 MHz; Galileo 16384, within 2 MHz where the
//BOC(1,1) signal's two lobes are): a sharp filter and a lower rate in one,
//which loses less than averaging samples down.
//
//A satellite is detected when its peak over the noise floor of its
//frequency bin (the mean over the code phases) is above threshold(): under
//noise each cell is a sum of terms() unit exponentials over terms(), so the
//threshold is where the largest of all the cells of a PRN's search is above
//it with a chance of false_alarm.
class NoncoherentSearch
{
public:
    struct Settings
    {
        int coherent_prns=10;   //PRNs per coherent block: GPS 10, Galileo 1
        int blocks=20;          //blocks added up
        int fft_len=2048;       //bins kept about the code's centre (the correlation's samples a PRN)
        double center_hz=0;     //frequency window in the channels' convention
        double half_width_hz=20000;//(what the samples are mixed with)
        double tuner_hz=0;      //where L1 is (the tuner offset): the code Doppler is (f-tuner)/L1
        bool data_too=true;     //Galileo: the E1-B data code's correlation is added to the pilot's
    };

    struct Result
    {
        int prn=0;
        double stat=0;     //the peak over its bin's noise floor (mean 1 for a cell of noise)
        double freq=0;     //Hz, the channels' convention, between the bins from the ones either side
        int chip=1;        //1 based full rate sample of the first block where the code starts
        double code_phase=0;//that (0 based) to a fraction of a sample, from the peak's neighbours
        double corr=0;     //the signal's amplitude relative to the replica (as FastSearch)
        double cn0=0;      //dB-Hz from the peak over the floor of all the bins (low by the losses)
        double power=0;    //the peak's signal power a block (over the floor of all the bins)
        double noise=0;    //and the noise power a block
        bool detected=false;
    };

    static size_t samples_needed(const SignalDef &sig,double Fs,const Settings &s);

    //n samples at Fs (at least samples_needed)
    void prepare(const SignalDef &sig,double Fs,const Settings &s,const cf *samples,size_t n,ParallelFor *pool=nullptr);

    //search one PRN over the window, or over the part of it within
    //f_half_width of f_center. Thread safe once prepared
    Result search(int prn) const;
    Result search(int prn,double f_center,double f_half_width) const;
    //and its highest few peaks, highest first (different code phases, or
    //frequencies more than a bin apart): when the highest is a strong
    //satellite's cross-correlation (cross_snr) the satellite can be another
    std::vector<Result> peaks(int prn,double f_center,double f_half_width,int max_peaks) const;

    //the threshold on Result::stat for a chance of false_alarm per PRN, or
    //for a peak known to be among just cells cells (where a satellite's code
    //has got to since an earlier search)
    double threshold(double false_alarm=1e-3) const;
    double threshold(double false_alarm,double cells) const;

    //A strong satellite's signal correlates a little with the other codes:
    //for GPS's short codes the strongest of that is at multiples of 1 kHz
    //from it, 21 to 24 dB down (a 48 dB-Hz satellite makes peaks like 26
    //dB-Hz ones on every other PRN, which 200 ms finds). This is the SNR a
    //block strong's signal puts at weak's peak (the most of it within a
    //sample of the search there): the cross-correlation of the two codes
    double cross_snr(const Result &strong,const Result &weak) const;

    int terms() const {return M*codes;}
    int bins() const {return s_hi-s_lo+1;}
    double bin_hz() const {return hz_per_bin;}
    double block_seconds() const {return T_block;}
    const Settings &settings() const {return set;}
    const SignalDef &signal() const {return *sig;}
    //the bins (a power of 2) to keep about the code's centre at Fs: GPS's
    //within 1 MHz, Galileo's within 2 MHz, or as near as a PRN's samples allow
    static int fft_len_for(const SignalDef &sig,double Fs);

private:
    const SignalDef *sig=nullptr;
    Settings set;
    double Fs=0;
    int K=1,M=1,codes=1;
    int L_full=0;   //full rate samples a PRN
    int N_full=0;   //full rate samples a block (K*L_full)
    int Lc=0;       //fft_len
    int s_lo=0,s_hi=0;//the shifts tried (frequency s*hz_per_bin)
    double hz_per_bin=0,T_block=0;
    //the blocks' spectra that are used: rows of every Kth bin by residue,
    //with the blocks side by side (so a batch of blocks is a load): bin
    //K*(j+j0)+r (mod N_full) of block m is at ((r*rows+j)*Mp+m) in spec_re
    //and spec_im (Mp: M rounded up to the batches of JFFTBatch::B)
    long long j0=0;
    int rows=0,Mp=0;
    std::vector<float> spec_re,spec_im;
    std::vector<double> block_power;//each block's samples' mean power (it's divided out)
    double amp_scale=1;             //their rms, to give amplitudes in the samples' units
    JFFTBatch bfft;
    //a PRN's code spectrum: the bins within Lc/2 of its centre in FFT order.
    //Worked out once for this search (peaks and cross_snr ask for the same
    //ones again and again) and kept until the next prepare
    struct Spectrum
    {
        std::vector<float> re,im;
    };
    std::shared_ptr<const Spectrum> replica(int prn,bool pilot) const;
    void replica_fft(int prn,bool pilot,Spectrum &out) const;
    mutable std::mutex replica_mutex;
    mutable std::map<std::pair<int,bool>,std::shared_ptr<const Spectrum>> replicas;
};

}

#endif
