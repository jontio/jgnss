#ifndef GNSS_SBAS_CHANNEL_H
#define GNSS_SBAS_CHANNEL_H

//Tracking an SBAS satellite for its messages (sbas.h). It's geostationary and
//sends a GPS-like C/A code (PRN 120..158) with 500 symbols/s, each symbol two
//code periods, so it can't share the GPS channels' 20 ms bit machinery.
//
//4 ms blocks through the correlator (prompt, early and late a sample either
//side) give a sum at every code epoch (1 ms). The carrier is pulled in with
//an FLL (on the squared product of each sum with the last, which the data
//doesn't change), then tracked with a Costas PLL on the 2 ms symbols. The
//symbols' edges are where pairs of 1 ms sums have the most power. The code
//follows the carrier (its Doppler over 1540) with a slow DLL. Its C/N0 is
//from the symbols' moments. A geostationary satellite hardly moves, so the
//loops can be narrow, and once it's locked a dip (the C/N0 or the PLL's lock
//low) is held through: the frequency, the code's loop and the symbols' edges
//as they were, the carrier's phase followed (a first order loop, which
//noise can't take away). It's only lost after hold_s of that, or 3 s before
//it first locks (the satellite search finds it again). Live, S122 at 31-36
//dB-Hz was lost 16 to 41 times in 2 hour runs, each time waiting for the
//next search, while its corrections ran out.

#include "correlator.h"
#include "sbas.h"
#include "types.h"

#include <deque>
#include <functional>
#include <vector>

namespace gnss {

class SbasChannel
{
public:
    //prn 120..158. tuner: the receiver's tuner offset (Hz: a satellite's
    //frequency in the channels' convention is tuner - its Doppler).
    //first_sample: the sample number of the first sample push will get
    SbasChannel(int prn,double Fs,double tuner_hz,long long first_sample);

    //start tracking from a search of the block from sample number
    //block_start: f (Hz, the channels' convention) and chip (the 1 based
    //sample of that block where the code starts)
    void start(double f,int chip,long long block_start);

    //the next samples, without gaps
    void push(const cf *x,size_t n);
    //samples lost: it stops tracking
    void skip(size_t n);

    //a message (250 bits, the CRC good) and the sample number its last
    //symbol ended at
    std::function<void(const std::vector<uint8_t> &bits,long long end_sample)> on_message;

    struct Status
    {
        bool tracking=false;//started and not lost
        bool locked=false;  //the PLL's lock indicator is good
        double cn0=NAN;     //dB-Hz
        double pli=NAN;     //the PLL's lock indicator (cos 2 phase error over the last second)
        double freq=NAN;    //Hz, the channels' convention
        int messages=0;
        double seconds=0;   //tracked for
        bool holding=false; //in a dip, its loops held
        int holds=0;        //dips held through so far
    };
    Status status() const;
    int prn() const {return prn_;}
    bool lost() const {return lost_;}
    //(as FastChannel::set_code_lo_hz: the SDR's LO from its sample clock, Hz,
    //out of the carrier the code follows; 0 changes nothing)
    void set_code_lo_hz(double hz) {code_lo=hz;}

    //(the loops' noise bandwidths, Hz: PLL wide while it settles then narrow;
    //the FLL's seconds before the PLL (0 when the frequency is known to a few
    //Hz); the C/N0 (dB-Hz) it's lost under for 3 s)
    double pll_wide=10,pll_narrow=3;
    double fll_s=0.6;
    double lost_cn0=24;
    double lost_pli=0.2;     //(the PLL's lock indicator, cos 2 phase error: at 23 dB-Hz it's only
                             //0.3 locked, from the symbols' noise)
    //(once locked: held under these, and lost after hold_s of it)
    double hold_cn0=26,hold_pli=0.3;
    double hold_s=60;

private:
    int prn_;
    double Fs,tuner;
    double code_lo=0;
    long long next_sample;   //sample number of the next sample push gets
    int spc;                 //block length (4 ms)
    BlockCorrelator corr;
    std::vector<cf> buf;
    size_t fill=0;
    long long buf_first=0;   //sample number of buf[0]

    bool started=false,lost_=false;
    long long start_sample=0;
    //NCOs (at the next block's first sample)
    double f=0;              //Hz
    double carr=0;           //cycles
    double code=0;           //chips 0..1023
    double code_rate=0;      //chips a sample
    bool have_prev=false;
    float code_prev=0;
    double last_end_mod=0;
    //the code period being summed
    cd rp=0,re=0,rl=0;
    //loops
    double f_int=0;          //Hz: the PLL/FLL integrator
    long long dumps=0;       //code periods done
    cd prev_p=0;
    bool have_prev_p=false;
    double pair_e[2]={0,0};  //power of the sums of each pairing of periods
    int pairing=-1;          //which periods start a symbol (dumps parity), -1 not known
    cd sym=0;                //the symbol so far
    int sym_n=0;
    double blk_err=0;        //Costas errors this block
    int blk_err_n=0;
    double fll_err=0;        //frequency errors (Hz) this block
    int fll_n=0;
    double dll_e=0,dll_l=0;  //early and late envelopes over the DLL's interval
    int dll_n=0;
    //C/N0 and lock: the last second of symbols
    std::deque<cd> syms;
    double cn0=NAN,pli=NAN,scale=0;
    double bad_since=-1;     //s: when the C/N0 or lock went bad
    bool was_locked=false;   //it's been locked (its lock indicator 0.5 or more)
    bool holding=false;      //in a dip: the loops held
    bool repull=false;       //the signal there but its phase gone: pulling in again
    double unlocked_since=-1;//s: when the phase went with the signal there
    int holds=0;             //dips held through
    //the decoder and when its symbols ended
    SbasDecoder dec;
    std::deque<std::pair<long long,long long>> sym_end;//(symbol index, sample number)
    int messages=0;

    void process_block(const cf *a,long long first);
    void dump(long long end_sample);
    void symbol(cd s,long long end_sample);
    double seconds() const {return (double)(next_sample-start_sample)/Fs;}
};

}

#endif
