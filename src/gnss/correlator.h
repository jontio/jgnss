#ifndef GNSS_CORRELATOR_H
#define GNSS_CORRELATOR_H

//The fast channels' correlator. A block of samples is mixed down with a
//carrier NCO and correlated with prompt, early and late (one sample either
//side) replicas of a PRN code from a code NCO, and the same for a second code
//on the same NCO if there is one (Galileo's data, E1-B). Very early and very
//late replicas (Input::very samples either side) can be added too. The sums
//are split where each new PRN starts, and the prompt is also summed over
//fixed lengths (the fast points).
//
//It works on 1024 samples at a time in float so the loops vectorize (and the
//carrier rotor isn't a recursion that every sample waits on): a table of
//the rotor for 0..1023 samples times an exact rotor for each piece, the
//code samples for the piece from the code NCO, then dot products (each
//sample mixed in the same loop). The sums of each piece go into doubles.
//On x86-64 the loops are AVX2's when the CPU has it (uses_avx2), on every OS.

#include "types.h"

#include <complex>

#include <vector>

namespace gnss {

typedef std::complex<float> cf;

class BlockCorrelator
{
public:
    //code is +-1 (or anything) per code NCO unit, data_code the same length or empty
    void set_codes(const std::vector<double> &code,const std::vector<double> &data_code);
    bool has_data() const {return !code_d.empty();}

    struct Input
    {
        const cf *x=nullptr;
        int n=0;
        //sample k (0 based) is mixed with exp(2i*pi*((k+1)*carrier_step+carrier_phase0)),
        //cycles (the Octave's convention)
        double carrier_step=0;
        double carrier_phase0=0;
        //code NCO: code_phase0 (code units, 0 <= code_phase0 < code length) at
        //sample 0, going up code_step units a sample
        double code_phase0=0;
        double code_step=1;
        //the code at sample -1 from the last block (for the late replica at
        //sample 0), else it's from this block's code NCO
        bool have_prev=false;
        float code_prev=0,data_code_prev=0;
        //fast points: prompt sums over [i*fast_len,(i+1)*fast_len) for i<n_fast
        int fast_len=0,n_fast=0;
        //very early and very late replicas this many samples either side of
        //the prompt (0 for none). For finding BOC side peaks
        int very=0;
        //only the prompt, for a code with no data code and very=0 (the L1C
        //channels' joint C/A pass): the pieces' early and late sums and
        //early_total, late_total are left 0. The prompt sums are the same,
        //bit for bit, as with everything worked out
        bool prompt_only=false;
    };

    struct Sums
    {
        cd p=0,e=0,l=0;   //prompt, early, late
        cd pd=0,ed=0,ld=0;//the same with the data code
        cd ve=0,vl=0;     //very early and very late (Input::very)
    };
    struct Piece
    {
        Sums s;
        int start=0,end=0;//samples [start,end) of the block. a new PRN starts at end unless end==n
    };

    void run(const Input &in);

    //whether the loops run AVX2's copies (x86-64 with AVX2, and the
    //environment variable GNSS_NO_AVX2 not set), else the baseline's (SSE2)
    static bool uses_avx2();

    //results of run
    std::vector<Piece> pieces;
    std::vector<cd> fast;
    cd early_total=0,late_total=0;//over the whole block
    float last_code=0,last_data_code=0;//at sample n-1
    double last_code_phase=0;   //code NCO phase at sample n-1 (0 <= phase < code length)

private:
    std::vector<float> code,code_d;
    std::vector<float> code2;  //code twice (and 16 zeros)
    std::vector<float> pair2;  //code and data code interleaved, twice (and 16 zeros)
    int L=0;
    //work
    std::vector<float> wr,wi;  //rotor table
    double table_step=NAN;
    int table_len=0;
    std::vector<float> c,cdat; //code at samples k0-1 .. k0+m
};

}

#endif
