#ifndef GNSS_PRN_BLOCK_NCO_H
#define GNSS_PRN_BLOCK_NCO_H

#include <vector>

namespace gnss {

//prn nco that makes a block at a time of M prns.
//port of prn_block_nco_class.m
class PrnBlockNco
{
public:
    double phase=0;        //current phase in chips (after next() it's the phase of the sample after the block)
    double frequency=1023; //in chips per ms
    int block_len=8000;    //block length in samples
    double Fs=8000000;     //sample rate in Hz

    //outputs of next()
    std::vector<double> block;
    std::vector<int> zero_phase_crossing_index;//0 based sample of the first sample of each new prn

    //the prn to repeat (prn_len chips of +-1)
    void set_prn(const std::vector<double> &prn);
    int prn_len() const {return (int)prn.size();}

    //makes the next block. phase isn't modded, do that elsewhere
    const std::vector<double> &next();

private:
    std::vector<double> prn;
    double last_phase=0;
    double last_sample_crossing_item=-1e300;
    std::vector<double> a;
    std::vector<double> block_phase;
};

}

#endif
