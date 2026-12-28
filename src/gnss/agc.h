#ifndef GNSS_AGC_H
#define GNSS_AGC_H

#include "types.h"

#include <vector>

namespace gnss {

//agc for a signal of complex points. port of agc_class.m
class Agc
{
public:
    double agc_val=1;
    double alpha=0.1;
    //points that are exactly zero (blanked input, see RepeatFinder) are left
    //as they are and don't move the gain (FastChannel; the Octave port
    //doesn't)
    bool skip_zeros=false;
    std::vector<cd> signal_out;

    void update(const std::vector<cd> &signal_in);
};

}

#endif
