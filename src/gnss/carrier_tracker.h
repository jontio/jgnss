#ifndef GNSS_CARRIER_TRACKER_H
#define GNSS_CARRIER_TRACKER_H

#include "types.h"
#include "iir_filter.h"

#include <vector>

namespace gnss {

//removes rotation of bpsk points and estimates frequency offset.
//port of carrier_point_bpsk_phase_tracker_class.m (the gal version with a
//settable point rate and loop filter)
class CarrierTracker
{
public:
    CarrierTracker();

    double frequency_offset=0;
    double phase_offset=0;
    double phase_error_gain=0.18;
    double carrier_phase_error_signal=0;
    //false (the Octave's): the FLL's cross product is of points turned half
    //a cycle when the Costas loop's phase says the bit is negative. true:
    //cross*sign(dot) of the points as they are, which doesn't need the
    //Costas loop to be locked (its decisions are random once the frequency
    //error is more than it can follow, about 50 Hz narrow, and then the
    //FLL's output averages to nothing and it stalls). Range +-1/(4T)
    bool fll_cross_dot=false;

    //point rate (prns a second) and FLL loop filter. call set_filter after changing
    void set_filter(double prn_frequency,double lpf_3db_freq,int lpf_order);
    double prn_frequency() const {return prn_freq;}

    //returns the points with the phase offset removed
    void update(std::vector<cd> &points);

private:
    double prn_freq=1000;//GPS CA 1000 prns a second, GAL 250
    double lpf_3db=10;   //Hz
    int lpf_ord=2;
    cd point_last=0;
    IirFilter fll_filter;
};

}

#endif
