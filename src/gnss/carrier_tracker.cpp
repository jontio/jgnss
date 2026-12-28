#include "carrier_tracker.h"

#include <cmath>

namespace gnss {

CarrierTracker::CarrierTracker()
{
    set_filter(1000,10,2);
}

void CarrierTracker::set_filter(double prn_frequency,double lpf_3db_freq,int lpf_order)
{
    prn_freq=prn_frequency;
    lpf_3db=lpf_3db_freq;
    lpf_ord=lpf_order;
    //carrier FLL loop filter
    std::vector<double> b,a;
    butter_lowpass(lpf_ord,lpf_3db/(prn_freq/2),b,a);
    fll_filter.set(b,a);
}

static double sign(double x)
{
    return (x>0)?1.0:((x<0)?-1.0:0.0);
}

void CarrierTracker::update(std::vector<cd> &points)
{
    static const cd exp_i_pi=std::exp(cd(0,PI));//like Octave's exp(1i*pi), not quite -1
    double carrier_freq_error_signal_sum=0;
    for(cd &p:points)
    {
        cd point=p;

        //remove current phase offset
        cd point_bit=point*std::exp(cd(0,(-2.0*PI)*phase_offset));
        //calc phase error and update phase_offset
        carrier_phase_error_signal=sign(point_bit.real())*point_bit.imag();
        phase_offset=phase_offset+phase_error_gain*carrier_phase_error_signal;

        //remove nav signal from point before phase offset removed. needed
        //for frequency tracking algo
        if(!fll_cross_dot&&(point_bit.real()<0))point=point*exp_i_pi;

        //calc frequency offset
        double carrier_freq_error_signal=point.imag()*point_last.real()-point_last.imag()*point.real();//approx angle between 2 points. delta rad per delta time(1/1000)
        if(fll_cross_dot)
        {
            const double dot=point.real()*point_last.real()+point.imag()*point_last.imag();
            if(dot<0)carrier_freq_error_signal=-carrier_freq_error_signal;
        }
        carrier_freq_error_signal=prn_freq*carrier_freq_error_signal/(2*PI);//convert into Hz
        carrier_freq_error_signal=fll_filter.update(carrier_freq_error_signal);
        point_last=point;
        carrier_freq_error_signal_sum=carrier_freq_error_signal_sum+carrier_freq_error_signal;

        //return the corrected point
        p=point_bit;
    }
    frequency_offset=carrier_freq_error_signal_sum/(double)points.size();
}

}
