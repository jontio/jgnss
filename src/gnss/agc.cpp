#include "agc.h"

#include <cmath>

namespace gnss {

void Agc::update(const std::vector<cd> &signal_in)
{
    signal_out=signal_in;
    //update agc
    for(size_t k=0;k<signal_in.size();k++)
    {
        if(std::isnan(signal_in[k].real())||std::isnan(signal_in[k].imag()))
        {
            signal_out[k]=1;
            continue;
        }
        if(skip_zeros&&(signal_in[k]==cd(0,0)))continue;
        double x=std::abs(signal_in[k]);
        if(agc_val<0.00000001)agc_val=0.00000001;
        if(agc_val>1000000000)agc_val=1000000000;
        agc_val=1/((1/agc_val)*(1-alpha)+alpha*x);

        //scale points using agc_val
        signal_out[k]=signal_in[k]*agc_val;
    }
}

}
