#include "prn_block_nco.h"
#include "octave_compat.h"

#include <cmath>

namespace gnss {

void PrnBlockNco::set_prn(const std::vector<double> &p)
{
    prn=p;
}

const std::vector<double> &PrnBlockNco::next()
{
    const int n=block_len;
    const double L=prn.size();

    double x=frequency*n/(Fs/1000);
    octave_linspace(0,x,n+1,a);
    for(double &v:a)v+=phase;

    block.resize(n);
    block_phase.resize(n);
    for(int i=0;i<n;i++)
    {
        block[i]=prn[(size_t)octave_mod(std::floor(a[i]),L)];
        block_phase[i]=octave_mod(a[i],L);
    }

    //for prn crossing
    zero_phase_crossing_index.clear();
    int last_index=-1;
    const double min_delta=((Fs/1000)*L/frequency)/2;
    for(int i=0;i<n;i++)
    {
        double block_phase_delta=block_phase[i]-((i==0)?last_phase:block_phase[i-1]);
        if(block_phase_delta<(-L/2))//only interested in +ve crossings of the prn
        {
            double delta_samples=i-last_sample_crossing_item;
            last_sample_crossing_item=i;
            last_index=i;
            if(delta_samples>min_delta)zero_phase_crossing_index.push_back(i);
        }
    }
    last_phase=block_phase[n-1];
    if(last_index>=0)last_sample_crossing_item=last_index-n;

    //points to next sample as phase
    //no mod. if you want mod then do that elsewhere
    phase=a[n];
    return block;
}

}
