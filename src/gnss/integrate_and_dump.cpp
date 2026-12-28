#include "integrate_and_dump.h"

namespace gnss {

void IntegrateAndDump::reset()
{
    running_integration_sum=0;
    running_integration_count=0;
    dumps.clear();
    dumps_count.clear();
}

void IntegrateAndDump::next(const std::vector<cd> &signal,const std::vector<int> &dump_index)
{
    dumps.clear();
    dumps_count.clear();
    int last_sample=0;
    for(int start_sample:dump_index)
    {
        cd this_sum=0;
        for(int i=last_sample;i<start_sample;i++)this_sum+=signal[i];
        running_integration_count+=start_sample-last_sample;
        running_integration_sum+=this_sum;

        //dump the sums for the user
        dumps.push_back(running_integration_sum);
        dumps_count.push_back(running_integration_count);

        last_sample=start_sample;
        running_integration_sum=0;
        running_integration_count=0;
    }

    //save partial sums for later
    cd this_sum=0;
    for(size_t i=last_sample;i<signal.size();i++)this_sum+=signal[i];
    running_integration_count+=(double)signal.size()-last_sample;
    running_integration_sum+=this_sum;
}

}
