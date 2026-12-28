#ifndef GNSS_INTEGRATE_AND_DUMP_H
#define GNSS_INTEGRATE_AND_DUMP_H

#include "types.h"

#include <vector>

namespace gnss {

//integrate and dump a signal. port of integrate_and_dump_class.m
class IntegrateAndDump
{
public:
    std::vector<cd> dumps;
    std::vector<double> dumps_count;

    void reset();

    //dump_index are 0 based. the sample at a dump index starts the next sum
    void next(const std::vector<cd> &signal,const std::vector<int> &dump_index);

private:
    cd running_integration_sum=0;
    double running_integration_count=0;
};

}

#endif
