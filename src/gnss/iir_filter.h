#ifndef GNSS_IIR_FILTER_H
#define GNSS_IIR_FILTER_H

#include <vector>

namespace gnss {

//Butterworth low pass design. same as Octave's [b,a]=butter(order,Wn) from the
//signal package (prewarp, s plane poles, bilinear transform). Wn is the cutoff
//as a fraction of the Nyquist frequency.
void butter_lowpass(int order,double Wn,std::vector<double> &b,std::vector<double> &a);

//Octave's [y,zi]=filter(b,a,x,zi) one sample at a time (transposed direct form II)
class IirFilter
{
public:
    void set(const std::vector<double> &b,const std::vector<double> &a);
    void reset_state();
    double update(double x);
    int order() const {return (int)zi.size();}

private:
    std::vector<double> b;
    std::vector<double> a;
    std::vector<double> zi;
};

}

#endif
