#ifndef GNSS_OCTAVE_COMPAT_H
#define GNSS_OCTAVE_COMPAT_H

//Small functions that behave exactly like their Octave equivalents so the C++
//port gives the same numbers as the Octave code it was ported from.

#include <cmath>
#include <vector>

namespace gnss {

//Octave mod(x,y) for doubles. result has the sign of y. mod(x,0)=x
double octave_mod_slow(double x,double y);
inline double octave_mod(double x,double y)
{
    //fast path for the common case of x>=0 and y>0. gives exactly what
    //Octave does: an integer quotient gives 0, -0 becomes +0, and the result
    //has the sign of y
    if((y>0)&&(x>=0))
    {
        if(x<y)return x+0.0;
        double q=x/y;
        double n=std::floor(q);
        if(n==q)return 0.0;
        return std::copysign(x-y*n,y);
    }
    return octave_mod_slow(x,y);
}

//Octave 6 linspace(x1,x2,n). built symmetrically from both ends like Octave
//so the floor() of the values matches exactly
void octave_linspace(double x1,double x2,int n,std::vector<double> &out);

//heaviside with heaviside(0)=1. 0 for negative, 1 for zero and positive
inline int heaviside_bit(double x){return (x>=0)?1:0;}

//Octave median (mean of the two middle values for an even count)
double octave_median(std::vector<double> v);

//Octave std (normalised by n-1)
double octave_std(const std::vector<double> &v);

}

#endif
