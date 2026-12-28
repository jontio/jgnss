#include "octave_compat.h"

#include <algorithm>
#include <cmath>

namespace gnss {

double octave_mod_slow(double x,double y)
{
    double retval;
    if(y==0)
    {
        retval=x;
    }
    else
    {
        double q=x/y;
        if(std::nearbyint(q)==q)
        {
            retval=0;
        }
        else
        {
            double n=std::floor(q);
            //prevent use of extra precision
            volatile double tmp=y*n;
            retval=x-tmp;
        }
    }
    if((x!=y)&&(y!=0))retval=std::copysign(retval,y);
    return retval;
}

void octave_linspace(double x1,double x2,int n,std::vector<double> &out)
{
    out.resize(std::max(n,0));
    if(n<1)return;
    if(n==1)
    {
        out[0]=x2;
        return;
    }
    out[0]=x1;
    out[n-1]=x2;
    double delta=(x2-x1)/(n-1);
    int n2=n/2;
    for(int i=1;i<n2;i++)
    {
        out[i]=x1+i*delta;
        out[n-1-i]=x2-i*delta;
    }
    if(n%2==1)out[n2]=(x1==-x2)?0:(x1+x2)/2;
}

double octave_median(std::vector<double> v)
{
    if(v.empty())return NAN;
    std::sort(v.begin(),v.end());
    size_t n=v.size();
    if(n%2)return v[n/2];
    return (v[n/2-1]+v[n/2])/2;
}

double octave_std(const std::vector<double> &v)
{
    if(v.size()<2)return 0;
    double mean=0;
    for(double x:v)mean+=x;
    mean/=v.size();
    double s=0;
    for(double x:v)s+=(x-mean)*(x-mean);
    return std::sqrt(s/(v.size()-1));
}

}
