#include "iir_filter.h"
#include "types.h"

#include <cmath>
#include <stdexcept>

namespace gnss {

//Octave's poly(): coefficients of prod(x-v)
static std::vector<cd> poly(const std::vector<cd> &v)
{
    size_t n=v.size();
    std::vector<cd> y(n+1,0);
    y[0]=1;
    for(size_t j=0;j<n;j++)
    {
        //y(2:(j+1)) -= v(j) .* y(1:j)
        for(size_t k=j+1;k>=1;k--)y[k]-=v[j]*y[k-1];
    }
    return y;
}

void butter_lowpass(int order,double Wn,std::vector<double> &b,std::vector<double> &a)
{
    if((order<1)||(Wn<=0)||(Wn>=1))throw std::invalid_argument("butter_lowpass: bad order or cutoff");
    const int n=order;

    //prewarp to the band edges to s plane (T=2)
    const double T=2;
    double w=2/T*std::tan(PI*Wn/T);

    //s plane poles for the prototype Butterworth filter
    std::vector<cd> pole(n);
    for(int k=1;k<=n;k++)pole[k-1]=std::exp(cd(0,1)*PI*(double)(2*k+n-1)/(double)(2*n));
    if(n%2==1)pole[(n+1)/2-1]=-1;//pure real value at exp(i*pi)
    double gain=1;

    //s plane frequency transform for a low pass, S -> S/Fc
    //(as sftrans.m: Sg=Sg*(C/Fc)^(z-p) with C=1, z=0 zeros and p=n poles)
    gain=gain*std::pow(1.0/w,(double)(0-n));
    for(auto &p:pole)p=w*p;

    //bilinear transform to the z plane
    cd prod_p=1;
    for(auto &p:pole)prod_p*=(2.0-p*T)/T;
    double Zg=std::real(gain/prod_p);
    std::vector<cd> Zp(n);
    for(int k=0;k<n;k++)Zp[k]=(2.0+pole[k]*T)/(2.0-pole[k]*T);
    std::vector<cd> Zz(n,-1);

    std::vector<cd> pb=poly(Zz);
    std::vector<cd> pa=poly(Zp);
    b.resize(n+1);
    a.resize(n+1);
    for(int k=0;k<=n;k++)
    {
        b[k]=std::real(Zg*pb[k]);
        a[k]=std::real(pa[k]);
    }
}

void IirFilter::set(const std::vector<double> &_b,const std::vector<double> &_a)
{
    if(_a.empty()||(_a[0]==0))throw std::invalid_argument("IirFilter: a(1) can't be 0");
    size_t n=std::max(_a.size(),_b.size());
    a.assign(n,0);
    b.assign(n,0);
    for(size_t k=0;k<_a.size();k++)a[k]=_a[k]/_a[0];
    for(size_t k=0;k<_b.size();k++)b[k]=_b[k]/_a[0];
    zi.assign(n-1,0);
}

void IirFilter::reset_state()
{
    for(auto &v:zi)v=0;
}

double IirFilter::update(double x)
{
    size_t si_len=zi.size();
    double y=(si_len>0?zi[0]:0)+b[0]*x;
    if(si_len>0)
    {
        for(size_t j=0;j<si_len-1;j++)zi[j]=zi[j+1]-a[j+1]*y+b[j+1]*x;
        zi[si_len-1]=b[si_len]*x-a[si_len]*y;
    }
    return y;
}

}
