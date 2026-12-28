#include "carrier_kf.h"

#include <algorithm>
#include <cmath>

namespace gnss {

void CarrierKF::reset(double sd_phase,double sd_freq,double sd_rate)
{
    for(int i=0;i<3;i++)for(int j=0;j<3;j++)P[i][j]=0;
    P[0][0]=sd_phase*sd_phase;
    P[1][1]=sd_freq*sd_freq;
    P[2][2]=sd_rate*sd_rate;
    bw=0;
}

void CarrierKF::update(double e,double T,double r,double &dphase,double &dfreq,double &drate)
{
    //predict over the sum: F=[1 T T^2/2; 0 1 T; 0 0 1], P=F P F'+Q
    const double F[3][3]={{1,T,T*T/2},{0,1,T},{0,0,1}};
    double FP[3][3]={{0}},Pm[3][3]={{0}};
    for(int i=0;i<3;i++)for(int j=0;j<3;j++)for(int k=0;k<3;k++)FP[i][j]+=F[i][k]*P[k][j];
    for(int i=0;i<3;i++)for(int j=0;j<3;j++)for(int k=0;k<3;k++)Pm[i][j]+=FP[i][k]*F[j][k];
    const double T2=T*T,T3=T2*T,T4=T3*T,T5=T4*T;
    //white jerk
    Pm[0][0]+=q_jerk*T5/20;
    Pm[0][1]+=q_jerk*T4/8;
    Pm[0][2]+=q_jerk*T3/6;
    Pm[1][1]+=q_jerk*T3/3;
    Pm[1][2]+=q_jerk*T2/2;
    Pm[2][2]+=q_jerk*T;
    //the oscillator: white and random walk frequency
    Pm[0][0]+=q_phase*T+q_freq*T3/3;
    Pm[0][1]+=q_freq*T2/2;
    Pm[1][1]+=q_freq*T;
    Pm[1][0]=Pm[0][1];
    Pm[2][0]=Pm[0][2];
    Pm[2][1]=Pm[1][2];

    //the sum's mean phase error, with the state at its end: H=[1 -T/2 T^2/6]
    const double H[3]={1,-T/2,T2/6};
    double PH[3]={0,0,0};
    for(int i=0;i<3;i++)for(int k=0;k<3;k++)PH[i]+=Pm[i][k]*H[k];
    double S=r;
    for(int k=0;k<3;k++)S+=H[k]*PH[k];
    double K[3];
    for(int i=0;i<3;i++)K[i]=PH[i]/S;
    dphase=K[0]*e;
    dfreq=K[1]*e;
    drate=K[2]*e;

    //P=(I-KH)Pm(I-KH)'+K r K' (Joseph, which stays symmetric and positive)
    double A[3][3];
    for(int i=0;i<3;i++)for(int j=0;j<3;j++)A[i][j]=((i==j)?1:0)-K[i]*H[j];
    double AP[3][3]={{0}};
    for(int i=0;i<3;i++)for(int j=0;j<3;j++)for(int k=0;k<3;k++)AP[i][j]+=A[i][k]*Pm[k][j];
    for(int i=0;i<3;i++)for(int j=0;j<3;j++)
    {
        double v=K[i]*r*K[j];
        for(int k=0;k<3;k++)v+=AP[i][k]*A[j][k];
        P[i][j]=v;
    }
    //(a second order loop's phase gain is 2 zeta wn T and its noise
    //bandwidth 0.53 wn, so about 0.375 K/T)
    bw=0.375*K[0]/T;
}

double discriminator_variance(double cn0_dbhz,double T,bool costas)
{
    const double s=std::pow(10.0,std::min(std::max(cn0_dbhz,10.0),60.0)/10)*T;
    double v=1/(2*s);
    if(costas)v*=1+1/(2*s);
    v/=4*M_PI*M_PI;
    //(uniform over +-0.25 cycles (Costas) or +-0.5)
    return std::min(v,costas?0.0625/3:0.25/3);
}

}
