#ifndef GNSS_SMOOTHING_H
#define GNSS_SMOOTHING_H

//Carrier smoothing of a pseudorange (the Hatch filter), for the positions.
//
//The code C = r + I + multipath + noise; the carrier lambda*L = r - I + N
//(N the ambiguity). The smoothed pseudorange is moved on from the last epoch
//by the change in carrier phase, and a 1/n part of the new code is mixed in,
//n going up each epoch to the smoothing length. As the ionosphere I moves the
//carrier the other way to the code, moving on by the carrier alone makes the
//smoothed pseudorange lag the code by twice the ionosphere's rate times the
//smoothing time (the code-carrier divergence: 0.1 m per mm/s at 50 s, so
//half a metre for a rising or setting satellite in a strong ionosphere). So
//it's also moved on by twice the ionosphere model's change, and only what
//the model gets wrong about the rate diverges.

#include <cmath>
#include <deque>
#include <utility>

namespace gnss {

class HatchFilter
{
public:
    //the smoothed pseudorange (m) for a raw one C (m) at a sample, with the
    //carrier phase L (cycles, RINEX sign, NAN if none) of a lock (lock_id,
    //half_cycle: either changing starts again). t_rx is the receiver clock
    //(s) at the sample: a jump of it against the sample clock moves every
    //raw pseudorange, and the smoothed one with them.
    //  max_n: the most epochs it's smoothed over (1 or less: no smoothing)
    //  max_step: start again if the last epoch is more samples ago than this
    //  common_rate: m/s code minus carrier grows on every satellite (an SDR's
    //               LO against its sample clock), taken out
    //  iono_rate: m/s the ionosphere model's delay is changing at (NAN or 0: none)
    //A raw pseudorange more than reset_m from where the carrier says it
    //should be (a slip the lock id missed) also starts it again, and so does
    //a code that has moved against its carrier and stayed there (the raw
    //pseudoranges' mean against the smoothed, over about the last shift_s
    //seconds, more than shift_m out, once it's been smoothed for longer than
    //that), so the smoothed one follows in seconds rather than averaging
    //the old level in for the whole length: on the 28 November recording
    //C32's code (blocked, multipath) moved 9 m against its carrier over 7 s,
    //and 20 s on its smoothed pseudorange was still 3 m out
    double update(double C,double L,int lock_id,bool half_cycle,double t_rx,long long sample,double Fs,
                  int max_n,long long max_step,double common_rate,double iono_rate,double reset_m=10,
                  double shift_m=4,double shift_s=5);
    int epochs() const {return n;}
    void reset(){n=0;C_s=NAN;d_mean=0;}
    int shifts=0;          //times it followed a shift

private:
    double C_s=NAN;       //smoothed pseudorange (m) at the last epoch
    double L_last=NAN;    //carrier phase (cycles) then
    double t_rx_last=0;   //receiver clock then
    long long sample_last=-1;
    int lock=-1;
    bool half=false;      //half cycle resolved then (resolving it moves L by half a cycle)
    int n=0;              //epochs smoothed over
    double d_mean=0;      //the raw pseudoranges against the smoothed, over about shift_s
};

//How much multipath (and noise) a satellite's smoothed pseudorange has, from
//its code minus carrier. C - lambda*L = 2I + multipath + noise + N: with twice
//the ionosphere model's change, the rate common to every satellite (an SDR's
//LO) and the ambiguity N taken out, it's the code's multipath and noise (the
//carrier's are a few mm) and what the model gets wrong about the ionosphere,
//which is slow. Smoothed as the pseudorange is (HatchFilter: the average of
//up to max_n epochs), it's what the smoothed pseudorange is out by, but for
//a constant. Once it's smoothed over the full length, its value every second
//over the last window_s seconds goes into a straight line fit (taking the
//constant and the slow ionosphere with it) and the variance about the line
//is the multipath's. A reflector a metre or two from the antenna makes an
//error that goes round in a few minutes, so it takes minutes to see.
class CmcMonitor
{
public:
    //an epoch: raw pseudorange C (m), carrier phase L (cycles, RINEX sign) of
    //a lock (lock_id, half_cycle: either changing starts again, as does a gap
    //of more than max_gap_s), at time t (s, a steady clock)
    void update(double C,double L,int lock_id,bool half_cycle,double t,int max_n,double max_gap_s,
                double common_rate,double iono_rate,double window_s);
    //the variance (m^2) of the smoothed pseudorange's multipath and noise
    //about a line over the window, NAN until it spans min_s seconds
    double variance(double min_s) const;
    //seconds the window spans (0 if there's nothing in it)
    double span() const;
    //the raw pseudorange's noise (m^2): half the mean square of its code
    //minus carrier's change over 2 s (fast: the DLL's noise), and over 30 s
    //(slow: that and the multipath that comes and goes quicker than the
    //smoothed pseudorange shows), over about the last minute and five, NAN
    //until 10 of them. A satellite whose signal fades in and out with a
    //reflection (G03 on the mini PC, 36 to 23 dB-Hz and back every minute) has
    //metres of both, where the DLL's model said 0.5 m. They're the
    //satellite's, so they're kept when a lock starts again
    double fast_variance() const {return (fast_n>=10)?fast_s2:NAN;}
    double slow_variance() const {return (slow_n>=10)?slow_s2:NAN;}
    void reset();

private:
    int lock=-1;
    bool half=false;
    double t_last=NAN;
    double y_ref=NAN;     //the lock's first code minus carrier (so the numbers stay small)
    double common_acc=0;  //m the common rate has added since then
    double iono_acc=0;    //m twice the model's change since then
    double s=NAN;         //the average
    int n=0;
    double next_t=NAN;    //when the next point goes in the window
    std::deque<std::pair<double,double>> pts;//(t, smoothed) every second
    std::deque<std::pair<double,double>> raw;//(t, raw code minus carrier) over the last few seconds
    double fast_s2=NAN,slow_s2=NAN;
    int fast_n=0,slow_n=0;
    double next_fast=NAN;
};

}

#endif
