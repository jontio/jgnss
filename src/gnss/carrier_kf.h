#ifndef GNSS_CARRIER_KF_H
#define GNSS_CARRIER_KF_H

//A Kalman filter in place of a PLL's loop filter (Psiaki and Jung, ION GPS
//2002; Vila-Valls et al., "Are PLLs dead?", IEEE AES Magazine 2017).
//
//The state is the carrier's phase (cycles), frequency (Hz) and frequency
//rate (Hz/s) against the NCO, at the end of each coherent sum. The
//discriminator gives the sum's mean phase error. After every update the NCO
//is put right by the estimate, so the estimate itself is always zero and
//only its covariance P is kept (an error state filter).
//
//Its gains follow each sum's phase error variance (from the C/N0) and the
//process noise (the receiver's oscillator and the antenna's motion), so the
//loop is as wide as the signal allows rather than fixed. For a 2 state
//filter with random walk frequency noise q_freq the loop's natural frequency
//is (q_freq*8*pi^2*C/N0)^(1/4): with q_freq=1 (a TCXO) that's a noise
//bandwidth of about 21 Hz at 45 dB-Hz, 9 at 30 and 5 at 20.

namespace gnss {

class CarrierKF
{
public:
    //process noise: white frequency noise (cycles^2/s), random walk frequency
    //(cycles^2/s^3, the oscillator's wander) and white jerk (cycles^2/s^5,
    //the antenna's motion)
    double q_phase=0.25,q_freq=1,q_jerk=0;

    //start with these standard deviations (cycles, Hz, Hz/s)
    void reset(double sd_phase,double sd_freq,double sd_rate);

    //a coherent sum of length T s whose discriminator says the mean phase
    //error over it is e cycles, with variance r cycles^2: the corrections to
    //the phase at its end (cycles), the frequency (Hz) and the rate (Hz/s)
    void update(double e,double T,double r,double &dphase,double &dfreq,double &drate);

    //the noise bandwidth (Hz) of the last update's phase gain (for show)
    double bandwidth() const {return bw;}

    double P[3][3]={{0}};

private:
    double bw=0;
};

//a discriminator's phase error variance (cycles^2) for a coherent sum of T
//s at a C/N0 (dB-Hz): 1/(2s) rad^2 with s=C/N0*T, times (1+1/(2s)) for a
//Costas (data) discriminator, and at most what a uniform error over its
//range would give
double discriminator_variance(double cn0_dbhz,double T,bool costas);

}

#endif
