#ifndef GNSS_RTLSDR_SOURCE_H
#define GNSS_RTLSDR_SOURCE_H

//An RTL-SDR dongle (an RTL2832U with an R820T/R828D tuner) through librtlsdr:
//an input alongside the SDRplay. Built only
//when librtlsdr is installed (GNSS_HAVE_RTLSDR); without it open() says so
//and nothing else is any different.
//
//What it gives: unsigned 8 bit IQ at up to 2.4 MS/s without losing samples,
//about +-1.1 MHz: GPS C/A, SBAS and QZSS's main lobes pass, the BOC(1,1)
//signals' (Galileo E1, BeiDou B1C, L1C) about half each. The receiver
//interpolates it x3 (UpsampleSource) so the tracking works as at 8 MS/s.

#include "sample_source.h"

#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

namespace gnss {

struct RtlSdrSettings
{
    int index=-1;            //librtlsdr's device index (-1: by serial, else the first)
    std::string serial;      //its USB serial ("" any)
    double rf_hz=1575.42e6;  //the centre asked for (the true one: rtlsdr_tuned_centre)
    double fs=2.4e6;         //the most it gives without losing samples
    double gain_db=NAN;      //the tuner's gain; NAN: chosen at the start (8 bit rms about gain_rms, no clipping)
    double gain_rms=23;      //LSB in each of I and Q (-15 dBFS)
    bool bias_t=false;       //power the antenna (an RTL-SDR Blog V3/V4's bias-T): off again at the end
    int buffers=32;          //librtlsdr's USB buffers, each buffer_bytes (a multiple of 512):
    int buffer_bytes=65536;  //32 x 64 kB is 0.44 s at 2.4 MS/s
    //kept for the receiver before the oldest go (counted as behind): 4 s, as
    //the receiver's own queue. Interpolating x3 on the receiver's reading
    //thread, that thread fell behind for the first seconds on the mini PC while
    //the searches had every core (1 s dropped 1.6 to 6.6 s in a 20 s run)
    double queue_s=4;
};

//The R820T/R828D's LO and the RTL2832U's IF as librtlsdr 2.0.2 sets them for
//a centre and a sample rate. The tuner's IF comes from its bandwidth, which
//librtlsdr sets to the sample rate (1.815 MHz at 2.4 MS/s, 1.625 at 2.048,
//3.57 at 2.56); its synthesizer rounds the LO (centre plus IF) to the nearest
//step, 439.45 Hz at L1 with a 28.8 MHz crystal (r82xx_set_pll), and the
//synthesizer adds a quarter of a step (its sigma-delta's: measured, 110 Hz at
//L1 on the mini PC's R820T at three settings); and the demodulator's IF register
//is truncated, to 6.87 Hz (rtlsdr_set_if_freq). The LO is above the signal and
//the spectrum turned back over, so a signal comes out where the asked-for
//centre plus the LO's error less the IF's puts it: 1575.42 MHz at 2.4 MS/s is
//L1+172.12 Hz. rtlsdr_get_center_freq says the asked-for one. (librtlsdr's
//integer arithmetic, so the rounding is exact. What's still left is measured
//from code minus carrier and taken out of the code's aiding)
struct RtlSdrTuning
{
    double centre_hz=NAN;    //the true centre (NAN: a rate or centre librtlsdr doesn't handle)
    double lo_error_hz=NAN;  //the LO less the one asked for
    double if_error_hz=NAN;  //the demodulator's IF less the tuner's
    uint32_t tuner_if_hz=0;  //the tuner's IF for that bandwidth
    int mix_div=0;
};
RtlSdrTuning rtlsdr_tuned_centre(uint32_t rf_hz,uint32_t fs_hz,uint32_t tuner_xtal_hz=28800000,uint32_t rtl_xtal_hz=28800000);

bool rtlsdr_available();     //built with librtlsdr
std::string rtlsdr_devices();//what librtlsdr sees: index, maker, product, serial, a line each

class RtlSdrSource:public SampleSource
{
public:
    RtlSdrSource();
    ~RtlSdrSource() override;
    //false and error() if it can't
    bool open(const RtlSdrSettings &s);
    void close();
    double sample_rate() const override;
    size_t read(cf *out,size_t n) override;
    bool is_live() const override {return true;}
    bool clock_is_now() const override {return true;}
    std::string description() const override;
    //the true centre (for the receiver's tuner offset), the tuning it's from,
    //the gain in use
    double centre_hz() const;
    RtlSdrTuning tuning() const;
    double gain_db() const;
    //samples the dongle didn't send (estimated from the wall clock: librtlsdr
    //doesn't number them), and those dropped as zeros when the receiver fell
    //more than queue_s behind
    long long lost_samples() const;
    long long behind_samples() const;
    //(the longest the receiver went without reading, and when)
    std::string reading() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

}

#endif
