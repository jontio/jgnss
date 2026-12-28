#ifndef GNSS_SDRPLAY_SOURCE_H
#define GNSS_SDRPLAY_SOURCE_H

#include "sample_source.h"

#include <memory>
#include <string>

namespace gnss {

//IQ straight from an SDRplay RSP (the RSP1A) with SDRplay's API (3.x, its
//service running). Built only when CMake finds the API (GNSS_HAVE_SDRPLAY).
//
//The API numbers every sample: samples it lost (USB, or the processing
//falling behind) are put back as that many zeros, so the time stays right
//and the channels coast over them (as over a blanked lost buffer). Only
//when the loss is real, though: a jump in the numbers that goes back, or
//that the host's clock says no time went by for, isn't filled
//(sample_numbering.h).
struct SdrplaySettings
{
    double rf_hz=1575.92e6;  //centre: L1 500 kHz below it, away from the DC spike
    double fs=8e6;
    int bandwidth_khz=8000;  //the IF filter: 200, 300, 600, 1536, 5000, 6000, 7000 or 8000
    int lna_state=3;         //RSP1A L band: 0 (most gain) to 8
    int gain_reduction_db=-1;//IF gain reduction 20..59 dB, or -1 for the RSP's AGC
    int agc_setpoint_dbfs=-30;//(the RSP1A recordings from SDRconnect were about -30 dBFS)
    bool bias_t=false;       //power an active antenna through the coax
    bool bulk=true;          //bulk USB transfers rather than isochronous (better through USB passthrough, e.g. WSL)
    std::string serial;      //which RSP (empty: the first one)
};

class SdrplaySource:public SampleSource
{
public:
    SdrplaySource();
    ~SdrplaySource() override;
    //(false with error() set if there's no RSP or the API isn't running)
    bool open(const SdrplaySettings &s);
    void close();
    double sample_rate() const override;
    size_t read(cf *out,size_t n) override;
    bool is_live() const override {return true;}
    bool clock_is_now() const override {return true;}
    std::string description() const override;
    //samples the API really lost so far (put back as zeros), and how many
    //times
    long long lost_samples() const;
    long long lost_times() const;
    //and samples dropped here (also zeros) because read() wasn't keeping up
    long long behind_samples() const;
    //jumps in the API's sample numbers that weren't samples lost (they went
    //back, or the host's clock said so: sample_numbering.h), so not put back
    //as zeros. The samples in them, how many times, and the first few
    long long renumbered_samples() const;
    long long renumbered_times() const;
    std::string renumbered_first() const;
    //each decision on a jump, once, in UTC (at most every 5 s after the
    //first: NumberingReport)
    std::vector<std::string> take_notes(bool all=false) override;

    struct Impl;
private:
    std::unique_ptr<Impl> impl;
};

//whether this build has it
bool sdrplay_available();

}

#endif
