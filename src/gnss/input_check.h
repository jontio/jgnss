#ifndef GNSS_INPUT_CHECK_H
#define GNSS_INPUT_CHECK_H

#include "types.h"

#include <complex>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace gnss {

typedef std::complex<float> cf;

//Finds stretches of the input that are exact copies of the samples a little
//before them. An SDR program that loses a USB buffer can put another buffer in
//its place so the sample count stays right: on the RSP1A recordings
//(SDRconnect) the place of a lost 50 ms buffer had a copy of the next one, so
//for 50 ms every satellite's signal was 50 ms early (its code a chip out, its
//carrier phase anywhere). Which copy is in the right place can't be told from
//the samples, so the receiver blanks (zeroes) all of them and the channels
//coast over the blank samples.
//
//Content defined anchors (a sample whose hash has its low 10 bits clear, about
//one in 1024) are fingerprinted with the 8 samples from them, so a copy has the
//same anchors whatever the lag. A fingerprint seen before within max_lag is
//checked over 64 samples, and the copy is then followed sample by sample to
//where it ends.
class RepeatFinder
{
public:
    struct Repeat
    {
        long long first=0;//sample number: samples first..first+len-1
        long long len=0;  //are the same as those lag samples before them
        long long lag=0;
    };

    explicit RepeatFinder(double Fs,double max_lag_s=0.25,double min_len_s=0.001);

    //the next n samples, the first being sample number first (they must
    //follow on from the last ones, else call reset first)
    void add(const cf *x,size_t n,long long first);
    //the input has ended: copies still being followed end here
    void finish();
    //start again (a gap in the input)
    void reset();

    //repeats that have ended, for the caller to take
    std::vector<Repeat> found;

    //the earliest sample a repeat found from now on can blank: samples before
    //this are final
    long long final_before() const;

private:
    long long max_lag,min_len;
    std::vector<cf> hist;//ring of the latest samples
    size_t mask=0;
    long long next=0;    //sample number of the next sample
    long long oldest=0;  //oldest sample number still in hist
    bool started=false;
    std::vector<uint32_t> keys;//per sample hash (ring like hist)
    std::unordered_map<uint64_t,long long> seen;//fingerprint -> latest sample number
    long long last_prune=0;
    struct Open {long long first,end,lag;};
    std::vector<Open> open;//copies being followed: samples first..end-1 so far
    long long covered_until=-1;//anchors before this are inside a copy found already

    const cf &at(long long s) const {return hist[(size_t)s&mask];}
    bool same(long long a,long long b) const;
    void look_at_anchor(long long s);
    void close(const Open &o);
};

}

#endif
