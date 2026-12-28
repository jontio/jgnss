#ifndef JFFT_BATCH_H
#define JFFT_BATCH_H

//(added for the GNSS receiver) Many forward FFTs of the same power of 2 size
//at once, in floats. B transforms are side by side: each point is a group of
//B floats, one from each transform (re[p*B+l] and im[p*B+l] are point p of
//transform l), so every butterfly does all B transforms with the CPU's SIMD
//and nothing has to be shuffled. Radix 4 (and one radix 2 stage for odd
//powers of 2), decimation in frequency, in place: the outputs come out in
//digit reversed order, and order()[p] is the output at position p. Where only
//their sizes matter (a correlation's peak) they needn't be put back in order.
//
//The plain JFFT class is untouched by this.

#include <cstddef>
#include <vector>

class JFFTBatch
{
public:
    static const int B=8;
    //size must be a power of 2 (at least 4)
    void init(int size);
    int size() const {return n;}
    //forward FFT of B transforms of size() points, in place
    void fft(float *re,float *im) const;
    //order()[p]: the output index (frequency) at position p after fft()
    const std::vector<int> &order() const {return perm;}

private:
    struct Stage
    {
        int radix=4;
        int m=1;               //quarter (or half) length of its sub transforms
        std::vector<float> tw; //radix 4: w^j,w^2j,w^3j (re,im) for j<m; radix 2: w^j
    };
    int n=0;
    std::vector<Stage> stages;
    std::vector<int> perm;
    void stage4(const Stage &st,float *re,float *im,int o_begin,int o_end) const;
    void stage2(const Stage &st,float *re,float *im,int o_begin,int o_end) const;
    void run(size_t s,int o,float *re,float *im) const;
};

#endif
