#ifndef GNSS_GPS_LNAV_DECODER_H
#define GNSS_GPS_LNAV_DECODER_H

#include "types.h"

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace gnss {

//checks gps nav data parity. port of paritycheck.m
//bits: 32 0/1 bits where the first 2 are D29* and D30* from the previous word
//word: the 24 data bits d1..d24 (inverted if D30* says so), d1 is the msb
bool gps_paritycheck(const int *bits,uint32_t &word);

//decodes c/a nav data (finds subframes with a good TLM and HOW and gets the
//TOW). port of ca_nav_decoder_class.m
class GpsLnavDecoder
{
public:
    GpsLnavDecoder();

    //valid after update() if subframe_bad_word_count<10
    double tow=NAN;
    int subframe_id=0;
    uint32_t subframe[10]={};
    bool word_ok[10]={};//which words passed parity
    int subframe_bad_word_count=10;//if not 10 then at least TLM and HOW are valid
    bool inverted=false;
    //word 10's D29 and D30 (its t bits make them 0 as sent): 1 both 1, 0 both
    //0, -1 word 10 failed parity or they differ. The polarity at the subframe's
    //end, where inverted is its HOW's, 4.8 s before
    int end_inverted=-1;

    std::function<void(const std::string&)> log;//prints the subframe like the Octave

    //erasures (FastChannel): a word that fails parity with up to 3 bits much
    //weaker than the rest (under a quarter of the median, as when the input
    //was blanked: see RepeatFinder) is taken if exactly one way of setting
    //them passes. The code's distance is 4, so with the other bits right only
    //the right way can pass
    bool erasures=false;
    int words_fixed=0;//words that passed that way

    //50Hz points one at a time please
    void update(cd bit_point);
    //the bits stopped and start again (the next one doesn't follow the last)
    void gap();

private:
    std::vector<int> buffer;//2 bits for D29 and D30 of last word and 10 words of length 30
    std::vector<float> rel; //each bit's |real part|
    bool check(int start,uint32_t &word,bool fix,double weak);
};

}

#endif
