#ifndef GNSS_LNAV_PREDICT_H
#define GNSS_LNAV_PREDICT_H

#include <cstdint>
#include <map>

namespace gnss {

//GPS LNAV bits a satellite will send, from what it has sent before
//(FastChannel::predict_bit). Words 3 to 10 of subframes 1 to 3 are the same
//every 30 s frame until the ephemeris changes (every 2 hours), the TLM word is
//the same in every subframe, and the HOW is the time with flags that hardly
//change. Words 2 and 10 end with D29=D30=0, so a subframe's bits only depend
//on its own words: word w's bits are known once words 1 to w are (from 3, just
//3 to w: the HOW ends with D29=D30=0 too). Subframes 4 and 5 go through 25
//pages, so theirs repeat every 12.5 minutes. So once a satellite's words have
//been read, about 70% of each frame's bits are known from then on
class LnavPredictor
{
public:
    //a subframe as GpsLnavDecoder gives it (its TLM and HOW passed parity;
    //word_ok says which other words did). Words that differ from what was
    //kept replace it (a new ephemeris)
    void add_subframe(const uint32_t words[10],const bool word_ok[10]);

    //the symbol at transmission time tsv (s of the GPS week): +1 for a 0
    //bit, -1 for a 1 bit, 0 if it isn't known
    int symbol(double tsv);

    //the bits sent at tsv didn't match from there on (FastChannel: a word's
    //wiped bits came out the wrong way up): that subframe's words from the
    //one at tsv on are forgotten
    void forget(double tsv);

    //the TLM word and HOW flags another satellite sends: used until this
    //one's own have been read (on the RSP1A recordings every GPS satellite
    //sent the same), so a satellite whose time is known but is too weak to
    //read its words has words 1 and 2 of every subframe
    void set_shared(uint32_t tlm_word,uint32_t how_flags);

    int words_known() const;//(for showing)

private:
    struct Sf
    {
        uint32_t w[10]={};
        bool have[10]={};
        long long z=-1;//(the subframe of the week it was last read in: subframe 1's week number is one more in the next week)
    };
    bool have_tlm=false,have_flags=false;
    uint32_t tlm=0;
    uint32_t flags=0;//the HOW's alert and anti-spoof bits
    bool have_shared=false;
    uint32_t shared_tlm=0,shared_flags=0;
    //subframes 1..3 by id, 4 and 5 by id*100+page
    std::map<int,Sf> sf;
    //the bits of the subframe last asked for
    long long cache_z=-1;
    int cache_rev=-1;
    int rev=0;
    uint8_t bits[300]={};
    int known_words=0;//words 1..known_words of it are known
    static int key(long long z);
};

}

#endif
