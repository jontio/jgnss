#include "gps_lnav_decoder.h"
#include "gps_time.h"
#include "octave_compat.h"

#include <algorithm>
#include <cmath>

namespace gnss {

bool gps_paritycheck(const int *in_bits,uint32_t &word)
{
    //parity check matrix
    //D29*,D30*,d1,...,d24,D25,..,D30
    static const int P[6][32]={
        {1,0,1,1,1,0,1,1,0,0,0,1,1,1,1,1,0,0,1,1,0,1,0,0,1,0, 1,0,0,0,0,0},
        {0,1,0,1,1,1,0,1,1,0,0,0,1,1,1,1,1,0,0,1,1,0,1,0,0,1, 0,1,0,0,0,0},
        {1,0,1,0,1,1,1,0,1,1,0,0,0,1,1,1,1,1,0,0,1,1,0,1,0,0, 0,0,1,0,0,0},
        {0,1,0,1,0,1,1,1,0,1,1,0,0,0,1,1,1,1,1,0,0,1,1,0,1,0, 0,0,0,1,0,0},
        {0,1,1,0,1,0,1,1,1,0,1,1,0,0,0,1,1,1,1,1,0,0,1,1,0,1, 0,0,0,0,1,0},
        {1,0,0,0,1,0,1,1,0,1,1,1,1,0,1,0,1,0,0,0,1,0,0,1,1,1, 0,0,0,0,0,1}};

    int bits[32];
    for(int i=0;i<32;i++)bits[i]=in_bits[i];

    //if D30* then flip data bits
    if(bits[1]==1)
    {
        for(int i=2;i<26;i++)bits[i]=1-bits[i];
    }

    bool ok=true;
    for(int r=0;r<6;r++)
    {
        int s=0;
        for(int i=0;i<32;i++)s+=P[r][i]*bits[i];
        if(s%2)ok=false;
    }

    word=0;
    for(int i=2;i<26;i++)word=(word<<1)|(uint32_t)bits[i];
    return ok;
}

static std::string bin24(uint32_t w)
{
    std::string s(24,'0');
    for(int i=0;i<24;i++)if(w&(1u<<(23-i)))s[i]='1';
    return s;
}

GpsLnavDecoder::GpsLnavDecoder()
{
    buffer.assign(2+10*30,0);
    rel.assign(2+10*30,0);
}

void GpsLnavDecoder::gap()
{
    std::fill(buffer.begin(),buffer.end(),0);
    std::fill(rel.begin(),rel.end(),0.0f);
}

bool GpsLnavDecoder::check(int start,uint32_t &word,bool fix,double weak)
{
    if(gps_paritycheck(&buffer[start],word))return true;
    if(!fix)return false;
    int pos[3],n=0;
    for(int i=start;i<start+32;i++)
    {
        if(rel[i]<weak)
        {
            if(n==3)return false;
            pos[n++]=i;
        }
    }
    if(n==0)return false;
    int good=-1;
    uint32_t good_word=0;
    for(int m=1;m<(1<<n);m++)
    {
        for(int j=0;j<n;j++)if(m&(1<<j))buffer[pos[j]]^=1;
        uint32_t w;
        bool ok=gps_paritycheck(&buffer[start],w);
        for(int j=0;j<n;j++)if(m&(1<<j))buffer[pos[j]]^=1;
        if(ok)
        {
            if(good>=0)return false;//(two ways: can't tell)
            good=m;
            good_word=w;
        }
    }
    if(good<0)return false;
    for(int j=0;j<n;j++)if(good&(1<<j))buffer[pos[j]]^=1;
    word=good_word;
    words_fixed++;
    return true;
}

void GpsLnavDecoder::update(cd bit_point)
{
    subframe_bad_word_count=10;
    tow=NAN;
    end_inverted=-1;

    //shuffle things over and put in the new bit
    buffer.erase(buffer.begin());
    buffer.push_back(std::isnan(bit_point.real())?0:heaviside_bit(bit_point.real()));
    rel.erase(rel.begin());
    rel.push_back(std::isnan(bit_point.real())?0.0f:(float)std::abs(bit_point.real()));

    //(a weak bit for the erasures: under a quarter of the median)
    double weak=-1;
    if(erasures)
    {
        std::vector<float> r=rel;
        std::nth_element(r.begin(),r.begin()+r.size()/2,r.end());
        weak=0.25*r[r.size()/2];
    }

    //see if we have a good TLM and HOW
    uint32_t TLM_word;
    bool ok=gps_paritycheck(&buffer[0],TLM_word);
    //(with erasures only where the preamble is there as it is)
    if(!ok&&erasures)
    {
        uint32_t p8=0;
        for(int i=2;i<10;i++)p8=(p8<<1)|(uint32_t)(buffer[i]^buffer[1]);
        if(p8==139)ok=check(0,TLM_word,true,weak);
    }
    uint32_t TLM_preamble=(TLM_word>>16)&255;
    if(!(ok&&(TLM_preamble==139)))return;//bit alignment with something that looks like the TLM preamble

    uint32_t HOW_word;
    ok=check(30,HOW_word,erasures,weak);
    int D29D30=buffer[60]+buffer[61];
    //for HOW the last 2 parity bits need to both be the same. this sign of them say if the signal is inverted or not. if 1,1 then we have an inverted signal
    if(!(ok&&((D29D30==0)||(D29D30==2))))return;

    int HOW_subframe_ID=(HOW_word>>2)&7;
    //TOW is for next subframe whitch is now as we have buffered 1 subrame and
    //are on the start of the prn of the first bit of the next one
    double HOW_TOW=((HOW_word>>7)&131071)*6.0;//0x1FFFF
    //(subframes are 1..5 and the TOW count under 100800: anything else is a
    //word that looks like a TLM with good words after it, not a subframe)
    if((HOW_subframe_ID<1)||(HOW_subframe_ID>5)||(HOW_TOW>=604800))return;
    tow=HOW_TOW;
    subframe_id=HOW_subframe_ID;
    inverted=(D29D30==2);
    subframe[0]=TLM_word;
    subframe[1]=HOW_word;
    word_ok[0]=word_ok[1]=true;
    subframe_bad_word_count=0;
    if(log)
    {
        if(inverted)log("signal is inverted");
        log("----Subframe ID="+std::to_string(HOW_subframe_ID)+" TOW: "+gps_tow_to_str(HOW_TOW)+" gps");
        log("----"+bin24(TLM_word));
        log("----"+bin24(HOW_word));
    }
    for(int word_n=3;word_n<=10;word_n++)
    {
        uint32_t word;
        ok=check(30*(word_n-1),word,erasures,weak);
        subframe[word_n-1]=word;
        word_ok[word_n-1]=ok;
        if(ok)
        {
            if(log)log("----"+bin24(word));
        }
        else
        {
            if(log)log("----"+bin24(word)+" bad");
            subframe_bad_word_count++;
        }
    }
    if(word_ok[9]&&(buffer[300]==buffer[301]))end_inverted=buffer[300];
    if(log)
    {
        if(subframe_bad_word_count==0)log("----YAY a good subframe");
        else log("----TLM and HOW look ok but if this is a subframe then there are bad words");
    }
}

}
