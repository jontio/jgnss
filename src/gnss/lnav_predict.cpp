#include "lnav_predict.h"
#include "gps_lnav.h"

#include <cmath>

namespace gnss {

static const long long SUBFRAMES_PER_WEEK=100800;

//(z: subframes since the start of the week; frames of 5 start at 0, and
//subframes 4 and 5 go through their 25 pages one frame at a time)
int LnavPredictor::key(long long z)
{
    const int id=(int)(z%5)+1;
    if(id<=3)return id;
    const int page=(int)((z/5)%25)+1;
    return id*100+page;
}

void LnavPredictor::add_subframe(const uint32_t words[10],const bool word_ok[10])
{
    //the HOW has the TOW count of the next subframe, the flags and the id
    const uint32_t how=words[1];
    const long long z=((long long)((how>>7)&0x1FFFF)-1+SUBFRAMES_PER_WEEK)%SUBFRAMES_PER_WEEK;
    const int id=(int)((how>>2)&7);
    if((id<1)||(id>5)||((int)(z%5)+1!=id))return;
    tlm=words[0];
    have_tlm=true;
    flags=(how>>5)&3;
    have_flags=true;
    Sf &s=sf[key(z)];
    s.z=z;
    for(int w=2;w<10;w++)
    {
        if(word_ok[w]&&(!s.have[w]||(s.w[w]!=words[w])))
        {
            s.w[w]=words[w];
            s.have[w]=true;
        }
    }
    rev++;
}

void LnavPredictor::set_shared(uint32_t tlm_word,uint32_t how_flags)
{
    if(have_shared&&(shared_tlm==tlm_word)&&(shared_flags==how_flags))return;
    shared_tlm=tlm_word;
    shared_flags=how_flags;
    have_shared=true;
    rev++;
}

int LnavPredictor::symbol(double tsv)
{
    if(!(have_tlm||have_shared)||!std::isfinite(tsv)||(tsv<0))return 0;
    const long long z=(long long)std::floor(tsv/6.0);
    const int j=(int)std::floor((tsv-6.0*(double)z)/0.02);
    if((j<0)||(j>=300)||(z>=SUBFRAMES_PER_WEEK))return 0;
    if((z!=cache_z)||(rev!=cache_rev))
    {
        cache_z=z;
        cache_rev=rev;
        uint32_t w[10]={};
        w[0]=have_tlm?tlm:shared_tlm;
        known_words=1;
        if(have_flags||have_shared)
        {
            const uint32_t flags=have_flags?this->flags:shared_flags;
            const int id=(int)(z%5)+1;
            const long long next=(z+1)%SUBFRAMES_PER_WEEK;
            //(the t bits are solved for by the encoder)
            w[1]=((uint32_t)next<<7)|(flags<<5)|((uint32_t)id<<2);
            known_words=2;
            auto it=sf.find(key(z));
            if(it!=sf.end())
            {
                for(int k=2;k<10;k++)
                {
                    if(!it->second.have[k])break;
                    w[k]=it->second.w[k];
                    known_words=k+1;
                }
                //(subframe 1 read last week: its week number, word 3's first
                //10 bits, is one more now. Left as it was, the 1 or 2 bits
                //that change were wiped off the wrong way round at every
                //subframe 1 after the end of a week, too few for the check
                //that forgets wrong predictions, and a satellite whose
                //subframe 1 then decoded with a wrong week (live, from week
                //2130 to 2131) had the receiver take it)
                if((id==1)&&(known_words>2)&&(it->second.z>=0)&&(z<it->second.z))
                {
                    const uint32_t wn=(((w[2]>>14)&0x3FFu)+1u)&0x3FFu;
                    w[2]=(w[2]&~(0x3FFu<<14))|(wn<<14);
                }
            }
        }
        //(the last subframe's word 10 ended with D29=D30=0)
        int D29=0,D30=0;
        gps_lnav_encode_subframe(w,D29,D30,bits);
    }
    if(j/30>=known_words)return 0;
    return bits[j]?-1:1;
}

void LnavPredictor::forget(double tsv)
{
    if(!std::isfinite(tsv)||(tsv<0))return;
    const long long z=(long long)std::floor(tsv/6.0);
    const int k=(int)std::floor((tsv-6.0*(double)z)/0.6);
    if((k<0)||(k>=10))return;
    if(k<2)
    {
        //(the TLM or HOW: learnt again from the next subframe)
        have_flags=false;
        if(k==0)have_tlm=false;
    }
    auto it=sf.find(key(z));
    if(it!=sf.end())for(int w=std::max(k,2);w<10;w++)it->second.have[w]=false;
    rev++;
}

int LnavPredictor::words_known() const
{
    int n=0;
    for(const auto &kv:sf)for(int w=2;w<10;w++)n+=kv.second.have[w];
    return n+(have_tlm?1:0)+(have_flags?1:0);
}

}
