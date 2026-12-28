#include "galileo_secondary_sync.h"
#include "octave_compat.h"

#include <cmath>

namespace gnss {

const char *const galileo_cs25="0011100000001010110110010";

GalileoBits galileo_bits(const std::vector<cd> &prn_points,bool pilot)
{
    GalileoBits r;
    r.bits.resize(prn_points.size());
    for(size_t i=0;i<prn_points.size();i++)r.bits[i]=heaviside_bit(prn_points[i].real());
    if(!pilot)return r;

    //find pilot signal and align and invert if needed
    const int number_of_start_bits_to_search=75;
    const int number_of_tests=5;
    if(((number_of_start_bits_to_search-1)+(25*number_of_tests))>(int)r.bits.size())
    {
        r.error="not enough demodulated bits";
        return r;
    }
    static const int secondary_prn[25]={0,0,1,1,1,0,0,0,0,0,0,0,1,0,1,0,1,1,0,1,1,0,0,1,0};//CS25
    double val_min=INFINITY;
    double val_max=-INFINITY;
    int min_loc=-1;
    int max_loc=-1;
    for(int k=1;k<=number_of_start_bits_to_search;k++)
    {
        //val=sum(sum(bitxor(secondary_prn,tmp))/(25*number_of_tests)) with tmp 25 x number_of_tests
        double val=0;
        for(int t=0;t<number_of_tests;t++)
        {
            int col_sum=0;
            for(int j=0;j<25;j++)col_sum+=secondary_prn[j]^r.bits[(k-1)+t*25+j];
            val+=col_sum/(double)(25*number_of_tests);
        }
        if(val<val_min)
        {
            val_min=val;
            min_loc=k;
        }
        if(val>val_max)
        {
            val_max=val;
            max_loc=k;
        }
    }
    int loc;
    if((1-val_max)<val_min)
    {
        r.inverted=true;
        for(int &b:r.bits)b=1-b;
        loc=max_loc;
    }
    else loc=min_loc;
    loc=(int)octave_mod(loc-1,25)+1;
    r.loc=loc;
    r.bits.erase(r.bits.begin(),r.bits.begin()+(loc-1));
    r.aligned=true;
    for(const std::string &line:galileo_25_bit_blocks(r.bits))
    {
        r.code_periods++;
        if(line==galileo_cs25)r.code_matches++;
    }
    return r;
}

std::vector<std::string> galileo_25_bit_blocks(const std::vector<int> &bits)
{
    std::vector<std::string> lines;
    int n_lines=(int)std::floor(bits.size()/25.0-1)+1;
    for(int n=0;n<n_lines;n++)
    {
        std::string s;
        for(int k=0;k<25;k++)s+=(char)('0'+bits[k+n*25]);
        lines.push_back(s);
    }
    return lines;
}

}
