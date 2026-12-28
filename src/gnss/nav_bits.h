#ifndef GNSS_NAV_BITS_H
#define GNSS_NAV_BITS_H

#include <cstdint>
#include <vector>

namespace gnss {

//navigation message bits are kept as vectors of 0/1, first transmitted bit
//first (msb first for every field)

//unsigned field of n bits starting at bit pos
inline uint64_t getbitu(const std::vector<uint8_t> &b,int pos,int n)
{
    uint64_t v=0;
    for(int i=0;i<n;i++)v=(v<<1)|(b[pos+i]&1);
    return v;
}

//two's complement signed field
inline int64_t getbits(const std::vector<uint8_t> &b,int pos,int n)
{
    uint64_t v=getbitu(b,pos,n);
    if(n<64&&(v>>(n-1))&1)return (int64_t)v-((int64_t)1<<n);
    return (int64_t)v;
}

inline void setbitu(std::vector<uint8_t> &b,int pos,int n,uint64_t v)
{
    for(int i=0;i<n;i++)b[pos+i]=(uint8_t)((v>>(n-1-i))&1);
}

inline void setbits(std::vector<uint8_t> &b,int pos,int n,int64_t v)
{
    setbitu(b,pos,n,(uint64_t)v&((n<64)?(((uint64_t)1<<n)-1):~(uint64_t)0));
}

}

#endif
