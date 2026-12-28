#include "gps_l1c_codes.h"
#include "gps_l1c_tables.h"
#include "signal_def.h"

#include <stdexcept>

namespace gnss {

std::vector<double> l1c_primary(int prn,bool pilot)
{
    if(!l1c_prn_ok(prn))throw std::invalid_argument("l1c_primary: prn must be 1..210");
    const int N=10223;
    static const std::vector<unsigned char> L=legendre_sequence(N);
    const l1c_tables::Code &t=l1c_tables::codes[prn-1];
    const int w=pilot?t.w_p:t.w_d,p=pilot?t.p_p:t.p_d;
    //W(t;w) for t = 0..p-2, the expansion 0110100, then W(t-7;w)
    static const unsigned char expansion[7]={0,1,1,0,1,0,0};
    std::vector<double> c(10230);
    for(int i=0;i<10230;i++)
    {
        int b;
        if(i<p-1)b=L[(size_t)i]^L[(size_t)((i+w)%N)];
        else if(i<p+6)b=expansion[i-(p-1)];
        else b=L[(size_t)(i-7)]^L[(size_t)((i-7+w)%N)];
        c[(size_t)i]=b?-1.0:1.0;
    }
    return c;
}

//n bits of the 11 stage generator of IS-GPS-800J figure 3.2-2: the register
//(n11..n1, n11 the MSB of init) puts out n11 each shift, n10..n1 move up
//one, and n1 takes n11 plus the polynomial's (1,m10,...,m1,1 octal) m_j n_j
static std::vector<unsigned char> overlay_lfsr(int poly,int init,int n)
{
    const int mask=(poly>>1)&0x3FF;//m1..m10 at bits 0..9, as n1..n10
    int reg=init&0x7FF;
    std::vector<unsigned char> out((size_t)n);
    for(int i=0;i<n;i++)
    {
        const int n11=(reg>>10)&1;
        out[(size_t)i]=(unsigned char)n11;
        int fb=n11;
        for(int x=reg&mask;x;x&=x-1)fb^=1;
        reg=((reg<<1)&0x7FF)|fb;
    }
    return out;
}

std::vector<double> l1c_overlay(int prn)
{
    if(!l1c_prn_ok(prn))throw std::invalid_argument("l1c_overlay: prn must be 1..210");
    const l1c_tables::Overlay &t=l1c_tables::overlays[prn-1];
    std::vector<unsigned char> s=overlay_lfsr(t.s1_poly,t.s1_init,1800);
    if(prn>=64)
    {
        //(PRNs 64..210: xor S2, 1+x^9+x^11, octal 5001)
        const std::vector<unsigned char> s2=overlay_lfsr(05001,t.s2_init,1800);
        for(size_t i=0;i<s.size();i++)s[i]^=s2[i];
    }
    std::vector<double> c(s.size());
    for(size_t i=0;i<s.size();i++)c[i]=s[i]?-1.0:1.0;
    return c;
}

int l1c_octal(const std::vector<double> &code,bool last,int n)
{
    const size_t start=last?code.size()-(size_t)n:0;
    int v=0;
    for(int i=0;i<n;i++)v=(v<<1)|((code[start+(size_t)i]<0)?1:0);
    return v;
}

}
