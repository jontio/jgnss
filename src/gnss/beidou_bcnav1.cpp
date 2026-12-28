#include "beidou_bcnav1.h"
#include "galileo_inav.h"
#include "nav_bits.h"

#include <cmath>
#include <cstring>

namespace gnss {

//---- the LDPC codes' parity check matrices (BDS-SIS-ICD-B1C-1.0 6.2.2.2 and
//6.2.2.3): for each row the 4 columns (GF(64) symbols, 0 based) and their
//elements (GF(64) as 6 bit vectors, the primitive polynomial x^6+x+1). The
//same numbers as PocketSDR's sdr_ldpc.c
static const unsigned char SF2_IDX[100][4]={
    { 11, 62,102,150}, {  9, 60,100,148}, {  0, 51,142,197}, { 22, 80,116,154},
    {  4, 90,131,177}, { 47, 95,138,191}, { 51, 79,146,195}, { 44, 75,142,190},
    { 13, 57,135,198}, { 24, 65,120,173}, {  6, 88,129,179}, {  7, 89,130,176},
    {  6, 58,106,158}, {  8, 60,108,160}, { 44, 92,139,188}, {  4, 56,104,156},
    { 10, 61,101,149}, { 39, 87,123,168}, { 15, 67,105,167}, { 50, 78,145,194},
    { 17, 98,151,187}, { 46, 94,137,190}, { 14, 66,104,166}, {  7, 59,107,159},
    { 21, 83,119,153}, { 31, 87,114,167}, {  2, 49,140,199}, { 12, 64,106,164},
    { 40, 53,132,159}, { 19, 96,149,185}, { 16, 68,112,168}, { 14, 58,132,199},
    { 34, 69,125,162}, { 23, 75,119,175}, { 42, 96,144,192}, {  8, 63,103,151},
    { 23, 81,117,155}, { 24, 93,111,182}, { 20, 72,116,172}, { 17, 69,113,169},
    { 34, 82,130,182}, {  1, 53,101,153}, { 46, 73,140,188}, { 13, 65,107,165},
    {  2, 54,102,154}, { 18, 70,114,170}, { 26, 67,122,175}, { 29, 77,125,177},
    { 36, 84,120,169}, { 25, 94,108,183}, { 39, 89,137,185}, { 21, 73,117,173},
    { 28, 76,124,176}, { 36, 90,138,186}, { 33, 68,124,161}, { 12, 56,134,197},
    { 29, 85,112,165}, { 45, 93,136,189}, { 27, 64,123,172}, { 28, 84,115,164},
    { 25, 66,121,174}, { 37, 85,121,170}, {  3, 50,141,196}, { 48, 76,147,192},
    { 35, 70,126,163}, { 32, 80,128,180}, {  0, 52,100,152}, { 43, 52,135,158},
    { 35, 83,131,183}, { 10, 62,110,162}, { 19, 71,115,171}, { 15, 59,133,196},
    { 33, 81,129,181}, { 41, 54,133,156}, { 20, 82,118,152}, { 38, 86,122,171},
    { 30, 78,126,178}, {  9, 61,109,161}, { 26, 95,109,180}, { 45, 72,143,191},
    {  1, 48,143,198}, { 40, 98,146,194}, { 18, 99,148,184}, {  5, 57,105,157},
    { 41, 99,147,195}, { 31, 79,127,179}, {  3, 55,103,155}, { 22, 74,118,174},
    { 37, 91,139,187}, {  5, 91,128,178}, { 30, 86,113,166}, { 43, 97,145,193},
    { 16, 97,150,186}, { 11, 63,111,163}, { 32, 71,127,160}, { 42, 55,134,157},
    { 38, 88,136,184}, { 47, 74,141,189}, { 49, 77,144,193}, { 27, 92,110,181}};
static const unsigned char SF2_ELE[100][4]={
    { 35, 13, 51, 60}, {  1, 44, 53, 24}, {  1, 45, 15,  6}, { 45, 15,  6,  1},
    {  1, 44, 53, 24}, {  1, 45, 15,  6}, { 35, 46, 56, 15}, {  6,  1, 45, 15},
    { 15,  6,  1, 45}, { 44, 53, 24,  1}, { 24,  1, 44, 30}, {  1, 45, 15,  6},
    { 30, 24,  1, 44}, { 24,  1, 44, 30}, { 45, 15,  6,  1}, { 17, 38, 49, 11},
    { 24,  1, 44, 30}, { 24,  1, 44, 53}, { 24,  1, 44, 53}, { 30, 24,  1, 44},
    { 33, 42, 14, 24}, { 33, 42, 14, 24}, { 45, 15,  6,  1}, {  1, 45, 15,  6},
    { 30, 24,  1, 44}, { 24,  1, 44, 53}, {  1, 44, 30, 24}, { 57, 25,  9, 41},
    {  1, 45, 15,  6}, {  1, 45, 15,  6}, { 42, 36, 12, 57}, {  6,  1, 45, 15},
    { 24,  1, 44, 53}, { 24,  1, 44, 30}, {  1, 45, 15,  6}, {  1, 45, 15,  6},
    { 44, 53, 24,  1}, { 30, 24,  1, 44}, {  1, 44, 30, 24}, { 53, 24,  1, 44},
    {  1, 44, 53, 24}, { 27, 28, 30, 31}, { 53, 24,  1, 44}, { 24,  1, 44, 30},
    { 45, 15,  6,  1}, { 30, 24,  1, 44}, {  1, 45, 15,  6}, { 26, 22, 14,  2},
    { 35, 13, 18, 60}, { 45, 15,  6,  1}, { 30,  1, 44,  7}, {  6,  1, 45, 15},
    {  6,  1, 45, 15}, { 53, 24,  1, 44}, { 24,  1, 44, 53}, { 30, 24,  1, 44},
    {  1, 44, 30, 24}, { 44, 53, 24,  1}, { 53, 24,  1, 44}, { 44, 30, 24,  1},
    { 30, 24,  1, 44}, {  1, 44, 30, 24}, {  1, 44, 30, 24}, { 41, 16, 29, 51},
    {  1, 44, 30, 24}, { 38, 23, 22,  7}, { 44, 53, 24,  1}, {  1, 45, 15,  6},
    { 30, 24,  1, 44}, { 53, 24,  1, 44}, {  6,  1, 45, 15}, { 24,  1, 44, 53},
    { 35, 46, 56, 15}, {  5, 33, 42, 14}, { 54,  7, 38, 23}, {  1, 45, 15,  6},
    { 44, 30, 24,  1}, {  6,  1, 45, 15}, { 53, 24,  1, 44}, { 44, 53, 24,  1},
    {  1, 44, 53, 24}, {  1, 44, 30, 24}, { 44, 30, 24,  1}, {  1, 44, 53, 24},
    { 45, 15,  6,  1}, {  6,  1, 45, 15}, {  1, 44, 53, 24}, { 42, 47, 37, 32},
    { 51, 60, 35, 13}, { 29, 28, 30, 31}, {  6,  1, 45, 15}, { 24,  1, 44, 53},
    { 44, 53, 24,  1}, { 44, 30, 24,  1}, { 38, 49, 11, 17}, { 44, 30, 24,  1},
    { 24,  1, 44, 30}, { 24,  1, 44, 30}, {  1, 44, 53, 24}, { 53, 24,  1, 44}};
static const unsigned char SF3_IDX[44][4]={
    { 14, 35, 56, 70}, { 11, 29, 55, 73}, { 13, 39, 53, 69}, { 15, 34, 57, 71},
    {  1, 27, 45, 54}, { 23, 41, 63, 87}, {  2, 20, 46, 68}, {  6, 24, 50, 61},
    {  2, 26, 61, 79}, {  9, 33, 59, 77}, {  4, 30, 48, 74}, { 22, 42, 59, 76},
    { 12, 38, 52, 68}, { 23, 43, 58, 77}, { 19, 21, 63, 64}, { 11, 25, 65, 82},
    { 17, 39, 44, 75}, {  9, 35, 49, 72}, { 19, 29, 66, 84}, { 13, 36, 56, 82},
    { 17, 43, 67, 81}, { 22, 40, 62, 86}, {  3, 21, 47, 69}, { 10, 24, 64, 83},
    {  0, 37, 70, 86}, {  5, 31, 49, 75}, {  4, 40, 53, 84}, {  5, 41, 52, 85},
    { 18, 28, 67, 85}, {  0, 26, 44, 55}, { 10, 28, 54, 72}, {  7, 30, 50, 81},
    {  1, 36, 71, 87}, { 16, 38, 45, 74}, {  8, 34, 48, 73}, {  8, 32, 58, 76},
    { 12, 37, 57, 83}, {  6, 31, 51, 80}, { 15, 33, 47, 79}, { 16, 42, 66, 80},
    {  7, 25, 51, 60}, {  3, 27, 60, 78}, { 14, 32, 46, 78}, { 18, 20, 62, 65}};
static const unsigned char SF3_ELE[44][4]={
    { 30, 24,  1, 44}, { 24,  1, 44, 30}, { 40, 32, 61, 18}, { 53, 24,  1, 44},
    { 51, 60, 35, 13}, { 18, 15, 32, 61}, { 15,  6,  1, 45}, { 30, 24,  1, 44},
    {  6,  1, 45, 15}, { 45, 15,  6,  1}, {  1, 45, 15,  6}, {  1, 44, 53, 24},
    { 24,  1, 44, 53}, { 44, 30, 24,  1}, { 34, 33, 45, 36}, { 55,  9, 34,  3},
    {  1, 44, 53, 24}, { 61, 47, 20,  8}, { 53, 24,  1, 44}, { 15,  6,  1, 45},
    { 13, 18, 60, 35}, { 45, 15,  6,  1}, { 24,  1, 44, 53}, { 37, 32, 52, 47},
    { 44, 53, 24,  1}, { 39, 36, 34, 33}, { 44, 35, 31, 50}, { 12, 25, 36, 14},
    { 15, 35, 46, 56}, { 53, 24,  1, 44}, {  1, 44, 53, 24}, { 24,  1, 44, 30},
    { 44, 30, 24,  1}, { 15,  6,  1, 45}, { 30, 24,  1, 44}, {  2, 50, 22, 14},
    { 33, 42, 14,  5}, { 34,  3, 55,  9}, { 44, 35, 61, 50}, { 15,  6,  1, 45},
    { 45, 15,  6,  1}, {  1, 44, 30, 24}, {  6,  1, 45, 15}, {  1, 44, 53, 24}};

//---- GF(64)
namespace {
struct Gf
{
    unsigned char mul[64][64];
    unsigned char inv[64];
    Gf()
    {
        unsigned char vec[63];
        int pw[64];
        unsigned v=1;
        for(int p=0;p<63;p++)
        {
            vec[p]=(unsigned char)v;
            pw[v]=p;
            v<<=1;
            if(v&64)v^=0x43;//x^6 = x+1
        }
        std::memset(mul,0,sizeof(mul));
        std::memset(inv,0,sizeof(inv));
        for(int a=1;a<64;a++)
        {
            for(int b=1;b<64;b++)mul[a][b]=vec[(pw[a]+pw[b])%63];
            inv[a]=vec[(63-pw[a])%63];
        }
    }
};
const Gf &gf(){static const Gf g;return g;}

struct Code
{
    int m,n;             //checks, symbols (the first n-m are the data)
    const unsigned char (*idx)[4];
    const unsigned char (*ele)[4];
    std::vector<std::vector<int>> var_edges;//each symbol's edges (row*4+j)
};
Code make_code(int m,int n,const unsigned char (*idx)[4],const unsigned char (*ele)[4])
{
    Code c;
    c.m=m;
    c.n=n;
    c.idx=idx;
    c.ele=ele;
    c.var_edges.assign(n,{});
    for(int i=0;i<m;i++)for(int j=0;j<4;j++)c.var_edges[idx[i][j]].push_back(i*4+j);
    return c;
}
//(the channels decode in parallel: statics initialised once, thread safely)
const Code &code(int sf)
{
    static const Code c2=make_code(100,200,SF2_IDX,SF2_ELE);
    static const Code c3=make_code(44,88,SF3_IDX,SF3_ELE);
    return (sf==2)?c2:c3;
}

void walsh(double *p)
{
    for(int h=1;h<64;h*=2)
        for(int i=0;i<64;i+=2*h)
            for(int j=i;j<i+h;j++)
            {
                const double a=p[j],b=p[j+h];
                p[j]=a+b;
                p[j+h]=a-b;
            }
}

void normalise(double *p)
{
    double mx=0,sum=0;
    for(int x=0;x<64;x++)mx=std::max(mx,p[x]);
    if(!(mx>0))
    {
        for(int x=0;x<64;x++)p[x]=1.0/64;
        return;
    }
    const double floor_=mx*1e-15;
    for(int x=0;x<64;x++)
    {
        if(p[x]<floor_)p[x]=floor_;
        sum+=p[x];
    }
    for(int x=0;x<64;x++)p[x]/=sum;
}

bool parity_ok(const Code &c,const std::vector<unsigned char> &v)
{
    const Gf &g=gf();
    for(int i=0;i<c.m;i++)
    {
        unsigned char s=0;
        for(int j=0;j<4;j++)s^=g.mul[c.ele[i][j]][v[c.idx[i][j]]];
        if(s)return false;
    }
    return true;
}
}

bool bcnav1_ldpc_decode(int sf,const float *soft,std::vector<uint8_t> &bits)
{
    const Code &c=code(sf);
    const Gf &g=gf();
    const int n=c.n,ne=c.m*4;
    //each symbol's probabilities from its 6 bits' soft values, scaled so
    //the average bit is |LLR| 4 (as PocketSDR)
    double ave=0;
    for(int i=0;i<n*6;i++)ave+=std::abs(soft[i]);
    ave/=n*6;
    if(!(ave>0))return false;
    const double scale=4.0/ave;
    std::vector<double> Pc((size_t)n*64),V2C((size_t)ne*64),C2V((size_t)ne*64);
    std::vector<unsigned char> v(n);
    for(int i=0;i<n;i++)
    {
        double llr[6];
        unsigned char hard=0;
        for(int j=0;j<6;j++)
        {
            const double s=soft[i*6+j];
            hard=(unsigned char)((hard<<1)|(s<0?1:0));
            llr[j]=std::abs(s)*scale;
        }
        v[i]=hard;
        for(int x=0;x<64;x++)
        {
            double cost=0;
            const unsigned d=(unsigned)x^hard;
            for(int j=0;j<6;j++)if(d&(1u<<(5-j)))cost+=llr[j];
            Pc[(size_t)i*64+x]=std::exp(-cost);
        }
        normalise(&Pc[(size_t)i*64]);
    }
    if(!parity_ok(c,v))
    {
        //the messages along the edges in the edge's domain (y = h x)
        for(int e=0;e<ne;e++)
        {
            const int i=c.idx[e/4][e%4];
            const unsigned char *mul=g.mul[c.ele[e/4][e%4]];
            for(int x=0;x<64;x++)V2C[(size_t)e*64+mul[x]]=Pc[(size_t)i*64+x];
        }
        bool ok=false;
        for(int it=0;(it<30)&&!ok;it++)
        {
            //checks: each edge gets the XOR convolution of the row's others
            for(int r=0;r<c.m;r++)
            {
                double T[4][64];
                for(int j=0;j<4;j++)
                {
                    std::memcpy(T[j],&V2C[(size_t)(r*4+j)*64],sizeof(T[j]));
                    walsh(T[j]);
                }
                for(int j=0;j<4;j++)
                {
                    double *out=&C2V[(size_t)(r*4+j)*64];
                    for(int x=0;x<64;x++)
                    {
                        double p=1;
                        for(int k=0;k<4;k++)if(k!=j)p*=T[k][x];
                        out[x]=p;
                    }
                    walsh(out);
                    normalise(out);
                }
            }
            //symbols
            for(int i=0;i<n;i++)
            {
                const std::vector<int> &ed=c.var_edges[i];
                double post[64];
                for(int x=0;x<64;x++)post[x]=Pc[(size_t)i*64+x];
                for(int e:ed)
                {
                    const unsigned char *mul=g.mul[c.ele[e/4][e%4]];
                    for(int x=0;x<64;x++)post[x]*=C2V[(size_t)e*64+mul[x]];
                }
                int best=0;
                for(int x=1;x<64;x++)if(post[x]>post[best])best=x;
                v[i]=(unsigned char)best;
                for(int e:ed)
                {
                    double out[64];
                    for(int x=0;x<64;x++)out[x]=Pc[(size_t)i*64+x];
                    for(int f:ed)
                    {
                        if(f==e)continue;
                        const unsigned char *mul=g.mul[c.ele[f/4][f%4]];
                        for(int x=0;x<64;x++)out[x]*=C2V[(size_t)f*64+mul[x]];
                    }
                    normalise(out);
                    const unsigned char *mul=g.mul[c.ele[e/4][e%4]];
                    for(int x=0;x<64;x++)V2C[(size_t)e*64+mul[x]]=out[x];
                }
            }
            ok=parity_ok(c,v);
        }
        if(!ok)return false;
    }
    //the data: the first n-m symbols
    const int k=n-c.m;
    bits.assign((size_t)k*6,0);
    for(int i=0;i<k;i++)for(int j=0;j<6;j++)bits[(size_t)i*6+j]=(v[i]>>(5-j))&1;
    return true;
}

std::vector<uint8_t> bcnav1_ldpc_encode(int sf,const std::vector<uint8_t> &bits)
{
    //the parity symbols p solve B p = A u (characteristic 2), with H = [A B]
    const Code &c=code(sf);
    const Gf &g=gf();
    const int k=c.n-c.m,m=c.m;
    std::vector<unsigned char> u(k);
    for(int i=0;i<k;i++)
    {
        unsigned char s=0;
        for(int j=0;j<6;j++)s=(unsigned char)((s<<1)|(bits[(size_t)i*6+j]&1));
        u[i]=s;
    }
    std::vector<std::vector<unsigned char>> M(m,std::vector<unsigned char>(m+1,0));
    for(int r=0;r<m;r++)for(int j=0;j<4;j++)
    {
        const int col=c.idx[r][j];
        if(col<k)M[r][m]^=g.mul[c.ele[r][j]][u[col]];
        else M[r][col-k]^=c.ele[r][j];
    }
    for(int col=0;col<m;col++)
    {
        int p=col;
        while((p<m)&&!M[p][col])p++;
        if(p==m)return {};
        std::swap(M[p],M[col]);
        const unsigned char iv=g.inv[M[col][col]];
        for(int j=col;j<=m;j++)M[col][j]=g.mul[iv][M[col][j]];
        for(int r=0;r<m;r++)if((r!=col)&&M[r][col])
        {
            const unsigned char f=M[r][col];
            for(int j=col;j<=m;j++)M[r][j]^=g.mul[f][M[col][j]];
        }
    }
    std::vector<uint8_t> out((size_t)c.n*6);
    for(int i=0;i<c.n;i++)
    {
        const unsigned char s=(i<k)?u[i]:M[i-k][m];
        for(int j=0;j<6;j++)out[(size_t)i*6+j]=(s>>(5-j))&1;
    }
    return out;
}

//---- the block interleaver: the 1728 symbols are written into 36 rows of
//48 down the columns, rows 3i and 3i+1 (i < 11) and 33..35 being subframe
//2's and rows 3i+2 subframe 3's
void bcnav1_deinterleave(const float *in,float *sf2,float *sf3)
{
    float rows[36][48];
    for(int i=0;i<36;i++)for(int j=0;j<48;j++)rows[i][j]=in[j*36+i];
    for(int i=0;i<11;i++)
    {
        std::memcpy(sf2+i*96,rows[3*i],sizeof(rows[0]));
        std::memcpy(sf2+i*96+48,rows[3*i+1],sizeof(rows[0]));
        std::memcpy(sf3+i*48,rows[3*i+2],sizeof(rows[0]));
    }
    for(int i=22;i<25;i++)std::memcpy(sf2+i*48,rows[i+11],sizeof(rows[0]));
}

void bcnav1_interleave(const std::vector<uint8_t> &sf2,const std::vector<uint8_t> &sf3,std::vector<uint8_t> &out)
{
    uint8_t rows[36][48];
    for(int i=0;i<11;i++)for(int j=0;j<48;j++)
    {
        rows[3*i][j]=sf2[(size_t)i*96+j];
        rows[3*i+1][j]=sf2[(size_t)i*96+48+j];
        rows[3*i+2][j]=sf3[(size_t)i*48+j];
    }
    for(int i=22;i<25;i++)for(int j=0;j<48;j++)rows[i+11][j]=sf2[(size_t)i*48+j];
    out.assign(1728,0);
    for(int i=0;i<36;i++)for(int j=0;j<48;j++)out[(size_t)j*36+i]=rows[i][j];
}

//---- subframe 1: BCH codewords from a shift register started with the
//value's bits reversed (the PRN: 21 bits, taps 0x17, 6 bits; the SOH: 51
//bits, taps 0x9F, 8 bits)
std::vector<uint8_t> bch_codeword(int value,int nbits,int len,unsigned tap)
{
    unsigned R=0;
    for(int i=0;i<nbits;i++)R=(R<<1)|((unsigned)(value>>i)&1u);
    std::vector<uint8_t> c(len);
    for(int i=0;i<len;i++)
    {
        c[i]=(uint8_t)(R&1u);
        unsigned x=R&tap,par=0;
        while(x)
        {
            par^=x&1u;
            x>>=1;
        }
        R=(par<<(nbits-1))|(R>>1);
    }
    return c;
}

std::vector<uint8_t> bcnav1_make_sf1(int prn,int soh)
{
    std::vector<uint8_t> a=bch_codeword(prn,6,21,0x17),b=bch_codeword(soh,8,51,0x9F);
    a.insert(a.end(),b.begin(),b.end());
    return a;
}

int bcnav1_sf1_soh(const float *s,int prn)
{
    struct Tables
    {
        std::vector<std::vector<uint8_t>> prn,soh;
        Tables()
        {
            for(int p=0;p<64;p++)prn.push_back(bch_codeword(p,6,21,0x17));
            for(int t=0;t<200;t++)soh.push_back(bch_codeword(t,8,51,0x9F));
        }
    };
    static const Tables tb;
    auto score=[&](const std::vector<uint8_t> &c,const float *x)
    {
        double v=0;
        for(size_t i=0;i<c.size();i++)v+=c[i]?-x[i]:x[i];
        return v;
    };
    if((prn>=1)&&(prn<=63))
    {
        const double mine=score(tb.prn[prn],s);
        for(int p=1;p<64;p++)if((p!=prn)&&(score(tb.prn[p],s)>=mine))return -1;
    }
    int best=-1;
    double b1=-1e300,b2=-1e300;
    for(int t=0;t<200;t++)
    {
        const double v=score(tb.soh[t],s+21);
        if(v>b1)
        {
            b2=b1;
            b1=v;
            best=t;
        }
        else if(v>b2)b2=v;
    }
    //(the codewords are 51 symbols with a distance of 20 or more: the best
    //has to beat the next by a clear margin of the average symbol)
    double avg=0;
    for(int i=21;i<72;i++)avg+=std::abs(s[i]);
    avg/=51;
    if(!(b1-b2>4*avg))return -1;
    return best;
}

//---- subframe 2
bool bcnav1_parse_sf2(const std::vector<uint8_t> &b,int prn,Ephemeris &e,int &bdt_week,int &how)
{
    if(b.size()<600)return false;
    const double P2_8=1.0/256,P2_9=P2_8/2,P2_21=std::ldexp(1.0,-21),P2_30=std::ldexp(1.0,-30),P2_32=std::ldexp(1.0,-32),
                 P2_34=std::ldexp(1.0,-34),P2_44=std::ldexp(1.0,-44),P2_50=std::ldexp(1.0,-50),P2_57=std::ldexp(1.0,-57),P2_66=std::ldexp(1.0,-66);
    bdt_week=(int)getbitu(b,0,13);
    how=(int)getbitu(b,13,8);
    e=Ephemeris();
    e.sat.system=System::BeiDou;
    e.sat.prn=prn;
    e.iodc=(int)getbitu(b,21,10);
    e.iode=(double)getbitu(b,31,8);
    //ephemeris I
    e.toe=getbitu(b,39,11)*300.0;
    const int sat_type=(int)getbitu(b,50,2);//1 GEO, 2 IGSO, 3 MEO
    const double a_ref=(sat_type==3)?27906100.0:42162200.0;
    const double A0=a_ref+getbits(b,52,26)*P2_9;
    e.adot=getbits(b,78,25)*P2_21;
    e.dn=getbits(b,103,17)*P2_44*PI;
    e.dndot=getbits(b,120,23)*P2_57*PI;
    e.m0=getbits(b,143,33)*P2_32*PI;
    e.e=getbitu(b,176,33)*P2_34;
    e.w=getbits(b,209,33)*P2_32*PI;
    //ephemeris II
    e.omg0=getbits(b,242,33)*P2_32*PI;
    e.i0=getbits(b,275,33)*P2_32*PI;
    e.odot=getbits(b,308,19)*P2_44*PI;
    e.idot=getbits(b,327,15)*P2_44*PI;
    e.cis=getbits(b,342,16)*P2_30;
    e.cic=getbits(b,358,16)*P2_30;
    e.crs=getbits(b,374,24)*P2_8;
    e.crc=getbits(b,398,24)*P2_8;
    e.cus=getbits(b,422,21)*P2_30;
    e.cuc=getbits(b,443,21)*P2_30;
    //clock (B3I's) and the group delays
    e.toc=getbitu(b,464,11)*300.0;
    e.af0=getbits(b,475,25)*P2_34;
    e.af1=getbits(b,500,22)*P2_50;
    e.af2=getbits(b,522,11)*P2_66;
    e.tgd2=getbits(b,533,12)*P2_34;     //(B2a's pilot)
    e.isc_b1cd=getbits(b,545,12)*P2_34;
    e.tgd_b1cp=getbits(b,557,12)*P2_34;
    e.tgd=e.tgd_b1cp;
    if(!(A0>0)||(e.e>=0.5)||(sat_type==0)||(how>=168))return false;
    e.sat_type=sat_type;
    e.sqrtA=std::sqrt(A0);
    e.week=bdt_week+1356;
    //(toe can be in the week before or after the frame's: an ephemeris sent
    //late in a week for the start of the next, or early for the end of the last)
    const double t_frame=how*3600.0;
    if(e.toe-t_frame>302400)e.week--;
    else if(t_frame-e.toe>302400)e.week++;
    e.health=0;
    e.source="decoded";
    return true;
}

std::vector<uint8_t> bcnav1_make_sf2(const Ephemeris &e,int bdt_week,int how,int sat_type)
{
    std::vector<uint8_t> b(600,0);
    auto put=[&](int pos,int n,long long v){for(int i=0;i<n;i++)b[(size_t)(pos+i)]=(uint8_t)((v>>(n-1-i))&1);};
    auto q=[](double v,double lsb){return (long long)std::llround(v/lsb);};
    const double a_ref=(sat_type==3)?27906100.0:42162200.0;
    put(0,13,bdt_week);
    put(13,8,how);
    put(21,10,e.iodc);
    put(31,8,(long long)e.iode);
    put(39,11,q(e.toe,300));
    put(50,2,sat_type);
    put(52,26,q(e.sqrtA*e.sqrtA-a_ref,1.0/512));
    put(78,25,q(e.adot,std::ldexp(1.0,-21)));
    put(103,17,q(e.dn/PI,std::ldexp(1.0,-44)));
    put(120,23,q(e.dndot/PI,std::ldexp(1.0,-57)));
    put(143,33,q(e.m0/PI,std::ldexp(1.0,-32)));
    put(176,33,q(e.e,std::ldexp(1.0,-34)));
    put(209,33,q(e.w/PI,std::ldexp(1.0,-32)));
    put(242,33,q(e.omg0/PI,std::ldexp(1.0,-32)));
    put(275,33,q(e.i0/PI,std::ldexp(1.0,-32)));
    put(308,19,q(e.odot/PI,std::ldexp(1.0,-44)));
    put(327,15,q(e.idot/PI,std::ldexp(1.0,-44)));
    put(342,16,q(e.cis,std::ldexp(1.0,-30)));
    put(358,16,q(e.cic,std::ldexp(1.0,-30)));
    put(374,24,q(e.crs,1.0/256));
    put(398,24,q(e.crc,1.0/256));
    put(422,21,q(e.cus,std::ldexp(1.0,-30)));
    put(443,21,q(e.cuc,std::ldexp(1.0,-30)));
    put(464,11,q(e.toc,300));
    put(475,25,q(e.af0,std::ldexp(1.0,-34)));
    put(500,22,q(e.af1,std::ldexp(1.0,-50)));
    put(522,11,q(e.af2,std::ldexp(1.0,-66)));
    put(533,12,q(e.tgd2,std::ldexp(1.0,-34)));
    put(545,12,q(std::isfinite(e.isc_b1cd)?e.isc_b1cd:0,std::ldexp(1.0,-34)));
    put(557,12,q(std::isfinite(e.tgd_b1cp)?e.tgd_b1cp:e.tgd,std::ldexp(1.0,-34)));
    const uint32_t crc=crc24q(std::vector<uint8_t>(b.begin(),b.begin()+576));
    put(576,24,crc);
    return b;
}

//---- subframe 3
bool bcnav1_parse_sf3(const std::vector<uint8_t> &b,BcnavSf3 &o)
{
    if(b.size()<264)return false;
    o=BcnavSf3();
    o.page=(int)getbitu(b,0,6);
    o.hs=(int)getbitu(b,6,2);
    o.dif=getbitu(b,8,1)!=0;
    o.sif=getbitu(b,9,1)!=0;
    o.aif=getbitu(b,10,1)!=0;
    o.sismai=(int)getbitu(b,11,4);
    //(the accuracy indices: SISAIoe on pages 1 and 3; SISAIoc, which is
    //t_op (in 300 s, as toe), SISAIocb, oc1 and oc2, on pages 1, 2 and 4.
    //SISAIoe and SISAIocb signed, oc1 and oc2 not: see BcnavSf3)
    if((o.page==1)||(o.page==3))
    {
        o.have_sisai_oe=true;
        o.sisai_oe=(int)getbits(b,15,5);
    }
    const int oc=(o.page==1)?20:(((o.page==2)||(o.page==4))?15:-1);
    if(oc>=0)
    {
        o.have_sisai_oc=true;
        o.t_op=getbitu(b,oc,11)*300.0;
        o.sisai_ocb=(int)getbits(b,oc+11,5);
        o.sisai_oc1=(int)getbitu(b,oc+16,3);
        o.sisai_oc2=(int)getbitu(b,oc+19,3);
    }
    const double P3=1.0/8;
    auto midi_or_reduced_sat=[&](int prn,int type,Almanac &a)
    {
        a.sat.system=System::BeiDou;
        a.sat.prn=prn;
        (void)type;
    };
    if(o.page==1)
    {
        //(SISAIoe 15..19, SISAIoc 20..41) BDGIM 42..115: alpha1 10 bits,
        //alpha2..9 8; alpha2 and 6..9 signed, alpha5's scale is -2^-3
        int p=42;
        o.iono.alpha[0]=getbitu(b,p,10)*P3;
        p+=10;
        for(int i=1;i<9;i++,p+=8)
        {
            const bool sgn=(i==1)||(i>=5);
            double v=sgn?(double)getbits(b,p,8):(double)getbitu(b,p,8);
            o.iono.alpha[i]=v*((i==4)?-P3:P3);
        }
        o.iono.valid=true;
        o.have_iono=true;
        //BDT-UTC 116..212
        p=116;
        o.utc.A0=getbits(b,p,16)*std::ldexp(1.0,-35);p+=16;
        o.utc.A1=getbits(b,p,13)*std::ldexp(1.0,-51);p+=13;
        o.utc.A2=getbits(b,p,7)*std::ldexp(1.0,-68);p+=7;
        o.utc.dt_ls=(int)getbits(b,p,8);p+=8;
        o.utc.tot=(int)getbitu(b,p,16)*16;p+=16;
        o.utc.wnt=(int)getbitu(b,p,13)+1356;p+=13;
        o.utc.wn_lsf=(int)getbitu(b,p,13)+1356;p+=13;
        o.utc.dn=(int)getbitu(b,p,3);p+=3;
        o.utc.dt_lsf=(int)getbits(b,p,8);
        o.utc.valid=true;
        o.have_utc=true;
    }
    else if(o.page==2)
    {
        //(SISAIoc 15..36) WNa 37..49, toa 50..57, 4 reduced almanacs of 38 bits
        const int wna=(int)getbitu(b,37,13);
        const double toa=getbitu(b,50,8)*4096.0;
        for(int k=0;k<4;k++)
        {
            const int p=58+38*k;
            const int prn=(int)getbitu(b,p,6);
            const int type=(int)getbitu(b,p+6,2);
            if((prn<1)||(prn>63)||(type==0))continue;
            Almanac a;
            midi_or_reduced_sat(prn,type,a);
            const double a_ref=(type==3)?27906100.0:42162200.0;
            a.week=wna+1356;
            a.toa=toa;
            a.sqrtA=std::sqrt(a_ref+getbits(b,p+8,8)*512.0);
            a.omg0=getbits(b,p+16,7)*std::ldexp(PI,-6);
            //(Phi0 = M0+w, with w 0. At either end of its range, -64 or 63
            //(-180 or +177 degrees), it's suspect: the broadcast ones were
            //for 4 of 20 satellites live (2026-11-26), each off by 15 to
            //58 degrees, as if M0+w had been clipped to the range rather
            //than wrapped round into it. Those are left out: the midi
            //almanac (page type 4) has the satellite's orbit right)
            const long long phi=getbits(b,p+23,7);
            if((phi==-64)||(phi==63))
            {
                o.reduced_at_limit++;
                continue;
            }
            a.m0=phi*std::ldexp(PI,-6);
            a.e=0;
            a.w=0;
            a.i0=(type==1)?0:55*PI/180;
            //(health: the clock's bit (8th) or B1C's (7th) set is unhealthy
            //for this receiver; B2a's doesn't matter to it)
            a.health=(getbitu(b,p+30,8)&0xC0)?1:0;
            o.almanacs.push_back(a);
        }
    }
    else if(o.page==3)
    {
        //(SISAIoe 15..19, EOP 20..157) BGTO 158..225
        int p=158;
        o.gnss_id=(int)getbitu(b,p,3);p+=3;
        o.bgto.wn0=(int)getbitu(b,p,13);p+=13;
        o.bgto.t0=(int)getbitu(b,p,16)*16;p+=16;
        o.bgto.A0=getbits(b,p,16)*std::ldexp(1.0,-35);p+=16;
        o.bgto.A1=getbits(b,p,13)*std::ldexp(1.0,-51);p+=13;
        o.bgto.A2=getbits(b,p,7)*std::ldexp(1.0,-68);
        o.bgto.valid=(o.gnss_id==1)||(o.gnss_id==2);
        o.have_bgto=o.bgto.valid;
    }
    else if(o.page==4)
    {
        //(SISAIoc 15..36) midi almanac 37..192
        int p=37;
        const int prn=(int)getbitu(b,p,6);p+=6;
        const int type=(int)getbitu(b,p,2);p+=2;
        if((prn>=1)&&(prn<=63)&&(type!=0))
        {
            Almanac a;
            midi_or_reduced_sat(prn,type,a);
            a.week=(int)getbitu(b,p,13)+1356;p+=13;
            a.toa=getbitu(b,p,8)*4096.0;p+=8;
            a.e=getbitu(b,p,11)*std::ldexp(1.0,-16);p+=11;
            const double di=getbits(b,p,11)*std::ldexp(PI,-14);p+=11;
            a.i0=((type==1)?0.0:0.30*PI)+di;
            a.sqrtA=getbitu(b,p,17)*std::ldexp(1.0,-4);p+=17;
            a.omg0=getbits(b,p,16)*std::ldexp(PI,-15);p+=16;
            a.odot=getbits(b,p,11)*std::ldexp(PI,-33);p+=11;
            a.w=getbits(b,p,16)*std::ldexp(PI,-15);p+=16;
            a.m0=getbits(b,p,16)*std::ldexp(PI,-15);p+=16;
            a.af0=getbits(b,p,11)*std::ldexp(1.0,-20);p+=11;
            a.af1=getbits(b,p,10)*std::ldexp(1.0,-37);p+=10;
            a.health=(getbitu(b,p,8)&0xC0)?1:0;
            o.almanacs.push_back(a);
        }
    }
    return true;
}

std::vector<uint8_t> bcnav1_make_sf3(const BcnavSf3 &o)
{
    std::vector<uint8_t> b(264,0);
    auto put=[&](int pos,int n,long long v){for(int i=0;i<n;i++)b[(size_t)(pos+i)]=(uint8_t)((v>>(n-1-i))&1);};
    auto q=[](double v,double lsb){return (long long)std::llround(v/lsb);};
    auto wrap=[](double a){return std::remainder(a,2*PI);};
    //(the satellite type an almanac is for: 1 GEO, 2 IGSO, 3 MEO)
    auto type_of=[](const Almanac &a){return ((a.sat.prn<=5)||(a.sat.prn>=59))?1:((a.sqrtA>6000)?2:3);};
    put(0,6,o.page);
    put(6,2,std::max(0,o.hs));
    put(8,1,o.dif);
    put(9,1,o.sif);
    put(10,1,o.aif);
    put(11,4,std::max(0,o.sismai));
    //(SISAIoe and SISAIocb as two's complement)
    if((o.page==1)||(o.page==3))put(15,5,o.sisai_oe);
    const int oc=(o.page==1)?20:(((o.page==2)||(o.page==4))?15:-1);
    if(oc>=0)
    {
        put(oc,11,std::isfinite(o.t_op)?(long long)std::llround(o.t_op/300):0);
        put(oc+11,5,o.sisai_ocb);
        put(oc+16,3,o.sisai_oc1);
        put(oc+19,3,o.sisai_oc2);
    }
    const double P3=1.0/8;
    if(o.page==1)
    {
        int p=42;
        put(p,10,q(o.iono.alpha[0],P3));
        p+=10;
        for(int i=1;i<9;i++,p+=8)put(p,8,q(o.iono.alpha[i],(i==4)?-P3:P3));
        p=116;
        put(p,16,q(o.utc.A0,std::ldexp(1.0,-35)));p+=16;
        put(p,13,q(o.utc.A1,std::ldexp(1.0,-51)));p+=13;
        put(p,7,q(o.utc.A2,std::ldexp(1.0,-68)));p+=7;
        put(p,8,o.utc.dt_ls);p+=8;
        put(p,16,o.utc.tot/16);p+=16;
        put(p,13,o.utc.wnt-1356);p+=13;
        put(p,13,o.utc.wn_lsf-1356);p+=13;
        put(p,3,o.utc.dn);p+=3;
        put(p,8,o.utc.dt_lsf);
    }
    else if((o.page==2)&&!o.almanacs.empty())
    {
        put(37,13,o.almanacs[0].week-1356);
        put(50,8,q(o.almanacs[0].toa,4096));
        for(size_t k=0;(k<4)&&(k<o.almanacs.size());k++)
        {
            const Almanac &a=o.almanacs[k];
            const int p=58+38*(int)k;
            const int type=type_of(a);
            put(p,6,a.sat.prn);
            put(p+6,2,type);
            put(p+8,8,q(a.sqrtA*a.sqrtA-((type==3)?27906100.0:42162200.0),512));
            put(p+16,7,q(wrap(a.omg0),PI/64));
            put(p+23,7,q(wrap(a.m0+a.w),PI/64));
            put(p+30,8,a.health?0x80:0);
        }
    }
    else if(o.page==3)
    {
        int p=158;
        put(p,3,o.gnss_id);p+=3;
        put(p,13,o.bgto.wn0);p+=13;
        put(p,16,o.bgto.t0/16);p+=16;
        put(p,16,q(o.bgto.A0,std::ldexp(1.0,-35)));p+=16;
        put(p,13,q(o.bgto.A1,std::ldexp(1.0,-51)));p+=13;
        put(p,7,q(o.bgto.A2,std::ldexp(1.0,-68)));
    }
    else if((o.page==4)&&!o.almanacs.empty())
    {
        const Almanac &a=o.almanacs[0];
        const int type=type_of(a);
        int p=37;
        put(p,6,a.sat.prn);p+=6;
        put(p,2,type);p+=2;
        put(p,13,a.week-1356);p+=13;
        put(p,8,q(a.toa,4096));p+=8;
        put(p,11,q(a.e,std::ldexp(1.0,-16)));p+=11;
        put(p,11,q((a.i0-((type==1)?0.0:0.30*PI))/PI,std::ldexp(1.0,-14)));p+=11;
        put(p,17,q(a.sqrtA,1.0/16));p+=17;
        put(p,16,q(wrap(a.omg0)/PI,std::ldexp(1.0,-15)));p+=16;
        put(p,11,q(a.odot/PI,std::ldexp(1.0,-33)));p+=11;
        put(p,16,q(wrap(a.w)/PI,std::ldexp(1.0,-15)));p+=16;
        put(p,16,q(wrap(a.m0)/PI,std::ldexp(1.0,-15)));p+=16;
        put(p,11,q(a.af0,std::ldexp(1.0,-20)));p+=11;
        put(p,10,q(a.af1,std::ldexp(1.0,-37)));p+=10;
        put(p,8,a.health?0x80:0);
    }
    put(240,24,crc24q(std::vector<uint8_t>(b.begin(),b.begin()+240)));
    return b;
}

std::vector<uint8_t> bcnav1_make_frame(int prn,int soh,const std::vector<uint8_t> &sf2,const std::vector<uint8_t> &sf3)
{
    std::vector<uint8_t> f=bcnav1_make_sf1(prn,soh),in;
    bcnav1_interleave(bcnav1_ldpc_encode(2,sf2),bcnav1_ldpc_encode(3,sf3),in);
    f.insert(f.end(),in.begin(),in.end());
    return f;
}

//---- frames
void BcnavDecoder::reset()
{
    cur=-1;
    syms.clear();
    count=0;
    pred_agree=pred_disagree=0;
}

float BcnavDecoder::predicted(long long frame,int pos) const
{
    if(!pred_ok||(pred_frame<0)||(frame<=pred_frame)||(pos<0)||(pos>=1800))return 0;
    const long long df=frame-pred_frame;
    const long long soh=pred_soh+df;
    //(a new hour: subframe 2's hour of the week and CRC change)
    const bool same_hour=soh<200;
    const float pol=(inverted==1)?-1.0f:1.0f;
    if(pos<72)
    {
        if((prn<1)||(prn>63))return 0;
        const int s=(int)(soh%200);
        if(s!=pred_cache_soh)
        {
            pred_sf1=bcnav1_make_sf1(prn,s);
            pred_cache_soh=s;
        }
        return (pred_sf1[pos]?-1.0f:1.0f)*pol;
    }
    if(!same_hour)return 0;
    const int8_t v=pred_sym[pos-72];
    return (float)v*pol;
}

void BcnavDecoder::add(long long frame,int pos,float soft)
{
    if((pos<0)||(pos>=1800))return;
    //(frame numbers can be negative: -1 isn't "none")
    if(syms.empty()||(frame!=cur))
    {
        reset();
        cur=frame;
        syms.assign(1800,0.0f);
    }
    syms[pos]=soft;
    count++;
    //(do the predictions still hold? the clear symbols against them)
    if(pred_ok)
    {
        const float p=predicted(frame,pos);
        if((p!=0)&&(std::abs(soft)>0))
        {
            if((soft>0)==(p>0))pred_agree++;
            else pred_disagree++;
            const int n=pred_agree+pred_disagree;
            if((n>=200)&&(pred_disagree*4>n))pred_ok=false;
        }
    }
    if(pos==1799)
    {
        if(count>=1700)finish();//(a few missing symbols are erasures)
        reset();
    }
}

//the next frames' symbols from a frame's subframe 2: re-encoded (the same
//until the hour changes); subframe 3 not known
void BcnavDecoder::predict_from(const std::vector<uint8_t> &b2,int soh)
{
    const std::vector<uint8_t> c2=bcnav1_ldpc_encode(2,b2);
    if(c2.size()!=1200)return;
    std::vector<uint8_t> vals,mask;
    bcnav1_interleave(c2,std::vector<uint8_t>(528,0),vals);
    bcnav1_interleave(std::vector<uint8_t>(1200,1),std::vector<uint8_t>(528,0),mask);
    pred_sym.assign(1728,0);
    for(int i=0;i<1728;i++)if(mask[i])pred_sym[i]=vals[i]?-1:1;
    pred_frame=cur;
    pred_soh=soh;
    pred_ok=true;
    pred_agree=pred_disagree=0;
}

void BcnavDecoder::finish()
{
    float sf2[1200],sf3[528];
    std::vector<uint8_t> b2,b3;
    //(the data's polarity: the one that decoded before first)
    const int first=(inverted>=0)?inverted:0;
    int got=-1;
    bool ok2=false,ok3=false;
    for(int t=0;(t<2)&&(got<0);t++)
    {
        const int inv=t?1-first:first;
        std::vector<float> s(syms.begin()+72,syms.end());
        if(inv)for(float &x:s)x=-x;
        bcnav1_deinterleave(s.data(),sf2,sf3);
        ok2=bcnav1_ldpc_decode(2,sf2,b2)&&(crc24q(std::vector<uint8_t>(b2.begin(),b2.begin()+576))==(uint32_t)getbitu(b2,576,24));
        ok3=bcnav1_ldpc_decode(3,sf3,b3)&&(crc24q(std::vector<uint8_t>(b3.begin(),b3.begin()+240))==(uint32_t)getbitu(b3,240,24));
        if(ok2||ok3)got=inv;
    }
    //subframe 1's seconds of the hour, with the polarity that decoded (else either)
    int soh=-1;
    for(int t=0;(t<2)&&(soh<0);t++)
    {
        const int inv=(got>=0)?got:(t?1-first:first);
        std::vector<float> s1(syms.begin(),syms.begin()+72);
        if(inv)for(float &x:s1)x=-x;
        soh=bcnav1_sf1_soh(s1.data(),prn);
        if(got>=0)break;
    }
    if(soh>=0)
    {
        sf1_frame=cur;
        sf1_soh=soh;
    }
    if(got>=0)
    {
        inverted=got;
        frames_ok++;
        if(ok2)
        {
            if(soh>=0)predict_from(b2,soh);
            acc_n=0;
            acc_key=LLONG_MIN;
        }
        if(on_frame)on_frame(cur,b2,ok2,b3,ok3,soh);
        if(ok2)return;
    }
    else frames_bad++;

    //A weak satellite: subframe 2 is the same for an hour, so frames whose
    //subframe 2 didn't decode are added up and tried together (two frames 3
    //dB, four 6: on the bench, from Es/N0 -2.5 dB for a frame alone to -6
    //dB with four). The hour is from subframe 1's seconds of the hour,
    //which its BCH code gets through at a lower C/N0 than subframe 2's LDPC
    //(else from the last frame it did decode, 18 s a frame)
    if((soh<0)&&(sf1_frame!=LLONG_MIN)&&(cur>=sf1_frame)&&(cur-sf1_frame<200))soh=(int)((sf1_soh+(cur-sf1_frame))%200);
    if(soh<0)return;
    const long long key=cur-soh;
    if(key!=acc_key)
    {
        acc.assign(1200,0.0f);
        acc_n=0;
        acc_key=key;
    }
    {
        std::vector<float> s(syms.begin()+72,syms.end());
        bcnav1_deinterleave(s.data(),sf2,sf3);
        for(int i=0;i<1200;i++)acc[(size_t)i]+=sf2[i];
        acc_n++;
    }
    if(acc_n<2)return;
    for(int t=0;t<2;t++)
    {
        const int inv=t?1-first:first;
        std::vector<float> a=acc;
        if(inv)for(float &x:a)x=-x;
        if(bcnav1_ldpc_decode(2,a.data(),b2)&&(crc24q(std::vector<uint8_t>(b2.begin(),b2.begin()+576))==(uint32_t)getbitu(b2,576,24)))
        {
            inverted=inv;
            frames_added++;
            acc_n=0;
            acc_key=LLONG_MIN;
            predict_from(b2,soh);
            if(on_frame)on_frame(cur,b2,true,std::vector<uint8_t>(),false,soh);
            return;
        }
    }
}

}
