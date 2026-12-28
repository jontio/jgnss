#include "gps_cnav2.h"
#include "beidou_bcnav1.h"
#include "galileo_inav.h"
#include "gps_l1c_tables.h"
#include "nav_bits.h"

#include <cmath>

namespace gnss {

//---- subframe 1: the TOI's 8 LSBs through B-CNAV1's BCH(51,8) code (the
//same, the generator 763 octal: IS-GPS-800J 3.2.3.2), its MSB first and
//added to the 51

std::vector<uint8_t> cnav2_toi_symbols(int toi)
{
    const std::vector<uint8_t> c=bch_codeword(toi&0xFF,8,51,0x9F);
    const uint8_t msb=(uint8_t)((toi>>8)&1);
    std::vector<uint8_t> s(52);
    s[0]=msb;
    for(int i=0;i<51;i++)s[(size_t)i+1]=c[(size_t)i]^msb;
    return s;
}

int cnav2_decode_toi(const float *s)
{
    static const std::vector<std::vector<uint8_t>> code=[]
    {
        std::vector<std::vector<uint8_t>> v;
        for(int t=0;t<400;t++)v.push_back(cnav2_toi_symbols(t));
        return v;
    }();
    int best=-1;
    double b1=-1e300,b2=-1e300;
    for(int t=0;t<400;t++)
    {
        double v=0;
        for(int i=0;i<52;i++)v+=code[(size_t)t][(size_t)i]?-s[i]:s[i];
        if(v>b1)
        {
            b2=b1;
            b1=v;
            best=t;
        }
        else if(v>b2)b2=v;
    }
    //(as B-CNAV1's seconds of the hour: the codewords differ in 20 or more
    //symbols, so the best has to beat the next by a clear margin)
    double avg=0;
    for(int i=0;i<52;i++)avg+=std::abs(s[i]);
    avg/=52;
    if(!(b1-b2>4*avg))return -1;
    return best;
}

//---- the LDPC codes

namespace {

struct LdpcCode
{
    int m=0,n=0,k=0,g=0;
    std::vector<std::vector<int>> row_cols;//each row's columns
    //(the edges, row by row, for the decoder: their columns, and each
    //row's first edge; each column's edges)
    std::vector<int> edge_col,row_first;
    std::vector<std::vector<int>> col_edges;
};

LdpcCode make_code(const l1c_tables::Ldpc &t)
{
    LdpcCode c;
    c.m=t.m;
    c.n=t.n;
    c.k=t.k;
    c.g=t.g;
    c.row_cols.assign((size_t)c.m,{});
    for(int i=0;i<t.count;i++)c.row_cols[t.ones[i][0]].push_back(t.ones[i][1]);
    c.col_edges.assign((size_t)c.n,{});
    for(int r=0;r<c.m;r++)
    {
        c.row_first.push_back((int)c.edge_col.size());
        for(int col:c.row_cols[(size_t)r])
        {
            c.col_edges[(size_t)col].push_back((int)c.edge_col.size());
            c.edge_col.push_back(col);
        }
    }
    c.row_first.push_back((int)c.edge_col.size());
    return c;
}

const LdpcCode &ldpc_code(int sf)
{
    static const LdpcCode c2=make_code(l1c_tables::ldpc_sf2),c3=make_code(l1c_tables::ldpc_sf3);
    return (sf==2)?c2:c3;
}

}

std::vector<uint8_t> cnav2_ldpc_encode(int sf,const std::vector<uint8_t> &s)
{
    const LdpcCode &c=ldpc_code(sf);
    if(((int)s.size()!=c.k)||(c.g!=1))return {};
    //(3.2.3.4: H = [A B T; C D E], the codeword (s, p1, p2); p1 = phi^-1
    //(E T^-1 A + C) s and p2 = T^-1 (A s + B p1), phi = E T^-1 B + D = 1)
    const int mt=c.m-c.g;
    auto tinv=[&](const std::vector<uint8_t> &x)
    {
        //T^-1 x: T is lower triangular with ones on its diagonal
        std::vector<uint8_t> y((size_t)mt,0);
        for(int r=0;r<mt;r++)
        {
            uint8_t v=x[(size_t)r];
            for(int col:c.row_cols[(size_t)r])
            {
                const int j=col-(c.k+c.g);
                if((j>=0)&&(j<r))v^=y[(size_t)j];
            }
            y[(size_t)r]=v;
        }
        return y;
    };
    std::vector<uint8_t> As((size_t)mt,0);
    for(int r=0;r<mt;r++)for(int col:c.row_cols[(size_t)r])if(col<c.k)As[(size_t)r]^=s[(size_t)col];
    const std::vector<uint8_t> y=tinv(As);
    uint8_t p1=0;
    for(int col:c.row_cols[(size_t)c.m-1])
    {
        if(col<c.k)p1^=s[(size_t)col];
        else if(col>=c.k+c.g)p1^=y[(size_t)(col-(c.k+c.g))];
    }
    std::vector<uint8_t> x=As;
    for(int r=0;r<mt;r++)for(int col:c.row_cols[(size_t)r])if(col==c.k)x[(size_t)r]^=p1;
    const std::vector<uint8_t> p2=tinv(x);
    std::vector<uint8_t> cw=s;
    cw.push_back(p1);
    cw.insert(cw.end(),p2.begin(),p2.end());
    return cw;
}

bool cnav2_ldpc_decode(int sf,const float *soft,std::vector<uint8_t> &bits)
{
    //normalised min-sum, flooding (scaling the input changes nothing)
    const LdpcCode &c=ldpc_code(sf);
    const size_t E=c.edge_col.size();
    std::vector<float> v2c(E),c2v(E,0.0f),total((size_t)c.n);
    std::vector<uint8_t> hard((size_t)c.n);
    for(size_t e=0;e<E;e++)v2c[e]=soft[c.edge_col[e]];
    for(int i=0;i<c.n;i++)hard[(size_t)i]=(soft[i]<0)?1:0;
    auto syndrome_ok=[&]
    {
        for(int r=0;r<c.m;r++)
        {
            uint8_t p=0;
            for(int col:c.row_cols[(size_t)r])p^=hard[(size_t)col];
            if(p)return false;
        }
        return true;
    };
    bool ok=syndrome_ok();
    const float alpha=0.75f;
    for(int it=0;(it<50)&&!ok;it++)
    {
        for(int r=0;r<c.m;r++)
        {
            const int a=c.row_first[(size_t)r],b=c.row_first[(size_t)r+1];
            float min1=INFINITY,min2=INFINITY;
            int at=-1,neg=0;
            for(int e=a;e<b;e++)
            {
                const float v=v2c[(size_t)e],m=std::abs(v);
                neg^=(v<0);
                if(m<min1)
                {
                    min2=min1;
                    min1=m;
                    at=e;
                }
                else if(m<min2)min2=m;
            }
            for(int e=a;e<b;e++)
            {
                const float m=(e==at)?min2:min1;
                const int s=neg^(v2c[(size_t)e]<0);
                c2v[(size_t)e]=(s?-alpha:alpha)*m;
            }
        }
        for(int col=0;col<c.n;col++)
        {
            float t=soft[col];
            for(int e:c.col_edges[(size_t)col])t+=c2v[(size_t)e];
            total[(size_t)col]=t;
            hard[(size_t)col]=(t<0)?1:0;
            for(int e:c.col_edges[(size_t)col])v2c[(size_t)e]=t-c2v[(size_t)e];
        }
        ok=syndrome_ok();
    }
    bits.assign(hard.begin(),hard.begin()+c.k);
    return ok;
}

//---- the interleaver: written in 38 rows of 46, read out by columns

void cnav2_interleave(const uint8_t *in,uint8_t *out)
{
    int k=0;
    for(int col=0;col<46;col++)for(int row=0;row<38;row++)out[k++]=in[row*46+col];
}

void cnav2_deinterleave(const float *in,float *out)
{
    int k=0;
    for(int col=0;col<46;col++)for(int row=0;row<38;row++)out[row*46+col]=in[k++];
}

std::vector<uint8_t> cnav2_with_crc(const std::vector<uint8_t> &bits)
{
    std::vector<uint8_t> b=bits;
    b.resize(bits.size()+24,0);
    setbitu(b,(int)bits.size(),24,crc24q(bits));
    return b;
}

bool cnav2_crc_ok(const std::vector<uint8_t> &b)
{
    if(b.size()<25)return false;
    const size_t n=b.size()-24;
    return crc24q(std::vector<uint8_t>(b.begin(),b.begin()+(long)n))==(uint32_t)getbitu(b,(int)n,24);
}

std::vector<uint8_t> cnav2_make_frame(int toi,const std::vector<uint8_t> &sf2,const std::vector<uint8_t> &sf3)
{
    std::vector<uint8_t> f=cnav2_toi_symbols(toi);
    const std::vector<uint8_t> c2=cnav2_ldpc_encode(2,sf2),c3=cnav2_ldpc_encode(3,sf3);
    std::vector<uint8_t> both=c2;
    both.insert(both.end(),c3.begin(),c3.end());
    std::vector<uint8_t> sent(1748);
    cnav2_interleave(both.data(),sent.data());
    f.insert(f.end(),sent.begin(),sent.end());
    return f;
}

//---- subframe 2: its fields (IS-GPS-800J Figure 3.5-1 and Table 3.5-1;
//positions 1 based as the ICD numbers them, signed in two's complement)

namespace {

const double OMEGA_DOT_REF=-2.6e-9;//semicircles/s (3.5.3.6)

struct Field
{
    int pos,len;
    bool sign;
    double lsb;
};
//(the order of Sf2Value)
const Field SF2[]={
    {1,13,false,1},        //WN
    {14,8,false,1},        //ITOW
    {22,11,false,300},     //top
    {33,1,false,1},        //L1C health
    {34,5,true,1},         //URA_ED index
    {39,11,false,300},     //toe
    {50,26,true,1.0/512},  //delta A (m)
    {76,25,true,0},        //A dot (2^-21 m/s)
    {101,17,true,0},       //delta n0 (2^-44 semicircles/s)
    {118,23,true,0},       //delta n0 dot (2^-57 semicircles/s^2)
    {141,33,true,0},       //M0 (2^-32 semicircles)
    {174,33,false,0},      //e (2^-34)
    {207,33,true,0},       //omega
    {240,33,true,0},       //OMEGA0
    {273,33,true,0},       //i0
    {306,17,true,0},       //delta OMEGA dot (2^-44 semicircles/s)
    {323,15,true,0},       //IDOT (2^-44 semicircles/s)
    {338,16,true,0},       //Cis (2^-30 rad)
    {354,16,true,0},       //Cic
    {370,24,true,1.0/256}, //Crs (m)
    {394,24,true,1.0/256}, //Crc
    {418,21,true,0},       //Cus (2^-30 rad)
    {439,21,true,0},       //Cuc
    {460,5,true,1},        //URA_NED0 index
    {465,3,false,1},       //URA_NED1 index
    {468,3,false,1},       //URA_NED2 index
    {471,26,true,0},       //af0 (2^-35 s)
    {497,20,true,0},       //af1 (2^-48)
    {517,10,true,0},       //af2 (2^-60)
    {527,13,true,0},       //TGD (2^-35 s)
    {540,13,true,0},       //ISC_L1CP
    {553,13,true,0},       //ISC_L1CD
    {566,1,false,1},       //ISF
    {567,8,false,1},       //WN_op
};
enum Sf2Value {WN,ITOW,TOP,HEALTH,URA_ED,TOE,DA,ADOT,DN0,DN0DOT,M0,ECC,OMEGA,OMEGA0,I0,DODOT,IDOT,CIS,CIC,CRS,CRC,CUS,CUC,
               NED0,NED1,NED2,AF0,AF1,AF2,TGD,ISCP,ISCD,ISF,WNOP,SF2_COUNT};

double lsb_of(int i)
{
    static const int p2[SF2_COUNT]={0,0,0,0,0,0,0,-21,-44,-57,-32,-34,-32,-32,-32,-44,-44,-30,-30,0,0,-30,-30,0,0,0,-35,-48,-60,-35,-35,-35,0,0};
    return (SF2[i].lsb!=0)?SF2[i].lsb:std::ldexp(1.0,p2[i]);
}

double sf2_get(const std::vector<uint8_t> &b,int i)
{
    const Field &f=SF2[i];
    const double v=f.sign?(double)getbits(b,f.pos-1,f.len):(double)getbitu(b,f.pos-1,f.len);
    return v*lsb_of(i);
}

void sf2_put(std::vector<uint8_t> &b,int i,double x)
{
    const Field &f=SF2[i];
    const long long q=std::llround(x/lsb_of(i));
    if(f.sign)setbits(b,f.pos-1,f.len,q);
    else setbitu(b,f.pos-1,f.len,(uint64_t)q);
}

double a_ref(const SatId &sat){return sat.qzss()?42164200.0:26559710.0;}

}

void cnav2_parse_sf2(const std::vector<uint8_t> &b,const SatId &sat,Ephemeris &e,int &itow)
{
    e=Ephemeris();
    e.sat=sat;
    e.cnav2=true;
    e.source="decoded";
    e.iode=-1;
    e.week=(int)sf2_get(b,WN);
    itow=(int)sf2_get(b,ITOW);
    e.t_op=sf2_get(b,TOP);
    e.health=(int)sf2_get(b,HEALTH);
    e.ura=(int)sf2_get(b,URA_ED);
    e.toe=sf2_get(b,TOE);
    e.toc=e.toe;//(3.5.3.7.1: the clock's reference time is toe)
    e.sqrtA=std::sqrt(a_ref(sat)+sf2_get(b,DA));
    e.adot=sf2_get(b,ADOT);
    e.dn=sf2_get(b,DN0)*PI;
    e.dndot=sf2_get(b,DN0DOT)*PI;
    e.m0=sf2_get(b,M0)*PI;
    e.e=sf2_get(b,ECC);
    e.w=sf2_get(b,OMEGA)*PI;
    e.omg0=sf2_get(b,OMEGA0)*PI;
    e.i0=sf2_get(b,I0)*PI;
    e.odot=(OMEGA_DOT_REF+sf2_get(b,DODOT))*PI;
    e.idot=sf2_get(b,IDOT)*PI;
    e.cis=sf2_get(b,CIS);
    e.cic=sf2_get(b,CIC);
    e.crs=sf2_get(b,CRS);
    e.crc=sf2_get(b,CRC);
    e.cus=sf2_get(b,CUS);
    e.cuc=sf2_get(b,CUC);
    e.ura_ned0=(int)sf2_get(b,NED0);
    e.ura_ned1=(int)sf2_get(b,NED1);
    e.ura_ned2=(int)sf2_get(b,NED2);
    e.af0=sf2_get(b,AF0);
    e.af1=sf2_get(b,AF1);
    e.af2=sf2_get(b,AF2);
    e.tgd=sf2_get(b,TGD);
    e.isc_l1cp=sf2_get(b,ISCP);
    e.isc_l1cd=sf2_get(b,ISCD);
    e.isf=(int)sf2_get(b,ISF);
    e.wn_op=(int)sf2_get(b,WNOP);
}

std::vector<uint8_t> cnav2_build_sf2(const Ephemeris &e,int itow)
{
    std::vector<uint8_t> b(576,0);
    sf2_put(b,WN,e.week%8192);
    sf2_put(b,ITOW,itow);
    sf2_put(b,TOP,std::isfinite(e.t_op)?e.t_op:e.toe);
    sf2_put(b,HEALTH,e.health&1);
    sf2_put(b,URA_ED,e.ura);
    sf2_put(b,TOE,e.toe);
    sf2_put(b,DA,e.sqrtA*e.sqrtA-a_ref(e.sat));
    sf2_put(b,ADOT,e.adot);
    sf2_put(b,DN0,e.dn/PI);
    sf2_put(b,DN0DOT,e.dndot/PI);
    sf2_put(b,M0,e.m0/PI);
    sf2_put(b,ECC,e.e);
    sf2_put(b,OMEGA,e.w/PI);
    sf2_put(b,OMEGA0,e.omg0/PI);
    sf2_put(b,I0,e.i0/PI);
    sf2_put(b,DODOT,e.odot/PI-OMEGA_DOT_REF);
    sf2_put(b,IDOT,e.idot/PI);
    sf2_put(b,CIS,e.cis);
    sf2_put(b,CIC,e.cic);
    sf2_put(b,CRS,e.crs);
    sf2_put(b,CRC,e.crc);
    sf2_put(b,CUS,e.cus);
    sf2_put(b,CUC,e.cuc);
    sf2_put(b,NED0,e.ura_ned0);
    sf2_put(b,NED1,e.ura_ned1);
    sf2_put(b,NED2,e.ura_ned2);
    sf2_put(b,AF0,e.af0);
    sf2_put(b,AF1,e.af1);
    sf2_put(b,AF2,e.af2);
    sf2_put(b,TGD,e.tgd);
    sf2_put(b,ISCP,std::isfinite(e.isc_l1cp)?e.isc_l1cp:0.0);
    sf2_put(b,ISCD,std::isfinite(e.isc_l1cd)?e.isc_l1cd:0.0);
    sf2_put(b,ISF,e.isf&1);
    sf2_put(b,WNOP,(e.wn_op>0)?(e.wn_op%256):(e.week%256));
    return b;
}

//---- subframe 3

void cnav2_parse_sf3(const std::vector<uint8_t> &b,Cnav2Sf3 &o)
{
    o=Cnav2Sf3();
    auto u=[&](int pos,int len){return (double)getbitu(b,pos-1,len);};
    auto s=[&](int pos,int len){return (double)getbits(b,pos-1,len);};
    o.prn=(int)u(1,8);
    o.page=(int)u(9,6);
    if((o.page==1)||(o.page==61))
    {
        //(Figure 3.5-2, Table 3.5-3; the ionosphere's as LNAV's, IS-GPS-200 table 20-X)
        UtcParams &t=o.utc;
        t.A0=s(15,16)*std::ldexp(1.0,-35);
        t.A1=s(31,13)*std::ldexp(1.0,-51);
        t.A2=s(44,7)*std::ldexp(1.0,-68);
        t.dt_ls=(int)s(51,8);
        t.tot=(int)u(59,16)*16;
        t.wnt=(int)u(75,13);
        t.wn_lsf=(int)u(88,13);
        t.dn=(int)u(101,4);
        t.dt_lsf=(int)s(105,8);
        t.valid=true;
        IonoParams &io=o.iono;
        io.alpha[0]=s(113,8)*std::ldexp(1.0,-30);
        io.alpha[1]=s(121,8)*std::ldexp(1.0,-27);
        io.alpha[2]=s(129,8)*std::ldexp(1.0,-24);
        io.alpha[3]=s(137,8)*std::ldexp(1.0,-24);
        io.beta[0]=s(145,8)*std::ldexp(1.0,11);
        io.beta[1]=s(153,8)*std::ldexp(1.0,14);
        io.beta[2]=s(161,8)*std::ldexp(1.0,16);
        io.beta[3]=s(169,8)*std::ldexp(1.0,16);
        io.valid=true;
        o.isc_l1ca=s(177,13)*std::ldexp(1.0,-35);
        o.isc_l2c=s(190,13)*std::ldexp(1.0,-35);
        o.isc_l5i5=s(203,13)*std::ldexp(1.0,-35);
        o.isc_l5q5=s(216,13)*std::ldexp(1.0,-35);
    }
    else if(o.page==2)
    {
        //(Figure 3.5-3, Table 3.5-4)
        o.ggto_gnss=(int)u(15,3);
        o.t_ggto=(int)u(18,16)*16;
        o.wn_ggto=(int)u(34,13);
        o.a0_ggto=s(47,16)*std::ldexp(1.0,-35);
        o.a1_ggto=s(63,13)*std::ldexp(1.0,-51);
        o.a2_ggto=s(76,7)*std::ldexp(1.0,-68);
    }
    else if(o.page==6)
    {
        //(Figure 3.5-7: a text page number, then 29 8 bit characters)
        o.text_page=(int)u(15,4);
        std::vector<int> raw(29);
        for(int i=0;i<29;i++)
        {
            const int c=(int)u(19+8*i,8);
            raw[(size_t)i]=c;
            o.text+=((c>=32)&&(c<127))?(char)c:' ';
        }
        if((o.prn>=193)&&(o.prn<=202)&&(raw[0]==0x29)&&(raw[1]==0x29))o.qzss_config.assign(raw.begin()+2,raw.begin()+12);
    }
}

const char *qzss_config_name(int v)
{
    switch(v)
    {
    case Cnav2Sf3::QZSS_NONE:return "no satellite";
    case Cnav2Sf3::QZSS_RESERVED:return "reserved";
    case Cnav2Sf3::QZSS_BLOCK_II:return "Block II";
    case Cnav2Sf3::QZSS_BLOCK_III:return "Block III";
    case Cnav2Sf3::QZSS_NOT_IN_PNT:return "not in PNT service";
    }
    return "(reserved value)";
}

std::vector<uint8_t> cnav2_build_sf3_page1(int prn,const UtcParams &t,const IonoParams &io,double isc_l1ca)
{
    std::vector<uint8_t> b(250,0);
    auto pu=[&](int pos,int len,double v){setbitu(b,pos-1,len,(uint64_t)std::llround(v));};
    auto ps=[&](int pos,int len,double v){setbits(b,pos-1,len,std::llround(v));};
    pu(1,8,prn&0xFF);
    pu(9,6,1);
    ps(15,16,t.A0/std::ldexp(1.0,-35));
    ps(31,13,t.A1/std::ldexp(1.0,-51));
    ps(44,7,t.A2/std::ldexp(1.0,-68));
    ps(51,8,t.dt_ls);
    pu(59,16,t.tot/16.0);
    pu(75,13,t.wnt%8192);
    pu(88,13,t.wn_lsf%8192);
    pu(101,4,t.dn);
    ps(105,8,t.dt_lsf);
    ps(113,8,io.alpha[0]/std::ldexp(1.0,-30));
    ps(121,8,io.alpha[1]/std::ldexp(1.0,-27));
    ps(129,8,io.alpha[2]/std::ldexp(1.0,-24));
    ps(137,8,io.alpha[3]/std::ldexp(1.0,-24));
    ps(145,8,io.beta[0]/std::ldexp(1.0,11));
    ps(153,8,io.beta[1]/std::ldexp(1.0,14));
    ps(161,8,io.beta[2]/std::ldexp(1.0,16));
    ps(169,8,io.beta[3]/std::ldexp(1.0,16));
    ps(177,13,(std::isfinite(isc_l1ca)?isc_l1ca:0.0)/std::ldexp(1.0,-35));
    return b;
}

std::vector<uint8_t> cnav2_build_sf3_page6(int prn,int text_page,const std::string &text)
{
    std::vector<uint8_t> b(250,0);
    setbitu(b,0,8,(uint64_t)(prn&0xFF));
    setbitu(b,8,6,6);
    setbitu(b,14,4,(uint64_t)(text_page&15));
    for(int i=0;i<29;i++)setbitu(b,18+8*i,8,(uint64_t)(unsigned char)((i<(int)text.size())?text[(size_t)i]:' '));
    return b;
}

//---- the decoder

void Cnav2Decoder::reset()
{
    cur=-1;
    syms.clear();
    count=0;
    pred_agree=pred_disagree=0;
}

void Cnav2Decoder::predict_from(const std::vector<uint8_t> &b2,int toi)
{
    const std::vector<uint8_t> c2=cnav2_ldpc_encode(2,b2);
    if(c2.size()!=1200)return;
    std::vector<uint8_t> vals(1748,0),mask(1748,0),in(1748,0),inm(1748,0);
    for(int i=0;i<1200;i++)
    {
        in[(size_t)i]=c2[(size_t)i];
        inm[(size_t)i]=1;
    }
    cnav2_interleave(in.data(),vals.data());
    cnav2_interleave(inm.data(),mask.data());
    pred_sym.assign(1748,0);
    for(int i=0;i<1748;i++)if(mask[(size_t)i])pred_sym[(size_t)i]=vals[(size_t)i]?-1:1;
    pred_frame=cur;
    pred_toi=toi;
    pred_ok=true;
    pred_agree=pred_disagree=0;
}

float Cnav2Decoder::predicted(long long frame,int pos) const
{
    if(!pred_ok||(pred_frame<0)||(frame<=pred_frame)||(pos<0)||(pos>=1800))return 0;
    const long long toi=pred_toi+(frame-pred_frame);
    const float pol=(inverted==1)?-1.0f:1.0f;
    if(pos<52)
    {
        const std::vector<uint8_t> s=cnav2_toi_symbols((int)(toi%400));
        return (s[(size_t)pos]?-1.0f:1.0f)*pol;
    }
    //(subframe 2 has ITOW, which changes with the 2 hour epoch: the
    //predicting frame's place in its epoch is TOI-1, as TOI is the next's)
    const long long place=(pred_toi+399)%400;
    if(place+(frame-pred_frame)>=400)return 0;
    return (float)pred_sym[(size_t)(pos-52)]*pol;
}

void Cnav2Decoder::add(long long frame,int pos,float soft)
{
    if((pos<0)||(pos>=1800))return;
    if(syms.empty()||(frame!=cur))
    {
        reset();
        cur=frame;
        syms.assign(1800,0.0f);
    }
    syms[(size_t)pos]=soft;
    count++;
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
        if(count>=1700)finish();
        reset();
    }
}

void Cnav2Decoder::finish()
{
    float both[1748];
    std::vector<uint8_t> b2,b3;
    const int first=(inverted>=0)?inverted:0;
    int got=-1;
    bool ok2=false,ok3=false;
    for(int t=0;(t<2)&&(got<0);t++)
    {
        const int inv=t?1-first:first;
        std::vector<float> s(syms.begin()+52,syms.end());
        if(inv)for(float &x:s)x=-x;
        cnav2_deinterleave(s.data(),both);
        ok2=cnav2_ldpc_decode(2,both,b2)&&cnav2_crc_ok(b2);
        ok3=cnav2_ldpc_decode(3,both+1200,b3)&&cnav2_crc_ok(b3);
        if(ok2||ok3)got=inv;
    }
    int toi=-1;
    for(int t=0;(t<2)&&(toi<0);t++)
    {
        const int inv=(got>=0)?got:(t?1-first:first);
        std::vector<float> s1(syms.begin(),syms.begin()+52);
        if(inv)for(float &x:s1)x=-x;
        toi=cnav2_decode_toi(s1.data());
        if(got>=0)break;
    }
    if(toi>=0)
    {
        sf1_frame=cur;
        sf1_toi=toi;
    }
    if(got>=0)
    {
        inverted=got;
        frames_ok++;
        if(ok2)
        {
            if(toi>=0)predict_from(b2,toi);
            acc_n=0;
            acc_key=LLONG_MIN;
        }
        if(on_frame)on_frame(cur,b2,ok2,b3,ok3,toi);
        if(ok2)return;
    }
    else frames_bad++;

    //A weak satellite: subframe 2 is the same through a 2 hour ITOW epoch,
    //so frames whose subframe 2 didn't decode are added up and tried
    //together. The epoch is from the TOI (the frame's place in it), which
    //its BCH code gets through at a lower C/N0 than the LDPC
    if((toi<0)&&(sf1_frame!=LLONG_MIN)&&(cur>=sf1_frame)&&(cur-sf1_frame<400))toi=(int)((sf1_toi+(cur-sf1_frame))%400);
    if(toi<0)return;
    const long long key=cur-(long long)((toi+399)%400);
    if(key!=acc_key)
    {
        acc.assign(1200,0.0f);
        acc_n=0;
        acc_key=key;
    }
    {
        std::vector<float> s(syms.begin()+52,syms.end());
        cnav2_deinterleave(s.data(),both);
        for(int i=0;i<1200;i++)acc[(size_t)i]+=both[i];
        acc_n++;
    }
    if(acc_n<2)return;
    for(int t=0;t<2;t++)
    {
        const int inv=t?1-first:first;
        std::vector<float> a=acc;
        if(inv)for(float &x:a)x=-x;
        if(cnav2_ldpc_decode(2,a.data(),b2)&&cnav2_crc_ok(b2))
        {
            inverted=inv;
            frames_added++;
            acc_n=0;
            acc_key=LLONG_MIN;
            predict_from(b2,toi);
            if(on_frame)on_frame(cur,b2,true,std::vector<uint8_t>(),false,toi);
            return;
        }
    }
}

}
