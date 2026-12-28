#include "galileo_inav.h"
#include "almanac.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace gnss {

const uint8_t galileo_inav_sync[10]={0,1,0,1,1,0,0,0,0,0};

//---- CRC-24Q. G(X)=(1+X)P(X) = 0x1864CFB

uint32_t crc24q(const std::vector<uint8_t> &bits)
{
    uint32_t crc=0;
    for(uint8_t b:bits)
    {
        uint32_t top=((crc>>23)&1)^(b&1);
        crc=(crc<<1)&0xFFFFFF;
        if(top)crc^=0x864CFB;
    }
    return crc;
}

//---- convolutional code

static inline int parity7(unsigned v)
{
    v&=0x7F;
    v^=v>>4;
    v^=v>>2;
    v^=v>>1;
    return v&1;
}

//register: bit 6 is the newest bit
static const unsigned G1=0x79;//171o
static const unsigned G2=0x5B;//133o

std::vector<uint8_t> galileo_conv_encode(const std::vector<uint8_t> &bits)
{
    std::vector<uint8_t> out;
    out.reserve(2*bits.size());
    unsigned sr=0;
    for(uint8_t b:bits)
    {
        sr=((b&1u)<<6)|(sr>>1);
        out.push_back((uint8_t)parity7(sr&G1));
        out.push_back((uint8_t)(1-parity7(sr&G2)));
    }
    return out;
}

std::vector<uint8_t> galileo_viterbi_decode(const std::vector<float> &soft,int nbits)
{
    //state = the last 6 bits (bit 5 newest). 64 states
    const int S=64;
    const float NEG=-std::numeric_limits<float>::infinity();
    std::vector<float> metric(S,NEG),next(S);
    metric[0]=0;
    std::vector<uint8_t> prev_state((size_t)nbits*S);
    //expected outputs for (state,input)
    int out1[S][2],out2[S][2];
    for(int s=0;s<S;s++)for(int b=0;b<2;b++)
    {
        unsigned sr=((unsigned)b<<6)|(unsigned)s;
        out1[s][b]=parity7(sr&G1);
        out2[s][b]=1-parity7(sr&G2);
    }
    for(int t=0;t<nbits;t++)
    {
        const float s1=soft[2*t],s2=soft[2*t+1];
        std::fill(next.begin(),next.end(),NEG);
        for(int s=0;s<S;s++)
        {
            if(metric[s]==NEG)continue;
            for(int b=0;b<2;b++)
            {
                int ns=(int)(((unsigned)b<<5)|((unsigned)s>>1));
                float m=metric[s]+(out1[s][b]?s1:-s1)+(out2[s][b]?s2:-s2);
                if(m>next[ns])
                {
                    next[ns]=m;
                    prev_state[(size_t)t*S+ns]=(uint8_t)s;
                }
            }
        }
        metric.swap(next);
    }
    //the tail takes the encoder back to state 0
    std::vector<uint8_t> bits(nbits);
    int s=0;
    if(metric[0]==NEG)s=(int)(std::max_element(metric.begin(),metric.end())-metric.begin());
    for(int t=nbits-1;t>=0;t--)
    {
        bits[t]=(uint8_t)((s>>5)&1);
        s=prev_state[(size_t)t*S+s];
    }
    return bits;
}

//---- interleaver. 30 columns x 8 rows: symbols are written down the columns
//and read along the rows

static const int IL_COLS=30,IL_ROWS=8;

std::vector<uint8_t> galileo_interleave(const std::vector<uint8_t> &in)
{
    std::vector<uint8_t> out(in.size());
    for(int r=0;r<IL_ROWS;r++)for(int c=0;c<IL_COLS;c++)out[r*IL_COLS+c]=in[c*IL_ROWS+r];
    return out;
}

std::vector<float> galileo_deinterleave(const std::vector<float> &in)
{
    std::vector<float> out(in.size());
    for(int r=0;r<IL_ROWS;r++)for(int c=0;c<IL_COLS;c++)out[c*IL_ROWS+r]=in[r*IL_COLS+c];
    return out;
}

//---- pages

std::vector<uint8_t> galileo_inav_encode_part(const std::vector<uint8_t> &bits114)
{
    std::vector<uint8_t> b(bits114);
    b.resize(120,0);//tail
    std::vector<uint8_t> sym=galileo_interleave(galileo_conv_encode(b));
    std::vector<uint8_t> out(250);
    for(int i=0;i<10;i++)out[i]=galileo_inav_sync[i];
    for(int i=0;i<240;i++)out[10+i]=sym[i];
    return out;
}

static const uint8_t SSP[3]={0x04,0x2B,0x2F};

void galileo_inav_encode_page(const std::vector<uint8_t> &word,int ssp,std::vector<uint8_t> &even250,std::vector<uint8_t> &odd250)
{
    std::vector<uint8_t> even(114,0),odd(114,0);
    even[0]=0;//even
    even[1]=0;//nominal page
    for(int i=0;i<112;i++)even[2+i]=word[i];
    odd[0]=1;
    odd[1]=0;
    for(int i=0;i<16;i++)odd[2+i]=word[112+i];
    //reserved 1 (40), SAR (22), spare (2) left as 0
    std::vector<uint8_t> crc_in(even.begin(),even.begin()+114);
    crc_in.insert(crc_in.end(),odd.begin(),odd.begin()+82);
    setbitu(odd,82,24,crc24q(crc_in));
    setbitu(odd,106,8,SSP[((ssp%3)+3)%3]);
    even250=galileo_inav_encode_part(even);
    odd250=galileo_inav_encode_part(odd);
}

//---- decoder

void GalileoInavDecoder::reset()
{
    hist.clear();
    first_index=0;
    evens.clear();
    last_page_start=-1000000;
}

void GalileoInavDecoder::add_symbol(float soft,long long index)
{
    if(hist.empty())first_index=index;
    if(index!=first_index+(long long)hist.size())
    {
        //a gap. start again
        reset();
        first_index=index;
    }
    hist.push_back(soft);
    //a whole part is 250 symbols. look for the sync at the start of the part
    //that has just finished
    if(hist.size()>=250)
    {
        long long part_start=first_index+(long long)hist.size()-250;
        size_t p=hist.size()-250;
        int match=0,inv=0;
        for(int k=0;k<10;k++)
        {
            int bit=hist[p+k]>0;
            if(bit==galileo_inav_sync[k])match++;
            else inv++;
        }
        //once pages are coming the parts are on a grid of 250 symbols
        bool on_grid=((part_start-last_page_start)%250)==0;
        bool locked=(part_start-last_page_start)<250*8;
        //one symbol of the sync can be wrong (false syncs don't pass the CRC)
        if(((match>=9)||(inv>=9))&&(on_grid||!locked))try_part(part_start,inv>=9);
    }
    //keep a bit more than a page
    if(hist.size()>600)
    {
        size_t drop=hist.size()-520;
        hist.erase(hist.begin(),hist.begin()+drop);
        first_index+=drop;
    }
}

void GalileoInavDecoder::try_part(long long part_start,bool inverted)
{
    size_t p=(size_t)(part_start-first_index);
    std::vector<float> sym(hist.begin()+p+10,hist.begin()+p+250);
    if(inverted)for(float &v:sym)v=-v;
    std::vector<uint8_t> bits=galileo_viterbi_decode(galileo_deinterleave(sym),120);
    //tail bits must be 0
    for(int i=114;i<120;i++)if(bits[i])return;
    if(bits[1]!=0)return;//only nominal pages
    //forget even parts too old to have an odd part
    evens.erase(std::remove_if(evens.begin(),evens.end(),[&](const Even &e){return e.start<part_start-250;}),evens.end());
    if(bits[0]==0)
    {
        evens.push_back({part_start,bits,inverted});
        return;
    }
    //odd part: needs an even part just before it
    const Even *ev=nullptr;
    for(const Even &e:evens)if(e.start==part_start-250)ev=&e;
    if(!ev)return;
    std::vector<uint8_t> crc_in(ev->bits.begin(),ev->bits.begin()+114);
    crc_in.insert(crc_in.end(),bits.begin(),bits.begin()+82);
    if(crc24q(crc_in)!=(uint32_t)getbitu(bits,82,24))
    {
        pages_bad_crc++;
        return;
    }
    pages_ok++;
    Page page;
    page.word.bits.assign(ev->bits.begin()+2,ev->bits.begin()+114);
    page.word.bits.insert(page.word.bits.end(),bits.begin()+2,bits.begin()+18);
    page.word.type=(int)getbitu(page.word.bits,0,6);
    page.even_start_index=ev->start;
    page.inverted=ev->inverted;
    last_page_start=ev->start;
    evens.clear();
    if(on_word)on_word(page);
}

//---- word types

static const double P2_5=1.0/32,P2_8=1.0/256,P2_15=std::ldexp(1.0,-15);
static const double P2_19=std::ldexp(1.0,-19),P2_29=std::ldexp(1.0,-29),P2_30=std::ldexp(1.0,-30),P2_31=std::ldexp(1.0,-31),P2_32=std::ldexp(1.0,-32);
static const double P2_33=std::ldexp(1.0,-33),P2_34=std::ldexp(1.0,-34),P2_35=std::ldexp(1.0,-35),P2_43=std::ldexp(1.0,-43);
static const double P2_46=std::ldexp(1.0,-46),P2_50=std::ldexp(1.0,-50),P2_51=std::ldexp(1.0,-51),P2_59=std::ldexp(1.0,-59);
static const double SC2RAD=3.1415926535898;//the ICD's pi for semicircles

void GalileoEphemerisBuilder::add(const GalileoWord &w)
{
    if((w.type<1)||(w.type>4))return;
    words[w.type]=w.bits;
    iod[w.type]=(int)getbitu(w.bits,6,10);
}

bool GalileoEphemerisBuilder::complete() const
{
    return (iod[1]>=0)&&(iod[1]==iod[2])&&(iod[1]==iod[3])&&(iod[1]==iod[4]);
}

Ephemeris GalileoEphemerisBuilder::make(int svid) const
{
    Ephemeris e;
    e.sat.system=System::Galileo;
    e.sat.prn=svid;
    const std::vector<uint8_t> &w1=words[1],&w2=words[2],&w3=words[3],&w4=words[4];
    e.iode=iod[1];
    e.toe=getbitu(w1,16,14)*60.0;
    e.m0=getbits(w1,30,32)*P2_31*SC2RAD;
    e.e=getbitu(w1,62,32)*P2_33;
    e.sqrtA=getbitu(w1,94,32)*P2_19;
    e.omg0=getbits(w2,16,32)*P2_31*SC2RAD;
    e.i0=getbits(w2,48,32)*P2_31*SC2RAD;
    e.w=getbits(w2,80,32)*P2_31*SC2RAD;
    e.idot=getbits(w2,112,14)*P2_43*SC2RAD;
    e.odot=getbits(w3,16,24)*P2_43*SC2RAD;
    e.dn=getbits(w3,40,16)*P2_43*SC2RAD;
    e.cuc=getbits(w3,56,16)*P2_29;
    e.cus=getbits(w3,72,16)*P2_29;
    e.crc=getbits(w3,88,16)*P2_5;
    e.crs=getbits(w3,104,16)*P2_5;
    e.ura=(int)getbitu(w3,120,8);
    e.cic=getbits(w4,22,16)*P2_29;
    e.cis=getbits(w4,38,16)*P2_29;
    e.toc=getbitu(w4,54,14)*60.0;
    e.af0=getbits(w4,68,31)*P2_34;
    e.af1=getbits(w4,99,21)*P2_46;
    e.af2=getbits(w4,120,6)*P2_59;
    e.source="decoded";
    return e;
}

bool galileo_parse_wt5(const GalileoWord &w,GalileoIono &iono,double &bgd_e1e5a,double &bgd_e1e5b,int &e1b_hs,int &wn,int &tow)
{
    if(w.type!=5)return false;
    iono.ai0=getbitu(w.bits,6,11)*0.25;
    iono.ai1=getbits(w.bits,17,11)*P2_8;
    iono.ai2=getbits(w.bits,28,14)*P2_15;
    iono.flags=(int)getbitu(w.bits,42,5);
    iono.valid=true;
    bgd_e1e5a=getbits(w.bits,47,10)*P2_32;
    bgd_e1e5b=getbits(w.bits,57,10)*P2_32;
    e1b_hs=(int)getbitu(w.bits,69,2)*2+(int)getbitu(w.bits,72,1);
    wn=(int)getbitu(w.bits,73,12);
    tow=(int)getbitu(w.bits,85,20);
    return true;
}

bool galileo_parse_wt6(const GalileoWord &w,GalileoUtc &utc,int &tow)
{
    if(w.type!=6)return false;
    utc.A0=getbits(w.bits,6,32)*P2_30;
    utc.A1=getbits(w.bits,38,24)*P2_50;
    utc.dt_ls=(int)getbits(w.bits,62,8);
    utc.t0t=(int)getbitu(w.bits,70,8)*3600;
    utc.wn0t=(int)getbitu(w.bits,78,8);
    utc.wn_lsf=(int)getbitu(w.bits,86,8);
    utc.dn=(int)getbitu(w.bits,94,3);
    utc.dt_lsf=(int)getbits(w.bits,97,8);
    utc.valid=true;
    tow=(int)getbitu(w.bits,105,20);
    return true;
}

bool galileo_parse_wt0(const GalileoWord &w,int &wn,int &tow)
{
    if(w.type!=0)return false;
    if(getbitu(w.bits,6,2)!=2)return false;
    wn=(int)getbitu(w.bits,96,12);
    tow=(int)getbitu(w.bits,108,20);
    return true;
}

bool galileo_parse_wt10_ggto(const GalileoWord &w,GalileoGgto &g)
{
    if(w.type!=10)return false;
    g.A0G=getbits(w.bits,86,16)*P2_35;
    g.A1G=getbits(w.bits,102,12)*P2_51;
    g.t0G=(int)getbitu(w.bits,114,8)*3600;
    g.wn0G=(int)getbitu(w.bits,122,6);
    g.valid=true;
    return true;
}

static int64_t q(double v,double scale)
{
    return (int64_t)std::llround(v/scale);
}

GalileoWord galileo_make_wt(int type,const Ephemeris &e,int wn,int tow,const GalileoIono &iono,const GalileoUtc &utc,const GalileoGgto &ggto)
{
    GalileoWord w;
    w.type=type;
    w.bits.assign(128,0);
    std::vector<uint8_t> &b=w.bits;
    setbitu(b,0,6,(uint64_t)type);
    int iod=(int)e.iode;
    switch(type)
    {
    case 1:
        setbitu(b,6,10,iod);
        setbitu(b,16,14,(uint64_t)std::llround(e.toe/60));
        setbits(b,30,32,q(e.m0/SC2RAD,P2_31));
        setbitu(b,62,32,(uint64_t)q(e.e,P2_33));
        setbitu(b,94,32,(uint64_t)q(e.sqrtA,P2_19));
        break;
    case 2:
        setbitu(b,6,10,iod);
        setbits(b,16,32,q(e.omg0/SC2RAD,P2_31));
        setbits(b,48,32,q(e.i0/SC2RAD,P2_31));
        setbits(b,80,32,q(e.w/SC2RAD,P2_31));
        setbits(b,112,14,q(e.idot/SC2RAD,P2_43));
        break;
    case 3:
        setbitu(b,6,10,iod);
        setbits(b,16,24,q(e.odot/SC2RAD,P2_43));
        setbits(b,40,16,q(e.dn/SC2RAD,P2_43));
        setbits(b,56,16,q(e.cuc,P2_29));
        setbits(b,72,16,q(e.cus,P2_29));
        setbits(b,88,16,q(e.crc,P2_5));
        setbits(b,104,16,q(e.crs,P2_5));
        setbitu(b,120,8,(uint64_t)e.ura);
        break;
    case 4:
        setbitu(b,6,10,iod);
        setbitu(b,16,6,(uint64_t)e.sat.prn);
        setbits(b,22,16,q(e.cic,P2_29));
        setbits(b,38,16,q(e.cis,P2_29));
        setbitu(b,54,14,(uint64_t)std::llround(e.toc/60));
        setbits(b,68,31,q(e.af0,P2_34));
        setbits(b,99,21,q(e.af1,P2_46));
        setbits(b,120,6,q(e.af2,P2_59));
        break;
    case 5:
        setbitu(b,6,11,(uint64_t)q(iono.ai0,0.25));
        setbits(b,17,11,q(iono.ai1,P2_8));
        setbits(b,28,14,q(iono.ai2,P2_15));
        setbitu(b,42,5,(uint64_t)(iono.flags&31));
        setbits(b,47,10,q(e.bgd_e1e5a,P2_32));
        setbits(b,57,10,q(e.bgd_e1e5b,P2_32));
        setbitu(b,73,12,(uint64_t)(wn&0xFFF));
        setbitu(b,85,20,(uint64_t)tow);
        break;
    case 6:
        setbits(b,6,32,q(utc.A0,P2_30));
        setbits(b,38,24,q(utc.A1,P2_50));
        setbits(b,62,8,utc.dt_ls);
        setbitu(b,70,8,(uint64_t)(utc.t0t/3600));
        setbitu(b,78,8,(uint64_t)(utc.wn0t&0xFF));
        setbitu(b,86,8,(uint64_t)(utc.wn_lsf&0xFF));
        setbitu(b,94,3,(uint64_t)utc.dn);
        setbits(b,97,8,utc.dt_lsf);
        setbitu(b,105,20,(uint64_t)tow);
        break;
    case 10:
        setbits(b,86,16,q(ggto.A0G,P2_35));
        setbits(b,102,12,q(ggto.A1G,P2_51));
        setbitu(b,114,8,(uint64_t)(ggto.t0G/3600));
        setbitu(b,122,6,(uint64_t)(ggto.wn0G&63));
        break;
    case 0:
        setbitu(b,6,2,2);
        setbitu(b,96,12,(uint64_t)(wn&0xFFF));
        setbitu(b,108,20,(uint64_t)tow);
        break;
    default:
        break;
    }
    return w;
}

}

namespace gnss {

//---- almanac (word types 7..10). Galileo almanacs are offsets from the
//nominal orbit: sqrt(A) from sqrt(29600km), inclination from 56 degrees

static const double GAL_SQRTA_NOM=5440.588203494177;
static const double GAL_I_NOM=56.0/180.0;//semicircles

struct AlmFields
{
    int svid=0;
    double dsqrta=0,e=0,w=0,di=0,omg0=0,odot=0,m0=0,af0=0,af1=0;
    int hs=0;
};

static void put_alm_a(std::vector<uint8_t> &b,int pos,const AlmFields &f)
{
    //svid, dsqrtA, e, w, di, omg0, odot (and M0 for word 7)
    setbitu(b,pos,6,(uint64_t)f.svid);
    setbits(b,pos+6,13,q(f.dsqrta,std::ldexp(1.0,-9)));
    setbitu(b,pos+19,11,(uint64_t)q(f.e,std::ldexp(1.0,-16)));
    setbits(b,pos+30,16,q(f.w,std::ldexp(1.0,-15)));
    setbits(b,pos+46,11,q(f.di,std::ldexp(1.0,-14)));
    setbits(b,pos+57,16,q(f.omg0,std::ldexp(1.0,-15)));
    setbits(b,pos+73,11,q(f.odot,std::ldexp(1.0,-33)));
}

static void get_alm_a(const std::vector<uint8_t> &b,int pos,AlmFields &f)
{
    f.svid=(int)getbitu(b,pos,6);
    f.dsqrta=getbits(b,pos+6,13)*std::ldexp(1.0,-9);
    f.e=getbitu(b,pos+19,11)*std::ldexp(1.0,-16);
    f.w=getbits(b,pos+30,16)*std::ldexp(1.0,-15);
    f.di=getbits(b,pos+46,11)*std::ldexp(1.0,-14);
    f.omg0=getbits(b,pos+57,16)*std::ldexp(1.0,-15);
    f.odot=getbits(b,pos+73,11)*std::ldexp(1.0,-33);
}

static AlmFields fields_from(const Almanac &a)
{
    AlmFields f;
    f.svid=a.sat.prn;
    f.dsqrta=a.sqrtA-GAL_SQRTA_NOM;
    f.e=a.e;
    f.w=a.w/SC2RAD;
    f.di=a.i0/SC2RAD-GAL_I_NOM;
    f.omg0=a.omg0/SC2RAD;
    f.odot=a.odot/SC2RAD;
    f.m0=a.m0/SC2RAD;
    f.af0=a.af0;
    f.af1=a.af1;
    f.hs=a.health;
    return f;
}

std::vector<GalileoWord> galileo_make_almanac_words(const std::vector<Almanac> &three,int ioda,int wna2,int t0a,const GalileoGgto &ggto)
{
    AlmFields f[3];
    for(int k=0;k<3;k++)if(k<(int)three.size())f[k]=fields_from(three[k]);
    std::vector<GalileoWord> out(4);
    for(int k=0;k<4;k++)
    {
        out[k].type=7+k;
        out[k].bits.assign(128,0);
        setbitu(out[k].bits,0,6,(uint64_t)(7+k));
        setbitu(out[k].bits,6,4,(uint64_t)ioda);
    }
    std::vector<uint8_t> &w7=out[0].bits,&w8=out[1].bits,&w9=out[2].bits,&w10=out[3].bits;
    setbitu(w7,10,2,(uint64_t)wna2);
    setbitu(w7,12,10,(uint64_t)(t0a/600));
    put_alm_a(w7,22,f[0]);
    setbits(w7,106,16,q(f[0].m0,std::ldexp(1.0,-15)));
    setbits(w8,10,16,q(f[0].af0,std::ldexp(1.0,-19)));
    setbits(w8,26,13,q(f[0].af1,std::ldexp(1.0,-38)));
    setbitu(w8,41,2,(uint64_t)f[0].hs);
    put_alm_a(w8,43,f[1]);
    setbitu(w9,10,2,(uint64_t)wna2);
    setbitu(w9,12,10,(uint64_t)(t0a/600));
    setbits(w9,22,16,q(f[1].m0,std::ldexp(1.0,-15)));
    setbits(w9,38,16,q(f[1].af0,std::ldexp(1.0,-19)));
    setbits(w9,54,13,q(f[1].af1,std::ldexp(1.0,-38)));
    setbitu(w9,69,2,(uint64_t)f[1].hs);
    //SV3: svid, dsqrtA, e, w, di in word 9; omg0, odot, M0 ... in word 10
    setbitu(w9,71,6,(uint64_t)f[2].svid);
    setbits(w9,77,13,q(f[2].dsqrta,std::ldexp(1.0,-9)));
    setbitu(w9,90,11,(uint64_t)q(f[2].e,std::ldexp(1.0,-16)));
    setbits(w9,101,16,q(f[2].w,std::ldexp(1.0,-15)));
    setbits(w9,117,11,q(f[2].di,std::ldexp(1.0,-14)));
    setbits(w10,10,16,q(f[2].omg0,std::ldexp(1.0,-15)));
    setbits(w10,26,11,q(f[2].odot,std::ldexp(1.0,-33)));
    setbits(w10,37,16,q(f[2].m0,std::ldexp(1.0,-15)));
    setbits(w10,53,16,q(f[2].af0,std::ldexp(1.0,-19)));
    setbits(w10,69,13,q(f[2].af1,std::ldexp(1.0,-38)));
    setbitu(w10,84,2,(uint64_t)f[2].hs);
    setbits(w10,86,16,q(ggto.A0G,P2_35));
    setbits(w10,102,12,q(ggto.A1G,P2_51));
    setbitu(w10,114,8,(uint64_t)(ggto.t0G/3600));
    setbitu(w10,122,6,(uint64_t)(ggto.wn0G&63));
    return out;
}

void GalileoAlmanacAssembler::add(const GalileoWord &word,int gst_week_now,long long group)
{
    if((word.type<7)||(word.type>10))return;
    w[word.type]=word.bits;
    ioda[word.type]=(int)getbitu(word.bits,6,4);
    grp[word.type]=group;
    try_make(gst_week_now);
}

void GalileoAlmanacAssembler::try_make(int gst_week_now)
{
    if((ioda[7]<0)||(ioda[7]!=ioda[8])||(ioda[8]!=ioda[9])||(ioda[9]!=ioda[10]))return;
    if((grp[7]!=grp[8])||(grp[8]!=grp[9])||(grp[9]!=grp[10]))return;
    int wna=(int)getbitu(w[7],10,2);
    double t0a=getbitu(w[7],12,10)*600.0;
    //WNa is the GST week mod 4
    int week=gst_week_now;
    int d=((wna-(week&3))%4+4)%4;
    if(d==3)d=-1;
    week+=d;
    AlmFields f[3];
    get_alm_a(w[7],22,f[0]);
    f[0].m0=getbits(w[7],106,16)*std::ldexp(1.0,-15);
    f[0].af0=getbits(w[8],10,16)*std::ldexp(1.0,-19);
    f[0].af1=getbits(w[8],26,13)*std::ldexp(1.0,-38);
    f[0].hs=(int)getbitu(w[8],41,2);
    get_alm_a(w[8],43,f[1]);
    f[1].m0=getbits(w[9],22,16)*std::ldexp(1.0,-15);
    f[1].af0=getbits(w[9],38,16)*std::ldexp(1.0,-19);
    f[1].af1=getbits(w[9],54,13)*std::ldexp(1.0,-38);
    f[1].hs=(int)getbitu(w[9],69,2);
    f[2].svid=(int)getbitu(w[9],71,6);
    f[2].dsqrta=getbits(w[9],77,13)*std::ldexp(1.0,-9);
    f[2].e=getbitu(w[9],90,11)*std::ldexp(1.0,-16);
    f[2].w=getbits(w[9],101,16)*std::ldexp(1.0,-15);
    f[2].di=getbits(w[9],117,11)*std::ldexp(1.0,-14);
    f[2].omg0=getbits(w[10],10,16)*std::ldexp(1.0,-15);
    f[2].odot=getbits(w[10],26,11)*std::ldexp(1.0,-33);
    f[2].m0=getbits(w[10],37,16)*std::ldexp(1.0,-15);
    f[2].af0=getbits(w[10],53,16)*std::ldexp(1.0,-19);
    f[2].af1=getbits(w[10],69,13)*std::ldexp(1.0,-38);
    f[2].hs=(int)getbitu(w[10],84,2);
    for(int k=0;k<3;k++)
    {
        if(f[k].svid==0)continue;
        Almanac a;
        a.sat.system=System::Galileo;
        a.sat.prn=f[k].svid;
        a.week=week+1024;
        a.toa=t0a;
        a.e=f[k].e;
        a.sqrtA=GAL_SQRTA_NOM+f[k].dsqrta;
        a.i0=(GAL_I_NOM+f[k].di)*SC2RAD;
        a.omg0=f[k].omg0*SC2RAD;
        a.odot=f[k].odot*SC2RAD;
        a.w=f[k].w*SC2RAD;
        a.m0=f[k].m0*SC2RAD;
        a.af0=f[k].af0;
        a.af1=f[k].af1;
        a.health=f[k].hs;
        if(on_almanac)on_almanac(a);
    }
    for(int k=7;k<=10;k++)ioda[k]=-1;
}


//a full week from its low bits (mod 2^bits) nearest to a full week
static int resolve_week_bits(int low,int bits,int near)
{
    int m=1<<bits;
    int d=((low-near)%m+m)%m;
    if(d>=m/2)d-=m;
    return near+d;
}

void GalileoNavParser::add_word(const GalileoWord &w,double page_gst)
{
    //(the week moves on when the time of week goes back round: until a word
    //type 0 or 5 of the new week says so, an ephemeris whose toe is in it
    //would otherwise get the old week)
    if((page_gst>=0)&&(last_gst>=0)&&(gst_week>=0)&&(page_gst<last_gst-302400))gst_week++;
    if(page_gst>=0)last_gst=page_gst;
    bool had_week=gst_week>=0;
    handle(w,page_gst);
    if(!had_week&&(gst_week>=0))
    {
        std::vector<std::pair<GalileoWord,double>> wt;
        wt.swap(waiting);
        for(auto &x:wt)handle(x.first,x.second);
    }
}

void GalileoNavParser::handle(const GalileoWord &w,double page_gst)
{
    int wn,tow;
    //(when this page was sent, once the week's known)
    auto sent=[&]()
    {
        SentTime s;
        if((gst_week>=0)&&(page_gst>=0))
        {
            s.week=gst_week+1024;
            s.tow=page_gst;
        }
        return s;
    };
    if((gst_week<0)&&(((w.type>=6)&&(w.type<=10))))
    {
        //needs the week (word types 0 and 5 have it)
        if(waiting.size()<16)waiting.push_back({w,page_gst});
        if(w.type!=10)return;
    }
    switch(w.type)
    {
    case 0:
        if(galileo_parse_wt0(w,wn,tow))gst_week=wn;
        break;
    case 4:
    {
        //(its SVID: whose signal this is)
        const int svid=(int)getbitu(w.bits,16,6);
        if(svid!=prn)
        {
            builder=GalileoEphemerisBuilder();
            if(on_other_satellite)on_other_satellite(svid);
            break;
        }
        builder.add(w);
        try_ephemeris();
        break;
    }
    case 1:
    case 2:
    case 3:
        builder.add(w);
        try_ephemeris();
        break;
    case 5:
    {
        GalileoIono io;
        int hs;
        if(galileo_parse_wt5(w,io,bgd_e1e5a,bgd_e1e5b,hs,wn,tow))
        {
            health=hs;
            have_wt5=true;
            gst_week=wn;
            io.sent=sent();
            if(on_iono)on_iono(io);
            try_ephemeris();
            if(on_health)on_health(hs);
        }
        break;
    }
    case 6:
    {
        GalileoUtc u;
        if(galileo_parse_wt6(w,u,tow))
        {
            u.wn0t=resolve_week_bits(u.wn0t,8,gst_week);
            u.wn_lsf=resolve_week_bits(u.wn_lsf,8,gst_week);
            u.sent=sent();
            if(on_utc)on_utc(u);
        }
        break;
    }
    case 7:
    case 8:
    case 9:
    case 10:
    {
        if(w.type==10)
        {
            GalileoGgto g;
            if(galileo_parse_wt10_ggto(w,g)&&on_ggto)
            {
                g.sent=sent();
                on_ggto(g);
            }
        }
        if(gst_week<0)break;
        //a set of 3 almanacs comes within a 60 s pair of sub-frames
        long long group=(page_gst>=0)?(long long)std::floor(page_gst/60):-1;
        almanac.on_almanac=on_almanac;
        almanac.add(w,gst_week,group);
        break;
    }
    default:
        break;
    }
}

void GalileoNavParser::try_ephemeris()
{
    if(!builder.complete()||!have_wt5||(gst_week<0))return;
    Ephemeris e=builder.make(prn);
    if(((int)e.iode==sent_iod)&&(e.toe==sent_toe))return;
    e.week=gst_week+1024;
    //toe can be in the week before or after the one now
    if(last_gst>=0)
    {
        if(e.toe-last_gst>302400)e.week--;
        else if(last_gst-e.toe>302400)e.week++;
    }
    e.bgd_e1e5a=bgd_e1e5a;
    e.bgd_e1e5b=bgd_e1e5b;
    e.health=health;
    if(last_gst>=0)
    {
        e.sent.week=gst_week+1024;
        e.sent.tow=last_gst;
    }
    sent_iod=(int)e.iode;
    sent_toe=e.toe;
    if(on_ephemeris)on_ephemeris(e);
}

}
