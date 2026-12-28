#include "gps_lnav.h"
#include "nav_bits.h"

#include <cmath>

namespace gnss {

static const double SC2RAD=3.1415926535898;//the ICD's pi for semicircles
static double P2(int n){return std::ldexp(1.0,n);}

//the 240 data bits of a subframe
static std::vector<uint8_t> unpack(const uint32_t words[10])
{
    std::vector<uint8_t> b(240);
    for(int w=0;w<10;w++)for(int i=0;i<24;i++)b[w*24+i]=(uint8_t)((words[w]>>(23-i))&1);
    return b;
}

static void pack(const std::vector<uint8_t> &b,uint32_t words[10])
{
    for(int w=0;w<10;w++)
    {
        uint32_t v=0;
        for(int i=0;i<24;i++)v=(v<<1)|b[w*24+i];
        words[w]=v;
    }
}

int gps_resolve_week(int wn10,int approx_week)
{
    if(approx_week<=0)return wn10+2048;
    int k=(int)std::lround((approx_week-wn10)/1024.0);
    return wn10+1024*k;
}

int gps_resolve_week8(int wn8,int near_week)
{
    int w=(near_week&~255)|wn8;
    if(w-near_week>127)w-=256;
    else if(near_week-w>128)w+=256;
    return w;
}

static Almanac parse_almanac(const std::vector<uint8_t> &b,int prn)
{
    Almanac a;
    a.sat.system=System::GPS;
    a.sat.prn=prn;
    a.e=getbitu(b,56,16)*P2(-21);
    a.toa=getbitu(b,72,8)*4096.0;
    a.i0=(0.3+getbits(b,80,16)*P2(-19))*SC2RAD;
    a.odot=getbits(b,96,16)*P2(-38)*SC2RAD;
    a.health=(int)getbitu(b,112,8);
    a.sqrtA=getbitu(b,120,24)*P2(-11);
    a.omg0=getbits(b,144,24)*P2(-23)*SC2RAD;
    a.w=getbits(b,168,24)*P2(-23)*SC2RAD;
    a.m0=getbits(b,192,24)*P2(-23)*SC2RAD;
    int64_t af0=(int64_t)((getbitu(b,216,8)<<3)|getbitu(b,235,3));
    if(af0&0x400)af0-=0x800;
    a.af0=af0*P2(-20);
    a.af1=getbits(b,224,11)*P2(-38);
    return a;
}

void GpsLnavParser::add_subframe(const uint32_t words[10],const bool word_ok[10])
{
    if(!word_ok[0]||!word_ok[1])return;
    int id=(int)((words[1]>>2)&7);
    bool all_ok=true;
    for(int i=0;i<10;i++)all_ok&=word_ok[i];
    std::vector<uint8_t> b=unpack(words);

    if((id>=1)&&(id<=3))
    {
        if(!all_ok)return;
        for(int i=0;i<10;i++)sf[id][i]=words[i];
        have[id]=true;
        if(id==1)
        {
            week=gps_resolve_week((int)getbitu(b,48,10),approx_week);
            if(on_week)on_week(week);
        }
        try_ephemeris();
        return;
    }
    if((id!=4)&&(id!=5))return;
    int data_id=(int)getbitu(b,48,2);
    int sv_id=(int)getbitu(b,50,6);
    //almanac pages: subframe 5 pages 1..24 (SV 1..24) and subframe 4 pages
    //2..5,7..10 (SV 25..32). the SV ID says which
    if((sv_id>=1)&&(sv_id<=32)&&(data_id==1))
    {
        //words 3..10 hold the almanac
        bool ok=true;
        for(int i=2;i<10;i++)ok&=word_ok[i];
        if(!ok)return;
        Almanac a=parse_almanac(b,sv_id);
        //(its toa's week: the one that puts toa within half a week of when
        //the page was sent. A toa is about 70 hours after its almanac's
        //upload (IS-GPS-200 20.3.3.5.2.2), within 3 days or so of when it's
        //sent, and the week once had to be page 25's WNa or this one: an
        //almanac just uploaded late in a week, its toa in the next, came out
        //a week out until page 25 said, which satellite_position's wrap to
        //half a week used to hide. Before subframe 1 has the week, page 25's)
        int near=0;
        if(week)
        {
            near=week;
            const double tow=getbitu(b,24,17)*6.0;
            if(a.toa-tow>302400)near--;
            else if(tow-a.toa>302400)near++;
        }
        else near=alm_week;
        if(near)
        {
            a.week=near;
            if(on_almanac)on_almanac(a);
        }
        else pending_alm.push_back(a);
        return;
    }
    if((sv_id==51)&&(id==5))
    {
        //subframe 5 page 25: toa and WNa (and health of SV 1..24)
        if(!word_ok[2])return;
        int wna=(int)getbitu(b,64,8);
        int near=week?week:gps_resolve_week(0,approx_week);
        if(near==0)return;
        alm_week=gps_resolve_week8(wna,near);
        for(Almanac &a:pending_alm)
        {
            a.week=alm_week;
            if(on_almanac)on_almanac(a);
        }
        pending_alm.clear();
        return;
    }
    if((sv_id==56)&&(id==4))
    {
        //page 18: ionosphere and UTC
        if(!all_ok)return;
        IonoParams io;
        io.alpha[0]=getbits(b,56,8)*P2(-30);
        io.alpha[1]=getbits(b,64,8)*P2(-27);
        io.alpha[2]=getbits(b,72,8)*P2(-24);
        io.alpha[3]=getbits(b,80,8)*P2(-24);
        io.beta[0]=getbits(b,88,8)*P2(11);
        io.beta[1]=getbits(b,96,8)*P2(14);
        io.beta[2]=getbits(b,104,8)*P2(16);
        io.beta[3]=getbits(b,112,8)*P2(16);
        io.valid=true;
        UtcParams u;
        u.A1=getbits(b,120,24)*P2(-50);
        u.A0=getbits(b,144,32)*P2(-30);
        u.tot=(int)getbitu(b,176,8)*4096;
        u.wnt=(int)getbitu(b,184,8);
        u.dt_ls=(int)getbits(b,192,8);
        u.wn_lsf=(int)getbitu(b,200,8);
        u.dn=(int)getbitu(b,208,8);
        u.dt_lsf=(int)getbits(b,216,8);
        u.valid=true;
        if(week)
        {
            u.wnt=gps_resolve_week8(u.wnt,week);
            u.wn_lsf=gps_resolve_week8(u.wn_lsf,week);
            //(sent: the subframe's start, 6 s before its HOW's time)
            io.sent.week=week;
            io.sent.tow=getbitu(b,24,17)*6.0-6;
            u.sent=io.sent;
        }
        if(on_iono_utc)on_iono_utc(io,u);
    }
}

void GpsLnavParser::try_ephemeris()
{
    if(!have[1]||!have[2]||!have[3])return;
    std::vector<uint8_t> b1=unpack(sf[1]),b2=unpack(sf[2]),b3=unpack(sf[3]);
    int iodc=(int)((getbitu(b1,70,2)<<8)|getbitu(b1,168,8));
    int iode2=(int)getbitu(b2,48,8);
    int iode3=(int)getbitu(b3,216,8);
    if((iode2!=iode3)||((iodc&0xFF)!=iode2))return;//not all from the same issue yet
    Ephemeris e;
    e.sat.system=System::GPS;
    e.sat.prn=prn;
    e.week=week;
    e.ura=(int)getbitu(b1,60,4);
    e.health=(int)getbitu(b1,64,6);
    e.iodc=iodc;
    e.tgd=getbits(b1,160,8)*P2(-31);
    e.toc=getbitu(b1,176,16)*16.0;
    e.af2=getbits(b1,192,8)*P2(-55);
    e.af1=getbits(b1,200,16)*P2(-43);
    e.af0=getbits(b1,216,22)*P2(-31);
    e.iode=iode2;
    e.crs=getbits(b2,56,16)*P2(-5);
    e.dn=getbits(b2,72,16)*P2(-43)*SC2RAD;
    e.m0=getbits(b2,88,32)*P2(-31)*SC2RAD;
    e.cuc=getbits(b2,120,16)*P2(-29);
    e.e=getbitu(b2,136,32)*P2(-33);
    e.cus=getbits(b2,168,16)*P2(-29);
    e.sqrtA=getbitu(b2,184,32)*P2(-19);
    e.toe=getbitu(b2,216,16)*16.0;
    e.cic=getbits(b3,48,16)*P2(-29);
    e.omg0=getbits(b3,64,32)*P2(-31)*SC2RAD;
    e.cis=getbits(b3,96,16)*P2(-29);
    e.i0=getbits(b3,112,32)*P2(-31)*SC2RAD;
    e.crc=getbits(b3,144,16)*P2(-5);
    e.w=getbits(b3,160,32)*P2(-31)*SC2RAD;
    e.odot=getbits(b3,192,24)*P2(-43)*SC2RAD;
    e.idot=getbits(b3,224,14)*P2(-43)*SC2RAD;
    e.source="decoded";
    have[1]=have[2]=have[3]=false;
    if(week==0)return;
    //the week goes with toe, which can be just over a week boundary from
    //when it was sent
    double tow=getbitu(b2,24,17)*6.0;
    if((e.toe-tow)<-302400)e.week++;
    else if((e.toe-tow)>302400)e.week--;
    //(sent: subframe 3's start; a RINEX writer takes it to toc's week)
    e.sent.week=week;
    e.sent.tow=getbitu(b3,24,17)*6.0-6;
    if(on_ephemeris)on_ephemeris(e);
}

//---- building subframes

static int64_t q(double v,double scale)
{
    return (int64_t)std::llround(v/scale);
}

Almanac almanac_from_ephemeris(const Ephemeris &e,double toa,int week)
{
    //move the orbit to toa (only the slow changing parts, fine for an almanac)
    const double GM=(e.sat.system==System::Galileo)?3.986004418e14:3.986005e14;
    const double we=7.2921151467e-5;
    double dt=(toa-e.toe)+604800.0*(week-e.week);
    double n=std::sqrt(GM/std::pow(e.sqrtA,6))+e.dn;
    Almanac a;
    a.sat=e.sat;
    a.week=week;
    a.toa=toa;
    a.e=e.e;
    a.i0=e.i0+e.idot*dt;
    a.odot=e.odot;
    //the almanac has no delta n so pick sqrt(A) to give the same mean motion
    a.sqrtA=std::pow(GM/(n*n),1.0/6);
    //omg0 is referred to the start of the week it's for, so it moves by odot
    //and by the earth's turn over any whole weeks between the two
    a.omg0=std::remainder(e.omg0+e.odot*dt-we*604800.0*(week-e.week),2*SC2RAD);
    a.w=e.w;
    a.m0=std::remainder(e.m0+n*dt,2*SC2RAD);
    a.af0=e.af0+e.af1*dt;
    a.af1=e.af1;
    a.health=0;
    return a;
}

//reserved bits and the pages with no data are filled with alternating ones
//and zeros (starting with a one) as the satellites do. it also keeps bit
//transitions coming for the receiver's bit sync
static void alternate(std::vector<uint8_t> &b,int from,int to)
{
    for(int i=from;i<to;i++)b[i]=(uint8_t)(((i-from)&1)?0:1);
}

void gps_lnav_build_subframe(int sf_id,int how_tow,long long frame,const Ephemeris &e,const std::vector<Almanac> &almanac,
                             const IonoParams &iono,const UtcParams &utc,int week,uint32_t words[10])
{
    std::vector<uint8_t> b(240,0);
    //TLM: preamble and a zero message
    setbitu(b,0,8,0x8B);
    //HOW: TOW count, alert 0, anti spoof 1, subframe ID, t bits (solved later)
    setbitu(b,24,17,(uint64_t)how_tow);
    setbitu(b,42,1,1);
    setbitu(b,43,3,(uint64_t)sf_id);
    switch(sf_id)
    {
    case 1:
        setbitu(b,48,10,(uint64_t)(week%1024));
        setbitu(b,58,2,1);//C/A on L2
        setbitu(b,60,4,(uint64_t)e.ura);
        setbitu(b,64,6,(uint64_t)e.health);
        setbitu(b,70,2,(uint64_t)((e.iodc>>8)&3));
        alternate(b,73,160);//word 4 after the L2 P flag to word 7 before TGD
        setbits(b,160,8,q(e.tgd,P2(-31)));
        setbitu(b,168,8,(uint64_t)(e.iodc&0xFF));
        setbitu(b,176,16,(uint64_t)std::llround(e.toc/16));
        setbits(b,192,8,q(e.af2,P2(-55)));
        setbits(b,200,16,q(e.af1,P2(-43)));
        setbits(b,216,22,q(e.af0,P2(-31)));
        break;
    case 2:
        setbitu(b,48,8,(uint64_t)e.iode);
        setbits(b,56,16,q(e.crs,P2(-5)));
        setbits(b,72,16,q(e.dn/SC2RAD,P2(-43)));
        setbits(b,88,32,q(e.m0/SC2RAD,P2(-31)));
        setbits(b,120,16,q(e.cuc,P2(-29)));
        setbitu(b,136,32,(uint64_t)q(e.e,P2(-33)));
        setbits(b,168,16,q(e.cus,P2(-29)));
        setbitu(b,184,32,(uint64_t)q(e.sqrtA,P2(-19)));
        setbitu(b,216,16,(uint64_t)std::llround(e.toe/16));
        break;
    case 3:
        setbits(b,48,16,q(e.cic,P2(-29)));
        setbits(b,64,32,q(e.omg0/SC2RAD,P2(-31)));
        setbits(b,96,16,q(e.cis,P2(-29)));
        setbits(b,112,32,q(e.i0/SC2RAD,P2(-31)));
        setbits(b,144,16,q(e.crc,P2(-5)));
        setbits(b,160,32,q(e.w/SC2RAD,P2(-31)));
        setbits(b,192,24,q(e.odot/SC2RAD,P2(-43)));
        setbitu(b,216,8,(uint64_t)e.iode);
        setbits(b,224,14,q(e.idot/SC2RAD,P2(-43)));
        break;
    case 4:
    case 5:
    {
        int page=(int)(((frame%25)+25)%25)+1;
        int sv_id=57;//reserved/dummy
        if(sf_id==5)sv_id=(page<=24)?page:51;
        else
        {
            static const int sv_for_page[26]={0,57,25,26,27,28,57,29,30,31,32,57,62,52,53,54,57,55,56,58,59,57,60,61,62,63};
            sv_id=sv_for_page[page];
        }
        setbitu(b,48,2,1);
        setbitu(b,50,6,(uint64_t)sv_id);
        if((sv_id>=1)&&(sv_id<=32))
        {
            const Almanac *a=nullptr;
            for(const Almanac &x:almanac)if(x.sat.prn==sv_id)a=&x;
            if(!a)
            {
                //no almanac for this one: a dummy page (SV ID 0)
                setbitu(b,50,6,0);
                alternate(b,56,240);
                break;
            }
            setbitu(b,56,16,(uint64_t)q(a->e,P2(-21)));
            setbitu(b,72,8,(uint64_t)std::llround(a->toa/4096));
            setbits(b,80,16,q(a->i0/SC2RAD-0.3,P2(-19)));
            setbits(b,96,16,q(a->odot/SC2RAD,P2(-38)));
            setbitu(b,112,8,(uint64_t)a->health);
            setbitu(b,120,24,(uint64_t)q(a->sqrtA,P2(-11)));
            setbits(b,144,24,q(a->omg0/SC2RAD,P2(-23)));
            setbits(b,168,24,q(a->w/SC2RAD,P2(-23)));
            setbits(b,192,24,q(a->m0/SC2RAD,P2(-23)));
            int64_t af0=q(a->af0,P2(-20))&0x7FF;
            setbitu(b,216,8,(uint64_t)(af0>>3));
            setbits(b,224,11,q(a->af1,P2(-38)));
            setbitu(b,235,3,(uint64_t)(af0&7));
        }
        else if(sv_id==51)
        {
            int toa=almanac.empty()?0:(int)std::llround(almanac[0].toa/4096);
            int wna=almanac.empty()?week:almanac[0].week;
            setbitu(b,56,8,(uint64_t)toa);
            setbitu(b,64,8,(uint64_t)(wna&0xFF));
        }
        else if(sv_id==56)
        {
            setbits(b,56,8,q(iono.alpha[0],P2(-30)));
            setbits(b,64,8,q(iono.alpha[1],P2(-27)));
            setbits(b,72,8,q(iono.alpha[2],P2(-24)));
            setbits(b,80,8,q(iono.alpha[3],P2(-24)));
            setbits(b,88,8,q(iono.beta[0],P2(11)));
            setbits(b,96,8,q(iono.beta[1],P2(14)));
            setbits(b,104,8,q(iono.beta[2],P2(16)));
            setbits(b,112,8,q(iono.beta[3],P2(16)));
            setbits(b,120,24,q(utc.A1,P2(-50)));
            setbits(b,144,32,q(utc.A0,P2(-30)));
            setbitu(b,176,8,(uint64_t)(utc.tot/4096));
            setbitu(b,184,8,(uint64_t)(utc.wnt&0xFF));
            setbits(b,192,8,utc.dt_ls);
            setbitu(b,200,8,(uint64_t)(utc.wn_lsf&0xFF));
            setbitu(b,208,8,(uint64_t)utc.dn);
            setbits(b,216,8,utc.dt_lsf);
            alternate(b,224,240);//reserved
        }
        else if(sv_id!=63)
        {
            //reserved pages (and NMCT, which we don't send)
            alternate(b,56,240);
        }
        break;
    }
    default:
        break;
    }
    pack(b,words);
}

//D25..D30 from IS-GPS-200 table 20-XIV
static void parity(const int d[24],int D29s,int D30s,int D[6])
{
    auto x=[&](std::initializer_list<int> idx){int s=0;for(int i:idx)s+=d[i-1];return s&1;};
    D[0]=(D29s+x({1,2,3,5,6,10,11,12,13,14,17,18,20,23}))&1;
    D[1]=(D30s+x({2,3,4,6,7,11,12,13,14,15,18,19,21,24}))&1;
    D[2]=(D29s+x({1,3,4,5,7,8,12,13,14,15,16,19,20,22}))&1;
    D[3]=(D30s+x({2,4,5,6,8,9,13,14,15,16,17,20,21,23}))&1;
    D[4]=(D30s+x({1,3,5,6,7,9,10,14,15,16,17,18,21,22,24}))&1;
    D[5]=(D29s+x({3,5,6,8,9,10,11,13,15,19,22,23,24}))&1;
}

void gps_lnav_encode_subframe(const uint32_t words[10],int &D29,int &D30,uint8_t out[300])
{
    for(int w=0;w<10;w++)
    {
        int d[24];
        for(int i=0;i<24;i++)d[i]=(int)((words[w]>>(23-i))&1);
        int D[6];
        if((w==1)||(w==9))
        {
            //solve for the t bits so that D29=D30=0
            for(int t=0;t<4;t++)
            {
                d[22]=(t>>1)&1;
                d[23]=t&1;
                parity(d,D29,D30,D);
                if((D[4]==0)&&(D[5]==0))break;
            }
        }
        parity(d,D29,D30,D);
        for(int i=0;i<24;i++)out[w*30+i]=(uint8_t)((d[i]+D30)&1);
        for(int i=0;i<6;i++)out[w*30+24+i]=(uint8_t)D[i];
        D29=D[4];
        D30=D[5];
    }
}

}
