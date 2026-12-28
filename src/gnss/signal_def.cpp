#include "signal_def.h"
#include "galileo_e1_codes.h"
#include "gps_l1c_codes.h"

#include <cassert>
#include <cmath>
#include <stdexcept>

namespace gnss {

//G2 delays (chips) of the C/A codes of SBAS PRNs 120..158 (IS-GPS-200 table
//3-IV, RTCA DO-229) and QZSS PRNs 193..202 (IS-QZSS-PNT table 3.2.2-1)
static int g2_delay(int sv)
{
    static const int sbas[39]={145,175,52,21,237,235,886,657,634,762,355,1012,176,603,130,359,595,68,386,797,
                               456,499,883,307,127,211,121,118,163,628,853,484,289,811,202,1021,463,568,904};
    static const int qzss[10]={339,208,711,189,263,537,663,942,173,900};
    if((sv>=120)&&(sv<=158))return sbas[sv-120];
    if((sv>=193)&&(sv<=202))return qzss[sv-193];
    return -1;
}

bool cacode_prn_ok(int sv)
{
    return ((sv>=1)&&(sv<=32))||(g2_delay(sv)>=0);
}

std::vector<int> cacode(int sv,double fs)
{
    if(!cacode_prn_ok(sv))throw std::invalid_argument("cacode: sv must be 1..32, 120..158 (SBAS) or 193..202 (QZSS)");
    if(fs<1)throw std::invalid_argument("cacode: fs must be 1 or greater");
    if(sv>32)
    {
        //G1 xor G2 delayed (the phase selector taps of PRNs 1..32 are delays too)
        int g1[10],g2[10];
        for(int i=0;i<10;i++)g1[i]=g2[i]=1;
        std::vector<int> G1(1023),G2(1023);
        for(int k=0;k<1023;k++)
        {
            G1[k]=g1[9];
            G2[k]=g2[9];
            int f1=g1[2]^g1[9];
            int f2=g2[1]^g2[2]^g2[5]^g2[7]^g2[8]^g2[9];
            for(int i=9;i>0;i--)
            {
                g1[i]=g1[i-1];
                g2[i]=g2[i-1];
            }
            g1[0]=f1;
            g2[0]=f2;
        }
        const int d=g2_delay(sv);
        std::vector<int> g(1023);
        for(int k=0;k<1023;k++)g[k]=G1[k]^G2[(k-d+1023)%1023];
        if(fs==1)return g;
        int n=(int)std::lround(1023*fs);
        std::vector<int> u(n);
        for(int i=0;i<n;i++)
        {
            int idx=(int)std::ceil((i+1)/fs);
            if(idx>1023)idx=1023;
            u[i]=g[idx-1];
        }
        return u;
    }

    //G2 phase selector taps for PRNs 1..32 (IS-GPS-200 table 3-Ia)
    static const int taps[32][2]={{2,6},{3,7},{4,8},{5,9},{1,9},{2,10},{1,8},{2,9},{3,10},{2,3},{3,4},{5,6},{6,7},{7,8},{8,9},{9,10},
                                  {1,4},{2,5},{3,6},{4,7},{5,8},{6,9},{1,3},{4,6},{5,7},{6,8},{7,9},{8,10},{1,6},{2,7},{3,8},{4,9}};
    int g1[10],g2[10];
    for(int i=0;i<10;i++)g1[i]=g2[i]=1;
    int s1=taps[sv-1][0]-1;
    int s2=taps[sv-1][1]-1;
    std::vector<int> g(1023);
    for(int k=0;k<1023;k++)
    {
        g[k]=g1[9]^(g2[s1]^g2[s2]);
        //G1 = 1+x^3+x^10, G2 = 1+x^2+x^3+x^6+x^8+x^9+x^10
        int f1=g1[2]^g1[9];
        int f2=g2[1]^g2[2]^g2[5]^g2[7]^g2[8]^g2[9];
        for(int i=9;i>0;i--)
        {
            g1[i]=g1[i-1];
            g2[i]=g2[i-1];
        }
        g1[0]=f1;
        g2[0]=f2;
    }

    //upsample with a zero order hold
    if(fs!=1)
    {
        int n=(int)std::lround(1023*fs);
        std::vector<int> u(n);
        for(int i=0;i<n;i++)
        {
            int idx=(int)std::ceil((i+1)/fs);
            if(idx>1023)idx=1023;
            u[i]=g[idx-1];
        }
        return u;
    }
    return g;
}

std::vector<double> galileo_e1_primary(int prn,bool pilot)
{
    if((prn<1)||(prn>50))throw std::invalid_argument("galileo_e1_primary: prn must be 1..50");
    const char *hex=pilot?galileo_e1c_codes_hex[prn-1]:galileo_e1b_codes_hex[prn-1];
    std::vector<double> code(4092);
    for(int i=0;i<1023;i++)
    {
        char c=hex[i];
        int v=(c<='9')?(c-'0'):(c-'A'+10);
        for(int b=0;b<4;b++)code[4*i+b]=((v>>(3-b))&1)?1.0:-1.0;
    }
    return code;
}

std::vector<double> SignalDef::code(int prn,bool pilot) const
{
    switch(signal)
    {
    case Signal::L1CA:
    {
        //as octave/gps prn_block_nco_class: prn=2*(cacode(sv)'-0.5)
        std::vector<int> c=cacode(prn);
        std::vector<double> out(c.size());
        for(size_t i=0;i<c.size();i++)out[i]=2.0*(c[i]-0.5);
        return out;
    }
    case Signal::E1:
    case Signal::B1C:
    {
        //as gal_calc_prns in octave/gal/prn_block_nco_class.m. each chip is
        //expanded by the BOC(1,1) subcarrier [1 -1] (B1C's data and its
        //pilot's BOC(1,1) part, sin phased too: its BOC(6,1) part, a
        //tenth of the power, is mostly outside 8 MHz and left out)
        std::vector<double> c=(signal==Signal::E1)?galileo_e1_primary(prn,pilot):beidou_b1c_primary(prn,pilot);
        std::vector<double> out(2*c.size());
        for(size_t i=0;i<c.size();i++)
        {
            out[2*i]=c[i];
            out[2*i+1]=-c[i];
        }
        return out;
    }
    case Signal::L1C:
    {
        //BOC(1,1) as above. L1CP is TMBOC: 4 of every 33 chips are BOC(6,1),
        //whose power is outside 8 MHz, so the pilot's replica is 0 there
        //(0.56 dB lost rather than 1.1 dB with BOC(1,1) in their place)
        std::vector<double> c=l1c_primary(prn,pilot);
        std::vector<double> out(2*c.size());
        for(size_t i=0;i<c.size();i++)
        {
            const double v=(pilot&&l1c_tmboc6((int)i))?0.0:c[i];
            out[2*i]=v;
            out[2*i+1]=-v;
        }
        return out;
    }
    }
    return {};
}

//CS25 as +-1 (1-2*bit of "0011100000001010110110010")
static const double CS25_SIGN[25]={1,1,-1,-1,-1,1,1,1,1,1,1,1,-1,1,-1,1,-1,-1,1,-1,-1,1,1,-1,1};

std::vector<double> SignalDef::secondary(int prn) const
{
    if(signal==Signal::B1C)return beidou_b1c_secondary(prn);
    if(signal==Signal::L1C)return l1c_overlay(prn);
    //Galileo's pilot is -CS25 on the composite carrier
    std::vector<double> s(25);
    for(int k=0;k<25;k++)s[k]=-CS25_SIGN[k];
    return s;
}

const SignalDef &gps_l1ca()
{
    static const SignalDef s={System::GPS,"GPS L1 C/A",1023,1023,1000,1,32,false};
    return s;
}

const SignalDef &galileo_e1()
{
    static const SignalDef s=[]
    {
        SignalDef d={System::Galileo,"Galileo E1 B/C",8184,2046,250,2,36,true};
        d.signal=Signal::E1;
        d.nav=NavKind::INAV;
        d.boc=true;
        d.data_turn=cd(-1,0);
        return d;
    }();
    return s;
}

const SignalDef &beidou_b1c()
{
    static const SignalDef s=[]
    {
        SignalDef d={System::BeiDou,"BeiDou B1C",20460,2046,100,2,63,true};
        d.signal=Signal::B1C;
        d.nav=NavKind::BCNAV1;
        d.boc=true;
        d.data_turn=cd(0,1);
        //a quarter of the power, and 29/44 the pilot's BOC(1,1) part:
        //sqrt(1/4)/sqrt(29/44)
        d.data_weight=0.616;
        d.secondary_is_frame=true;
        d.acq_segment_prns=20;
        d.search_half_bins=true;
        return d;
    }();
    return s;
}

const SignalDef &gps_l1c()
{
    static const SignalDef s=[]
    {
        SignalDef d={System::GPS,"GPS/QZSS L1C",20460,2046,100,2,63,true};
        d.signal=Signal::L1C;
        d.nav=NavKind::CNAV2;
        d.boc=true;
        //L1CD is in phase with L1CP (IS-GPS-800J 3.2.1.6.1)
        d.data_turn=cd(1,0);
        //a quarter of the power, and the pilot's three quarters on the 29
        //of 33 chips its replica has: sqrt(1/4)/sqrt(3/4)
        d.data_weight=0.57735;
        //the overlay code's 1800 bits are its 18 s frame, from the week's start
        d.secondary_is_frame=true;
        d.acq_segment_prns=20;
        d.search_half_bins=true;
        return d;
    }();
    return s;
}

const SignalDef &signal_def(Signal signal)
{
    switch(signal)
    {
    case Signal::L1CA: return gps_l1ca();
    case Signal::E1: return galileo_e1();
    case Signal::B1C: return beidou_b1c();
    case Signal::L1C: return gps_l1c();
    }
    throw std::invalid_argument(std::string("no signal definition for ")+signal_name(signal));
}

const SignalDef &signal_for(System system)
{
    return signal_def(default_signal(system));
}

}
