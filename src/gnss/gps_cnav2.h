#ifndef GNSS_GPS_CNAV2_H
#define GNSS_GPS_CNAV2_H

#include "ephemeris.h"

#include <climits>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace gnss {

//GPS's and QZSS's CNAV-2: the message on L1CD (IS-GPS-800J 3.2.3 and 3.5;
//QZSS: IS-QZSS-PNT-006 4.2). An 18 s frame of 1800 symbols, 100 a second,
//starting with the pilot's overlay code:
//  subframe 1: the TOI, 9 bits, as 52 symbols (BCH(51,8) and its MSB)
//  subframes 2 and 3: 600 and 274 bits (576 and 250 of data, each with a
//  CRC-24Q), LDPC coded at rate 1/2 to 1200 and 548 symbols, interleaved
//  together (38 rows written, 46 columns read)
//The frames start with the week: the frame's start is ITOW*7200 + ((TOI-1)
//mod 400)*18 s (ITOW from its subframe 2), as TOI is the count of 18 s
//epochs at the next frame's start since its 2 hour ITOW epoch

//subframe 1: a TOI (0..399) as its 52 symbols (0/1)
std::vector<uint8_t> cnav2_toi_symbols(int toi);
//the TOI in 52 soft symbols (positive a 0 bit), -1 unless clearly one
int cnav2_decode_toi(const float *soft52);

//the LDPC codes (subframe 2 or 3): k message bits to the codeword's n
//symbols (the message, then the parity); and n soft symbols (positive a 0)
//to the k bits, true if they decoded to a codeword
std::vector<uint8_t> cnav2_ldpc_encode(int sf,const std::vector<uint8_t> &bits);
bool cnav2_ldpc_decode(int sf,const float *soft,std::vector<uint8_t> &bits);

//subframes 2 and 3's 1748 coded symbols as they're sent, and back
void cnav2_interleave(const uint8_t *in1748,uint8_t *out1748);
void cnav2_deinterleave(const float *in1748,float *out1748);

//a subframe's data (576 or 250 bits) with its CRC-24Q after it
std::vector<uint8_t> cnav2_with_crc(const std::vector<uint8_t> &bits);
//true if a subframe's (600 or 274) CRC is right
bool cnav2_crc_ok(const std::vector<uint8_t> &bits);
//a frame's 1800 symbols (0/1) from the TOI and subframes 2 and 3 (600 and
//274 bits, their CRCs included)
std::vector<uint8_t> cnav2_make_frame(int toi,const std::vector<uint8_t> &sf2,const std::vector<uint8_t> &sf3);

//subframe 2 (Figure 3.5-1, Table 3.5-1): a GPS or QZSS satellite's clock
//and ephemeris, as an Ephemeris (cnav2; QZSS's A_REF 42164200 m and its
//TGD and ISCs from L1C/A, IS-QZSS-PNT-006 Table 4.2.2-11). Its week is WN,
//the week at the start of the data's transmission (which the caller moves
//to toe's if toe is in the next or last week); itow is ITOW. The caller
//checks the CRC
void cnav2_parse_sf2(const std::vector<uint8_t> &bits,const SatId &sat,Ephemeris &e,int &itow);
//and back: subframe 2's 576 bits (CRC not added) for itow
std::vector<uint8_t> cnav2_build_sf2(const Ephemeris &e,int itow);

//subframe 3 (3.5.4): its PRN and page. Page 1: UTC (GPS-UTC; QZSS:
//QZSST-UTC) and the ionosphere's Klobuchar parameters, and the ISCs of L1
//C/A, L2C and L5 (NAN until a page 1 has them). Page 2: GPS's (QZSS:
//QZSST's) offset from another system's time (GNSS ID 1 Galileo, 2 GLONASS,
//QZSS 3 GPS), and the Earth's orientation. Page 6: 29 characters of text.
//QZSS's page 0 means the signal is being tested: don't use the frame's data
//(IS-QZSS-PNT-006 Table 4.2.2-2); its page 61 is page 1 for Japan
struct Cnav2Sf3
{
    int prn=0,page=-1;
    UtcParams utc;           //(page 1)
    IonoParams iono;
    double isc_l1ca=NAN,isc_l2c=NAN,isc_l5i5=NAN,isc_l5q5=NAN;
    int ggto_gnss=0;         //(page 2: 0 no data)
    int t_ggto=0,wn_ggto=0;
    double a0_ggto=0,a1_ggto=0,a2_ggto=0;
    int text_page=-1;        //(page 6)
    std::string text;
    //(page 6 from QZSS: a text starting 0x29 0x29, "))", is QZSS's SV
    //configuration, a character for each of its PRNs 193..202 (L1C/B's 203..206
    //for 196, 197, 200 and 201) as in its LNAV special message,
    //IS-QZSS-PNT-006 4.1.2.6.4: QZSS_NONE, RESERVED, BLOCK_II, BLOCK_III or
    //NOT_IN_PNT, and its other values reserved. Every QZSS satellite sent it
    //live: "))abbboobcoo")
    std::vector<int> qzss_config;
    enum {QZSS_NONE=0x60,QZSS_RESERVED=0x61,QZSS_BLOCK_II=0x62,QZSS_BLOCK_III=0x63,QZSS_NOT_IN_PNT=0x6F};
};
void cnav2_parse_sf3(const std::vector<uint8_t> &bits,Cnav2Sf3 &out);
//what a QZSS SV configuration value means ("Block II", "not in PNT service"...)
const char *qzss_config_name(int v);
//subframe 3's 250 bits (CRC not added): page 1 from UTC, ionosphere and
//ISC_L1CA; page 6 with a text
std::vector<uint8_t> cnav2_build_sf3_page1(int prn,const UtcParams &utc,const IonoParams &iono,double isc_l1ca);
std::vector<uint8_t> cnav2_build_sf3_page6(int prn,int text_page,const std::string &text);

//collects an L1C channel's data symbols frame by frame (by the overlay
//code's position) and decodes each frame. As BcnavDecoder: both polarities
//tried, subframe 2 added up over frames that didn't decode alone (the same
//within a 2 hour ITOW epoch), and the next frames' symbols predicted
class Cnav2Decoder
{
public:
    //a data symbol (positive a 0 bit if not inverted) of the frame numbered
    //frame (one more each 18 s) at position pos (0..1799)
    void add(long long frame,int pos,float soft);
    void reset();
    //(a new lock: frames counted afresh)
    void forget(){reset();pred_ok=false;pred_frame=-1;inverted=-1;acc_n=0;acc_key=LLONG_MIN;sf1_frame=LLONG_MIN;}
    //a frame: subframe 2's and 3's bits (600 and 274; ok2 and ok3 their
    //CRCs good) and subframe 1's TOI (-1 not decoded)
    std::function<void(long long frame,const std::vector<uint8_t> &sf2,bool ok2,const std::vector<uint8_t> &sf3,bool ok3,int toi)> on_frame;
    int frames_ok=0,frames_bad=0,frames_added=0;
    int inverted=-1;    //(the data's polarity that decoded, -1 not known)

    //the sign (+1 or -1, as add gets it) the symbol at (frame, pos) will
    //have, from the last subframe 2 that decoded: subframe 1 from the TOI,
    //subframe 2 the same until its ITOW changes, subframe 3 not known (0).
    //Predictions stop when the symbols disagree (a quarter of the clear ones)
    float predicted(long long frame,int pos) const;

private:
    long long cur=-1;
    std::vector<float> syms;
    int count=0;
    void finish();
    long long pred_frame=-1;
    int pred_toi=-1;
    std::vector<int8_t> pred_sym;//1748 in transmission order: +-1, 0 not known
    bool pred_ok=false;
    int pred_agree=0,pred_disagree=0;
    void predict_from(const std::vector<uint8_t> &sf2_bits,int toi);
    std::vector<float> acc;
    int acc_n=0;
    long long acc_key=LLONG_MIN;
    long long sf1_frame=LLONG_MIN;
    int sf1_toi=-1;
};

}

#endif
