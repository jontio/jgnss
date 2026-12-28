#ifndef GNSS_BEIDOU_BCNAV1_H
#define GNSS_BEIDOU_BCNAV1_H

//BeiDou B-CNAV1, the navigation message on B1C's data component
//(BDS-SIS-ICD-B1C-1.0 chapters 6 and 7). A frame is 1800 symbols (100 a
//second, 18 s) and starts with the pilot's secondary code:
//  subframe 1: 72 symbols, the PRN and the seconds of the hour (in 18 s), BCH coded
//  subframes 2 and 3: 600 and 264 bits (each with a CRC-24Q) LDPC coded over
//  GF(64) into 1200 and 528 symbols, interleaved together in a 36 x 48 block
//Subframe 2 has the week, the hour of the week, the ephemeris (with the rate
//of the semi-major axis and of the mean motion's correction, as GPS CNAV),
//the clock (for B3I) and the group delays: TGD for B1C's pilot among them.
//Subframe 3 has one of several pages (ionosphere, UTC, almanac and so on).

#include "almanac.h"
#include "ephemeris.h"

#include <climits>
#include <cstdint>
#include <functional>
#include <vector>

namespace gnss {

//non-binary LDPC decoding (sum-product, with each check node's XOR
//convolution done in the Walsh-Hadamard domain). sf is 2 (1200 symbols to
//600 bits) or 3 (528 to 264). soft: one value a symbol, positive for a 0
//bit, the bigger the surer. false if no codeword was found
bool bcnav1_ldpc_decode(int sf,const float *soft,std::vector<uint8_t> &bits);

//the LDPC encoder (for the tests and the simulator): 600 (sf 2) or 264 (sf
//3) bits to 1200 or 528 symbols (0/1)
std::vector<uint8_t> bcnav1_ldpc_encode(int sf,const std::vector<uint8_t> &bits);

//subframes 2 and 3's 1728 symbols in transmission order (symbols 72..1799
//of a frame) out of the 36 x 48 block interleaver, and back
void bcnav1_deinterleave(const float *in,float *sf2,float *sf3);
void bcnav1_interleave(const std::vector<uint8_t> &sf2,const std::vector<uint8_t> &sf3,std::vector<uint8_t> &out);

//subframe 1 (the frame's first 72 symbols, the data's polarity as
//decoded: positive a 0 bit): the seconds of the hour in 18 s steps
//(0..199) by maximum likelihood over the BCH(51,8) codewords, -1 if the
//PRN's BCH(21,6) codeword isn't the best fit for prn or the SOH's best fit
//isn't clear. ICD 6.2.1 (the codewords as PocketSDR's LFSR makes them)
int bcnav1_sf1_soh(const float *soft72,int prn);
//a BCH codeword: len symbols (0/1) from a shift register started with the
//value's nbits reversed, fed back through the taps (subframe 1's PRN: 6
//bits, 21 symbols, 0x17; its SOH and CNAV-2's TOI: 8, 51, 0x9F, the
//generator 763 octal)
std::vector<uint8_t> bch_codeword(int value,int nbits,int len,unsigned tap);
//and the 72 symbols (0/1) for a PRN and SOH (tests, a simulator)
std::vector<uint8_t> bcnav1_make_sf1(int prn,int soh);

//subframe 2's 600 bits (CRC checked) into an ephemeris for prn (BeiDou,
//decoded), with the BDT week and hour of the week. false if they don't make one
bool bcnav1_parse_sf2(const std::vector<uint8_t> &bits,int prn,Ephemeris &e,int &bdt_week,int &how);

//and back (for the tests and a simulator): 600 bits with the CRC.
//sat_type 1 GEO, 2 IGSO, 3 MEO
std::vector<uint8_t> bcnav1_make_sf2(const Ephemeris &e,int bdt_week,int how,int sat_type);

//subframe 3 (264 bits, CRC checked): one of four page types
//(BDS-SIS-ICD-B1C 6.2.3.3, 7.8-7.15). Every page has the transmitting
//satellite's health (HS, 0 healthy) and its B1C integrity flags
struct BcnavSf3
{
    int page=0;          //1..4 (0 unknown)
    int hs=-1;           //health of the satellite sending it
    bool dif=false,sif=false,aif=false;
    int sismai=-1;
    //(the accuracy indices: SISAIoe on pages 1 and 3, SISAIoc (t_op, s of
    //the week, and SISAIocb, oc1 and oc2) on pages 1, 2 and 4. SISAIoe and
    //SISAIocb are signed, 5 bits: -16..15, as GPS CNAV's URA_ED and URA_NED0;
    //oc1 and oc2 unsigned, 0..7, as URA_NED1 and URA_NED2. The ICD (1.0)
    //leaves them to "a future update": as Yang and Cao's BDS-3 SISA paper
    //(ChinaXiv 202306.00369) has them, and with SISAIocb as sent (30) a
    //radial and clock accuracy of 2^28 m otherwise. SISMAI unsigned)
    bool have_sisai_oe=false,have_sisai_oc=false;
    int sisai_oe=0,sisai_ocb=0,sisai_oc1=0,sisai_oc2=0;
    double t_op=NAN;
    //page 1: BDGIM (TECu) and BDT-UTC
    bool have_iono=false;
    BdgimParams iono;
    bool have_utc=false;
    UtcParams utc;       //(A0, A1, A2, tot, wnt as a BDT week + 1356, leap seconds)
    //page 3: BDT against GPS (gnss_id 1) or Galileo (2) time
    bool have_bgto=false;
    int gnss_id=0;
    BgtoParams bgto;
    //pages 2 and 4: almanacs (reduced: 4 a page, midi: 1), weeks as GPS's
    //numbering. Reduced ones whose Phi0 is at either end of its range are
    //left out (bcnav1_parse_sf3: they're often wrong) and counted
    std::vector<Almanac> almanacs;
    int reduced_at_limit=0;
};
bool bcnav1_parse_sf3(const std::vector<uint8_t> &bits,BcnavSf3 &out);

//and back (for the tests and the simulator): page out.page's 264 bits with
//the CRC. Page 1 needs have_iono and have_utc, page 3 have_bgto (or
//gnss_id 0, "not available"); page 2 sends up to 4 reduced almanacs
//(almanacs: e, w and i aren't sent, Phi0 = m0+w) and page 4 the first
//almanac, a midi one, each with the SISAI fields its page has
std::vector<uint8_t> bcnav1_make_sf3(const BcnavSf3 &page);

//a whole frame's 1800 symbols (0/1, the data's polarity before any
//inversion): subframe 1 for prn and soh, then subframes 2 (600 bits with
//its CRC) and 3 (264) LDPC coded and interleaved
std::vector<uint8_t> bcnav1_make_frame(int prn,int soh,const std::vector<uint8_t> &sf2,const std::vector<uint8_t> &sf3);

//collects a channel's data symbols frame by frame and decodes each frame
class BcnavDecoder
{
public:
    //a data symbol (positive for a 0 bit if not inverted) of the frame
    //numbered frame (counted however the caller likes, one more each 18 s)
    //at position pos (0..1799)
    void add(long long frame,int pos,float soft);
    void reset();
    //(and the predictions and what's added up: a new lock, whose frames are counted afresh)
    void forget(){reset();pred_ok=false;pred_frame=-1;inverted=-1;acc_n=0;acc_key=LLONG_MIN;sf1_frame=LLONG_MIN;}
    //a frame's subframe 2 and 3 bits (600 and 264, CRC good: ok2, ok3), and
    //subframe 1's seconds of the hour (in 18 s, -1 not decoded)
    std::function<void(long long frame,const std::vector<uint8_t> &sf2,bool ok2,const std::vector<uint8_t> &sf3,bool ok3,int soh)> on_frame;
    int prn=0;          //for subframe 1's check (0: no check)
    int frames_ok=0,frames_bad=0;
    int frames_added=0; //subframes 2 decoded from frames added up (a weak signal: see finish)
    int inverted=-1;    //the data's polarity that decoded (1 inverted), -1 not known yet

    //The symbols the next frames will have, once a frame has decoded (as
    //GPS's predicted bits): subframe 1 from the time, subframe 2 the same
    //until the hour changes (re-encoded), subframe 3 not known. The sign a
    //symbol at (frame, pos) will have as add() is given it (+1 or -1), 0 if
    //not known. Predictions stop when the symbols received disagree with
    //them (more than a quarter of the clear ones in a frame)
    float predicted(long long frame,int pos) const;

private:
    long long cur=-1;
    std::vector<float> syms;
    int count=0;
    void finish();
    //(the prediction: the frame it's from, its seconds of the hour, the
    //symbols of subframes 2 and 3 in transmission order with a mask)
    long long pred_frame=-1;
    int pred_soh=-1;
    std::vector<int8_t> pred_sym;  //1728: +-1 (bit 0 +1), 0 not known
    bool pred_ok=false;
    int pred_agree=0,pred_disagree=0;
    mutable int pred_cache_soh=-1;
    mutable std::vector<uint8_t> pred_sf1;
    void predict_from(const std::vector<uint8_t> &sf2_bits,int soh);
    //subframe 2 added up over the hour's frames that didn't decode on their
    //own (its deinterleaved soft symbols, as they came): acc_key is the
    //frame number the hour started on, from subframe 1's seconds of the hour
    std::vector<float> acc;
    int acc_n=0;
    long long acc_key=LLONG_MIN;
    long long sf1_frame=LLONG_MIN;//(the last frame whose subframe 1 decoded, and its seconds of the hour)
    int sf1_soh=-1;
};

}

#endif
