#ifndef GNSS_GALILEO_INAV_H
#define GNSS_GALILEO_INAV_H

//Galileo I/NAV on E1-B (Galileo OS SIS ICD issue 2.0, doc/Galileo_OS_SIS_ICD_v2.0.pdf)
//
//A page is an even and an odd part, 1s each. Each part is 250 symbols:
//the 10 symbol sync pattern 0101100000 then 240 symbols that are the 120 bits
//of the part (114 bits + 6 zero tail bits) convolutionally encoded (K=7,
//rate 1/2, G1=171o, G2=133o with G2 inverted) and block interleaved (30
//columns x 8 rows). On E1-B even parts start on odd GST seconds.
//
//even part: even/odd=0, page type, data 1/2 (112), tail
//odd part:  even/odd=1, page type, data 2/2 (16), reserved 1 (40), SAR (22),
//           spare (2), CRC (24), SSP (8), tail
//The CRC-24Q covers the even part's first 114 bits and the odd part's first 82.
//The 128 bit data word starts with a 6 bit word type.

#include "almanac.h"
#include "ephemeris.h"
#include "nav_bits.h"
#include "types.h"

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace gnss {

//---- the coding

//CRC-24Q of bits (msb first)
uint32_t crc24q(const std::vector<uint8_t> &bits);

//rate 1/2 K=7 encoder, G1 then G2 (G2 inverted). starts from the zero state
std::vector<uint8_t> galileo_conv_encode(const std::vector<uint8_t> &bits);

//Viterbi decoder for the above. soft symbols: >0 means a 1 symbol, <0 a 0,
//the bigger the surer. nbits decoded bits. the encoder starts in the zero
//state and the tail bits take it back there
std::vector<uint8_t> galileo_viterbi_decode(const std::vector<float> &soft,int nbits);

//block interleaver: written into 30 columns, read out of 8 rows
std::vector<uint8_t> galileo_interleave(const std::vector<uint8_t> &symbols);
std::vector<float> galileo_deinterleave(const std::vector<float> &symbols);

extern const uint8_t galileo_inav_sync[10];

//250 symbols for a page part from its 114 bits (tail added here)
std::vector<uint8_t> galileo_inav_encode_part(const std::vector<uint8_t> &bits114);

//even and odd page parts for a 128 bit word (with CRC, SSP and zero SAR etc)
void galileo_inav_encode_page(const std::vector<uint8_t> &word128,int ssp,std::vector<uint8_t> &even250,std::vector<uint8_t> &odd250);

//---- the data

//what one word type gives
struct GalileoWord
{
    int type=-1;
    std::vector<uint8_t> bits;//128
};

//(sent: the page's GST, when the parser knows it)
struct GalileoUtc
{
    double A0=0,A1=0;
    int dt_ls=0,t0t=0,wn0t=0,wn_lsf=0,dn=0,dt_lsf=0;
    bool valid=false;
    SentTime sent;
};

struct GalileoGgto
{
    double A0G=0,A1G=0;
    int t0G=0,wn0G=0;
    bool valid=false;
    SentTime sent;
};

struct GalileoIono
{
    double ai0=0,ai1=0,ai2=0;
    int flags=0;//the 5 regions' disturbance flags, region 1 the highest bit
    bool valid=false;
    SentTime sent;
};

//word types 1..4 for one IODnav, put together into an Ephemeris
struct GalileoEphemerisBuilder
{
    std::vector<uint8_t> words[5];//1..4
    int iod[5]={-1,-1,-1,-1,-1};
    void add(const GalileoWord &w);
    bool complete() const;
    Ephemeris make(int svid) const;
};

//decodes symbols into pages and words. feed one soft symbol per E1-B primary
//code period (4 ms) in order
class GalileoInavDecoder
{
public:
    void reset();
    void add_symbol(float soft,long long index);//index: a running count of symbols

    //results of the latest page (set when on_word is called)
    struct Page
    {
        GalileoWord word;
        long long even_start_index=0;//symbol index of the first symbol of the even part (start of the page)
        bool inverted=false;
    };
    std::function<void(const Page &)> on_word;

    int pages_ok=0;
    int pages_bad_crc=0;

private:
    std::vector<float> hist;   //symbol history
    long long first_index=0;   //index of hist[0]
    //even parts waiting for their odd part. The sync pattern turns up in
    //the data now and then, so there can be false ones
    struct Even
    {
        long long start;
        std::vector<uint8_t> bits;
        bool inverted;
    };
    std::vector<Even> evens;
    long long last_page_start=-1000000;//of the last page that passed its CRC
    void try_part(long long part_start,bool inverted);
};

//parsers. return false if the word isn't that type
bool galileo_parse_wt5(const GalileoWord &w,GalileoIono &iono,double &bgd_e1e5a,double &bgd_e1e5b,int &e1b_hs,int &wn,int &tow);
bool galileo_parse_wt6(const GalileoWord &w,GalileoUtc &utc,int &tow);
bool galileo_parse_wt0(const GalileoWord &w,int &wn,int &tow);//false if the time isn't valid
bool galileo_parse_wt10_ggto(const GalileoWord &w,GalileoGgto &ggto);

//word builders (for the simulator)
GalileoWord galileo_make_wt(int type,const Ephemeris &eph,int wn,int tow,const GalileoIono &iono,const GalileoUtc &utc,const GalileoGgto &ggto);

//almanac: word types 7..10 carry 3 satellites (7: SV1 1/2, 8: SV1 2/2 + SV2
//1/2, 9: SV2 2/2 + SV3 1/2, 10: SV3 2/2 + GGTO). This puts them together.
class GalileoAlmanacAssembler
{
public:
    //gst_week_now: the full GST week now, for WNa. group: words of one set
    //of 3 almanacs come within one 60 s pair of sub-frames, so the GST page
    //start time /60 (or -1 for no check). words from different groups
    //aren't put together
    void add(const GalileoWord &w,int gst_week_now,long long group=-1);
    std::function<void(const Almanac&)> on_almanac;
private:
    std::vector<uint8_t> w[11];
    int ioda[11]={-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1};
    long long grp[11]={-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1};
    void try_make(int gst_week_now);
};

//puts the I/NAV words of one satellite together into an ephemeris (word
//types 1..4 with the BGDs, health and week of word type 5), ionosphere,
//GST-UTC, GST-GPS and almanacs. The Galileo version of GpsLnavParser
class GalileoNavParser
{
public:
    explicit GalileoNavParser(int prn):prn(prn){}

    //page_gst is the GST time of week of the start of the page, -1 if not known
    void add_word(const GalileoWord &w,double page_gst);

    std::function<void(const Ephemeris&)> on_ephemeris;
    std::function<void(const GalileoIono&)> on_iono;
    std::function<void(const GalileoUtc&)> on_utc;  //wn0t and wn_lsf are full GST weeks
    std::function<void(const GalileoGgto&)> on_ggto;//wn0G is mod 64 as sent
    std::function<void(const Almanac&)> on_almanac;
    //each word type 5's E1-B health (as Ephemeris::health: HS << 1 | DVS),
    //after any ephemeris it completes: the health can change within an
    //IODnav, whose ephemeris isn't made again
    std::function<void(int health)> on_health;
    //word type 4 says it's from another satellite (svid): the channel is
    //tracking that one's signal (a cross-correlation), not its own. Its
    //ephemeris so far is started again
    std::function<void(int svid)> on_other_satellite;

    int gst_week=-1;//from word types 0 and 5

private:
    int prn;
    GalileoEphemerisBuilder builder;
    GalileoAlmanacAssembler almanac;
    bool have_wt5=false;
    double bgd_e1e5a=0,bgd_e1e5b=0;
    int health=0;
    double last_gst=-1;
    int sent_iod=-1;
    double sent_toe=-1;
    std::vector<std::pair<GalileoWord,double>> waiting;//words that need the week, until it comes
    void handle(const GalileoWord &w,double page_gst);
    void try_ephemeris();
};

//the 4 words (7..10) for 3 almanacs (svid 0 = empty slot)
std::vector<GalileoWord> galileo_make_almanac_words(const std::vector<Almanac> &three,int ioda,int wna2,int t0a,const GalileoGgto &ggto);

}

#endif
