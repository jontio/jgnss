#ifndef GNSS_GPS_LNAV_H
#define GNSS_GPS_LNAV_H

//GPS LNAV (L1 C/A) navigation message contents: subframes 1..3 (clock and
//ephemeris), subframe 4 page 18 (ionosphere and UTC) and the almanac pages
//of subframes 4 and 5. IS-GPS-200 (doc/IS-GPS-200N.pdf) 20.3.3.
//
//A subframe here is its 10 words of 24 data bits (parity taken off, d1 is the
//msb) as GpsLnavDecoder gives them.

#include "almanac.h"
#include "ephemeris.h"
#include "types.h"

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace gnss {

//the full week from the 10 bit week number, nearest to approx_week (0 for
//no idea, which assumes the 2019..2038 era)
int gps_resolve_week(int wn10,int approx_week);
//the full week from an 8 bit week (almanac WNa, UTC WNt) nearest to a full week
int gps_resolve_week8(int wn8,int near_week);

//puts the subframes of one satellite together
class GpsLnavParser
{
public:
    explicit GpsLnavParser(int prn):prn(prn){}

    int approx_week=0;//see gps_resolve_week

    //words[10] from GpsLnavDecoder, word_ok[i] true if that word passed parity
    void add_subframe(const uint32_t words[10],const bool word_ok[10]);

    //what came out (called from add_subframe)
    std::function<void(const Ephemeris&)> on_ephemeris;
    std::function<void(const IonoParams&,const UtcParams&)> on_iono_utc;
    std::function<void(const Almanac&)> on_almanac;
    std::function<void(int week)> on_week;//the full week from subframe 1

    int week=0;//the full week once a subframe 1 has been decoded

private:
    int prn;
    bool have[4]={false,false,false,false};//subframes 1..3
    uint32_t sf[4][10];
    int alm_week=0;//full week of the almanac (from subframe 5 page 25 WNa)
    std::vector<Almanac> pending_alm;//almanac pages waiting for WNa
    void try_ephemeris();
};

//---- for making signals (the simulator)

//data words for subframe sf_id (1..5). how_tow is the HOW TOW count (TOW of
//the next subframe / 6). frame is the frame count, which picks the page of
//subframes 4 and 5 (page = frame mod 25 + 1)
void gps_lnav_build_subframe(int sf_id,int how_tow,long long frame,const Ephemeris &eph,const std::vector<Almanac> &almanac,
                             const IonoParams &iono,const UtcParams &utc,int week,uint32_t words[10]);

//data words to the 300 transmitted bits with parity (IS-GPS-200 table 20-XIV).
//D29 and D30 carry over between subframes. the t bits of words 2 and 10 are
//set so their D29 and D30 are 0
void gps_lnav_encode_subframe(const uint32_t words[10],int &D29,int &D30,uint8_t out[300]);

//an almanac from an ephemeris (as the control segment would do it)
Almanac almanac_from_ephemeris(const Ephemeris &e,double toa,int week);

}

#endif
