#ifndef GNSS_EPHEMERIS_CHECK_H
#define GNSS_EPHEMERIS_CHECK_H

//Is an ephemeris the satellite's own? A channel locked on another
//satellite's signal reads that satellite's nav data. A cross-correlation is
//the usual way: a strong satellite's code correlates with the others' at
//about -24 dB, so beside one at 50 dB-Hz a channel can lock at 26-30 dB-Hz,
//with the strong one's Doppler and data bits. GPS's LNAV doesn't say which
//satellite sent it, so the receiver on the mini PC kept G31's orbit as G21's,
//G28's as G19's and G32's as G14's and G04's, and saved them in its state.
//It then looked for G21 where G31 is, and found it again.
//
//So an ephemeris has to put the satellite where its almanac does (almanacs
//are safe: each page says whose it is, whoever sends it), and must not be
//another satellite's orbit.

#include "almanac.h"
#include "ephemeris.h"

namespace gnss {

//how far (m) the ephemeris puts the satellite at its toe from where its
//almanac does; NAN if there's no almanac of it within 2 weeks, or only a
//BeiDou reduced one (Almanac::reduced: hundreds of km out, it can't say)
double ephemeris_vs_almanac(const Ephemeris &e,const AlmanacStore &alm);

//whether two ephemerides are the same orbit: the satellite within 1 km at
//a's toe (their toes within 4 hours of each other)
bool same_orbit(const Ephemeris &a,const Ephemeris &b);

//an ephemeris further than this from its almanac isn't the satellite's own
//(an almanac is within a few km over days; another satellite is thousands)
constexpr double not_its_own_m=300e3;

//The corrections' stream's ephemerides (an LC29H's base's 1019, 1042, 1044,
//1046, source base_ephemeris_source) only fill gaps in the receiver's own
//(its module's, decoded, a nav file's, the state's). Until 7 December
//whichever came first was kept: a stream ephemeris with a satellite's IODE
//and toe but a wrong orbit (a damaged relay, a man in the middle on the
//plain-HTTP NTRIP link) made the module's genuine one "not new", and was
//used for its 2 to 4 hours and saved in the state.
extern const char *const base_ephemeris_source;//"RTCM (base)"
//(m) two ephemerides of a satellite whose toes are within 2 hours agree if
//they put it within this of each other at the stream's one's toe (the same
//satellite's consecutive broadcast ephemerides do to a few metres; 10 m is
//2 mm in a double difference over a baseline of a few km)
constexpr double base_ephemeris_agree_m=10;
//a stream ephemeris: added unless the store has one of the satellite's own
//with its IOD and toe (then it isn't needed), or one of its own within 2
//hours of its toe that it doesn't agree with (refused: *refused true, *off
//how far, m). True if added
bool add_base_ephemeris(EphemerisStore &st,const Ephemeris &e,bool *refused=nullptr,double *off=nullptr);
//one of the receiver's own: it takes the place of the stream's with its IOD
//and toe, and the stream's of that satellite within 2 hours of it that
//don't agree with it are taken out (*dropped how many, *off the furthest,
//m). True if added or put in a stream one's place
bool add_own_ephemeris(EphemerisStore &st,const Ephemeris &e,int *dropped=nullptr,double *off=nullptr);

}

#endif
