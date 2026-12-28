#ifndef GNSS_L1C_MATCH_H
#define GNSS_L1C_MATCH_H

//GPS's and QZSS's L1C ranges matched to C/A's, for the stream receiver and
//gnss_postproc. The solvers are C/A's (an LNAV clock with TGD, the
//receiver's clock on C/A), so a satellite's L1C pseudorange plus shift() is
//what its C/A would have measured, from, in this order:
//  its CNAV-2's ISC_L1CP (IS-GPS-800J 3.5.3.9.1: L1CP's clock is
//  t_SV-TGD+ISC_L1CP, as C/A's is t_SV-TGD+ISC_L1CA, which LNAV leaves out)
//  less the receiver's L1C delay against C/A, b
//  its own L1C less C/A over pair_s of both (GPS III's CNAV-2 may not give
//  the ISCs: L1C then has C/A's level)
//  its own offset from the state, and b
//b is from satellites tracked on both for pair_s whose CNAV-2 gives their
//ISCs: each one's L1C less C/A + c*(ISC_L1CP-ISC_L1CA) (QZSS's ISC_L1CA is
//0: its TGD is L1C/A's, IS-QZSS-PNT-006 Table 4.2.2-11), weighted by how
//long it's had both (up to 30 minutes), and the state's b as 10 minutes'
//worth: their weighted mean, of those within 1.5 m of their weighted median

#include "ephemeris.h"
#include "types.h"

#include <cmath>
#include <map>
#include <string>

namespace gnss {

class L1cMatch
{
public:
    double pair_s=20;                 //s of both before a satellite's own offset is used, or it's in b
    double b_state=NAN;               //m: b from the state (or given), until this run has one
    std::map<SatId,double> sat_state; //m: satellites' own offsets (L1C less C/A less b) from the state

    //an epoch at t (s) where sat has both: its L1C less C/A pseudorange
    //(m); counts if both are strong enough to go into its offset. False if
    //they're more than 50 m apart (BOC(1,1)'s side peaks are 146 m either
    //side: L1C on one, or one of them on another satellite's code), when its
    //L1C isn't to be used
    bool pair(const SatId &sat,double d,double t,bool counts);
    //how long (s) sat's codes have been more than 50 m apart, at t (0 if they aren't)
    double far_for(const SatId &sat,double t) const;
    //b from the pairs, with the store's CNAV-2 ISCs (once an epoch)
    void update(const EphemerisStore &store,int week,double tow);
    double b() const {return std::isfinite(b_run)?b_run:b_state;}
    double b_run=NAN;                 //(this run's, m)
    int b_sats=0;                     //(how many satellites it's from)

    //the metres to add to sat's L1C pseudorange to match its C/A's: NAN if
    //it can't be yet, or if its CNAV-2 says its L1C is unhealthy
    //(unhealthy); how says which way it was. isc_out: its CNAV-2's ISCs and
    //b against what its own L1C less C/A says, when that's 1.5 m or more
    //(its own is used then)
    struct Shift
    {
        double m=NAN;
        std::string how;
        bool unhealthy=false;
        double isc_out=NAN;
    };
    Shift shift(const SatId &sat,const EphemerisStore &store,int week,double tow) const;

    //each satellite's own offset (L1C less C/A less b), for the state: this
    //run's from 60 s of both once there's a b, else the state's
    std::map<SatId,double> sat_offsets() const;

    struct Pair
    {
        double sum=0,sum2=0;
        long long n=0;
        double t0=NAN,t1=NAN;   //(s: its first and last epochs)
        double far_since=NAN;   //(s: the codes more than 50 m apart since then)
        double mean() const {return (n>0)?sum/(double)n:NAN;}
        double sd() const {return (n>1)?std::sqrt(std::max(0.0,(sum2-sum*sum/(double)n)/(double)(n-1))):NAN;}
        double span() const {return (n>0)?t1-t0:0.0;}
    };
    const std::map<SatId,Pair> &pairs() const {return pairs_;}

private:
    std::map<SatId,Pair> pairs_;
    static const Ephemeris *cnav2_of(const EphemerisStore &store,const SatId &sat,int week,double tow);
};

}

#endif
