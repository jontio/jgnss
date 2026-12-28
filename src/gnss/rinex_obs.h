#ifndef GNSS_RINEX_OBS_H
#define GNSS_RINEX_OBS_H

//Reading a RINEX 3 observation file (the receiver's --obs, or another
//receiver's): each epoch's L1/E1 pseudorange, carrier phase, Doppler and
//C/N0 of the GPS (and QZSS), Galileo and BeiDou satellites (BeiDou's B1C or
//B1I: bds_l1), and GPS's and QZSS's L1C (C1L etc, else C1X or C1S) as a
//second ObsValue (l1c) of a satellite that has one.

#include "rinex_writer.h"
#include "types.h"

#include <cmath>
#include <cstdio>
#include <map>
#include <string>
#include <vector>

namespace gnss {

class RinexObsReader
{
public:
    ~RinexObsReader();
    bool open(const std::string &filename,std::string &error);
    //the next epoch (GPS week and time of week from its date, which is GPS
    //time), false at the end. Epochs flagged as events (flag > 1) are skipped
    bool next(int &week,double &tow,std::vector<ObsValue> &obs);
    //and (band2 not null) each satellite's second band in band2, for the
    //network of bases (RTK's virtual base): GPS's L2 (C2W L2W, else L2C's),
    //QZSS's L2C, Galileo's E5a; a satellite without it has none there
    bool next(int &week,double &tow,std::vector<ObsValue> &obs,std::vector<ObsValue> *band2);
    void close();
    //(before open) GPS's and QZSS's second band L5 (C5X, C5Q, C5I), not L2:
    //an L1+L5 rover's base
    bool band2_l5=false;
    //(before open) a band's code, phase, Doppler and C/N0 all of one signal
    //(its band and attribute, chosen by the code's: C1C with L1C, never
    //L1W): what RTK, whose rover and base must have the same signal, needs.
    //false: each kind's best on its own, as until 7 December, for PPP, which
    //looks each one's bias up by its own attribute (obs_code)
    bool one_signal=true;
    //(before open) which of BeiDou's signals is its band 1, the one next()
    //gives as its L1. An ObsValue carries no frequency, and RTK pairs a
    //rover's and a base's by it (RtkObs::freq), so the caller asks for the
    //signal its rover tracks and labels it with bds_l1_freq:
    // B1C: B1C alone, on L1's 1575.42 MHz (its pilot C1P, else data and
    //   pilot C1X, else its data C1D, rtcm_l1_rank's order): the SDR's, and
    //   so its RINEX bases'. GeoNet's daily files have it (C1X) beside B1I;
    //   their 15 minute ones have B1I alone, so no BeiDou then
    // B1I: B1I alone, 1561.098 MHz (C2I, else C2X, else C2Q): an LC29H's,
    //   and PPP's (B1I+B2a)
    // Either: B1I's C2I if the file has it (an LC29H's, which has both
    //   bands), else B1C's C1P, C1X (C1B, C1C): whichever the file's
    //   receiver tracks (a rover's file, whose base is then asked for it)
    enum class BdsL1{Either,B1C,B1I};
    BdsL1 bds_l1=BdsL1::Either;
    //(after open) the frequency of the BeiDou band 1 the file gives (Hz):
    //B1I's 1561.098e6 or B1C's 1575.42e6, NAN if it has neither
    double bds_l1_freq=NAN;
    //(the last epoch's flag: 0 normal, 1 a receiver restart (power failure).
    //The observations that follow a restart carry the receiver's own reset
    //state: the LC29H's codes in particular are collectively metres out for
    //some minutes after one, and the caller may want to set the epoch's
    //arcs and weights from that knowledge)
    int last_flag=0;

    //(after open) the RINEX observation code next() gives a system's band
    //(1, or 2 the second band of band2) and kind ('C' code, 'L' phase) from:
    //"C1C", "L2W", "L5X"... The attribute chosen for the whole file, which
    //the products' biases are looked up by (the IGS's OSBs are per
    //attribute: C5Q and C5X differ). Empty if the file hasn't that column
    std::string obs_code(char system,int band,char kind) const;

    double approx_xyz[3]={0,0,0};//APPROX POSITION XYZ (0 if none)
    double interval=0;           //INTERVAL (0 if none)
    //(the header's station for PPP: MARKER NAME, the antenna's type and
    //radome as ANTEX has them ("TRM57971.00 NONE", from ANT # / TYPE), and
    //the antenna reference point's height, east and north above the marker
    //(m, ANTENNA: DELTA H/E/N))
    std::string marker_name;
    std::string antenna_type;
    double antenna_delta[3]={0,0,0};

private:
    FILE *f=nullptr;
    //for each system, which fields are C, L, D and S (-1 none) of its L1
    //signal, and (GPS and QZSS) of L1C
    struct Cols
    {
        int n=0;
        int c=-1,l=-1,d=-1,s=-1;
        int c2=-1,l2=-1,d2=-1,s2=-1;
        int bc=-1,bl=-1,bs=-1;   //(the second band's)
    };
    std::map<char,Cols> cols;
    std::map<char,std::vector<std::string>> types_;//(each system's SYS / # / OBS TYPES)
    std::string pending;     //an epoch line read ahead
    bool read_line(std::string &line);
};

}

#endif
