#ifndef GNSS_SP3_H
#define GNSS_SP3_H

//SP3: the satellites' precise positions (ECEF, m) and clocks (s) every 5 or
//15 minutes. Read for the day; a time's position by 10-point Lagrange on the
//nearest epochs (the clock linearly), which is what IGS's own analysis uses
//for these intervals.

#include "types.h"

#include <map>
#include <string>
#include <vector>

namespace gnss {

class Sp3Reader
{
public:
    //(the file: the '##' week, the epochs and each satellite's 'P' records.
    //A record that can't be a position is left out and said in warnings():
    //SP3's "bad or absent" 0 0 0, a number that isn't finite, a radius no
    //GNSS orbit has (outside 10,000 to 50,000 km), a time that doesn't move
    //on from the satellite's last. One such record once failed a whole day
    //(G04's zero record at 12:00 one day, interpolated through, made the
    //normal equations singular); now only that record goes. The clock column
    //of a record that is kept may still be "no clock" (999999.999999 us or
    //not finite): at() gives NAN then)
    bool read(const std::string &filename,std::string &err);
    //(what read() left out, one line a satellite, e.g. "G04: 1 bad or absent
    //position left out (2026-11-14 12:00)")
    const std::vector<std::string> &warnings() const {return warn;}
    size_t satellites() const {return d.size();}
    std::vector<SatId> satellite_ids() const
    {
        std::vector<SatId> v;
        for(const auto &kv:d)v.push_back(kv.first);
        return v;
    }
    //(GPS time of the first and last epochs, in absolute seconds)
    double first() const {return t0;}
    double last() const {return t1;}
    bool has(const SatId &sat) const {return d.count(sat)&&!d.at(sat).t.empty();}
    //(position (m) and clock (s) at GPS week and time of week: false outside
    //the file's span for that satellite, and inside a gap of its records
    //longer than two of the file's intervals (one missing record is
    //bridged; an hour's absence isn't). The 10 points are the nearest the
    //time has, shifted inward at the file's ends rather than cut: at a
    //15-minute file's last quarter hour 6 one-sided points were metres out,
    //10 are millimetres)
    bool at(const SatId &sat,int week,double tow,double pos[3],double &clk) const;
    //(the epochs' spacing, s: 300 or 900)
    double interval() const {return dt;}
private:
    struct Series
    {
        std::vector<double> t;   //(absolute GPS seconds)
        std::vector<double> x,y,z,c;
    };
    std::map<SatId,Series> d;
    double t0=NAN,t1=NAN,dt=NAN;
    std::vector<std::string> warn;
};

}

#endif
