#ifndef GNSS_RINEX_CLK_H
#define GNSS_RINEX_CLK_H

//RINEX clock files: each satellite's (AS) and receiver's (AR) clock bias in
//seconds every 30 s (or 5 min), linearly interpolated between.

#include "types.h"

#include <map>
#include <string>
#include <vector>

namespace gnss {

class RinexClockReader
{
public:
    //(a record that can't be a clock is left out and said in warnings(): a
    //value that isn't finite, a satellite's beyond 10 ms (no GNSS clock is
    //near it: an exponent cut off once made one 0.65 s and failed the day),
    //a time that doesn't move on from the series' last, a line too short to
    //hold its fields)
    bool read(const std::string &filename,std::string &err);
    //(a satellite's clock (s) at GPS week and time of week: false outside the
    //file's span for it, and inside a gap of its samples longer than three
    //of its intervals (one or two missing samples are bridged; WUM's day 315
    //has a real 330 s gap, which bridged linearly was up to 0.2 m out))
    bool at(const SatId &sat,int week,double tow,double &clk) const;
    //(a receiver's, by the AR record's name; its clk is its clock's distance
    //from GPS time, s)
    bool at_receiver(const std::string &name,int week,double tow,double &clk) const;
    bool has(const SatId &sat) const {return sat_.count(sat)&&!sat_.at(sat).t.empty();}
    size_t satellites() const {return sat_.size();}
    //(the satellites' first and last sample times, absolute GPS seconds)
    double first_time() const {return first_;}
    double last_time() const {return last_;}
    //(the header's antenna model, SYS / PCVS APPLIED's file name, e.g.
    //"IGS20_2444.ATX" or "igs20_2444.atx"; empty when it says none)
    const std::string &pcv_model() const {return pcv_;}
    const std::vector<std::string> &warnings() const {return warn_;}
    //(bridge every gap, as the reader did before 7 December 2026: for the
    //harness's comparisons only)
    bool bridge_gaps=false;
private:
    struct Series
    {
        std::vector<double> t,c;
        double dt=0;   //(the series' own sampling: its smallest step)
    };
    std::map<SatId,Series> sat_;
    std::map<std::string,Series> rec_;
    double first_=NAN,last_=NAN;
    std::string pcv_;
    std::vector<std::string> warn_;
};

}

#endif
