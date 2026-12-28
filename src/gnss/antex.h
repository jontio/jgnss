#ifndef GNSS_ANTEX_H
#define GNSS_ANTEX_H

//ANTEX (igs20.atx): the satellites' and the calibrated receiver antennas'
//phase centre offsets (PCO) and variations (PCV) per frequency band. The
//satellites are by PRN, each with its validity span (an SVN has several over
//the years); a receiver antenna by its type ("TRM57971.00 NONE"). The PCVs
//are mm in the file, m here; a NOAZI row only, or azimuth rows too.

#include "types.h"

#include <map>
#include <string>
#include <vector>

namespace gnss {

struct AntexBand
{
    double pco[3]={0,0,0};   //(N, E, U, m)
    double zen1=0,zen2=90,dzen=5;
    std::vector<double> noazi;//(m, zen1..zen2)
    std::map<double,std::vector<double>> az;//(azimuth deg: values, m)
};

struct AntexEntry
{
    std::string type,serial,svn;
    bool receiver=false;
    double from=-1e30,until=1e30;//(absolute GPS seconds)
    std::map<std::string,AntexBand> band;//("G01","G02","E01"...)
    //(a number in the entry that can't be one: the entry isn't used)
    bool bad=false;
    //(the PCV (m) at a zenith and azimuth (degrees): the NOAZI row when the
    //band has one, else between the two nearest azimuth rows)
    double pcv(const std::string &band_name,double zen_deg,double az_deg) const;
};

class AntexReader
{
public:
    //(an antenna with a number that can't be one in its record (not finite,
    //a zenith grid that isn't one, an offset beyond 5 m or a variation
    //beyond 0.5 m) is left out and said in warnings(): a NaN in G01's DZEN
    //once reached the position and crashed gnss_ppp. A satellite left out so
    //has no entry, and the estimator leaves it out too)
    bool read(const std::string &filename,std::string &err);
    //(a satellite's entry covering GPS week and time of week; nullptr if none
    //does: a PRN whose entries have all expired has been given to a new
    //satellite the file doesn't know yet, whose offsets aren't the retired
    //one's (G13's ionosphere-free z offset differs by 0.6 m), so the retired
    //one's last entry isn't used for it)
    const AntexEntry *satellite(const SatId &sat,int week,double tow) const;
    //(a receiver antenna's: type as ANTEX writes it, spaces trimmed, e.g.
    //"TRM57971.00 NONE")
    const AntexEntry *receiver(const std::string &type) const;
    size_t size() const {return entries.size();}
    size_t satellite_entries() const {return n_sat;}
    //(the file ended outside an antenna's record: a file cut short ends
    //inside one)
    bool complete() const {return complete_;}
    //(the file's own version: the newest GPS week in its header's update
    //log ("week 2447 GLONASS constellation change"), 0 when it has none)
    int week() const {return week_;}
    const std::vector<std::string> &warnings() const {return warn;}
    //(the band a receiver antenna's calibration is taken from for BAND:
    //BAND itself when the entry has it, else the IGS convention's
    //substitute, as PRIDE PPP-AR and RTKLIB take it: a band near L1 (E01,
    //C01, C02, J01, R01) from GPS L1 (G01), every other (G05, E05, E06, E07,
    //E08, C05, C06, C07, C08, J02, J05, J06, R02) from GPS L2 (G02), and
    //GPS L5 from L2. Empty when neither is there. 336 of igs20's 512
    //receiver antennas have no L5 calibration: applying L1's alone for an
    //L1/L5 pair moved a station's height 62 mm, silently)
    static std::string receiver_band(const AntexEntry &e,const std::string &band);
    //(the newest "week NNNN" of a file's header without reading it all:
    //for the cached file's version; 0 when none)
    static int file_week(const std::string &filename);
    //(one receiver antenna's entry, by its type as receiver() takes it, the
    //rest of the file skipped: an RTK base's, named by its RTCM 1033 or its
    //RINEX header, without keeping igs20.atx's 60 MB of calibrations. False,
    //err saying why, if the file can't be read or hasn't that type)
    static bool read_receiver(const std::string &filename,const std::string &type,AntexEntry &out,std::string &err);
private:
    //(only: a receiver type, squashed, the one entry kept; empty: all)
    bool read_only(const std::string &filename,std::string &err,const std::string &only);
    std::vector<AntexEntry> entries;
    std::map<std::string,std::vector<size_t>> sat_index;//(PRN "G01"/"J01": its entries)
    size_t n_sat=0;
    bool complete_=false;
    int week_=0;
    std::vector<std::string> warn;
};

}

#endif
