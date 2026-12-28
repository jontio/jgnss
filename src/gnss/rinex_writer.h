#ifndef GNSS_RINEX_WRITER_H
#define GNSS_RINEX_WRITER_H

#include "ephemeris.h"
#include "types.h"

#include <cstdio>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace gnss {

//RINEX 3.04 navigation file of the ephemerides in a store. BeiDou's from
//B-CNAV1 have a semi-major axis rate and a mean motion rate RINEX 3's BeiDou
//record (B1I's D1 form) hasn't: they go in its spare fields, which this
//receiver reads back (the state) and other programs don't. fit_beidou (the
//--nav-out file, for anyone) writes their D1 form instead, the orbit fitted
//(ephemeris_fit.h), with header comments saying so; and a GPS or QZSS
//satellite's CNAV-2 ephemerides, if it has no LNAV ones (QZS-1R, QZS-6 and
//QZS-7 send no C/A), fitted to LNAV's form (lnav_of_cnav2)
bool write_rinex3_nav(const std::string &filename,const EphemerisStore &store,std::string &error,bool fit_beidou=false);

//RINEX 4.02 navigation file of the ephemerides in a store, each as its own
//message type: GPS and QZSS LNAV, Galileo INAV, BeiDou CNV1 (B1C's B-CNAV1,
//its rates, group delays and accuracy indices as they were) or D1/D2 (B1I's,
//from a nav file); and the ionospheres (Klobuchar, NeQuick G, BDGIM) and time
//offsets (GPUT, GAUT, GAGP, BDUT, BDGP, BDGA) as ION and STO records. Their
//transmission times are when they were sent, if known
bool write_rinex4_nav(const std::string &filename,const EphemerisStore &store,std::string &error);

//one observation of one signal of one satellite at an epoch: the system's
//L1 signal's (GPS's and QZSS's C/A, Galileo's E1-C, BeiDou's B1C pilot), or
//GPS's and QZSS's L1C pilot's (l1c: its carrier phase aligned to C/A's, a
//quarter cycle on, as RINEX has it). A satellite can have one of each
struct ObsValue
{
    SatId sat;
    double C=NAN;  //pseudorange (m)
    double L=NAN;  //carrier phase (cycles)
    double D=NAN;  //Doppler (Hz)
    double S=NAN;  //C/N0 (dB-Hz)
    int lli=0;     //loss of lock indicator for L (bit 0 lost lock, bit 1 half cycle not resolved)
    bool l1c=false;
};

//RINEX 3.04 observation file, written an epoch at a time (C1C L1C D1C S1C
//for GPS L1 C/A and Galileo E1-C, C1P L1P D1P S1P for BeiDou B1C's pilot;
//with l1c, GPS and QZSS have C1L L1L D1L S1L for L1C's pilot too, on the
//same line as C/A's). A satellite's L1C phase is aligned to its C/A's
//(RINEX 3.04 Table A23: +1/4 cycle, done by the receiver)
class RinexObsWriter
{
public:
    bool l1c=false;//(set before the first epoch: it's in the header)
    ~RinexObsWriter();
    bool open(const std::string &filename,const double approx_xyz[3],double interval,std::string &error);
    //GPS time of the epoch from the receiver clock
    void write_epoch(int week,double tow,const std::vector<ObsValue> &obs);
    //the header's APPROX POSITION XYZ, written over the one from open (the
    //position the run started from) once the run's own is known (files:
    //a pipe can't go back)
    void set_approx_position(const double xyz[3]);
    void close();
    bool is_open() const {return f!=nullptr;}

private:
    FILE *f=nullptr;
    bool header_done=false;
    double xyz[3]={0,0,0};
    long approx_at=-1;//where its line is in the file
    double interval=1;
    void header(int week,double tow);
};

//one observation of one signal for the daily files: RINEX's code it belongs
//to ("1C","5Q","2I","5P"...: C1C is code "1C"), its values and its
//loss-of-lock indicator (bit 0 lost lock since the last epoch written; bit 1
//its half cycle isn't known)
struct ObsSignal
{
    SatId sat;
    std::string code;
    double C=NAN,L=NAN,D=NAN,S=NAN;
    int lli=0;
};

//RINEX 3.05 daily observation files: a new file at 00:00 GPS time, IGS's
//long name SSSSMRCCC_R_yyyyddd0000_01D_NNS_MO.rnx (SSSS the marker's four
//characters, M the monument's digit, R the receiver's, CCC the country's).
//The header's marker, antenna (unknown allowed), its deltas and the receiver
//come from settings; the observation types are given per system, and each
//epoch writes each satellite's signals in their order, the fields it hasn't
//blank. An epoch flag of 1 marks a restart of the receiver's front end (a
//power failure between this epoch and the last: an LC29H module's).
//A day's file that's there already (the receiver stopped and started again
//during the day) is appended to when its header is this run's (the same
//version, observation types, marker, antenna and its deltas, receiver type
//and interval; the run's date, APPROX POSITION and receiver version aside):
//an incomplete last epoch (a crash mid-write) is cut off first, the header
//kept as it is (TIME OF LAST OBS is optional and never written, so nothing
//in it goes stale), and the first epoch written flagged 1, a restart. A
//file whose header isn't (the settings changed), or whose last epoch isn't
//before this run's first, is kept: renamed to its name plus .part1 (.part2
//...), and a new file started. Each is said through log
class DailyObsWriter
{
public:
    std::string marker="GNSS";   //(4 characters, padded; the long name's SSSS)
    char marker_number='0';      //(the long name's M: changes when the antenna moves)
    bool marker_number_given=false;//(MARKER NUMBER in the header only when so)
    char receiver_number='0';    //(the long name's R: 0 the LC29H, 1 the SDR)
    std::string country="XXX";   //(the long name's CCC: [A-Z0-9], Windows-safe)
    std::string antenna;         //(ANT # / TYPE's type: UNKNOWN when empty)
    double ant_delta[3]={0,0,0}; //(H, E, N, m)
    std::string receiver="gnss_receiver";//(REC # / TYPE / VERS's type)
    std::string receiver_version;        //(and its version)
    //(another type the same receiver writes, a file of which is still this
    //run's to append to: the LC29H's is the input's type until the module
    //has said its model, then LC29H(DA))
    std::string receiver_alt;
    //(the position to write as APPROX POSITION XYZ when a file's opened: the
    //receiver's, when it has one; 0 otherwise)
    double approx[3]={0,0,0};
    //(per system: its observation types in the order to write them, "C1C",
    //"L1C", "D1C", "S1C"... A satellite's ObsSignal with code "1C" fills the
    //C1C, L1C, D1C and S1C fields)
    std::map<char,std::vector<std::string>> types;
    //(a line for the receiver's log: an existing file appended to, its
    //incomplete epoch cut, or kept under another name)
    std::function<void(const std::string &)> log;
    bool open(const std::string &dir,double interval,std::string &error);
    void write(int week,double tow,const std::vector<ObsSignal> &obs,int epoch_flag=0);
    void close();
    bool is_open() const {return f!=nullptr;}
    std::string filename() const {return path;}
    ~DailyObsWriter();
private:
    std::string dir,path;
    double interval=30;
    long long day=-1;
    //(a day whose file couldn't be kept: nothing written to it this run)
    long long dead_day=-1;
    //(the next epoch is the first appended to an existing file: flagged 1)
    bool restart_next=false;
    FILE *f=nullptr;
    void open_day(int week,double tow);
    std::string header_text(int y,int mo,int dd,int h,int mi,double s,const std::string &mk) const;
    void say(const std::string &m) const {if(log)log(m);}
};

}

#endif
