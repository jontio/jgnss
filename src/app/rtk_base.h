#ifndef GNSS_RTK_BASE_H
#define GNSS_RTK_BASE_H

//The base station for the receiver's RTK (StreamConfig::base_feed): its
//RTCM 3 as it comes (an NTRIP client's stream), or recorded (an RTCM file, or
//RINEX 3 obs files such as GeoNet's), into a BaseFeed. Its antenna's
//position is 1006's antenna reference point (or the RINEX header's mark plus
//its ANTENNA: DELTA H), unless it's given.

#include "rtcm3.h"
#include "rtk.h"

#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace gnss {

//an RTCM epoch's L1-band observables, as RTK takes them (l1c: GPS's and
//QZSS's L1C too, RtkObs::l1c, for RtkL1c)
RtkEpoch rtk_epoch_of(const RtcmEpoch &ep,bool l1c=false);

//the GPS week and time of week now, by the system clock
void gps_time_now(int &week,double &tow);

class RtcmToBase
{
public:
    //name: the station's name to show (the mount point's); base_xyz: its
    //antenna if given (ECEF, else null: 1006's)
    RtcmToBase(std::shared_ptr<BaseFeed> feed,const std::string &name,const double *base_xyz,std::function<void(const std::string&)> log=nullptr);
    //the stream's bytes as they come (any thread, one at a time)
    void push(const uint8_t *data,size_t n);
    //(before the first bytes) BeiDou's B1I for the rover's, not B1C: an
    //LC29H rover's (RtcmEpochs::bds_b1i)
    void set_bds_b1i(bool b);
    //(before the first bytes) GPS's and QZSS's L1C too (rtk_epoch_of)
    void set_l1c(bool b);
    long long epochs() const;
private:
    std::shared_ptr<BaseFeed> feed;
    std::string name;
    bool have_xyz=false;
    double xyz[3]={0,0,0};
    std::function<void(const std::string&)> log;
    mutable std::mutex m;
    RtcmReader rr;
    RtcmEpochs re;
    long long n_epochs=0;
    bool said=false;
    //(the station as it was last said, its MSMs' station ID: another
    //station, or one moved, starts every arc again)
    double said_xyz[3]={0,0,0};
    int said_id=-1,msm_id=-1;
    bool said_no_position=false;
    //(an ANTEX file given, BaseFeed::antex: the position waits for its 1033,
    //the antenna's type, until pending_epochs base epochs after it, so RTK
    //starts with the antenna's calibration, or without it, and never has it
    //change once going. LINZ's 1033 comes 4 s before its 1006, every 10 s)
    static constexpr long long pending_epochs=12;
    //(m: a 1005/1006 within this of the position established is the same;
    //its 0.1 mm resolution, a station's own reported position steady to mm)
    static constexpr double pin_m=0.02;
    bool pending=false;
    long long pos_epoch=-1;
    bool l1c=false;
    void station();
    //(RTCM 1029: the datum the base says, into the feed (BaseFeed::said_datum),
    //said in the log once, and again only if it says another (8 lines at
    //most); a "datum NAME" with a NAME not known said once; any other text
    //(another caster's) never)
    std::string datum_seen;
    int datum_lines=0;
    bool unknown_said=false;
    void datum();
};

//(the log's words for a datum the base says: "the base says its positions
//are in NZGD2000 (RTCM 1029)", and if set_datum's stands, that it does;
//said, BaseFeed::said_datum's answer; kept, the datum that stands)
std::string base_datum_words(const std::string &said_name,int said,const std::string &kept);

//a recorded base, all its epochs into the feed (its queue unlimited, for a
//recording's whole length): RINEX 3 obs files one after another, or an RTCM
//file. False if none could be read. l1c: GPS's and QZSS's L1C too
//(rtk_epoch_of)
bool load_base_files(const std::vector<std::string> &obs_files,const std::string &rtcm_file,BaseFeed &feed,const double *base_xyz,
                     std::string &error,std::function<void(const std::string&)> log=nullptr,bool bds_b1i=false,bool l1c=false);

}

#endif
