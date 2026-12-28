#ifndef GNSS_NTRIP_BASE_H
#define GNSS_NTRIP_BASE_H

//gnss_receiver as an RTCM 3 base station: its observables and ephemerides as
//RTCM (gnss/rtcm3), to an NTRIP caster of its own (ntrip_caster) and/or a
//file. The station's position is what --base gives, else the state's last
//one if the receiver's fixes agree with it (within reuse_m, 5 m, after 60 s
//of them; 30 m until 7 December), else surveyed: the median of the fixes
//over survey_s seconds, then saved in the state folder so it stays where it
//was at the next start. Reused or refused, a warning says so.

#include "compact_link.h"
#include "ntrip_caster.h"
#include "rtcm3.h"
#include "stream_receiver.h"

#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>

namespace gnss {

class NtripBase
{
public:
    struct Settings
    {
        int msm=4;
        int station=0;
        bool eph_gps=true,eph_qzss=true,eph_galileo=true,eph_beidou=false;
        bool caster=false;
        NtripCaster::Settings caster_settings;
        std::string rtcm_filename;       //"" none
        bool have_position=false;        //--base
        double lla[3]={0,0,0};           //degrees, m (ellipsoidal)
        double survey_s=600;
        std::string state_dir;           //"" none
        //(--base-datum-out: the datum its position (--base) is in, said in
        //an RTCM 1029 "datum NAME" every 30 s, and to each caster client as
        //it connects; a name the catalogue knows, its own for it
        //("NZGD2000"). "": WGS84 if its position is its own fixes'
        //(surveyed: no --base), else none sent, as before 9 December)
        std::string datum_out;
        //(--compact-out: the same stream, compact (compact.h), to a radio's
        //serial port (or tcp:, udp:, file:) at the link's pace; "" none)
        std::string compact_out;
        CompactSettings compact;
    };

    NtripBase();
    ~NtripBase();
    bool start(const Settings &s,std::string &error);
    void stop();

    //the stream receiver's hooks (StreamConfig::on_obs, on_nav, on_snapshot)
    void obs(int week,double tow,const std::vector<ObsValue> &obs);
    //(an LC29H's, StreamConfig::on_signals: every signal of both its bands
    //by its RINEX code; the log says which are served, as they first come)
    void signals(int week,double tow,const std::vector<ObsSignal> &obs);
    void nav(const std::vector<Ephemeris> &eph);
    void snapshot(const ReceiverSnapshot &sn);

    std::function<void(const std::string&)> log;
    NtripCaster caster;
    //(m: the saved position reused only if the first minute's fixes are
    //within this of it)
    static constexpr double reuse_m=5.0;
    long long bytes=0;
    bool has_position() const;
    //(--compact-out's, for the status; null if there's none)
    const CompactSender *compact() const {return compact_tx.get();}

private:
    Settings set;
    RtcmBase base;
    std::string datum_said;//(the datum its 1029 says: "" none)
    FILE *file=nullptr;
    std::unique_ptr<CompactSender> compact_tx;
    std::mutex m;
    //(the survey)
    bool candidate=false;
    double cand[3]={0,0,0};
    std::vector<std::array<double,3>> fixes;
    double t_first=NAN;
    //(signals(): the systems' signals served so far; its epochs, whether
    //there's something new to say, and the epoch it was last said)
    std::map<char,std::set<std::string>> served;
    long long served_epochs=0,served_said=-1000;
    bool served_pending=false;
    void send(const std::vector<uint8_t> &by);
    //(the caster's hello, its 1029 at this epoch's time: each epoch, while
    //there's a text to say)
    void hello(int week,double tow);
    void use(const double xyz[3],const std::string &why,bool save);
    void say(const std::string &s){if(log)log(s);}
};

}

#endif
