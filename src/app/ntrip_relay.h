#ifndef GNSS_NTRIP_RELAY_H
#define GNSS_NTRIP_RELAY_H

//gnss_receiver --ntrip-relay-mount: the corrections its NTRIP client gets
//(LINZ's PositioNZ-RT, say) passed on as they come, by a mountpoint of its
//own caster (--ntrip-caster), to any number of clients: one login to the
//upstream caster for several rovers.
//
//What's passed on is the upstream's RTCM 3 as it came, whole frames only
//(their CRCs checked; bytes that aren't one dropped), so a client starts on
//a frame however it joins. Each client first gets the station's last
//position (1005 or 1006), antenna (1033, 1007, 1008), datum (1029 "datum
//NAME") and GLONASS biases (1230), so it has them at once rather than at
//the next ones. A rover on the relay isn't talking to the upstream, so it
//can't know its datum by its address (LINZ's: NZGD2000): Settings::datum,
//the datum as this receiver knows it, goes to each client first as a 1029
//"datum NAME" of its own, unless the upstream sends one, which is passed
//on as it came and ours never added.
//
//The upstream's login is never passed on: the clients give the caster's
//own user and password (one set for its mountpoints), and a GGA a client
//sends is never passed up (single base upstreams only, as LINZ's are).
//
//Its sourcetable line is the upstream's (asked for without a login), else
//made from the stream: its 1005/1006's position and the messages as they
//come.

#include "ntrip_caster.h"
#include "rtcm3.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace gnss {

class NtripRelay
{
public:
    struct Settings
    {
        std::string mount;          //the caster's mountpoint for it
        //(the upstream: its sourcetable line asked for, without a login)
        std::string host;
        int port=2101;
        std::string upstream_mount;
        bool ask_table=true;
        //the upstream's datum as this receiver knows it (a name gnss/datums.h's
        //catalogue knows: NZGD2000 for LINZ's, else --base-datum's), said
        //to each client first in a 1029 "datum NAME" unless the upstream
        //says its own; "" none
        std::string datum;
    };
    explicit NtripRelay(NtripCaster &caster);
    ~NtripRelay();
    //(the caster started first) its mountpoint added
    bool start(const Settings &s,std::string &error);
    void stop();
    //the upstream's bytes as they come (the NTRIP client's thread)
    void push(const uint8_t *data,size_t n);
    int mount() const {return mount_k;}
    int clients() const;
    long long frames() const;
    long long bytes() const;
    long long skipped() const;
    //(the upstream has said its own datum, a 1029 "datum NAME": ours isn't added)
    bool upstream_datum() const;
    std::function<void(const std::string&)> log;

private:
    NtripCaster &caster;
    Settings set;
    int mount_k=-1;
    mutable std::mutex m;
    RtcmReader rr;
    long long n_frames=0,n_bytes=0;
    //(the frames each client gets first, by message type, the last of each)
    std::map<int,std::vector<uint8_t>> kept;
    int station=0;
    double lat=NAN,lon=NAN;
    std::string their_datum;     //(the upstream's 1029 "datum NAME"'s NAME: "" none yet)
    bool their_datum_said=false;
    //(the messages seen: the first and last time and how many, for the
    //sourcetable line made from the stream)
    struct Seen
    {
        std::chrono::steady_clock::time_point first,last;
        long long n=0;
    };
    std::map<int,Seen> seen;
    bool two_bands=false;        //(an MSM with a signal off L1: carrier 2)
    std::chrono::steady_clock::time_point info_said;
    //(the upstream's own sourcetable line, when it's come)
    bool have_line=false;
    NtripCaster::MountInfo line;
    std::thread th;
    std::atomic<bool> quit{false};
    std::vector<uint8_t> hello_now() const;
    NtripCaster::MountInfo info_now() const;
    void say(const std::string &s){if(log)log(s);}
};

}

#endif
