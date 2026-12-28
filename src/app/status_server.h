#ifndef GNSS_STATUS_SERVER_H
#define GNSS_STATUS_SERVER_H

//gnss_receiver --gui-port: a TCP server that sends what the receiver is
//doing to whoever connects (jgnss, a script), a JSON message a line
//(gui/PROTOCOL.md), and takes commands back the same way. Its own thread
//accepts, reads and writes; send_* only queue (from any thread). A client
//that doesn't keep up (over a megabyte queued) is dropped.

#include "compact_link.h"
#include "stream_receiver.h"

#include <atomic>
#include <functional>
#include <memory>
#include <string>

namespace gnss {

//(--nmea-tcp's server, for the snapshot's nmea_tcp: clients -1, none)
struct NmeaTcpStatus
{
    int clients=-1;            //connected now
    std::string listen;        //the address it listens on ("*" every address)
    int port=0;
    long long served=0;        //connections taken since the start
    long long dropped=0;       //dropped for falling behind
};
//(--ntrip-caster's, for the snapshot's ntrip_caster: port -1, none)
struct CasterStatus
{
    int port=-1;
    struct Mount
    {
        std::string name;
        int clients=0;             //streaming now
        long long served=0;        //streams started this run
        bool relay=false;          //(--ntrip-relay-mount's: the corrections passed on)
    };
    std::vector<Mount> mounts;     //(the caster's own first)
    //(the relay's: its upstream, HOST:PORT/MOUNT (no login), its NTRIP
    //client's state, and the RTCM frames passed on)
    std::string upstream;
    bool upstream_connected=false;
    long long upstream_bytes=0;
    std::string upstream_state;
    long long relay_frames=0;
};
//(the compact radio link's, for the snapshot's radio_out (a base's
//--compact-out) and radio_in (a rover's --compact-in): off, left out)
struct CompactStatus
{
    bool out=false,in=false;
    CompactSender::Status tx;
    CompactReceiver::Status rx;
    //(radio_out's source: "base", our own base station's measurements, or
    //"corrections", the NTRIP client's (--compact-from corrections): its
    //mount point, and the signals sent, "rover" or "all")
    std::string source="base",from,signals;
};
//the JSON for a snapshot (one line, no newline). input_lost and
//input_behind: samples the SDR lost and that were dropped (-1 if not known)
std::string snapshot_json(const ReceiverSnapshot &sn,long long input_lost=-1,long long input_behind=-1,const NmeaTcpStatus &nmea_tcp=NmeaTcpStatus(),
                          const CasterStatus &caster=CasterStatus(),const CompactStatus &compact=CompactStatus());
//and for a position given out (StreamConfig::on_fix): the snapshot's
//times, its fix, and RTK's solution (no satellites, base or state)
std::string fix_json(const ReceiverSnapshot &sn);
//and for a log line, and the hello a client gets when it connects
std::string log_json(double t,const std::string &text);
std::string hello_json(const std::string &input,double fs,const std::string &args);

class StatusServer
{
public:
    StatusServer();
    ~StatusServer();
    //listen on host:port (port 0 picks one: port() says which)
    bool start(const std::string &host,int port,std::string &error);
    void stop();
    int port() const;
    int clients() const;
    //what a client gets first when it connects
    void set_hello(const std::string &json);
    //to every client (a line each; the newline is added)
    void send(const std::string &json);
    //a command line a client sent (from the server's thread)
    std::function<void(const std::string &line)> on_command;

    struct Impl;
private:
    std::unique_ptr<Impl> impl;
};

}

#endif
