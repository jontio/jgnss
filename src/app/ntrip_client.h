#ifndef GNSS_NTRIP_CLIENT_H
#define GNSS_NTRIP_CLIENT_H

//An NTRIP client: a base station's RTCM 3 from a caster (LINZ's
//PositioNZ-RT, say), on a thread of its own.
//
//It asks for the mount point with NTRIP 2 (HTTP/1.1, chunked) and, if the
//caster won't, NTRIP 1 (ICY 200 OK), with Basic authentication. The bytes
//go to on_data as they come (and to a file, to replay). It connects again
//when the stream stops for 30 s or the connection goes, waiting 2, 4, 8 ...
//60 s; after a refusal (wrong user or password, no such mount) 5 minutes.
//With send_gga it sends where the receiver is (a GGA) every 10 s, for
//casters whose mounts need it (a network's virtual reference stations);
//LINZ's single stations don't.
//
//The password is never logged.

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace gnss {

class NtripClient
{
public:
    struct Settings
    {
        std::string host;
        int port=2101;
        std::string mount;
        std::string user,password;
        bool send_gga=false;
        std::string record_file;//the raw stream, appended (empty: not)
    };
    explicit NtripClient(const Settings &s,std::function<void(const std::string&)> log=nullptr);
    ~NtripClient();
    //(on the client's thread)
    std::function<void(const uint8_t*,size_t)> on_data;
    void start();
    void stop();
    //where the receiver is, for the GGA (degrees, m above the ellipsoid)
    void set_position(double lat,double lon,double h);
    //status
    bool connected() const;
    long long bytes() const;
    double seconds_since_data() const;//(NAN: none yet)
    std::string state() const;        //"connecting", "connected", "refused: ...", "waiting"

    //a caster's sourcetable: its mounts (STR lines' fields)
    struct Mount
    {
        std::string name,identifier,format,details,carrier,nav_system,network,country;
        double lat=0,lon=0;
        bool nmea=false;   //it needs a GGA
        std::string generator;
        std::string authentication;
    };
    //(stop: set, it gives up within a second)
    static bool sourcetable(const std::string &host,int port,std::vector<Mount> &out,std::string &error,const std::atomic<bool> *stop=nullptr);
    //"HOST[:PORT]/MOUNT"
    static bool parse_target(const std::string &s,std::string &host,int &port,std::string &mount);

    struct Impl;
private:
    std::unique_ptr<Impl> impl;
};

}

#endif
