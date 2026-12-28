#ifndef GNSS_NTRIP_CASTER_H
#define GNSS_NTRIP_CASTER_H

//gnss_receiver --ntrip-caster: an NTRIP caster with its mountpoint, the
//receiver's own RTCM 3 stream, for NTRIP clients (a phone's NTRIP app,
//RTKLIB's str2str or rtkrcv, another receiver) to connect to straight; and
//with add_mount() more on the same port (--ntrip-relay-mount's: another
//caster's stream passed on, ntrip_relay.h). One user and password for all.
//
//NTRIP 1 and 2. GET / (or a mountpoint it hasn't) gives the sourcetable;
//GET /MOUNT the stream: "ICY 200 OK" and the bytes for version 1, "HTTP/1.1
//200 OK" and chunks for version 2 (a client says Ntrip-Version: Ntrip/2.0).
//With a user and password set a client has to give them (Basic). What a
//client sends after its request (an NMEA GGA, which network RTK casters
//want) is read and left. Its own thread accepts, reads and writes; send()
//only queues. A client more than 1 MB behind is dropped.
//
//Against a flood or a guesser (7 December's review): at most max_clients
//connections at once (the oldest still to send its request closed for a
//new one, else the new one turned away), a request within 15 s, accept
//paused (100 ms to 2 s) while the process has no descriptors left rather
//than retried at once, and each wrong password's refusal held back, 1 s
//doubling to 30 s for each in a row from an address. take_notes() says
//what the receiver's log should hear of these.

#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace gnss {

class NtripCaster
{
public:
    struct Settings
    {
        std::string host;            //"" for every address
        int port=2101;               //0 picks one (port() says which)
        std::string mount="GNSS";
        std::string user,password;   //both empty: anyone can connect
        int max_clients=32;          //connections at once (streaming or still asking)
        int wrong_delay_ms=1000;     //a wrong password's answer held back this long, doubling
                                     //for each in a row from its address, to 30 s at most
        std::string identifier="gnss_receiver";
        std::string format_details;  //the sourcetable's: "1006(10),1074(1),..."
        std::string nav_systems="GPS+GAL+QZS+BDS";
    };

    NtripCaster();
    ~NtripCaster();
    bool start(const Settings &s,std::string &error);
    void stop();
    int port() const;
    int clients() const;        //streaming now
    long long served() const;   //streams started since start()
    //the station's position for the sourcetable (degrees: rounded to 0.01 there)
    void set_position(double lat,double lon);
    //bytes to every client streaming
    void send(const uint8_t *data,size_t n);
    //bytes each client gets first, as its stream starts, before what send()
    //sends from then on (a base's RTCM 1029 saying its datum, so a rover
    //knows it at once rather than at the next one); empty: none
    void set_hello(const std::vector<uint8_t> &by);

    //another mountpoint's sourcetable line (STR), but for its name, its
    //authentication (the caster's), NMEA (0: a GGA is never asked for, nor
    //passed on) and its bit rate (measured)
    struct MountInfo
    {
        std::string identifier,format="RTCM 3.3",format_details,carrier="1",nav_systems,network="gnss_receiver",country;
        double lat=NAN,lon=NAN;  //(degrees: rounded to 0.01 there; NaN 0.00)
        std::string generator="gnss_receiver",misc;
    };
    //another mountpoint on this port, after start(): its number for the
    //calls below (1, 2 ...; the caster's own, Settings::mount, is 0), -1 if
    //the name is empty, has a character a mountpoint can't, or is taken.
    //Its clients give the same user and password as the caster's own
    int add_mount(const std::string &name,const MountInfo &info);
    void set_mount_info(int mount,const MountInfo &info);
    //bytes to that mountpoint's clients streaming; with hello, that becomes
    //its clients' first bytes from then on (set_hello's), in the same step:
    //no client between the two gets the one without the other
    void send(int mount,const uint8_t *data,size_t n,const std::vector<uint8_t> *hello=nullptr);
    void set_hello(int mount,const std::vector<uint8_t> &by);
    int clients(int mount) const;   //streaming now from that mountpoint
    long long served(int mount) const;
    //the mountpoints' names, the caster's own first
    std::vector<std::string> mounts() const;
    //the sourcetable as it is (with ENDSOURCETABLE)
    std::string sourcetable() const;
    //what the log should hear since the last call (wrong passwords, a
    //flood turned away, descriptors run out), a line each; "" for nothing
    std::string take_notes();
    //connections closed or turned away for room since start(); connections open now
    long long turned_away() const;
    int connections() const;

    struct Impl;
private:
    std::unique_ptr<Impl> impl;
};

//(Basic authentication's base64, for the tests and the push to a caster)
std::string base64_encode(const std::string &s);
std::string base64_decode(const std::string &s);

}

#endif
