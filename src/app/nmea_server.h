#ifndef GNSS_NMEA_SERVER_H
#define GNSS_NMEA_SERVER_H

//gnss_receiver --nmea-tcp: NMEA 0183 (4.11) to whoever connects over TCP:
//a phone's or tablet's GIS app (QField 2.6 and later, its TCP receiver),
//another program. A stream out only: what a client sends (QField's NTRIP
//corrections, say) is read and left. On 127.0.0.1, this computer only,
//unless the address says otherwise.
//
//Hardened as the NTRIP caster was (7 December's review): at most
//max_clients connections at once (a new one past that turned away), accept
//paused (100 ms doubling to 2 s) while the process has no descriptors left
//rather than tried again at once, the sockets non-blocking, and every read
//and write in its own thread: send() only queues, under a mutex held for
//the copy, so the receiver never waits on a client. A client max_queued
//bytes behind (past the system's 32 kB buffer for it), or that's taken
//nothing for stall_s while sentences waited for it (its phone gone, or not
//reading), is dropped, and so is one sending far more than a client of
//this would. take_notes() says what the receiver's log should hear
//(clients come and gone, turned away, dropped).

#include <cstddef>
#include <memory>
#include <string>

namespace gnss {

class NmeaServer
{
public:
    struct Settings
    {
        std::string host="127.0.0.1";//an address of this computer's; "*" every address (IPv6's and IPv4's)
        int port=10110;              //(IANA's for NMEA 0183) 0 picks one: port() says which
        int max_clients=8;           //connections at once
        size_t max_queued=64*1024;   //bytes waiting for a client: past it, it's dropped
        double stall_s=30;           //s a client may take nothing while sentences wait for it
        size_t max_in=1<<20;         //bytes a client may send (beyond, it's dropped if it's
                                     //sending over 100 kB/s on average: an RTCM stream is 1-5)
    };

    NmeaServer();
    ~NmeaServer();
    bool start(const Settings &s,std::string &error);
    //(what's queued goes first, for up to half a second: a replay's last
    //positions)
    void stop();
    bool running() const;
    int port() const;
    const Settings &settings() const;
    int clients() const;           //connected now
    long long served() const;      //connections taken since start()
    long long dropped() const;     //dropped for falling behind (or sending too much) since start()
    long long turned_away() const; //turned away for room since start()
    //sentences to every client (queued: the server's thread writes them)
    void send(const std::string &sentences);
    //what the log should hear since the last call, a line each; "" for nothing
    std::string take_notes();

    struct Impl;
private:
    std::unique_ptr<Impl> impl;
};

}

#endif
