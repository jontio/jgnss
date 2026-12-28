#ifndef GNSS_COMPACT_LINK_H
#define GNSS_COMPACT_LINK_H

//The compact correction stream (compact.h) over a link: a one-way radio's
//serial port (a transparent LoRa module: bytes in at the base come out of
//every listening module), or for tests a TCP connection, UDP datagrams or a
//file.
//
//  serial:PORT[@BAUD]   /dev/ttyUSB0@9600, COM5@9600 (BAUD 9600 if not given)
//  tcp:HOST:PORT        the base connects and sends; a rover connects and reads
//  tcp::PORT            the base listens and sends to every client
//  udp:HOST:PORT        the base sends datagrams there; udp::PORT a rover listens
//  file:PATH            the base appends; a rover reads it (a recording)
//
//The base's packets go out no faster than the link's capacity (CompactSettings::
//rate, bytes a second), so a module's buffer never overflows; a rover's
//bytes are decoded as they come.

#include "compact.h"
#include "serial_port.h"

#include <atomic>
#include <chrono>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace gnss {

struct CompactLinkSpec
{
    std::string kind;        //serial, tcp, udp, file
    std::string port;        //(serial) its name
    int baud=9600;
    std::string host;        //(tcp, udp) "" with listen
    int tcp_port=0;
    bool listen=false;
    std::string path;        //(file)
    std::string text;        //as given
};
//false (and error) if it isn't one of the forms above
bool compact_link_parse(const std::string &s,CompactLinkSpec &out,std::string &error);

//the base's: its RTCM 3 in, the compact stream out at the link's pace
class CompactSender
{
public:
    CompactSettings set;
    std::function<void(const std::string&)> log;
    CompactSender()=default;
    CompactSender(const CompactSender&)=delete;
    CompactSender &operator=(const CompactSender&)=delete;
    ~CompactSender();
    bool start(const CompactLinkSpec &spec,std::string &error);
    void stop();
    //the base's RTCM 3 frames as it sends them (any thread)
    void push(const uint8_t *data,size_t n);
    struct Status
    {
        std::string link,state;
        double rate=0;          //the capacity set (bytes a second, 0 unlimited)
        int packet=0;           //bytes a packet at most
        int every=1;            //an epoch every this many s
        double refresh_s=10;
        bool whole=false;       //each epoch sent whole
        bool fits=true;         //the link carries the base's stream
        double bytes_per_s=0;   //sent over the last minute or so
        long long packets=0,bytes=0,epochs_in=0,epochs_sent=0;
        size_t queued=0;        //bytes waiting for the link
        long long dropped=0;    //packets dropped having waited 30 s for the link
        int clients=-1;         //(tcp::PORT) connected now
    };
    Status status() const;
private:
    CompactLinkSpec spec;
    CompactEncoder enc;
    SerialPort serial;
    FILE *file=nullptr;
    long long sock=-1,listener=-1;
    std::vector<long long> clients;
    std::thread th;
    std::atomic<bool> run{false};
    mutable std::mutex m;
    std::deque<std::vector<uint8_t>> q;
    std::deque<double> q_t;      //(when each was made)
    size_t q_bytes=0;
    long long dropped=0;         //(waited too long for the link: dropped)
    long long sent_packets=0,sent_bytes=0;
    std::string state;
    std::deque<std::pair<double,long long>> recent;//(time, bytes) for the rate
    void loop();
    bool write_out(const std::vector<uint8_t> &p);
};

//a rover's: the link's bytes in, RTCM 3 frames out
class CompactReceiver
{
public:
    std::function<void(const std::vector<uint8_t>&)> on_rtcm;
    //(after bytes are decoded: the base's epoch interval as it comes, s)
    std::function<void(int every)> on_every;
    std::function<void(const std::string&)> log;
    CompactReceiver()=default;
    CompactReceiver(const CompactReceiver&)=delete;
    CompactReceiver &operator=(const CompactReceiver&)=delete;
    ~CompactReceiver();
    bool start(const CompactLinkSpec &spec,std::string &error);
    void stop();
    //(tests, files) bytes in directly
    void push(const uint8_t *data,size_t n);
    struct Status
    {
        std::string link,state;
        bool connected=false;
        long long bytes=0,packets=0,lost=0,bad_crc=0,epochs=0,partial=0;
        double age_s=-1;        //since the last packet (s; -1 none yet)
        bool joined=false;      //configuration, roster, position and a whole epoch
        int every=0;            //the base's epoch interval as it comes (s)
        double cells_pct=0;     //cells decoded of those sent (%)
    };
    Status status() const;
private:
    CompactLinkSpec spec;
    CompactDecoder dec;
    SerialPort serial;
    long long sock=-1;
    std::thread th;
    std::atomic<bool> run{false};
    mutable std::mutex m;
    bool connected=false;
    std::string state;
    std::chrono::steady_clock::time_point last;
    bool have_last=false;
    long long last_packets=0;
    void loop();
};

}

#endif
