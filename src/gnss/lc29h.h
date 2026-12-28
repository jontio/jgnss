#ifndef GNSS_LC29H_H
#define GNSS_LC29H_H

//A Quectel LC29H (DA: dual band L1+L5, RTK rover) as the receiver's input
//instead of an SDR: its raw measurements (RTCM 3 MSM7, once a second:
//code, carrier phase, Doppler and C/N0 on both bands) and ephemerides (1019,
//1042, 1044, 1046) go through this receiver's own fixes and RTK, while its
//own position (NMEA GGA, with the same corrections sent to it: its own
//RTK) is shown alongside.
//
//What it tracks: GPS and QZSS L1 C/A and L5 (Q, the pilot), Galileo E1 (C)
//and E5a (Q), BeiDou B1I and B2a (pilot), GLONASS L1 (code only on the DA:
//not used here). Its settings (Quectel's LC29H protocol specification 1.3,
//2024-03-12) are sent every start rather than saved in it: its MSM7 one
//doesn't survive a power cycle (it goes back to MSM4).

#include "rtcm3.h"
#include "serial_port.h"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace gnss {

//---- NMEA

//a sentence: $, the body, *, its checksum (two hex digits), CR LF
std::string nmea_sentence(const std::string &body);
//a sentence's fields (f[0] the address, GNGGA say, without the $): false if
//it isn't one or its checksum is wrong (a sentence without one is taken)
bool nmea_fields(const std::string &line,std::vector<std::string> &f);

//a module's byte stream split into NMEA sentences and RTCM 3 messages (CRC
//good), as they come mixed
class NmeaRtcmSplitter
{
public:
    void push(const uint8_t *data,size_t n);
    //the next one: 1 a sentence (line, without CR LF), 2 an RTCM message
    //(msg, without its frame), 0 none yet
    int next(std::string &line,std::vector<uint8_t> &msg);
    long long sentences=0,messages=0,bad_crc=0,skipped=0;
private:
    std::vector<uint8_t> buf;
    size_t pos=0;
};

//---- the module's own position

struct Lc29hFix
{
    double utc_s=NAN;    //UTC time of day, s (GGA's)
    int quality=0;       //GGA's: 0 none, 1 single, 2 DGNSS, 4 RTK fixed, 5 RTK float, 6 dead reckoning
    double lat=NAN,lon=NAN;//degrees
    double height_msl=NAN; //m
    double geoid_sep=NAN;  //m (the ellipsoid's height is height_msl + geoid_sep)
    int sats=0;
    double hdop=NAN;
    double age=NAN;      //s, its corrections' (RTK, DGNSS)
    int station=-1;      //their base's ID
    //PQTMEPE: its own estimate of its position's error (m), when it came
    //with this position
    double epe_n=NAN,epe_e=NAN,epe_d=NAN;
};
//GGA (any talker) into fix: false if it isn't one
bool lc29h_read_gga(const std::vector<std::string> &f,Lc29hFix &fix);
//RMC (any talker) with a date and a time: its UTC date and time of day (s).
//false if it isn't one or has no date or time (whatever its status, f[2]:
//the caller's to look at)
bool lc29h_read_rmc(const std::vector<std::string> &f,int &year,int &month,int &day,double &utc_s);
//PQTMEPE: false if it isn't one
bool lc29h_read_epe(const std::vector<std::string> &f,double &n,double &e,double &d);

//---- its settings, sent every start, one at a time: each waits for its
//answer ($PAIR001 for PAIR commands, the command's own name for PQTM
//ones) up to 1.5 s, and is sent once more if none comes
class Lc29hSetup
{
public:
    //restart: "cold" (its time, position, almanacs and ephemerides forgotten:
    //$PAIR006), "warm" (its ephemerides: $PAIR005) or "hot" ($PAIR004)
    //first, then its settings; "" none
    explicit Lc29hSetup(const std::string &restart="");
    //what to send now ("": nothing): its body, without $ and checksum
    std::string due(double now);
    //a sentence from the module (its fields): its answers looked for
    void heard(const std::vector<std::string> &f,double now);
    bool done() const {return at>=cmds.size();}
    //what it said
    std::string firmware;    //PQTMVERNO's
    int receiver_mode=-1;    //1 rover, 2 base
    int msm_mode=-2;         //PAIR433: -1 off, 0 MSM4, 1 MSM7
    //what to log (its answers, and the commands it didn't take), taken
    std::vector<std::string> said;
private:
    struct Cmd
    {
        std::string body;
        std::string what;
        double pause=0;      //(s after its answer before the next: a restart's)
    };
    double hold_until=-1e9;
    std::vector<Cmd> cmds;
    size_t at=0;
    int tries=0;
    double sent_at=-1e9;
    bool waiting=false;
    void next(){at++;tries=0;waiting=false;}
};

//---- the link to the module: a serial port, or a recording of one played
//back. A thread reads it, keeping what it reads for take() (and writing
//it to the recording file, if there's one); write() sends to the module
//(corrections, its settings) from any thread
class Lc29hLink
{
public:
    ~Lc29hLink();
    bool open_port(const std::string &port,int baud,std::string &error);
    //a recording (Lc29hLink::record's file): its bytes as fast as they're
    //taken, nothing sent to it
    bool open_replay(const std::string &file,std::string &error);
    //every byte read appended to this file (before start)
    bool record(const std::string &file,std::string &error);
    void start();
    void stop();
    //what's been read since the last take, waiting up to wait_ms for some:
    //false once the input has ended (the recording's end, the port gone)
    //and all of it has been taken
    bool take(std::vector<uint8_t> &out,int wait_ms);
    //to the module (nothing for a recording)
    bool write(const uint8_t *data,size_t n);
    bool send(const std::string &body);
    //corrections (RTCM 3) to it, as they come in pieces: only whole
    //messages are written, so that a command sent meanwhile goes between
    //two, never into one (where its parser took it as the message's rest:
    //live, 3 December, every setting after the caster connected went
    //unanswered and its raw measurements never started). Written by a
    //thread of their own, never the caller's: whatever its port does (slow,
    //stuck, gone), the caster's stream isn't held up for this receiver's
    //own RTK (it was, on Windows, 3 December: the corrections' age climbed
    //and after 20 epochs none was solved). More than 20 s of them waiting:
    //the oldest go
    bool write_rtcm(const uint8_t *data,size_t n);
    long long rtcm_dropped() const {return n_dropped;}
    bool replay() const {return is_replay;}
    //(a port) another baud rate: the module's may not be the one asked for
    bool set_baud(int baud,std::string &error);
    int baud() const {return port.baud();}
    std::string description() const;
    std::string end_reason() const;
    long long bytes_in() const {return n_in;}
    long long bytes_out() const {return n_out;}
private:
    SerialPort port;
    FILE *replay_file=nullptr;
    FILE *rec=nullptr;
    bool is_replay=false;
    std::string what;
    std::thread th;
    std::atomic<bool> quit{false};
    std::mutex m,wm;
    std::condition_variable cv,cv_room;
    std::vector<uint8_t> q;
    std::mutex rm;
    std::vector<uint8_t> rtcm_buf;
    std::thread wth;
    std::mutex om;
    std::condition_variable ocv;
    std::deque<std::vector<uint8_t>> oq;
    size_t oq_bytes=0;
    std::atomic<long long> n_dropped{0};
    void run_writer();
    bool ended=false;
    std::string why_ended;
    std::atomic<long long> n_in{0},n_out{0};
    void run();
};

}

#endif
