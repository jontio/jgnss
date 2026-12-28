#ifndef GNSS_RTCM3_H
#define GNSS_RTCM3_H

//RTCM 3.3 (RTCM 10403.3) for a base station, and reading it back.
//
//A frame is 0xD3, 6 zero bits and a 10 bit length, the message (up to 1023
//bytes, its first 12 bits its number) and a CRC-24Q of all that. Fields are
//msb first.
//
//What a base sends here:
//  MSM4 (or MSM7) observables, a message a system an epoch: GPS 1074,
//  Galileo 1094, QZSS 1114, BeiDou 1124 (1077 ... for MSM7). An SDR's: L1
//  only: GPS and QZSS L1 C/A (signal 2, "1C") and with --l1c L1C's pilot
//  (31, "1L", its phase aligned to C/A's, as RINEX's is), Galileo E1-C (2,
//  "1C"), BeiDou B1C's pilot (31, "1P"). An LC29H's: both its bands, GPS
//  and QZSS L1 C/A (2, "1C") and L5 (23, "5Q"), Galileo E1-C (2, "1C") and
//  E5a-Q (23, "5Q"), BeiDou B1I (2, "2I") and B2a's pilot (23, "5P")
//  1006 the station's position (ECEF, its antenna's reference point)
//  1033 its receiver and antenna
//  1029 (only if asked: --base-datum-out) "datum NAME", the datum its
//  positions are in, every 30 s and to each caster client as it connects
//  1019 GPS, 1044 QZSS and 1046 Galileo (I/NAV) ephemerides, and if wanted
//  1042 BeiDou: that's B1I's D1/D2 form, so B-CNAV1's orbit is fitted to it
//  (ephemeris_fit.h: 1.5 cm median, 5 cm at worst over the hour), TGD1
//  carries B1C's pilot group delay (right for B1C observations, as these
//  are; a B1I receiver would want its own) and TGD2 is 0 (B-CNAV1 sends
//  B2a's, not B2I's). Not 1045: that's Galileo's
//  F/NAV, sent on E5a, whose clock is for E1 and E5a where I/NAV's is for E1
//  and E5b. Not 1020: GLONASS isn't tracked

#include "ephemeris.h"
#include "rinex_writer.h"
#include "types.h"

#include <cmath>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace gnss {

uint32_t rtcm_crc24q(const uint8_t *data,size_t n);
//a message framed: preamble, length, the message, CRC
std::vector<uint8_t> rtcm_frame(const std::vector<uint8_t> &message);
//a message's number (its first 12 bits), -1 if it's too short
int rtcm_type(const std::vector<uint8_t> &message);

//one satellite's L1 observables at an epoch: its L1 signal's, or (l1c)
//GPS's and QZSS's L1C pilot's (MSM's 1L; 1S and 1X read as it too)
struct RtcmObs
{
    SatId sat;
    bool l1c=false;
    //(read back) its MSM signal ID and RINEX code (1C, 1X, 2W, 2I...: "" if
    //it isn't one the tables know, and then no carrier phase), and its
    //frequency (Hz): its phase in cycles of that
    int sig=0;
    std::string code;
    double freq=NAN;
    double C=NAN;     //pseudorange (m)
    double L=NAN;     //carrier phase (cycles, RINEX's sign: grows with the range)
    double D=NAN;     //Doppler (Hz, positive coming closer)
    double S=NAN;     //C/N0 (dB-Hz)
    double lock_s=0;  //how long its carrier phase has been continuous (s)
    //(read back) lock_s from MSM6's or MSM7's lock time indicator (DF407, to
    //a few ms where it's a second), else MSM4's or MSM5's (DF402: the power
    //of two under it)
    bool fine_lock=false;
    bool half=false;  //its half cycle isn't known
};

//the MSM4 or MSM7 messages of an epoch at GPS week and time of week tow (the
//receiver's clock): one a system with observables, the multiple message bit
//set on all but the last. A satellite with C/A and L1C has a cell for each,
//its rough range from the first. A carrier phase more than 1171 m from its
//pseudorange (it's started near it each lock) is left out
std::vector<std::vector<uint8_t>> rtcm_msm(int msm,int station,int week,double tow,const std::vector<RtcmObs> &obs);

//1006: the antenna reference point (ECEF, m) and the antenna's height above it
std::vector<uint8_t> rtcm_1006(int station,const double xyz[3],double antenna_height);
//1033: antenna and receiver (each up to 31 characters)
std::vector<uint8_t> rtcm_1033(int station,const std::string &antenna,int antenna_setup,const std::string &antenna_serial,
                               const std::string &receiver,const std::string &firmware,const std::string &receiver_serial);
//1029 (Unicode text string, RTCM 10403.3 3.5.15): the station (DF003), UTC's
//modified Julian day (DF051, 16 bits) and seconds of day (DF052, 17 bits),
//the characters (DF138, 7 bits), the UTF-8 code units (DF139, 8 bits: its
//bytes) and the bytes (DF140). At most 255 bytes and 127 characters: a
//longer text is cut at the end of a character
std::vector<uint8_t> rtcm_1029(int station,int mjd,int sod,const std::string &text);
//(UTC's modified Julian day and seconds of day at GPS week and time of week:
//GPS time less its leap seconds, as 1013 and 1029 carry it)
void rtcm_utc_day(int week,double tow,int &mjd,int &sod);
//a base's datum in a 1029: the text "datum NAME", NAME a datum the
//catalogue knows (datums.h's datum_find: NZGD2000, ITRF2020, WGS84 ...),
//no longer than rtcm_datum_text_max bytes, printable ASCII
static const size_t rtcm_datum_text_max=96;
std::string rtcm_datum_text(const std::string &name);
//(a 1029's text as a base's datum: 1 "datum NAME" with NAME a datum the
//catalogue knows, name the catalogue's name for it ("NZGD2000" for
//"nzgd2000" or "NZGD 2000"); -1 "datum NAME" with a NAME it doesn't know,
//name that NAME; 0 any other text (another caster's message, one too long,
//or not printable ASCII), name "")
int rtcm_text_datum(const std::string &text,std::string &name);
//1019 (GPS LNAV), 1044 (QZSS LNAV) and 1046 (Galileo I/NAV) ephemerides
std::vector<uint8_t> rtcm_1019(const Ephemeris &e);
std::vector<uint8_t> rtcm_1044(const Ephemeris &e);
std::vector<uint8_t> rtcm_1046(const Ephemeris &e);
//1042 (BeiDou, D1 form: a B-CNAV1 one is put in it first, bds_as_d1);
//empty if a field won't hold its value
std::vector<uint8_t> rtcm_1042(const Ephemeris &e);

//---- reading

//frames out of a byte stream: bytes in, messages with a good CRC out
class RtcmReader
{
public:
    void push(const uint8_t *data,size_t n);
    bool next(std::vector<uint8_t> &message);
    long long bad_crc=0;     //frames whose CRC failed
    long long skipped=0;     //bytes that weren't a frame
private:
    std::vector<uint8_t> buf;
};

//an MSM message read back: its observables (lock_s the least the lock time
//indicator says), its time (ms of its system's week) and the multiple message bit
struct RtcmMsm
{
    int type=0,station=0;
    System system=System::GPS;
    bool qzss=false;
    double tow_ms=0;
    bool more=false;
    std::vector<RtcmObs> obs;
};
bool rtcm_read_msm(const std::vector<uint8_t> &m,RtcmMsm &out);
//an MSM signal ID's RINEX code (RTCM 10403.3's tables) and frequency (Hz), for
//GPS, Galileo, QZSS (qzss) and BeiDou: false if it isn't one of them
bool rtcm_msm_signal(System system,bool qzss,int sig,std::string &code,double &freq);
//any MSM's (GLONASS's too) header: type, station, its 30 bit epoch time and
//the multiple message bit. false if it isn't an MSM
bool rtcm_msm_header(const std::vector<uint8_t> &m,int &type,int &station,uint32_t &epoch,bool &more);
//how a signal ranks for a base's L1-band observable of its satellite, as this
//receiver tracks them (0 best; -1 not one): GPS's and QZSS's C/A 1C (their
//L1C, 1L 1X 1S, apart: l1c); Galileo's E1 1C, 1X, 1B; BeiDou's B1C 1P, 1X,
//1D (not B1I, 2I: another frequency). bds_b1i: BeiDou's B1I instead (2I,
//2X, 2Q), as an LC29H tracks it
int rtcm_l1_rank(const RtcmObs &o,bool bds_b1i=false);
//and for its L5-band one (GPS's and QZSS's L5, Galileo's E5a, BeiDou's B2a):
//the pilot first (5Q, 5P), then both (5X), then the data (5I, 5D)
int rtcm_l5_rank(const RtcmObs &o);
bool rtcm_read_1006(const std::vector<uint8_t> &m,int &station,double xyz[3],double &antenna_height);
//1013 (system parameters): its time, UTC's modified Julian day and seconds of
//day plus its leap seconds, as GPS week and time of week. LINZ's casters send
//it every 10 s: a recording's own time, whatever the PC's clock says now
bool rtcm_read_1013(const std::vector<uint8_t> &m,int &week,double &tow);
bool rtcm_read_1033(const std::vector<uint8_t> &m,int &station,std::string &antenna,std::string &receiver,std::string &firmware);
//(1029: false if it isn't one or it's shorter than its byte count; chars its
//character count, as sent)
bool rtcm_read_1029(const std::vector<uint8_t> &m,int &station,int &mjd,int &sod,std::string &text,int *chars=nullptr);
//(week: the 10 or 12 bit week in the message put in the era of week_near)
bool rtcm_read_1019(const std::vector<uint8_t> &m,int week_near,Ephemeris &e);
bool rtcm_read_1044(const std::vector<uint8_t> &m,int week_near,Ephemeris &e);
bool rtcm_read_1042(const std::vector<uint8_t> &m,Ephemeris &e);
bool rtcm_read_1046(const std::vector<uint8_t> &m,int week_near,Ephemeris &e);

//a base station's epochs out of its stream (RtcmReader's messages in): its
//MSMs grouped into an epoch (until the multiple message bit says it's the
//last, or another epoch's time comes), on GPS time (BeiDou's BDT+14 s) in
//the week nearest week_hint; each satellite's L1-band signal (rtcm_l1_rank's
//best; GPS's and QZSS's L1C apart, l1c), with an arc number that's the same
//for as long as its lock time says its carrier phase has been continuous;
//and the station's position (1005/1006), antenna (1033) and datum (1029)
struct RtcmEpoch
{
    int week=0;
    double tow=0;            //GPS time, s
    int station=0;
    std::vector<RtcmObs> obs;
    std::vector<long long> arc;//(obs's)
    //(RtcmEpochs::keep_l5) each satellite's L5-band signal (rtcm_l5_rank's
    //best), its arcs its own
    std::vector<RtcmObs> obs5;
    std::vector<long long> arc5;
};
class RtcmEpochs
{
public:
    int week_hint=0;         //the GPS week now (the system clock's, a fix's)
    double tow_hint=NAN;     //and the time of week, if known (for the week's end)
    //(set before the first message) BeiDou's L1-band signal is B1I, not
    //B1C (rtcm_l1_rank): a base for an LC29H rover, or an LC29H's own
    bool bds_b1i=false;
    //each satellite's L5-band signal kept too (RtcmEpoch::obs5)
    bool keep_l5=false;
    //a message in: true with an epoch out when one is complete
    bool push(const std::vector<uint8_t> &m,RtcmEpoch &out);
    //the one held, at the end of a stream
    bool flush(RtcmEpoch &out);
    //every satellite's arc starts again (another base station: its
    //carrier phases aren't the last one's)
    void new_arcs(){locks.clear();locks5.clear();}
    bool have_position=false;
    double arp[3]={0,0,0};   //1005/1006's antenna reference point (ECEF, m)
    double antenna_height=0; //(1006) above the marker
    std::string antenna,receiver,firmware;
    bool have_descriptor=false;//(a 1033 read: antenna is what it named, "" none)
    //(1029: the datum the base says its positions are in, rtcm_text_datum's
    //name, the last said; "" none yet. datum_unknown: the last "datum NAME"
    //whose NAME isn't one known. Any other text is left. texts: 1029s read)
    std::string datum,datum_unknown;
    long long texts=0;
    int station=-1;
    long long epochs=0,msms=0;
private:
    bool open=false;
    uint32_t key=0;          //the open epoch's GPS time of week (ms)
    RtcmEpoch cur;
    std::map<std::pair<SatId,bool>,size_t> at;//(satellite, l1c): its obs in cur
    std::map<SatId,size_t> at5;//(its obs5 in cur)
    struct Lock
    {
        double lock_s=0,tow=0;
        int week=0;
        long long arc=0;
        bool half=false;
        int sig=-1;          //(its MSM signal: another signal's phase is another arc)
    };
    std::map<std::pair<SatId,bool>,Lock> locks;
    std::map<SatId,Lock> locks5;
    long long next_arc=1;
    bool finish(RtcmEpoch &out);
};

//---- a base station's stream

//An epoch's frames: its MSMs, then what's due: the station's position every
//position_every s (once it's known), its receiver every descriptor_every s,
//its text (if it has one) every text_every s, and each GPS, QZSS and Galileo
//satellite's ephemeris (each system's if wanted) when it's new and every
//ephemeris_every s. Each satellite's lock time is counted here from the
//observables' LLI (a new lock, or a missing epoch, starts it again)
class RtcmBase
{
public:
    int station=0;
    int msm=4;
    double position_every=10,descriptor_every=30,ephemeris_every=60;
    std::string antenna="",receiver="gnss_receiver",firmware="";
    bool eph_gps=true,eph_qzss=true,eph_galileo=true,eph_beidou=false;
    //(a 1029 with this text every text_every s, from the first epoch: "" none,
    //as before 9 December. --base-datum-out's rtcm_datum_text)
    std::string text;
    double text_every=30;
    //(that 1029 framed, at a GPS time: what a caster's client gets as it
    //connects, NtripCaster::set_hello; empty with no text)
    std::vector<uint8_t> text_frame(int week,double tow) const;

    void set_position(const double xyz[3],double antenna_height=0);
    bool has_position() const {return have_xyz;}
    const double *position() const {return xyz;}
    void set_ephemerides(const std::vector<Ephemeris> &eph);
    std::vector<uint8_t> epoch(int week,double tow,const std::vector<ObsValue> &obs);
    //an epoch of signals each named by its RINEX code (ObsSignal::code: an
    //LC29H's two bands, GPS's and QZSS's 1C and 5Q, Galileo's 1C and 5Q,
    //BeiDou's 2I and 5P; any rtcm_msm_signal knows), each in its own
    //frequency's cycles. Each signal's lock time is counted from its LLI
    //as epoch()'s: bit 0 (a new arc), a missing phase or a gap starts it
    //again; bit 1 is the half cycle flag. A code the tables don't have is
    //left out
    std::vector<uint8_t> epoch_signals(int week,double tow,const std::vector<ObsSignal> &obs);

    //(what it's sent: frames of each type)
    std::map<int,long long> sent;

private:
    double xyz[3]={0,0,0},height=0;
    bool have_xyz=false;
    double t_last=NAN,t_pos=-1e18,t_desc=-1e18,t_text=-1e18;
    struct Lock{double start=NAN,last=NAN;};
    std::map<std::pair<SatId,bool>,Lock> locks;//(a satellite's signal: L1C's or not)
    std::map<std::pair<SatId,std::string>,Lock> sig_locks;//(epoch_signals's: a satellite's signal by its code)
    std::map<SatId,Ephemeris> eph;
    std::map<SatId,std::pair<int,double>> eph_sent;//(iode, when)
    std::map<SatId,std::pair<Ephemeris,Ephemeris>> fitted;//(B-CNAV1's, its D1 form)
    //(the epoch's frames: its MSMs, then the station, its receiver and the
    //ephemerides that are due)
    std::vector<uint8_t> frames(int week,double tow,double t,const std::vector<RtcmObs> &ro);
};

}

#endif
