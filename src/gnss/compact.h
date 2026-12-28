#ifndef GNSS_COMPACT_H
#define GNSS_COMPACT_H

//A compact, lossless correction stream for slow one-way radio links (LoRa
//serial modules broadcasting to any number of rovers): our base station's
//RTCM 3 in, the same RTCM 3 out at each rover. The rover gets back exactly
//the integers the base sent in its MSM4 or MSM7 messages (code, phase,
//lock time, half cycle, C/N0, MSM7's rates): byte for byte the same MSMs
//whenever every packet arrives, and the same values for every cell it can
//decode when some don't. Nothing is thinned or rounded. The format is
//specified in gui/COMPACT.md (version 1).
//
//How it's small (an SDR base's L1 set: about 70 B an epoch, against 400 B
//of MSM4):
//  - each cell's phase is predicted from its own last three epochs (its
//    third time difference, integers only: exact on any platform, no
//    ephemeris needed), less one common term an epoch (the base's clock);
//    its code from its last one moved on by its phase (the code's noise
//    alone); lock time, half cycle and C/N0 as changes;
//  - what's left goes through an adaptive binary range coder (LZMA's kind)
//    that starts every packet from trained probabilities (compiled in,
//    chosen by the table id in each packet's header): a lost packet never
//    upsets the next one's coding;
//  - which satellites and signals there are is a roster, sent slowly and
//    as changes, each packet naming the roster it's coded against.
//
//How it survives a radio that loses packets:
//  - packets are framed (a sync word, a length, a CRC-24Q) on a byte
//    stream: the decoder finds the next packet after garbage, a splice or
//    lost bytes; a packet is at most max_packet bytes (default 200, under
//    common modules' radio packet), so a lost radio packet loses about one
//    of ours; an epoch too big for one is split by satellite, each part
//    decodable on its own;
//  - every packet parses without any history (all its choices are said in
//    it): a cell whose history a lost packet took away can't be decoded
//    until it's refreshed, but nothing else is lost;
//  - rolling refresh, not key frames: each packet carries a few satellites'
//    absolute state (their values and their last two phase steps), so
//    every satellite is refreshed within refresh_s (10 s) and no packet
//    balloons;
//  - a slow lane fills the spare capacity: the configuration (station ID,
//    MSM header fields), the roster, and the base's other RTCM messages:
//    its position (1005/1006), antenna (1033), datum (1029) and, at the
//    lowest priority, the ephemerides. All repeat, so a rover switched on
//    mid-stream is going within a bounded time.
//Paced to the link: the encoder never asks for more than the link's
//capacity (bytes a second), and if an epoch won't fit each second it sends
//one every N s (whole epochs, never thinned): the rover then pairs its
//epochs with the base's last one.

#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace gnss {

//---- the integers an MSM4 or MSM7 carries

//a cell: one signal of one satellite. key: system (0 GPS, 1 Galileo, 2 QZSS,
//3 BeiDou) << 16 | satellite (MSM's 1..64) << 8 | signal (MSM's 1..32)
struct CompactCell
{
    bool hasP=false,hasL=false,hasD=false;
    int64_t P=0;   //code with its satellite's rough range: MSM4 2^-24 ms, MSM7 2^-29 ms
    int64_t F=0;   //phase with it: MSM4 2^-29 ms, MSM7 2^-31 ms
    int64_t D=0;   //(MSM7) phase range rate with its satellite's rough rate, 0.0001 m/s
    int lock=0,half=0,cn=0;
    bool operator==(const CompactCell &o) const;
};
//a satellite: its rough range (1/1024 ms; -1: none, 255 in the message),
//MSM7's extended information and rough rate (m/s; hasR false: none)
struct CompactSat
{
    int64_t rough=-1;
    int ext=0;
    int64_t rate=0;
    bool hasR=false;
    bool operator==(const CompactSat &o) const;
};
inline uint32_t compact_key(int sys,int sat,int sig){return ((uint32_t)sys<<16)|((uint32_t)sat<<8)|(uint32_t)sig;}
inline int compact_key_sys(uint32_t k){return (int)(k>>16);}
inline int compact_key_sat(uint32_t k){return (int)((k>>8)&255);}
inline int compact_key_sig(uint32_t k){return (int)(k&255);}
inline uint32_t compact_sat_key(uint32_t cell_key){return cell_key>>8;}

//an epoch: every system's MSM at one time
struct CompactEpoch
{
    int64_t t=0;   //GPS time of week, ms (BeiDou's messages are BDT, 14 s less)
    int msm=4;     //4 or 7
    std::map<uint32_t,CompactCell> cells;
    std::map<uint32_t,CompactSat> sats;//(key: compact_sat_key)
};
//an MSM's header fields other than its type, time and masks
struct CompactMsmHeader
{
    int station=0,iods=0,reserved=0,clock=0,ext_clock=0,smoothing=0,interval=0;
    bool operator==(const CompactMsmHeader &o) const;
};

//an MSM4 or MSM7 (GPS 107x, Galileo 109x, QZSS 111x, BeiDou 112x) read
//into e (its cells and satellites added); false if it isn't one
bool compact_read_msm(const std::vector<uint8_t> &message,int &sys,int64_t &t_gps_ms,bool &more,CompactMsmHeader &h,CompactEpoch &e);
//an epoch's MSMs (messages, not framed): each system's in the order GPS,
//Galileo, QZSS, BeiDou, its satellites split so no message has more than 64
//cells (as many a message as 64 over the system's signals), the multiple
//message bit on all but the last. hdr: each system's header fields
std::vector<std::vector<uint8_t>> compact_write_msm(const CompactEpoch &e,const CompactMsmHeader hdr[4]);

//---- the link

//a packet: 0xC3 (version 1's sync byte), its body's length (1 byte), the
//body (its first byte the coder's table, 2 bits, and a sequence number, 6
//bits), a CRC-24Q of the length and the body (3 bytes)
static const int compact_overhead=6;
static const int compact_max_packet_limit=261;   //(a body of 255 bytes)
static const int compact_min_packet=48;
static const int compact_version=1;

//packets out of a byte stream with losses and garbage
class CompactFramer
{
public:
    void push(const uint8_t *data,size_t n);
    //a whole packet's body (CRC good)
    bool next(std::vector<uint8_t> &body);
    long long bad_crc=0;     //candidate packets whose CRC failed
    long long skipped=0;     //bytes that weren't in a packet
private:
    std::vector<uint8_t> buf;
    size_t pos=0;
};
std::vector<uint8_t> compact_frame(const std::vector<uint8_t> &body);

//---- settings, and what the link can carry

struct CompactSettings
{
    int max_packet=0;       //bytes a packet at most, framing included (48..261; 0: about 3 s of the link, 64..200)
    double rate=0;          //the link's capacity, bytes a second (0: unlimited)
    int every=0;            //an epoch every this many seconds (0: the fewest that fit)
    //each epoch sent whole, every satellite refreshed (with every, at that
    //interval; else the fewest seconds they fit): for a link that loses
    //many packets, a loss costing only its own epoch, at more bytes
    bool whole=false;
    double refresh_s=10;    //every satellite refreshed within this
    bool ephemerides=true;  //the base's ephemerides, at the lowest priority
    int table=1;            //the coder's starting probabilities (0 flat, 1 trained)
};

//LoRa air rates as presets: name ("lora-2.4k"), the air rate (bit/s), and
//the capacity taken as usable (bytes a second: the air rate over 8, times
//0.7 for each radio packet's preamble, header and gaps)
struct CompactPreset
{
    const char *name;
    double air_bps;
    double bytes_per_s;
};
const std::vector<CompactPreset> &compact_presets();
//a capacity: a number of bytes a second, or a preset's name. false if neither
bool compact_parse_rate(const std::string &s,double &bytes_per_s);

//the epoch interval (s) the encoder starts with for a base's stream: fast
//bytes an epoch at 1 s (measured: compact_estimate), at a capacity
//(bytes a second; 0 unlimited). Its rule is the encoder's
int compact_pick_every(double fast_bytes,double refresh_bytes_per_s,double rate);
//what a base needs, measured on recordings (gui/COMPACT.md's table): kind
//"sdr" (an SDR base: GPS/QZSS L1 C/A and L1C, Galileo E1, BeiDou B1C) or
//"lc29h" (an LC29H base: L1 and L5 bands), msm 4 or 7. fast: bytes an
//epoch (residuals and the packet's framing); refresh: bytes a second for
//the rolling refresh at 10 s; slow: the slow lane's bytes a second for a
//join within about 20 s
void compact_estimate(const std::string &kind,int msm,double &fast,double &refresh,double &slow);

//---- the coder's tables

//(compact_tables.cpp: generated by gnss_compact train) the starting
//probabilities of table id (1..), null if there's none: n numbers, triples
//of a probability's index (high and low 16 bits) and its value (of 2048)
const uint16_t *compact_table(int id,size_t &n);
//(training) the bits each probability sees in every CompactDecoder's
//packets counted into counts (null: not counted), and a table from them
void compact_train_counts(std::vector<uint64_t> *counts);
//(research) the bits each field costs in decoders' packets: counting on or
//off, and what's counted (fields 0..31, flags 32.., raw bits 39)
void compact_field_costs(bool on,std::vector<double> *bits);
std::vector<uint16_t> compact_train_table(const std::vector<uint64_t> &counts);

//---- the encoder (the base)

struct CompactEncoderStats
{
    long long epochs_in=0,epochs_sent=0,packets=0,bytes=0;
    long long fast_bytes=0,refresh_bytes=0,slow_bytes=0,framing_bytes=0;
    long long refreshed_sats=0,parts=0,roster_changes=0,fallbacks=0,verified=0;
    long long escalations=0;    //(the interval made longer at once: more out than the link carries)
    long long objects_sent=0;
    int every=1;            //the epoch interval now (s)
    double refresh_s=10;    //the refresh period now
    bool whole=false;       //each epoch sent whole now (a slow link: no history needed)
    bool fits=true;         //the link carries it (false: more than its capacity even so)
    double fast_avg=0;      //bytes an epoch sent (residuals, refreshes, framing)
};

class CompactEncoder
{
public:
    CompactSettings set;
    CompactEncoder();
    ~CompactEncoder();
    //the base's RTCM 3 frames as it sends them (an epoch's MSMs, then its
    //1006, 1033, 1029, ephemerides ...); now: seconds, a clock for the
    //pacing (an epoch's time does). Packets out, in the order to send them
    std::vector<std::vector<uint8_t>> push(const uint8_t *data,size_t n);
    //(the end of a stream: the last epoch held)
    std::vector<std::vector<uint8_t>> flush();
    CompactEncoderStats stats() const;
    //(tests) a stream id of its own, else a random one
    void set_stream_id(int id);
    struct Impl;
private:
    Impl *p;
};

//---- another caster's stream (gnss_receiver --compact-from corrections)

//The corrections an NTRIP client gets (LINZ's AUCK00NZL0, say) made ready
//for the encoder, rather than our own base's: the upstream's RTCM 3 in,
//RTCM 3 frames out to push into a CompactEncoder or CompactSender.
//  - its MSM4 or MSM7 of GPS, Galileo, QZSS and BeiDou: an epoch's messages
//    put together (until its multiple message bit says it's the last, or
//    another epoch's time comes) and written again by compact_write_msm
//    (each system's satellites split so no message has more than 64
//    cells), so the encoder's own check finds every epoch rebuilt byte for
//    byte. Every cell kept has exactly the integers the upstream sent;
//  - signals: rover (each satellite's best of each kind our RTK reads,
//    compact_rover_signal: GPS and QZSS L1 C/A, L1C and L5, Galileo E1 and
//    E5a, BeiDou B1I, B1C and B2a: an SDR rover's or an LC29H's), or all;
//  - GLONASS (108x, 1020, 1230), 1013, other MSMs (SBAS, NavIC; MSM1-3, 5
//    and 6) and any other message dropped: our rovers don't read them;
//  - 1005/1006, 1007/1008/1033 and the ephemerides 1019, 1042, 1044 and 1046
//    passed as they came (the encoder's slow lane), and its own 1029
//    "datum NAME" if it sends one; else datum's, a 1029 with the upstream's
//    station every 30 s of its epochs (NtripRelay's rule: LINZ's NZGD2000)

//a signal our RTK reads (RtcmEpochs: rtcm_l1_rank, with and without
//BeiDou's B1I, and rtcm_l5_rank), by system (as compact_key's) and MSM
//signal ID: its kind (0 GPS/QZSS L1 C/A, Galileo E1, BeiDou B1C; 1 GPS/QZSS
//L1C; 2 BeiDou B1I; 3 the L5 band) and its rank in it (0 best). false:
//none of our rovers' RTK reads it
bool compact_rover_signal(int sys,int sig,int &kind,int &rank);

struct CompactUpstreamStats
{
    long long epochs=0;          //epochs out (with a cell kept)
    long long cells_in=0,cells_kept=0;
    long long msm_other=0;       //MSMs not carried: GLONASS's, SBAS's, NavIC's, MSM1-3, 5, 6
    long long msm_unread=0;      //(of those, GPS/Galileo/QZSS/BeiDou MSM1-3, 5 or 6: none of their observations go)
    long long dropped=0;         //other messages not carried (1013, 1230, 1020 ...)
    long long passed=0;          //messages passed as they came (1006, 1033, ephemerides, its 1029)
    long long datum_added=0;     //1029s of ours
    long long bytes_in=0,bytes_out=0;
    int station=-1;              //the upstream's (its MSMs', 1005/1006's)
    int msm=0;                   //its MSMs' kind (4 or 7; 0 none yet)
    std::string their_datum;     //its own 1029 "datum NAME"'s NAME: "" none
    //(the signals kept and those dropped so far, by system and RINEX code:
    //"GPS 1C 1L 5Q; Galileo 1C 5Q; ...")
    std::string kept,dropped_signals;
};

class CompactUpstream
{
public:
    bool all_signals=false;      //every GPS/Galileo/QZSS/BeiDou signal, not only the rover's
    //(the datum its positions are in, a name the catalogue knows: added as
    //a 1029 "datum NAME" unless the upstream says its own; "" none)
    std::string datum;
    CompactUpstream();
    ~CompactUpstream();
    CompactUpstream(const CompactUpstream&)=delete;
    CompactUpstream &operator=(const CompactUpstream&)=delete;
    //the upstream's bytes as they come (any pieces); RTCM 3 frames out
    std::vector<uint8_t> push(const uint8_t *data,size_t n);
    //(the end of a stream: the epoch held)
    std::vector<uint8_t> flush();
    CompactUpstreamStats stats() const;
    struct Impl;
private:
    Impl *p;
};

//---- the decoder (a rover)

struct CompactDecoderStats
{
    long long packets=0,bad_crc=0,lost=0,skipped=0,bytes=0;
    long long epochs=0,epochs_partial=0,cells=0,cells_missed=0;
    long long objects=0,unparsed=0,bad_version=0;
    long long held_back=0;  //epochs not given out: too few cells decoded (min_cells)
    bool joined=false;      //config, roster and a whole epoch decoded
    double joined_at=-1;    //(the stream time it joined, s from its first packet)
    int every=0;            //the base's epoch interval as it comes (s)
    long long last_t=-1;    //the last epoch's GPS time of week (ms)
};

class CompactDecoder
{
public:
    CompactDecoder();
    ~CompactDecoder();
    //bytes from the link; RTCM 3 frames out through on_rtcm, as the base
    //sent them: each epoch's MSMs (those of its cells this rover could
    //decode), its other messages as they're complete
    void push(const uint8_t *data,size_t n);
    std::function<void(const std::vector<uint8_t>&)> on_rtcm;
    //(an epoch given out only with at least this share of its cells
    //decoded: one with fewer after a loss is held back, and a rover holds
    //the last whole one instead. 0: every epoch with any)
    double min_cells=0;
    CompactDecoderStats stats() const;
    struct Impl;
private:
    Impl *p;
};

}

#endif
