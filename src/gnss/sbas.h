#ifndef GNSS_SBAS_H
#define GNSS_SBAS_H

//SBAS (satellite based augmentation: WAAS, EGNOS, MSAS, GAGAN, SouthPAN ...)
//on L1. Geostationary satellites send GPS-like C/A codes (PRNs 120..158) with
//250 bit/s messages: corrections to the GPS satellites' broadcast orbits and
//clocks (long term) and to their clocks again every few seconds (fast), and
//the ionosphere's vertical delay on a 5 degree grid. The receiver applies them
//to the GPS satellites (L1 SBAS has no Galileo corrections) and the grid's
//ionosphere to both systems (E1 is L1). RTCA DO-229; the bit positions as
//RTKLIB's sbas.c.
//
//The messages are 250 bits: an 8 bit preamble (0x53, 0x9A, 0xC6 in turn), a
//6 bit type, 212 bits of data and a CRC-24Q. They're sent with a rate 1/2,
//K=7 convolutional code (G1 171, G2 133 octal, G1's symbol first, neither
//inverted) running on from message to message, at 500 symbols/s, each
//symbol two code periods.

#include "types.h"

#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace gnss {

extern const uint8_t SBAS_PREAMBLE[3];

//the 250 bits of a message from its type and 212 data bits: the preamble
//(preamble_index 0..2), the type, the data and the CRC
std::vector<uint8_t> sbas_frame(int preamble_index,int type,const std::vector<uint8_t> &data212);
//true if the CRC of 250 bits is right
bool sbas_crc_ok(const std::vector<uint8_t> &bits250);

//the convolutional encoder, carrying on from the last bits it had
class SbasEncoder
{
public:
    //two symbols (0/1) a bit
    std::vector<uint8_t> encode(const std::vector<uint8_t> &bits);
private:
    unsigned state=0;
};

//Messages from the soft symbols. Which symbol of a pair is G1's isn't known,
//nor (a Costas loop) which way up the symbols are: two Viterbi decoders run,
//one for each pairing, and a message is looked for both ways up (the code's
//polynomials have an odd number of taps, so turning every symbol over turns
//every bit over). A message is any 250 bits that start with a preamble and
//pass the CRC.
class SbasDecoder
{
public:
    SbasDecoder();
    //a symbol: positive for a 0 symbol (+1 in BPSK), the bigger the surer
    void add_symbol(float soft);
    void reset();
    //a message (the 250 bits, right way up) and the index of the symbol
    //(from 0, counting every add_symbol) it ended at
    std::function<void(const std::vector<uint8_t> &bits,long long end_symbol)> on_message;
    long long symbols() const {return n_symbols;}
    int messages=0;
    bool inverted=false;//the last message's symbols were upside down

    //---- the decoder of one pairing (public for the tests)
    class Viterbi
    {
    public:
        //bits come out this many bits late
        static const int DEPTH=96;
        Viterbi();
        //a pair of symbols (positive for 0): true and bit set if a bit came out
        bool add(float g1,float g2,uint8_t &bit);
        void reset();
    private:
        float metric[64];
        std::vector<uint64_t> dec;//a bit per state per step: which state it came from
        long long step=0;
    };

private:
    Viterbi vit[2];
    float last=0;
    long long n_symbols=0;
    std::vector<uint8_t> hist[2];//each decoder's last bits
    long long hist_bits[2]={0,0};
    void bit_out(int d,uint8_t b);
};

//---- the messages' content: what's needed to correct the positions
class SbasCorrections
{
public:
    explicit SbasCorrections(int geo_prn=0):geo_prn(geo_prn){}
    int geo_prn;

    //a message whose CRC was good, received at t (s of GPS time: week*604800+tow).
    //The messages of the last max_long_age are kept: corrections that came
    //before the PRN mask (MT1, every minute or two) or a band's grid mask
    //(MT18) are taken from them once it comes, rather than waiting for the
    //next ones
    void add(const std::vector<uint8_t> &bits,double t);

    //GPS satellite prn's corrections at t, for its broadcast ephemeris with
    //this IODE: prc (m) to add to its pseudorange, dpos (m, ECEF) to add to
    //its position and dclk (s) to its clock offset, and the variance (m^2) of
    //what's left (UDRE, and the fast correction's age). False if there isn't
    //a usable set (not in the PRN mask, not monitored, too old, or a
    //different IODE: then it's left as broadcast)
    bool satellite(int prn,int iode,double t,double &prc,double dpos[3],double &dclk,double &var) const;
    //the IODE of the ephemeris its long term corrections are for (the one the
    //satellite is broadcasting), -1 if none
    int long_term_iode(int prn,double t) const;

    //the ionosphere's slant delay (m) on L1 seen from lat, lon (degrees) towards
    //azimuth, elevation (degrees), and its variance (m^2), from the grid. False
    //if the grid points around the pierce point aren't there
    bool iono(double t,double lat,double lon,double az,double el,double &delay,double &var) const;

    //whether its service area takes in a receiver at lat, lon (degrees), by
    //its own grid's mask (MT18): 1 if any of the four grid points around
    //the receiver (its zenith's, as iono picks them) is in the mask, 0 if
    //none is (iono there can never work, so sbas_choose never picks it
    //unless asked for), -1 not known yet: the mask isn't whole (every band
    //it says it sends, at or after since, s of GPS time, with one IODI)
    int grid_covers(double lat,double lon,double since=-INFINITY) const;
    //the grid points around a pierce point at la, lo (degrees, lo -180..180):
    //(latp[0],lonp[0]), (latp[1],lonp[1]), (latp[0],lonp[2]) and
    //(latp[1],lonp[3]), the point x east and y north of the first (0..1)
    static void igp_cell(double la,double lo,int latp[2],int lonp[4],double &x,double &y);

    //SBAS network time less GPS time as its corrections put it (m): the mean
    //of its clock corrections (c*dclk + prc) over the GPS satellites it
    //corrects at t, whose broadcast clocks' errors average out. On 29
    //November SouthPAN's came to 0.0 m, MSAS's 0.0 to 0.2, WAAS's 0.5 to
    //0.9 (all its satellites' over 2 hours). NAN with fewer than 4
    double network_time(double t) const;
    //whether its latest fast correction for GPS satellite prn (within
    //max_fast_age) says don't use it (UDREI 15): one it has found wrong
    bool dont_use(int prn,double t) const;

    //(for the status) how many GPS satellites have corrections at t, and how
    //many grid points have delays
    int corrected(double t) const;
    int grid_points(double t) const;
    int messages=0;
    int type_count[64]={0};
    //where the SBAS satellite says it is (MT9, ECEF m), NAN until it's come
    double geo_xyz[3]={NAN,NAN,NAN};
    double last_t=NAN;
    std::string summary(double t) const;//e.g. "PRN mask 31, fast 28, long term 27, grid 160 (IODI 2)"

    //how long each kind of correction is used for (s)
    double max_fast_age=30,max_long_age=600,max_iono_age=600;

    //---- the ionospheric grid points (IGP) of a band (DO-229 table A-14),
    //in the order of its 201 mask bits: (lat, lon) degrees. Bands 0..8 are
    //40 degree strips of longitude from 180W, 9 and 10 the north and south
    //of 60 degrees
    static bool igp_of(int band,int bit,int &lat,int &lon);//bit 1..201
    static int igp_bits(int band);//how many bits band uses (201, 200 or 192)

private:
    int iodp=-1;
    std::vector<int> mask;   //PRN (slot number 1..210) of each mask entry
    int tlat=0;              //MT7 system latency (s)
    struct Fast
    {
        double prc=NAN,t=NAN;
        int iodf=-1;
        int udrei=15;        //0..13: sigma; 14 not monitored, 15 don't use
        int ai=-1;           //MT7 degradation factor indicator
    };
    struct Long
    {
        int iode=-1;
        double dpos[3]={0,0,0},dvel[3]={0,0,0},daf0=0,daf1=0;
        double t0=NAN;       //the time the velocity terms are about
        double t=NAN;        //received
    };
    std::vector<Fast> fast;  //by mask entry
    std::vector<Long> lng;
    struct Igp
    {
        int lat=0,lon=0;
        double givd=NAN;     //m vertical delay
        int givei=15;
        double t=NAN;
    };
    struct Band
    {
        int iodi=-1;
        std::vector<Igp> igp;
        double mask_t=NAN;   //when its last MT18 came
    };
    Band bands[11];
    int igp_bands=-1;        //how many bands the last MT18 said are sent
    std::vector<std::pair<std::vector<uint8_t>,double>> history;
    //(true if it changed the PRN mask, or band (MT18) changed)
    bool apply(const std::vector<uint8_t> &b,double t,int &band);
    void long_half(const std::vector<uint8_t> &b,int p,double t);
    const Igp *find_igp(int lat,int lon,double t) const;
};

//the SBAS a PRN is (120..158), e.g. "SouthPAN" for 122; "" if none is
//assigned it (gps.gov's L1 C/A PRN code assignments, January 2026: they
//change as satellites are replaced)
const char *sbas_system_name(int prn);

//where the same list puts PRN prn's geostationary satellite: its
//longitude (degrees east), lon_lo==lon_hi, or the range it may be anywhere
//in (ASECNA's 20W-55E). False for a PRN with no satellite (reserved,
//unallocated)
bool sbas_slot(int prn,double &lon_lo,double &lon_hi);
//the highest a geostationary satellite between longitudes lon_lo and
//lon_hi (degrees east) can be (degrees) seen from lat, lon (degrees), h (m)
double geo_elevation(double lat,double lon,double h,double lon_lo,double lon_hi);
//whether a search's detection of SBAS PRN prn at cn0 (dB-Hz), from a
//receiver at lat, lon, h (unknown: known false), can be a satellite: its
//slot (or where its own MT9 put it, have_geo, ECEF m) at least 2 degrees
//below the horizon or more says not. A PRN with no satellite in the list
//only at 33 dB-Hz or more (a new one). Live on the mini PC (New Zealand), the
//searches "found" EGNOS's, GAGAN's, SDCM's, ANGA's and unallocated PRNs
//(22 of them in 2 hours, each tracked a minute for nothing): why says
//which it is, when it can't be
bool sbas_plausible(int prn,double cn0,bool known,double lat,double lon,double h,bool have_geo,const double geo[3],std::string &why);
//QZSS's geostationary satellites that send L1C (QZSS PRNs 193..202, its
//L1C's): their longitudes (degrees east) from gps.gov's list of the SBAS
//PRNs on them (MSAS's 137, 129 and 139): QZS-3 (199) at 127E, QZS-6 (200)
//at 90.5E and QZS-7 (201) at 175W. False for the others (QZS-1R, 2, 4 and 5
//are on inclined orbits, seen from anywhere in the region some of the day)
bool qzss_geo_slot(int prn,double &lon);

//a --sbas setting: "auto" (or empty), "off", or SBAS names and PRNs
//(120..158) with commas between them, e.g. "WAAS", "SouthPAN,EGNOS" or
//"122,124". Names are in any case, and spaces and hyphens don't matter
//("uk-sbas" is UK SBAS); "SPAN" and "ASECNA", the names gps.gov's list
//uses, are SouthPAN and ANGA. on is false for off; prns is the PRNs listed,
//each once, and empty for auto. False, saying why in error, for anything else
bool sbas_parse_setting(const std::string &s,bool &on,std::vector<int> &prns,std::string &error);

//---- SBAS message logs: EMS, the EGNOS Message Server's format (EDAS's
//archive's too), a line a message:
//  PRN YY MM DD HH MM SS MT HEX
//GPS time (to the second), the message type, the 250 bits as 64 hex digits
//(6 zero bits after them). gnss_receiver --sbas-log writes them,
//gnss_postproc --sbas reads them
std::string sbas_ems_line(int prn,double t_gps,const std::vector<uint8_t> &bits);
//one line back (t_gps: seconds of GPS time from its start); false if it isn't one
bool sbas_parse_ems_line(const std::string &line,int &prn,double &t_gps,std::vector<uint8_t> &bits);

//which SBAS satellite's corrections to use: of corr (by PRN, those wanted),
//the one correcting the most of the GPS satellites gps (with the store's
//ephemeris of the IODE its long term corrections are for), 2 more if its
//grid covers the receiver at lat, lon (degrees, NAN if not known), and the
//receiver in its service area: its grid covering it, or (until it's sent a
//grid) 6 or more corrected, or any_area. At least 4, or 3 to keep in_use (so it doesn't come and go:
//each time the navigation filter lets go of the position). 0 for none
class EphemerisStore;
int sbas_choose(const std::map<int,SbasCorrections> &corr,const std::vector<SatId> &gps,const EphemerisStore &store,
                int week,double tow,double lat,double lon,int in_use,const std::function<bool(int)> &wanted,bool any_area);

//---- making messages (the simulator and the tests). Fields as the receiver
//decodes them; each returns the 212 data bits
namespace sbas_make {
std::vector<uint8_t> mt1(const std::vector<int> &prns,int iodp);
//fast corrections of mask entries first..first+12 (MT2..5 for first 0, 13, 26, 39)
std::vector<uint8_t> mt2_5(int iodf,int iodp,const std::vector<double> &prc13,const std::vector<int> &udrei13);
std::vector<uint8_t> mt7(int tlat,int iodp,const std::vector<int> &ai51);
//long term corrections, velocity code 0: two satellites (mask entry 1 based,
//0 for none) per half, two halves
struct LongTerm
{
    int entry=0,iode=0;
    double dpos[3]={0,0,0},daf0=0;
};
std::vector<uint8_t> mt25(const LongTerm lt[4],int iodp);
std::vector<uint8_t> mt18(int nbands,int band,int iodi,const std::vector<int> &bits201);
std::vector<uint8_t> mt26(int band,int block,int iodi,const std::vector<double> &givd15,const std::vector<int> &givei15);
}

}

#endif
