#ifndef GNSS_TYPES_H
#define GNSS_TYPES_H

#include <complex>
#include <string>
#include <vector>

namespace gnss {

typedef std::complex<double> cd;

const double SPEED_OF_LIGHT=2.99792458e8;//m/s
const double PI=3.14159265358979323846;

enum class System
{
    GPS,
    Galileo,
    BeiDou      //BDS-3's B1C (on L1 too), PRN 1..63, BeiDou time (BDT = GPS time - 14 s)
};

//a satellite such as G07 or E11 (RINEX style). QZSS's L1 C/A signals are
//GPS's (the same codes' family, LNAV messages, GPS time and constants), so
//its satellites are GPS ones with their PRNs 193..202, written J01..J10
struct SatId
{
    System system=System::GPS;
    int prn=0;
    bool qzss() const {return (system==System::GPS)&&(prn>=193)&&(prn<=202);}

    std::string str() const;
    static bool parse(const std::string &text,SatId &sat);
    bool operator==(const SatId &o) const {return (system==o.system)&&(prn==o.prn);}
    bool operator!=(const SatId &o) const {return !(*this==o);}
    bool operator<(const SatId &o) const {return (system!=o.system)?(system<o.system):(prn<o.prn);}
};

char system_letter(System system);

//the signals on L1 the receiver tracks: GPS's and QZSS's L1 C/A, Galileo's
//E1 (B and C), BeiDou's B1C, and GPS's and QZSS's L1C (IS-GPS-800). A
//satellite can be tracked on more than one (C/A and L1C), each a channel
enum class Signal
{
    L1CA,
    E1,
    B1C,
    L1C
};

//the signal a system's satellites are tracked on first
inline Signal default_signal(System system){return (system==System::Galileo)?Signal::E1:((system==System::BeiDou)?Signal::B1C:Signal::L1CA);}
//"L1C/A", "E1", "B1C" or "L1C"
const char *signal_name(Signal signal);

//seconds a system's time is behind GPS time by definition: BDT 14 (the leap
//seconds between their epochs), 0 for GPS and Galileo
inline double system_time_offset(System system){return (system==System::BeiDou)?14.0:0.0;}

}

#endif
