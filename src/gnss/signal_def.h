#ifndef GNSS_SIGNAL_DEF_H
#define GNSS_SIGNAL_DEF_H

#include "types.h"

#include <string>
#include <vector>

namespace gnss {

//the navigation message a signal carries
enum class NavKind
{
    LNAV,       //GPS's and QZSS's L1 C/A (IS-GPS-200): 50 bit/s, 20 prns a bit
    INAV,       //Galileo E1-B's I/NAV pages
    BCNAV1,     //BeiDou B1C's B-CNAV1 frames (18 s)
    CNAV2       //GPS's and QZSS's L1C (IS-GPS-800): CNAV-2 frames (18 s)
};

//describes one GNSS signal so the same receiver code can do GPS, Galileo and
//later BeiDou. "chips" here are the chips the PRN NCO steps through, so for
//Galileo E1 with the BOC(1,1) approximation they are half chips (2046 per ms)
struct SignalDef
{
    System system;
    std::string name;
    int prn_len;                 //chips in one PRN (NCO units)
    double chips_per_ms;         //nominal NCO frequency
    int prns_per_second;
    double carrier_aiding_factor;//chip rate is this times the C/A rate
    int max_search_prn;          //PRNs to try when searching
    bool has_pilot;

    Signal signal=Signal::L1CA;
    NavKind nav=NavKind::LNAV;
    //BOC(1,1): its power in two lobes 1.023 MHz either side of L1 (the
    //searches take 4 MHz, 8 samples a chip)
    bool boc=false;
    //where the data channel is from the pilot once the PLL tracks the pilot
    //(its secondary code wiped off): a data symbol is real(data*data_turn).
    //Galileo's signal is (E1-B*data-E1-C*CS25)/sqrt(2), so -1; B1C's data is
    //a quarter cycle round from its pilot, j
    cd data_turn=cd(1,0);
    //the data's amplitude over the pilot's: how much of the data the pilot's
    //PLL adds where the decoded frames predict the symbols (0: none)
    double data_weight=0;
    //the pilot's secondary code spans a navigation frame, and the frames
    //start with the week (B1C's 1800 chips a 10 ms prn each: 18 s), so a
    //time to within a frame places it
    bool secondary_is_frame=false;
    //pilot points in each coherent segment of a channel's fine acquisition
    //(Galileo: 25 of 4 ms, CS25's 100 ms; B1C: 20 of 10 ms)
    int acq_segment_prns=25;
    //a channel's own search also tries half a frequency bin over (10 ms
    //prns: 100 Hz bins, whose edges lose too much)
    bool search_half_bins=false;

    //one PRN of +-1 chips. pilot only for signals that have one
    std::vector<double> code(int prn,bool pilot=false) const;
    //the pilot's secondary code, +-1 a prn, as the pilot is on the carrier
    //(Galileo: -CS25; B1C: its 1800 chips)
    std::vector<double> secondary(int prn) const;
};

const SignalDef &gps_l1ca();
const SignalDef &galileo_e1();
const SignalDef &signal_def(Signal signal);
//the signal a system's satellites are tracked on first (default_signal)
const SignalDef &signal_for(System system);

//GPS C/A code, port of octave/gps/cacode.m (Dan Boschen's interface).
//1023 chips of 0s and 1s, upsampled with a zero order hold if fs!=1. sv is
//a GPS PRN (1..32), or an SBAS (120..158) or QZSS (193..202) one, whose
//L1 C/A codes are the same family (G1 xor G2 delayed)
std::vector<int> cacode(int sv,double fs=1);
bool cacode_prn_ok(int sv);

//Galileo E1-B (data) or E1-C (pilot) primary code, 4092 +-1 chips, PRN 1..50
std::vector<double> galileo_e1_primary(int prn,bool pilot);

//BeiDou B1C data or pilot primary code, 10230 +-1 chips (10 ms), and the
//pilot's secondary code, 1800 +-1 chips (one a primary code: 18 s, a
//B-CNAV1 frame), PRN 1..63 (beidou_b1c_codes.cpp)
std::vector<double> beidou_b1c_primary(int prn,bool pilot);
std::vector<double> beidou_b1c_secondary(int prn);
const SignalDef &beidou_b1c();
//the Legendre sequence of length N (a prime): 1 at the quadratic residues
//mod N, 0 elsewhere and at 0 (the Weil codes of B1C and L1C)
std::vector<unsigned char> legendre_sequence(int N);
//GPS's and QZSS's L1C (IS-GPS-800J, gps_l1c_codes.h): the pilot L1CP
//tracked, with L1CD's CNAV-2 on a second correlator
const SignalDef &gps_l1c();
//the BeiDou PRNs that send B1C: BDS-3's MEO and IGSO satellites, C19..C58
//(C01..C18 are BDS-2's, which have only B1I, B2I and B3I; C59..C63 BDS-3's
//GEOs, B1I and B3I). BDS-3's almanac has BDS-2's satellites too, healthy
inline bool beidou_has_b1c(int prn){return (prn>=19)&&(prn<=58);}

}

#endif
