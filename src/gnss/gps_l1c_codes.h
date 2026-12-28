#ifndef GNSS_GPS_L1C_CODES_H
#define GNSS_GPS_L1C_CODES_H

#include <vector>

namespace gnss {

//GPS's and QZSS's L1C (IS-GPS-800J): PRNs 1..210 (GPS 1..63, QZSS 193..202)
inline bool l1c_prn_ok(int prn){return (prn>=1)&&(prn<=210);}

//the L1CP (pilot) or L1CD (data) ranging code: 10230 chips (10 ms) as +-1,
//bit 0 +1 (in phase with the carrier, IS-GPS-800J 3.3). Each is a Weil code
//of length 10223, L(t) xor L(t+w), with 0110100 inserted before its p-th
//value (3.2.2.1.1)
std::vector<double> l1c_primary(int prn,bool pilot);

//the pilot's overlay code L1CO: 1800 bits as +-1 (bit 0 +1), one a 10 ms
//code, 18 s: an L1C frame, starting with it (3.2.2.1.2, 6.3.1.2)
std::vector<double> l1c_overlay(int prn);

//the L1CP chips whose spreading symbol is BOC(6,1) in its TMBOC (the rest
//are BOC(1,1)): chip t with t mod 33 = 0, 4, 6 or 29 (3.3)
inline bool l1c_tmboc6(int chip){const int u=chip%33;return (u==0)||(u==4)||(u==6)||(u==29);}

//the ICD's chips for the tests: the first or last n (24 for a ranging code,
//11 for an overlay) of a code made as above, as the ICD writes them (octal,
//MSB first: the 24 chips as 8 digits; an overlay's 11 after a 0 bit)
int l1c_octal(const std::vector<double> &code,bool last,int n);

}

#endif
