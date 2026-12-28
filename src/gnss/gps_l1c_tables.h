#ifndef GNSS_GPS_L1C_TABLES_H
#define GNSS_GPS_L1C_TABLES_H

//IS-GPS-800J's tables for the L1C codes of PRNs 1..210 (GPS 1..63, QZSS
//193..202), made from the ICD by src/tools/make_l1c_tables.py
//(gps_l1c_tables.cpp). The codes are made from them by gps_l1c_codes.cpp

namespace gnss {
namespace l1c_tables {

//Table 6.2-1: the Legendre sequence of length 10223 in octal as the ICD
//prints it, 10224 bits whose first (0) isn't one
extern const char *const legendre_octal;

//Tables 3.2-2 and 6.3-1: a PRN's L1CP and L1CD Weil index w and insertion
//index p, and the ICD's first and last 24 chips of each code (octal)
struct Code
{
    int w_p,p_p;
    int first_p,last_p;
    int w_d,p_d;
    int first_d,last_d;
};
extern const Code codes[210];

//Tables 3.2-3 and 6.3-2: a PRN's overlay code L1CO, from S1's polynomial
//(octal 1,m10,...,m1,1) and initial condition (n11..n1), xor S2's (1+x^9+
//x^11) from its initial condition for PRNs 64..210 (0 for 1..63, which have
//no S2), and the ICD's first and last 11 bits (octal, a 0 bit then 11)
struct Overlay
{
    int s1_poly,s1_init,s2_init;
    int first,last;
};
extern const Overlay overlays[210];

//Tables 6.2-2..6.2-13: the rate 1/2 LDPC code of CNAV-2's subframe 2 (m 600,
//n 1200) or 3 (274, 548). Its parity check matrix H (m x n) is [A B T; C D
//E] with a gap g of 1: A is (m-g) x k, B (m-g) x g, T (m-g) x (m-g) lower
//triangular with ones on its diagonal, C g x k, D g x g, E g x (m-g), k=n-m
//the message bits. A codeword is the message s, then p1 (g), then p2 (m-g)
struct Ldpc
{
    int m,n,k,g;
    const unsigned short (*ones)[2];//(row, column) of H's ones, 0 based, row by row
    int count;
};
extern const Ldpc ldpc_sf2,ldpc_sf3;

}
}

#endif
