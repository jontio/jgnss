#ifndef GNSS_EPHEMERIS_FIT_H
#define GNSS_EPHEMERIS_FIT_H

//A BeiDou B-CNAV1 ephemeris (B1C's) in the D1 form, which is what RINEX 3's
//BeiDou records and RTCM 1042 carry (B1I's D1/D2 message). B-CNAV1's orbit
//has a semi-major axis rate (Adot) and a mean motion rate (dndot) the D1 form
//has nowhere for: dropping them put the satellites of a night's 82
//ephemerides 9.5 m out (median) within 30 minutes of toe, up to 59 m within
//the hour. So the D1 form's 15 orbit parameters are fitted (least squares,
//Gauss-Newton from those it had) to where the B-CNAV1 orbit puts the
//satellite every 2 minutes over +-span of its toe, in non-singular elements
//(e cos w, e sin w and M0+w, as near-circular orbits need: C29's e is
//0.0001): over +-1 hour 1.5 cm (median), 3.8 cm for 90% and 5 cm at worst
//on the same 82, 1.2 ms each. The clock is the same.

#include "ephemeris.h"

#include <cmath>

namespace gnss {

//the D1 form of a B-CNAV1 ephemeris: Adot and dndot 0 and the orbit fitted
//(if it had them), TGD1 B1C's pilot group delay and TGD2 0 (B-CNAV1 sends
//B2a's, which isn't B2I's). Any other back as it is. worst: the farthest the
//two put the satellite apart over the span (m)
Ephemeris bds_as_d1(const Ephemeris &cnav,double span=3600,double *worst=nullptr);

//A GPS or QZSS CNAV-2 ephemeris (L1C's) in the LNAV form, for RINEX 3 and
//RTCM 1019/1044, which have no record for CNAV-2: for QZS-1R, QZS-6 and
//QZS-7, which send no C/A (their L1C/B's LNAV can't be received here).
//CNAV-2's semi-major axis and mean motion rates have nowhere to go in LNAV,
//so its orbit is fitted as bds_as_d1's. The clock and TGD are as they are
//(QZSS's TGD is L1C/A's in both); IODE and IODC from its toe (toe/900 mod
//256: CNAV-2 has none); health all six bits if its L1C is unhealthy. Not
//CNAV-2's: back as it is
Ephemeris lnav_of_cnav2(const Ephemeris &cnav2,double span=3600,double *worst=nullptr);

//whether it has B-CNAV1's rates (a D1 one, or another system's, doesn't)
inline bool has_cnav_rates(const Ephemeris &e){return (e.sat.system==System::BeiDou)&&((e.adot!=0)||(e.dndot!=0));}

//whether it's B-CNAV1's (B1C's pilot group delay known, or the rates), so
//has a D1 form of its own
inline bool from_bcnav1(const Ephemeris &e){return (e.sat.system==System::BeiDou)&&(std::isfinite(e.tgd_b1cp)||has_cnav_rates(e));}

}

#endif
