#ifndef GNSS_EPHEMERIS_H
#define GNSS_EPHEMERIS_H

#include "types.h"

#include <functional>
#include <map>
#include <string>
#include <vector>

namespace gnss {

//when nav data were sent (RINEX 4's transmission time, t_tm): the sending
//system's time, its week in GPS's numbering (BDT's + 1356, GST's + 1024);
//week 0 if not known
struct SentTime
{
    int week=0;
    double tow=0;
    bool known() const {return week>0;}
};

//broadcast ephemeris and clock for one satellite (Keplerian elements, the
//same model for GPS LNAV and Galileo I/NAV). From a RINEX nav file or decoded
//from the nav data. Angles are radians.
struct Ephemeris
{
    SatId sat;
    double m0=0,dn=0,e=0,sqrtA=0,omg0=0,i0=0,w=0,odot=0,idot=0;
    double cuc=0,cus=0,crc=0,crs=0,cic=0,cis=0;
    double toe=0;   //seconds of week
    double iode=0;  //GPS IODE, Galileo IODnav
    int week=0;     //continuous GPS week of toe (Galileo: GST week + 1024)
    double toc=0;   //seconds of week
    double af0=0,af1=0,af2=0;
    double tgd=0;   //GPS TGD

    //more from the nav data (and RINEX)
    int iodc=-1;          //GPS
    int health=0;         //GPS 6 bit health; Galileo as RINEX (bit 0 E1B DVS, 1-2 E1B HS, 3-8 E5a and E5b's: decoded ones have just E1B's)
    int ura=0;            //GPS URA index, Galileo SISA index (RINEX has metres: ura_metres, ura_index)
    double bgd_e1e5a=0;   //Galileo
    double bgd_e1e5b=0;   //Galileo (E1 single frequency users use this one)
    //BeiDou: tgd is TGD1 (B1I against B3I, which the broadcast clock is for)
    //and tgd2 TGD2 (B2I); tgd_b1cp B1C's pilot (B-CNAV1), NAN if not known
    //(RINEX 3 hasn't got it: then TGD1 stands in). week is BDT's week + 1356
    //(GPS's numbering), toe and toc are BDT seconds of week
    double tgd2=0;
    double tgd_b1cp=NAN;
    //(B-CNAV1, as GPS CNAV: the semi-major axis's rate (m/s) and the mean
    //motion correction's (rad/s^2), about toe; 0 for the others)
    double adot=0,dndot=0;
    //(B-CNAV1's too, for RINEX 4's record of it: the satellite type (1 GEO,
    //2 IGSO, 3 MEO; 0 not known), B1C data's inter-signal correction, and
    //subframe 3's accuracy indices (NAN not known: SISAIoe and SISAIocb are
    //signed, -16..15, oc1, oc2 and SISMAI not; a nav file's kept as they
    //are), t_op (s of the week) and AIF. Its HS is health's bits 0-1, SIF
    //bit 2 and DIF bit 3)
    int sat_type=0;
    double isc_b1cd=NAN;
    double sismai=NAN,sisai_oe=NAN,sisai_ocb=NAN,sisai_oc1=NAN,sisai_oc2=NAN;
    double t_op=NAN;
    int aif=0;
    //(GPS's and QZSS's CNAV-2, from L1C: cnav2. It has no IODE, so iode is
    //-1 and an SBAS's corrections never match it. ura is URA_ED's index,
    //and these NED's; the inter-signal corrections (s, NAN not known) of
    //L1C's pilot and data from L1 P(Y) (QZSS: from L1C/A), and of L1 C/A,
    //L2C and L5 from subframe 3's page 1; isf the integrity status flag;
    //t_op its top, wn_op its week (8 bits); health is L1C's health bit)
    bool cnav2=false;
    int ura_ned0=0,ura_ned1=0,ura_ned2=0,isf=0,wn_op=0;
    double isc_l1cp=NAN,isc_l1cd=NAN,isc_l1ca=NAN,isc_l2c=NAN,isc_l5i5=NAN,isc_l5q5=NAN;
    SentTime sent;        //when it was sent
    std::string source;   //"rinex" or "decoded"
    //an almanac's orbit (ephemeris_from_almanac): week and toe are its toa's,
    //exactly, and it's used up to 2 weeks on, so satellite_position takes
    //the time from it as it is. An ephemeris's is wrapped to within half a
    //week of its toe, which an almanac more than 3.5 days old can't be
    bool from_almanac=false;
    //healthy for this receiver (Galileo: its E1-B signal, whatever E5's;
    //QZSS: whatever its L6 signal's, the lowest bit, as RTKLIB)
    bool healthy_e1() const {return (cnav2?health:((sat.system==System::Galileo)?(health&7):(sat.qzss()?(health&0x3E):health)))==0;}
    //a BeiDou GEO satellite (its orbit is worked out differently, and it has no B1C)
    bool bds_geo() const {return (sat.system==System::BeiDou)&&((sat.prn<=5)||(sat.prn>=59));}
};

//the accuracy a GPS URA index or Galileo SISA index stands for, in metres as
//RINEX has it (GPS 2^(1+N/2) rounded to a decimal for N<=6, 2^(N-2) up to
//8192; Galileo 0.01 m steps to 0.49, 0.02 to 0.98, 0.04 to 1.96, 0.16 to 6,
//and -1 for "no accuracy prediction" (255)), and back
double ura_metres(System system,int index);
int ura_index(System system,double metres);

//GPS-UTC (or GST-UTC) parameters
struct UtcParams
{
    double A0=0,A1=0,A2=0;//(A2: BeiDou's B-CNAV1 only)
    int tot=0,wnt=0;
    int dt_ls=18,wn_lsf=0,dn=0,dt_lsf=18;
    bool valid=false;
    SentTime sent;
    //GPS-UTC (s) at GPS time week,tow (GST-UTC at GST: the same seconds):
    //dt_ls until the leap second wn_lsf/dn/dt_lsf schedules has passed,
    //dt_lsf from then on (IS-GPS-200 20.3.3.5.2.4; Galileo's the same). It
    //comes at the end of UTC day dn (1 the week's first) of week wn_lsf; a
    //positive one's second, in_leap, is 23:59:60. wn_lsf as sent (8 bits) or
    //resolved, GPS's week or Galileo's GST week (they agree mod 256): taken
    //to be within 128 weeks of now. (Not BeiDou's: its days and weeks are
    //BDT's)
    int leap_at(int week,double tow,bool *in_leap=nullptr) const;
};

//GST-GPS time offset (Galileo word type 10)
struct GgtoParams
{
    double A0G=0,A1G=0;
    int t0G=0,wn0G=0;
    bool valid=false;
    SentTime sent;
    //GST-GPS in seconds at GPS time week,tow
    double offset(int week,double tow) const;
};

//BeiDou's time against another system's (B-CNAV1 BGTO, BDS-SIS-ICD-B1C
//7.13): t_BD - (t_GNSS - 14 s for GPS and Galileo, by definition) = A0 +
//A1 dt + A2 dt^2 with dt = t_BD - t0 (weeks from wn0, a BDT week)
struct BgtoParams
{
    double A0=0,A1=0,A2=0;
    int t0=0,wn0=0;
    bool valid=false;
    SentTime sent;
    //in seconds at GPS time week (GPS's numbering), tow
    double offset(int gps_week,double gps_tow) const;
};

//BeiDou's BDGIM ionosphere coefficients (B-CNAV1 page type 1), TECu
struct BdgimParams
{
    double alpha[9]={0,0,0,0,0,0,0,0,0};
    bool valid=false;
    SentTime sent;
};

//Klobuchar ionosphere coefficients from the nav data
struct IonoParams
{
    double alpha[4]={0,0,0,0};
    double beta[4]={0,0,0,0};
    bool valid=false;
    SentTime sent;
};

//Galileo's NeQuick G coefficients (effective ionisation level), I/NAV word type 5
struct NeQuickParams
{
    double ai[3]={0,0,0};//sfu, sfu/deg, sfu/deg^2
    int flags=0;         //the 5 regions' disturbance flags (region 1 bit 4)
    bool valid=false;
    SentTime sent;
};

//all the ephemerides we know about
class EphemerisStore
{
public:
    void add(const Ephemeris &eph);
    void clear();

    //the ephemeris with the toe closest to the requested time, nullptr if
    //none (GPS and QZSS: an LNAV one within 4 hours over a CNAV-2 one)
    const Ephemeris *closest(const SatId &sat,int week,double tow) const;
    //the same of CNAV-2's ones (cnav2) or the others only
    const Ephemeris *closest_of(const SatId &sat,bool cnav2,int week,double tow) const;
    //the one with this IODE (GPS; IODnav for Galileo) closest to the time, nullptr if none
    const Ephemeris *with_iode(const SatId &sat,int iode,int week,double tow) const;

    bool has(const SatId &sat) const {return eph.count(sat)>0;}
    size_t size() const;
    int most_common_week() const;

    IonoParams gps_iono;
    NeQuickParams gal_iono;
    UtcParams gps_utc;
    UtcParams gal_utc;
    GgtoParams ggto;
    //BeiDou (B-CNAV1 subframe 3): BDT-UTC, BDT against GPS and Galileo time,
    //the BDGIM ionosphere
    UtcParams bds_utc;
    BgtoParams bgto_gps,bgto_gal;
    BdgimParams bds_iono;

    //a satellite's health (as Ephemeris::health) for every ephemeris of it
    //(BeiDou's comes in subframe 3, apart from its ephemeris)
    void set_health(const SatId &sat,int health);
    //the bits of mask of it, for its ephemerides of one kind (CNAV-2 or the
    //others), the rest of each kept: how many changed (Galileo's E1-B from
    //each word type 5, GPS's from each subframe 1: their health can change
    //within an issue, which isn't sent again as a new one)
    int set_health_bits(const SatId &sat,bool cnav2,int mask,int health);
    //CNAV-2 subframe 3 page 1's ISCs (s: L1 C/A, L2C, L5I5, L5Q5) for a
    //satellite's CNAV-2 ephemerides
    void set_cnav2_iscs(const SatId &sat,double l1ca,double l2c,double l5i5,double l5q5);

    //every ephemeris (for writing out)
    std::vector<Ephemeris> all() const;
    //a BeiDou satellite's B1C pilot group delay (TGD_B1Cp, s) from the latest
    //B-CNAV1 ephemeris of it there's been (decoded, or the state's), NAN if
    //none: for its ephemerides from a RINEX 3 nav file, which only have
    //B1I's TGD1 (0.5 to 1.5 m different on the 28 November recording)
    double b1c_tgd(const SatId &sat) const;
    //add unless we already have this one (same sat, toe, IOD). returns true if added
    bool add_if_new(const Ephemeris &eph);
    //take out every ephemeris pick says to: how many
    int remove_if(const std::function<bool(const Ephemeris&)> &pick);

private:
    std::map<SatId,std::vector<Ephemeris>> eph;
    std::map<SatId,std::pair<double,double>> b1c;//(the ephemeris's time, TGD_B1Cp)
};

}

#endif
