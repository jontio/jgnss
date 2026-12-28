#ifndef GNSS_NETWORK_H
#define GNSS_NETWORK_H

//A network of bases, for RTK tens of km from any one of them: a virtual
//base (VRS) made where the rover is.
//
//The bases (LINZ's PositioNZ stations: geodetic receivers, two or more
//bands, positions known) fix their own double difference ambiguities
//against one of them, the master: each satellite's wide lane from its
//Melbourne-Wubbena average, then its L1 from the ionosphere-free carrier
//phase, the troposphere's difference at the zenith between each two bases
//a state. With the integers known, each base's L1 carrier phase says the
//troposphere less the ionosphere there, and its two bands the ionosphere,
//each satellite against a reference, to millimetres; a plane through the
//master (where they're nothing) and the others gives them where the rover
//is. The master's L1 observations, moved there by the geometry and those,
//are what a base there would have seen: RTK against it is a short
//baseline again, with an L1-only rover, as the network's two bands took the
//ionosphere out.
//
//The bases' positions must be as they are now (each base's own: NGL's daily
//ones, say), not a datum's: NZGD2000's are 2000's, and over 50 km the bases
//have moved apart up to 36 cm since (some districts' against others').
//The rover's then in that frame too.

#include "ephemeris.h"
#include "pvt.h"
#include "rinex_obs.h"
#include "rtk.h"
#include "types.h"

#include <map>
#include <string>
#include <vector>

namespace gnss {

//one satellite at one base: L1/E1 and the second band (GPS's and QZSS's L2,
//Galileo's E5a)
struct NetObs
{
    SatId sat;
    double C1=NAN,L1=NAN,S1=NAN;   //m, cycles (RINEX's sign), dB-Hz
    double C2=NAN,L2=NAN;          //the second band's
    double f1=1575.42e6,f2=NAN;    //Hz
    bool half=false;               //L1's half cycle not known
    long long arc=-1;              //the same while both bands' carrier phases are continuous
};
struct NetEpoch
{
    int week=0;
    double t=0;                    //GPS time of week (the base's clock)
    std::vector<NetObs> obs;
};

//a base's RINEX 3 files one after another (GeoNet's 15 minute ones), each
//satellite's arc from the LLI of either band and gaps. BeiDou's is B1C
//alone (the SDR rover's), without a second band
class NetRinexSource
{
public:
    std::vector<std::string> files;
    double xyz[3]={0,0,0};         //the first file's APPROX POSITION XYZ
    bool next(NetEpoch &e);
private:
    size_t fi=0;
    bool is_open=false,head=false;
    RinexObsReader r;
    std::map<SatId,long long> arc;
    std::map<SatId,double> last;
    double prev=NAN;
    long long next_arc=1;
};

struct VrsSettings
{
    double mask=10;          //degrees (at each base)
    double fix_mask=15;      //degrees: fixed and given corrections from this up
    double confirm_s=60;     //s: a satellite's L1 fixed this long before its corrections are given
    double phase_sd=0.004;   //m, each band at each base, at the zenith (over sin(el))
    double wl_min_n=120;     //epochs of Melbourne-Wubbena average before its wide lane's fixed
    double wl_corr_s=30;     //s: its noise's memory (multipath): n epochs are n/this independent ones
    double wl_max_sd=0.1;    //cycles: its average's sigma at most
    double wl_max_frac=0.25; //cycles
    double wl_jump=4;        //cycles: an epoch this far from the average is a slip
    double gf_jump=0.05;     //m: the geometry free combination's step, a second, that's a slip
    double nl_max_sd=0.06;   //L1 cycles (in the narrow lane, 10.7 cm): the float's sigma at most
    double nl_max_frac=0.15; //cycles
    double zwd_sd=0.1;       //m: the zenith troposphere's difference between two bases, to start with
    double zwd_q=0.01*0.01/3600;//m^2/s: and how fast it changes
    //a fixed DD's ionosphere-free residual (a wrong L1 integer puts it a
    //narrow lane, 10.7 cm, out; its noise is several cm low down): its
    //average over check_s s past check unfixes it, an epoch past jump too
    double check=0.05,check_s=60,jump=0.25;
    double corrected_km=10;  //RtkObs::atmo_km of a corrected satellite at the virtual base
    double max_gap=5;        //s
    int min_corrected=3;     //a system's satellites corrected before its virtual ones are (else all its own, uncorrected)
};

class VrsNetwork
{
public:
    VrsSettings settings;
    struct Station
    {
        std::string name;
        double xyz[3]={0,0,0}; //its antenna reference point, ECEF m, now
    };
    std::vector<Station> stations;//[0] the master
    //every station's epoch at one time, in stations' order (null: none):
    //the master's must be there
    void update(const std::vector<const NetEpoch*> &eps,const EphemerisStore &store,const PvtSettings &ps);
    //the virtual base at x (ECEF, the rover's rough position) from the last
    //update's master epoch: false if none
    bool virtual_epoch(const double x[3],const EphemerisStore &store,const PvtSettings &ps,RtkEpoch &out);

    //what it's done, for the log
    struct Line
    {
        std::string name;
        double km=0;
        int sats=0,wl=0,nl=0;    //now: satellites both have, wide lanes and L1 fixed
        double zwd=NAN;          //the zenith troposphere's difference (m)
        long long slips=0,unfixed=0;
        double first_nl_t=NAN;   //(GPS time, s, of the first L1 fix)
    };
    std::vector<Line> lines() const;
    int corrected=0,uncorrected=0;//virtual satellites last time
    double first_corrected_t=NAN;//(GPS time, s, the virtual base's first corrected satellites)
    long long ref_changes=0,restarts=0;

private:
    struct Geo
    {
        double g=0,T=0,clk=0,el=0,az=0;
    };
    std::map<SatId,Geo> geo_of(const NetEpoch &e,const double x[3],const EphemerisStore &store,const PvtSettings &ps,const std::map<SatId,double> *code=nullptr) const;
    struct Sd
    {
        long long arc_m=-2,arc_a=-2;
        double last_t=-1e18;
        int mw_n=0;
        double mw_mean=0,mw_m2=0;    //(Welford's), wide lane cycles
        bool wl_fixed=false;
        double wl=0;                 //its wide lane integer (against the group's others)
        int i=-1;                    //its ionosphere-free ambiguity's state (m)
        bool nl_fixed=false;
        double n1=0;                 //its L1 integer
        double fixed_t=NAN;          //(GPS time it was fixed)
        double chk=0;                //(the check's average)
        int chk_n=0;
        double gf_last=NAN,gf_t=NAN;
        //this epoch
        bool now=false;
        double F1=0,F2=0,P1=0,P2=0,Fif=0,m=1,el=0,var=0;
        double ep=NAN,ec=NAN;        //(fixed) L1 phase's and code's atmosphere (m), against the group's common part
    };
    struct Baseline
    {
        int a=0;
        double en[2]={0,0};          //from the master, m
        double km=0;
        std::vector<double> x,P;     //[0] the zenith troposphere's difference, then the ambiguities
        std::map<SatId,Sd> sd;
        long long slips=0,unfixed=0;
        double first_nl_t=NAN;
        double last_t=NAN;
    };
    std::vector<Baseline> bl;
    bool have_master=false;
    NetEpoch master;
    std::map<SatId,Geo> master_geo;
    double master_lla[3]={0,0,0};
    void reset_sd(Baseline &b,Sd &s);
    void add_state(Baseline &b,double v,double var);
    void remove_state(Baseline &b,int i);
    void process(Baseline &b,const NetEpoch &e,const std::map<SatId,Geo> &ga,double t);
    //the virtual base
    struct Out
    {
        long long m_arc=-2;
        bool corrected=false;
        bool was_given=false;        //(given last time)
        unsigned basis=0;            //(the bases its corrections came from)
        long long arc=-1;
        double pc=0,cc=0;            //the corrections given (m), offsets in
    };
    std::map<SatId,Out> out;
    struct Group
    {
        bool corrected=false;
        SatId ref;
        bool have_ref=false;
        double off_p=0,off_c=0;
    };
    std::map<int,Group> groups;
    long long next_arc=1;
};

int net_group(const SatId &s);

}

#endif
