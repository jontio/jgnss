#include "ephemeris_check.h"
#include "satpos.h"

#include <cmath>

namespace gnss {

static void position_at(const Ephemeris &e,int week,double tow,double p[3])
{
    SatPosOptions opt;
    double b;
    satellite_position(e,week,tow,false,opt,p,b);
}

double ephemeris_vs_almanac(const Ephemeris &e,const AlmanacStore &alm)
{
    Almanac a;
    if(!alm.get(e.sat,a))return NAN;
    //(BeiDou's reduced almanac, page type 2, can't say: no eccentricity, the
    //nominal inclination and its phases to pi/64 put the satellite 225 to
    //1171 km from its ephemeris fresh (41 of 43 past not_its_own_m), more as
    //it ages. It counts as no almanac, as before page type 2 comes: until a
    //midi one did, every B-CNAV1 frame of a satellite under its system's
    //strongest was taken for another's signal and dropped, and a strong
    //one's almanac was thrown away and came back, round and round)
    if(a.reduced())return NAN;
    if(std::abs((e.toe-a.toa)+604800.0*(e.week-a.week))>14*86400.0)return NAN;
    double p[3],q[3];
    position_at(e,e.week,e.toe,p);
    position_at(ephemeris_from_almanac(a),e.week,e.toe,q);
    return std::sqrt((p[0]-q[0])*(p[0]-q[0])+(p[1]-q[1])*(p[1]-q[1])+(p[2]-q[2])*(p[2]-q[2]));
}

const char *const base_ephemeris_source="RTCM (base)";

//(how far two ephemerides put the satellite at a's toe, NAN if their toes
//are over 2 hours apart: one evaluated past its fit says little)
static double apart_at_toe(const Ephemeris &a,const Ephemeris &b)
{
    if((a.sat!=b.sat)||(a.cnav2!=b.cnav2))return NAN;
    if(std::abs((a.toe-b.toe)+604800.0*(a.week-b.week))>2*3600.0)return NAN;
    double p[3],q[3];
    position_at(a,a.week,a.toe,p);
    position_at(b,a.week,a.toe,q);
    return std::sqrt((p[0]-q[0])*(p[0]-q[0])+(p[1]-q[1])*(p[1]-q[1])+(p[2]-q[2])*(p[2]-q[2]));
}

static bool same_iod(const Ephemeris &a,const Ephemeris &b)
{
    return (a.sat==b.sat)&&(a.week==b.week)&&(a.toe==b.toe)&&(a.iode==b.iode)&&(a.cnav2==b.cnav2);
}

bool add_base_ephemeris(EphemerisStore &st,const Ephemeris &e,bool *refused,double *off)
{
    if(refused)*refused=false;
    if(off)*off=NAN;
    double worst=NAN;
    for(const Ephemeris &o:st.all())
    {
        if((o.sat!=e.sat)||(o.source==base_ephemeris_source))continue;
        if(same_iod(o,e))return false;
        const double d=apart_at_toe(e,o);
        if(std::isfinite(d)&&!(d<=worst))worst=d;
    }
    if(std::isfinite(worst)&&(worst>base_ephemeris_agree_m))
    {
        if(refused)*refused=true;
        if(off)*off=worst;
        return false;
    }
    return st.add_if_new(e);
}

bool add_own_ephemeris(EphemerisStore &st,const Ephemeris &e,int *dropped,double *off)
{
    int replaced=0,away=0;
    double worst=NAN;
    const int n=st.remove_if([&](const Ephemeris &o)
    {
        if((o.sat!=e.sat)||(o.source!=base_ephemeris_source))return false;
        if(same_iod(o,e))
        {
            replaced++;
            return true;
        }
        const double d=apart_at_toe(o,e);
        if(std::isfinite(d)&&(d>base_ephemeris_agree_m))
        {
            away++;
            if(!(d<=worst))worst=d;
            return true;
        }
        return false;
    });
    (void)n;
    if(dropped)*dropped=away;
    if(off)*off=worst;
    const bool added=st.add_if_new(e);
    return added||(replaced>0);
}

bool same_orbit(const Ephemeris &a,const Ephemeris &b)
{
    if(a.sat.system!=b.sat.system)return false;
    if(std::abs((a.toe-b.toe)+604800.0*(a.week-b.week))>4*3600.0)return false;
    double p[3],q[3];
    position_at(a,a.week,a.toe,p);
    position_at(b,a.week,a.toe,q);
    return std::sqrt((p[0]-q[0])*(p[0]-q[0])+(p[1]-q[1])*(p[1]-q[1])+(p[2]-q[2])*(p[2]-q[2]))<1000;
}

}
