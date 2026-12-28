#include "sky_predict.h"
#include "coords.h"
#include "satpos.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>

namespace gnss {

static const double L1=1575.42e6;

std::vector<PredictedSat> predict_sky(const EphemerisStore &eph,const AlmanacStore &alm,int week,double tow,const double rx[3],double elevation_mask,bool unhealthy_too)
{
    double lat,lon,h;
    ecef_to_lla(rx[0],rx[1],rx[2],lat,lon,h);
    //the orbit of each satellite: an ephemeris near the time, else the almanac
    std::map<SatId,std::pair<Ephemeris,bool>> orbit;
    for(const Ephemeris &e:eph.all())
    {
        double age=std::abs((tow-e.toe)+604800.0*(week-e.week));
        //(BeiDou's: a search window from up to 2 days old. BDS-3's broadcast
        //orbits, 8 hours on, still had the Doppler to 0.1 Hz; the channels
        //search for the code and the secondary code themselves)
        if(age>((e.sat.system==System::BeiDou)?2*86400.0:4*3600.0))continue;
        auto it=orbit.find(e.sat);
        if(it!=orbit.end())
        {
            const Ephemeris &o=it->second.first;
            double age_o=std::abs((tow-o.toe)+604800.0*(week-o.week));
            if(age_o<=age)continue;
        }
        orbit[e.sat]={e,true};
    }
    for(const Almanac &a:alm.all())
    {
        if(orbit.count(a.sat))continue;
        double age=std::abs((tow-a.toa)+604800.0*(week-a.week));
        if(age>14*86400)continue;
        orbit[a.sat]={ephemeris_from_almanac(a),false};
    }
    std::vector<PredictedSat> out;
    SatPosOptions opt;
    for(const auto &kv:orbit)
    {
        const Ephemeris &e=kv.second.first;
        if(!e.healthy_e1()&&!unhealthy_too)continue;
        //Galileo orbits are in GST, a few ns from GPS time, which doesn't matter here
        double p0[3],p1[3],b;
        satellite_position(e,week,tow-0.5,false,opt,p0,b);
        satellite_position(e,week,tow+0.5,false,opt,p1,b);
        double S[3]={(p0[0]+p1[0])/2,(p0[1]+p1[1])/2,(p0[2]+p1[2])/2};
        double az,el,r;
        ecef_to_aer(S[0],S[1],S[2],lat,lon,h,az,el,r);
        if(el<elevation_mask)continue;
        double r0=std::sqrt(std::pow(p0[0]-rx[0],2)+std::pow(p0[1]-rx[1],2)+std::pow(p0[2]-rx[2],2));
        double r1=std::sqrt(std::pow(p1[0]-rx[0],2)+std::pow(p1[1]-rx[1],2)+std::pow(p1[2]-rx[2],2));
        PredictedSat p;
        p.sat=kv.first;
        p.elevation=el;
        p.azimuth=az;
        //the satellite's clock drift (af1) shows up as Doppler too
        p.doppler=-(r1-r0)/SPEED_OF_LIGHT*L1+e.af1*L1;
        p.from_ephemeris=kv.second.second;
        out.push_back(p);
    }
    std::sort(out.begin(),out.end(),[](const PredictedSat &a,const PredictedSat &b){return a.elevation>b.elevation;});
    return out;
}

std::string predicted_sky_str(const std::vector<PredictedSat> &sky,double elevation_mask)
{
    char buf[64];
    snprintf(buf,sizeof(buf),"%d above %.0f deg:",(int)sky.size(),elevation_mask);
    std::string s=buf;
    for(const PredictedSat &p:sky)
    {
        snprintf(buf,sizeof(buf)," %s %+.0f%s",p.sat.str().c_str(),p.doppler,p.from_ephemeris?"":"a");
        s+=buf;
    }
    return s;
}

}
