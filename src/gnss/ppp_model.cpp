#include "ppp_model.h"

#include "bdgim.h"
#include "erp.h"
#include "ocean_tide.h"
#include "sun_moon.h"
#include "tides.h"
#include "windup.h"

#include <cmath>

namespace gnss {

void PppEpochEnv::at(const double rx[3],int week,double tow,const ErpReader *erp,
                     const BlqEntry *ocean)
{
    mjd=mjd_of_gps(week,tow);
    double xp=0,yp=0,ut1=0;
    const bool have_erp=(erp!=nullptr)&&erp->at(week,tow,xp,yp,ut1);
    sun_moon_ecef(mjd,have_erp?ut1:0.0,sun,moon);
    double solid[3],pole[3];
    //(the permanent tide stays in: rx is in the IGS/ITRF tide-free system,
    //which the added tide's permanent part brings to the instantaneous one)
    solid_earth_tide(rx,sun,moon,mjd,solid);
    if(have_erp)pole_tide(rx,mjd,xp,yp,pole);
    else for(int j=0;j<3;j++)pole[j]=0;
    for(int j=0;j<3;j++)tide[j]=solid[j]+pole[j];
    if(ocean)
    {
        //(ocean tide loading, at UTC: the model's arguments are UTC-based.
        //The leap seconds are seconds: until 7 December 2026 they were taken
        //off the MJD as days, and the loading was evaluated 18 days early)
        double oce[3];
        const double mjd_utc=mjd-gps_utc_leap_seconds(mjd)/86400.0;
        if(ocean_tide(rx,mjd_utc,*ocean,oce))
            for(int j=0;j<3;j++)tide[j]+=oce[j];
    }
}

double antex_satellite_azimuth(const double los[3],const double x[3],const double y[3])
{
    //(clockwise from +y toward +x as seen toward deep space: from +y, the
    //angle whose sine is along x)
    const double lx=los[0]*x[0]+los[1]*x[1]+los[2]*x[2];
    const double ly=los[0]*y[0]+los[1]*y[1]+los[2]*y[2];
    double az=std::atan2(lx,ly)*180.0/3.14159265358979323846;
    if(az<0)az+=360.0;
    return az;
}

bool PppWindup::at(const SatId &sat,int arc,const double rs[3],const double rr[3],const double rsun[3],double &cycles)
{
    double x[3],y[3],z[3];
    if(!nominal_attitude(rs,rsun,x,y,z))return false;
    auto it=prev_.find(sat);
    double prev=0;
    if((it!=prev_.end())&&(it->second.first==arc))prev=it->second.second;
    cycles=windup_cycles(rs,rr,x,y,prev);
    prev_[sat]=std::make_pair(arc,cycles);
    return true;
}

}
