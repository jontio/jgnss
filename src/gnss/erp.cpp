#include "erp.h"
#include "sun_moon.h"

#include <cstdio>
#include <fstream>

namespace gnss {

//(MJD of the GPS epoch: 1980-01-06)
static const double GPS_MJD0=44244.0;

bool ErpReader::read(const std::string &filename,std::string &err)
{
    std::ifstream f(filename);
    if(!f)
    {
        err="can't open "+filename;
        return false;
    }
    mjd.clear();
    x_.clear();
    y_.clear();
    u_.clear();
    warn.clear();
    std::string line;
    //(Wuhan's version 2 files are scaled: the pole in 10^-6 arcseconds,
    //UT1-UTC in 0.1 microseconds, said in the header. IGS's own are
    //arcseconds and seconds. CODE's say the same units their own way, E-6"
    //and E-7S: read as arcseconds every record was 0.16 degrees out and
    //left out, so its MGEX finals' ERP never passed the download's check)
    double xs=1,us=1;
    //(GFZ's give UT1-TAI, its header's column "UT1 -TAI": UT1-UTC is that
    //plus TAI-UTC, the GPS leap seconds and 19 s (37 s since 2017). Read as
    //UT1-UTC every record was 37 s out and left out, so GFZ's rapid ERP,
    //the marker of its set, never passed the download's check)
    bool tai=false;
    int not_number=0,implausible=0,order=0;
    while(std::getline(f,line))
    {
        if(!line.empty()&&(line.back()=='\r'))line.pop_back();
        if(line.empty())continue;
        //(Wuhan's v2 files say "10**-6"" and "0.1 usec"; the IGS's own
        //weekly files spell the latter ".1us" - read as seconds it is
        //-690264 s, six days of Earth rotation, and the Sun, Moon and tide
        //that come of it are garbage)
        if(line.find("10**-6")!=std::string::npos||line.find("E-6\"")!=std::string::npos)xs=1e-6;
        if(line.find("0.1 usec")!=std::string::npos||line.find(".1us")!=std::string::npos||
           line.find("E-7S")!=std::string::npos)us=1e-7;
        if(line.find("UT1 -TAI")!=std::string::npos||line.find("UT1-TAI")!=std::string::npos)tai=true;
        double m=0,x=0,y=0,u=0;
        if(std::sscanf(line.c_str(),"%lf %lf %lf %lf",&m,&x,&y,&u)!=4)continue;
        if(!(m>40000)||!(m<100000))continue;
        if(!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(u))
        {
            not_number++;
            continue;
        }
        //(the pole is within a second of arc of the reference and UT1-UTC
        //within 0.9 s, so a record beyond 2" or 1 s is a bad number or units
        //the header was read wrongly for)
        const double xa=x*xs,ya=y*xs,ua=u*us+(tai?(double)(gps_utc_leap_seconds(m)+19):0.0);
        if((std::fabs(xa)>2.0)||(std::fabs(ya)>2.0)||(std::fabs(ua)>1.0))
        {
            implausible++;
            continue;
        }
        if(!mjd.empty()&&!(m>mjd.back()))
        {
            order++;
            continue;
        }
        mjd.push_back(m);
        x_.push_back(xa);
        y_.push_back(ya);
        u_.push_back(ua);
    }
    if(not_number>0)
        warn.push_back(std::to_string(not_number)+(not_number==1?" record":" records")+
                       " with a number that isn't one: left out");
    if(implausible>0)
        warn.push_back(std::to_string(implausible)+(implausible==1?" record":" records")+
                       " beyond any pole (2\") or UT1-UTC (1 s), bad numbers or units read wrongly: left out");
    if(order>0)
        warn.push_back(std::to_string(order)+(order==1?" record":" records")+
                       " not after the one before: left out");
    if(mjd.empty())
    {
        err=filename+" has no Earth rotation parameters"+
            ((implausible>0)?std::string(" that can be right (are its units what the header says?)"):std::string());
        return false;
    }
    return true;
}

bool ErpReader::at(int week,double tow,double &x,double &y,double &ut1) const
{
    const double m=GPS_MJD0+((double)week*604800.0+tow)/86400.0;
    const size_t n=mjd.size();
    if(n==0)return false;
    //(within a day beyond the first or the last record: that record held)
    if((m<mjd.front()-hold_days)||(m>mjd.back()+hold_days))return false;
    size_t hi=0;
    while((hi<n)&&(mjd[hi]<m))hi++;
    if(hi==0)
    {
        x=x_.front();
        y=y_.front();
        ut1=u_.front();
    }
    else if(hi>=n)
    {
        x=x_.back();
        y=y_.back();
        ut1=u_.back();
    }
    else
    {
        const double f=(m-mjd[hi-1])/(mjd[hi]-mjd[hi-1]);
        x=x_[hi-1]+(x_[hi]-x_[hi-1])*f;
        y=y_[hi-1]+(y_[hi]-y_[hi-1])*f;
        ut1=u_[hi-1]+(u_[hi]-u_[hi-1])*f;
    }
    return true;
}

}
