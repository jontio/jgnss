#include "rinex_clk.h"
#include "gps_time.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>

namespace gnss {

namespace {

std::string trim(const std::string &s)
{
    const size_t b=s.find_first_not_of(" \t"),e=s.find_last_not_of(" \t");
    return (b==std::string::npos)?std::string():s.substr(b,e-b+1);
}

//(a series' sampling: the median of its steps, so a stray close pair
//doesn't make every ordinary step look like a gap)
double median_step(const std::vector<double> &t)
{
    if(t.size()<2)return 0;
    std::vector<double> d;
    d.reserve(t.size()-1);
    for(size_t i=1;i<t.size();i++)d.push_back(t[i]-t[i-1]);
    std::nth_element(d.begin(),d.begin()+(long)(d.size()/2),d.end());
    return d[d.size()/2];
}

}

bool RinexClockReader::read(const std::string &filename,std::string &err)
{
    std::ifstream f(filename);
    if(!f)
    {
        err="can't open "+filename;
        return false;
    }
    sat_.clear();
    rec_.clear();
    warn_.clear();
    pcv_.clear();
    first_=NAN;
    last_=NAN;
    std::string line;
    bool header=true;
    //(the records left out: by satellite, and the first one's line number)
    std::map<std::string,int> dropped;
    std::map<std::string,long> first_line;
    long ln=0,short_lines=0;
    auto drop=[&](const std::string &id)
    {
        if(dropped[id]++==0)first_line[id]=ln;
    };
    while(std::getline(f,line))
    {
        ln++;
        if(!line.empty()&&(line.back()=='\r'))line.pop_back();
        if(header)
        {
            if(line.size()>60)
            {
                const std::string label=trim(line.substr(60));
                if(label=="END OF HEADER")header=false;
                //(the antenna model the clocks were made with: the first
                //system's, as the products have one for all)
                else if((label=="SYS / PCVS APPLIED")&&pcv_.empty()&&(line.size()>=60))
                {
                    const std::string file=trim(line.substr(20,40));
                    if(!file.empty())pcv_=file;
                }
            }
            if(header&&(line.compare(0,3,"AS ")!=0)&&(line.compare(0,3,"AR ")!=0))continue;
            header=false;
        }
        if(line.size()<4)continue;
        const std::string kind=line.substr(0,2);
        if((kind!="AS")&&(kind!="AR"))continue;
        //(AS G01 2026 12 01 00 00 0.00000000  1   -1.2e-04 [drift]: the
        //receiver's AR has a name in place of the satellite)
        std::string id;
        int y=0,mo=0,dd=0,h=0,mi=0,nval=0;
        double s=0,v1=0;
        if(kind=="AS")
        {
            char sv[16]={0};
            if(std::sscanf(line.c_str()+3,"%15s %d %d %d %d %d %lf %d %lf",sv,&y,&mo,&dd,&h,&mi,&s,&nval,&v1)<9)
            {
                short_lines++;
                continue;
            }
            id=sv;
        }
        else
        {
            //(the name: the four characters after 'AR '; a line too short to
            //hold its fields is no record (it was read past its end))
            if(line.size()<9)
            {
                short_lines++;
                continue;
            }
            id=line.substr(3,4);
            while(!id.empty()&&(id.back()==' '))id.pop_back();
            if(std::sscanf(line.c_str()+8,"%d %d %d %d %d %lf %d %lf",&y,&mo,&dd,&h,&mi,&s,&nval,&v1)<8)
            {
                //(RINEX clock 3.04's nine-character name, "AR WAB200CHE
                //2026 10 16 ...": CODE's MGEX clocks. Read as 3.00's four
                //characters, 39101 of a day's station lines were "too short"
                //and left out (the satellites' clocks were all there))
                if((line.size()>=14)&&(line[12]==' ')&&
                   (std::sscanf(line.c_str()+13,"%d %d %d %d %d %lf %d %lf",&y,&mo,&dd,&h,&mi,&s,&nval,&v1)>=8))
                {
                    id=line.substr(3,9);
                    while(!id.empty()&&(id.back()==' '))id.pop_back();
                }
                else
                {
                    short_lines++;
                    continue;
                }
            }
        }
        if((nval<1)||!(y>1980)||(y>2100)||(mo<1)||(mo>12)||(dd<1)||(dd>31)||(h<0)||(h>23)||
           (mi<0)||(mi>59)||!std::isfinite(s)||(s<0)||(s>=61))
        {
            if(nval>=1)drop(id);
            continue;
        }
        //(a value that can't be a clock: not finite, or for a satellite
        //beyond 10 ms, which no GNSS clock comes near)
        if(!std::isfinite(v1)||((kind=="AS")&&(std::fabs(v1)>=1e-2)))
        {
            drop(id);
            continue;
        }
        int wk=0;
        double tow=0;
        gps_time_from_calendar(y,mo,dd,h,mi,s,wk,tow);
        const double t=(double)wk*604800.0+tow;
        if(kind=="AS")
        {
            SatId sat;
            if(!SatId::parse(id,sat))continue;
            Series &q=sat_[sat];
            if(!q.t.empty()&&!(t>q.t.back()))
            {
                drop(id);
                continue;
            }
            q.t.push_back(t);
            q.c.push_back(v1);
            if(!std::isfinite(first_)||(t<first_))first_=t;
            if(!std::isfinite(last_)||(t>last_))last_=t;
        }
        else
        {
            Series &q=rec_[id];
            if(!q.t.empty()&&!(t>q.t.back()))
            {
                drop(id);
                continue;
            }
            q.t.push_back(t);
            q.c.push_back(v1);
        }
    }
    for(auto &kv:sat_)kv.second.dt=median_step(kv.second.t);
    for(auto &kv:rec_)kv.second.dt=median_step(kv.second.t);
    for(const auto &kv:dropped)
        warn_.push_back(kv.first+": "+std::to_string(kv.second)+(kv.second==1?" clock":" clocks")+
                        " left out (not a number, beyond 10 ms, or not after the one before), the first at line "+
                        std::to_string(first_line[kv.first]));
    if(short_lines>0)
        warn_.push_back(std::to_string(short_lines)+(short_lines==1?" clock line":" clock lines")+
                        " too short to hold a record: left out");
    if(sat_.empty()&&rec_.empty())
    {
        err=filename+" has no clock records";
        return false;
    }
    return true;
}

static bool interp(const std::vector<double> &t,const std::vector<double> &c,double dt,
                   double at,double &v)
{
    const size_t n=t.size();
    if(n==0)return false;
    if((at<t.front())||(at>t.back()))return false;
    const size_t hi=(size_t)(std::lower_bound(t.begin(),t.end(),at)-t.begin());
    if(hi==0)v=c.front();
    else if(hi>=n)v=c.back();
    else
    {
        const double t1=t[hi-1],t2=t[hi];
        //(one or two missing samples are bridged, a longer gap isn't: the
        //satellites' clocks wander too far in minutes for a straight line)
        if((t2-at>1e-6)&&(dt>0)&&(t2-t1>3.0*dt+1.0))return false;
        v=c[hi-1]+(c[hi]-c[hi-1])*(at-t1)/(t2-t1);
    }
    return true;
}

bool RinexClockReader::at(const SatId &sat,int week,double tow,double &clk) const
{
    auto it=sat_.find(sat);
    if(it==sat_.end())return false;
    return interp(it->second.t,it->second.c,bridge_gaps?0.0:it->second.dt,(double)week*604800.0+tow,clk);
}

bool RinexClockReader::at_receiver(const std::string &name,int week,double tow,double &clk) const
{
    auto it=rec_.find(name);
    if(it==rec_.end())return false;
    return interp(it->second.t,it->second.c,it->second.dt,(double)week*604800.0+tow,clk);
}

}
