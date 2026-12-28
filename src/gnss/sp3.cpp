#include "sp3.h"
#include "gps_time.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>

namespace gnss {

bool Sp3Reader::read(const std::string &filename,std::string &err)
{
    std::ifstream f(filename);
    if(!f)
    {
        err="can't open "+filename;
        return false;
    }
    d.clear();
    warn.clear();
    t0=NAN;
    t1=NAN;
    dt=NAN;
    std::string line;
    double t_epoch=NAN,t_prev=NAN;
    bool got_epoch=false;
    //(per satellite, the records left out and the first one's time)
    struct Dropped
    {
        int absent=0,bad=0,radius=0,order=0;
        double first=NAN;
    };
    std::map<SatId,Dropped> dropped;
    int bad_epochs=0;
    while(std::getline(f,line))
    {
        if(!line.empty()&&(line.back()=='\r'))line.pop_back();
        if(line.empty())continue;
        if(line[0]=='*')
        {
            //(an epoch: its calendar time as GPS)
            int y=0,mo=0,dd=0,h=0,mi=0;
            double s=0;
            if((std::sscanf(line.c_str()+1,"%d %d %d %d %d %lf",&y,&mo,&dd,&h,&mi,&s)!=6)||
               !std::isfinite(s)||(y<1980)||(y>2100)||(mo<1)||(mo>12)||(dd<1)||(dd>31)||
               (h<0)||(h>23)||(mi<0)||(mi>59)||(s<0)||(s>=61))
            {
                //(an epoch line that isn't one: its records go with it)
                t_epoch=NAN;
                bad_epochs++;
                continue;
            }
            int wk=0;
            double tow=0;
            gps_time_from_calendar(y,mo,dd,h,mi,s,wk,tow);
            t_epoch=(double)wk*604800.0+tow;
            got_epoch=true;
            if(!std::isfinite(t0)||(t_epoch<t0))t0=t_epoch;
            if(!std::isfinite(t1)||(t_epoch>t1))t1=t_epoch;
            //(the file's interval: its epochs' smallest step)
            if(std::isfinite(t_prev)&&(t_epoch>t_prev)&&(!std::isfinite(dt)||(t_epoch-t_prev<dt)))
                dt=t_epoch-t_prev;
            t_prev=t_epoch;
        }
        else if(line[0]=='P')
        {
            //(P G01 x y z clk [dx dy dz dclk]: km and microseconds)
            if(!got_epoch||!std::isfinite(t_epoch)||(line.size()<46))continue;
            const std::string id=line.substr(1,3);
            SatId sat;
            if(!SatId::parse(id,sat))continue;
            double x=0,y=0,z=0,c=0;
            if(std::sscanf(line.c_str()+4,"%lf %lf %lf %lf",&x,&y,&z,&c)!=4)continue;
            Dropped &dr=dropped[sat];
            auto drop=[&](int &count)
            {
                count++;
                if(!std::isfinite(dr.first))dr.first=t_epoch;
            };
            //(SP3's "bad or absent" position is 0.000000 in all three)
            if((x==0)&&(y==0)&&(z==0)){drop(dr.absent);continue;}
            if(!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(z)){drop(dr.bad);continue;}
            const double r=std::sqrt(x*x+y*y+z*z)*1000.0;
            if((r<1.0e7)||(r>5.0e7)){drop(dr.radius);continue;}
            Series &s=d[sat];
            if(!s.t.empty()&&!(t_epoch>s.t.back())){drop(dr.order);continue;}
            s.t.push_back(t_epoch);
            s.x.push_back(x*1000.0);
            s.y.push_back(y*1000.0);
            s.z.push_back(z*1000.0);
            //(a clock that isn't a number is no clock; the products' own
            //"no clock" 999999.999999 stays, at() knows it)
            s.c.push_back(std::isfinite(c)?c*1e-6:NAN);
        }
    }
    for(const auto &kv:dropped)
    {
        const Dropped &dr=kv.second;
        const int n=dr.absent+dr.bad+dr.radius+dr.order;
        if(n==0)continue;
        std::string why;
        auto add=[&](int k,const char *w)
        {
            if(k<=0)return;
            if(!why.empty())why+=", ";
            why+=std::to_string(k)+" "+w;
        };
        add(dr.absent,"bad or absent (0 0 0)");
        add(dr.bad,"not a number");
        add(dr.radius,"no orbit's radius");
        add(dr.order,"not after the one before");
        int y=0,mo=0,dd=0,h=0,mi=0;
        double s=0;
        const int wk=(int)std::floor(dr.first/604800.0);
        calendar_from_gps_time(wk,dr.first-(double)wk*604800.0,y,mo,dd,h,mi,s);
        char b[64];
        //(the file's own time, GPS time, said: gnss_ppp's console is shown in
        //the GUI as it is, where every other time is UTC's)
        std::snprintf(b,sizeof b,"%04d-%02d-%02d %02d:%02d GPS time",y,mo,dd,h,mi);
        warn.push_back(kv.first.str()+": "+std::to_string(n)+(n==1?" position":" positions")+
                       " left out ("+why+"), the first at "+b);
    }
    if(bad_epochs>0)
        warn.push_back(std::to_string(bad_epochs)+(bad_epochs==1?" epoch line":" epoch lines")+
                       " that aren't a time: their records left out");
    //(a satellite every record of which went has no series)
    for(auto it=d.begin();it!=d.end();)
    {
        if(it->second.t.empty())it=d.erase(it);
        else ++it;
    }
    if(d.empty())
    {
        err=filename+" has no satellite positions";
        return false;
    }
    //(one epoch only: the spacing from the series instead, else none)
    if(!std::isfinite(dt))
        for(const auto &kv:d)
            if(kv.second.t.size()>=2)
            {
                dt=kv.second.t[1]-kv.second.t[0];
                break;
            }
    return true;
}

//(Lagrange's weights at t on n+1 points: the polynomial through them)
static void lagrange(const std::vector<double> &t,double at,size_t i0,size_t n,double wt[])
{
    for(size_t i=0;i<n;i++)
    {
        double w=1;
        for(size_t j=0;j<n;j++)
            if(j!=i)w*=(at-t[i0+j])/(t[i0+i]-t[i0+j]);
        wt[i]=w;
    }
}

bool Sp3Reader::at(const SatId &sat,int week,double tow,double pos[3],double &clk) const
{
    auto it=d.find(sat);
    if(it==d.end())return false;
    const Series &s=it->second;
    const double t=(double)week*604800.0+tow;
    const size_t n=s.t.size();
    if((n==0)||(t<s.t.front()-1e-3)||(t>s.t.back()+1e-3))return false;
    //(the nearest epochs to either side, up to 5 each: 10-point Lagrange.
    //At the file's ends the window shifts inward to keep its 10 points
    //rather than shrinking to 6 one-sided ones, which were 2.4-6.6 m rms in
    //an IGS 15-minute file's last quarter hour against 2-6 mm shifted)
    size_t hi=(size_t)(std::lower_bound(s.t.begin(),s.t.end(),t)-s.t.begin());
    //(inside a gap of the satellite's records: one missing record (two of the
    //file's intervals) is bridged, a longer absence isn't)
    if((hi>0)&&(hi<n)&&(s.t[hi]-t>1e-6)&&std::isfinite(dt)&&(dt>0)&&(s.t[hi]-s.t[hi-1]>2.0*dt+1.0))
        return false;
    size_t i0=(hi<5)?0:hi-5;
    size_t cnt=std::min<size_t>(10,n);
    if(i0+cnt>n)i0=n-cnt;
    if(cnt<2)
    {
        //(one epoch only: it as it is)
        pos[0]=s.x[0];
        pos[1]=s.y[0];
        pos[2]=s.z[0];
        clk=s.c[0];
        return true;
    }
    //(at 10 points the polynomial can ring; IGS's own interpolation uses 10)
    std::vector<double> w(cnt);
    lagrange(s.t,t,i0,cnt,w.data());
    pos[0]=pos[1]=pos[2]=0;
    for(size_t i=0;i<cnt;i++)
    {
        pos[0]+=w[i]*s.x[i0+i];
        pos[1]+=w[i]*s.y[i0+i];
        pos[2]+=w[i]*s.z[i0+i];
    }
    //(the clock: linearly between the two nearest epochs, as the products'
    //are. 999999.999999 us, about a second, is the products' 'no clock'
    //marker: a sample with it (or any value no satellite's clock has) is
    //no clock, and neither is a time beside it, so the caller can use a
    //clock file instead)
    auto clock_ok=[](double c){return std::isfinite(c)&&(std::fabs(c)<1e-2);};
    if(hi==0)clk=clock_ok(s.c.front())?s.c.front():NAN;
    else if(hi>=n)clk=clock_ok(s.c.back())?s.c.back():NAN;
    else if(clock_ok(s.c[hi-1])&&clock_ok(s.c[hi]))
    {
        const double t1=s.t[hi-1],t2=s.t[hi];
        clk=s.c[hi-1]+(s.c[hi]-s.c[hi-1])*(t-t1)/(t2-t1);
    }
    else clk=NAN;
    return true;
}

}
