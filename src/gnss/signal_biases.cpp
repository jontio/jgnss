#include "signal_biases.h"
#include "gps_time.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <sstream>
#include <vector>

namespace gnss {

static const double C_NS=0.299792458;//m per ns

//(Bias-SINEX's YYYY:DDD:SSSSS in GPS time (TIME_SYSTEM G), as seconds since
//the GPS epoch, the batch's week*604800+tow. 0000:000:00000 is an open end:
//false. A two-digit year (the format's 0.01) is 19YY from 80, else 20YY)
static bool sinex_time(const std::string &s,double &t)
{
    int y=0,doy=0,sod=0;
    if(std::sscanf(s.c_str(),"%d:%d:%d",&y,&doy,&sod)!=3)return false;
    if((y==0)&&(doy==0)&&(sod==0))return false;
    if(y<100)y+=(y>=80)?1900:2000;
    if((doy<1)||(doy>366)||(sod<0)||(sod>86400))return false;
    static const int mdays[12]={31,28,31,30,31,30,31,31,30,31,30,31};
    const bool leap=((y%4==0)&&(y%100!=0))||(y%400==0);
    int m=0,d=doy;
    while(m<12)
    {
        const int n=mdays[m]+(((m==1)&&leap)?1:0);
        if(d<=n)break;
        d-=n;
        m++;
    }
    if(m>=12)return false;
    int week=0;
    double sow=0;
    gps_time_from_calendar(y,m+1,d,0,0,0.0,week,sow);
    t=(double)week*604800.0+sow+(double)sod;
    return true;
}

bool SignalBiases::read(const std::string &path,std::string &err)
{
    std::ifstream f(path);
    if(!f)
    {
        err="can't open "+path;
        return false;
    }
    links.clear();
    records_.clear();
    clock_ref_.clear();
    apc_model_.clear();
    std::string line;
    bool in_solution=false,in_description=false;
    //(its fixed columns: " DSB  G063 G01           C1C  C5Q  2026:334:00000 2026:335:00000 ns   value sd",
    //BIAS 1-4, SVN 6-9, PRN 11-13, SITE 15-23 (blank: a satellite's), OBS1
    //25-28, OBS2 30-33 (blank: an OSB), BIAS_START 35-48, BIAS_END 50-63,
    //UNIT 65-68, VALUE 70-90, STD_DEV 92-102, and the optional SLOPE
    //104-124 and its STD_DEV 126-136)
    auto field=[&](size_t at,size_t n)
    {
        if(line.size()<=at)return std::string();
        std::string s=line.substr(at,n);
        const size_t b=s.find_first_not_of(' '),e=s.find_last_not_of(' ');
        return (b==std::string::npos)?std::string():s.substr(b,e-b+1);
    };
    auto code=[](const std::string &t){return (t.size()==3)&&(t[0]=='C')&&std::isdigit((unsigned char)t[1]);};
    auto phase=[](const std::string &t){return (t.size()==3)&&(t[0]=='L')&&std::isdigit((unsigned char)t[1]);};
    auto number=[](const std::string &val,double &v)
    {
        char *end=nullptr;
        v=std::strtod(val.c_str(),&end);
        return !val.empty()&&end&&(*end==0)&&std::isfinite(v);
    };
    while(std::getline(f,line))
    {
        if(!line.empty()&&(line.back()=='\r'))line.pop_back();
        if(line.rfind("+BIAS/SOLUTION",0)==0)in_solution=true;
        else if(line.rfind("-BIAS/SOLUTION",0)==0)in_solution=false;
        else if(line.rfind("+BIAS/DESCRIPTION",0)==0)in_description=true;
        else if(line.rfind("-BIAS/DESCRIPTION",0)==0)in_description=false;
        if(in_description&&(line.size()>1)&&(line[0]==' '))
        {
            //(" SATELLITE_CLOCK_REFERENCE_OBSERVABLES   G  C1W  C2W", " APC_MODEL   IGS20_2444.ATX")
            std::istringstream in(line);
            std::string key;
            in>>key;
            if(key=="SATELLITE_CLOCK_REFERENCE_OBSERVABLES")
            {
                std::string sys,c;
                if((in>>sys)&&(sys.size()==1))
                {
                    std::vector<std::string> &v=clock_ref_[sys[0]];
                    while(in>>c)if(code(c))v.push_back(c);
                }
            }
            else if(key=="APC_MODEL")in>>apc_model_;
            continue;
        }
        if(!in_solution||(line.size()<91)||(line[0]!=' '))continue;
        const std::string kind=field(1,4);
        if((kind!="DSB")&&(kind!="OSB"))continue;
        if(!field(15,9).empty())continue;//(a station's)
        SatId sat;
        const std::string prn=field(11,3);
        if((prn.size()!=3)||!SatId::parse(prn,sat))continue;
        const bool dsb=(kind=="DSB");
        const std::string a=field(25,4),b=dsb?field(30,4):std::string("*");
        const std::string unit=field(65,4);
        double v=0;
        if(!number(field(70,21),v))continue;
        //(every OSB record by time, code and phase: ambiguity resolution's)
        if(!dsb&&(code(a)||phase(a))&&((unit=="ns")||(unit=="cyc")))
        {
            BiasRecord r;
            r.value=v;
            r.cycles=(unit=="cyc");
            double t=0;
            if(sinex_time(field(35,14),t))r.t0=t;
            if(sinex_time(field(50,14),t))r.t1=t;
            //(the slope: the fourth item from the unit on (unit, value,
            //its sd, slope, its sd), so a value a column too wide can't
            //hand a truncated number to the slope's fixed columns)
            std::istringstream tail(line.substr(65));
            std::string tok[4];
            for(int k=0;k<4;k++)tail>>tok[k];
            double sl=0;
            if(!tok[3].empty()&&number(tok[3],sl))
            {
                r.slope=sl;
                r.slope_given=true;
            }
            if(r.t1>r.t0)records_[sat][a].push_back(r);
        }
        if(!code(a)||(dsb&&!code(b)))continue;//(code delays only: not phase)
        if(unit!="ns")continue;
        //(the first of a satellite's pair in the file is kept: a daily file has one)
        auto &g=links[sat];
        if(!g[a].count(b))
        {
            g[a][b]=v;
            g[b][a]=-v;
        }
    }
    //(each signal's records in time order, for the search by time)
    for(auto &s:records_)
        for(auto &sig:s.second)
            std::stable_sort(sig.second.begin(),sig.second.end(),
                             [](const BiasRecord &x,const BiasRecord &y){return x.t0<y.t0;});
    if(links.empty())
    {
        err=path+" has no satellite code biases (DSB or OSB)";
        return false;
    }
    return true;
}

double SignalBiases::path(const std::map<std::string,std::map<std::string,double>> &g,const std::string &a,const std::string &b) const
{
    if(!g.count(a)||!g.count(b))return NAN;
    if(a==b)return 0;
    //(breadth first: the fewest links, each one's own error added)
    std::map<std::string,double> got;
    std::deque<std::string> q;
    got[a]=0;
    q.push_back(a);
    while(!q.empty())
    {
        const std::string s=q.front();
        q.pop_front();
        for(const auto &kv:g.at(s))
        {
            if(got.count(kv.first))continue;
            got[kv.first]=got[s]+kv.second;
            if(kv.first==b)return got[kv.first];
            q.push_back(kv.first);
        }
    }
    return NAN;
}

//(a signal's other trackings: the same signal, the same delay to a few
//tenths of a ns. The signal itself first)
static std::vector<std::string> signal_trackings(const SatId &sat,const std::string &s)
{
    std::vector<std::string> v{s};
    if(s.size()!=3)return v;
    const char band=s[1];
    const bool bds=(sat.system==System::BeiDou);
    const bool gal=(sat.system==System::Galileo);
    std::string same;
    if(band=='5')same=bds?"PXD":"QXI";
    else if((band=='1')&&gal)same="CXB";
    for(char c:same)if(c!=s[2])v.push_back(std::string("C")+band+c);
    return v;
}

int SignalBiases::complete_from(const SignalBiases &other,std::vector<std::string> *added_signals)
{
    int added=0;
    for(auto &sk:links)
    {
        const SatId &sat=sk.first;
        const auto ot=other.links.find(sat);
        if(ot==other.links.end())continue;
        auto &g=sk.second;
        //(how many links a node is from the reference, -1 if it isn't tied)
        auto hops=[&](const std::string &from)
        {
            if(!g.count(from))return -1;
            std::map<std::string,int> d;
            std::deque<std::string> q;
            d[from]=0;
            q.push_back(from);
            while(!q.empty())
            {
                const std::string x=q.front();
                q.pop_front();
                if(x=="*")return d[x];
                for(const auto &kv:g.at(x))
                    if(!d.count(kv.first))
                    {
                        d[kv.first]=d[x]+1;
                        q.push_back(kv.first);
                    }
            }
            return -1;
        };
        //(the name this file reaches the reference by for a signal (its own,
        //else another tracking of it) and how far; empty when none reaches)
        auto reach=[&](const std::string &sig,int &h)->std::string
        {
            for(const std::string &x:signal_trackings(sat,sig))
            {
                h=hops(x);
                if(h>=0)return x;
            }
            h=-1;
            return std::string();
        };
        //(in rounds, each taking the DSBs whose tied end is nearest the
        //reference: a signal is tied through the fewest of CAS's delays, an
        //OSB's own signal before one tied through others)
        for(;;)
        {
            struct Cand {std::string fresh,tie;double v;};
            std::vector<Cand> cands;
            int best=-1;
            for(const auto &a:ot->second)
                for(const auto &b:a.second)
                {
                    if((a.first=="*")||(b.first=="*"))continue;
                    int ha=-1,hb=-1;
                    const std::string ra=reach(a.first,ha),rb=reach(b.first,hb);
                    if(ra.empty()==rb.empty())continue;
                    const int h=ra.empty()?hb:ha;
                    if((best>=0)&&(h>best))continue;
                    if(h<best)cands.clear();
                    best=h;
                    //(b.second is a less b, ns: the new end less the one tied)
                    cands.push_back(ra.empty()?Cand{a.first,rb,b.second}:Cand{b.first,ra,-b.second});
                }
            if(cands.empty())break;
            const int before=added;
            for(const Cand &c:cands)
            {
                //(tied already, this round)
                if(hops(c.fresh)>=0)continue;
                g[c.fresh][c.tie]=c.v;
                g[c.tie][c.fresh]=-c.v;
                added++;
                if(added_signals)
                {
                    const std::string name=sat.str().substr(0,1)+":"+c.fresh;
                    if(std::find(added_signals->begin(),added_signals->end(),name)==added_signals->end())
                        added_signals->push_back(name);
                }
            }
            if(added==before)break;
        }
    }
    return added;
}

double SignalBiases::dsb(const SatId &sat,const std::string &a,const std::string &b) const
{
    auto it=links.find(sat);
    if(it==links.end())return NAN;
    const auto &g=it->second;
    //(a signal's other trackings: the same signal, the same delay to a few
    //tenths of a ns)
    auto alts=[&](const std::string &s)
    {
        std::vector<std::string> v{s};
        if(s.size()!=3)return v;
        const char band=s[1];
        const bool bds=(sat.system==System::BeiDou);
        const bool gal=(sat.system==System::Galileo);
        std::string same;
        if(band=='5')same=bds?"PXD":"QXI";
        else if((band=='1')&&gal)same="CXB";
        for(char c:same)if(c!=s[2])v.push_back(std::string("C")+band+c);
        return v;
    };
    for(const std::string &x:alts(a))
        for(const std::string &y:alts(b))
        {
            const double d=path(g,x,y);
            if(std::isfinite(d))return d*C_NS;
        }
    return NAN;
}

double SignalBiases::osb(const SatId &sat,const std::string &signal) const
{
    //(an OSB ties its signal to "*", the products' reference: the delay from
    //the signal to it, through any DSBs and sibling trackings on the way)
    return dsb(sat,signal,"*");
}

const std::vector<BiasRecord> *SignalBiases::series(const SatId &sat,const std::string &signal,
                                                    std::string *which) const
{
    auto it=records_.find(sat);
    if((it==records_.end())||(signal.size()!=3))return nullptr;
    const auto &m=it->second;
    auto own=m.find(signal);
    if(own!=m.end())
    {
        if(which)*which=signal;
        return &own->second;
    }
    const char kind=signal[0],band=signal[1];
    if(kind=='L')
    {
        //(a phase OSB is the band's whatever its tracking: the first of the
        //band's in the file's alphabetical order, so the choice is fixed)
        for(const auto &kv:m)
            if((kv.first.size()==3)&&(kv.first[0]=='L')&&(kv.first[1]==band))
            {
                if(which)*which=kv.first;
                return &kv.second;
            }
        return nullptr;
    }
    if(kind=='C')
    {
        //(a code's other trackings of the same signal, as dsb() takes them)
        const bool bds=(sat.system==System::BeiDou);
        const bool gal=(sat.system==System::Galileo);
        std::string same;
        if(band=='5')same=bds?"PXD":"QXI";
        else if((band=='1')&&gal)same="CXB";
        for(char c:same)
        {
            if(c==signal[2])continue;
            auto alt=m.find(std::string("C")+band+c);
            if(alt!=m.end())
            {
                if(which)*which=alt->first;
                return &alt->second;
            }
        }
    }
    return nullptr;
}

double SignalBiases::bias_m(const std::vector<BiasRecord> &recs,double t,double lambda,
                            double max_gap,bool *gap) const
{
    if(gap)*gap=false;
    if(recs.empty()||!std::isfinite(t))return NAN;
    auto value=[&](const BiasRecord &r,double at)
    {
        double v=r.value;
        if(r.slope_given)
        {
            const bool open0=(r.t0<-1e299),open1=(r.t1>1e299);
            double ref;
            if(open0&&open1)ref=at;
            else if(open0)ref=r.t1;
            else if(open1)ref=r.t0;
            else ref=slope_from_start?r.t0:0.5*(r.t0+r.t1);
            v+=r.slope*(at-ref);
        }
        return r.cycles?v*lambda:v*C_NS;
    };
    //(the last record starting at or before t: the one holding t, if any.
    //A daily record reaching into the next day's first minutes is the only
    //overlap the files have, and a day's own record starts later)
    auto after=std::upper_bound(recs.begin(),recs.end(),t,
                                [](double x,const BiasRecord &r){return x<r.t0;});
    if((after!=recs.begin())&&(t<(after-1)->t1))return value(*(after-1),t);
    //(a gap: the nearest record's value at its nearer end, within max_gap)
    double best=1e300;
    const BiasRecord *near=nullptr;
    double at=t;
    if(after!=recs.begin())
    {
        const BiasRecord &r=*(after-1);
        const double d=t-r.t1;
        if((d>=0)&&(d<best)){best=d;near=&r;at=r.t1;}
    }
    if(after!=recs.end())
    {
        const BiasRecord &r=*after;
        const double d=r.t0-t;
        if((d>=0)&&(d<best)){best=d;near=&r;at=r.t0;}
    }
    if(near&&(best<=max_gap))
    {
        if(gap)*gap=true;
        return value(*near,at);
    }
    return NAN;
}

double SignalBiases::bias_m(const SatId &sat,const std::string &signal,double t,double lambda,
                            double max_gap,bool *gap) const
{
    const std::vector<BiasRecord> *s=series(sat,signal);
    if(!s)
    {
        if(gap)*gap=false;
        return NAN;
    }
    return bias_m(*s,t,lambda,max_gap,gap);
}

bool SignalBiases::has_phase(System system) const
{
    for(const auto &s:records_)
    {
        if(s.first.system!=system)continue;
        for(const auto &sig:s.second)
            if(!sig.first.empty()&&(sig.first[0]=='L')&&!sig.second.empty())return true;
    }
    return false;
}

std::vector<std::string> SignalBiases::clock_reference(char system) const
{
    auto it=clock_ref_.find(system);
    return (it==clock_ref_.end())?std::vector<std::string>():it->second;
}

}
