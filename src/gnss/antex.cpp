#include "antex.h"
#include "gps_time.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <sstream>

namespace gnss {

static std::string trim(const std::string &s)
{
    const size_t b=s.find_first_not_of(' '),e=s.find_last_not_of(' ');
    return (b==std::string::npos)?std::string():s.substr(b,e-b+1);
}

static std::string field(const std::string &l,size_t at,size_t n)
{
    return (l.size()<=at)?std::string():trim(l.substr(at,n));
}

//(spaces inside a name to one: ANTEX pads the antenna type's radome out with
//them, "TRM57971.00     NONE")
static std::string squashed(const std::string &s)
{
    std::string r;
    for(char c:s)
    {
        if((c==' ')&&(!r.empty()&&(r.back()==' ')))continue;
        r+=c;
    }
    return trim(r);
}

//(a "week NNNN" in a header comment line: the update log's GPS week)
static int comment_week(const std::string &line)
{
    const size_t at=line.find("week ");
    if((at==std::string::npos)||(line.size()<=at+9))return 0;
    int w=0;
    for(size_t i=at+5;i<at+9;i++)
    {
        const char c=line[i];
        if(c<'0'||c>'9')return 0;
        w=w*10+(c-'0');
    }
    //(a following digit would make it another number)
    if((line.size()>at+9)&&(line[at+9]>='0')&&(line[at+9]<='9'))return 0;
    return (w>=1000&&w<=9999)?w:0;
}

double AntexEntry::pcv(const std::string &band_name,double zen_deg,double az_deg) const
{
    auto it=band.find(band_name);
    if(it==band.end())return 0;
    const AntexBand &b=it->second;
    auto zen_at=[&](const std::vector<double> &v)->double
    {
        const size_t n=v.size();
        if(n==0)return 0;
        if((n==1)||!(b.dzen>0))return v[0];
        double x=(zen_deg-b.zen1)/b.dzen;
        //(NaN or out of the grid: its nearest end)
        if(!(x>0))x=0;
        if(x>n-1)x=(double)(n-1);
        const size_t i=(size_t)std::floor(x);
        const size_t j=(i+1<n)?i+1:n-1;
        const double f=x-(double)i;
        return v[i]+(v[j]-v[i])*f;
    };
    if(b.az.empty())return zen_at(b.noazi);
    //(between the two nearest azimuth rows, wrapping at 360)
    auto hi=b.az.lower_bound(az_deg);
    if(hi==b.az.end())hi=b.az.begin();
    auto lo=hi;
    if(lo==b.az.begin())lo=std::prev(b.az.end());
    else --lo;
    double a0=lo->first,a1=hi->first;
    if(a1<=a0)a1+=360;
    double az=az_deg;
    if(az<a0)az+=360;
    double f=(a1>a0)?(az-a0)/(a1-a0):0;
    if(!(f>0))f=0;
    if(f>1)f=1;
    const double v0=zen_at(lo->second),v1=zen_at(hi->second);
    return v0+(v1-v0)*f;
}

bool AntexReader::read(const std::string &filename,std::string &err)
{
    return read_only(filename,err,std::string());
}

bool AntexReader::read_receiver(const std::string &filename,const std::string &type,AntexEntry &out,std::string &err)
{
    const std::string want=squashed(type);
    if(want.empty())
    {
        err="no antenna type";
        return false;
    }
    AntexReader r;
    if(!r.read_only(filename,err,want))return false;
    out=r.entries.front();
    return true;
}

bool AntexReader::read_only(const std::string &filename,std::string &err,const std::string &only)
{
    std::ifstream f(filename);
    if(!f)
    {
        err="can't open "+filename;
        return false;
    }
    entries.clear();
    sat_index.clear();
    warn.clear();
    n_sat=0;
    complete_=false;
    week_=0;
    std::string line;
    long cur=-1;
    long ln=0;
    std::string band_name;
    double zen_a=0,zen_b=90,zen_c=5;
    bool in_header=true,any_open=false;
    //(an antenna's first bad number: its line and what)
    std::string bad_what;
    long bad_line=0;
    auto mark_bad=[&](const char *what)
    {
        if(cur<0)return;
        AntexEntry &e=entries[(size_t)cur];
        if(!e.bad)
        {
            e.bad=true;
            bad_what=what;
            bad_line=ln;
        }
    };
    //(an entry closed: a bad one is said and left out of the index)
    auto close_entry=[&]()
    {
        if(cur<0)return;
        AntexEntry &e=entries[(size_t)cur];
        if(e.bad)
        {
            const std::string who=e.receiver?("the receiver antenna \""+squashed(e.type)+"\"")
                                            :("the satellite "+e.serial+" ("+e.svn+")");
            warn.push_back(who+" has a number that can't be one ("+bad_what+", line "+
                           std::to_string(bad_line)+"): it is left out");
        }
        else if(!e.receiver)
        {
            sat_index[e.serial].push_back((size_t)cur);
            n_sat++;
        }
        cur=-1;
        any_open=false;
    };
    while(std::getline(f,line))
    {
        ln++;
        if(!line.empty()&&(line.back()=='\r'))line.pop_back();
        if(line.size()<60)continue;
        const std::string label=trim(line.substr(60));
        if(in_header)
        {
            //(the header ends at its END OF HEADER, or where the first
            //antenna starts in a file without one)
            if(label=="COMMENT")
            {
                const int w=comment_week(line);
                if(w>week_)week_=w;
                continue;
            }
            if(label=="END OF HEADER")
            {
                in_header=false;
                continue;
            }
            if((label!="START OF ANTENNA")&&(label!="TYPE / SERIAL NO"))continue;
            in_header=false;
        }
        if(label=="START OF ANTENNA")
        {
            //(a record never closed: it's dropped too)
            if(cur>=0)
            {
                mark_bad("no END OF ANTENNA");
                close_entry();
            }
            any_open=true;
            continue;
        }
        if(label=="TYPE / SERIAL NO")
        {
            if(cur>=0)close_entry();
            AntexEntry e;
            e.type=field(line,0,20);
            e.serial=field(line,20,20);
            e.svn=field(line,40,4);
            e.receiver=e.svn.empty();
            //(only one receiver type wanted: every other entry skipped, and
            //the file left once it's in)
            if(!only.empty())
            {
                if(!entries.empty())break;
                if(!e.receiver||((squashed(e.type)!=only)&&(squashed(e.type+" "+e.serial)!=only)))
                {
                    cur=-1;
                    band_name.clear();
                    continue;
                }
            }
            entries.push_back(e);
            cur=(long)entries.size()-1;
            any_open=true;
            band_name.clear();
            zen_a=0;
            zen_b=90;
            zen_c=5;
        }
        else if(cur<0)continue;
        else if(label=="VALID FROM"||label=="VALID UNTIL")
        {
            int y=0,mo=0,d=0,h=0,mi=0;
            double s=0;
            if(std::sscanf(line.c_str(),"%d %d %d %d %d %lf",&y,&mo,&d,&h,&mi,&s)>=6)
            {
                if(!std::isfinite(s)||(y<1970)||(y>2200)||(mo<1)||(mo>12)||(d<1)||(d>31)||
                   (h<0)||(h>23)||(mi<0)||(mi>59)||(s<0)||(s>=61))
                {
                    mark_bad(label=="VALID FROM"?"VALID FROM":"VALID UNTIL");
                    continue;
                }
                int wk=0;
                double tow=0;
                gps_time_from_calendar(y,mo,d,h,mi,s,wk,tow);
                const double t=(double)wk*604800.0+tow;
                (label=="VALID FROM"?entries[(size_t)cur].from:entries[(size_t)cur].until)=t;
            }
        }
        else if(label=="ZEN1 / ZEN2 / DZEN")
        {
            double a=0,b=0,c=0;
            if(std::sscanf(line.c_str(),"%lf %lf %lf",&a,&b,&c)==3)
            {
                //(a zenith grid: finite, in a hemisphere and a bit, a positive
                //step no wider than it)
                if(!std::isfinite(a)||!std::isfinite(b)||!std::isfinite(c)||(a<0)||(b>180)||
                   !(b>a)||!(c>0)||(c>b-a))
                {
                    mark_bad("ZEN1 / ZEN2 / DZEN");
                    continue;
                }
                zen_a=a;
                zen_b=b;
                zen_c=c;
                for(auto &kv:entries[(size_t)cur].band)
                {
                    kv.second.zen1=a;
                    kv.second.zen2=b;
                    kv.second.dzen=c;
                }
            }
        }
        else if(label=="START OF FREQUENCY")
        {
            band_name=field(line,0,8);
            AntexBand b;
            b.zen1=zen_a;
            b.zen2=zen_b;
            b.dzen=zen_c;
            entries[(size_t)cur].band[band_name]=b;
        }
        else if(label=="END OF FREQUENCY")band_name.clear();
        else if(label=="NORTH / EAST / UP")
        {
            if(band_name.empty())continue;
            double n=0,e=0,u=0;
            if(std::sscanf(line.c_str(),"%lf %lf %lf",&n,&e,&u)==3)
            {
                //(mm; the largest satellite offsets are about 3 m)
                if(!std::isfinite(n)||!std::isfinite(e)||!std::isfinite(u)||
                   (std::fabs(n)>5000)||(std::fabs(e)>5000)||(std::fabs(u)>5000))
                {
                    mark_bad("NORTH / EAST / UP");
                    continue;
                }
                AntexBand &b=entries[(size_t)cur].band[band_name];
                b.pco[0]=n*1e-3;
                b.pco[1]=e*1e-3;
                b.pco[2]=u*1e-3;
            }
        }
        else if(label=="END OF ANTENNA")close_entry();
        //(a comment inside a record is no variation row)
        else if(label=="COMMENT")continue;
        else if(!band_name.empty())
        {
            //(a NOAZI row, or an azimuth's: values in mm at the block's
            //zeniths. These rows carry no label: the record runs past
            //column 60)
            std::istringstream ss(line);
            std::string first;
            if(!(ss>>first))continue;
            AntexBand &b=entries[(size_t)cur].band[band_name];
            //(each value read as its own word, so "nan" is seen rather than
            //ending the row)
            auto values=[&](std::vector<double> &v)
            {
                std::string w;
                while(ss>>w)
                {
                    char *end=nullptr;
                    const double x=std::strtod(w.c_str(),&end);
                    if(!end||(*end!=0)||!std::isfinite(x)||(std::fabs(x)>500.0))
                    {
                        mark_bad("a phase centre variation");
                        return;
                    }
                    v.push_back(x*1e-3);
                }
            };
            if(first=="NOAZI")values(b.noazi);
            else
            {
                char *end=nullptr;
                const double az_deg=std::strtod(first.c_str(),&end);
                if(!end||(*end!=0))continue;
                if(!std::isfinite(az_deg)||(az_deg<0)||(az_deg>360))
                {
                    mark_bad("an azimuth");
                    continue;
                }
                std::vector<double> v;
                values(v);
                b.az[az_deg]=v;
            }
        }
    }
    //(a file that ends inside an antenna's record was cut short: that record
    //is no antenna)
    if(cur>=0||any_open)
    {
        if(cur>=0)
        {
            mark_bad("the file ends inside its record");
            close_entry();
        }
        complete_=false;
    }
    else complete_=!entries.empty();
    if(entries.empty())
    {
        err=filename+(only.empty()?std::string(" has no antennas"):" hasn't the antenna \""+only+"\"");
        return false;
    }
    return true;
}

const AntexEntry *AntexReader::satellite(const SatId &sat,int week,double tow) const
{
    const std::string key=sat.str();
    auto it=sat_index.find(key);
    if(it==sat_index.end())return nullptr;
    const double t=(double)week*604800.0+tow;
    for(size_t k:it->second)
        if((t>=entries[k].from)&&(t<=entries[k].until))return &entries[k];
    //(none valid then: the PRN belongs to a satellite the file doesn't
    //know, or to none)
    return nullptr;
}

const AntexEntry *AntexReader::receiver(const std::string &type) const
{
    const std::string want=squashed(type);
    for(const AntexEntry &e:entries)
    {
        if(!e.receiver||e.bad)continue;
        //(the radome's in the type's 20 characters, e.g.
        //"TRM57971.00     NONE")
        if(squashed(e.type)==want)return &e;
        if(squashed(e.type+" "+e.serial)==want)return &e;
    }
    return nullptr;
}

std::string AntexReader::receiver_band(const AntexEntry &e,const std::string &band)
{
    if(e.band.count(band))return band;
    //(the substitutes, best first: the same frequency in another system,
    //then GPS's L1 for the bands near it and GPS's L2 for the rest)
    static const struct {const char *band;const char *subs[4];} table[]=
    {
        {"G05",{"E05","C05","G02",nullptr}},
        {"E01",{"G01","C01",nullptr,nullptr}},
        {"E05",{"G05","C05","G02",nullptr}},
        {"E06",{"J06","G02",nullptr,nullptr}},
        {"E07",{"C07","G02",nullptr,nullptr}},
        {"E08",{"C08","G05","G02",nullptr}},
        {"C01",{"G01","E01",nullptr,nullptr}},
        {"C02",{"C01","G01",nullptr,nullptr}},
        {"C05",{"G05","E05","G02",nullptr}},
        {"C06",{"G02",nullptr,nullptr,nullptr}},
        {"C07",{"E07","G02",nullptr,nullptr}},
        {"C08",{"E08","G05","G02",nullptr}},
        {"J01",{"G01",nullptr,nullptr,nullptr}},
        {"J02",{"G02",nullptr,nullptr,nullptr}},
        {"J05",{"G05","E05","G02",nullptr}},
        {"J06",{"E06","G02",nullptr,nullptr}},
        {"R01",{"G01",nullptr,nullptr,nullptr}},
        {"R02",{"G02",nullptr,nullptr,nullptr}}
    };
    for(const auto &r:table)
    {
        if(band!=r.band)continue;
        for(const char *s:r.subs)
            if(s&&e.band.count(s))return s;
        break;
    }
    return std::string();
}

int AntexReader::file_week(const std::string &filename)
{
    std::ifstream f(filename);
    if(!f)return 0;
    std::string line;
    int w=0;
    while(std::getline(f,line))
    {
        if(line.size()<60)continue;
        const std::string label=trim(line.substr(60));
        if((label=="END OF HEADER")||(label=="START OF ANTENNA"))break;
        if(label=="COMMENT")w=std::max(w,comment_week(line));
    }
    return w;
}

}
