#include "sp3_merge.h"
#include "gps_time.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace gnss {
namespace {

//(one epoch of one file: its '*' line and its satellites' 'P' lines as read)
struct Epoch
{
    double t=0;
    std::string line;
    std::map<std::string,std::string> sat;   //(the ID text to the P record)
};

//(one daily file's text: the header, the satellites it lists and the epochs)
struct DayFile
{
    std::string path;
    std::vector<std::string> header;
    std::set<std::string> sat_ids;
    std::vector<Epoch> epochs;
    double first=0,last=0,spacing=0;
};

//(a satellite ID as the SP3 text has it: three characters, a system letter
//and two digits. Kept as text, not gnss::SatId: a merged file may hold a
//system this receiver doesn't read (GLONASS's R, SBAS's S), whose records
//stay verbatim too)
bool satellite_id(const std::string &s)
{
    return (s.size()==3)&&std::isalpha((unsigned char)s[0])&&
           std::isdigit((unsigned char)s[1])&&std::isdigit((unsigned char)s[2]);
}

//(an epoch line's calendar time as absolute GPS seconds)
bool parse_epoch_time(const std::string &line,double &t)
{
    int y=0,mo=0,d=0,h=0,mi=0;
    double s=0;
    if(std::sscanf(line.c_str()+1,"%d %d %d %d %d %lf",&y,&mo,&d,&h,&mi,&s)!=6)return false;
    int week=0;
    double sow=0;
    gps_time_from_calendar(y,mo,d,h,mi,s,week,sow);
    t=(double)week*604800.0+sow;
    return true;
}

//(the three-character IDs on a '+' satellite-list line; the count field at
//the line's start and the '0' placeholders aren't IDs)
void parse_satellite_line(const std::string &line,std::set<std::string> &ids)
{
    for(size_t i=1;i+3<=line.size();i++)
    {
        const std::string id=line.substr(i,3);
        if(satellite_id(id))ids.insert(id);
    }
}

bool parse_file(const std::string &path,DayFile &f,std::string &err)
{
    std::ifstream in(path);
    if(!in)
    {
        err="can't open "+path;
        return false;
    }
    f.path=path;
    std::string line;
    Epoch *cur=nullptr;
    bool header=true;
    while(std::getline(in,line))
    {
        if(!line.empty()&&(line.back()=='\r'))line.pop_back();
        if(line.empty())continue;
        if(header&&(line[0]!='*'))
        {
            //(everything before the first epoch: the header, satellite list
            //and accuracy block. The comments after them are header too)
            f.header.push_back(line);
            if((line[0]=='+')&&((line.size()<2)||(line[1]!='+')))
                parse_satellite_line(line,f.sat_ids);
            continue;
        }
        header=false;
        if(line[0]=='*')
        {
            Epoch e;
            if(!parse_epoch_time(line,e.t))
            {
                err=path+": can't parse the epoch line '"+line+"'";
                return false;
            }
            e.line=line;
            f.epochs.push_back(std::move(e));
            cur=&f.epochs.back();
        }
        else if(line[0]=='P')
        {
            //(what Sp3Reader reads: a satellite's position and clock record)
            if(!cur)continue;
            if(line.size()<46)continue;
            const std::string id=line.substr(1,3);
            if(!satellite_id(id))continue;
            cur->sat.emplace(id,line);
            f.sat_ids.insert(id);
        }
    }
    if(f.epochs.empty())
    {
        err=path+" has no epochs";
        return false;
    }
    bool any=false;
    for(const Epoch &e:f.epochs)any=any||!e.sat.empty();
    if(!any)
    {
        err=path+" has no satellite positions";
        return false;
    }
    //(the epoch spacing: the closest pair, so one missing epoch doesn't
    //double it)
    std::vector<double> t;
    for(const Epoch &e:f.epochs)t.push_back(e.t);
    std::sort(t.begin(),t.end());
    double spacing=0;
    for(size_t i=1;i<t.size();i++)
    {
        const double d=t[i]-t[i-1];
        if((d>1e-3)&&((spacing<=0)||(d<spacing)))spacing=d;
    }
    if(spacing<=0)
    {
        err=path+" has fewer than two distinct epochs, so its spacing is unknown";
        return false;
    }
    f.first=t.front();
    f.last=t.back();
    f.spacing=spacing;
    return true;
}

//(the SP3 header's first line with its epoch count replaced, the same field
//width: '#cP2026 12  3  0  0  0.00000000      97 ORBIT IGb20 FIT  IGS')
bool set_epoch_count(const std::string &line,int count,std::string &out)
{
    int y=0,mo=0,d=0,h=0,mi=0,pos=0;
    double s=0;
    if(std::sscanf(line.c_str(),"#%*c%*c%4d %2d %2d %2d %2d %lf%n",&y,&mo,&d,&h,&mi,&s,&pos)!=6)return false;
    size_t b=(size_t)pos;
    while((b<line.size())&&((line[b]==' ')||(line[b]=='\t')))b++;
    size_t e=b;
    while((e<line.size())&&(line[e]>='0')&&(line[e]<='9'))e++;
    if(e==b)return false;
    std::string field=std::to_string(count);
    //(right-justified in the field, which grows leftwards into the spaces
    //before the count so the fields after it stay in their columns)
    size_t width=e-b;
    while((field.size()>width)&&(b>0)&&((line[b-1]==' ')||(line[b-1]=='\t')))
    {
        b--;
        width++;
    }
    if(field.size()<width)field=std::string(width-field.size(),' ')+field;
    out=line.substr(0,b)+field+line.substr(e);
    return true;
}

//(the union satellite list in SP3's columns: 17 IDs of three characters on a
//line, the count on the first line)
void write_satellites(std::ofstream &out,const std::vector<std::string> &ids)
{
    for(size_t i=0;i<ids.size();i+=17)
    {
        std::string line="+";
        if(i==0)
        {
            char buf[8];
            std::snprintf(buf,sizeof buf,"%5d",(int)ids.size());
            line+=buf;
        }
        else line+="     ";
        line+="   ";
        for(size_t j=i;(j<ids.size())&&(j<i+17);j++)line+=ids[j];
        out<<line<<"\n";
    }
}

//(a time for an error message: the files' own GPS time, said (the GUI
//shows gnss_ppp's console as it is, where every other time is UTC's))
std::string time_str(double t)
{
    const int week=(int)std::floor(t/604800.0);
    int y=0,mo=0,d=0,h=0,mi=0;
    double s=0;
    calendar_from_gps_time(week,t-(double)week*604800.0,y,mo,d,h,mi,s);
    char buf[64];
    std::snprintf(buf,sizeof buf,"%04d-%02d-%02d %02d:%02d:%06.3f GPS time",y,mo,d,h,mi,s);
    return buf;
}

}

bool sp3_merge_days(const std::vector<std::string> &paths,const std::string &out_path,std::string &err)
{
    err.clear();
    if(paths.empty())
    {
        err="no SP3 files to merge";
        return false;
    }
    std::vector<DayFile> files(paths.size());
    for(size_t i=0;i<paths.size();i++)
        if(!parse_file(paths[i],files[i],err))return false;
    //(one spacing for the whole span)
    for(size_t i=1;i<files.size();i++)
        if(std::fabs(files[i].spacing-files[0].spacing)>1e-3)
        {
            char buf[256];
            std::snprintf(buf,sizeof buf,"the files' epoch spacing differs: %s has %.3f s and %s has %.3f s",
                          files[0].path.c_str(),files[0].spacing,files[i].path.c_str(),files[i].spacing);
            err=buf;
            return false;
        }
    const double spacing=files[0].spacing;
    //(the earliest file first: it supplies the header and its record stays at
    //an epoch two files share)
    std::vector<size_t> order(files.size());
    for(size_t i=0;i<order.size();i++)order[i]=i;
    std::stable_sort(order.begin(),order.end(),[&](size_t a,size_t b){return files[a].first<files[b].first;});
    //(the union of the epochs, each satellite's record from the first file
    //that has it at that epoch)
    std::map<double,Epoch> merged;
    std::set<std::string> sat_ids;
    for(size_t oi:order)
    {
        DayFile &f=files[oi];
        sat_ids.insert(f.sat_ids.begin(),f.sat_ids.end());
        for(Epoch &e:f.epochs)
        {
            auto it=merged.lower_bound(e.t);
            bool dup=false;
            if((it!=merged.end())&&(std::fabs(it->first-e.t)<=1e-3))dup=true;
            else if(it!=merged.begin())
            {
                auto before=std::prev(it);
                if(std::fabs(before->first-e.t)<=1e-3)
                {
                    it=before;
                    dup=true;
                }
            }
            if(dup)
            {
                for(const auto &r:e.sat)it->second.sat.emplace(r);
            }
            else merged.emplace(e.t,std::move(e));
        }
    }
    //(no silent bridges: the merged span's epochs must be nearly contiguous)
    for(auto it=merged.begin();it!=merged.end();++it)
    {
        if(it==merged.begin())continue;
        const double d=it->first-std::prev(it)->first;
        if(d>1.5*spacing+1e-6)
        {
            char buf[320];
            std::snprintf(buf,sizeof buf,"the epochs are not nearly contiguous: a %.3f s gap at %s (the spacing is %.3f s)",
                          d,time_str(std::prev(it)->first).c_str(),spacing);
            err=buf;
            return false;
        }
    }
    //(the output: the first file's header with the epoch count and the
    //satellite list fixed. The accuracy block ('++' lines) is dropped: its
    //codes are per satellite and the union's order can differ)
    const DayFile &hdr=files[order[0]];
    if(hdr.header.empty()||hdr.header[0].empty()||(hdr.header[0][0]!='#'))
    {
        err=hdr.path+" has no SP3 header";
        return false;
    }
    std::string first_line;
    if(!set_epoch_count(hdr.header[0],(int)merged.size(),first_line))
    {
        err=hdr.path+": can't parse the header's first line '"+hdr.header[0]+"'";
        return false;
    }
    const std::vector<std::string> sats(sat_ids.begin(),sat_ids.end());
    std::ofstream out(out_path);
    if(!out)
    {
        err="can't write "+out_path;
        return false;
    }
    size_t sat_at=hdr.header.size();
    for(size_t i=0;i<hdr.header.size();i++)
        if((hdr.header[i][0]=='+')&&((hdr.header[i].size()<2)||(hdr.header[i][1]!='+')))
        {
            sat_at=i;
            break;
        }
    if(sat_at==hdr.header.size())sat_at=std::min<size_t>(2,hdr.header.size());
    for(size_t i=0;i<hdr.header.size();i++)
    {
        if(i==sat_at)write_satellites(out,sats);
        const std::string &line=hdr.header[i];
        if(line[0]=='+')continue;
        out<<(i==0?first_line:line)<<"\n";
    }
    if(sat_at==hdr.header.size())write_satellites(out,sats);
    //(the epochs in time order, each satellite's record verbatim)
    for(const auto &kv:merged)
    {
        out<<kv.second.line<<"\n";
        for(const std::string &s:sats)
        {
            auto it=kv.second.sat.find(s);
            if(it!=kv.second.sat.end())out<<it->second<<"\n";
        }
    }
    out<<"EOF\n";
    out.close();
    if(!out)
    {
        err="can't write "+out_path;
        return false;
    }
    return true;
}

}
