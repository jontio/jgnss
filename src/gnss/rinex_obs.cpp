#include "rinex_obs.h"
#include "checked.h"
#include "gps_time.h"

#include <cmath>
#include <cstdlib>
#include <cstring>

namespace gnss {

RinexObsReader::~RinexObsReader()
{
    close();
}

void RinexObsReader::close()
{
    if(f)fclose(f);
    f=nullptr;
}

bool RinexObsReader::read_line(std::string &line)
{
    line.clear();
    if(!f)return false;
    char buf[1024];
    bool any=false;
    while(fgets(buf,sizeof(buf),f))
    {
        any=true;
        line+=buf;
        if(!line.empty()&&(line.back()=='\n'))break;
    }
    while(!line.empty()&&((line.back()=='\n')||(line.back()=='\r')))line.pop_back();
    return any;
}

static double field(const std::string &s,size_t at,size_t len)
{
    if(at>=s.size())return NAN;
    std::string t=s.substr(at,len);
    size_t a=t.find_first_not_of(' ');
    if(a==std::string::npos)return NAN;
    return atof(t.c_str()+a);
}

static std::string text_field(const std::string &s,size_t at,size_t len)
{
    if(at>=s.size())return std::string();
    const std::string t=s.substr(at,len);
    const size_t a=t.find_first_not_of(' ');
    if(a==std::string::npos)return std::string();
    const size_t b=t.find_last_not_of(' ');
    return t.substr(a,b-a+1);
}

bool RinexObsReader::open(const std::string &filename,std::string &error)
{
    close();
    f=fopen(filename.c_str(),"r");
    if(!f)
    {
        error="can't open "+filename;
        return false;
    }
    std::string line;
    if(!read_line(line)||(line.size()<61)||(line.substr(60,20).find("RINEX VERSION")==std::string::npos))
    {
        error=filename+" isn't a RINEX file";
        close();
        return false;
    }
    if(field(line,0,9)<3)
    {
        error=filename+" isn't RINEX 3";
        close();
        return false;
    }
    approx_xyz[0]=approx_xyz[1]=approx_xyz[2]=0;
    interval=0;
    marker_name.clear();
    antenna_type.clear();
    antenna_delta[0]=antenna_delta[1]=antenna_delta[2]=0;
    bds_l1_freq=NAN;
    //which of each system's observation types are the L1/E1 ones (C1C, else
    //C1X etc: the first of the preferred attributes)
    std::map<char,std::vector<std::string>> types;
    char sys=0;
    size_t want=0;
    while(read_line(line))
    {
        const std::string label=(line.size()>60)?line.substr(60):"";
        if(label.find("END OF HEADER")!=std::string::npos)break;
        if(label.find("APPROX POSITION XYZ")!=std::string::npos)
        {
            for(int j=0;j<3;j++)approx_xyz[j]=field(line,j*14,14);
        }
        else if(label.find("INTERVAL")!=std::string::npos)interval=field(line,0,10);
        else if(label.find("MARKER NAME")!=std::string::npos)
            marker_name=text_field(line,0,60);
        else if(label.find("ANT # / TYPE")!=std::string::npos)
        {
            //(the serial, then the type and the radome in their own fields)
            const std::string type=text_field(line,20,20);
            const std::string radome=text_field(line,40,20);
            antenna_type=type+(radome.empty()?std::string():" "+radome);
        }
        else if(label.find("ANTENNA: DELTA H/E/N")!=std::string::npos)
        {
            for(int j=0;j<3;j++)antenna_delta[j]=field(line,j*14,14);
        }
        else if(label.find("SYS / # / OBS TYPES")!=std::string::npos)
        {
            if(line[0]!=' ')
            {
                sys=line[0];
                //(the count; a blank or negative one (no count) reads what
                //the lines have, as before)
                const double nw=field(line,3,3);
                want=((nw>=0)&&(nw<1e6))?(size_t)nw:(size_t)-1;
            }
            for(size_t k=0;k<13;k++)
            {
                const size_t at=7+k*4;
                if(at+3>line.size()||(types[sys].size()>=want))break;
                types[sys].push_back(line.substr(at,3));
            }
        }
    }
    //(GPS's and QZSS's L1C apart from C/A: their L1 signal is C/A, else
    //P(Y)'s, and L1C's pilot, else its data and pilot together, else its
    //data, is their second)
    for(auto &kv:types)
    {
        Cols c;
        c.n=(int)kv.second.size();
        const bool gj=(kv.first=='G')||(kv.first=='J');
        for(int sig=0;sig<(gj?2:1);sig++)
        {
            const char *pref=gj?((sig==0)?"CPWY":"LXS"):"CXBPWSL";
            const bool bds=(kv.first=='C');
            //(an observation type's rank for this signal, by its band and
            //attribute, 99: not one)
            auto rank_of=[&](const std::string &t)->int
            {
                int r=99;
                if(bds)
                {
                    //(bds_l1's: B1C alone, its pilot C1P, else C1X, else
                    //its data C1D; B1I alone, C2I, else C2X, else C2Q;
                    //either, an LC29H's B1I, C2I, first (it has both
                    //bands), else the SDR's B1C pilot C1P, else its data
                    //C1X, C1B, C1C)
                    static const char *const b1c="PXD",*const b1i="IXQ",*const either="PXBC";
                    if(bds_l1==BdsL1::B1C)
                    {
                        const char *p=(t[1]=='1')?strchr(b1c,t[2]):nullptr;
                        if(p)r=(int)(p-b1c);
                    }
                    else if(bds_l1==BdsL1::B1I)
                    {
                        const char *p=(t[1]=='2')?strchr(b1i,t[2]):nullptr;
                        if(p)r=(int)(p-b1i);
                    }
                    else if((t[1]=='2')&&(t[2]=='I'))r=0;
                    else if(t[1]=='1')
                    {
                        const char *p=strchr(either,t[2]);
                        if(p)r=1+(int)(p-either);
                    }
                }
                else
                {
                    if(t[1]!='1')return 99;
                    const char *p=strchr(pref,t[2]);
                    if(gj&&!p)return 99;
                    r=p?(int)(p-pref):50;
                }
                return r;
            };
            //(one_signal: the signal, its band and attribute, chosen once by
            //its code (else its phase), and its phase, Doppler and C/N0
            //that signal's only, or none. Until 7 December each was the best
            //of its own kind: a file with C2I, C1X and L1X but no L2I gave
            //B1I code with B1C phase, labelled B1I's; one with C1C and L1W
            //but no L1C, C/A code with P(Y) phase)
            std::string attr;
            if(one_signal)for(const char k0:{'C','L'})
            {
                int rank=99;
                for(int i=0;i<c.n;i++)
                {
                    const std::string &t=kv.second[i];
                    if((t.size()<3)||(t[0]!=k0))continue;
                    const int r=rank_of(t);
                    if(r<rank)
                    {
                        rank=r;
                        attr=t.substr(1,2);
                    }
                }
                if(!attr.empty())break;
            }
            for(int kind=0;kind<4;kind++)
            {
                const char k="CLDS"[kind];
                int best=-1,rank=99;
                for(int i=0;i<c.n;i++)
                {
                    const std::string &t=kv.second[i];
                    if((t.size()<3)||(t[0]!=k))continue;
                    if(one_signal)
                    {
                        if(!attr.empty()&&(t.compare(1,2,attr)==0))
                        {
                            best=i;
                            break;
                        }
                        continue;
                    }
                    const int r=rank_of(t);
                    if(r<rank)
                    {
                        rank=r;
                        best=i;
                    }
                }
                if(sig==0)(kind==0?c.c:kind==1?c.l:kind==2?c.d:c.s)=best;
                else (kind==0?c.c2:kind==1?c.l2:kind==2?c.d2:c.s2)=best;
            }
        }
        //(the BeiDou band 1 taken: its code's band, else its phase's)
        if(kv.first=='C')
        {
            const int i=(c.c>=0)?c.c:c.l;
            const char b=(i>=0)?kv.second[i][1]:0;
            bds_l1_freq=(b=='2')?1561.098e6:((b=='1')?1575.42e6:NAN);
        }
        //(the second band: GPS L2 P(Y) semi-codeless, else L2C; QZSS L2C;
        //Galileo E5a; BeiDou B2a)
        const bool bds=(kv.first=='C');
        const char band=(kv.first=='E')?'5':(gj?(band2_l5?'5':'2'):(bds?'5':0));
        const char *bpref=(gj&&band2_l5)?"XQI":((kv.first=='G')?"WXLSPDYC":((kv.first=='J')?"XLS":(bds?"PXD":"XQI")));
        if(band)for(int kind=0;kind<3;kind++)
        {
            const char k="CLS"[kind];
            int best=-1,rank=99;
            for(int i=0;i<c.n;i++)
            {
                const std::string &t=kv.second[i];
                if((t.size()<3)||(t[0]!=k)||(t[1]!=band))continue;
                const char *p=strchr(bpref,t[2]);
                if(!p)continue;
                if((int)(p-bpref)<rank)
                {
                    rank=(int)(p-bpref);
                    best=i;
                }
            }
            (kind==0?c.bc:kind==1?c.bl:c.bs)=best;
        }
        cols[kv.first]=c;
    }
    types_=types;
    return true;
}

std::string RinexObsReader::obs_code(char system,int band,char kind) const
{
    auto c=cols.find(system);
    auto t=types_.find(system);
    if((c==cols.end())||(t==types_.end()))return std::string();
    int i=-1;
    if(band==1)i=(kind=='C')?c->second.c:((kind=='L')?c->second.l:-1);
    else if(band==2)i=(kind=='C')?c->second.bc:((kind=='L')?c->second.bl:-1);
    if((i<0)||(i>=(int)t->second.size()))return std::string();
    return t->second[(size_t)i];
}

bool RinexObsReader::next(int &week,double &tow,std::vector<ObsValue> &obs)
{
    return next(week,tow,obs,nullptr);
}

bool RinexObsReader::next(int &week,double &tow,std::vector<ObsValue> &obs,std::vector<ObsValue> *band2)
{
    obs.clear();
    if(band2)band2->clear();
    std::string line;
    for(;;)
    {
        if(!pending.empty())
        {
            line=pending;
            pending.clear();
        }
        else if(!read_line(line))return false;
        if(line.empty()||(line[0]!='>'))continue;
        //(a blank flag or count: 0, an OK epoch with nothing in it)
        const int flag=int_or(field(line,31,1),0);
        const int n=int_or(field(line,32,3),0);
        if(flag>1)
        {
            //(an event: n lines of header or comments follow)
            for(int k=0;k<n;k++)read_line(line);
            continue;
        }
        //(a date that doesn't read, blank or no int's: not an epoch this
        //reader can place; skipped, and its lines after it, which don't
        //start with '>')
        int y=0,mo=0,d=0,h=0,mi=0;
        const double s=field(line,18,11);
        if(!int_of(field(line,2,4),y)||!int_of(field(line,7,2),mo)||!int_of(field(line,10,2),d)||
           !int_of(field(line,13,2),h)||!int_of(field(line,16,2),mi)||!std::isfinite(s))continue;
        gps_time_from_calendar(y,mo,d,h,mi,s,week,tow);
        last_flag=flag;
        for(int k=0;k<n;k++)
        {
            if(!read_line(line))break;
            if(!line.empty()&&(line[0]=='>'))
            {
                pending=line;
                break;
            }
            SatId sat;
            if((line.size()<3)||!SatId::parse(line.substr(0,3),sat))continue;
            auto it=cols.find(line[0]);
            if(it==cols.end())continue;
            const Cols &c=it->second;
            ObsValue v;
            v.sat=sat;
            auto get=[&](int i,int *lli)->double
            {
                if(i<0)return NAN;
                const size_t at=3+(size_t)i*16;
                const double x=field(line,at,14);
                if(lli)*lli=((at+14<line.size())&&(line[at+14]>='0')&&(line[at+14]<='9'))?line[at+14]-'0':0;
                return x;
            };
            v.C=get(c.c,nullptr);
            v.L=get(c.l,&v.lli);
            v.D=get(c.d,nullptr);
            v.S=get(c.s,nullptr);
            obs.push_back(v);
            //(and its L1C, if it has one)
            if(c.c2>=0)
            {
                ObsValue w;
                w.sat=sat;
                w.l1c=true;
                w.C=get(c.c2,nullptr);
                w.L=get(c.l2,&w.lli);
                w.D=get(c.d2,nullptr);
                w.S=get(c.s2,nullptr);
                if(std::isfinite(w.C))obs.push_back(w);
            }
            if(band2&&(c.bc>=0)&&(c.bl>=0))
            {
                ObsValue w;
                w.sat=sat;
                w.C=get(c.bc,nullptr);
                w.L=get(c.bl,&w.lli);
                w.S=get(c.bs,nullptr);
                if(std::isfinite(w.C)&&std::isfinite(w.L))band2->push_back(w);
            }
        }
        return true;
    }
}

}
