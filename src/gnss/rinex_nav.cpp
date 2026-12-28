#include "rinex_nav.h"
#include "ephemeris_fit.h"

#include <cctype>
#include "checked.h"
#include "gps_time.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <vector>

namespace gnss {

//fixed width field, padded with spaces if the line is short (1 based start)
static std::string field(const std::string &line,int start,int len)
{
    std::string s=line;
    if((int)s.size()<start-1+len)s.resize(start-1+len,' ');
    return s.substr(start-1,len);
}

static std::string trim(const std::string &s)
{
    size_t a=s.find_first_not_of(" \t\r\n");
    if(a==std::string::npos)return "";
    size_t b=s.find_last_not_of(" \t\r\n");
    return s.substr(a,b-a+1);
}

//fortran D or E format number. blank is 0
static double parse_d(const std::string &line,int start,int len)
{
    std::string s=trim(field(line,start,len));
    if(s.empty())return 0;
    for(char &c:s)if((c=='D')||(c=='d'))c='E';
    return strtod(s.c_str(),nullptr);
}

static bool getline_cr(std::istream &in,std::string &line)
{
    if(!std::getline(in,line))return false;
    if(!line.empty()&&(line.back()=='\r'))line.pop_back();
    return true;
}

//---- RINEX 4

//a time of week and its week (GPS's numbering) within one week
static SentTime normal_time(int week,double tow)
{
    SentTime s;
    while(tow<0)
    {
        tow+=604800;
        week--;
    }
    while(tow>=604800)
    {
        tow-=604800;
        week++;
    }
    s.week=week;
    s.tow=tow;
    return s;
}

//a transmission time (seconds from the start of week) as a SentTime; RINEX's
//.999999999999E+09 is "not known"
static SentTime sent_time(double t_tm,int week)
{
    if(!(std::abs(t_tm)<1e8)||(week<=0))return SentTime();
    return normal_time(week,t_tm);
}

//an epoch's week and time of week, in its own system's calendar (GPS's
//numbering of the week); its fields from column col
static bool epoch_at(const std::string &line,int col,int &week,double &tow)
{
    std::istringstream ts(field(line,col,19));
    double t[6];
    for(int k=0;k<6;k++)if(!(ts>>t[k]))return false;
    //(a date no int holds: not an epoch)
    int y=0,mo=0,d=0,h=0,mi=0;
    if(!int_of(t[0],y)||!int_of(t[1],mo)||!int_of(t[2],d)||!int_of(t[3],h)||!int_of(t[4],mi))return false;
    gps_time_from_calendar(y,mo,d,h,mi,t[5],week,tow);
    return true;
}

//RINEX 4's records (after the header): each starts with a "> " line saying
//what it is (EPH, STO, EOP, ION), what sent it and its message type, and
//runs to the next. Kept: GPS and QZSS LNAV, Galileo INAV, BeiDou D1 and
//CNV1 ephemerides (a satellite's CNV1 ones and not its D1 ones, if it has
//both: they're B1C's, with its group delay and the orbit's rates); GPS,
//Galileo and BeiDou's ionospheres and their time offsets against UTC and
//each other, the latest of each. The number of ephemerides, -1 on an error
static int read_rinex4_records(std::istream &in,EphemerisStore &store,const std::string &filename,std::string &error)
{
    struct Rec
    {
        std::string kind,source,type;
        std::vector<std::string> lines;
    };
    std::vector<Rec> recs;
    std::string line;
    while(getline_cr(in,line))
    {
        if((line.size()>=2)&&(line[0]=='>'))
        {
            Rec r;
            std::istringstream is(line.substr(1));
            is>>r.kind;
            //(the source: a system letter, and its PRN if one satellite's)
            std::string rest=(line.size()>6)?line.substr(6):"";
            r.source=trim(field(rest,1,3));
            r.type=trim(field(rest,5,4));
            recs.push_back(r);
        }
        //(every line, blank ones too: a line can be all blank fields, as a
        //CNV1 record's accuracy indices when none is known)
        else if(!recs.empty())recs.back().lines.push_back(line);
    }
    //(a value, NAN if blank)
    auto val=[](const std::string &l,int col)
    {
        const std::string x=trim(field(l,col,19));
        return x.empty()?NAN:parse_d(l,col,19);
    };
    auto orbit=[&](const Rec &r,int k,int j)
    {
        return ((size_t)k<r.lines.size())?val(r.lines[(size_t)k],5+19*j):NAN;
    };
    auto z=[](double v){return std::isfinite(v)?v:0.0;};
    auto idx=[](double v){return std::isfinite(v)?(int)std::lround(v):-1;};
    std::vector<Ephemeris> eph;
    std::set<SatId> has_cnv1;
    //(the latest of each time offset and ionosphere: their epochs)
    std::map<std::string,double> latest;
    auto newer=[&](const std::string &key,int week,double tow)
    {
        const double t=604800.0*week+tow;
        auto it=latest.find(key);
        if((it!=latest.end())&&(it->second>t))return false;
        latest[key]=t;
        return true;
    };
    for(const Rec &r:recs)
    {
        const char sys=r.source.empty()?' ':r.source[0];
        if(r.kind=="EPH")
        {
            const bool lnav=((sys=='G')||(sys=='J'))&&(r.type=="LNAV");
            const bool inav=(sys=='E')&&(r.type=="INAV");
            const bool d1=(sys=='C')&&((r.type=="D1")||(r.type=="D2"));
            const bool cnv1=(sys=='C')&&(r.type=="CNV1");
            const bool cnv2=((sys=='G')||(sys=='J'))&&(r.type=="CNV2");
            if(!(lnav||inav||d1||cnv1||cnv2))continue;
            const size_t need=(cnv1||cnv2)?10:8;
            if(r.lines.size()<need)
            {
                error="truncated "+r.type+" record for "+r.source+" in \""+filename+"\"";
                return -1;
            }
            const std::string &l0=r.lines[0];
            int svid=atoi(field(l0,2,2).c_str());
            int toc_week;
            double toc;
            if(!epoch_at(l0,5,toc_week,toc))continue;
            Ephemeris e;
            e.sat.system=inav?System::Galileo:((d1||cnv1)?System::BeiDou:System::GPS);
            if(sys=='J')svid+=192;
            e.sat.prn=svid;
            //(BeiDou GEOs: no B1C, and a different orbit computation)
            if(e.bds_geo())continue;
            e.toc=toc;
            for(int k=0;k<3;k++)(k==0?e.af0:(k==1?e.af1:e.af2))=z(val(l0,24+19*k));
            e.crs=z(orbit(r,1,1));
            e.dn=z(orbit(r,1,2));
            e.m0=z(orbit(r,1,3));
            e.cuc=z(orbit(r,2,0));
            e.e=z(orbit(r,2,1));
            e.cus=z(orbit(r,2,2));
            e.sqrtA=z(orbit(r,2,3));
            e.toe=z(orbit(r,3,0));
            e.cic=z(orbit(r,3,1));
            e.omg0=z(orbit(r,3,2));
            e.cis=z(orbit(r,3,3));
            e.i0=z(orbit(r,4,0));
            e.crc=z(orbit(r,4,1));
            e.w=z(orbit(r,4,2));
            e.odot=z(orbit(r,4,3));
            e.idot=z(orbit(r,5,0));
            e.source="rinex";
            if(cnv2)
            {
                //(GPS's or QZSS's CNAV-2, Table A11: toe is the epoch (toc),
                //and t_op is where LNAV has toe)
                e.cnav2=true;
                e.toe=e.toc;
                e.t_op=orbit(r,3,0);
                e.week=toc_week;
                e.adot=z(orbit(r,1,0));
                e.dndot=z(orbit(r,5,1));
                e.ura_ned0=idx(orbit(r,5,2));
                e.ura_ned1=std::max(0,idx(orbit(r,5,3)));
                e.ura=idx(orbit(r,6,0));
                e.health=std::max(0,idx(orbit(r,6,1)));
                e.tgd=z(orbit(r,6,2));
                e.ura_ned2=std::max(0,idx(orbit(r,6,3)));
                e.isc_l1ca=orbit(r,7,0);
                e.isc_l2c=orbit(r,7,1);
                e.isc_l5i5=orbit(r,7,2);
                e.isc_l5q5=orbit(r,7,3);
                e.isc_l1cd=orbit(r,8,0);
                e.isc_l1cp=orbit(r,8,1);
                e.sent=sent_time(orbit(r,9,0),toc_week);
                e.wn_op=std::max(0,idx(orbit(r,9,1)));
                e.isf=std::max(0,idx(orbit(r,9,2)))&1;
                e.iode=-1;
                eph.push_back(e);
                continue;
            }
            if(cnv1)
            {
                //(B-CNAV1: its week is the epoch's, toe's across a week's end
                //if it's that far from toc)
                e.adot=z(orbit(r,1,0));
                e.week=toc_week;
                if(e.toe-e.toc>302400)e.week--;
                else if(e.toc-e.toe>302400)e.week++;
                e.dndot=z(orbit(r,5,1));
                e.sat_type=idx(orbit(r,5,2));
                if(e.sat_type<0)e.sat_type=0;
                e.t_op=orbit(r,5,3);
                e.sisai_oe=orbit(r,6,0);
                e.sisai_ocb=orbit(r,6,1);
                e.sisai_oc1=orbit(r,6,2);
                e.sisai_oc2=orbit(r,6,3);
                e.isc_b1cd=orbit(r,7,0);
                e.tgd_b1cp=z(orbit(r,7,2));
                e.tgd=e.tgd_b1cp;
                e.tgd2=z(orbit(r,7,3));
                e.sismai=orbit(r,8,0);
                const int flags=std::max(0,idx(orbit(r,8,2)));
                e.health=(std::max(0,idx(orbit(r,8,1)))&3)|((flags&2)?4:0)|((flags&4)?8:0);
                e.aif=flags&1;
                e.iodc=idx(orbit(r,8,3));
                e.sent=sent_time(orbit(r,9,0),toc_week);
                e.iode=z(orbit(r,9,3));
                has_cnv1.insert(e.sat);
                eph.push_back(e);
                continue;
            }
            e.iode=z(orbit(r,1,0));
            e.ura=ura_index(e.sat.system,z(orbit(r,6,0)));
            e.health=idx(orbit(r,6,1));
            if(e.health<0)e.health=0;
            if(inav)
            {
                //(just I/NAV from E1-B, its clock for E5b and E1, as RINEX 3's)
                const int src=idx(orbit(r,5,1));
                if((src&(1<<8))||((src&2)&&!(src&5)))continue;
                e.week=idx(orbit(r,5,2));
                e.bgd_e1e5a=z(orbit(r,6,2));
                e.bgd_e1e5b=z(orbit(r,6,3));
            }
            else if(d1)
            {
                e.week=idx(orbit(r,5,2))+1356;//(BDT week 0 is GPS week 1356)
                e.tgd=z(orbit(r,6,2));
                e.tgd2=z(orbit(r,6,3));
                e.iodc=idx(orbit(r,7,1));
            }
            else
            {
                e.week=idx(orbit(r,5,2));
                e.tgd=z(orbit(r,6,2));
                e.iodc=idx(orbit(r,6,3));
            }
            e.sent=sent_time(orbit(r,7,0),e.week);
            eph.push_back(e);
        }
        else if((r.kind=="STO")&&(r.lines.size()>=2))
        {
            int week;
            double tow;
            if(!epoch_at(r.lines[0],5,week,tow))continue;
            const std::string what=trim(field(r.lines[0],25,18));
            const double ttm=val(r.lines[1],5),a0=z(val(r.lines[1],24)),a1=z(val(r.lines[1],43)),a2=z(val(r.lines[1],62));
            const SentTime sent=sent_time(ttm,week);
            //(the reference time's in the sending system's time: GPS time,
            //GST or BDT, with GPS's numbering of the week)
            auto utc=[&](UtcParams &u,int week_offset)
            {
                u.A0=a0;
                u.A1=a1;
                u.A2=a2;
                u.tot=(int)std::lround(tow);
                u.wnt=week-week_offset;
                u.sent=sent;
                u.valid=true;
            };
            if((what=="GPUT")&&(sys=='G')&&newer(what,week,tow))utc(store.gps_utc,0);
            else if((what=="GAUT")&&(sys=='E')&&newer(what,week,tow))utc(store.gal_utc,1024);//(UtcParams has Galileo's GST week)
            else if((what=="BDUT")&&(sys=='C')&&newer(what,week,tow))utc(store.bds_utc,0);
            else if((what=="GAGP")&&(sys=='E')&&newer(what,week,tow))
            {
                store.ggto.A0G=a0;
                store.ggto.A1G=a1;
                store.ggto.t0G=(int)std::lround(tow);
                store.ggto.wn0G=week;
                store.ggto.sent=sent;
                store.ggto.valid=true;
            }
            else if(((what=="BDGP")||(what=="BDGA"))&&(sys=='C')&&newer(what,week,tow))
            {
                BgtoParams &g=(what=="BDGP")?store.bgto_gps:store.bgto_gal;
                g.A0=a0;
                g.A1=a1;
                g.A2=a2;
                g.t0=(int)std::lround(tow);
                g.wn0=week-1356;//(BgtoParams has BDT's week)
                g.sent=sent;
                g.valid=true;
            }
        }
        else if((r.kind=="ION")&&!r.lines.empty())
        {
            int week;
            double tow;
            if(!epoch_at(r.lines[0],5,week,tow))continue;
            SentTime sent=normal_time(week,tow);
            auto v=[&](int k){return (k<3)?z(val(r.lines[0],24+19*k)):z(orbit(r,(k-3)/4+1,(k-3)%4));};
            if((sys=='G')&&(r.type=="LNAV")&&(r.lines.size()>=3)&&newer("ION G",week,tow))
            {
                IonoParams &io=store.gps_iono;
                for(int k=0;k<4;k++)
                {
                    io.alpha[k]=v(k);
                    io.beta[k]=v(4+k);
                }
                io.sent=sent;
                io.valid=true;
            }
            else if((sys=='E')&&(r.type=="IFNV")&&(r.lines.size()>=2)&&newer("ION E",week,tow))
            {
                NeQuickParams &io=store.gal_iono;
                for(int k=0;k<3;k++)io.ai[k]=v(k);
                io.flags=std::max(0,idx(orbit(r,1,0)));
                io.sent=sent;
                io.valid=true;
            }
            else if((sys=='C')&&(r.type=="CNVX")&&(r.lines.size()>=3)&&newer("ION C",week,tow))
            {
                BdgimParams &io=store.bds_iono;
                for(int k=0;k<9;k++)io.alpha[k]=v(k);
                io.sent=sent;
                io.valid=true;
            }
        }
    }
    int count=0;
    for(const Ephemeris &e:eph)
    {
        //(a satellite's B1I ones aren't wanted if it has B1C's)
        if((e.sat.system==System::BeiDou)&&!from_bcnav1(e)&&has_cnv1.count(e.sat))continue;
        store.add(e);
        count++;
    }
    return count;
}

bool read_rinex_nav(const std::string &filename,EphemerisStore &store,std::string &error)
{
    std::ifstream in(filename);
    if(!in)
    {
        error="can't open rinex nav file \""+filename+"\"";
        return false;
    }

    //header
    double version=NAN;
    int bds_leap=-1;
    IonoParams iono;
    std::string line;
    bool end_of_header=false;
    while(getline_cr(in,line))
    {
        std::string label=trim(field(line,61,20));
        if(label=="RINEX VERSION / TYPE")version=strtod(field(line,1,9).c_str(),nullptr);
        else if(label=="ION ALPHA")//rinex 2
        {
            for(int k=0;k<4;k++)iono.alpha[k]=parse_d(line,3+12*k,12);
            iono.valid=true;
        }
        else if(label=="ION BETA")
        {
            for(int k=0;k<4;k++)iono.beta[k]=parse_d(line,3+12*k,12);
        }
        else if(label=="IONOSPHERIC CORR")//rinex 3
        {
            std::string what=trim(field(line,1,4));
            if(what=="GPSA")
            {
                for(int k=0;k<4;k++)iono.alpha[k]=parse_d(line,6+12*k,12);
                iono.valid=true;
            }
            else if(what=="GPSB")
            {
                for(int k=0;k<4;k++)iono.beta[k]=parse_d(line,6+12*k,12);
            }
            else if(what=="GAL")
            {
                for(int k=0;k<3;k++)store.gal_iono.ai[k]=parse_d(line,6+12*k,12);
                store.gal_iono.valid=true;
            }
        }
        else if(label=="TIME SYSTEM CORR")
        {
            const std::string what=field(line,1,4);
            const double a0=parse_d(line,6,17),a1=parse_d(line,23,16);
            const int t=atoi(field(line,39,7).c_str()),w=atoi(field(line,46,5).c_str());
            if(what=="GAGP")
            {
                //(a continuous GPS week, or mod 64 as this program wrote
                //it before: both work as GgtoParams only uses it mod 64)
                store.ggto.A0G=a0;
                store.ggto.A1G=a1;
                store.ggto.t0G=t;
                store.ggto.wn0G=w;
                store.ggto.valid=true;
            }
            else if(what=="GPUT")
            {
                store.gps_utc.A0=a0;
                store.gps_utc.A1=a1;
                store.gps_utc.tot=t;
                store.gps_utc.wnt=w;
                store.gps_utc.valid=true;
            }
            else if(what=="GAUT")
            {
                //(UtcParams for Galileo has the GST week)
                store.gal_utc.A0=a0;
                store.gal_utc.A1=a1;
                store.gal_utc.tot=t;
                store.gal_utc.wnt=w-1024;
                store.gal_utc.valid=true;
            }
            else if(what=="BDUT")
            {
                //(RINEX's week for it is BDT's; UtcParams for BeiDou numbers
                //it as GPS's)
                store.bds_utc.A0=a0;
                store.bds_utc.A1=a1;
                store.bds_utc.tot=t;
                store.bds_utc.wnt=w+1356;
                store.bds_utc.valid=true;
            }
        }
        else if(label=="LEAP SECONDS")
        {
            const int n=atoi(field(line,1,6).c_str());
            if(field(line,25,3)=="BDS")bds_leap=n;
            else
            {
                store.gps_utc.dt_ls=n;
                store.gal_utc.dt_ls=n;
            }
        }
        else if(label=="END OF HEADER")
        {
            end_of_header=true;
            break;
        }
    }
    if(!end_of_header)
    {
        error="no END OF HEADER in \""+filename+"\"";
        return false;
    }
    if(std::isnan(version))
    {
        error="no RINEX VERSION / TYPE in \""+filename+"\"";
        return false;
    }
    //(BeiDou's leap seconds: its own line's, else GPS's less BDT's 14 s)
    auto bds_leap_seconds=[&]()
    {
        if(store.bds_utc.valid)store.bds_utc.dt_ls=(bds_leap>=0)?bds_leap:store.gps_utc.dt_ls-14;
    };
    if(version>=4)
    {
        const int n=read_rinex4_records(in,store,filename,error);
        if(n<0)return false;
        bds_leap_seconds();
        if(n==0)
        {
            error="no GPS, Galileo or BeiDou ephemerides found in \""+filename+"\"";
            return false;
        }
        return true;
    }
    bds_leap_seconds();
    bool is_v3=version>=3;

    int count=0;
    //(a record's first line: a system letter, the 2 digit PRN and the epoch)
    auto record_start=[](const std::string &l)
    {
        return (l.size()>=23)&&std::isupper((unsigned char)l[0])&&std::isdigit((unsigned char)l[1])&&
               std::isdigit((unsigned char)l[2])&&(l[3]==' ');
    };
    std::string held;
    bool have_held=false;
    while(have_held||getline_cr(in,line))
    {
        if(have_held)
        {
            line=held;
            have_held=false;
        }
        if(trim(line).empty())continue;

        int svid;
        //(the epoch's six numbers; one that doesn't read leaves the stream
        //failed and the record is skipped below, its lines read past)
        double t[6]={0,0,0,0,0,0};
        bool epoch_read=true;
        char line_system=line[0];
        double clk[3];
        int col1;
        if(is_v3)
        {
            char system_char=line[0];
            int skip=0;
            if((system_char!='G')&&(system_char!='E')&&(system_char!='J')&&(system_char!='C'))
            {
                //other systems' records are skipped up to the next record:
                //their lengths differ between versions (RINEX 3.05 gave
                //GLONASS a fifth line, which a count of 4 read as the start
                //of a record and lost the 2 that followed)
                (void)skip;
                while(getline_cr(in,line))
                {
                    if(record_start(line))
                    {
                        held=line;
                        have_held=true;
                        break;
                    }
                }
                continue;
            }
            svid=atoi(field(line,2,2).c_str());
            std::istringstream ts(field(line,5,19));
            for(int k=0;k<6;k++)ts>>t[k];
            epoch_read=!ts.fail();
            for(int k=0;k<3;k++)clk[k]=parse_d(line,24+19*k,19);
            col1=5;
        }
        else
        {
            svid=atoi(field(line,1,2).c_str());
            std::istringstream ts(field(line,3,20));
            for(int k=0;k<6;k++)ts>>t[k];
            epoch_read=!ts.fail();
            if(t[0]<80)t[0]+=2000;
            else t[0]+=1900;
            for(int k=0;k<3;k++)clk[k]=parse_d(line,23+19*k,19);
            col1=4;
        }

        //the 7 broadcast orbit lines, 4 values each
        double orbit[7][4];
        for(int k=0;k<7;k++)
        {
            if(!getline_cr(in,line))
            {
                error="truncated record for sv "+std::to_string(svid)+" in \""+filename+"\"";
                return false;
            }
            for(int j=0;j<4;j++)orbit[k][j]=parse_d(line,col1+19*j,19);
        }

        int toc_week;
        double toc;
        //(an epoch that didn't read, or a date no int holds: skipped)
        int ty=0,tmo=0,td=0,th=0,tmi=0;
        if(!epoch_read||!int_of(t[0],ty)||!int_of(t[1],tmo)||!int_of(t[2],td)||!int_of(t[3],th)||!int_of(t[4],tmi))continue;
        gps_time_from_calendar(ty,tmo,td,th,tmi,t[5],toc_week,toc);

        Ephemeris e;
        e.sat.system=(is_v3&&(line_system=='E'))?System::Galileo:((is_v3&&(line_system=='C'))?System::BeiDou:System::GPS);
        //(BeiDou GEOs: no B1C, and a different orbit computation)
        if((e.sat.system==System::BeiDou)&&((svid<=5)||(svid>=59)))continue;
        //(QZSS: as GPS with its PRN, 192 more than RINEX's number)
        if(is_v3&&(line_system=='J'))svid+=192;
        //Galileo: just the I/NAV records (a BRDC file has F/NAV ones too,
        //with the same toe): the clock of an F/NAV one is for E5a and E1,
        //an E1 receiver's is for E5b and E1 with BGD(E1,E5b)
        if(e.sat.system==System::Galileo)
        {
            const int src=int_or(orbit[4][1],0);
            if((src&(1<<8))||((src&2)&&!(src&5)))continue;
        }
        e.sat.prn=svid;
        e.m0=orbit[0][3];
        e.dn=orbit[0][2];
        e.e=orbit[1][1];
        e.sqrtA=orbit[1][3];
        e.omg0=orbit[2][2];
        e.i0=orbit[3][0];
        e.w=orbit[3][2];
        e.odot=orbit[3][3];
        e.idot=orbit[4][0];
        e.cuc=orbit[1][0];
        e.cus=orbit[1][2];
        e.crc=orbit[3][1];
        e.crs=orbit[0][1];
        e.cic=orbit[2][1];
        e.cis=orbit[2][3];
        e.toe=orbit[2][0];
        e.iode=orbit[0][0];
        //(a week no int holds, negative or past a million: no ephemeris)
        if(!int_of(orbit[4][2],e.week)||(e.week<0)||(e.week>1000000))continue;
        if(e.sat.system==System::BeiDou)e.week+=1356;//(BDT week 0 is GPS week 1356)
        e.toc=toc;
        e.af0=clk[0];
        e.af1=clk[1];
        e.af2=clk[2];
        e.ura=ura_index(e.sat.system,orbit[5][0]);
        //(a health no int holds: unhealthy, in every system's reading)
        e.health=int_or(orbit[5][1],63);
        if(e.sat.system==System::Galileo)
        {
            e.bgd_e1e5a=orbit[5][2];
            e.bgd_e1e5b=orbit[5][3];
        }
        else if(e.sat.system==System::BeiDou)
        {
            //(SatH1, TGD1, TGD2; AODC is on the last line. Saved from B-CNAV1:
            //the rates in line 5's spare fields, B1C's group delay in line 7's)
            e.tgd=orbit[5][2];
            e.tgd2=orbit[5][3];
            e.iodc=int_or(orbit[6][1],-1);
            e.adot=orbit[4][1];
            e.dndot=orbit[4][3];
            if(orbit[6][3]==1)e.tgd_b1cp=orbit[6][2];
        }
        else
        {
            e.tgd=orbit[5][2];
            e.iodc=int_or(orbit[5][3],-1);
        }
        e.source="rinex";
        store.add(e);
        count++;
    }
    if(count==0)
    {
        error="no GPS or Galileo ephemerides found in \""+filename+"\"";
        return false;
    }
    if(iono.valid)store.gps_iono=iono;
    return true;
}

}
