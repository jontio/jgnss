#include "datum.h"
#include "datums.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>

namespace gnss {

namespace {

const double kPi=3.14159265358979323846;
const double kNaN=std::numeric_limits<double>::quiet_NaN();
//(the deformation model's year, LINZ's TimeModel.daysinyear)
const double kDaysInYear=365.2425;

//(a longitude brought within two turns of lo by whole turns, in one step:
//a far one (a crafted grid's, or a caller's 1e300) without the loop that
//took 360 at a time and never ended. One already within two turns is left
//exactly as it was, so the one- or two-turn loops after it give what they
//always did. x and lo finite)
double near_turns(double x,double lo)
{
    if(std::fabs(x-lo)>720.0)x=lo+std::fmod(x-lo,360.0);
    return x;
}

//(days since 1970-01-01 of a civil date and back: H. Hinnant's algorithms,
//valid for any Gregorian date)
long long days_from_civil(long long y,unsigned m,unsigned d)
{
    y-=(m<=2)?1:0;
    const long long era=(y>=0?y:y-399)/400;
    const unsigned yoe=(unsigned)(y-era*400);
    const unsigned doy=(153*((m>2)?m-3:m+9)+2)/5+d-1;
    const unsigned doe=yoe*365+yoe/4-yoe/100+doy;
    return era*146097+(long long)doe-719468;
}

void civil_from_days(long long z,int &y,unsigned &m,unsigned &d)
{
    z+=719468;
    const long long era=(z>=0?z:z-146096)/146097;
    const unsigned doe=(unsigned)(z-era*146097);
    const unsigned yoe=(doe-doe/1460+doe/36524-doe/146096)/365;
    const long long yy=(long long)yoe+era*400;
    const unsigned doy=doe-(365*yoe+yoe/4-yoe/100);
    const unsigned mp=(5*doy+2)/153;
    d=doy-(153*mp+2)/5+1;
    m=(mp<10)?mp+3:mp-9;
    y=(int)(yy+((m<=2)?1:0));
}

int days_in_month(int y,int m)
{
    static const int ml[12]={31,28,31,30,31,30,31,31,30,31,30,31};
    const bool leap=((y%4==0)&&((y%100!=0)||(y%400==0)));
    return (m==2&&leap)?29:ml[m-1];
}

std::string trimmed(const std::string &s)
{
    const size_t a=s.find_first_not_of(" \t\r\n");
    if(a==std::string::npos)return std::string();
    const size_t b=s.find_last_not_of(" \t\r\n");
    return s.substr(a,b-a+1);
}

bool all_digits(const std::string &s,size_t at,size_t n)
{
    if(at+n>s.size())return false;
    for(size_t i=at;i<at+n;i++)
        if(!std::isdigit((unsigned char)s[i]))return false;
    return true;
}

//(a whole field as a number, spaces around it allowed)
bool number(const std::string &s,double &v)
{
    const std::string t=trimmed(s);
    if(t.empty())return false;
    char *end=nullptr;
    v=std::strtod(t.c_str(),&end);
    return end&&(*end=='\0')&&std::isfinite(v);
}

bool integer(const std::string &s,long &v)
{
    const std::string t=trimmed(s);
    if(t.empty())return false;
    char *end=nullptr;
    v=std::strtol(t.c_str(),&end,10);
    return end&&(*end=='\0');
}

//(a date in a model file: YYYY-MM-DD or YYYYMMDD, optionally hh:mm:ss after
//a space, as LINZ's Time.Parse; "0" or empty is none (NaN))
bool model_date(const std::string &text,double &mjd)
{
    const std::string s=trimmed(text);
    mjd=kNaN;
    if(s.empty()||s=="0")return true;
    int y=0,mo=0,d=0,h=0,mi=0,se=0;
    size_t at=0;
    if(all_digits(s,0,4)&&s.size()>=10&&s[4]=='-'&&all_digits(s,5,2)&&s[7]=='-'&&all_digits(s,8,2))
    {
        y=std::atoi(s.substr(0,4).c_str());
        mo=std::atoi(s.substr(5,2).c_str());
        d=std::atoi(s.substr(8,2).c_str());
        at=10;
    }
    else if(all_digits(s,0,8))
    {
        y=std::atoi(s.substr(0,4).c_str());
        mo=std::atoi(s.substr(4,2).c_str());
        d=std::atoi(s.substr(6,2).c_str());
        at=8;
    }
    else return false;
    if(at<s.size())
    {
        const std::string t=trimmed(s.substr(at));
        if(t.size()!=8||!all_digits(t,0,2)||t[2]!=':'||!all_digits(t,3,2)||t[5]!=':'||!all_digits(t,6,2))
            return false;
        h=std::atoi(t.substr(0,2).c_str());
        mi=std::atoi(t.substr(3,2).c_str());
        se=std::atoi(t.substr(6,2).c_str());
    }
    if(mo<1||mo>12||d<1||d>days_in_month(y,mo)||h>23||mi>59||se>59)return false;
    mjd=datum_mjd(y,mo,d,h,mi,se);
    return true;
}

//(Excel's CSV, which LINZ's files follow: commas, quoted fields that may
//hold commas, doubled quotes and line ends, CR/LF or LF; blank lines are
//skipped)
std::vector<std::vector<std::string>> parse_csv(const std::string &t)
{
    std::vector<std::vector<std::string>> rows;
    std::vector<std::string> row;
    std::string field;
    bool quoted=false,was_quoted=false;
    size_t i=0;
    const size_t n=t.size();
    if(n>=3&&(unsigned char)t[0]==0xEF&&(unsigned char)t[1]==0xBB&&(unsigned char)t[2]==0xBF)i=3;
    auto end_row=[&]()
    {
        row.push_back(field);
        field.clear();
        was_quoted=false;
        if(!(row.size()==1&&row[0].empty()))rows.push_back(row);
        row.clear();
    };
    while(i<n)
    {
        const char c=t[i];
        if(quoted)
        {
            if(c=='"')
            {
                if(i+1<n&&t[i+1]=='"')
                {
                    field+='"';
                    i+=2;
                    continue;
                }
                quoted=false;
                i++;
                continue;
            }
            field+=c;
            i++;
            continue;
        }
        if(c=='"'&&field.empty()&&!was_quoted)
        {
            quoted=true;
            was_quoted=true;
            i++;
            continue;
        }
        if(c==',')
        {
            row.push_back(field);
            field.clear();
            was_quoted=false;
            i++;
            continue;
        }
        if(c=='\r'||c=='\n')
        {
            end_row();
            i+=(c=='\r'&&i+1<n&&t[i+1]=='\n')?2:1;
            continue;
        }
        field+=c;
        i++;
    }
    if(!field.empty()||!row.empty()||was_quoted)end_row();
    return rows;
}

//(a CSV's columns by their header names)
struct CsvTable
{
    std::vector<std::string> header;
    std::vector<std::vector<std::string>> rows;
    int column(const std::string &name) const
    {
        for(size_t i=0;i<header.size();i++)
            if(trimmed(header[i])==name)return (int)i;
        return -1;
    }
    std::string get(size_t row,int col) const
    {
        if(col<0||row>=rows.size()||(size_t)col>=rows[row].size())return std::string();
        return rows[row][(size_t)col];
    }
};

CsvTable csv_table(const std::string &text)
{
    CsvTable t;
    std::vector<std::vector<std::string>> r=parse_csv(text);
    if(r.empty())return t;
    t.header=r.front();
    t.rows.assign(r.begin()+1,r.end());
    return t;
}

std::string lower(std::string s)
{
    for(char &c:s)c=(char)std::tolower((unsigned char)c);
    return s;
}

}

// ---------------------------------------------------------------- instants

double datum_mjd(int year,int month,int day,int hour,int minute,double second)
{
    return 40587.0+(double)days_from_civil(year,(unsigned)month,(unsigned)day)+
           (hour*3600.0+minute*60.0+second)/86400.0;
}

void datum_calendar(double mjd,int &year,int &month,int &day,int &hour,int &minute,double &second)
{
    long long days=(long long)std::floor(mjd);
    double s=(mjd-(double)days)*86400.0;
    //(to the microsecond, so 12:00 doesn't print as 11:59:59.999999)
    s=std::round(s*1e6)/1e6;
    if(s>=86400.0)
    {
        days++;
        s-=86400.0;
    }
    unsigned m=0,d=0;
    civil_from_days(days-40587,year,m,d);
    month=(int)m;
    day=(int)d;
    hour=(int)(s/3600.0);
    s-=hour*3600.0;
    minute=(int)(s/60.0);
    second=s-minute*60.0;
}

double datum_decimal_year(double mjd)
{
    int y=0,mo=0,d=0,h=0,mi=0;
    double s=0;
    datum_calendar(mjd,y,mo,d,h,mi,s);
    const double j1=datum_mjd(y,1,1),j2=datum_mjd(y+1,1,1);
    return y+(mjd-j1)/(j2-j1);
}

double datum_mjd_of_decimal_year(double year)
{
    const int y=(int)std::floor(year);
    const double j1=datum_mjd(y,1,1),j2=datum_mjd(y+1,1,1);
    return j1+(year-y)*(j2-j1);
}

bool datum_parse_epoch(const std::string &text,double &mjd)
{
    std::string s=trimmed(text);
    if(!s.empty()&&(s.back()=='Z'||s.back()=='z'))s.pop_back();
    if(s.empty())return false;
    int y=0,mo=0,d=0,h=0,mi=0;
    double se=0;
    size_t at=0;
    if(all_digits(s,0,4)&&s.size()>=10&&s[4]=='-'&&all_digits(s,5,2)&&s[7]=='-'&&all_digits(s,8,2))
    {
        y=std::atoi(s.substr(0,4).c_str());
        mo=std::atoi(s.substr(5,2).c_str());
        d=std::atoi(s.substr(8,2).c_str());
        at=10;
    }
    else if(s.size()==8&&all_digits(s,0,8))
    {
        y=std::atoi(s.substr(0,4).c_str());
        mo=std::atoi(s.substr(4,2).c_str());
        d=std::atoi(s.substr(6,2).c_str());
        at=8;
    }
    else
    {
        //(a decimal year)
        double v=0;
        if(!number(s,v)||v<1900||v>2200)return false;
        mjd=datum_mjd_of_decimal_year(v);
        return true;
    }
    if(at<s.size())
    {
        if(s[at]!='T'&&s[at]!='t'&&s[at]!=' ')return false;
        const std::string t=trimmed(s.substr(at+1));
        if(t.size()<5||!all_digits(t,0,2)||t[2]!=':'||!all_digits(t,3,2))return false;
        h=std::atoi(t.substr(0,2).c_str());
        mi=std::atoi(t.substr(3,2).c_str());
        if(t.size()>5)
        {
            if(t[5]!=':'||!all_digits(t,6,2))return false;
            if(!number(t.substr(6),se)||se<0||se>=61)return false;
        }
    }
    if(y<1900||y>2200||mo<1||mo>12||d<1||d>days_in_month(y,mo)||h<0||h>23||mi<0||mi>59)return false;
    mjd=datum_mjd(y,mo,d,h,mi,se);
    return true;
}

std::string datum_epoch_text(double mjd)
{
    int y=0,mo=0,d=0,h=0,mi=0;
    double s=0;
    datum_calendar(mjd,y,mo,d,h,mi,s);
    char b[64];
    if(std::fabs(s-std::round(s))<1e-6)
        std::snprintf(b,sizeof b,"%04d-%02d-%02d %02d:%02d:%02d",y,mo,d,h,mi,(int)std::round(s));
    else
        std::snprintf(b,sizeof b,"%04d-%02d-%02d %02d:%02d:%06.3f",y,mo,d,h,mi,s);
    return b;
}

// ------------------------------------------------------------------- GRS80

namespace {
const double kA=6378137.0;
const double kRf=298.257222101;
const double kB=kA-kA/kRf;
const double kA2=kA*kA;
const double kB2=kB*kB;
}

//(as LINZ's Ellipsoid.xyz)
void grs80_to_ecef(double lat,double lon,double h,double xyz[3])
{
    const double clt=std::cos(lat*kPi/180),slt=std::sin(lat*kPi/180);
    const double cln=std::cos(lon*kPi/180),sln=std::sin(lon*kPi/180);
    const double bsac=std::hypot(kB*slt,kA*clt);
    const double p=kA2*clt/bsac+h*clt;
    xyz[0]=p*cln;
    xyz[1]=p*sln;
    xyz[2]=kB2*slt/bsac+h*slt;
}

//(LINZ's Ellipsoid.geodetic iteration, carried to convergence)
void grs80_from_ecef(const double xyz[3],double &lat,double &lon,double &h)
{
    const double x=xyz[0],y=xyz[1],z=xyz[2];
    const double p=std::hypot(x,y);
    double lt=std::atan2(kA2*z,kB2*p);
    for(int i=0;i<20;i++)
    {
        const double lt0=lt;
        const double slt=std::sin(lt),clt=std::cos(lt);
        const double bsac=std::hypot(kB*slt,kA*clt);
        lt=std::atan2(z+slt*(kA2-kB2)/bsac,p);
        if(std::fabs(lt-lt0)<1e-14)break;
    }
    const double slt=std::sin(lt),clt=std::cos(lt);
    const double bsac=std::hypot(kB*slt,kA*clt);
    h=p*clt+z*slt-bsac;
    lat=lt*180/kPi;
    lon=std::atan2(y,x)*180/kPi;
}

//(as LINZ's Ellipsoid.metres_per_degree at height 0)
void grs80_metres_per_degree(double lat,double &east,double &north)
{
    const double clt=std::cos(lat*kPi/180),slt=std::sin(lat*kPi/180);
    const double bsac=std::hypot(kB*slt,kA*clt);
    east=(kA2*clt/bsac)*kPi/180;
    north=(kA2*kB2/(bsac*bsac*bsac))*kPi/180;
}

// ------------------------------------------------- LINZ's ITRF to ITRF96

namespace {

//(each realisation and its row of LINZ's table, now the datum framework's
//Helmert sets (datums.cpp: "Transforming between ITRF and NZGD2000", 9 May
//2017; ITRF2020's from LINZ's python-linz-geodetic ITRF.py), each to
//ITRF96 at 2000.0 with its rates, IERS rotation signs)
struct ItrfRow
{
    Itrf frame;
    const char *name;
    const char *set;
};

const ItrfRow kItrf[]=
{
    {Itrf::Itrf2020,"ITRF2020","linz:itrf2020>itrf96"},
    {Itrf::Itrf2014,"ITRF2014","linz:itrf2014>itrf96"},
    {Itrf::Itrf2008,"ITRF2008","linz:itrf2008>itrf96"},
    {Itrf::Itrf2005,"ITRF2005","linz:itrf2005>itrf96"},
    {Itrf::Itrf2000,"ITRF2000","linz:itrf2000>itrf96"},
    {Itrf::Itrf97,"ITRF97","linz:itrf97>itrf96"},
    {Itrf::Itrf96,"ITRF96","linz:itrf96>itrf96"}
};

const ItrfRow &itrf_row(Itrf f)
{
    for(const ItrfRow &r:kItrf)
        if(r.frame==f)return r;
    return kItrf[sizeof kItrf/sizeof kItrf[0]-1];
}

//(X' = X + T + [[D,-Rz,Ry],[Rz,D,-Rx],[-Ry,Rx,D]] X with the row's
//parameters at the year, all negated when sign is -1: helmert_apply)
void helmert(const ItrfRow &row,double sign,const double x[3],double year,double out[3])
{
    helmert_apply(*helmert_set(row.set),sign,x,year,out);
}

//(New Zealand's datums in the framework's catalogue)
const DatumDef &nzgd2000_def()
{
    static const DatumDef *d=datum_find("nzgd2000");
    return *d;
}

const HeightDef &nzvd2016_def()
{
    static const HeightDef *h=height_find("nzvd2016");
    return *h;
}

}

const char *itrf_name(Itrf frame)
{
    return itrf_row(frame).name;
}

bool itrf_from_name(const std::string &name,Itrf &frame)
{
    std::string s=lower(trimmed(name));
    //(the IGS's realisations of ITRF2020 are ITRF2020 [IGSMAIL-8282, -8543, -8634])
    if(s=="igs20"||s=="igb20"||s=="igc20")s="itrf2020";
    if(s.rfind("itrf",0)!=0)s="itrf"+s;
    for(const ItrfRow &r:kItrf)
        if(lower(r.name)==s)
        {
            frame=r.frame;
            return true;
        }
    return false;
}

void itrf_to_itrf96(Itrf from,const double xyz[3],double year,double out[3])
{
    helmert(itrf_row(from),1.0,xyz,year,out);
}

void itrf96_to_itrf(Itrf to,const double xyz[3],double year,double out[3])
{
    helmert(itrf_row(to),-1.0,xyz,year,out);
}

// ------------------------------------------------------- deformation model

//(one grid file: its nodes from component.csv's extents and counts, its
//values read when first needed)
struct DeformationModel::Grid
{
    std::string submodel,file;
    double min_lon=0,max_lon=0,min_lat=0,max_lat=0,dlon=0,dlat=0;
    int nlon=0,nlat=0;
    bool spatial_complete=true;
    std::string displacement_type,error_type;
    //(the data columns after lon and lat, and where de dn du eh ev are
    //among them (-1: not in this grid))
    std::vector<std::string> columns;
    int col_of[5]={-1,-1,-1,-1,-1};
    bool loaded=false;
    std::string load_error;
    std::vector<double> data;
};

//(one component: a time function and a single or nested grid)
struct DeformationModel::Component
{
    std::string submodel;
    long id=0;
    std::string version_added,version_revoked;
    std::string time_function;
    double t0=kNaN,t1=kNaN,f0=kNaN,f1=kNaN,decay=kNaN;
    double min_date=kNaN,max_date=kNaN;
    bool time_complete=true;
    //(the grids, highest priority first)
    std::vector<std::pair<long,Grid*>> grids;
    bool applies(const std::string &v) const
    {
        return version_added<=v&&(version_revoked=="0"||version_revoked>v);
    }
};

namespace {

//(a component's time factor at t; false where it's undefined. LINZ's
//TimeFunction.calcFactor and TimeModel)
bool time_factor(double t,const std::string &fn,double t0,double t1,double f0,double f1,double k,
                 double min_date,double max_date,bool time_complete,double &f)
{
    if((!std::isnan(min_date)&&t<min_date)||(!std::isnan(max_date)&&t>max_date))
    {
        f=0;
        return time_complete;
    }
    if(fn=="velocity")f=(t-t0)/kDaysInYear;
    else if(fn=="step")f=(t<t0)?f0:f1;
    else if(fn=="ramp")
    {
        if(t<=t0)f=f0;
        else if(t>=t1)f=f1;
        else f=f0+(t-t0)*((t1>t0)?(f1-f0)/(t1-t0):0.0);
    }
    else
    {
        //(decay: k per year)
        if(t<=t0)f=f0;
        else if(std::isnan(t1))f=f0+(f1-f0)*(1-std::exp(-k*(t-t0)/kDaysInYear));
        else if(t>=t1)f=f1;
        else f=f0+(f1-f0)/(1-std::exp(-k*(t1-t0)/kDaysInYear))*(1-std::exp(-k*(t-t0)/kDaysInYear));
    }
    return true;
}

}

DeformationModel::DeformationModel()=default;
DeformationModel::~DeformationModel()=default;

bool DeformationModel::read_text(const std::string &name,std::string &text,std::string &err) const
{
    if(from_zip_)return zip_.read(root_+name,text,err);
    const std::string path=root_+"/"+name;
    std::ifstream f(path,std::ios::binary);
    if(!f)
    {
        err="can't open "+path;
        return false;
    }
    std::ostringstream ss;
    ss<<f.rdbuf();
    text=ss.str();
    return true;
}

bool DeformationModel::load(const std::string &path,std::string &err)
{
    loaded_=false;
    grids_.clear();
    components_.clear();
    versions_.clear();
    version_notes_.clear();
    metadata_.clear();
    from_zip_=false;
    root_.clear();
    std::error_code ec;
    if(std::filesystem::is_directory(path,ec))
    {
        if(std::filesystem::is_regular_file(path+"/model.csv",ec))root_=path;
        else if(std::filesystem::is_regular_file(path+"/model/model.csv",ec))root_=path+"/model";
        else
        {
            err=path+" has no model.csv (nor model/model.csv)";
            return false;
        }
    }
    else
    {
        if(!zip_.open_file(path,err))return false;
        //(the folder holding model.csv and version.csv: model/ in LINZ's zip)
        bool found=false;
        for(const std::string &n:zip_.names())
        {
            if(n.size()<9||n.compare(n.size()-9,9,"model.csv")!=0)continue;
            const std::string prefix=n.substr(0,n.size()-9);
            if(!prefix.empty()&&prefix.back()!='/')continue;
            if(!zip_.has(prefix+"version.csv"))continue;
            if(!found||prefix=="model/"||prefix.size()<root_.size())root_=prefix;
            found=true;
        }
        if(!found)
        {
            err=path+" holds no deformation model (no model.csv beside a version.csv)";
            return false;
        }
        from_zip_=true;
    }
    std::string text;
    //(the versions: the newest is the one used)
    if(!read_text("version.csv",text,err))return false;
    {
        const CsvTable t=csv_table(text);
        const int cv=t.column("version");
        if(cv<0)
        {
            err="version.csv has no version column";
            return false;
        }
        //(and, for showing, each version's release date and LINZ's reason)
        const int cd=t.column("release_date"),cr=t.column("reason");
        for(size_t i=0;i<t.rows.size();i++)
        {
            const std::string v=trimmed(t.get(i,cv));
            if(v.size()!=8||!all_digits(v,0,8))
            {
                err="version.csv: a version that isn't YYYYMMDD: "+v;
                return false;
            }
            versions_.push_back(v);
            version_notes_[v]={trimmed(t.get(i,cd)),trimmed(t.get(i,cr))};
        }
    }
    if(versions_.empty())
    {
        err="version.csv lists no versions";
        return false;
    }
    std::sort(versions_.begin(),versions_.end());
    latest_=versions_.back();
    if(read_text("metadata.csv",text,err))
    {
        const CsvTable t=csv_table(text);
        const int ci=t.column("item"),cv=t.column("value");
        for(size_t i=0;i<t.rows.size();i++)
            metadata_[trimmed(t.get(i,ci))]=t.get(i,cv);
    }
    {
        const auto m=metadata_.find("version");
        if(m!=metadata_.end()&&!trimmed(m->second).empty()&&trimmed(m->second)!=latest_)
        {
            err="metadata.csv's version "+trimmed(m->second)+" isn't version.csv's newest, "+latest_;
            return false;
        }
    }
    auto known_version=[&](const std::string &v)
    {
        return v=="0"||std::find(versions_.begin(),versions_.end(),v)!=versions_.end();
    };
    //(the submodels, then each one's components)
    if(!read_text("model.csv",text,err))return false;
    const CsvTable model=csv_table(text);
    const int cs=model.column("submodel");
    if(cs<0)
    {
        err="model.csv has no submodel column";
        return false;
    }
    for(size_t mi=0;mi<model.rows.size();mi++)
    {
        const std::string sub=trimmed(model.get(mi,cs));
        if(sub.empty())continue;
        if(!read_text(sub+"/component.csv",text,err))return false;
        const CsvTable c=csv_table(text);
        const char *need[]={"version_added","version_revoked","component","priority","min_lon","max_lon",
                            "min_lat","max_lat","spatial_complete","min_date","max_date","time_complete",
                            "npoints1","npoints2","displacement_type","error_type","spatial_model",
                            "time_function","time0","factor0","time1","factor1","decay","file1"};
        for(const char *k:need)
            if(c.column(k)<0)
            {
                err=sub+"/component.csv has no "+k+" column";
                return false;
            }
        auto col=[&](size_t row,const char *k){return trimmed(c.get(row,c.column(k)));};
        //(the nested groups of this component.csv, by component id)
        std::map<long,size_t> groups;
        for(size_t r=0;r<c.rows.size();r++)
        {
            const std::string where=sub+"/component.csv row "+std::to_string(r+2);
            Component k;
            k.submodel=sub;
            k.version_added=col(r,"version_added");
            k.version_revoked=col(r,"version_revoked");
            if(!known_version(k.version_added)||k.version_added=="0"||!known_version(k.version_revoked))
            {
                err=where+": a version that isn't in version.csv";
                return false;
            }
            long id=0,priority=0,nlon=0,nlat=0;
            double min_lon=0,max_lon=0,min_lat=0,max_lat=0;
            if(!integer(col(r,"component"),id)||!integer(col(r,"priority"),priority)||
               !integer(col(r,"npoints1"),nlon)||!integer(col(r,"npoints2"),nlat)||
               !number(col(r,"min_lon"),min_lon)||!number(col(r,"max_lon"),max_lon)||
               !number(col(r,"min_lat"),min_lat)||!number(col(r,"max_lat"),max_lat))
            {
                err=where+": a bad number";
                return false;
            }
            if(col(r,"spatial_model")!="llgrid")
            {
                err=where+": spatial model "+col(r,"spatial_model")+" isn't supported (llgrid only)";
                return false;
            }
            const std::string dtype=col(r,"displacement_type"),etype=col(r,"error_type");
            auto type_ok=[](const std::string &s){return s=="horizontal"||s=="vertical"||s=="3d"||s=="none";};
            if(!type_ok(dtype)||!type_ok(etype)||(dtype=="none"&&etype=="none"))
            {
                err=where+": displacement_type "+dtype+", error_type "+etype;
                return false;
            }
            if(nlon<2||nlat<2||!(max_lon>min_lon)||!(max_lat>min_lat))
            {
                err=where+": a grid needs two or more rows and columns and a positive extent";
                return false;
            }
            //(a grid on the globe: its west edge a longitude (-180 to 360),
            //no wider than a turn, its latitudes on the globe, and a count
            //of nodes a grid file can have. A crafted one (min_lon 1e300)
            //hung every conversion; it's refused here, saying why)
            if(!(min_lon>=-180.0&&min_lon<=360.0)||!(max_lon-min_lon<=360.0)||!(min_lat>=-90.0)||!(max_lat<=90.0)||
               (nlon>1000000)||(nlat>1000000)||((double)nlon*(double)nlat>1e8))
            {
                err=where+": a grid this reader can't take (its longitudes from -180 to 360 and no wider than "
                    "360 degrees, its latitudes from -90 to 90, at most 100 million nodes)";
                return false;
            }
            const std::string sc=col(r,"spatial_complete"),tc=col(r,"time_complete");
            if((sc!="Y"&&sc!="N")||(tc!="Y"&&tc!="N"))
            {
                err=where+": spatial_complete and time_complete are Y or N";
                return false;
            }
            k.time_complete=(tc=="Y");
            k.time_function=col(r,"time_function");
            if(!model_date(col(r,"min_date"),k.min_date)||!model_date(col(r,"max_date"),k.max_date)||
               !model_date(col(r,"time0"),k.t0)||!model_date(col(r,"time1"),k.t1))
            {
                err=where+": a bad date";
                return false;
            }
            auto optional_number=[&](const char *name,double &v)
            {
                const std::string s=col(r,name);
                v=kNaN;
                return s.empty()||number(s,v);
            };
            if(!optional_number("factor0",k.f0)||!optional_number("factor1",k.f1)||
               !optional_number("decay",k.decay))
            {
                err=where+": a bad factor or decay";
                return false;
            }
            //(the time function's parameters, as LINZ's TimeModel insists)
            const std::string &fn=k.time_function;
            bool tf_ok=!std::isnan(k.t0);
            if(fn=="velocity"){}
            else if(fn=="step")tf_ok=tf_ok&&!std::isnan(k.f0)&&!std::isnan(k.f1);
            else if(fn=="ramp")tf_ok=tf_ok&&!std::isnan(k.t1)&&(k.t0<=k.t1)&&!std::isnan(k.f0)&&!std::isnan(k.f1);
            else if(fn=="decay")tf_ok=tf_ok&&!std::isnan(k.f0)&&!std::isnan(k.f1)&&(k.decay>0)&&
                                       (std::isnan(k.t1)||k.t0<=k.t1);
            else tf_ok=false;
            if(!tf_ok)
            {
                err=where+": time function "+fn+" without its parameters";
                return false;
            }
            //(the grid, shared by every row that names its file)
            const std::string file=col(r,"file1");
            if(file.empty())
            {
                err=where+": no file1";
                return false;
            }
            Grid *g=nullptr;
            for(const std::unique_ptr<Grid> &x:grids_)
                if(x->submodel==sub&&x->file==file)g=x.get();
            if(g)
            {
                if(g->min_lon!=min_lon||g->max_lon!=max_lon||g->min_lat!=min_lat||g->max_lat!=max_lat||
                   g->nlon!=nlon||g->nlat!=nlat||g->spatial_complete!=(sc=="Y")||
                   g->displacement_type!=dtype||g->error_type!=etype)
                {
                    err=where+": "+file+" is described two ways";
                    return false;
                }
            }
            else
            {
                std::unique_ptr<Grid> ng(new Grid);
                ng->submodel=sub;
                ng->file=file;
                ng->min_lon=min_lon;
                ng->max_lon=max_lon;
                ng->min_lat=min_lat;
                ng->max_lat=max_lat;
                ng->nlon=(int)nlon;
                ng->nlat=(int)nlat;
                ng->dlon=(max_lon-min_lon)/(double)(nlon-1);
                ng->dlat=(max_lat-min_lat)/(double)(nlat-1);
                ng->spatial_complete=(sc=="Y");
                ng->displacement_type=dtype;
                ng->error_type=etype;
                //(LINZ's column order: de dn for horizontal or 3d, du for
                //vertical or 3d, then eh, ev)
                if(dtype=="horizontal"||dtype=="3d"){ng->columns.push_back("de");ng->columns.push_back("dn");}
                if(dtype=="vertical"||dtype=="3d")ng->columns.push_back("du");
                if(etype=="horizontal"||etype=="3d")ng->columns.push_back("eh");
                if(etype=="vertical"||etype=="3d")ng->columns.push_back("ev");
                static const char *names[5]={"de","dn","du","eh","ev"};
                for(size_t i=0;i<ng->columns.size();i++)
                    for(int j=0;j<5;j++)
                        if(ng->columns[i]==names[j])ng->col_of[j]=(int)i;
                g=ng.get();
                grids_.push_back(std::move(ng));
            }
            //(a nested grid's further rows join its group; they must agree
            //on the versions, the time function and the types)
            if(id>0)
            {
                const auto it=groups.find(id);
                if(it!=groups.end())
                {
                    Component &first=components_[it->second];
                    auto same=[](double a,double b){return (a==b)||(std::isnan(a)&&std::isnan(b));};
                    //(LINZ's compatibility hash: the versions, the types
                    //and the time function's parameters)
                    if(first.version_added!=k.version_added||first.version_revoked!=k.version_revoked||
                       first.time_function!=k.time_function||!same(first.t0,k.t0)||!same(first.t1,k.t1)||
                       !same(first.f0,k.f0)||!same(first.f1,k.f1)||!same(first.decay,k.decay)||
                       first.grids.front().second->displacement_type!=dtype||
                       first.grids.front().second->error_type!=etype)
                    {
                        err=where+": component "+std::to_string(id)+"'s rows disagree on versions, time function or types";
                        return false;
                    }
                    first.grids.push_back({priority,g});
                    std::stable_sort(first.grids.begin(),first.grids.end(),
                                     [](const std::pair<long,Grid*> &a,const std::pair<long,Grid*> &b){return a.first>b.first;});
                    continue;
                }
                groups[id]=components_.size();
            }
            k.id=id;
            k.grids.push_back({priority,g});
            components_.push_back(k);
        }
    }
    if(components_.empty())
    {
        err="the model has no components";
        return false;
    }
    version_=latest_;
    loaded_=true;
    return true;
}

std::vector<std::string> DeformationModel::versions() const
{
    return versions_;
}

bool DeformationModel::set_version(const std::string &version,std::string &err)
{
    if(std::find(versions_.begin(),versions_.end(),version)==versions_.end())
    {
        err="the model has no version "+version;
        return false;
    }
    version_=version;
    return true;
}

std::string DeformationModel::release_date(const std::string &version) const
{
    const auto it=version_notes_.find(version);
    return (it==version_notes_.end())?std::string():it->second.first;
}

std::string DeformationModel::version_reason(const std::string &version) const
{
    const auto it=version_notes_.find(version);
    return (it==version_notes_.end())?std::string():it->second.second;
}

std::string DeformationModel::metadata(const std::string &item) const
{
    const auto it=metadata_.find(item);
    return (it==metadata_.end())?std::string():it->second;
}

DatumExtent DeformationModel::extent() const
{
    DatumExtent e;
    bool any=false;
    for(const Component &c:components_)
    {
        if(!c.applies(version_))continue;
        for(const auto &pg:c.grids)
        {
            const Grid &g=*pg.second;
            if(g.spatial_complete)continue;
            if(!any)
            {
                e.min_lon=g.min_lon;
                e.max_lon=g.max_lon;
                e.min_lat=g.min_lat;
                e.max_lat=g.max_lat;
                any=true;
            }
            else
            {
                e.min_lon=std::max(e.min_lon,g.min_lon);
                e.max_lon=std::min(e.max_lon,g.max_lon);
                e.min_lat=std::max(e.min_lat,g.min_lat);
                e.max_lat=std::min(e.max_lat,g.max_lat);
            }
        }
    }
    if(!any)
    {
        //(every grid is zero outside itself: the model is defined
        //everywhere; say where its grids are)
        for(const std::unique_ptr<Grid> &g:grids_)
        {
            if(!any)
            {
                e.min_lon=g->min_lon;
                e.max_lon=g->max_lon;
                e.min_lat=g->min_lat;
                e.max_lat=g->max_lat;
                any=true;
            }
            e.min_lon=std::min(e.min_lon,g->min_lon);
            e.max_lon=std::max(e.max_lon,g->max_lon);
            e.min_lat=std::min(e.min_lat,g->min_lat);
            e.max_lat=std::max(e.max_lat,g->max_lat);
        }
    }
    return e;
}

bool DeformationModel::load_grid(Grid &g,std::string &err) const
{
    if(g.loaded)
    {
        err=g.load_error;
        return g.load_error.empty();
    }
    g.loaded=true;
    std::string text;
    const std::string name=g.submodel+"/"+g.file;
    if(!read_text(name,text,err))
    {
        g.load_error=err;
        return false;
    }
    const std::vector<std::vector<std::string>> rows=parse_csv(text);
    auto fail=[&](const std::string &why)
    {
        err=name+": "+why;
        g.load_error=err;
        g.data.clear();
        return false;
    };
    if(rows.empty())return fail("empty");
    //(the header: lon, lat, then the columns its types say, in order)
    const std::vector<std::string> &h=rows.front();
    if(h.size()<2+g.columns.size()||trimmed(h[0])!="lon"||trimmed(h[1])!="lat")
        return fail("the header isn't lon,lat,...");
    for(size_t i=0;i<g.columns.size();i++)
        if(trimmed(h[2+i])!=g.columns[i])return fail("column "+std::to_string(i+3)+" isn't "+g.columns[i]);
    const size_t n=(size_t)g.nlon*(size_t)g.nlat;
    if(rows.size()-1!=n)
        return fail(std::to_string(rows.size()-1)+" nodes, not "+std::to_string(g.nlon)+" x "+std::to_string(g.nlat));
    const size_t nc=g.columns.size();
    g.data.assign(n*nc,kNaN);
    //(nodes south to north, each row west to east, where the extents put
    //them: LINZ's check, to a ten-thousandth of a step)
    for(size_t i=0;i<n;i++)
    {
        const std::vector<std::string> &r=rows[i+1];
        double lon=0,lat=0;
        if(r.size()<2||!number(r[0],lon)||!number(r[1],lat))return fail("node "+std::to_string(i)+" has no position");
        const size_t col=i%(size_t)g.nlon,row=i/(size_t)g.nlon;
        const double x=g.min_lon+(double)col*g.dlon,y=g.min_lat+(double)row*g.dlat;
        if(std::fabs(lon-x)>g.dlon/10000.0||std::fabs(lat-y)>g.dlat/10000.0)
            return fail("node "+std::to_string(i)+" is at "+r[0]+","+r[1]+", out of sequence");
        for(size_t k=0;k<nc;k++)
        {
            const std::string v=(2+k<r.size())?trimmed(r[2+k]):std::string();
            if(v.empty())continue;      //(undefined: NaN)
            double d=0;
            if(!number(v,d))return fail("node "+std::to_string(i)+" has a bad value");
            g.data[i*nc+k]=d;
        }
    }
    return true;
}

bool DeformationModel::grid_value(Grid &g,double lon,double lat,double v[5],bool &inside,std::string &err) const
{
    for(int i=0;i<5;i++)v[i]=0;
    //(a longitude west of the grid is taken east by whole turns, as
    //before; one far west of it, two turns or more, in one step rather than
    //the loop that never ended; one east of the grid's west edge as it is)
    double x=lon;
    if(x<g.min_lon-720.0)x=near_turns(x,g.min_lon);
    while(x<g.min_lon)x+=360;
    if(x>g.max_lon||lat<g.min_lat||lat>g.max_lat)
    {
        inside=false;
        return true;
    }
    inside=true;
    if(!load_grid(g,err))return false;
    double wx=(x-g.min_lon)/g.dlon,wy=(lat-g.min_lat)/g.dlat;
    int nx=(int)wx,ny=(int)wy;
    if(nx>=g.nlon-1)nx=g.nlon-2;
    if(ny>=g.nlat-1)ny=g.nlat-2;
    wx-=nx;
    wy-=ny;
    const size_t nc=g.columns.size();
    const size_t i00=((size_t)ny*(size_t)g.nlon+(size_t)nx)*nc;
    const size_t i10=i00+nc,i01=i00+(size_t)g.nlon*nc,i11=i01+nc;
    const double w00=(1-wx)*(1-wy),w10=wx*(1-wy),w01=(1-wx)*wy,w11=wx*wy;
    bool undefined=false;
    for(int j=0;j<5;j++)
    {
        const int k=g.col_of[j];
        if(k<0)continue;
        //(a blank node anywhere among the four, whatever its weight, is
        //undefined, as numpy's NaN sum is in LINZ's code)
        const double val=g.data[i00+(size_t)k]*w00+g.data[i10+(size_t)k]*w10+
                         g.data[i01+(size_t)k]*w01+g.data[i11+(size_t)k]*w11;
        if(std::isnan(val))undefined=true;
        v[j]=val;
    }
    if(undefined)
    {
        err="the deformation model is undefined here ("+g.submodel+"/"+g.file+" has a blank node)";
        return false;
    }
    return true;
}

bool DeformationModel::displacement(double lon,double lat,double mjd,double enu[3],std::string *why,
                                    std::vector<DeformationPart> *parts) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    enu[0]=enu[1]=enu[2]=0;
    if(parts)parts->clear();
    if(!loaded_)
    {
        if(why)*why="no deformation model";
        return false;
    }
    if(!std::isfinite(lon)||!std::isfinite(lat)||!std::isfinite(mjd))
    {
        if(why)*why="no position or date to convert";
        return false;
    }
    //(every applying component's time factor first: one that is undefined
    //at this date makes the whole model undefined, as LINZ's setDate)
    std::vector<double> factor(components_.size(),0.0);
    for(size_t i=0;i<components_.size();i++)
    {
        const Component &c=components_[i];
        if(!c.applies(version_))continue;
        if(!time_factor(mjd,c.time_function,c.t0,c.t1,c.f0,c.f1,c.decay,c.min_date,c.max_date,
                        c.time_complete,factor[i]))
        {
            if(why)*why="the deformation model is undefined at "+datum_epoch_text(mjd)+" ("+c.submodel+")";
            return false;
        }
    }
    for(size_t i=0;i<components_.size();i++)
    {
        const Component &c=components_[i];
        if(!c.applies(version_)||factor[i]==0.0)continue;
        double v[5]={0,0,0,0,0};
        for(const auto &pg:c.grids)
        {
            Grid &g=*pg.second;
            bool inside=false;
            std::string err;
            if(!grid_value(g,lon,lat,v,inside,err))
            {
                if(why)*why=err;
                return false;
            }
            if(inside)break;
            if(!g.spatial_complete)
            {
                char b[160];
                std::snprintf(b,sizeof b,"%.6f %.6f is outside the deformation model (%s/%s)",
                              lon,lat,g.submodel.c_str(),g.file.c_str());
                if(why)*why=b;
                return false;
            }
        }
        for(int j=0;j<3;j++)enu[j]+=factor[i]*v[j];
        if(parts)
        {
            DeformationPart *p=nullptr;
            for(DeformationPart &q:*parts)
                if(q.submodel==c.submodel)p=&q;
            if(!p)
            {
                parts->push_back(DeformationPart());
                p=&parts->back();
                p->submodel=c.submodel;
            }
            for(int j=0;j<3;j++)p->enu[j]+=factor[i]*v[j];
        }
    }
    return true;
}

// ------------------------------------------------------------------- geoid

bool GeoidGrid::load(const std::string &path,std::string &err)
{
    std::ifstream f(path,std::ios::binary);
    if(!f)
    {
        err="can't open "+path;
        return false;
    }
    char magic[4]={0,0,0,0};
    f.read(magic,4);
    f.close();
    const std::string base=std::filesystem::path(path).filename().string();
    if(magic[0]=='P'&&magic[1]=='K'&&magic[2]==3&&magic[3]==4)
    {
        ZipArchive z;
        if(!z.open_file(path,err))return false;
        //(the geoid itself, not LINZ's local vertical datum conversions
        //beside it: the largest .sid whose name says geoid, else the
        //largest .sid)
        std::string best;
        long long best_size=-1;
        bool best_geoid=false;
        for(const std::string &n:z.names())
        {
            const std::string l=lower(n);
            if(l.size()<4||l.compare(l.size()-4,4,".sid")!=0)continue;
            const bool g=std::filesystem::path(l).filename().string().find("geoid")!=std::string::npos;
            const long long s=z.size_of(n);
            if((g&&!best_geoid)||((g==best_geoid)&&s>best_size))
            {
                best=n;
                best_size=s;
                best_geoid=g;
            }
        }
        if(best.empty())
        {
            err=path+" holds no .sid geoid";
            return false;
        }
        std::string text;
        if(!z.read(best,text,err))return false;
        return load_text(text,std::filesystem::path(best).filename().string(),err);
    }
    std::ifstream in(path,std::ios::binary);
    std::ostringstream ss;
    ss<<in.rdbuf();
    return load_text(ss.str(),base,err);
}

bool GeoidGrid::load_text(const std::string &text,const std::string &name,std::string &err)
{
    n_.clear();
    const char *p=text.c_str();
    const char *end=p+text.size();
    auto next=[&](double &v)->bool
    {
        while(p<end&&std::isspace((unsigned char)*p))p++;
        if(p>=end)return false;
        char *e=nullptr;
        v=std::strtod(p,&e);
        if(!e||e==p)return false;
        p=e;
        return std::isfinite(v);
    };
    double h[6];
    for(double &x:h)
        if(!next(x))
        {
            err=name+": no Sideris header (nrows ncols lat lon dlat dlon)";
            return false;
        }
    if(h[0]<2||h[1]<2||h[0]!=std::floor(h[0])||h[1]!=std::floor(h[1])||h[0]*h[1]>2e8||
       !(h[4]>0)||!(h[5]>0)||std::fabs(h[2])>90)
    {
        err=name+": a header this reader doesn't know";
        return false;
    }
    //(a grid on the globe: its first longitude -180 to 360, steps of a
    //degree at most (60 minutes), no wider than a turn. A crafted header
    //(a longitude of 1e300, a step of 1e14 minutes) hung every height)
    if(!(h[3]>=-180.0&&h[3]<=360.0)||!(h[4]<=60.0)||!(h[5]<=60.0)||!((h[1]-1)*h[5]/60.0<=360.0+1e-9))
    {
        err=name+": a grid this reader can't take (its first longitude from -180 to 360, steps of up to "
            "60 minutes, no wider than 360 degrees)";
        return false;
    }
    const int rows=(int)h[0],cols=(int)h[1];
    const double dlat=h[4]/60.0,dlon=h[5]/60.0;
    if(h[2]-(rows-1)*dlat<-90.0000001)
    {
        err=name+": its rows would pass the south pole";
        return false;
    }
    //(each value needs a character and a space: a header that promises
    //more than the file can hold is refused before the grid is made (a
    //40-byte file took 800 MB for 3 s))
    if(h[0]*h[1]>(double)(end-p+1)/2.0)
    {
        err=name+": its header says "+std::to_string((long long)(h[0]*h[1]))+" values, more than its "+
            std::to_string((long long)text.size())+" bytes can hold";
        return false;
    }
    std::vector<float> v((size_t)rows*(size_t)cols);
    for(size_t i=0;i<v.size();i++)
    {
        double x=0;
        if(!next(x)||std::fabs(x)>1000)
        {
            err=name+": value "+std::to_string(i)+" of "+std::to_string(v.size())+" is missing or bad";
            return false;
        }
        v[i]=(float)x;
    }
    double extra=0;
    if(next(extra))
    {
        err=name+": more values than the header says";
        return false;
    }
    n_.swap(v);
    rows_=rows;
    cols_=cols;
    lat0_=h[2];
    lon0_=h[3];
    dlat_=dlat;
    dlon_=dlon;
    name_=name;
    return true;
}

DatumExtent GeoidGrid::extent() const
{
    DatumExtent e;
    e.min_lon=lon0_;
    e.max_lon=lon0_+(cols_-1)*dlon_;
    e.max_lat=lat0_;
    e.min_lat=lat0_-(rows_-1)*dlat_;
    return e;
}

bool GeoidGrid::undulation(double lat,double lon,double &n) const
{
    if(n_.empty()||!std::isfinite(lat)||!std::isfinite(lon))return false;
    double x=near_turns(lon,lon0_);
    while(x<lon0_)x+=360;
    while(x>lon0_+360)x-=360;
    const double c=(x-lon0_)/dlon_,r=(lat0_-lat)/dlat_;
    //(a thousandth of a step of slack at the edges, for rounding)
    if(r<-1e-3||r>rows_-1+1e-3||c<-1e-3||c>cols_-1+1e-3)return false;
    int i=(int)std::floor(r),j=(int)std::floor(c);
    i=std::max(0,std::min(i,rows_-2));
    j=std::max(0,std::min(j,cols_-2));
    const double fr=std::max(0.0,std::min(1.0,r-i)),fc=std::max(0.0,std::min(1.0,c-j));
    const size_t a=(size_t)i*(size_t)cols_+(size_t)j;
    const size_t b=a+(size_t)cols_;
    n=(1-fr)*((1-fc)*n_[a]+fc*n_[a+1])+fr*((1-fc)*n_[b]+fc*n_[b+1]);
    return true;
}

// ------------------------------------------------------------- conversions

//(New Zealand's conversions are the datum framework's NZGD2000 (datums.h):
//its chain, LINZ's table's ITRF2020 row then the model subtracted, run with
//this model; the arithmetic is the one these functions always did)
bool itrf2020_to_nzgd2000(const DeformationModel &model,const double xyz[3],double mjd,
                          double llh[3],std::string *err,double enu[3],
                          std::vector<DeformationPart> *parts)
{
    DatumEngine e;
    e.set_model("nzgd2000-model",&model);
    DatumCoords c;
    if(!e.to_datum(nzgd2000_def(),xyz,mjd,c,err,parts!=nullptr))
    {
        if(parts)parts->swap(c.parts);
        return false;
    }
    for(int i=0;i<3;i++)llh[i]=c.llh[i];
    if(enu)for(int i=0;i<3;i++)enu[i]=c.enu[i];
    if(parts)parts->swap(c.parts);
    return true;
}

bool nzgd2000_to_itrf2020(const DeformationModel &model,const double llh[3],double mjd,
                          double xyz[3],std::string *err,double enu[3])
{
    DatumEngine e;
    e.set_model("nzgd2000-model",&model);
    DatumCoords c;
    for(int i=0;i<3;i++)c.llh[i]=llh[i];
    c.geodetic=true;
    return e.from_datum(nzgd2000_def(),c,mjd,xyz,err,enu);
}

bool itrf2020_move(const DeformationModel &model,const double xyz[3],double mjd_from,
                   double mjd_to,double out[3],std::string *err)
{
    DatumEngine e;
    e.set_model("nzgd2000-model",&model);
    return e.move(nzgd2000_def(),xyz,mjd_from,mjd_to,out,err);
}

bool nzvd2016_height(const GeoidGrid &geoid,double lat,double lon,double h,double &height)
{
    DatumEngine e;
    e.set_geoid("nzgeoid2016",&geoid);
    double n=0;
    return e.height(nzvd2016_def(),lat,lon,h,height,n);
}

// ------------------------------------------------------------------ region

std::string datum_url_file_name(const std::vector<std::string> &urls)
{
    for(std::string u:urls)
    {
        const size_t q=u.find_first_of("?#");
        if(q!=std::string::npos)u.erase(q);
        while(!u.empty()&&(u.back()=='/'||u.back()=='\\'))u.pop_back();
        const size_t s=u.find_last_of("/\\");
        const std::string base=(s==std::string::npos)?u:u.substr(s+1);
        if(!base.empty()&&base.find("://")==std::string::npos&&base!="."&&base!="..")return base;
    }
    return std::string();
}

//(the catalogue's NZGD2000 region: the same box, the same comparisons)
bool nzgd2000_region(double lat,double lon)
{
    return datum_covers(nzgd2000_def(),lat,lon);
}

// ------------------------------------------------------- a position's datums

void nz_datums(const DeformationModel &model,const GeoidGrid *geoid,const double xyz[3],double mjd,
               NzDatums &out)
{
    out=NzDatums();
    std::string why;
    DatumEngine e;
    e.set_model("nzgd2000-model",&model);
    DatumCoords c;
    if(!e.to_datum(nzgd2000_def(),xyz,mjd,c,&why))
    {
        out.note="no NZGD2000 position: "+why;
        return;
    }
    for(int i=0;i<3;i++)
    {
        out.llh[i]=c.llh[i];
        out.enu[i]=c.enu[i];
    }
    out.nzgd2000=true;
    if(!geoid||!geoid->loaded())
    {
        out.note="no NZVD2016 height: no geoid";
        return;
    }
    e.set_geoid("nzgeoid2016",geoid);
    double n=0,height=0;
    if(!e.height(nzvd2016_def(),out.llh[0],out.llh[1],out.llh[2],height,n))
    {
        out.note="no NZVD2016 height: the position is outside the geoid's grid ("+geoid->name()+")";
        return;
    }
    out.nzvd2016=true;
    out.undulation=n;
    out.height=height;
}

}
