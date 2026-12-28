#include "products.h"
#include "sources.h"
#include "bias_fetch.h"
#include "fetch.h"
#include "gps_time.h"
#include "product_check.h"
#include "sp3_merge.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <algorithm>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <thread>
#include <map>
#include <system_error>

#ifdef _WIN32
#include <process.h>
#else
#include <unistd.h>
#endif

namespace gnss {

namespace {

Sources g_sources=Sources::defaults();

long own_pid()
{
#ifdef _WIN32
    return (long)_getpid();
#else
    return (long)getpid();
#endif
}

}

//(the name of a file curl downloads into, this process's own:
//OUT.<pid>_<start>.WHAT. A run stopped while its curl was downloading leaves
//that curl writing its file for up to its ten minutes (and on Windows holding
//it, so it can be neither removed nor written), and a fixed name had the next
//run's download of the same file fail until it ended. The start time too, as
//Windows soon gives a dead process's number to another. WHAT stays last, so
//the PPP tab's progress (it watches *.part and *.part.gz) still sees them.
//The files the programme writes itself keep OUT.part: the cache's lock
//keeps another run off them, and nothing of a stopped run holds them)
static std::string part_name(const std::string &out,const char *what)
{
    static const std::string tag=std::to_string(own_pid())+"_"+std::to_string((long long)std::time(nullptr));
    return out+"."+tag+"."+what;
}

//(the partial files of OUT that stopped runs left (OUT.<pid>_<start>.part.gz
//and .download, OUT.part, and older versions' OUT.part.gz and OUT.download):
//removed once an hour old, when no curl can still be writing them)
static void remove_stale_parts(const std::string &out)
{
    const std::filesystem::path p(out);
    const std::string base=p.filename().string()+".";
    std::error_code ec;
    const auto now=std::filesystem::file_time_type::clock::now();
    for(std::filesystem::directory_iterator it(p.parent_path(),ec),end;it!=end&&!ec;it.increment(ec))
    {
        const std::string n=it->path().filename().string();
        if(n.compare(0,base.size(),base)!=0)continue;
        if((n.find(".part",base.size()-1)==std::string::npos)&&(n.find(".download",base.size()-1)==std::string::npos))
            continue;
        std::error_code fec;
        const auto t=std::filesystem::last_write_time(it->path(),fec);
        if(fec||(std::chrono::duration_cast<std::chrono::minutes>(now-t).count()<60))continue;
        std::filesystem::remove(it->path(),fec);
    }
}

void product_set_sources(const Sources &s)
{
    g_sources=s;
    fetch_forget_servers();
}
const Sources &product_get_sources(){return g_sources;}

static bool g_cache_only=false;
void product_set_cache_only(bool on){g_cache_only=on;}
bool product_get_cache_only(){return g_cache_only;}

static bool g_keep_superseded=false;
void product_set_keep_superseded(bool on){g_keep_superseded=on;}
bool product_get_keep_superseded(){return g_keep_superseded;}

//(between rounds when no server with the file could be reached. A set asked
//for by name is waited for; the automatic choice takes the next set instead)
static std::vector<int> g_delays={20,40,60};
void product_set_retry_delays(const std::vector<int> &delays)
{
    if(!delays.empty())g_delays=delays;
}

//(the longest a fetch goes on trying in all, by the clock)
static int g_max_wait=150;
void product_set_max_wait(int seconds)
{
    g_max_wait=std::max(0,seconds);
}
int product_get_max_wait(){return g_max_wait;}

namespace {

//(no waiting for servers while this lives)
struct NoWait
{
    int was=g_max_wait;
    NoWait(){g_max_wait=0;}
    ~NoWait(){g_max_wait=was;}
};

//(the rounds of a fetch: WAIT sleeps before the next one, or says the time
//is up)
class Rounds
{
public:
    bool wait(const std::string &err,const std::function<void(const std::string&)> &log)
    {
        const int d=g_delays[(size_t)std::min<int>((int)g_delays.size()-1,round_)];
        const double gone=std::chrono::duration<double>(std::chrono::steady_clock::now()-start_).count();
        if((g_max_wait<=0)||(++round_>=11)||(gone+d>g_max_wait))return false;
        if(log)log(err+": trying again in "+std::to_string(d)+" s");
        std::this_thread::sleep_for(std::chrono::seconds(d));
        fetch_forget_servers();
        return true;
    }
private:
    int round_=0;
    std::chrono::steady_clock::time_point start_=std::chrono::steady_clock::now();
};

//(the servers a fetch couldn't reach, for its message)
struct Unreached
{
    std::vector<std::string> hosts;
    void add(const std::string &url)
    {
        const std::string h=fetch_host(url);
        if(std::find(hosts.begin(),hosts.end(),h)==hosts.end())hosts.push_back(h);
    }
    std::string text() const {return "couldn't reach "+fetch_join(hosts);}
};

//(a small file's download needn't take as long as a day of clocks)
FetchOptions options_for(const std::string &kind)
{
    FetchOptions o;
    if((kind=="ERP")||(kind=="BIA")||(kind=="GIM"))o.max_s=90;
    return o;
}

FetchOptions listing_options()
{
    FetchOptions o;
    o.list=true;
    o.max_s=60;
    return o;
}

//(a failed download said in the log: once for a server that is dead, by
//fetch_url itself, and a line for each other file)
void say_failed(const std::string &url,FetchEnd f,const std::string &why,
                const std::function<void(const std::string&)> &log)
{
    if(!log)return;
    if(f==FetchEnd::NotThere)log("no "+url);
    else if(!fetch_skipped(url))log(url+": "+why);
}

}

//(the kind of product a file name carries, for the sources' rules)
static const char *kind_of_name(const std::string &name)
{
    if(name.find("_ORB.SP3")!=std::string::npos)return "SP3";
    if(name.find("_CLK.CLK")!=std::string::npos)return "CLK";
    if(name.find("_ERP.ERP")!=std::string::npos)return "ERP";
    if(name.find("_OSB.BIA")!=std::string::npos)return "BIA";
    if(name.find("_GIM.INX")!=std::string::npos)return "GIM";
    return "";
}

const char *product_set_tag(ProductSet set)
{
    switch(set)
    {
        case ProductSet::IgsFinal:return "igs-fin";
        case ProductSet::WumFinal:return "wum-fin";
        case ProductSet::WumRapid:return "wum-rap";
        case ProductSet::CodFinal:return "cod-fin";
        case ProductSet::EsaFinal:return "esa-fin";
        case ProductSet::IgsGim:return "igs-gim";
        case ProductSet::WumUltra:return "wum-nrt";
        case ProductSet::IgsRapid:return "igs-rap";
        case ProductSet::IgsUltraRapid:return "igs-ult";
        case ProductSet::GfzRapid:return "gfz-rap";
    }
    return "wum-fin";
}


static int doy_of(int y,int mo,int d)
{
    static const int ml[12]={31,28,31,30,31,30,31,31,30,31,30,31};
    const bool leap=((y%4==0)&&((y%100!=0)||(y%400==0)));
    int doy=d;
    for(int m=1;m<mo;m++)doy+=ml[m-1]+((m==2)&&leap);
    return doy;
}

static bool leap_year(int y)
{
    return (y%4==0)&&((y%100!=0)||(y%400==0));
}

//(days from 1970-01-01 to a civil date, and back: H. Hinnant's algorithms)
static long long days_from_civil(int y,int m,int d)
{
    y-=(m<=2);
    const long long era=(y>=0?y:y-399)/400;
    const long long yoe=y-era*400;
    const long long doy=(153*(m+(m>2?-3:9))+2)/5+d-1;
    const long long doe=yoe*365+yoe/4-yoe/100+doy;
    return era*146097+doe-719468;
}

static void civil_from_days(long long z,int &y,int &m,int &d)
{
    z+=719468;
    const long long era=(z>=0?z:z-146096)/146097;
    const long long doe=z-era*146097;
    const long long yoe=(doe-doe/1460+doe/36524-doe/146096)/365;
    const long long doy=doe-(365*yoe+yoe/4-yoe/100);
    const long long mp=(5*doy+2)/153;
    d=(int)(doy-(153*mp+2)/5+1);
    m=(int)(mp<10?mp+3:mp-9);
    y=(int)(yoe+era*400+(m<=2));
}

//(a day's 00:00 UTC in seconds since 1970)
static long long day_start_utc(int year,int doy)
{
    return (days_from_civil(year,1,1)+doy-1)*86400LL;
}

//(the clock the products' publication times are compared with: the
//system's, or a test's)
static long long g_now_utc=0;
void product_set_now(long long utc_seconds){g_now_utc=utc_seconds;}
static long long now_utc()
{
    return g_now_utc?g_now_utc:(long long)std::time(nullptr);
}

//(each daily set's earliest plausible publication and its usual one, from
//the documented and measured latencies: a final no sooner than 7 days after
//the day (IGS's are 12-19 days after their week; usually about 14), Wuhan's
//rapid no sooner than a day after the day's end (measured about 2.8 days:
//day 335 was out 4 Dec 20:16; usually about 3 days after the day), IGS's
//rapid no sooner than 12 h after it (documented 17 h; usually the next day),
//GFZ's rapid the same (measured 15:03-15:28 UTC the day after, days 326 to
//343 on SOPAC: due 16 h after the day's end).
//Sets of runs and the GIM are out the same day: 0)
long long product_earliest_utc(ProductSet set,int year,int doy)
{
    const long long d0=day_start_utc(year,doy);
    switch(set)
    {
    case ProductSet::WumFinal:
    case ProductSet::IgsFinal:
    case ProductSet::CodFinal:
    case ProductSet::EsaFinal:return d0+7*86400LL;
    case ProductSet::WumRapid:return d0+2*86400LL;
    case ProductSet::IgsRapid:
    case ProductSet::GfzRapid:return d0+86400LL+12*3600LL;
    default:return 0;
    }
}

long long product_due_utc(ProductSet set,int year,int doy)
{
    const long long d0=day_start_utc(year,doy);
    switch(set)
    {
    case ProductSet::WumFinal:
    case ProductSet::IgsFinal:
    case ProductSet::CodFinal:
    case ProductSet::EsaFinal:return d0+14*86400LL;
    case ProductSet::WumRapid:return d0+3*86400LL;
    case ProductSet::IgsRapid:return d0+86400LL+17*3600LL;
    case ProductSet::GfzRapid:return d0+86400LL+16*3600LL;
    default:return 0;
    }
}

//(a UTC time's date: "9 Dec UTC" (UTC said: the GUI shows gnss_ppp's
//console as it is, and its own days say UTC, 9 Dec 2026) and "2026-12-09")
static std::string date_words(long long utc)
{
    static const char *mon[12]={"Jan","Feb","Mar","Apr","May","Jun","Jul","Aug","Sep","Oct","Nov","Dec"};
    int y=0,m=0,d=0;
    civil_from_days((utc>=0?utc:utc-86399)/86400,y,m,d);
    char b[24];
    std::snprintf(b,sizeof b,"%d %s UTC",d,mon[(m-1)%12]);
    return b;
}

static std::string date_iso(long long utc)
{
    int y=0,m=0,d=0;
    civil_from_days((utc>=0?utc:utc-86399)/86400,y,m,d);
    char b[24];
    std::snprintf(b,sizeof b,"%04d-%02d-%02d",y,m,d);
    return b;
}

void day_of(int year,int doy,int &gps_week,int &weekday)
{
    int w0=0;
    double s0=0;
    gps_time_from_calendar(year,1,1,0,0,0,w0,s0);
    const long long d0=(long long)w0*7+(long long)std::floor(s0/86400.0);
    const long long d=d0+doy-1;
    gps_week=(int)(d/7);
    weekday=(int)(d%7);
}

void day_from_week(int week,int weekday,int &year,int &doy)
{
    int y=0,mo=0,dd=0,h=0,mi=0;
    double s=0;
    calendar_from_gps_time(week,(double)weekday*86400.0,y,mo,dd,h,mi,s);
    year=y;
    doy=doy_of(y,mo,dd);
}

std::string product_day_dir(const std::string &cache,int year,int doy)
{
    //(the cache's path is any length (a Windows or OneDrive profile's can be
    //long): only the year and day go through a fixed buffer)
    char b[16];
    std::snprintf(b,sizeof b,"%04d/%03d",year,doy);
    const std::string d=cache+"/"+b;
    std::error_code ec;
    std::filesystem::create_directories(d,ec);
    return d;
}

//(the day before a year and day of year)
static void previous_day(int year,int doy,int &py,int &pd)
{
    if(doy>1)
    {
        py=year;
        pd=doy-1;
    }
    else
    {
        py=year-1;
        pd=leap_year(py)?366:365;
    }
}

//(the UTC hour of an ultra-rapid run a day's file is named by. The
//4-argument product_name is the day's own 00:00 run: a 48 h file that
//observes the whole day but is only out the next day. product_fetch falls
//back to the previous day's 12:00 and 06:00 runs and the day-before's
//12:00 run)
static bool ultra_set(ProductSet set)
{
    return set==ProductSet::IgsUltraRapid||set==ProductSet::WumUltra;
}

std::string product_name(ProductSet set,const char *kind,int year,int doy)
{
    return product_name(set,kind,year,doy,0,0);
}

std::string product_name(ProductSet set,const char *kind,int year,int doy,int hour)
{
    return product_name(set,kind,year,doy,hour,0);
}

std::string product_name(ProductSet set,const char *kind,int year,int doy,int hour,int minute)
{
    const char *centre="IGS0OPSFIN";
    const char *tail="";
    const std::string k=kind;
    //(the IGS combination publishes no code biases. CODE's final OSB file
    //refers to the same GPS clock pair as the IGS final clocks (C1W/C2W: its
    //alpha C1W - beta C2W is zero to 0.0002 ns), so its C1C-C1W is the DCB
    //the IGS finals' C1C code wants; on two GeoNet stations it takes 2 mm out of
    //the east)
    if((set==ProductSet::IgsFinal)&&(k=="BIA"))centre="COD0OPSFIN";
    if(set==ProductSet::WumFinal)centre="WUM0MGXFIN";
    else if(set==ProductSet::WumRapid)centre="WUM0MGXRAP";
    else if(set==ProductSet::GfzRapid)centre="GFZ0MGXRAP";
    else if(set==ProductSet::CodFinal)centre="COD0MGXFIN";
    else if(set==ProductSet::EsaFinal)centre="ESA0OPSFIN";
    else if(set==ProductSet::IgsRapid)centre="IGS0OPSRAP";
    else if(set==ProductSet::IgsUltraRapid)
    {
        //(the combined IGS ultra-rapid publishes no clock at all: BKG,
        //SOPAC and Wuhan 404 both the 5M and the 30S name. GRG's
        //ultra-rapid is the one 5-minute clock the mirrors carry, on the
        //same 48 h, 6-hourly runs. Its 5M SP3 is self-consistent if a
        //caller names it)
        centre=(k=="CLK")?"GRG0OPSULT":"IGS0OPSULT";
    }
    else if(set==ProductSet::WumUltra)centre="WUM0MGXNRT";
    if(k=="SP3")
    {
        if(set==ProductSet::IgsFinal||set==ProductSet::IgsRapid)tail="_01D_15M_ORB.SP3";
        else if(set==ProductSet::IgsUltraRapid)tail="_02D_15M_ORB.SP3";
        else if(set==ProductSet::WumUltra)tail="_02D_05M_ORB.SP3";
        else tail="_01D_05M_ORB.SP3";
    }
    else if(k=="CLK")
    {
        if(set==ProductSet::IgsFinal)tail="_01D_30S_CLK.CLK";
        else if(set==ProductSet::IgsRapid)tail="_01D_05M_CLK.CLK";
        else if(set==ProductSet::IgsUltraRapid)tail="_02D_05M_CLK.CLK";
        else if(set==ProductSet::WumUltra)tail="_02D_30S_CLK.CLK";
        else tail="_01D_30S_CLK.CLK";
    }
    else if(k=="BIA")tail="_01D_01D_OSB.BIA";
    else if(k=="ERP")
    {
        //(the IGS final ERP is a weekly file, named by its week's first day;
        //COD's is 12-hourly; the near-real-time sets' are 1 or 2 days)
        if(set==ProductSet::IgsFinal)
        {
            int wk=0,wd=0;
            day_of(year,doy,wk,wd);
            day_from_week(wk,0,year,doy);
            tail="_07D_01D_ERP.ERP";
        }
        else if(set==ProductSet::IgsUltraRapid)tail="_02D_01D_ERP.ERP";
        else if(set==ProductSet::WumUltra)tail="_02D_01D_ERP.ERP";
        else if(set==ProductSet::CodFinal)tail="_01D_12H_ERP.ERP";
        else tail="_01D_01D_ERP.ERP";
    }
    else if(k=="GIM")tail="_01D_02H_GIM.INX";
    if(hour<0||hour>23)hour=0;
    if(minute<0||minute>59)minute=0;
    char b[96];
    std::snprintf(b,sizeof b,"%s_%04d%03d%02d%02d%s",centre,year,doy,hour,minute,tail);
    return b;
}

//(the day a long name is named by: SSSS00CCC_YYYYDDDhhmm_...)
static bool product_name_day(const std::string &name,int &year,int &doy)
{
    const size_t us=name.find('_');
    if(us==std::string::npos||name.size()<us+8)return false;
    for(int i=0;i<7;i++)
    {
        const char c=name[us+1+(size_t)i];
        if(c<'0'||c>'9')return false;
    }
    year=std::atoi(name.substr(us+1,4).c_str());
    doy=std::atoi(name.substr(us+5,3).c_str());
    return year>=1980&&year<=2100&&doy>=1&&doy<=(leap_year(year)?366:365);
}

std::vector<std::string> product_urls(ProductSet set,const std::string &name,int year,int doy)
{
    //(an ultra set's file may belong to the previous day's run and so to the
    //week directory of that day: the name says which)
    int ny=0,nd=0;
    if(product_name_day(name,ny,nd))
    {
        year=ny;
        doy=nd;
    }
    int week=0,wd=0;
    day_of(year,doy,week,wd);
    //(the programme's Sources: the rules for this kind and set, the
    //mirrors first; a rule without '://' is a local path)
    return g_sources.urls(kind_of_name(name),product_set_tag(set),name+".gz",
                          week,year,doy,0);
}

struct ProductRun
{
    int year,doy,hour,minute;
};

//(a run's start as one number, for comparing the newest)
static long long run_key(int year,int doy,int hour,int minute)
{
    return (((long long)year*400+(long long)doy)*24+(long long)hour)*60+minute;
}

//(a run's start in words, e.g. "5 Dec 19:00 UTC": UTC said, as the GUI,
//which shows gnss_ppp's console as it is, says every time (9 Dec 2026))
static std::string run_text(const ProductRun &r)
{
    static const char *mon[12]={"Jan","Feb","Mar","Apr","May","Jun",
                                "Jul","Aug","Sep","Oct","Nov","Dec"};
    static const int mdays[12]={31,28,31,30,31,30,31,31,30,31,30,31};
    int m=0,d=r.doy;
    while(m<11)
    {
        const int dm=mdays[m]+((m==1&&leap_year(r.year))?1:0);
        if(d<=dm)break;
        d-=dm;
        m++;
    }
    char t[32];
    std::snprintf(t,sizeof t,"%d %s %02d:%02d UTC",d,mon[m],r.hour,r.minute);
    return t;
}

//(a 48 h run covers the whole requested day when it starts in
//[D-1 00:00, D 00:00]: any earlier start leaves the day's end beyond its
//span, any later start leaves the day's beginning before it)
static bool run_covers_day(int ry,int rd,int rh,int rmi,int year,int doy)
{
    int y1=0,d1=0;
    previous_day(year,doy,y1,d1);
    const long long k=run_key(ry,rd,rh,rmi);
    return k>=run_key(y1,d1,0,0)&&k<=run_key(year,doy,0,0);
}

//(a WUM0MGXNRT name's start: CENTRE_YYYYDDDhhmm_02D_...)
static bool nrt_name_start(const std::string &name,int &year,int &doy,int &hour,int &minute)
{
    if(name.rfind("WUM0MGXNRT_",0)!=0||name.size()<22)return false;
    for(int i=11;i<22;i++)
    {
        const char c=name[(size_t)i];
        if(c<'0'||c>'9')return false;
    }
    year=std::atoi(name.substr(11,4).c_str());
    doy=std::atoi(name.substr(15,3).c_str());
    hour=std::atoi(name.substr(18,2).c_str());
    minute=std::atoi(name.substr(20,2).c_str());
    return year>=1980&&year<=2100&&doy>=1&&doy<=(leap_year(year)?366:365)&&
           hour>=0&&hour<=23&&minute>=0&&minute<=59;
}

static bool big_regular_file(const std::string &path)
{
    std::error_code ec;
    return std::filesystem::is_regular_file(path,ec)&&!ec&&
           (std::filesystem::file_size(path,ec)>100)&&!ec;
}

static std::string file_name_of(const std::string &path)
{
    const size_t s=path.find_last_of("/\\");
    return (s==std::string::npos)?path:path.substr(s+1);
}

//(a file brought into the cache: FROM (a download's .part.gz, a local
//source, a pre-fetched .gz) unpacked or copied to OUT.part, read whole by
//its own reader, and only then renamed to OUT. Nothing is left under OUT's
//name when it isn't what the name says: why says what's wrong)
static bool admit(const char *kind,const std::string &from,bool gz,const std::string &out,std::string &why)
{
    const std::string part=out+".part";
    std::error_code ec;
    std::filesystem::remove(part,ec);
    if(gz)
    {
        if(!product_gunzip(from,part,why))return false;
    }
    else
    {
        ec.clear();
        std::filesystem::copy_file(from,part,std::filesystem::copy_options::overwrite_existing,ec);
        if(ec)
        {
            why="can't copy "+from+": "+ec.message();
            std::filesystem::remove(part,ec);
            return false;
        }
    }
    if(!product_check_file(kind,part,file_name_of(out),why))
    {
        std::filesystem::remove(part,ec);
        return false;
    }
    ec.clear();
    std::filesystem::rename(part,out,ec);
    if(ec)
    {
        why="can't put "+part+" in place: "+ec.message();
        std::filesystem::remove(part,ec);
        return false;
    }
    return true;
}

//(a cached file is used only once it reads whole: one that doesn't (a
//partial file an older version left under the full name, an HTML page) is
//set aside as NAME.bad and the log says so, plainly; the caller then
//fetches it again)
static bool cached_ok(const char *kind,const std::string &path,
                      const std::function<void(const std::string&)> &log)
{
    if(!big_regular_file(path))return false;
    std::string why;
    if(product_check_file(kind,path,file_name_of(path),why))return true;
    std::string moved,err;
    product_set_aside(path,moved,err);
    if(log)
        log("the cached "+std::string(kind)+" "+file_name_of(path)+" is damaged ("+why+"): "+
            (moved.empty()?err:"set aside as "+file_name_of(moved))+"; it is fetched again");
    return false;
}

//(the kinds a set needs whole: its orbits, its clocks and its ERP. The BIA
//is optional for a run, as it always was)
static const char *const g_whole_kinds[3]={"SP3","CLK","ERP"};

//(the day's three required kinds are all in dir: the set's own names, or
//the run's when an ultra set's run is given)
static bool product_set_complete(ProductSet set,int year,int doy,const std::string &dir,
                                 const ProductRun *run)
{
    for(const char *kind:g_whole_kinds)
    {
        const std::string name=run
            ?product_name(set,kind,run->year,run->doy,run->hour,run->minute)
            :product_name(set,kind,year,doy);
        if(!big_regular_file(dir+"/"+name))return false;
    }
    return true;
}

//(which of the required kinds a WUM NRT file name is: 0 SP3, 1 CLK (the
//30 s one), 2 ERP; -1 another (the 5-minute clock, the OSB, a .gz's
//listing name is the same))
static int nrt_kind_index(const std::string &name)
{
    if(name.size()<=22)return -1;
    for(int k=0;k<3;k++)
    {
        const std::string tail=product_name(ProductSet::WumUltra,g_whole_kinds[k],2026,1).substr(22);
        if(name.compare(22,tail.size(),tail)==0)return k;
    }
    return -1;
}

//(the newest WUM NRT run in the day's directory whose SP3, CLK and ERP are
//all there: the run an earlier process used whole. A newer run's ERP alone
//(the hourly check fetches only the marker) is not such a run)
static bool complete_nrt_run(const std::string &dir,int year,int doy,ProductRun &run)
{
    std::error_code ec;
    bool found=false;
    long long best=0;
    for(std::filesystem::directory_iterator it(dir,ec),end;it!=end&&!ec;it.increment(ec))
    {
        std::error_code fec;
        if(!it->is_regular_file(fec)||fec)continue;
        int y=0,d=0,h=0,mi=0;
        if(!nrt_name_start(it->path().filename().string(),y,d,h,mi))continue;
        if(!run_covers_day(y,d,h,mi,year,doy))continue;
        const long long k=run_key(y,d,h,mi);
        if(found&&k<=best)continue;
        const ProductRun r={y,d,h,mi};
        if(!product_set_complete(ProductSet::WumUltra,year,doy,dir,&r))continue;
        best=k;
        run=r;
        found=true;
    }
    return found;
}

//(the run pinned for a day's files: every kind then comes from the same
//run)
static std::map<std::string,ProductRun> g_wum_nrt_newest;

//(the newest run a listing found per day: one listing serves the day's
//kinds; it is not a pin, the caller decides between it and the cached run)
static std::map<std::string,ProductRun> g_wum_nrt_listed;

//(a newer run chosen over the cached one: the sentence "a newer run (...)
//downloaded" waits until the first of its files has actually arrived)
static std::map<std::string,ProductRun> g_wum_nrt_newer;

//(the run the day's orbits or clocks came from: once one of the two is in
//hand the other comes from that run only, or not at all. A fallback must
//never pair one run's orbits with another run's clocks, whose datum and
//predictions differ)
static std::map<std::string,ProductRun> g_wum_nrt_used;

//(where the last file downloaded came from, its URL or local path: a daily
//set's marker's own folder is listed for the rest of the set. Empty when
//the file was in the cache)
static std::string g_fetched_from;

//(the newest run of the requested day already in the cache, of any kind:
//the files an earlier process fetched are all of one run)
static bool newest_cached_run(int year,int doy,const std::string &dir,ProductRun &run)
{
    std::error_code ec;
    long long best=0;
    bool found=false;
    for(std::filesystem::directory_iterator it(dir,ec),end;it!=end&&!ec;it.increment(ec))
    {
        std::error_code fec;
        if(!it->is_regular_file(fec)||fec)continue;
        const std::string name=it->path().filename().string();
        if(name.rfind("WUM0MGXNRT_",0)!=0)continue;
        int y=0,d=0,h=0,mi=0;
        if(!nrt_name_start(name,y,d,h,mi))continue;
        if(!run_covers_day(y,d,h,mi,year,doy))continue;
        const long long k=run_key(y,d,h,mi);
        if(!found||k>best)
        {
            best=k;
            run={y,d,h,mi};
            found=true;
        }
    }
    return found;
}

//(after a file of the chosen newer run has been downloaded: say so once)
static void nrt_say_downloaded(int year,int doy,const ProductRun &r,
                               const std::function<void(const std::string&)> &log)
{
    const std::string key=std::to_string(year)+"/"+std::to_string(doy);
    const auto it=g_wum_nrt_newer.find(key);
    if(it==g_wum_nrt_newer.end())return;
    if(run_key(it->second.year,it->second.doy,it->second.hour,it->second.minute)!=
       run_key(r.year,r.doy,r.hour,r.minute))return;
    if(log)log("a newer near-real-time run ("+run_text(r)+") downloaded");
    g_wum_nrt_newer.erase(it);
}

//(pin a WUM NRT run for the day, once any of its files is chosen: every
//kind then comes from the same run. Without the pin a listing that fails
//for one kind (the FTP times out) falls back to an older run while the
//next kind's listing succeeds and picks a newer one, and the orbit and
//clock files then belong to different runs - measured on the Windows
//build, day 340: the SP3 from 06:00 with the clocks from 11:00)
static void wum_nrt_pin(int year,int doy,const ProductRun &run)
{
    const std::string key=std::to_string(year)+"/"+std::to_string(doy);
    g_wum_nrt_newest.emplace(key,run);
}

//(the newest WUM0MGXNRT run that started by the requested day's 00:00: its
//48 h file covers the whole requested day. Lists the week directory of the
//first source that answers, in the user's order (SOPAC's HTTPS first by
//default; the path comes from the sources' rules), and, when that week has
//no such run yet (a Sunday, or today's week before its first file), the
//week before; when the newest whole run it shows isn't the day's own 00:00
//run, the next source too (SOPAC is about two days behind IGN), and the
//newest whole run of them is taken.
//false when no source's listing answered or nothing qualifies: the caller
//then uses the fixed runs. The WUM NRT is hourly and run T is published
//~T+25 h, so at 10:00 on a day the newest covering run is usually the
//previous day's 08:00 or 09:00)
static bool wum_nrt_newest_run(int year,int doy,const std::string &cache,ProductRun &run,
                               const std::function<void(const std::string&)> &log)
{
    const std::string key=std::to_string(year)+"/"+std::to_string(doy);
    const auto seen=g_wum_nrt_newest.find(key);
    if(seen!=g_wum_nrt_newest.end())
    {
        run=seen->second;
        return true;
    }
    const auto listed=g_wum_nrt_listed.find(key);
    if(listed!=g_wum_nrt_listed.end())
    {
        run=listed->second;
        return true;
    }
    int week=0,wd=0;
    day_of(year,doy,week,wd);
    remove_stale_parts(product_day_dir(cache,year,doy)+"/.wum_nrt_listing");
    const std::string tmp=part_name(product_day_dir(cache,year,doy)+"/.wum_nrt_listing","part");
    //(the folder URLs, this week and the week before, source by source. The
    //four kinds' rules name the same folders; their union in rule order is
    //the source order)
    std::vector<std::string> urls,urls_prev;
    for(const char *kind:{"SP3","CLK","ERP","BIA"})
    {
        const Sources &src=product_get_sources();
        const std::vector<std::string> a=src.dirs(kind,product_set_tag(ProductSet::WumUltra),
                                                  week,year,doy,0);
        const std::vector<std::string> b=src.dirs(kind,product_set_tag(ProductSet::WumUltra),
                                                  week-1,year,doy,0);
        for(size_t i=0;i<a.size()&&i<b.size();i++)
        {
            bool dup=false;
            for(const std::string &e:urls)if(e==a[i])dup=true;
            if(!dup)
            {
                urls.push_back(a[i]);
                urls_prev.push_back(b[i]);
            }
        }
    }
    //(the covering runs the listings show, by start, with which of the
    //required kinds each has (bit 0 SP3, 1 CLK, 2 ERP). A run still being
    //uploaded (its ERP there, its clocks not yet) is passed over for the
    //newest whole one, so the run's kinds don't then fall back to other runs)
    std::map<long long,std::pair<ProductRun,int>> listed_runs;
    auto have_whole=[&]()
    {
        for(const auto &e:listed_runs)if(e.second.second==7)return true;
        return false;
    };
    //(the newest run that can cover the day whole is the day's own 00:00
    //run: once a source shows it whole, no other can do better. A source
    //whose newest whole run is older (SOPAC's HTTPS, first, is about two
    //days behind IGN) has the next source listed too, and the newest whole
    //run of the two is taken: never more than two sources that answered
    //with a whole run, so a slow FTP server further down isn't waited for)
    const long long best_possible=run_key(year,doy,0,0);
    auto have_best=[&]()
    {
        const auto b=listed_runs.find(best_possible);
        return (b!=listed_runs.end())&&(b->second.second==7);
    };
    int sources_whole=0;
    for(size_t i=0;i<urls.size()&&!have_best()&&(sources_whole<2);i++)
    {
        //(this source's own runs, merged into the list after its listings)
        std::map<long long,std::pair<ProductRun,int>> mine;
        auto mine_whole=[&]()
        {
            for(const auto &e:mine)if(e.second.second==7)return true;
            return false;
        };
        //(the week before only while no source has shown a whole run: the
        //day's own 00:00 run is always in the day's week)
        for(int back=0;back<2&&((back==0)||(!have_whole()&&!mine_whole()));back++)
        {
            const std::string &url=back?urls_prev[i]:urls[i];
            if(fetch_url(url,tmp,listing_options(),log)!=FetchEnd::Ok)
            {
                //(the fixed runs still work without a listing. This week
                //failed: the next source is tried)
                if(log)log("no "+url+" listing");
                std::remove(tmp.c_str());
                break;
            }
            std::ifstream in(tmp);
            std::string line;
            while(std::getline(in,line))
            {
                const size_t at=line.find("WUM0MGXNRT_");
                if(at==std::string::npos)continue;
                const std::string name=line.substr(at);
                int y=0,d=0,h=0,mi=0;
                if(!nrt_name_start(name,y,d,h,mi))continue;
                if(!run_covers_day(y,d,h,mi,year,doy))continue;
                std::pair<ProductRun,int> &e=mine[run_key(y,d,h,mi)];
                e.first={y,d,h,mi};
                const int kind=nrt_kind_index(name);
                if(kind>=0)e.second|=(1<<kind);
            }
            in.close();
            std::remove(tmp.c_str());
        }
        if(mine_whole())sources_whole++;
        for(const auto &e:mine)
        {
            std::pair<ProductRun,int> &x=listed_runs[e.first];
            x.first=e.second.first;
            x.second|=e.second.second;
        }
    }
    //(the newest whole run; else, when no listing shows one whole (a source
    //laid out differently), the newest run seen at all)
    bool found=false;
    for(auto it=listed_runs.rbegin();it!=listed_runs.rend()&&!found;++it)
        if(it->second.second==7)
        {
            run=it->second.first;
            found=true;
        }
    if(!found&&!listed_runs.empty())
    {
        run=listed_runs.rbegin()->second.first;
        found=true;
    }
    if(found)
    {
        g_wum_nrt_listed[key]=run;
        if(log)log("WUM NRT: the newest run covering the day is "+run_text(run));
    }
    return found;
}

//(the runs product_fetch tries, best first. A day's own 00:00 run observes
//the whole day but a 48 h ultra-rapid file is out only at ~T+25 h (WUM) or
//~T+27-30 h (IGS), so for a recent day it isn't there yet. The previous
//day's 12:00 run is the freshest one whose window still covers the whole
//requested day (it ends at the next day 12:00) and is out ~13:10 (WUM) or
//~18:00 (IGS); the previous day's 06:00 run is out earlier and also covers
//the whole day (to the next day 06:00), for a dawn fetch of the IGS product
//whose 12:00 run can be that late; the day-before's 12:00 run is the last
//one that covers any of the day, to 12:00 on it)
static std::vector<ProductRun> product_runs(ProductSet set,int year,int doy)
{
    std::vector<ProductRun> r;
    r.push_back({year,doy,0,0});
    if(ultra_set(set))
    {
        int y1=0,d1=0;
        previous_day(year,doy,y1,d1);
        r.push_back({y1,d1,12,0});
        r.push_back({y1,d1,6,0});
        int y2=0,d2=0;
        previous_day(y1,d1,y2,d2);
        r.push_back({y2,d2,12,0});
    }
    return r;
}

//(the run of a set the day's directory holds whole (SP3, CLK and ERP): a
//daily set's own day; WUM's NRT, the newest whole run covering the day;
//IGS's ultra-rapid, the first whole one of its fallback runs. The GIM is
//not a set of orbits and clocks)
static bool whole_set_run(ProductSet set,int year,int doy,const std::string &dir,ProductRun &run)
{
    if(set==ProductSet::IgsGim)return false;
    if(set==ProductSet::WumUltra)return complete_nrt_run(dir,year,doy,run);
    if(set==ProductSet::IgsUltraRapid)
    {
        for(const ProductRun &r:product_runs(set,year,doy))
            if(product_set_complete(set,year,doy,dir,&r))
            {
                run=r;
                return true;
            }
        return false;
    }
    run={year,doy,0,0};
    return product_set_complete(set,year,doy,dir,nullptr);
}

//(a WUM NRT file of a kind already in the requested day's directory: the
//whole run's (the newest one whose SP3, CLK and ERP are all there), so the
//kinds of a cache-only run never mix runs; else the newest run of that kind
//whose start is by the day's 00:00. That way a cached newer run is found
//without listing the directory again)
static bool wum_nrt_cached(const std::string &dir,const char *kind,int year,int doy,std::string &path)
{
    {
        ProductRun whole;
        if(complete_nrt_run(dir,year,doy,whole))
        {
            const std::string p=dir+"/"+product_name(ProductSet::WumUltra,kind,whole.year,whole.doy,
                                                     whole.hour,whole.minute);
            if(big_regular_file(p))
            {
                path=p;
                return true;
            }
        }
    }
    const std::string sample=product_name(ProductSet::WumUltra,kind,2026,1);
    if(sample.size()<=22)return false;
    const std::string tail=sample.substr(22);
    bool found=false;
    long long best=0;
    std::error_code ec;
    for(std::filesystem::directory_iterator it(dir,ec),end;it!=end&&!ec;it.increment(ec))
    {
        std::error_code fec;
        if(!it->is_regular_file(fec)||fec)continue;
        const std::string name=it->path().filename().string();
        if(name.rfind("WUM0MGXNRT_",0)!=0||name.size()<=22||name.compare(22,std::string::npos,tail)!=0)continue;
        int y=0,d=0,h=0,mi=0;
        if(!nrt_name_start(name,y,d,h,mi))continue;
        if(!run_covers_day(y,d,h,mi,year,doy))continue;
        const long long k=run_key(y,d,h,mi);
        if(big_regular_file(it->path().string())&&(!found||k>best))
        {
            best=k;
            path=it->path().string();
            found=true;
        }
    }
    return found;
}

//(a day's file already in the cache, under the requested day's directory
//whatever run of it: the day's own, or an earlier 12:00 or 06:00 run. It
//must read whole: a damaged one is set aside (said through log) and the
//next one looked for)
static bool product_cached(ProductSet set,int year,int doy,const char *kind,
                           const std::string &cache,std::string &path,
                           const std::function<void(const std::string&)> &log=nullptr)
{
    const std::string dir=product_day_dir(cache,year,doy);
    for(int tries=0;tries<8;tries++)
    {
        std::string p;
        bool found=(set==ProductSet::WumUltra)&&wum_nrt_cached(dir,kind,year,doy,p);
        if(!found)
            for(const ProductRun &r:product_runs(set,year,doy))
            {
                const std::string plain=dir+"/"+product_name(set,kind,r.year,r.doy,r.hour,r.minute);
                if(big_regular_file(plain))
                {
                    p=plain;
                    found=true;
                    break;
                }
            }
        if(!found)return false;
        if(cached_ok(kind,p,log))
        {
            path=p;
            return true;
        }
    }
    return false;
}

//(a pre-fetched .gz of one of the day's runs in the cache (a kit copied in
//by hand): unpacked in place when it reads whole, else set aside)
static bool product_prefetched(ProductSet set,int year,int doy,const char *kind,
                               const std::string &cache,std::string &path,
                               const std::function<void(const std::string&)> &log)
{
    const std::string dir=product_day_dir(cache,year,doy);
    for(const ProductRun &r:product_runs(set,year,doy))
    {
        const std::string out=dir+"/"+product_name(set,kind,r.year,r.doy,r.hour,r.minute);
        const std::string pre=out+".gz";
        std::error_code ec;
        if(!std::filesystem::is_regular_file(pre,ec)||ec)continue;
        std::string why;
        if(admit(kind,pre,true,out,why))
        {
            path=out;
            return true;
        }
        std::string moved,err;
        product_set_aside(pre,moved,err);
        if(log)
            log("the pre-fetched "+file_name_of(pre)+" is damaged ("+why+"): "+
                (moved.empty()?err:"set aside as "+file_name_of(moved)));
    }
    return false;
}

//(one pass over the fallback runs and each run's sources. NotThere only when
//every source answered that it hasn't the file; Unreachable when at least
//one couldn't be reached and none had it)
static FetchEnd product_fetch_pass(ProductSet set,int year,int doy,const char *kind,
                                const std::string &cache,std::string &path,std::string &err,
                                const std::function<void(const std::string&)> &log,
                                bool *cached=nullptr)
{
    if(cached)*cached=false;
    const std::string dir=product_day_dir(cache,year,doy);
    std::vector<ProductRun> runs;
    if(set==ProductSet::WumUltra)
    {
        //(downloads are allowed here: the sources are listed for the newest
        //covering run before the cache is trusted. A cached run is kept only
        //while no newer one is published; the other way a morning's run
        //served the day forever and its later hours were predicted rather
        //than observed. The listing's first answering source is the user's
        //first (IGN by default))
        //(the run the cache holds whole (its SP3, CLK and ERP all there) is
        //what an earlier process used; a newer run's ERP alone, which the
        //hourly check fetches, doesn't make a run whole)
        const std::string pin_key=std::to_string(year)+"/"+std::to_string(doy);
        ProductRun whole_run={0,0,0,0};
        const bool have_whole=complete_nrt_run(dir,year,doy,whole_run);
        if(g_wum_nrt_newest.find(pin_key)==g_wum_nrt_newest.end())
        {
            ProductRun any_run;
            const bool have_any=newest_cached_run(year,doy,dir,any_run);
            ProductRun listed;
            if(wum_nrt_newest_run(year,doy,cache,listed,log))
            {
                if(have_whole&&
                   (run_key(listed.year,listed.doy,listed.hour,listed.minute)<=
                    run_key(whole_run.year,whole_run.doy,whole_run.hour,whole_run.minute)))
                {
                    wum_nrt_pin(year,doy,whole_run);
                    if(log)log("the newest run ("+run_text(whole_run)+") is already cached");
                }
                else
                {
                    wum_nrt_pin(year,doy,listed);
                    //(the sentence waits for the first of its files to
                    //arrive, so a listing whose files all fail doesn't claim
                    //a download; it replaces the whole run the cache held)
                    if(have_whole)g_wum_nrt_newer[pin_key]=listed;
                }
            }
            else if(have_whole||have_any)
            {
                const ProductRun &r=have_whole?whole_run:any_run;
                wum_nrt_pin(year,doy,r);
                if(log)log("no run listing: using the cached "+run_text(r)+" run");
            }
        }
        ProductRun newest;
        if(wum_nrt_newest_run(year,doy,cache,newest,log))runs.push_back(newest);
        //(when the newer run's file can't be had after all, the whole run the
        //cache holds is next, before the fixed runs: the day's kinds then
        //still come from one run)
        if(have_whole)
        {
            bool dup=false;
            for(const ProductRun &q:runs)
                if(q.year==whole_run.year&&q.doy==whole_run.doy&&q.hour==whole_run.hour&&
                   q.minute==whole_run.minute)dup=true;
            if(!dup)runs.push_back(whole_run);
        }
    }
    for(const ProductRun &r:product_runs(set,year,doy))
    {
        bool dup=false;
        for(const ProductRun &q:runs)
            if(q.year==r.year&&q.doy==r.doy&&q.hour==r.hour&&q.minute==r.minute)dup=true;
        if(!dup)runs.push_back(r);
    }
    //(the orbits or clocks already taken from a run: the other of the two
    //comes from that run alone)
    const std::string day_key=std::to_string(year)+"/"+std::to_string(doy);
    const bool orbit_or_clock=(std::string(kind)=="SP3")||(std::string(kind)=="CLK");
    if((set==ProductSet::WumUltra)&&orbit_or_clock)
    {
        const auto u=g_wum_nrt_used.find(day_key);
        if(u!=g_wum_nrt_used.end())runs={u->second};
    }
    //(a file of run r in hand: the run is pinned, and remembered for the
    //orbits and clocks; a download of the newer run is said once)
    auto took=[&](const ProductRun &r,bool downloaded)
    {
        if(set!=ProductSet::WumUltra)return;
        wum_nrt_pin(year,doy,r);
        if(orbit_or_clock)g_wum_nrt_used.emplace(day_key,r);
        if(downloaded)nrt_say_downloaded(year,doy,r,log);
    };
    std::string tried;
    Unreached down;
    for(const ProductRun &r:runs)
    {
        std::string name=product_name(set,kind,r.year,r.doy,r.hour,r.minute);
        const std::string out=dir+"/"+name;
        if(!tried.empty())tried+=", ";
        tried+=name;
        std::error_code ec;
        //(the cache's copy, when it reads whole; a damaged one is set aside
        //and fetched again)
        if(cached_ok(kind,out,log))
        {
            path=out;
            if(cached)*cached=true;
            took(r,false);
            return FetchEnd::Ok;
        }
        //(a .gz already in the cache (a pre-fetched kit): gunzipped in place
        //when it reads whole)
        {
            const std::string pre=out+".gz";
            if(std::filesystem::is_regular_file(pre,ec)&&!ec)
            {
                std::string why;
                if(admit(kind,pre,true,out,why))
                {
                    path=out;
                    if(cached)*cached=true;
                    took(r,false);
                    return FetchEnd::Ok;
                }
                std::string moved,err;
                product_set_aside(pre,moved,err);
                if(log)
                    log("the pre-fetched "+file_name_of(pre)+" is damaged ("+why+"): "+
                        (moved.empty()?err:"set aside as "+file_name_of(moved)));
            }
        }
        int week=0,wd=0;
        day_of(r.year,r.doy,week,wd);
        for(const std::string &url:product_urls(set,name,r.year,r.doy))
        {
            //(a local source: a path without a URL scheme. The file may be
            //plain or gzipped; either way it is taken only when it reads
            //whole)
            if(url.find("://")==std::string::npos)
            {
                if(!std::filesystem::is_regular_file(url,ec)||ec)continue;
                const bool gz=url.size()>3&&(url.substr(url.size()-3)==".gz");
                std::string why;
                if(admit(kind,url,gz,out,why))
                {
                    path=out;
                    g_fetched_from=url;
                    took(r,true);
                    return FetchEnd::Ok;
                }
                if(log)log("the local source "+url+" isn't a whole "+kind+" file ("+why+"): not taken");
                continue;
            }
            remove_stale_parts(out);
            const std::string gz=part_name(out,"part")+".gz";
            std::string why_not;
            const FetchEnd f=fetch_url(url,gz,options_for(kind),log,&why_not);
            if(f!=FetchEnd::Ok)
            {
                std::remove(gz.c_str());
                if(f==FetchEnd::Local)
                {
                    err=why_not;
                    return f;
                }
                if(f==FetchEnd::Unreachable)down.add(url);
                say_failed(url,f,why_not,log);
                continue;
            }
            //(the download is kept only when it unpacks whole and reads as
            //what its name says: an HTML page served with a 200, a file cut
            //short or still being uploaded, a corrupt one never reach the
            //file's name)
            std::string why;
            const bool ok=admit(kind,gz,true,out,why);
            std::remove(gz.c_str());
            if(ok)
            {
                path=out;
                g_fetched_from=url;
                took(r,true);
                return FetchEnd::Ok;
            }
            if(log)log("the download from "+url+" isn't a whole "+kind+" file ("+why+"): not kept");
        }
    }
    if(!down.hosts.empty())
    {
        err=down.text();
        return FetchEnd::Unreachable;
    }
    err="no source has "+tried;
    return FetchEnd::NotThere;
}

bool product_fetch(ProductSet set,int year,int doy,const char *kind,const std::string &cache,
                   std::string &path,std::string &err,const std::function<void(const std::string&)> &log,
                   bool *cached,FetchEnd *how)
{
    if(how)*how=FetchEnd::Ok;
    //(cached says the file was already in the cache, of whichever run, so
    //nothing was downloaded this time: the tab's step words say which)
    if(cached)*cached=false;
    if(g_cache_only)
    {
        //(the cache's copy when it reads whole, else a pre-fetched .gz of it,
        //unpacked: --cache-only says it gunzips one, and now it does)
        if(product_cached(set,year,doy,kind,cache,path,log)||
           product_prefetched(set,year,doy,kind,cache,path,log))
        {
            if(cached)*cached=true;
            return true;
        }
        err="not in the cache (no downloads wanted)";
        if(how)*how=FetchEnd::NotThere;
        return false;
    }
    //(the other sets use a cached file first, when it reads whole. WUM's
    //NRT does not: it lists the sources for a newer run than the cache holds
    //and takes it when one is out (product_fetch_pass does that, and finds
    //the cached run itself when nothing newer is published or the listing
    //doesn't answer))
    if((set!=ProductSet::WumUltra)&&product_cached(set,year,doy,kind,cache,path,log))
    {
        if(cached)*cached=true;
        return true;
    }
    Rounds rounds;
    for(;;)
    {
        bool pass_cached=false;
        const FetchEnd f=product_fetch_pass(set,year,doy,kind,cache,path,err,log,&pass_cached);
        if(how)*how=f;
        if(f==FetchEnd::Ok)
        {
            if(cached)*cached=pass_cached;
            return true;
        }
        if(f!=FetchEnd::Unreachable)return false;
        if(!rounds.wait(err,log))
        {
            err+=": try again later, or add another source under Sources";
            return false;
        }
    }
}

//(a static file (ATX, GPT3, DEFMODEL, GEOID) from the sources into OUT:
//downloaded or copied to OUT.part, read whole by its own reader (an HTML
//"200" once became igs20.atx and the GPT3 grid, and every later day was
//decimetres out with a console warning only), then renamed into place)
static bool fetch_static_into(const char *kind,const std::string &name,const std::string &out,
                              std::string &err,const std::function<void(const std::string&)> &log)
{
    std::error_code ec;
    std::string damaged;
    Rounds rounds;
    for(;;)
    {
        Unreached down;
        for(const std::string &url:g_sources.urls(kind,"any",name,0,0,0,0))
        {
            if(url.find("://")==std::string::npos)
            {
                if(!std::filesystem::is_regular_file(url,ec)||ec)continue;
                std::string why;
                if(admit(kind,url,false,out,why))return true;
                if(log)log("the local source "+url+" isn't a whole "+kind+" file ("+why+"): not taken");
                damaged=why;
                continue;
            }
            remove_stale_parts(out);
            const std::string dl=part_name(out,"download");
            std::string why;
            const FetchEnd f=fetch_url(url,dl,options_for(kind),log,&why);
            if(f!=FetchEnd::Ok)
            {
                std::remove(dl.c_str());
                if(f==FetchEnd::Local)
                {
                    err=why;
                    return false;
                }
                if(f==FetchEnd::Unreachable)down.add(url);
                say_failed(url,f,why,log);
                continue;
            }
            const bool ok=admit(kind,dl,false,out,why);
            std::remove(dl.c_str());
            if(ok)return true;
            if(log)log("the download from "+url+" isn't a whole "+kind+" file ("+why+"): not kept");
            damaged=why;
        }
        if(down.hosts.empty())
        {
            err=damaged.empty()?"no source had "+name:"no source had a whole "+name+" ("+damaged+")";
            return false;
        }
        err=down.text();
        if(!rounds.wait(err,log))
        {
            err+=": try again later, or add another source under Sources";
            return false;
        }
    }
}

bool product_fetch_static(const char *kind,const std::string &dir,const std::string &name,
                          std::string &path,std::string &err,
                          const std::function<void(const std::string&)> &log)
{
    std::error_code ec;
    std::filesystem::create_directories(dir,ec);
    const std::string out=dir+"/"+name;
    if(big_regular_file(out))
    {
        path=out;
        return true;
    }
    if(g_cache_only)
    {
        err=name+" not in the cache (no downloads wanted)";
        return false;
    }
    if(!fetch_static_into(kind,name,out,err,log))return false;
    path=out;
    return true;
}

bool product_static_damaged(const char *kind,const std::string &dir,const std::string &name,
                            const std::string &why,std::string &path,std::string &err,
                            const std::function<void(const std::string&)> &log)
{
    const std::string out=dir+"/"+name;
    std::string moved,serr;
    product_set_aside(out,moved,serr);
    if(log)
        log("the cached "+name+" is damaged ("+why+"): "+
            (moved.empty()?serr:"set aside as "+file_name_of(moved))+"; it is fetched again");
    return product_fetch_static(kind,dir,name,path,err,log);
}

bool product_refresh_static(const char *kind,const std::string &dir,const std::string &name,
                            const std::string &keep_as,std::string &path,std::string &err,
                            const std::function<void(const std::string&)> &log)
{
    if(g_cache_only)
    {
        err="no downloads wanted";
        return false;
    }
    std::error_code ec;
    const std::string fresh_dir=dir+"/new";
    std::filesystem::create_directories(fresh_dir,ec);
    const std::string fresh=fresh_dir+"/"+name;
    std::filesystem::remove(fresh,ec);
    if(!fetch_static_into(kind,name,fresh,err,log))
    {
        std::filesystem::remove_all(fresh_dir,ec);
        return false;
    }
    const std::string out=dir+"/"+name;
    //(the cached copy kept under its own name, the new one put in its place)
    if(!keep_as.empty()&&std::filesystem::is_regular_file(out,ec))
    {
        const std::string kept=dir+"/"+keep_as;
        std::filesystem::remove(kept,ec);
        ec.clear();
        std::filesystem::rename(out,kept,ec);
        if(ec&&log)log("can't keep the old "+name+" as "+keep_as+": "+ec.message());
    }
    ec.clear();
    std::filesystem::rename(fresh,out,ec);
    if(ec)
    {
        err="can't put the new "+name+" in place: "+ec.message();
        std::filesystem::remove_all(fresh_dir,ec);
        return false;
    }
    std::filesystem::remove_all(fresh_dir,ec);
    path=out;
    return true;
}

std::vector<ProductSet> product_tiers(ProductSet preferred)
{
    if(preferred==ProductSet::IgsFinal||preferred==ProductSet::IgsRapid||
       preferred==ProductSet::IgsUltraRapid)
        return {ProductSet::IgsFinal,ProductSet::IgsRapid,ProductSet::IgsUltraRapid};
    //(the automatic choice. CODE's final first: every day of it is out, on its
    //own web server, while Wuhan leaves days out for weeks and is on FTP
    //alone. GFZ's rapid before Wuhan's: as good, a day and a half sooner, and
    //on two web servers)
    if(preferred==ProductSet::WumFinal||preferred==ProductSet::WumRapid||
       preferred==ProductSet::WumUltra)
        return {ProductSet::CodFinal,ProductSet::WumFinal,ProductSet::GfzRapid,ProductSet::WumRapid,ProductSet::WumUltra};
    return {preferred};
}

static const char *set_label(ProductSet set)
{
    switch(set)
    {
    case ProductSet::IgsFinal:return "IGS final";
    case ProductSet::WumFinal:return "WUM final";
    case ProductSet::WumRapid:return "WUM rapid";
    case ProductSet::CodFinal:return "CODE final";
    case ProductSet::EsaFinal:return "ESA final";
    case ProductSet::IgsGim:return "IGS GIM";
    case ProductSet::IgsRapid:return "IGS rapid";
    case ProductSet::IgsUltraRapid:return "IGS ultra-rapid";
    case ProductSet::WumUltra:return "WUM near-real-time";
    case ProductSet::GfzRapid:return "GFZ rapid";
    }
    return "?";
}

//(a tier's word in the upgrade sentence: "rapid now out: downloaded
//(replaces near-real-time)")
static const char *tier_word(ProductSet set)
{
    switch(set)
    {
    case ProductSet::IgsFinal:
    case ProductSet::WumFinal:
    case ProductSet::CodFinal:
    case ProductSet::EsaFinal:return "final";
    case ProductSet::IgsRapid:
    case ProductSet::GfzRapid:
    case ProductSet::WumRapid:return "rapid";
    case ProductSet::WumUltra:return "near-real-time";
    case ProductSet::IgsUltraRapid:return "ultra-rapid";
    case ProductSet::IgsGim:return "GIM";
    }
    return "?";
}

//(a run's YYYYDDDhhmm start back from its text)
static bool run_from_stamp(const std::string &s,ProductRun &run)
{
    if(s.size()!=11)return false;
    for(char c:s)if(c<'0'||c>'9')return false;
    const int y=std::atoi(s.substr(0,4).c_str());
    const int d=std::atoi(s.substr(4,3).c_str());
    const int h=std::atoi(s.substr(7,2).c_str());
    const int mi=std::atoi(s.substr(9,2).c_str());
    if(!(y>=1980&&y<=2100&&d>=1&&d<=(leap_year(y)?366:365)&&h>=0&&h<=23&&mi>=0&&mi<=59))
        return false;
    run={y,d,h,mi};
    return true;
}

std::string product_run_stamp(const std::string &path)
{
    std::string name=path;
    const size_t slash=name.find_last_of("/\\");
    if(slash!=std::string::npos)name=name.substr(slash+1);
    const size_t us=name.find('_');
    if(us==std::string::npos||name.size()<us+12)return std::string();
    for(int i=1;i<=11;i++)
    {
        const char c=name[us+(size_t)i];
        if(c<'0'||c>'9')return std::string();
    }
    return name.substr(us+1,11);
}

//(how much of a daily set its sources' folders show besides its marker)
enum class Whole {Complete,Incomplete,Unknown};

//(a daily set whose own centre publishes its code biases beside its orbits
//and clocks, in the same folders: Wuhan's rapid and final, CODE's final,
//GFZ's rapid.
//The IGS finals' biases are CODE's, from other folders; the IGS rapid and
//ESA publish none)
static bool set_has_own_biases(ProductSet t)
{
    return (t==ProductSet::WumRapid)||(t==ProductSet::WumFinal)||(t==ProductSet::CodFinal)||
           (t==ProductSet::GfzRapid);
}

//(a kind's plain words: "orbits", "clocks", "code biases")
static const char *kind_words(const std::string &kind)
{
    if(kind=="SP3")return "orbits";
    if(kind=="CLK")return "clocks";
    if(kind=="BIA")return "code biases";
    return "ERP";
}

//(kinds "SP3,CLK,BIA" in words: "orbits, clocks and code biases")
static std::string kinds_words(const std::string &kinds)
{
    std::vector<std::string> k;
    size_t from=0;
    for(;;)
    {
        const size_t comma=kinds.find(',',from);
        const std::string one=kinds.substr(from,(comma==std::string::npos)?std::string::npos:comma-from);
        if(!one.empty())k.push_back(kind_words(one));
        if(comma==std::string::npos)break;
        from=comma+1;
    }
    std::string w;
    for(size_t i=0;i<k.size();i++)
        w+=(i==0?std::string():(i+1==k.size()?std::string(" and "):std::string(", ")))+k[i];
    return w;
}

//(the note a look leaves in the day's cache when a daily set's marker is
//out but not all of the rest of it: DAY/.incomplete_<tag>, "missing=CLK"
//(the kinds, by commas) and "checked=<UTC seconds>". The look without
//downloads (the GUI's between its hourly network looks) answers from it as
//the network look did, so a marker alone never counts as the set; a look
//that finds the set whole, or can't list its folders (the set is then taken
//as whole, as the run takes it), removes it)
static std::string incomplete_note_path(ProductSet t,int year,int doy,const std::string &cache)
{
    return product_day_dir(cache,year,doy)+"/.incomplete_"+product_set_tag(t);
}

static void incomplete_note_write(ProductSet t,int year,int doy,const std::string &cache,
                                  const std::string &missing,long long checked)
{
    const std::string p=incomplete_note_path(t,year,doy,cache);
    std::error_code ec;
    std::filesystem::create_directories(product_day_dir(cache,year,doy),ec);
    remove_stale_parts(p);
    const std::string tmp=part_name(p,"part");
    bool written=false;
    {
        std::ofstream f(tmp,std::ios::binary|std::ios::trunc);
        if(f)
        {
            f<<"missing="<<missing<<"\nchecked="<<checked<<"\n";
            f.flush();
            written=(bool)f;
        }
    }
    if(written)std::filesystem::rename(tmp,p,ec);
    if(!written||ec)std::remove(tmp.c_str());
}

static bool incomplete_note_read(ProductSet t,int year,int doy,const std::string &cache,
                                 std::string &missing,long long &checked)
{
    missing.clear();
    checked=0;
    std::ifstream f(incomplete_note_path(t,year,doy,cache));
    if(!f)return false;
    std::string line;
    while(std::getline(f,line))
    {
        if(!line.empty()&&(line.back()=='\r'))line.pop_back();
        if(line.rfind("missing=",0)==0)missing=line.substr(8);
        else if(line.rfind("checked=",0)==0)checked=std::atoll(line.c_str()+8);
    }
    return !missing.empty();
}

static void incomplete_note_remove(ProductSet t,int year,int doy,const std::string &cache)
{
    std::error_code ec;
    std::filesystem::remove(incomplete_note_path(t,year,doy,cache),ec);
}

void product_note_incomplete(ProductSet set,int year,int doy,const std::string &cache,
                             const std::string &kinds)
{
    if(kinds.empty())return;
    incomplete_note_write(set,year,doy,cache,kinds,now_utc());
}

//(the daily set T's orbits, clocks and, when its own centre publishes them
//(set_has_own_biases) and the sources name a folder for them, its code
//biases: in the cache, or at its sources. A set is published whole, so its
//marker out without the rest means its upload hasn't finished. A web source
//is asked for each file by name (AIUB lists no folders, and a mirror's week
//is a page of hundreds of names); an FTP folder is listed once for all.
//MARKER_FOLDER (where the marker just came from; empty when it was in the
//cache) goes first, then the sources in order, until every kind has been
//seen: a mirror days behind doesn't hide the set another has whole. MISSING
//says which kinds no source had, by commas ("CLK", "SP3,CLK,BIA").
//Unknown when no source answered)
static Whole folder_has_set(ProductSet t,int year,int doy,const std::string &marker_folder,
                            const std::string &cache,std::string &missing,
                            const std::function<void(const std::string&)> &log)
{
    missing.clear();
    const std::string dir=product_day_dir(cache,year,doy);
    int week=0,wd=0;
    day_of(year,doy,week,wd);
    const Sources &src=product_get_sources();
    const std::string tag=product_set_tag(t);
    std::vector<std::string> kinds={"SP3","CLK"};
    if(set_has_own_biases(t)&&!src.dirs("BIA",tag,week,year,doy,0).empty())kinds.push_back("BIA");
    const size_t n=kinds.size();
    std::vector<bool> have(n,false);
    std::vector<std::string> names(n);
    for(size_t k=0;k<n;k++)
    {
        names[k]=product_name(t,kinds[k].c_str(),year,doy);
        have[k]=big_regular_file(dir+"/"+names[k]);
    }
    //(the orbits and clocks in the cache: the set was had whole (a run used
    //it); its biases stay optional for it, as they are for a run)
    if(have[0]&&have[1])return Whole::Complete;
    auto all=[&]()
    {
        for(size_t k=0;k<n;k++)if(!have[k])return false;
        return true;
    };
    //(the folders and the kinds each is a source of (bit k); the marker's
    //own folder first, for every kind)
    std::vector<std::pair<std::string,unsigned>> folders;
    auto add=[&](const std::string &f,unsigned bits)
    {
        if(f.empty())return;
        for(auto &e:folders)
            if(e.first==f)
            {
                e.second|=bits;
                return;
            }
        folders.push_back({f,bits});
    };
    add(marker_folder,(1u<<n)-1u);
    for(size_t k=0;k<n;k++)
        for(const std::string &f:src.dirs(kinds[k],tag,week,year,doy,0))add(f,1u<<k);
    bool listed=false;
    for(const auto &fe:folders)
    {
        if(all())break;
        const std::string &folder=fe.first;
        bool wanted=false;
        for(size_t k=0;k<n;k++)if(!have[k]&&(fe.second&(1u<<k)))wanted=true;
        if(!wanted)continue;
        if(folder.find("://")==std::string::npos)
        {
            //(a local source: its files themselves)
            std::error_code ec;
            for(size_t k=0;k<n;k++)
                if(!have[k]&&(fe.second&(1u<<k)))
                    have[k]=std::filesystem::is_regular_file(folder+names[k],ec)||
                            std::filesystem::is_regular_file(folder+names[k]+".gz",ec);
            listed=true;
            continue;
        }
        remove_stale_parts(dir+"/.set_listing");
        const std::string tmp=part_name(dir+"/.set_listing","part");
        if(folder.rfind("http",0)==0)
        {
            FetchOptions ask;
            ask.head=true;
            ask.max_s=30;
            for(size_t k=0;k<n;k++)
            {
                if(have[k]||!(fe.second&(1u<<k)))continue;
                const FetchEnd f=fetch_url(folder+names[k]+".gz",tmp,ask,log);
                if(f==FetchEnd::Ok)have[k]=true;
                if((f==FetchEnd::Ok)||(f==FetchEnd::NotThere))listed=true;
                else break;
            }
            continue;
        }
        if(fetch_url(folder,tmp,listing_options(),log)!=FetchEnd::Ok)
        {
            if(log)log("no "+folder+" listing");
            std::remove(tmp.c_str());
            continue;
        }
        listed=true;
        {
            std::ifstream in(tmp);
            std::string line;
            while(std::getline(in,line))
                for(size_t k=0;k<n;k++)
                    if(!have[k]&&(fe.second&(1u<<k))&&(line.find(names[k])!=std::string::npos))have[k]=true;
        }
        std::remove(tmp.c_str());
    }
    if(!listed)
    {
        if(log)log(std::string("no ")+set_label(t)+" source answered: the set is taken as whole");
        return Whole::Unknown;
    }
    for(size_t k=0;k<n;k++)
        if(!have[k])missing+=(missing.empty()?std::string():std::string(","))+kinds[k];
    return missing.empty()?Whole::Complete:Whole::Incomplete;
}

bool product_choose_best(int year,int doy,const std::string &cache,ProductSet preferred,
                         const std::vector<ProductSet> &skip,ProductChoice &c,std::string &err,
                         const std::function<void(const std::string&)> &log,bool allow_download)
{
    c=ProductChoice();
    const NoWait step_down_instead;
    const std::vector<ProductSet> tiers=product_tiers(preferred);
    const std::string dir=product_day_dir(cache,year,doy);
    //(the best tier the cache holds whole (its SP3, CLK and ERP), before
    //anything is fetched: a better tier chosen now is an upgrade over it
    //(the day holds this morning's near-real-time set and the rapid set is
    //out this afternoon), and for a set of runs a newer run of it is. A
    //marker alone doesn't count: the hourly check fetches only the markers)
    size_t whole_index=(size_t)-1;
    ProductRun whole_run={0,0,0,0};
    for(size_t i=0;i<tiers.size()&&whole_index==(size_t)-1;i++)
        if(whole_set_run(tiers[i],year,doy,dir,whole_run))whole_index=i;
    std::string last;
    for(size_t i=0;i<tiers.size();i++)
    {
        const ProductSet t=tiers[i];
        //(the marker is the day's small ERP, or the GIM when that's what was
        //asked for; a tier whose marker is there is chosen and the caller
        //then fetches its own kinds)
        const char *marker=(t==ProductSet::IgsGim)?"GIM":"ERP";
        const std::string name=product_name(t,marker,year,doy);
        //(a tier the caller has found it can't have whole (its orbits or
        //clocks failed to arrive): the next one)
        if(std::find(skip.begin(),skip.end(),t)!=skip.end())
        {
            if(log)log(std::string("auto: ")+set_label(t)+" left out (its orbits or clocks couldn't be had)");
            //(what it lacked, as the caller noted it (product_note_incomplete),
            //for the tier step)
            std::string miss;
            long long when=0;
            if(incomplete_note_read(t,year,doy,cache,miss,when))
            {
                c.not_out=product_set_tag(t);
                c.due.clear();
                c.incomplete=true;
                c.missing=miss;
                c.checked=when;
            }
            continue;
        }
        std::string path,terr;
        bool ok=false;
        if(!allow_download)
        {
            //(the cache alone: what the last look with downloads found (an
            //hourly check's), and the tests' proof of the tier order. A tier
            //the cache holds whole; else its marker, unless that look found
            //the rest of its set not out yet (its note): a marker alone is
            //not the set, as it isn't for the run)
            ProductRun r;
            std::string miss;
            long long when=0;
            if((t!=ProductSet::IgsGim)&&!whole_set_run(t,year,doy,dir,r)&&
               incomplete_note_read(t,year,doy,cache,miss,when))
            {
                if(log)
                    log(std::string("auto: ")+set_label(t)+" not complete yet at the last look (its "+
                        kinds_words(miss)+" weren't out)");
                c.not_out=product_set_tag(t);
                c.due.clear();
                c.incomplete=true;
                c.missing=miss;
                c.checked=when;
                last="not complete yet";
                continue;
            }
            ok=product_cached(t,year,doy,marker,cache,path,log);
        }
        else if(g_cache_only)
        {
            //(no downloads wanted (--cache-only): the best tier the cache
            //holds whole, so a marker an hourly check fetched alone doesn't
            //choose a tier whose orbits and clocks aren't there)
            ProductRun r;
            if(t==ProductSet::IgsGim)ok=product_cached(t,year,doy,marker,cache,path,log);
            else if(whole_set_run(t,year,doy,dir,r))
            {
                path=dir+"/"+product_name(t,marker,r.year,r.doy,r.hour,r.minute);
                ok=true;
            }
            else terr="not whole in the cache (no downloads wanted)";
        }
        else
        {
            std::string cached_path;
            const bool marker_cached=product_cached(t,year,doy,marker,cache,cached_path,log);
            //(not out yet: its earliest publication, by its documented
            //latency, is still to come. No server is asked, so none is
            //waited for when busy; what the cache holds is still used)
            if(!marker_cached&&(now_utc()<product_earliest_utc(t,year,doy)))
            {
                const long long due=product_due_utc(t,year,doy);
                if(log)
                    log(std::string("auto: ")+set_label(t)+" not out yet (due about "+date_words(due)+")");
                //(of the better tiers not out yet, the one due first: GFZ's
                //rapid before Wuhan's, which is due later)
                if(c.not_out.empty()||c.incomplete||(date_iso(due)<c.due))
                {
                    c.not_out=product_set_tag(t);
                    c.due=date_iso(due);
                    c.incomplete=false;
                }
                last="not out yet";
                continue;
            }
            g_fetched_from.clear();
            FetchEnd how=FetchEnd::Ok;
            ok=product_fetch(t,year,doy,marker,cache,path,terr,log,nullptr,&how);
            //(can't be told: the next set is taken now, and this one is
            //looked for again within the hour)
            if(!ok&&(how==FetchEnd::Unreachable)&&c.unreachable.empty())
            {
                c.unreachable=product_set_tag(t);
                c.unreachable_why=terr.substr(0,terr.find(':'));
            }
            //(a daily set is out whole or not yet: with its marker in hand,
            //its sources' folders are listed for its orbits, clocks and
            //biases, the folder the marker came from first (folder_has_set).
            //Without them the tier isn't out yet and the next is taken, and
            //the day's note says so to the look without downloads; folders
            //that can't be listed leave it to the run, which steps down if
            //they fail)
            if(ok&&!ultra_set(t)&&(t!=ProductSet::IgsGim))
            {
                std::string folder;
                if(!g_fetched_from.empty())
                    folder=g_fetched_from.substr(0,g_fetched_from.find_last_of("/\\")+1);
                std::string missing;
                if(folder_has_set(t,year,doy,folder,cache,missing,log)==Whole::Incomplete)
                {
                    const long long when=now_utc();
                    if(log)
                        log(std::string("auto: ")+set_label(t)+" not complete yet (its "+kinds_words(missing)+
                            " aren't out): the next tier");
                    incomplete_note_write(t,year,doy,cache,missing,when);
                    //(its marker isn't kept for it: the note is what a look
                    //without downloads goes by)
                    if(!marker_cached)std::remove(path.c_str());
                    c.not_out=product_set_tag(t);
                    c.due.clear();
                    c.incomplete=true;
                    c.missing=missing;
                    c.checked=when;
                    last="not complete yet";
                    continue;
                }
                incomplete_note_remove(t,year,doy,cache);
            }
            //(no marker out at all: an earlier look's note of it is out of date)
            if(!ok&&(t!=ProductSet::IgsGim)&&(how==FetchEnd::NotThere))
                incomplete_note_remove(t,year,doy,cache);
        }
        if(ok)
        {
            c.set=t;
            //(its own file name names the run an ultra set's marker came
            //from, e.g. WUM0MGXNRT_20263391400_02D_01D_ERP.ERP)
            c.run=std::filesystem::path(path).filename().string();
            if(whole_index!=(size_t)-1&&i<whole_index)
            {
                //(two sets of one tier (GFZ's rapid over Wuhan's) by their
                //names: "GFZ rapid now out: downloaded (replaces WUM rapid)")
                const bool same_word=std::string(tier_word(t))==tier_word(tiers[whole_index]);
                if(log)
                    log(std::string(same_word?set_label(t):tier_word(t))+" now out: downloaded (replaces "+
                        (same_word?set_label(tiers[whole_index]):tier_word(tiers[whole_index]))+")");
                c.upgraded=product_set_tag(tiers[whole_index]);
            }
            else if(whole_index==i&&ultra_set(t))
            {
                //(the same tier: a newer run than the whole one cached. The
                //sentence "a newer near-real-time run (...) downloaded" comes
                //when its first file arrives; the tag names the set it
                //replaces, here its own)
                ProductRun r;
                if(run_from_stamp(product_run_stamp(path),r)&&
                   (run_key(r.year,r.doy,r.hour,r.minute)>
                    run_key(whole_run.year,whole_run.doy,whole_run.hour,whole_run.minute)))
                    c.upgraded=product_set_tag(t);
            }
            if(log)
                log(std::string("auto: ")+set_label(t)+" ("+marker+" "+
                    std::filesystem::path(path).filename().string()+")");
            return true;
        }
        last=terr;
        if(log)
            log(std::string("auto: no ")+set_label(t)+" "+marker+" "+name+
                (terr.empty()?" (not cached)":" ("+terr+")"));
    }
    err="no product tier for "+std::to_string(year)+" "+std::to_string(doy);
    if(!c.unreachable_why.empty())err+=": "+c.unreachable_why;
    else if(!last.empty())err+=": "+last;
    return false;
}

bool product_choose(int year,int doy,const std::string &cache,ProductSet preferred,
                    ProductSet &set,std::string &err,const std::function<void(const std::string&)> &log,
                    bool allow_download,std::string *run,std::string *upgraded)
{
    ProductChoice c;
    const bool ok=product_choose_best(year,doy,cache,preferred,std::vector<ProductSet>(),c,err,log,
                                      allow_download);
    if(run)*run=ok?c.run:std::string();
    if(upgraded)*upgraded=ok?c.upgraded:std::string();
    if(ok)set=c.set;
    return ok;
}

//(a stamp's run in words, "5 Dec 14:00 UTC"; the stamp itself when it isn't one)
static std::string stamp_text(const std::string &stamp)
{
    ProductRun r;
    return run_from_stamp(stamp,r)?run_text(r):stamp;
}

int product_remove_superseded(ProductSet set,int year,int doy,const std::string &cache,
                              std::string &err,const std::function<void(const std::string&)> &log,
                              const std::string &run_stamp)
{
    err.clear();
    if(g_keep_superseded)return 0;
    //(what a set supersedes: the lower tiers of its own centre whole, and
    //for a set of runs its own older runs. Other centres' files are never
    //touched: an IGS final (GPS only) doesn't replace Wuhan's multi-GNSS
    //near-real-time set)
    struct Group {const char *prefix,*word;bool older_runs;};
    std::vector<Group> groups;
    switch(set)
    {
    case ProductSet::CodFinal:
    case ProductSet::WumFinal:
        groups={{"WUM0MGXRAP_","rapid",false},{"GFZ0MGXRAP_","rapid",false},
                {"WUM0MGXNRT_","near-real-time",false}};
        break;
    case ProductSet::WumRapid:
    case ProductSet::GfzRapid:
        groups={{"WUM0MGXNRT_","near-real-time",false}};
        break;
    case ProductSet::WumUltra:
        groups={{"WUM0MGXNRT_","near-real-time",true}};
        break;
    case ProductSet::IgsFinal:
        groups={{"IGS0OPSRAP_","rapid",false},{"IGS0OPSULT_","ultra-rapid",false},
                {"GRG0OPSULT_","ultra-rapid",false}};
        break;
    case ProductSet::IgsRapid:
        groups={{"IGS0OPSULT_","ultra-rapid",false},{"GRG0OPSULT_","ultra-rapid",false}};
        break;
    case ProductSet::IgsUltraRapid:
        groups={{"IGS0OPSULT_","ultra-rapid",true},{"GRG0OPSULT_","ultra-rapid",true}};
        break;
    default:
        return 0;
    }
    const std::string dir=product_day_dir(cache,year,doy);

    //(the better set must be whole before anything older goes: its SP3, CLK
    //and ERP all in the day's directory. For a set of runs, the run the
    //caller used (its SP3's start, run_stamp), else the newest whole run)
    std::string keep_stamp;
    if(ultra_set(set))
    {
        ProductRun kept;
        const bool named=run_from_stamp(run_stamp,kept);
        if(named?!product_set_complete(set,year,doy,dir,&kept)
                :!whole_set_run(set,year,doy,dir,kept))
        {
            err=std::string("the ")+tier_word(set)+" run's SP3, CLK and ERP are not all in the cache: nothing removed";
            return 0;
        }
        char b[16];
        std::snprintf(b,sizeof b,"%04d%03d%02d%02d",kept.year,kept.doy,kept.hour,kept.minute);
        keep_stamp=b;
    }
    else if(!product_set_complete(set,year,doy,dir,nullptr))
    {
        err=std::string("the ")+product_set_tag(set)+" set's SP3, CLK and ERP are not all in the cache: nothing removed";
        return 0;
    }
    //(and each of them reads whole, to the end of its span: a partial final
    //orbit file, there under its full name, once had the day's good rapid
    //and near-real-time files deleted)
    {
        ProductRun kr={year,doy,0,0};
        if(ultra_set(set))run_from_stamp(keep_stamp,kr);
        for(const char *kind:g_whole_kinds)
        {
            const std::string name=product_name(set,kind,kr.year,kr.doy,kr.hour,kr.minute);
            std::string why;
            if(!product_check_file(kind,dir+"/"+name,name,why))
            {
                err=std::string("the ")+product_set_tag(set)+" set's "+kind+" "+name+" doesn't read whole ("+why+
                    "): nothing removed";
                return 0;
            }
        }
    }

    //(only regular files in the day's directory (CACHE/YYYY/DDD) whose names
    //start with a group's prefix: never the antenna file or the GPT3 grid
    //(CACHE/antex, CACHE/gpt3) or a result (CACHE/results). Of a set's own
    //runs only the older ones go: the run used stays, and a newer one's
    //marker the hourly check fetched stays too)
    std::map<std::string,int> removed_by_word;
    std::map<std::string,std::vector<std::string>> runs_by_word;
    int total=0;
    for(const Group &g:groups)
    {
        std::vector<std::filesystem::path> doomed;
        std::error_code lec;
        for(std::filesystem::directory_iterator it(dir,lec),end;it!=end&&!lec;it.increment(lec))
        {
            std::error_code fec;
            if(!it->is_regular_file(fec)||fec)continue;
            const std::string name=it->path().filename().string();
            if(name.rfind(g.prefix,0)!=0)continue;
            if(g.older_runs)
            {
                const std::string stamp=product_run_stamp(name);
                if(stamp.empty()||(stamp>=keep_stamp))continue;
                std::vector<std::string> &rs=runs_by_word[g.word];
                const std::string t=stamp_text(stamp);
                if(std::find(rs.begin(),rs.end(),t)==rs.end())rs.push_back(t);
            }
            doomed.push_back(it->path());
        }
        for(const std::filesystem::path &p:doomed)
        {
            std::error_code rec;
            std::filesystem::remove(p,rec);
            if(rec)
            {
                if(!err.empty())err+="; ";
                err+="can't remove "+p.string()+": "+rec.message();
            }
            else
            {
                removed_by_word[g.word]++;
                total++;
            }
        }
    }
    for(const auto &e:removed_by_word)
    {
        std::string line="removed "+std::to_string(e.second)+" superseded "+e.first+" files";
        const auto rs=runs_by_word.find(e.first);
        if(rs!=runs_by_word.end()&&!rs->second.empty())
        {
            std::vector<std::string> v=rs->second;
            std::sort(v.begin(),v.end());
            std::string list;
            for(size_t i=0;i<v.size();i++)list+=(i?", ":"")+v[i];
            line+=" (older runs: "+list+")";
        }
        else line+=std::string(" (replaced by the ")+tier_word(set)+" set)";
        if(log)log(line);
    }
    return total;
}

//(a JSON string field's value from the result file: "key": "value")
static bool json_field(const std::string &j,const std::string &key,std::string &value)
{
    const std::string pat="\""+key+"\"";
    size_t at=j.find(pat);
    if(at==std::string::npos)return false;
    at=j.find(':',at+pat.size());
    if(at==std::string::npos)return false;
    at++;
    while(at<j.size()&&(j[at]==' '||j[at]=='\t'||j[at]=='\r'||j[at]=='\n'))at++;
    if(at>=j.size()||j[at]!='"')return false;
    std::string out;
    for(at++;at<j.size();)
    {
        const char c=j[at++];
        if(c=='"')
        {
            value=out;
            return true;
        }
        if(c=='\\'&&at<j.size())
        {
            const char e=j[at++];
            if(e=='n')out+='\n';
            else if(e=='t')out+='\t';
            else if(e=='r')out+='\r';
            else out+=e;
        }
        else out+=c;
    }
    return false;
}

//(a result made without what it should have had: its "degraded" list isn't
//empty ("degraded": ["no antenna file"]))
static bool result_degraded(const std::string &j)
{
    const std::string pat="\"degraded\"";
    size_t at=j.find(pat);
    if(at==std::string::npos)return false;
    at=j.find(':',at+pat.size());
    if(at==std::string::npos)return false;
    at++;
    while(at<j.size()&&(j[at]==' '||j[at]=='\t'||j[at]=='\r'||j[at]=='\n'))at++;
    if(at>=j.size()||j[at]!='[')return false;
    at++;
    while(at<j.size()&&(j[at]==' '||j[at]=='\t'||j[at]=='\r'||j[at]=='\n'))at++;
    return (at<j.size())&&(j[at]!=']');
}

//(a set tag made safe for one file name component)
static std::string archive_tag(const std::string &s)
{
    std::string o;
    for(char c:s)
    {
        if((c>='a'&&c<='z')||(c>='A'&&c<='Z')||(c>='0'&&c<='9')||c=='-')o+=c;
        else o+='-';
    }
    return o.empty()?std::string("unknown"):o;
}

int product_set_rank(const std::string &tag)
{
    if(tag=="wum-fin"||tag=="igs-fin"||tag=="cod-fin"||tag=="esa-fin")return 3;
    if(tag=="wum-rap"||tag=="igs-rap"||tag=="gfz-rap")return 2;
    if(tag=="wum-nrt"||tag=="igs-ult")return 1;
    return 0;
}

//(a whole file's text; false when it can't be read)
static bool read_text(const std::string &file,std::string &text)
{
    std::ifstream in(file,std::ios::binary);
    if(!in)return false;
    text.assign((std::istreambuf_iterator<char>(in)),std::istreambuf_iterator<char>());
    return true;
}

//(write text to a file whole; false with err when it couldn't be)
static bool write_file(const std::string &file,const std::string &text,std::string &err)
{
    std::ofstream o(file,std::ios::binary|std::ios::trunc);
    if(!o)
    {
        err="can't write "+file;
        return false;
    }
    o.write(text.data(),(std::streamsize)text.size());
    o.close();
    if(!o)
    {
        err="writing "+file+" failed";
        std::remove(file.c_str());
        return false;
    }
    return true;
}

//(a finished part file put in its place, over an older one of that name)
static bool put_in_place(const std::string &part,const std::string &file,std::string &err)
{
    std::error_code ec;
    if(std::filesystem::exists(file,ec))std::filesystem::remove(file,ec);
    ec.clear();
    std::filesystem::rename(part,file,ec);
    if(ec)
    {
        err="can't rename "+part+" to "+file+": "+ec.message();
        std::remove(part.c_str());
        return false;
    }
    return true;
}

//(write text to file through file.part, so a reader never sees half of it)
static bool write_text(const std::string &file,const std::string &text,std::string &err)
{
    const std::string part=file+".part";
    return write_file(part,text,err)&&put_in_place(part,file,err);
}

//(of two sets of one tier, the one the automatic choice takes first: lower
//is better. The day's result then doesn't go back to the other centre's)
static int auto_order(const std::string &tag)
{
    int i=0;
    for(ProductSet t:product_tiers(ProductSet::WumFinal))
    {
        if(tag==product_set_tag(t))return i;
        i++;
    }
    return i;
}

bool product_store_result(const std::string &out_dir,int year,int doy,const std::string &json,
                          const std::string &set_tag,const std::string &run_stamp,
                          std::string &stored,std::string &archived,std::string &err)
{
    stored.clear();
    archived.clear();
    err.clear();
    std::error_code ec;
    std::filesystem::create_directories(out_dir,ec);
    char b[48];
    std::snprintf(b,sizeof b,"RESULT_%04d%03d",year,doy);
    const std::string stem=(std::filesystem::path(out_dir)/b).string();
    const std::string main=stem+".json";
    //(a result's own name beside the day's: by its set and run; a result
    //that doesn't say them is numbered)
    auto archive_name=[&](const std::string &tag,const std::string &stamp)
    {
        if(!tag.empty()&&(stamp.size()==11))return stem+"_"+archive_tag(tag)+"_"+stamp+".json";
        for(int n=1;;n++)
        {
            const std::string c=stem+"_older_"+std::to_string(n)+".json";
            if(!std::filesystem::exists(c,ec))return c;
        }
    };
    //(the day's result now: its set and its orbits' run)
    std::string old_text,old_set,old_sp3,old_run;
    const bool have_old=std::filesystem::is_regular_file(main,ec)&&!ec;
    bool old_parsed=false;
    if(have_old&&read_text(main,old_text))
        old_parsed=json_field(old_text,"set",old_set)&&json_field(old_text,"sp3",old_sp3)&&
                   !(old_run=product_run_stamp(old_sp3)).empty();
    //(the better of the two is the day's: a whole result before a degraded
    //one (made without the antenna file or the GPT3 grid: decimetres), then
    //the higher tier, then the newer run, then the centre the automatic
    //choice prefers; the same set and run is a run
    //again (other settings) and replaces it, unless it is degraded and the
    //day's isn't. A result that can't be read is no better than any)
    bool new_is_best=true;
    if(have_old&&old_parsed)
    {
        const bool nd=result_degraded(json),od=result_degraded(old_text);
        const int rn=product_set_rank(set_tag),ro=product_set_rank(old_set);
        if(nd!=od)new_is_best=od;
        else if(rn<ro)new_is_best=false;
        else if((rn==ro)&&(run_stamp<old_run))new_is_best=false;
        else if((rn==ro)&&(run_stamp==old_run)&&(auto_order(old_set)<auto_order(set_tag)))new_is_best=false;
    }
    if(!new_is_best)
    {
        //(this one is kept beside the day's better result; one of the same
        //set and run is replaced)
        const std::string mine=archive_name(set_tag,run_stamp);
        if(!write_text(mine,json,err))return false;
        stored=mine;
        return true;
    }
    //(the new one written whole first, and the earlier one copied (not
    //moved) to its own name, so a failure at any step leaves the day's
    //result as it was: a rename refused on Windows (the GUI reading the
    //file) once lost the day's RESULT, the earlier one already moved away)
    const std::string part=main+".part";
    if(!write_file(part,json,err))return false;
    std::string theirs;
    if(have_old&&!(old_parsed&&(old_set==set_tag)&&(old_run==run_stamp)))
    {
        //(the earlier result is kept under its own set and run; one already
        //kept under that name is the same products' and is replaced)
        theirs=old_parsed?archive_name(old_set,old_run):archive_name(std::string(),std::string());
        ec.clear();
        std::filesystem::copy_file(main,theirs,std::filesystem::copy_options::overwrite_existing,ec);
        if(ec)
        {
            err="can't keep the earlier result "+main+" as "+theirs+": "+ec.message();
            std::remove(part.c_str());
            return false;
        }
    }
    //(over the day's result in one step where the system allows, else
    //removed first; the day's result is restored when that fails too)
    ec.clear();
    std::filesystem::rename(part,main,ec);
    if(ec)
    {
        std::string perr;
        if(!put_in_place(part,main,perr))
        {
            std::error_code rec;
            if(!theirs.empty()&&!std::filesystem::exists(main,rec))
                std::filesystem::copy_file(theirs,main,std::filesystem::copy_options::overwrite_existing,rec);
            if(!theirs.empty())std::filesystem::remove(theirs,rec);
            err=perr+": the day's result is left as it was";
            return false;
        }
    }
    archived=theirs;
    stored=main;
    return true;
}

std::string product_dcb_name(int year,int doy)
{
    char b[64];
    std::snprintf(b,sizeof b,"CAS0OPSRAP_%04d%03d0000_01D_01D_DCB.BIA",year,doy);
    return b;
}

bool product_cached_dcb(int year,int doy,const std::string &cache,int max_age_days,std::string &path,int &age_days,
                        const std::function<void(const std::string&)> &log)
{
    int y=year,d=doy;
    for(int i=0;i<=max_age_days;i++)
    {
        //(a day's folder in the cache, not made by looking)
        char b[16];
        std::snprintf(b,sizeof b,"/%04d/%03d/",y,d);
        const std::string p=cache+b+product_dcb_name(y,d);
        if(cached_ok("BIA",p,log))
        {
            path=p;
            age_days=i;
            return true;
        }
        int py=0,pd=0;
        previous_day(y,d,py,pd);
        y=py;
        d=pd;
    }
    return false;
}

bool product_fetch_dcb(int year,int doy,const std::string &cache,std::string &path,std::string &err,
                       const std::function<void(const std::string&)> &log,int fresh_days)
{
    int age=0;
    if(product_cached_dcb(year,doy,cache,fresh_days,path,age,log))return true;
    //(an older one than wanted is better than none: the delays change by a
    //tenth of a ns or so in a month)
    auto older=[&]()
    {
        if(!product_cached_dcb(year,doy,cache,kDcbOldestDays,path,age,log))return false;
        if(log)log("CAS DCB: the cached "+file_name_of(path)+", "+std::to_string(age)+" days before the day");
        return true;
    };
    if(g_cache_only)
    {
        if(older())return true;
        err="no CAS DCB file of the day or the "+std::to_string(kDcbOldestDays)+" before it in the cache (no downloads wanted)";
        return false;
    }
    //(the days a file is wanted of, newest first)
    struct Day {int y,d;};
    std::vector<Day> days;
    {
        int y=year,d=doy;
        for(int i=0;i<=std::min(fresh_days,21);i++)
        {
            days.push_back({y,d});
            int py=0,pd=0;
            previous_day(y,d,py,pd);
            y=py;
            d=pd;
        }
    }
    //(the BIAS sources' folders, the year's (two years' across New Year),
    //in the sources' order: each listed until one has a file of the days)
    std::vector<std::string> folders;
    for(const Day &x:days)
    {
        int week=0,wd=0;
        day_of(x.y,x.d,week,wd);
        for(const std::string &f:g_sources.dirs("BIAS","any",week,x.y,x.d,0))
            if(std::find(folders.begin(),folders.end(),f)==folders.end())folders.push_back(f);
    }
    Unreached down;
    for(const std::string &folder:folders)
    {
        const bool local=(folder.find("://")==std::string::npos);
        std::string name;
        if(local)
        {
            std::error_code ec;
            for(const Day &x:days)
            {
                const std::string n=product_dcb_name(x.y,x.d);
                if(name.empty()&&(std::filesystem::is_regular_file(folder+n+".gz",ec)||
                                  std::filesystem::is_regular_file(folder+n,ec)))name=n;
            }
        }
        else
        {
            const std::string ldir=product_day_dir(cache,year,doy);
            remove_stale_parts(ldir+"/.dcb_listing");
            const std::string tmp=part_name(ldir+"/.dcb_listing","part");
            const FetchEnd f=fetch_url(folder,tmp,listing_options(),log);
            if(f!=FetchEnd::Ok)
            {
                if(f==FetchEnd::Unreachable)down.add(folder);
                if(log)log("no "+folder+" listing");
                std::remove(tmp.c_str());
                continue;
            }
            std::string text;
            {
                std::ifstream in(tmp,std::ios::binary);
                text.assign((std::istreambuf_iterator<char>(in)),std::istreambuf_iterator<char>());
            }
            std::remove(tmp.c_str());
            for(const Day &x:days)
            {
                const std::string n=product_dcb_name(x.y,x.d);
                if(name.empty()&&(text.find(n)!=std::string::npos))name=n;
            }
        }
        int ny=0,nd=0;
        if(name.empty()||!product_name_day(name,ny,nd))continue;
        const std::string out=product_day_dir(cache,ny,nd)+"/"+name;
        std::string why;
        if(local)
        {
            std::error_code ec;
            const bool gz=std::filesystem::is_regular_file(folder+name+".gz",ec);
            if(admit("BIA",folder+name+(gz?".gz":""),gz,out,why))
            {
                path=out;
                return true;
            }
        }
        else
        {
            remove_stale_parts(out);
            const std::string gz=part_name(out,"part")+".gz";
            const FetchEnd f=fetch_url(folder+name+".gz",gz,options_for("BIA"),log,&why);
            const bool ok=(f==FetchEnd::Ok)&&admit("BIA",gz,true,out,why);
            std::remove(gz.c_str());
            if(f==FetchEnd::Unreachable)down.add(folder);
            if(ok)
            {
                if(log)log("CAS DCB: "+name+" from "+folder);
                path=out;
                return true;
            }
        }
        if(log)log("no whole "+name+" from "+folder+(why.empty()?std::string():" ("+why+")"));
    }
    if(older())return true;
    err=down.hosts.empty()?std::string("no source had CAS's DCB file of the day or the 21 before it"):down.text();
    return false;
}

bool product_sp3_span(ProductSet set,int year,int doy,const std::string &cache,
                      const std::string &day_sp3,const std::string &tmp_dir,
                      std::string &path,std::vector<std::string> &neighbours,std::string &note,
                      const std::function<void(const std::string&)> &log)
{
    path=day_sp3;
    neighbours.clear();
    note.clear();
    if((set==ProductSet::WumUltra)||(set==ProductSet::IgsUltraRapid))
    {
        note="the 48-hour run spans the day: no merge";
        return false;
    }
    //(the day before and after, by GPS week and weekday so a year's end is
    //crossed like any other day; a busy server is not waited for)
    int week=0,weekday=0;
    day_of(year,doy,week,weekday);
    std::string before,after;
    const NoWait no_wait;
    for(int delta:{-1,+1})
    {
        int w=week,wd=weekday+delta;
        if(wd<0){wd+=7;w--;}
        if(wd>6){wd-=7;w++;}
        int y=0,d=0;
        day_from_week(w,wd,y,d);
        std::string p,err;
        if(product_fetch(set,y,d,"SP3",cache,p,err,log))(delta<0?before:after)=p;
        else if(log)log(std::string(delta<0?"the day before's":"the day after's")+" orbits: "+err);
    }
    std::vector<std::string> files;
    if(!before.empty())files.push_back(before);
    files.push_back(day_sp3);
    if(!after.empty())files.push_back(after);
    if(files.size()==1)
    {
        note="no neighbouring day's orbits: the day's file alone";
        return false;
    }
    const std::string out=tmp_dir+"/"+std::filesystem::path(day_sp3).filename().string()+".merged";
    std::string merr;
    if(!sp3_merge_days(files,out,merr))
    {
        note="the neighbouring days' orbits not merged ("+merr+"): the day's file alone";
        return false;
    }
    path=out;
    if(!before.empty())neighbours.push_back(before);
    if(!after.empty())neighbours.push_back(after);
    note=std::string("merged with the day ")+
         ((!before.empty()&&!after.empty())?"before's and after's":(!before.empty()?"before's":"after's"))+
         " orbits (two-sided interpolation at the day's edges)";
    return true;
}

}
