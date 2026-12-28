//Daily batch float PPP for a RINEX 3 observation file (design "PPP in ITRF"
//5.3): fetch the day's precise products, run the one-day least-squares
//adjustment of ppp.h, and write the validation kit's RESULT_YYYYDDD.json.
//
//  gnss_ppp fetch --from 2026-11-01 --days 7 [--set wum-fin|gfz-rap|igs-fin|cod-fin|...] --cache DIR
//  gnss_ppp run --obs DAY.rnx[.gz] --cache DIR [--set ...] --out DIR
//      [--day YYYY-DDD] [--antenna "TYPE RADOME"] [--arp-height M]
//      [--gpt3 FILE] [--antex FILE] [--erp FILE] [--bia FILE] [--mask DEG]
//      [--l5] [--bds] [--gal] [--systems LIST] [--ar [auto|off]]
//      [--keep-superseded] [--force] [--json]
//  gnss_ppp check --obs DAY.rnx[.gz] --cache DIR [--set ...] [--cache-only]
//  gnss_ppp sources --defaults
//
//A result in New Zealand also has its NZGD2000 position at the day's mean
//epoch and its NZVD2016 height ("datums" in the RESULT), by LINZ's
//deformation model and NZGeoid2016 (datum.h), fetched once into CACHE/datum
//through the sources; outside the model, or without its files, the result
//says why and has no NZGD2000 (--no-datum: none asked for). sources
//--defaults prints the built-in sources list, as sources.conf has it: the
//GUI's Restore defaults, so the two can't drift apart.
//
//A run for a day whose products came from a lower tier removes them once
//the run's own set is complete (--keep-superseded keeps them), and an
//earlier RESULT for the day is kept under its own set and run before the
//new one is written. check prints the best tier out for the day
//("@check set=... run=...") without solving, for the GUI's hourly poll.
//
//The bands: GPS and QZSS on L1+L2 by default, on L1+L5 with --l5, which
//also brings in Galileo on E1+E5a; --gal brings Galileo in on E1+E5a
//beside GPS's L1+L2 (a geodetic receiver's pair of each); --bds adds
//BeiDou-3 (PRNs 19 up) on its own B1I+B2a whatever the other bands are.
//The default run is P1's. --systems is one comma list for the same
//switches: gps, gal, bds and l5|l2 (gps and QZSS are always in; gal with
//l2 is --gal). QZSS is used where the products have its orbits and clocks,
//with its own antenna bands (igs20.atx's J01, J02, J05) and inter-system
//bias; Wuhan's finals and near-real-time files have none (no J satellite in
//the orbits or clocks of the final of 14 November 2026 or the near-real-time
//run of 5 December 14:00), and the IGS finals are GPS's alone, so with them
//its satellites go unused for want of products, not of a model.
//
//--ar (or --ar auto) fixes the ambiguities where the products allow it
//(design "PPP AR"): the set's Bias-SINEX file must carry phase OSBs for a
//system (Wuhan's finals and rapids do for GPS and Galileo, its near-real-
//time files for Galileo). The RESULT then has an "ar" block, and the
//solution is the fixed one when the fixing passes its tests. Off by default.
//
//The solution is the antenna reference point when the receiver antenna is in
//the ANTEX (its PCO and PCV applied); the marker follows by subtracting the
//RINEX header's ANTENNA: DELTA H/E/N. Without an ANTEX the position is the
//antenna's phase centre. The day comes from the IGS long file name, else
//--day. Products go through products.h (curl, no shell; a pre-fetched .gz
//gunzipped in place); a missing ERP is only a warning (no pole tide and no
//UT1-UTC then), a missing antenna or GPT3 file too (no antenna corrections;
//UNB3m and Niell's mapping), and such a RESULT says it is "degraded".
//
//The cache takes nothing that doesn't read whole (product_check.h): each
//download is unpacked and read by its own reader before it gets its name,
//a damaged cached file is set aside as NAME.bad and fetched again, and the
//cache is one gnss_ppp's at a time (its lock: a run waits for another to
//finish, a check answers none). The cached igs20.atx is fetched anew when
//the products' antenna model is newer or they carry satellites it hasn't.
//
//Every RESULT has its inputs' fingerprint (ppp_fingerprint.h): the files it
//read (the observations and any earlier .partN pieces of the day beside
//them, the orbits with the neighbouring days', the clocks, ERP, code
//biases, antenna file, GPT3 grid and LINZ's datum files), each by name, size
//and content hash, this program's source commit (not its build: the same
//commit rebuilt is the same program), and the options that change the
//solution. A run fetches the products first, as always (a newer run on the
//server is noticed so); then, when a result of the day already there has
//the same inputs, it neither reads the day nor solves: it says "nothing has
//changed since the result of ...: kept", prints "@step kind=inputs
//state=ok unchanged=1 path=..." with --progress (the RESULT itself with
//--json) and exits 0. Otherwise it says why it computes ("the observations
//have grown since ...", "a newer run: ..."). --force always computes; a
//RESULT from before 9 Dec 2026 has no fingerprint and is computed again.

#include "antex.h"
#include "bdgim.h"
#include "bias_fetch.h"
#include "build_info.h"
#include "coords.h"
#include "datum.h"
#include "erp.h"
#include "gpt3.h"
#include "gps_time.h"
#include "signal_biases.h"
#include "bias_fetch.h"
#include "ppp.h"
#include "ppp_fingerprint.h"
#include "ppp_guard.h"
#include "product_check.h"
#include "products.h"
#include "sources.h"
#include "rinex_clk.h"
#include "rinex_obs.h"
#include "sp3.h"
#include "sun_moon.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <thread>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <process.h>
#else
#include <unistd.h>
#endif

using namespace gnss;

static void usage()
{
    std::fprintf(stderr,
        "usage: gnss_ppp fetch --from YYYY-MM-DD --days N [--set SET] --cache DIR\n"
        "       gnss_ppp run --obs FILE.rnx[.gz] --cache DIR [--set ...] --out DIR [options]\n"
        "       gnss_ppp check --obs FILE.rnx[.gz] --cache DIR [--set ...] [--sources F]\n"
        "       gnss_ppp sources --defaults\n"
        "\n"
        "Daily batch float PPP: one least-squares adjustment of a day's ionosphere-free\n"
        "RINEX observations on precise orbits and clocks (design \"PPP in ITRF\").\n"
        "\n"
        "fetch:\n"
        "  --from YYYY-MM-DD   the first day (civil calendar, no time zones)\n"
        "  --days N            how many days, from the first (default 1)\n"
        "  --set SET           wum-fin (default), wum-rap, wum-nrt, gfz-rap, igs-fin,\n"
        "                      igs-rap, igs-ult, cod-fin, auto\n"
        "  --cache DIR         where the day's products are kept (DIR/YYYY/DDD)\n"
        "\n"
        "run:\n"
        "  --obs FILE          RINEX 3 observations; a .gz is gunzipped to a temporary file\n"
        "  --cache DIR         the products' cache (fetched here when missing)\n"
        "  --out DIR           RESULT_YYYYDDD.json is written here\n"
        "  --set SET           wum-fin (default), wum-rap, wum-nrt, gfz-rap (GFZ's multi-GNSS\n"
        "                      rapid), igs-fin, igs-rap, igs-ult, cod-fin, or auto: CODE's\n"
        "                      final, else Wuhan's, else GFZ's rapid, else Wuhan's rapid,\n"
        "                      else Wuhan's near-real-time runs\n"
        "  --day YYYY-DDD      the day, when the file name isn't an IGS long name\n"
        "  --antenna \"TYPE RADOME\"  the receiver antenna (default the RINEX header's)\n"
        "  --arp-height M      the antenna reference point's height (default the RINEX delta H)\n"
        "  --antex FILE        default CACHE/antex/igs20.atx (without it: no antenna corrections)\n"
        "  --gpt3 FILE         default CACHE/gpt3/gpt3_1.grd (without it: UNB3m and Niell)\n"
        "  --bia FILE          the centre's code biases (Bias-SINEX); default CACHE/YYYY/DDD as fetched\n"
        "  --erp FILE          default the fetched ERP (without it: no pole tide, no UT1-UTC)\n"
        "  --mask DEG          the elevation mask (default 10)\n"
        "  --l5                L5/E5a as the second band instead of L2: GPS and QZSS\n"
        "                      L1/L5, Galileo E1/E5a (f2 1176.45 MHz)\n"
        "  --bds               add BeiDou-3 (PRNs 19 up) with its own B1I/B2a\n"
        "  --gal               add Galileo on E1/E5a beside GPS's L1/L2 (with --l5 it is in anyway)\n"
        "  --systems LIST      a comma list of gps, gal, bds and l5|l2, e.g.\n"
        "                      gps,gal,bds,l5: the same options as --l5 and --bds\n"
        "                      (gps and QZSS are always in; gal with l2 is --gal)\n"
        "  --ar [auto|off]     fix the ambiguities where the products' phase biases allow it\n"
        "                      (auto, the default); the RESULT's \"ar\" block says fixed, or\n"
        "                      float and why, and a float is exactly the --ar off result\n"
        "  --sigma-block MIN   the 1-sigma from the residuals' own effect on the position,\n"
        "                      summed in blocks of MIN minutes of the day (default 60): a\n"
        "                      day's own estimate, errors correlated over minutes and\n"
        "                      across the satellites in, the products' day-to-day errors\n"
        "                      not (\"sigma_kind\": \"blocks\"); a session of fewer than 8\n"
        "                      blocks, too few to tell alone (one gives nought), has\n"
        "                      the larger of it and the --k-sigma one, east, north and\n"
        "                      up each (\"larger\")\n"
        "  --k-sigma           the sigma before 8 Dec 2026: the formal one times the day's\n"
        "                      residual autocorrelation time k (\"sigma_scale\")\n"
        "  --formal-sigma      the formal sigmas\n"
        "                      (the RESULT keeps all three: sigma_enu is the chosen one,\n"
        "                      sigma_formal_enu and sigma_k_enu beside it; the position\n"
        "                      is the same whichever)\n"
        "  --slip-check        split the float's arcs at post-fit residual steps, as AR's\n"
        "                      float does (--no-slip-check: off, the default)\n"
        "  --keep-superseded   keep the day's lower-tier products (default: they are\n"
        "                      removed once the better set's SP3, CLK and ERP are\n"
        "                      complete; the antenna file and GPT3 grid are never touched)\n"
        "  --no-datum          no NZGD2000 or NZVD2016 (default: a result in New Zealand\n"
        "                      has both, LINZ's deformation model and NZGeoid2016 fetched\n"
        "                      once into CACHE/datum by the sources' DEFMODEL and GEOID)\n"
        "  --predicted-hours H a near-real-time run is observed to its start + 24 h and\n"
        "                      predicted after: its predicted part is used for up to H\n"
        "                      hours past the observed end (default 1; 0: only the\n"
        "                      observed part), later epochs are left out and the RESULT\n"
        "                      says so (\"provisional\"); the phase arcs begin anew at\n"
        "                      the observed end (the predicted clocks step there); under\n"
        "                      0.5 h left, no run\n"
        "  --allow-predicted   a near-real-time run's predicted part with no limit; for testing\n"
        "  --force             compute even when a result of the day already has the same\n"
        "                      inputs (default: the products are fetched as always, then\n"
        "                      if the observations, products, antenna file, GPT3 grid,\n"
        "                      datum files, this program's source commit (not its build)\n"
        "                      and the options are a result's own (its \"fingerprint\"),\n"
        "                      it is kept and the day is not read or solved again)\n"
        "  --json              also print the result JSON to stdout (a kept one's too)\n"
        "\n"
        "check (the best tier out for the day; only the small marker ERP is fetched):\n"
        "  --obs FILE          RINEX 3 observations; the day comes from its IGS long name\n"
        "  --cache DIR         the products' cache\n"
        "  --set SET           auto (default: CODE's final, WUM's final, GFZ's rapid, WUM's\n"
        "                      rapid, WUM's near-real-time) or a\n"
        "                      centre's set: which tiers are tried, best first\n"
        "  --day YYYY-DDD      the day, when the file name isn't an IGS long name\n"
        "  --sources FILE      the sources file (default CACHE/sources.conf)\n"
        "  --cache-only        no downloads: only a cached marker chooses a tier\n"
        "  --progress          print the tier probes as they happen\n"
        "\n"
        "sources:\n"
        "  --defaults          print the built-in sources list, as CACHE/sources.conf\n"
        "                      has it when gnss_ppp first writes it\n");
}

//(a temporary directory removed when the scope ends: the gunzipped observations)
struct TempDir
{
    std::string path;
    ~TempDir()
    {
        if(path.empty())return;
        std::error_code ec;
        std::filesystem::remove_all(path,ec);
    }
};

static long process_id()
{
#ifdef _WIN32
    return (long)_getpid();
#else
    return (long)getpid();
#endif
}

//(the run's temporary folder (the gunzipped observations, the merged
//orbits: 13 to 39 MB), in the cache's own temporary area CACHE/tmp when
//cache_tmp is given and can be made, else the system's)
static bool make_temp_dir(TempDir &tmp,std::string &err,const std::string &cache_tmp=std::string())
{
    std::error_code ec;
    std::filesystem::path base;
    if(!cache_tmp.empty())
    {
        std::filesystem::create_directories(cache_tmp,ec);
        if(!ec&&std::filesystem::is_directory(cache_tmp,ec))base=cache_tmp;
        ec.clear();
    }
    if(base.empty())base=std::filesystem::temp_directory_path(ec);
    if(ec)
    {
        err="no temporary directory: "+ec.message();
        return false;
    }
    for(int n=0;n<100;n++)
    {
        char b[64];
        std::snprintf(b,sizeof b,"gnss_ppp_%ld_%d",process_id(),n);
        const std::filesystem::path p=base/b;
        if(std::filesystem::create_directory(p,ec))
        {
            tmp.path=p.string();
            return true;
        }
        ec.clear();
    }
    err="can't make a temporary directory under "+base.string();
    return false;
}

//(the temporary folders runs that were stopped left in the cache's own
//temporary area (a stopped run never reaches its own clean-up: a kill, the
//GUI's Stop, a logoff): those a few hours old are removed, said. Only
//gnss_ppp_* folders in CACHE/tmp are touched, and only by age, so a run of
//another cache or one still going is never; the cache's lock is held by
//then too)
static void remove_stale_temp(const std::string &cache_tmp)
{
    std::error_code ec;
    if(!std::filesystem::is_directory(cache_tmp,ec))return;
    const auto now=std::filesystem::file_time_type::clock::now();
    int n=0;
    std::uintmax_t bytes=0;
    for(std::filesystem::directory_iterator it(cache_tmp,ec),end;it!=end&&!ec;it.increment(ec))
    {
        const std::string name=it->path().filename().string();
        std::error_code fec;
        if((name.rfind("gnss_ppp_",0)!=0)||!it->is_directory(fec)||fec)continue;
        //(its newest entry's time: a folder still being written is young)
        auto newest=std::filesystem::last_write_time(it->path(),fec);
        if(fec)continue;
        std::uintmax_t size=0;
        for(std::filesystem::recursive_directory_iterator f(it->path(),fec),fend;f!=fend&&!fec;f.increment(fec))
        {
            std::error_code e2;
            const auto t=f->last_write_time(e2);
            if(!e2&&(t>newest))newest=t;
            if(f->is_regular_file(e2)&&!e2)size+=f->file_size(e2);
        }
        if(std::chrono::duration_cast<std::chrono::hours>(now-newest).count()<3)continue;
        std::error_code rec;
        std::filesystem::remove_all(it->path(),rec);
        if(!rec)
        {
            n++;
            bytes+=size;
        }
    }
    if(n>0)
        std::printf("  removed %d temporary %s (%.0f MB) that stopped runs left in %s\n",n,
                    (n==1)?"folder":"folders",(double)bytes/1e6,cache_tmp.c_str());
}

#ifdef _WIN32
//(the curl a run starts dies with it: a run stopped while curl downloaded
//left curl writing for up to ten minutes, holding its partial file so the
//next run couldn't write or remove it. The process puts itself in a job
//that kills what's in it when its last handle, the process's own, closes;
//curl, started after, is in it too. Where a job can't be had (an older
//Windows inside another job) the run goes on as before)
static void kill_children_with_me()
{
    HANDLE job=CreateJobObjectA(nullptr,nullptr);
    if(!job)return;
    JOBOBJECT_EXTENDED_LIMIT_INFORMATION li;
    ZeroMemory(&li,sizeof li);
    li.BasicLimitInformation.LimitFlags=JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
    if(!SetInformationJobObject(job,JobObjectExtendedLimitInformation,&li,sizeof li)||
       !AssignProcessToJobObject(job,GetCurrentProcess()))
    {
        CloseHandle(job);
        return;
    }
    //(the handle stays open for the process's life, on purpose)
}
#endif

static std::string basename_of(const std::string &path)
{
    const size_t at=path.find_last_of("/\\");
    return (at==std::string::npos)?path:path.substr(at+1);
}

static bool ends_with(const std::string &s,const std::string &tail)
{
    return s.size()>=tail.size()&&s.compare(s.size()-tail.size(),tail.size(),tail)==0;
}

static bool is_leap_year(int y)
{
    return (y%4==0)&&((y%100!=0)||(y%400==0));
}

static int days_in_month(int y,int m)
{
    static const int d[12]={31,28,31,30,31,30,31,31,30,31,30,31};
    return d[m-1]+((m==2&&is_leap_year(y))?1:0);
}

static bool valid_ymd(int y,int m,int d)
{
    return y>=1980&&y<=2100&&m>=1&&m<=12&&d>=1&&d<=days_in_month(y,m);
}

static int day_of_year(int y,int m,int d)
{
    int doy=d;
    for(int i=1;i<m;i++)doy+=days_in_month(y,i);
    return doy;
}

static void civil_from_doy(int y,int doy,int &m,int &d)
{
    for(m=1;m<=12;m++)
    {
        const int n=days_in_month(y,m);
        if(doy<=n){d=doy;return;}
        doy-=n;
    }
    m=1;
    d=1;
}

static void next_civil_day(int &y,int &m,int &d)
{
    if(++d>days_in_month(y,m))
    {
        d=1;
        if(++m>12){m=1;++y;}
    }
}

//(YYYY-MM-DD, exactly)
static bool parse_ymd(const std::string &s,int &y,int &m,int &d)
{
    int n=0;
    if(std::sscanf(s.c_str(),"%d-%d-%d%n",&y,&m,&d,&n)!=3||n!=(int)s.size())return false;
    return valid_ymd(y,m,d);
}

//(YYYY-DDD, exactly; --day)
static bool parse_year_doy(const std::string &s,int &y,int &doy)
{
    int n=0;
    if(std::sscanf(s.c_str(),"%d-%d%n",&y,&doy,&n)!=2||n!=(int)s.size())return false;
    return y>=1980&&y<=2100&&doy>=1&&doy<=(is_leap_year(y)?366:365);
}

static bool parse_set(const std::string &s,ProductSet &set)
{
    if(s=="wum-fin"){set=ProductSet::WumFinal;return true;}
    if(s=="igs-fin"){set=ProductSet::IgsFinal;return true;}
    if(s=="cod-fin"){set=ProductSet::CodFinal;return true;}
    //(the near-real-time sets: rapid is a few days behind, the WUM NRT
    //(WUM0MGXNRT) about a day at 5-minute orbits and 30-second clocks)
    if(s=="wum-rap"){set=ProductSet::WumRapid;return true;}
    if(s=="wum-nrt"){set=ProductSet::WumUltra;return true;}
    if(s=="igs-rap"){set=ProductSet::IgsRapid;return true;}
    if(s=="igs-ult"){set=ProductSet::IgsUltraRapid;return true;}
    //(GFZ's multi-GNSS rapid, GFZ0MGXRAP: out the day after the day)
    if(s=="gfz-rap"){set=ProductSet::GfzRapid;return true;}
    if(s=="auto"){set=ProductSet::WumFinal;return true;}   //(run_day chooses)
    return false;
}

//(the day from an IGS long name: SSSS00CCC_R_YYYYDDDhhhh_...rnx[.gz])
static bool day_from_igs_name(const std::string &file,int &year,int &doy)
{
    std::string name=basename_of(file);
    if(ends_with(name,".gz"))name=name.substr(0,name.size()-3);
    if(!ends_with(name,".rnx"))return false;
    std::vector<std::string> tok;
    size_t at=0;
    while(true)
    {
        const size_t e=name.find('_',at);
        tok.push_back(name.substr(at,(e==std::string::npos)?std::string::npos:e-at));
        if(e==std::string::npos)break;
        at=e+1;
    }
    if(tok.size()<3||tok[0].size()!=9||tok[1]!="R"||tok[2].size()<7)return false;
    for(int i=0;i<7;i++)if(tok[2][i]<'0'||tok[2][i]>'9')return false;
    year=std::atoi(tok[2].substr(0,4).c_str());
    doy=std::atoi(tok[2].substr(4,3).c_str());
    return year>=1980&&year<=2100&&doy>=1&&doy<=(is_leap_year(year)?366:365);
}

static bool regular_file(const std::string &path,std::uintmax_t min_size=0)
{
    std::error_code ec;
    if(!std::filesystem::is_regular_file(path,ec)||ec)return false;
    const std::uintmax_t n=std::filesystem::file_size(path,ec);
    return !ec&&n>=min_size;
}

//(a day's product: from the cache if it's there, else product_fetch, which
//downloads it or gunzips a pre-fetched .gz in place. false with err set)
//(the tab's progress: with --progress each step of the day prints a machine
//line "@step kind=... state=... key=value...", beside the human output. The
//tab shows the checklist from these and hides them from the console)
static bool g_progress=false;
static void step(const std::string &line)
{
    if(!g_progress)return;
    std::printf("@step %s\n",line.c_str());
    std::fflush(stdout);
}
static std::string kv(const char *k,const std::string &v)
{
    //(a value is one word of the machine line: '%', blanks and line ends
    //are %-encoded (a Windows profile's path has spaces, and the tab read
    //only up to the first one); the tab decodes them)
    std::string e;
    for(unsigned char c:v)
    {
        if((c=='%')||(c==' ')||(c=='\t')||(c=='\r')||(c=='\n'))
        {
            char b[4];
            std::snprintf(b,sizeof b,"%%%02X",(unsigned)c);
            e+=b;
        }
        else e+=(char)c;
    }
    return std::string(k)+"="+e+" ";
}

static bool get_product(ProductSet set,int year,int doy,const char *kind,
                        const std::string &cache,std::string &path,std::string &err,
                        FetchEnd *how=nullptr)
{
    if(how)*how=FetchEnd::Ok;
    const std::string name=product_name(set,kind,year,doy);
    std::error_code ec;
    const std::string plain=product_day_dir(cache,year,doy)+"/"+name;
    //(a set of runs goes through product_fetch even when the day's 00:00
    //run is cached: the run chosen for the day (its marker's) gives every
    //kind, and the orbits and clocks never come from two runs)
    const bool runs=(set==ProductSet::WumUltra)||(set==ProductSet::IgsUltraRapid);
    //(a cached file is used when it reads whole; a damaged one goes to
    //product_fetch, which sets it aside, says so and fetches it again)
    std::string why;
    if(!runs&&std::filesystem::is_regular_file(plain,ec)&&!ec&&
       std::filesystem::file_size(plain,ec)>100&&!ec&&product_check_file(kind,plain,name,why))
    {
        step(kv("kind",kind)+"state=cached");
        std::printf("  %s: cached %s\n",kind,name.c_str());
        path=plain;
        return true;
    }
    if(runs)
        std::printf("  %s: the chosen run's file\n",kind);
    else if(regular_file(plain+".gz",1))
        std::printf("  %s: gunzip the pre-fetched %s.gz\n",kind,name.c_str());
    else
        std::printf("  %s: fetch %s\n",kind,name.c_str());
    step(kv("kind",kind)+"state=begin");
    const std::function<void(const std::string&)> log=[kind](const std::string &s)
    {
        std::printf("    %s\n",s.c_str());
        const size_t at=s.find("trying again in ");
        if(at!=std::string::npos)
        {
            const int sec=std::atoi(s.c_str()+at+16);
            step(kv("kind",kind)+"state=busy "+kv("retry",std::to_string(sec)));
        }
    };
    bool cached=false;
    if(!product_fetch(set,year,doy,kind,cache,path,err,log,&cached,how))
    {
        step(kv("kind",kind)+"state=missing");
        return false;
    }
    //(a run of the day already in the cache, of an earlier start hour: the
    //step says cached, so the tab's words say so too)
    step(kv("kind",kind)+"state="+(cached?"cached":"ok"));
    std::printf("  %s: %s%s\n",kind,cached?"cached ":"",path.c_str());
    return true;
}

//(the east, north and up unit vectors at a geodetic latitude and longitude)
static void enu_vectors(double lat_deg,double lon_deg,double e[3],double n[3],double u[3])
{
    const double lat=lat_deg*M_PI/180,lon=lon_deg*M_PI/180;
    const double sl=std::sin(lat),cl=std::cos(lat),so=std::sin(lon),co=std::cos(lon);
    e[0]=-so;      e[1]=co;       e[2]=0;
    n[0]=-sl*co;   n[1]=-sl*so;   n[2]=cl;
    u[0]=cl*co;    u[1]=cl*so;    u[2]=sl;
}

//(append printf-formatted text whole, however long: the result's extra
//carries five full paths, and a long Windows or OneDrive cache path made
//it more than a fixed buffer held, cutting the JSON off)
static void addf(std::string &s,const char *fmt,...)
{
    va_list ap;
    va_start(ap,fmt);
    va_list ap2;
    va_copy(ap2,ap);
    const int n=std::vsnprintf(nullptr,0,fmt,ap);
    va_end(ap);
    if(n>0)
    {
        std::string b((size_t)n+1,'\0');
        std::vsnprintf(&b[0],b.size(),fmt,ap2);
        s.append(b.data(),(size_t)n);
    }
    va_end(ap2);
}

static std::string json_string(const std::string &s)
{
    std::string o="\"";
    for(unsigned char c:s)
    {
        if(c=='"'||c=='\\'){o+='\\';o+=(char)c;}
        else if(c=='\n')o+="\\n";
        else if(c=='\r')o+="\\r";
        else if(c=='\t')o+="\\t";
        else if(c<0x20){char b[8];std::snprintf(b,sizeof b,"\\u%04x",(unsigned)c);o+=b;}
        else o+=(char)c;
    }
    o+='"';
    return o;
}

//(the sources this run uses: --sources' file, else CACHE/sources.conf (the
//built-in defaults written there on first use), with every --mirror in
//front; --cache-only forbids downloads. --sources naming the cache's own
//sources.conf, as the GUI passes it, is the cache's file all the same: it
//is brought up to date as when --sources is left out (a retired built-in
//list replaced, the newer kinds' default rules added at its end). Until
//7 Dec it wasn't, so a cache whose file came from before DEFMODEL and
//GEOID never got them through the GUI's runs: no NZGD2000 or NZVD2016. A
//sources file of the user's own elsewhere isn't edited: a note says which
//kinds it has no rule for)
static void set_up_sources(const std::string &cache,const std::string &sources_opt,
                           const std::vector<std::string> &mirrors)
{
    Sources sx;
    std::string err;
    std::error_code ec;
    const bool cache_own=!sources_opt.empty()&&!cache.empty()&&
                         std::filesystem::equivalent(sources_opt,cache+"/sources.conf",ec);
    if(!sources_opt.empty()&&!cache_own)
    {
        if(!sx.read(sources_opt,err))
        {
            std::printf("  warning: %s; the built-in sources are used\n",err.c_str());
            sx=Sources::defaults();
        }
        else
        {
            std::string kinds;
            for(const SourceRule &r:Sources::newer_rules_missing(sx.rules()))
            {
                const std::string k=(r.kind=="BIA")?r.kind+" "+r.set:r.kind;
                if((", "+kinds+", ").find(", "+k+", ")==std::string::npos)kinds+=(kinds.empty()?"":", ")+k;
            }
            //(on stderr: check's stdout is its one machine line; a run's
            //log has both)
            if(!kinds.empty())
                std::fprintf(stderr,"  note: %s has no rule for %s (kinds that came after it was written), and is left as it is: "
                             "add their rules to it (gnss_ppp sources --defaults prints the defaults)\n",
                             sources_opt.c_str(),kinds.c_str());
        }
    }
    else
    {
        Sources::ensure_in_cache(cache,sx,err);
        if(!err.empty())std::printf("  warning: %s\n",err.c_str());
    }
    for(const std::string &m:mirrors)sx.add_mirror(m);
    product_set_sources(sx);
}

// --------------------------------------------- the cache's lock, the checks

//(the cache to one gnss_ppp at a time (the GUI's automatic re-processing
//and a run by hand, or two GUIs, once read a 114 MB clock file the other
//was still writing): wait_s seconds at most for another's to finish, -1 for
//ever. The waiting is said once, and the tab's console shows it)
static bool take_cache_lock(ProductCacheLock &lock,const std::string &cache,int wait_s,std::string &err)
{
    const std::function<void(const std::string&)> log=[](const std::string &m)
    {
        std::printf("  %s\n",m.c_str());
        std::fflush(stdout);
        step("kind=lock state=busy");
    };
    if(lock.lock(cache,wait_s,err,log))return true;
    //(a cache the lock file can't be made in (a read-only archive) is used
    //unlocked, said; only another run holding it stops this one)
    if(err.find("another gnss_ppp")==std::string::npos)
    {
        std::printf("  warning: %s: the cache is used without its lock\n",err.c_str());
        err.clear();
        return true;
    }
    return false;
}

//(a reader's account of what it left out, a line each, at most 20)
static void say_warnings(const char *what,const std::vector<std::string> &w)
{
    for(size_t i=0;(i<w.size())&&(i<20);i++)std::printf("  warning: %s: %s\n",what,w[i].c_str());
    if(w.size()>20)std::printf("  warning: %s: and %zu more\n",what,w.size()-20);
}

//(the GPS week of an antenna model's name, IGS20_2444(.ATX) or
//igs20_2444.atx: 0 when it has none)
static int pcv_week(const std::string &model)
{
    size_t at=std::string::npos;
    for(size_t i=0;i+5<model.size();i++)
        if((model[i]=='_')&&std::isdigit((unsigned char)model[i+1]))at=i+1;
    if(at==std::string::npos)return 0;
    int w=0,n=0;
    while((at<model.size())&&std::isdigit((unsigned char)model[at])&&(n<5)){w=w*10+(model[at]-'0');at++;n++;}
    return (n==4)?w:0;
}

//(the cached igs20.atx as new as the products need: when their clocks were
//made with a newer antenna model (the clock file's SYS / PCVS APPLIED,
//e.g. IGS20_2450) than the cached file's own week (its header's update
//log), or when the orbits carry satellites the file has no entry for at
//the day (a new satellite: the IGS adds them within weeks), the IGS's
//current file is fetched through the ATX sources, once a day at most, and
//the old one kept beside as igs20_WWWW.atx. It was fetched once and never
//again)
static bool antex_freshness(const std::string &cache,const std::string &path,const std::string &products_pcv,
                            const std::vector<std::string> &unknown_sats)
{
    if(product_get_cache_only())return false;
    //(a file fetched or tried within the day is as new as can be had today)
    {
        std::error_code ec;
        const auto age=std::filesystem::file_time_type::clock::now()-std::filesystem::last_write_time(path,ec);
        if(!ec&&(std::chrono::duration_cast<std::chrono::hours>(age).count()<24))return false;
    }
    const int have=AntexReader::file_week(path);
    const int want=pcv_week(products_pcv);
    std::string why;
    if((want>0)&&(want>have))
        why="the products' antenna model "+products_pcv+" is newer than the cached igs20.atx (week "+
            std::to_string(have)+")";
    else if(!unknown_sats.empty())
    {
        std::string list;
        for(size_t i=0;(i<unknown_sats.size())&&(i<8);i++)list+=(i?", ":"")+unknown_sats[i];
        if(unknown_sats.size()>8)list+=" and "+std::to_string(unknown_sats.size()-8)+" more";
        why=list+" aren't in the cached igs20.atx (week "+std::to_string(have)+")";
    }
    if(why.empty())return false;
    std::printf("  %s: fetching the IGS's current igs20.atx\n",why.c_str());
    const std::function<void(const std::string&)> log=[](const std::string &m){std::printf("    %s\n",m.c_str());};
    const std::string keep=(have>0)?"igs20_"+std::to_string(have)+".atx":"igs20_previous.atx";
    std::string fresh,err;
    if(product_refresh_static("ATX",cache+"/antex","igs20.atx",keep,fresh,err,log))
    {
        std::printf("  igs20.atx: now week %d (the old one kept as %s)\n",AntexReader::file_week(fresh),keep.c_str());
        return true;
    }
    std::printf("  warning: igs20.atx couldn't be had anew (%s): the cached one is used\n",err.c_str());
    //(not asked again within the day for the same satellites: the cached
    //copy's time is now)
    std::error_code ec;
    std::filesystem::last_write_time(path,std::filesystem::file_time_type::clock::now(),ec);
    return false;
}

//(the antenna file or the GPT3 grid, read: PATH when it's there and reads
//whole. A cached one (cached: the cache's own, not a --antex/--gpt3 file)
//that doesn't read is set aside as NAME.bad, said, fetched again and read
//again; an HTML "200" cached as igs20.atx and the GPT3 grid once left every
//later day decimetres out with a console warning only. false (path cleared,
//the warning said) when there's none: the run goes on without it, and the
//RESULT says it is degraded)
static bool read_support(AntexReader &a,const std::string &path,std::string &err)
{
    if(!a.read(path,err))return false;
    if(!a.complete())
    {
        err=path+" ends inside an antenna's record: cut short";
        return false;
    }
    //(a file of receiver antennas alone (one made for the user's own
    //antenna, say) would leave every satellite out, as none has its phase
    //centre there: said plainly instead)
    if(a.satellite_entries()==0)
    {
        err=path+" has no satellite antennas, which the products' orbits and clocks need (igs20.atx has both)";
        return false;
    }
    say_warnings("antenna file",a.warnings());
    return true;
}
static bool read_support(Gpt3Model &g,const std::string &path,std::string &err)
{
    return g.load(path,&err);
}
template<class T>
static bool read_support_file(const char *kind,bool cached,const std::string &cache,std::string &path,T &reader)
{
    const bool atx=(std::string(kind)=="ATX");
    const char *without=atx?"no antenna corrections; the position is the antenna's phase centre"
                           :"UNB3m with Niell's mapping for the troposphere";
    std::string err;
    if(!regular_file(path,1))
    {
        std::printf("  warning: no %s %s: %s\n",atx?"antenna file":"GPT3 grid",path.c_str(),without);
        path.clear();
        return false;
    }
    if(read_support(reader,path,err))return true;
    if(cached)
    {
        const std::string dir=cache+(atx?"/antex":"/gpt3");
        const std::string name=atx?"igs20.atx":"gpt3_1.grd";
        const std::function<void(const std::string&)> log=[](const std::string &m){std::printf("    %s\n",m.c_str());};
        std::string again,ferr;
        if(product_static_damaged(kind,dir,name,err,again,ferr,log))
        {
            reader=T();
            path=again;
            if(read_support(reader,path,err))return true;
        }
        else err=ferr;
    }
    std::printf("  warning: %s\n",err.c_str());
    std::printf("  warning: %s\n",without);
    path.clear();
    return false;
}

//(the satellites of the systems a run can use (GPS, QZSS, Galileo,
//BeiDou) in the orbits that the antenna file has no entry for at the day's
//middle, by name)
static std::vector<std::string> satellites_without_antenna(const Sp3Reader &sp3,const AntexReader &antex,
                                                           int year,int doy)
{
    std::vector<std::string> out;
    int wk=0;
    double tow=0;
    gps_time_from_calendar(year,1,1,12,0,0.0,wk,tow);
    const double t=(double)wk*604800.0+tow+(double)(doy-1)*86400.0;
    wk=(int)std::floor(t/604800.0);
    tow=t-(double)wk*604800.0;
    for(const SatId &s:sp3.satellite_ids())
    {
        if((s.system!=System::GPS)&&(s.system!=System::Galileo)&&(s.system!=System::BeiDou))continue;
        if(!antex.satellite(s,wk,tow))out.push_back(s.str());
    }
    return out;
}

//(the antenna bands the day's observations need: each system's pair, by its
//RINEX letters' ANTEX names)
static std::vector<std::string> receiver_bands_needed(const std::vector<PppEpoch> &epochs,double band2)
{
    const bool l5=std::fabs(band2-1176.45e6)<1.0e6;
    bool g=false,j=false,e=false,c=false;
    for(const PppEpoch &ep:epochs)
        for(const PppObs &o:ep.obs)
        {
            if(o.sat.qzss())j=true;
            else if(o.sat.system==System::GPS)g=true;
            else if(o.sat.system==System::Galileo)e=true;
            else if(o.sat.system==System::BeiDou)c=true;
        }
    std::vector<std::string> b;
    if(g){b.push_back("G01");b.push_back(l5?"G05":"G02");}
    if(j){b.push_back("J01");b.push_back(l5?"J05":"J02");}
    if(e){b.push_back("E01");b.push_back("E05");}
    if(c){b.push_back("C02");b.push_back("C05");}
    return b;
}

//(the receiver antenna the run applies, and how: its own entry, else the
//same antenna without a radome (the IGS's rule: "the values for the
//corresponding antenna without a radome (NONE) are used"), each band the
//run's systems need its own calibration or the usual substitute (antex.h's
//receiver_band: 336 of igs20's 512 antennas have no L5, and L1's alone for
//an L1/L5 pair put a station's height 62 mm low, silently), all said. used is
//the type to apply, empty when none can be (a band with no substitute:
//the position is then the phase centre); bands_json the substitutes as
//JSON members, "G05": "G02")
static std::string plan_receiver_antenna(const AntexReader &antex,const std::string &antenna,
                                         const std::vector<std::string> &bands,std::string &bands_json)
{
    bands_json.clear();
    if(antenna.empty()||(antex.size()==0))return antenna;
    std::string used=antenna;
    const AntexEntry *e=antex.receiver(antenna);
    if(!e)
    {
        //(the type's antenna with the radome NONE)
        std::string t=antenna;
        while(!t.empty()&&t.back()==' ')t.pop_back();
        const size_t sp=t.find_last_of(' ');
        const std::string base=(sp==std::string::npos)?t:t.substr(0,sp);
        const std::string bare=base+" NONE";
        if((bare!=t)&&(e=antex.receiver(bare)))
        {
            std::printf("  warning: \"%s\" has no calibration in the antenna file: the same antenna without a radome, \"%s\", is used (the IGS's rule)\n",
                        antenna.c_str(),bare.c_str());
            used=bare;
        }
        else return antenna;   //(not in the file at all: the caller says so)
    }
    std::string subs,missing;
    for(const std::string &b:bands)
    {
        const std::string r=AntexReader::receiver_band(*e,b);
        if(r.empty())
        {
            missing+=(missing.empty()?"":", ")+b;
            continue;
        }
        if(r==b)continue;
        subs+=(subs.empty()?"":", ")+b+" from "+r;
        if(!bands_json.empty())bands_json+=", ";
        bands_json+="\""+b+"\": \""+r+"\"";
    }
    if(!missing.empty())
    {
        std::printf("  warning: the antenna \"%s\" has no calibration for %s and none to stand in for it: no receiver PCO/PCV, the position is its phase centre\n",
                    used.c_str(),missing.c_str());
        bands_json.clear();
        return std::string();
    }
    if(!subs.empty())
        std::printf("  warning: the antenna \"%s\" isn't calibrated on every band the run uses: %s (the usual substitutes; a calibration of those bands would be better)\n",
                    used.c_str(),subs.c_str());
    return used;
}

// ------------------------------------------------------------------ check

//(the best tier out for the day, for the GUI's hourly poll: product_choose
//with downloads allowed (unless --cache-only) fetches nothing but each
//tier's small marker ERP (the near-real-time tier lists the sources for its
//newest run). A busy server isn't waited for: the GUI asks again within the
//hour. --cache-only answers from the markers already in the cache (the GUI's
//look right after it starts, which keeps the network to one look an hour).
//A tier is out as the run judges it: its marker and its whole set in its
//sources' folders, never the marker alone. Quiet: the machine line
//"@check set=<tag> run=<marker file>" on stdout and exit 0; "@check
//state=none" and exit 1 when no tier is out. A better tier partly out adds
//" partial=<tag> missing=<kinds> checked=<UTC ISO>" to either, and one
//whose servers couldn't be reached " unreachable=<tag>". --progress
//adds the tier probes)
static int run_check(int argc,char **argv)
{
    std::string obs,cache,set_name="auto",sources_opt,day_opt;
    std::vector<std::string> mirrors;
    bool cache_only=false;
    for(int i=2;i<argc;i++)
    {
        const std::string a=argv[i];
        auto next=[&]()->std::string
        {
            if(i+1>=argc){usage();std::exit(1);}
            return argv[++i];
        };
        if(a=="--obs")obs=next();
        else if(a=="--cache")cache=next();
        else if(a=="--set")set_name=next();
        else if(a=="--day")day_opt=next();
        else if(a=="--sources")sources_opt=next();
        else if(a=="--mirror")mirrors.push_back(next());
        else if(a=="--cache-only")cache_only=true;
        else if(a=="--progress")g_progress=true;
        else{usage();return 1;}
    }
    if(obs.empty()||cache.empty())
    {
        std::fprintf(stderr,"check: --obs FILE and --cache DIR are needed\n");
        return 1;
    }
    ProductSet set;
    if(!parse_set(set_name,set))
    {
        std::fprintf(stderr,"check: --set is auto, wum-fin, wum-rap, wum-nrt, gfz-rap, igs-fin, igs-rap, igs-ult, cod-fin\n");
        return 1;
    }
    int year=0,doy=0;
    if(!day_opt.empty())
    {
        if(!parse_year_doy(day_opt,year,doy))
        {
            std::fprintf(stderr,"check: --day needs YYYY-DDD\n");
            return 1;
        }
    }
    else if(!day_from_igs_name(obs,year,doy))
    {
        std::fprintf(stderr,"check: can't tell the day from \"%s\": pass --day YYYY-DDD\n",
                     basename_of(obs).c_str());
        return 1;
    }
    set_up_sources(cache,sources_opt,mirrors);
    product_set_cache_only(cache_only);
    product_set_max_wait(0);
    //(the GUI stops a look at 90 s; and the next day's look, another process,
    //doesn't wait for a server this one found dead)
    fetch_set_deadline(75);
    if(!cache_only)fetch_keep_servers(cache+"/.servers_down");
    //(a run using the cache: the check waits a little, then answers none,
    //and the GUI asks again within the hour)
    ProductCacheLock cache_lock;
    {
        std::string lerr;
        if(!cache_lock.lock(cache,10,lerr,nullptr)&&(lerr.find("another gnss_ppp")!=std::string::npos))
        {
            std::printf("@check state=none\n");
            std::fflush(stdout);
            std::fprintf(stderr,"check: %s\n",lerr.c_str());
            return 1;
        }
    }
    std::string cerr;
    const std::function<void(const std::string&)> plog=[](const std::string &m)
    {
        if(g_progress)std::printf("    %s\n",m.c_str());
    };
    ProductChoice choice;
    const bool ok=product_choose_best(year,doy,cache,set,std::vector<ProductSet>(),choice,cerr,plog,
                                      !cache_only);
    //(a better tier partly out (its marker, not yet all of its orbits,
    //clocks and biases): " partial=wum-rap missing=CLK checked=<UTC>", as
    //the run's tier step judges it, so the GUI says it and never "rapid now
    //out" for it. --cache-only answers it from the day's note of the last
    //network look)
    std::string partial;
    if(choice.incomplete&&!choice.not_out.empty())
    {
        partial=" partial="+choice.not_out;
        if(!choice.missing.empty())partial+=" missing="+choice.missing;
        if(choice.checked>0)
        {
            const std::time_t t=(std::time_t)choice.checked;
            std::tm g{};
#ifdef _WIN32
            gmtime_s(&g,&t);
#else
            gmtime_r(&t,&g);
#endif
            char b[32];
            std::strftime(b,sizeof b,"%Y-%m-%dT%H:%M:%SZ",&g);
            partial+=std::string(" checked=")+b;
        }
    }
    if(!choice.unreachable.empty())partial+=" unreachable="+choice.unreachable;
    //(the bias file CODE's and GFZ's sets need, fetched while there's time,
    //so a run seldom depends on its FTP servers)
    if(!cache_only)
    {
        std::string dcb,derr;
        product_fetch_dcb(year,doy,cache,dcb,derr,plog,12);
    }
    if(!ok)
    {
        std::printf("@check state=none%s\n",partial.c_str());
        std::fflush(stdout);
        std::fprintf(stderr,"check: %s\n",cerr.c_str());
        return 1;
    }
    std::printf("@check set=%s run=%s%s\n",product_set_tag(choice.set),choice.run.c_str(),partial.c_str());
    std::fflush(stdout);
    return 0;
}

// ------------------------------------------------------------------ fetch

static int run_fetch(int argc,char **argv)
{
    std::string from,cache,set_name="wum-fin",sources_opt;
    std::vector<std::string> mirrors;
    bool cache_only=false;
    int days=1;
    for(int i=2;i<argc;i++)
    {
        const std::string a=argv[i];
        auto next=[&]()->std::string
        {
            if(i+1>=argc){usage();std::exit(1);}
            return argv[++i];
        };
        if(a=="--from")from=next();
        else if(a=="--days")days=std::atoi(next().c_str());
        else if(a=="--set")set_name=next();
        else if(a=="--cache")cache=next();
        else if(a=="--sources")sources_opt=next();
        else if(a=="--mirror")mirrors.push_back(next());
        else if(a=="--cache-only")cache_only=true;
        else if(a=="--progress")g_progress=true;
        else{usage();return 1;}
    }
    int year=0,month=0,day=0;
    if(!parse_ymd(from,year,month,day))
    {
        std::fprintf(stderr,"fetch: --from needs YYYY-MM-DD\n");
        return 1;
    }
    if(days<1||days>3660)
    {
        std::fprintf(stderr,"fetch: --days is 1 to 3660\n");
        return 1;
    }
    if(cache.empty())
    {
        std::fprintf(stderr,"fetch: --cache DIR is needed\n");
        return 1;
    }
    ProductSet set;
    if(!parse_set(set_name,set))
    {
        std::fprintf(stderr,"fetch: --set is auto, wum-fin, wum-rap, wum-nrt, gfz-rap, igs-fin, igs-rap, igs-ult, cod-fin\n");
        return 1;
    }
    const bool auto_set=(set_name=="auto");
    set_up_sources(cache,sources_opt,mirrors);
    product_set_cache_only(cache_only);
    ProductCacheLock cache_lock;
    {
        std::string lerr;
        if(!take_cache_lock(cache_lock,cache,-1,lerr))
        {
            std::fprintf(stderr,"fetch: %s\n",lerr.c_str());
            return 1;
        }
    }
    const char *kinds[3]={"SP3","CLK","ERP"};
    int failed=0,total=0;
    for(int k=0;k<days;k++)
    {
        const int doy=day_of_year(year,month,day);
        std::printf("%04d-%02d-%02d (%04d %03d)\n",year,month,day,year,doy);
        //(auto: the same tier choice the runs make, one code path)
        if(auto_set)
        {
            ProductSet chosen;
            std::string cerr;
            const std::function<void(const std::string&)> plog=[](const std::string &m){std::printf("    %s\n",m.c_str());};
            if(!product_choose(year,doy,cache,ProductSet::WumFinal,chosen,cerr,plog))
            {
                std::printf("  no product tier: %s\n",cerr.c_str());
                failed+=3;
                total+=3;
                next_civil_day(year,month,day);
                continue;
            }
            set=chosen;
            std::printf("  tier %s\n",product_set_tag(chosen));
        }
        for(const char *kind:kinds)
        {
            std::string path,err;
            total++;
            if(get_product(set,year,doy,kind,cache,path,err))
                std::printf("  %s ok\n",kind);
            else
            {
                std::printf("  %s FAILED: %s\n",kind,err.c_str());
                failed++;
            }
        }
        //(the day's code and phase biases, for the sets that publish them
        //(WUM's and CODE's), and CODE's final codes the IGS finals' run takes
        //(product_name: the IGS combination has none of its own): the run
        //applies the codes', and ambiguity resolution needs the phases'. Not
        //a failure when absent: a run goes on without them)
        if((set==ProductSet::WumFinal)||(set==ProductSet::WumRapid)||(set==ProductSet::WumUltra)||
           (set==ProductSet::CodFinal)||(set==ProductSet::IgsFinal)||(set==ProductSet::GfzRapid))
        {
            std::string path,err;
            if(get_product(set,year,doy,"BIA",cache,path,err))std::printf("  BIA ok\n");
            else std::printf("  BIA not available: %s\n",err.c_str());
            if((set==ProductSet::CodFinal)||(set==ProductSet::GfzRapid))
            {
                std::string dcb,derr;
                if(product_fetch_dcb(year,doy,cache,dcb,derr,nullptr))std::printf("  DCB ok\n");
                else std::printf("  DCB not available: %s\n",derr.c_str());
            }
        }
        next_civil_day(year,month,day);
    }
    std::printf("fetch: %d day(s), %d of %d file(s) failed\n",days,failed,total);
    return failed?1:0;
}

// -------------------------------------------------------------------- run

//(the two static support files the model wants: the IGS antenna file
//(61 MB) and the GPT3 grid (28 MB), fetched once into the cache. Without
//them the satellites' antenna corrections and the VMF3 troposphere are
//left out, which costs decimetres on a short day; a failed download only
//warns)
static void fetch_support_files(const std::string &cache)
{
    const struct {const char *kind,*dir,*name;} files[]=
    {
        {"ATX","antex","igs20.atx"},
        {"GPT3","gpt3","gpt3_1.grd"}
    };
    for(const auto &f:files)
    {
        const std::string dir=cache+"/"+f.dir;
        const std::string id=(std::string(f.kind)=="ATX")?"atx":"gpt3";
        std::printf("  %s: %s\n",f.name,f.kind);
        step(kv("kind",id)+"state=begin");
        std::string path,err;
        const std::function<void(const std::string&)> plog=[id](const std::string &m)
        {
            std::printf("    %s\n",m.c_str());
            const size_t at=m.find("trying again in ");
            if(at!=std::string::npos)
                step(kv("kind",id)+"state=busy "+kv("retry",std::to_string(std::atoi(m.c_str()+at+16))));
        };
        if(!product_fetch_static(f.kind,dir,f.name,path,err,plog))
        {
            std::printf("  warning: %s left out: %s\n",f.name,err.c_str());
            step(kv("kind",id)+"state=missing");
        }
        else step(kv("kind",id)+"state=ok");
    }
}

//(New Zealand's datums for the result: its NZGD2000 position at the day's
//mean epoch and its NZVD2016 height, by LINZ's deformation model and
//NZGeoid2016, fetched once into CACHE/datum through the sources (datum.h).
//The RESULT's "datums" object, and the summary's lines. A result outside
//the model's region (nothing is fetched then), or without its files, says
//why in "note" and has no NZGD2000; the geoid missing leaves the NZVD2016
//height out alone)
static std::string result_datums(const std::string &cache,const double xyz[3],double mjd,bool want,
                                 std::string &summary)
{
    std::string j;
    {
        int y=0,mo=0,d=0,h=0,mi=0;
        double s=0;
        datum_calendar(mjd,y,mo,d,h,mi,s);
        addf(j,"{\"epoch\": \"%04d-%02d-%02dT%02d:%02d:%02dZ\", \"epoch_year\": %.6f",
             y,mo,d,h,mi,(int)std::floor(s),datum_decimal_year(mjd));
    }
    std::string note;
    bool ok=false;
    if(!want)note="not asked for (--no-datum)";
    else
    {
        double lat=0,lon=0,h=0;
        grs80_from_ecef(xyz,lat,lon,h);
        step("kind=datum state=begin");
        const std::function<void(const std::string&)> plog=[](const std::string &m)
        {
            std::printf("    %s\n",m.c_str());
            const size_t at=m.find("trying again in ");
            if(at!=std::string::npos)
                step(kv("kind","datum")+"state=busy "+kv("retry",std::to_string(std::atoi(m.c_str()+at+16))));
        };
        DeformationModel model;
        std::string mpath,err;
        if(!nzgd2000_region(lat,lon))
            note="outside New Zealand's deformation model (158 to 194 E, 25 to 58 S): no NZGD2000 position";
        else if(!datum_load_model(cache,model,mpath,err,plog))
            note="no NZGD2000 position: LINZ's deformation model can't be had ("+err+")";
        else
        {
            GeoidGrid geoid;
            std::string gpath,gerr;
            const bool have_geoid=datum_load_geoid(cache,geoid,gpath,gerr,plog);
            NzDatums nz;
            nz_datums(model,have_geoid?&geoid:nullptr,xyz,mjd,nz);
            if(nz.nzgd2000&&!have_geoid)nz.note="no NZVD2016 height: NZGeoid2016 can't be had ("+gerr+")";
            note=nz.note;
            if(nz.nzgd2000)
            {
                ok=true;
                addf(j,", \"nzgd2000\": {\"lat\": %.10f, \"lon\": %.10f, \"h\": %.4f, "
                       "\"deformation_enu\": [%.4f, %.4f, %.4f]}",
                     nz.llh[0],nz.llh[1],nz.llh[2],nz.enu[0],nz.enu[1],nz.enu[2]);
                const std::string name=model.metadata("model_name").empty()?std::string("NZGD2000 deformation model")
                                                                          :model.metadata("model_name");
                addf(j,", \"model\": {\"name\": %s, \"version\": %s, \"release_date\": %s, \"file\": %s}",
                     json_string(name).c_str(),json_string(model.version()).c_str(),
                     json_string(model.release_date(model.version())).c_str(),
                     json_string(basename_of(mpath)).c_str());
                addf(summary,"NZGD2000 at the day's mean epoch, %s UTC (%.4f), deformation model %s:\n"
                             "  lat %.9f lon %.9f h %.4f m (the model's east %+.4f north %+.4f up %+.4f m)\n",
                     datum_epoch_text(mjd).c_str(),datum_decimal_year(mjd),model.version().c_str(),
                     nz.llh[0],nz.llh[1],nz.llh[2],nz.enu[0],nz.enu[1],nz.enu[2]);
            }
            if(nz.nzvd2016)
            {
                addf(j,", \"nzvd2016\": {\"height\": %.4f, \"geoid_height\": %.4f}",nz.height,nz.undulation);
                addf(j,", \"geoid\": {\"name\": \"NZGeoid2016\", \"grid\": %s, \"file\": %s}",
                     json_string(geoid.name()).c_str(),json_string(basename_of(gpath)).c_str());
                addf(summary,"NZVD2016 height %.4f m (NZGeoid2016 %.4f m above the ellipsoid)\n",
                     nz.height,nz.undulation);
            }
        }
    }
    if(!note.empty())
    {
        addf(j,", \"note\": %s",json_string(note).c_str());
        addf(summary,"%s: %s\n",ok?"NZVD2016":"NZGD2000",note.c_str());
    }
    j+="}";
    //(the tab's row: what it got, or why not)
    if(ok)step(kv("kind","datum")+"state=ok "+kv("note",note.empty()?"NZGD2000 and NZVD2016":"NZGD2000 ("+note+")"));
    else step(kv("kind","datum")+"state=missing "+kv("note",note));
    return j;
}

// ------------------------------------------------------------ fingerprint

//(the day's file's earlier pieces beside it, FILE.part1, FILE.part2...: the
//receiver keeps the day's file under such a name when it starts again
//with other settings (rinex_writer.cpp). gnss_ppp reads FILE alone; the
//pieces are in the fingerprint all the same, so any change among the
//day's files is noticed)
static std::vector<std::string> obs_pieces(const std::string &obs)
{
    std::vector<std::pair<long,std::string>> v;
    const std::filesystem::path p(obs);
    const std::string base=p.filename().string()+".part";
    const std::filesystem::path dir=p.has_parent_path()?p.parent_path():std::filesystem::path(".");
    std::error_code ec;
    for(std::filesystem::directory_iterator it(dir,ec),end;!ec&&(it!=end);it.increment(ec))
    {
        const std::string n=it->path().filename().string();
        if((n.size()<=base.size())||(n.compare(0,base.size(),base)!=0))continue;
        const std::string num=n.substr(base.size());
        if(num.find_first_not_of("0123456789")!=std::string::npos)continue;
        std::error_code e2;
        if(!it->is_regular_file(e2)||e2)continue;
        v.push_back({std::atol(num.c_str()),it->path().string()});
    }
    std::sort(v.begin(),v.end());
    std::vector<std::string> out;
    for(const auto &x:v)out.push_back(x.second);
    return out;
}

static bool read_whole_file(const std::string &path,std::string &text)
{
    text.clear();
    FILE *f=std::fopen(path.c_str(),"rb");
    if(!f)return false;
    char b[65536];
    size_t n=0;
    while((n=std::fread(b,1,sizeof b,f))>0)text.append(b,n);
    std::fclose(f);
    return true;
}

//(a RESULT's solution.xyz; false when it has none)
static bool result_xyz(const std::string &json,double xyz[3])
{
    const size_t s=json.find("\"solution\"");
    if(s==std::string::npos)return false;
    const size_t x=json.find("\"xyz\"",s);
    if(x==std::string::npos)return false;
    const size_t b=json.find('[',x);
    if(b==std::string::npos)return false;
    return std::sscanf(json.c_str()+b+1," %lf , %lf , %lf",&xyz[0],&xyz[1],&xyz[2])==3;
}

//(the day's results in OUT: RESULT_YYYYDDD.json first, then those kept
//beside it, RESULT_YYYYDDD_<set>_<run>.json and _older_N, by name)
static std::vector<std::string> day_result_files(const std::string &out,int year,int doy)
{
    char stem[32];
    std::snprintf(stem,sizeof stem,"RESULT_%04d%03d",year,doy);
    std::vector<std::string> v,others;
    std::error_code ec;
    const std::string main_file=(std::filesystem::path(out)/(std::string(stem)+".json")).string();
    if(std::filesystem::is_regular_file(main_file,ec)&&!ec)v.push_back(main_file);
    const std::string pre=std::string(stem)+"_";
    for(std::filesystem::directory_iterator it(out,ec),end;!ec&&(it!=end);it.increment(ec))
    {
        const std::string n=it->path().filename().string();
        if((n.size()>pre.size()+5)&&(n.compare(0,pre.size(),pre)==0)&&(n.compare(n.size()-5,5,".json")==0))
            others.push_back(it->path().string());
    }
    std::sort(others.begin(),others.end());
    v.insert(v.end(),others.begin(),others.end());
    return v;
}

static int run_day(int argc,char **argv)
{
    std::string obs,cache,out,set_name="wum-fin",day_opt;
    std::string antenna_opt,antex_opt,gpt3_opt,erp_opt,bia_opt,sources_opt;
    std::vector<std::string> mirrors;
    bool cache_only=false;
    double mask=10,arp_height=NAN;
    //(the second band's frequency and BeiDou-3's switch: --l5, --bds and
    //--systems set these; the defaults are P1's L1+L2, no BeiDou)
    double band2=1227.60e6;
    //(ambiguity resolution on by default: "when the products allow it",
    //--ar off for the float alone; the covariance the day's residuals say
    //in hour blocks, --k-sigma for the formal one times k (before 8 Dec
    //2026), --formal-sigma for the formal one; the float's slip check, the
    //unsplit float with --no-slip-check)
    bool bds=false,gal_requested=false,gal_e5a=false,ar=true;
    bool realistic_sigma=true,slip_check=false;
    double sigma_block_min=60.0;
    bool json=false,keep_superseded=false,want_datum=true,allow_predicted=false;
    //(compute even when a result of the day has the same inputs)
    bool force=false;
    double predicted_hours=ppp_nrt_predicted_hours_default;
    for(int i=2;i<argc;i++)
    {
        const std::string a=argv[i];
        auto next=[&]()->std::string
        {
            if(i+1>=argc){usage();std::exit(1);}
            return argv[++i];
        };
        if(a=="--ar")
        {
            //(--ar alone is auto; --ar auto and --ar off say so)
            ar=true;
            if(i+1<argc)
            {
                const std::string v=argv[i+1];
                if(v=="auto"){ar=true;i++;}
                else if(v=="off"){ar=false;i++;}
            }
        }
        else if(a=="--gal")gal_e5a=true;
        else if(a=="--formal-sigma"){realistic_sigma=false;sigma_block_min=0;}
        else if(a=="--k-sigma"){realistic_sigma=true;sigma_block_min=0;}
        else if(a=="--realistic-sigma"){realistic_sigma=true;if(!(sigma_block_min>0))sigma_block_min=60.0;}
        else if(a=="--sigma-block")
        {
            const std::string v=next();
            int n=0;
            double m=NAN;
            if((std::sscanf(v.c_str(),"%lf%n",&m,&n)!=1)||(n!=(int)v.size())||!(m>=1.0)||!(m<=1440.0))
            {
                std::fprintf(stderr,"run: --sigma-block needs minutes, 1 to 1440\n");
                return 1;
            }
            sigma_block_min=m;
            realistic_sigma=true;
        }
        else if(a=="--slip-check")slip_check=true;
        else if(a=="--no-slip-check")slip_check=false;
        else if(a=="--obs")obs=next();
        else if(a=="--cache")cache=next();
        else if(a=="--out")out=next();
        else if(a=="--set")set_name=next();
        else if(a=="--day")day_opt=next();
        else if(a=="--antenna")antenna_opt=next();
        else if(a=="--arp-height")
        {
            const std::string v=next();
            int n=0;
            if(std::sscanf(v.c_str(),"%lf%n",&arp_height,&n)!=1||n!=(int)v.size())
            {
                std::fprintf(stderr,"run: --arp-height needs a number of metres\n");
                return 1;
            }
        }
        else if(a=="--antex")antex_opt=next();
        else if(a=="--gpt3")gpt3_opt=next();
        else if(a=="--bia")bia_opt=next();
        else if(a=="--erp")erp_opt=next();
        else if(a=="--sources")sources_opt=next();
        else if(a=="--mirror")mirrors.push_back(next());
        else if(a=="--cache-only")cache_only=true;
        else if(a=="--keep-superseded")keep_superseded=true;
        else if(a=="--no-datum")want_datum=false;
        else if(a=="--progress")g_progress=true;
        else if(a=="--mask")mask=std::atof(next().c_str());
        else if(a=="--l5")band2=1176.45e6;
        else if(a=="--bds")bds=true;
        else if(a=="--systems")
        {
            //(one list for the switches above; the last mention of a band
            //wins, so a later l2 or l5 overrides an earlier one)
            const std::string list=next();
            size_t at=0;
            while(true)
            {
                const size_t e=list.find(',',at);
                const std::string name=list.substr(at,(e==std::string::npos)?std::string::npos:e-at);
                if(name=="gps"){}                       //(always in)
                else if(name=="gal"){gal_requested=true;band2=1176.45e6;}
                else if(name=="bds")bds=true;
                else if(name=="l5")band2=1176.45e6;
                else if(name=="l2")band2=1227.60e6;
                else
                {
                    std::fprintf(stderr,"run: --systems: unknown name \"%s\" (gps, gal, bds, l5, l2)\n",
                                 name.c_str());
                    return 1;
                }
                if(e==std::string::npos)break;
                at=e+1;
            }
            //(gal with l2: Galileo on its own E1+E5a beside GPS's L1+L2)
            if(gal_requested&&std::fabs(band2-1176.45e6)>=1.0e6)gal_e5a=true;
        }
        else if(a=="--json")json=true;
        else if(a=="--force")force=true;
        else if(a=="--allow-predicted")allow_predicted=true;
        else if(a=="--predicted-hours")
        {
            const std::string v=next();
            char *end=nullptr;
            predicted_hours=std::strtod(v.c_str(),&end);
            if(v.empty()||(end==nullptr)||(*end!='\0')||!(predicted_hours>=0)||!(predicted_hours<=24))
            {
                std::fprintf(stderr,"run: --predicted-hours is 0 to 24 hours (0: only a run's observed part)\n");
                return 1;
            }
        }
        else{usage();return 1;}
    }
    if(obs.empty()||cache.empty()||out.empty())
    {
        std::fprintf(stderr,"run: --obs FILE, --cache DIR and --out DIR are needed\n");
        return 1;
    }
    if(!(mask>=0)||!(mask<90))
    {
        std::fprintf(stderr,"run: --mask is 0 to 89 degrees\n");
        return 1;
    }
    ProductSet set;
    if(!parse_set(set_name,set))
    {
        std::fprintf(stderr,"run: --set is auto, wum-fin, wum-rap, wum-nrt, gfz-rap, igs-fin, igs-rap, igs-ult or cod-fin\n");
        return 1;
    }

    std::string err;
    //(the cache is this run's until it ends: another gnss_ppp's run is
    //waited for. Taken first, so the temporary folders stopped runs left in
    //the cache's own temporary area can be removed with none of the cache's
    //runs going)
    ProductCacheLock cache_lock;
    {
        std::string lerr;
        if(!take_cache_lock(cache_lock,cache,-1,lerr))
        {
            std::fprintf(stderr,"run: %s\n",lerr.c_str());
            return 1;
        }
    }
    const std::string cache_tmp=cache+"/tmp";
    remove_stale_temp(cache_tmp);
    //(the observations: plain, or gunzipped to a temporary file)
    TempDir tmp;
    std::string plain=obs;
    if(ends_with(basename_of(obs),".gz"))
    {
        if(!make_temp_dir(tmp,err,cache_tmp))
        {
            std::fprintf(stderr,"run: %s\n",err.c_str());
            return 1;
        }
        plain=tmp.path+"/"+basename_of(obs).substr(0,basename_of(obs).size()-3);
        if(!bias_gunzip(obs,plain,err))
        {
            std::fprintf(stderr,"run: %s\n",err.c_str());
            return 1;
        }
    }

    //(the header: the marker, the antenna and its delta, the approximate position)
    RinexObsReader reader;
    if(!reader.open(plain,err))
    {
        std::fprintf(stderr,"run: %s\n",err.c_str());
        return 1;
    }
    const std::string marker=reader.marker_name;
    const std::string header_antenna=reader.antenna_type;
    const double header_delta[3]={reader.antenna_delta[0],reader.antenna_delta[1],reader.antenna_delta[2]};
    const double approx[3]={reader.approx_xyz[0],reader.approx_xyz[1],reader.approx_xyz[2]};
    reader.close();

    //(the day: the IGS long name, else --day)
    int year=0,doy=0;
    if(!day_opt.empty())
    {
        if(!parse_year_doy(day_opt,year,doy))
        {
            std::fprintf(stderr,"run: --day needs YYYY-DDD\n");
            return 1;
        }
    }
    else if(!day_from_igs_name(obs,year,doy))
    {
        std::fprintf(stderr,"run: can't tell the day from \"%s\": pass --day YYYY-DDD\n",
                     basename_of(obs).c_str());
        return 1;
    }
    std::string station=marker;
    if(station.empty())
    {
        //(the long name's station when the header has no marker)
        std::string name=basename_of(obs);
        if(ends_with(name,".gz"))name=name.substr(0,name.size()-3);
        if(name.size()>=9&&name[8]=='_')station=name.substr(0,4);
    }
    int month=0,dom=0;
    civil_from_doy(year,doy,month,dom);
    //(the sources and the cache-only switch first: the automatic tier's
    //probe must use the same sources as the downloads)
    set_up_sources(cache,sources_opt,mirrors);
    product_set_cache_only(cache_only);
    product_set_keep_superseded(keep_superseded);
    //(--set auto: the best set that can be had for this day now (product_tiers
    //has the order). One not due yet is passed over without asking a server.
    //One whose servers can't be reached, or whose orbits, clocks or biases
    //turn out missing, is SKIPped for the next, and UNREACHED names the best
    //of the first kind: the GUI looks for it again within the hour. Only when
    //no set at all can be had is anything waited for)
    const bool auto_set=(set_name=="auto");
    std::vector<ProductSet> skip;
    std::string unreached;
    auto choose_tier=[&](std::string &cerr)->bool
    {
        step("kind=tier state=begin");
        ProductChoice choice;
        const std::function<void(const std::string&)> plog=[](const std::string &m)
        {
            std::printf("    %s\n",m.c_str());
            if(m.find("can't be reached")!=std::string::npos)step("kind=tier state=busy");
        };
        const bool ok=product_choose_best(year,doy,cache,ProductSet::WumFinal,skip,choice,cerr,plog,true);
        if(unreached.empty())unreached=choice.unreachable;
        if(!ok)return false;
        //(the run the chosen marker came from, e.g. an NRT ERP's name; when
        //a better tier came out than the one cached, the set it replaces;
        //the better tier not out yet (with its usual day) or not whole yet)
        step(kv("kind","tier")+"state=ok "+kv("set",product_set_tag(choice.set))+
             (choice.run.empty()?"":kv("run",choice.run))+
             (choice.upgraded.empty()?"":kv("upgraded",choice.upgraded))+
             (choice.not_out.empty()?"":kv(choice.incomplete?"incomplete":"notout",choice.not_out))+
             (choice.due.empty()?"":kv("due",choice.due))+
             ((choice.incomplete&&!choice.missing.empty())?kv("missing",choice.missing):"")+
             (unreached.empty()?"":kv("unreachable",unreached)));
        set=choice.set;
        set_name=product_set_tag(choice.set);
        std::printf("  --set auto chose %s\n",set_name.c_str());
        return true;
    };
    int rounds=0;
    auto choose_or_wait=[&]()->bool
    {
        for(;;)
        {
            std::string cerr;
            if(choose_tier(cerr))return true;
            if(unreached.empty()||cache_only||(++rounds>2))
            {
                std::fprintf(stderr,"run: %s\n",cerr.c_str());
                step("kind=tier state=missing");
                return false;
            }
            const int d=30*rounds;
            std::printf("  %s: trying again in %d s\n",cerr.c_str(),d);
            step("kind=tier state=busy "+kv("retry",std::to_string(d)));
            std::this_thread::sleep_for(std::chrono::seconds(d));
            fetch_forget_servers();
            skip.clear();
            unreached.clear();
        }
    };
    if(auto_set&&!choose_or_wait())return 1;

    std::printf("gnss_ppp: %s\n",build_summary().c_str());
    //(the day as the GUI's PPP tab names it, "day 2026-12-06 UTC (GPS day
    //2026 340)": the tab shows this console as it is, and its days say UTC
    //(9 Dec 2026); until then "day 2026-12-06 (2026 340)")
    std::printf("day %04d-%02d-%02d UTC (GPS day %04d %03d)  station %s  obs %s\n",
                year,month,dom,year,doy,station.c_str(),obs.c_str());

    //(the antenna and GPT3 files, once per cache)
    fetch_support_files(cache);

    //(the products: SP3 and CLK are needed, and in the automatic choice the
    //set's code biases too while there's another set to take; the ERP only
    //for the pole tide and UT1-UTC)
    std::string sp3_path,clk_path,erp_path,bia_path;
    const int usual_wait=product_get_max_wait();
    if(auto_set)product_set_max_wait(0);
    for(;;)
    {
        const bool last=(set==product_tiers(ProductSet::WumFinal).back());
        FetchEnd how=FetchEnd::Ok;
        const char *what="SP3";
        bool ok=get_product(set,year,doy,what,cache,sp3_path,err,&how);
        if(ok)
        {
            what="CLK";
            ok=get_product(set,year,doy,what,cache,clk_path,err,&how);
        }
        if(ok&&auto_set&&!last&&bia_opt.empty())
        {
            what="BIA";
            ok=get_product(set,year,doy,what,cache,bia_path,err,&how);
        }
        if(ok)break;
        if(!auto_set||(how==FetchEnd::Local))
        {
            std::fprintf(stderr,"run: %s: %s\n",what,err.c_str());
            return 1;
        }
        std::printf("  %s: %s: %s set can't be had whole now; the next\n",what,err.c_str(),product_set_tag(set));
        //(what isn't out is noted in the day's cache, so the GUI's look without
        //downloads doesn't take the set's marker for the set)
        if(how!=FetchEnd::Unreachable)product_note_incomplete(set,year,doy,cache,what);
        else if(unreached.empty())unreached=product_set_tag(set);
        skip.push_back(set);
        if(!choose_or_wait())return 1;
    }
    product_set_max_wait(usual_wait);
    if(!erp_opt.empty())erp_path=erp_opt;
    else if(!get_product(set,year,doy,"ERP",cache,erp_path,err))
    {
        std::printf("  ERP: %s\n",err.c_str());
        std::printf("  warning: no ERP: running without it (no pole tide, no UT1-UTC; the solid Earth tide is still applied)\n");
        erp_path.clear();
    }
    //(the centre's code biases, for the satellites' ionosphere-free code:
    //WUM's own OSB files for its sets; for the IGS finals, which publish
    //none, CODE's final OSB file, whose GPS clocks refer to the same C1W/C2W)
    if(!bia_opt.empty())bia_path=bia_opt;
    else if(bia_path.empty()&&!get_product(set,year,doy,"BIA",cache,bia_path,err))
    {
        std::printf("  BIA: %s (the satellites' code biases are not applied)\n",err.c_str());
        bia_path.clear();
    }
    //(GFZ's rapid OSB file has its clocks' own signals alone: GPS C1W/C2W,
    //Galileo C1C/C5Q, BeiDou-3 C1X/C5X. The rest, GPS C1C and L5, BeiDou's
    //B1I, come in through CAS's DCB file, its delays between them and those
    //(SignalBiases::complete_from), GFZ's own biases and clock datum kept.
    //CODE's final's lacks GPS L5 and BeiDou's B1I (its BeiDou clocks are
    //B1C/B2a's too): the same)
    std::string dcb_path;
    const bool cod=(set==ProductSet::CodFinal);
    if(((set==ProductSet::GfzRapid)||cod)&&bia_opt.empty()&&!bia_path.empty())
    {
        std::string derr;
        const std::function<void(const std::string&)> dlog=[](const std::string &m){std::printf("    %s\n",m.c_str());};
        if(product_fetch_dcb(year,doy,cache,dcb_path,derr,dlog))
            std::printf("  DCB: %s (CAS's delays between signals, for those %s OSB file lacks)\n",
                        basename_of(dcb_path).c_str(),cod?"CODE's":"GFZ's");
        else
        {
            std::printf("  DCB: %s: %s OSB file's own signals alone (GPS %sL5 and BeiDou B1I go "
                        "without code biases)\n",derr.c_str(),cod?"CODE's":"GFZ's",cod?"":"L1 C/A, ");
            dcb_path.clear();
        }
    }

    //(the day's orbits with the day before's and after's of the same set
    //merged around them, so the day's first and last hours aren't
    //interpolated from one side (a daily IGS final ends at 23:45). The
    //near-real-time 48-hour runs span the day already. No @step lines: the
    //tab's checklist has the day's own SP3)
    std::string sp3_read_path=sp3_path;
    std::vector<std::string> sp3_neighbours;
    {
        if(tmp.path.empty()&&!make_temp_dir(tmp,err,cache_tmp))
        {
            std::fprintf(stderr,"run: %s\n",err.c_str());
            return 1;
        }
        std::string note;
        const std::function<void(const std::string&)> nlog=[](const std::string &m)
        {
            std::printf("    %s\n",m.c_str());
        };
        product_sp3_span(set,year,doy,cache,sp3_path,tmp.path,sp3_read_path,sp3_neighbours,note,nlog);
        std::printf("  SP3: %s\n",note.c_str());
    }

    //---- the inputs' fingerprint (ppp_fingerprint.h), now that the products
    //are fetched: a result of the day with the same is kept, and the day
    //neither read nor solved. The observations and the products are hashed
    //once, here, before the day is read: a file still being written (today's)
    //is then never newer in the result than its fingerprint says, so a half-
    //written last line can't make a later run look unchanged. The antenna
    //file and the GPT3 grid are hashed again after they are read (a damaged
    //one is set aside and fetched again then, a newer antenna file fetched)
    const std::string atx_file=antex_opt.empty()?cache+"/antex/igs20.atx":antex_opt;
    const std::string gpt3_file=gpt3_opt.empty()?cache+"/gpt3/gpt3_1.grd":gpt3_opt;
    PppFingerprint fp_files,fp_values;
    const auto t_hash=std::chrono::steady_clock::now();
    fp_files.add_file(ppp_input::observations,obs);
    for(const std::string &p:obs_pieces(obs))fp_files.add_file(ppp_input::observations_piece,p);
    fp_files.add_file(ppp_input::orbits,sp3_path);
    for(const std::string &p:sp3_neighbours)fp_files.add_file(ppp_input::orbits_neighbour,p);
    fp_files.add_file(ppp_input::clocks,clk_path);
    fp_files.add_file(ppp_input::erp,erp_path);
    fp_files.add_file(ppp_input::biases,bia_path);
    if(!dcb_path.empty())fp_files.add_file(ppp_input::biases_dsb,dcb_path);
    {
        //(the options that change the solution, as they are after --systems
        //and the automatic tier: the same solution asked for in other words
        //is the same)
        double until=0;
        const bool runs=ppp_products_observed_until(set,sp3_path,clk_path,until);
        auto opt=[&](const char *name,const std::string &value){fp_values.add_value(ppp_input::option,name,value);};
        char b[96];
        //(this program: its source commit, not its build ("git 98bdfba"; a
        //source package's "version ..."), which the list says)
        {
            std::string kind;
            const std::string id=ppp_program_identity(kind);
            fp_values.add_value(ppp_input::build,kind,id);
        }
        std::snprintf(b,sizeof b,"%04d-%03d",year,doy);
        opt("day",b);
        opt("set",set_name);
        const bool l5=(std::fabs(band2-1176.45e6)<1.0e6);
        opt("bands",l5?"L1+L5, E1+E5a":(gal_e5a?"L1+L2, E1+E5a":"L1+L2"));
        opt("BeiDou-3",bds?"on":"off");
        std::snprintf(b,sizeof b,"%.6g deg",mask);
        opt("mask",b);
        opt("antenna",antenna_opt.empty()?std::string("the RINEX header's"):antenna_opt);
        if(std::isnan(arp_height))opt("ARP height","the RINEX header's");
        else
        {
            std::snprintf(b,sizeof b,"%.4f m",arp_height);
            opt("ARP height",b);
        }
        opt("ambiguities",ar?"auto":"off");
        if(!realistic_sigma)opt("sigma","formal");
        else if(sigma_block_min>0)
        {
            std::snprintf(b,sizeof b,"blocks of %.6g min",sigma_block_min);
            opt("sigma",b);
        }
        else opt("sigma","residual k");
        opt("slip check",slip_check?"on":"off");
        opt("datums",want_datum?"on":"off (--no-datum)");
        if(!runs)opt("predicted hours","not used (a daily set)");
        else if(allow_predicted)opt("predicted hours","no limit (--allow-predicted)");
        else
        {
            std::snprintf(b,sizeof b,"%.6g h",predicted_hours);
            opt("predicted hours",b);
        }
        std::string given;
        const struct {const char *flag;const std::string *value;} files_given[]=
        {
            {"--antex",&antex_opt},{"--gpt3",&gpt3_opt},{"--erp",&erp_opt},{"--bia",&bia_opt}
        };
        for(const auto &g:files_given)
            if(!g.value->empty())given+=(given.empty()?"":", ")+std::string(g.flag);
        opt("files given",given.empty()?std::string("none"):given);
    }
    //(the whole list as it stands: the files above, the antenna file and the
    //GPT3 grid hashed now, the build and the options)
    auto core_inputs=[&]()
    {
        PppFingerprint f=fp_files;
        f.add_file(ppp_input::antenna_file,atx_file);
        f.add_file(ppp_input::gpt3,gpt3_file);
        f.inputs.insert(f.inputs.end(),fp_values.inputs.begin(),fp_values.inputs.end());
        return f;
    };
    PppFingerprint core=core_inputs();
    {
        long long bytes=0;
        int files=0;
        for(const PppInput &in:core.inputs)if(in.there()){bytes+=in.bytes;files++;}
        const double s=std::chrono::duration<double>(std::chrono::steady_clock::now()-t_hash).count();
        std::printf("  inputs: %d files, %.1f MB hashed in %.2f s\n",files,bytes/1e6,s);
    }
    //(LINZ's datum files, for a result in New Zealand: those in CACHE/datum,
    //fetched first with FETCH when they aren't there (as the result's datums
    //would be); off, or outside the model's region, said instead)
    auto datum_inputs=[&](const double xyz[3],bool fetch,PppFingerprint &f)
    {
        if(!want_datum)
        {
            f.add_value(ppp_input::datums,"","off (--no-datum)");
            return;
        }
        double la=0,lo=0,hh=0;
        grs80_from_ecef(xyz,la,lo,hh);
        if(!nzgd2000_region(la,lo))
        {
            f.add_value(ppp_input::datums,"","outside New Zealand's deformation model");
            return;
        }
        for(const char *kind:{"DEFMODEL","GEOID"})
        {
            const std::string name=datum_file_name(kind);
            const std::string path=name.empty()?std::string():cache+"/datum/"+name;
            if(fetch&&!name.empty()&&!regular_file(path,1))
            {
                //(not to be had is listed as missing, as the result has it)
                std::string got,ferr;
                const std::function<void(const std::string&)> dlog=[](const std::string &m){std::printf("    %s\n",m.c_str());};
                datum_fetch(kind,cache,got,ferr,dlog);
            }
            f.add_file((std::string(kind)=="DEFMODEL")?ppp_input::deformation_model:ppp_input::geoid,path);
        }
    };
    //(the day's results there now, with their fingerprints; those without
    //one are from before 9 Dec 2026)
    struct Earlier
    {
        std::string path,text;
        PppFingerprint fp;
        bool has_xyz=false;
        double xyz[3]={0,0,0};
        std::string when;          //(its time as said, "8 Dec 2026 21:04 UTC")
        std::string when_iso;
    };
    std::vector<Earlier> earlier;
    int n_earlier=0;
    for(const std::string &f:day_result_files(out,year,doy))
    {
        Earlier e;
        e.path=f;
        if(!read_whole_file(f,e.text))continue;
        n_earlier++;
        if(!ppp_fingerprint_from_result(e.text,e.fp))continue;
        e.has_xyz=result_xyz(e.text,e.xyz);
        e.when_iso=e.fp.computed.empty()?ppp_file_time_utc(f):e.fp.computed;
        e.when=ppp_when_text(e.when_iso);
        earlier.push_back(e);
    }
    auto without_datums=[](const PppFingerprint &f)
    {
        PppFingerprint g=f;
        g.inputs.clear();
        for(const PppInput &in:f.inputs)
            if((in.what!=ppp_input::deformation_model)&&(in.what!=ppp_input::geoid)&&(in.what!=ppp_input::datums))
                g.inputs.push_back(in);
        return g;
    };
    //(the result of the day with these inputs: its index, or -1. FAST, before
    //the products are read: a result made while the antenna file was behind
    //the products waits for the look for a newer one (BLOCKED))
    std::string datum_why;
    auto find_same=[&](const PppFingerprint &now,bool fast,bool &blocked)->int
    {
        blocked=false;
        for(size_t i=0;i<earlier.size();i++)
        {
            Earlier &e=earlier[i];
            if(!e.has_xyz||!ppp_same_inputs(e.fp,now,false))continue;
            PppFingerprint full=now;
            datum_inputs(e.xyz,true,full);
            if(!ppp_same_inputs(e.fp,full,true))
            {
                if(datum_why.empty())datum_why=ppp_inputs_changed(e.fp,full,e.when);
                continue;
            }
            if(fast&&e.fp.antenna_behind)
            {
                blocked=true;
                continue;
            }
            return (int)i;
        }
        return -1;
    };
    //(nothing has changed: the result is kept, said, and the run ends well)
    auto keep=[&](const Earlier &e)->int
    {
        const std::string line="nothing has changed since the result of "+e.when+
            " (the same observations, products and options): kept, not computed again (--force to compute anyway)";
        std::printf("%s\n  the result: %s\n",line.c_str(),e.path.c_str());
        step(kv("kind","inputs")+"state=ok "+kv("unchanged","1")+kv("path",e.path)+kv("when",e.when_iso)+
             kv("hash",e.fp.hash())+kv("note",line));
        if(json)std::printf("%s",e.text.c_str());
        std::fflush(stdout);
        return 0;
    };
    if(!force)
    {
        bool blocked=false;
        const int i=find_same(core,true,blocked);
        if(i>=0)return keep(earlier[i]);
    }

    Sp3Reader sp3;
    RinexClockReader clk;
    if(!sp3.read(sp3_read_path,err))
    {
        std::fprintf(stderr,"run: %s\n",err.c_str());
        return 1;
    }
    say_warnings("SP3",sp3.warnings());
    if(!clk.read(clk_path,err))
    {
        std::fprintf(stderr,"run: %s\n",err.c_str());
        return 1;
    }
    say_warnings("CLK",clk.warnings());
    SignalBiases osb;
    bool have_bia=false;
    if(!bia_path.empty())
    {
        if(osb.read(bia_path,err))have_bia=true;
        else std::printf("  warning: %s; the satellites' code biases are not applied\n",err.c_str());
    }
    //(the signals the set's OSB file lacks, through CAS's delays)
    bool dcb_used=false;
    if(have_bia&&!dcb_path.empty())
    {
        SignalBiases cas;
        std::string derr;
        if(!cas.read(dcb_path,derr))std::printf("  warning: %s; the OSB file's own signals alone\n",derr.c_str());
        else
        {
            std::vector<std::string> sigs;
            const int n=osb.complete_from(cas,&sigs);
            std::sort(sigs.begin(),sigs.end());
            std::string list;
            for(const std::string &x:sigs)list+=(list.empty()?"":" ")+x;
            std::printf("  biases: %d satellite signals tied to the OSB file's through CAS's delays (%s)\n",n,
                        list.empty()?"none":list.c_str());
            dcb_used=(n>0);
        }
    }
    ErpReader erp;
    bool have_erp=false;
    if(!erp_path.empty())
    {
        if(erp.read(erp_path,err))
        {
            have_erp=true;
            say_warnings("ERP",erp.warnings());
        }
        else
        {
            std::printf("  warning: %s\n",err.c_str());
            std::printf("  warning: no ERP: running without it (no pole tide, no UT1-UTC; the solid Earth tide is still applied)\n");
        }
    }

    //(the antenna: the RINEX header's type and delta, unless --antenna or --arp-height)
    const std::string antenna=antenna_opt.empty()?header_antenna:antenna_opt;
    double delta[3]={header_delta[0],header_delta[1],header_delta[2]};
    if(!std::isnan(arp_height))delta[0]=arp_height;

    //(the antenna file and the GPT3 grid: the cache's are as new as the
    //products need, and one that doesn't read is set aside and fetched again)
    std::string antex_path=antex_opt;
    const bool antex_cached=antex_path.empty();
    if(antex_cached)antex_path=cache+"/antex/igs20.atx";
    if(antex_cached&&regular_file(antex_path,1))antex_freshness(cache,antex_path,clk.pcv_model(),{});
    AntexReader antex;
    bool have_antex=read_support_file("ATX",antex_cached,cache,antex_path,antex);
    if(have_antex&&antex_cached)
    {
        //(satellites in the orbits that the file has no entry for at the
        //day's middle: a newer file is fetched, a day apart at most)
        const std::vector<std::string> unknown=satellites_without_antenna(sp3,antex,year,doy);
        if(!unknown.empty()&&antex_freshness(cache,antex_path,std::string(),unknown))
            have_antex=read_support_file("ATX",antex_cached,cache,antex_path,antex);
    }
    if(!have_antex)antex=AntexReader();

    std::string gpt3_path=gpt3_opt;
    if(gpt3_path.empty())gpt3_path=cache+"/gpt3/gpt3_1.grd";
    Gpt3Model gpt3;
    const bool have_gpt3=read_support_file("GPT3",gpt3_opt.empty(),cache,gpt3_path,gpt3);
    if(!have_gpt3)gpt3=Gpt3Model();
    //(what the result was made without, for the RESULT and the store: a
    //degraded result never replaces a whole one)
    std::string degraded_json;
    if(!have_antex)degraded_json+="\"no antenna file\"";
    auto degraded=[&](const char *what){degraded_json+=std::string(degraded_json.empty()?"":", ")+"\""+what+"\"";};
    if(!have_gpt3)degraded("no GPT3 grid");
    if(bia_opt.empty())
    {
        const bool gfz=(set==ProductSet::GfzRapid),own=gfz||cod||(set==ProductSet::WumFinal)||(set==ProductSet::WumRapid);
        if(own&&!have_bia)degraded("no code biases");
        //(GFZ's file has no GPS L1 C/A either; CODE's lacks only L5 and B1I)
        else if((gfz||(cod&&(bds||(std::fabs(band2-1176.45e6)<1.0e6))))&&!dcb_used)degraded("no signal delays from CAS");
    }

    //---- the inputs again, the antenna file and the GPT3 grid as read now
    //(a newer or a damaged one fetched): a result with them all is kept
    //still; else why this run computes, said. The antenna file behind the
    //products (their model newer, or satellites it has no entry for) is
    //noted in the result: its next run looks for a newer one before keeping
    //it
    bool antenna_behind=false;
    if(have_antex&&antex_cached)
    {
        const int want=pcv_week(clk.pcv_model());
        antenna_behind=((want>0)&&(want>antex.week()))||!satellites_without_antenna(sp3,antex,year,doy).empty();
    }
    core=core_inputs();
    {
        bool blocked=false;
        const int same=find_same(core,false,blocked);
        if((same>=0)&&!force)return keep(earlier[same]);
        std::string why;
        if(same>=0)why="computed again (--force), though nothing has changed since the result of "+earlier[same].when;
        else
        {
            if(n_earlier==0)why="the day has no result yet";
            else if(earlier.empty())
                why=std::string((n_earlier==1)?"the day's result was":"the day's results were")+
                    " made before results kept their inputs (gnss_ppp before 9 Dec 2026)";
            else
            {
                //(against the result this one would replace, the same set and
                //run; else the day's own)
                const Earlier *ref=&earlier[0];
                const std::string stamp=product_run_stamp(sp3_path);
                for(const Earlier &e:earlier)
                {
                    std::string eset,esp3;
                    for(const PppInput &in:e.fp.inputs)
                    {
                        if((in.what==ppp_input::option)&&(in.name=="set"))eset=in.value;
                        if((in.what==ppp_input::orbits)&&esp3.empty())esp3=in.file;
                    }
                    if((eset==set_name)&&(product_run_stamp(esp3)==stamp))
                    {
                        ref=&e;
                        break;
                    }
                }
                why=ppp_inputs_changed(without_datums(ref->fp),core,ref->when);
                if(why.empty())why=datum_why;
                if(why.empty())why="the inputs aren't those of the result of "+ref->when;
            }
            if(force)why="--force; "+why;
        }
        std::printf("  computing: %s\n",why.c_str());
        step(kv("kind","inputs")+"state=ok "+kv("unchanged","0")+kv("note",why));
    }

    PppOpts opts;
    opts.receiver_antenna=antenna;
    opts.elevation_mask=mask;
    opts.f2=band2;
    if(bds)opts.bds_f1=1561.098e6;
    //(the day's own post-fit weights: on the multi-constellation/L5 set
    //they halve the scatter (one day's U from 15 to 8.6 mm), so that set
    //(the LC29H's and the upcoming GUI tab's) turns them on; on the plain
    //GPS L1/L2 set they change little (30 IGS-final days: heights -1.5 and
    //+0.4 mm at two GeoNet stations), so P1's a priori weights stay there)
    //(Galileo on E1+E5a beside GPS's L1+L2: a geodetic receiver's two
    //constellations, the multi-constellation set as well)
    opts.galileo_e5a=gal_e5a;
    opts.empirical_weights=(std::fabs(band2-1176.45e6)<1.0e6)||bds||gal_e5a;
    //(ambiguity resolution: when the set's OSB file has phase biases, and
    //the biases are the clocks' own centre's. The IGS combined finals have
    //no OSB file of their own (CODE's codes are applied with them), and
    //another centre's phase biases with the combination's clocks would fix
    //wrong integers (design 9.7: one product set per run). A --bia file
    //given by hand is the user's own choice)
    const bool igs_combined=(set==ProductSet::IgsFinal)||(set==ProductSet::IgsRapid)||
                            (set==ProductSet::IgsUltraRapid);
    const char *ar_refused=(ar&&igs_combined&&bia_opt.empty())?
        "the IGS combined products' clocks have no phase biases of their own":nullptr;
    if(ar_refused)std::printf("  ambiguity resolution: float: %s\n",ar_refused);
    opts.ar.on=ar&&!ar_refused;
    opts.realistic_sigma=realistic_sigma;
    opts.sigma_block=(sigma_block_min>0)?60.0*sigma_block_min:0.0;
    opts.slip_check=slip_check;
    std::printf("  mask %.1f deg  antenna \"%s\"  delta H/E/N %.4f %.4f %.4f m  antex %s  gpt3 %s\n",
                mask,antenna.c_str(),delta[0],delta[1],delta[2],
                have_antex?"yes":"no",have_gpt3?"yes":"no");
    std::printf("  bands: %s  BeiDou-3: %s\n",
                (std::fabs(band2-1176.45e6)<1.0e6)?
                    "L1+L5 (GPS, QZSS), E1+E5a (Galileo)":
                    (gal_e5a?"L1+L2 (GPS, QZSS), E1+E5a (Galileo)":"L1+L2 (GPS, QZSS)"),
                bds?"B1I+B2a (PRNs 19 up)":"off");
    if(ar&&!ar_refused)std::printf("  ambiguity resolution: on (%s)\n",
                                   have_bia?"with the set's code and phase biases":"but the set has no bias file: float");

    std::vector<PppEpoch> epochs;
    step("kind=read state=begin");
    if(!ppp_read_day(plain,opts,epochs,err))
    {
        std::fprintf(stderr,"run: %s\n",err.c_str());
        return 1;
    }
    if(epochs.empty())
    {
        std::fprintf(stderr,"run: the file has no usable epochs\n");
        step("kind=read state=missing");
        return 1;
    }
    //(a GPS time, week*604800+tow s, as "2026-12-06T14:00:00", and its
    //hour and minute, with the day and month when it isn't the run's day)
    auto iso_of=[](double t)
    {
        const int w=(int)std::floor(t/604800.0);
        int y=0,mo=0,d=0,h=0,mi=0;
        double s=0;
        calendar_from_gps_time(w,t-604800.0*w,y,mo,d,h,mi,s);
        char b[32];
        std::snprintf(b,sizeof b,"%04d-%02d-%02dT%02d:%02d:%02d",y,mo,d,h,mi,(int)s);
        return std::string(b);
    };
    auto hhmm_of=[&](double t)
    {
        const int w=(int)std::floor(t/604800.0);
        int y=0,mo=0,d=0,h=0,mi=0;
        double s=0;
        calendar_from_gps_time(w,t-604800.0*w,y,mo,d,h,mi,s);
        static const char *const mon[12]={"Jan","Feb","Mar","Apr","May","Jun","Jul","Aug","Sep","Oct","Nov","Dec"};
        char b[48];
        if((y==year)&&(mo==month)&&(d==dom))std::snprintf(b,sizeof b,"%02d:%02d",h,mi);
        else std::snprintf(b,sizeof b,"%d %s %02d:%02d",d,mon[(mo>=1&&mo<=12)?mo-1:0],h,mi);
        return std::string(b);
    };
    //(a near-real-time run is observed for its first 24 hours and predicted
    //after: day 340's 4.7 h on the 339 14:00 run's predicted clocks (Galileo
    //1.2-2.9 m off) put the day 108 mm east, while on day 342 1.1 h all on
    //the 03:00 run's predicted part, 0.8-1.9 h past its observed end, agreed
    //within 6 cm with the 06:00 run's observed result. So the predicted part
    //is used for --predicted-hours past the observed end (ppp_limits.h's
    //default; 0: none of it), the epochs after that left out
    //(--allow-predicted keeps them all), and the RESULT says so:
    //provisional, to be processed again when a run observing all of the
    //data is out. Finals and rapids are observed whole: nothing changes)
    double observed_until=0;
    const bool runs_set=ppp_products_observed_until(set,sp3_path,clk_path,observed_until);
    PppNrtWindow nrt_win;
    const PppCut &nrt_cut=nrt_win.cut;
    std::string nrt_note;
    const double data_last_s=(double)epochs.back().week*604800.0+epochs.back().tow;
    const double data_first_s=(double)epochs.front().week*604800.0+epochs.front().tow;
    if(runs_set)
    {
        nrt_win=ppp_nrt_window(epochs,observed_until,allow_predicted?-1.0:predicted_hours,!allow_predicted);
        if((nrt_win.hours_predicted>0)||(nrt_cut.left_out>0)||nrt_win.all_predicted)
        {
            char b[320];
            std::snprintf(b,sizeof b,"NRT products observed until %s UTC",hhmm_of(observed_until).c_str());
            nrt_note=b;
            if(nrt_win.hours_predicted>0||nrt_win.all_predicted)
            {
                //(more than a third of the session on the predicted clocks: said)
                char limit[64];
                if(allow_predicted)std::snprintf(limit,sizeof limit,"--allow-predicted: no limit");
                else std::snprintf(limit,sizeof limit,"up to %g h after is used",predicted_hours);
                if(nrt_win.less_sure)
                    std::snprintf(b,sizeof b,"; %.1f h of %.1f h on their predicted clocks (%s): less sure",
                                  nrt_win.hours_predicted,nrt_cut.hours_kept,limit);
                else
                    std::snprintf(b,sizeof b,"; %.1f h on their predicted part (%s)",nrt_win.hours_predicted,limit);
                nrt_note+=b;
            }
            if(nrt_cut.left_out>0)
            {
                std::snprintf(b,sizeof b,"; %.1f h left out",nrt_cut.hours_left_out);
                nrt_note+=b;
                if(nrt_cut.more_than_half&&(nrt_cut.kept>0))
                {
                    std::snprintf(b,sizeof b,"; more than half of the data left out: only %.1f h of it is covered",
                                  nrt_cut.hours_kept);
                    nrt_note+=b;
                }
            }
            std::printf("  %s%s\n",(nrt_cut.more_than_half||allow_predicted)?"warning: ":"",nrt_note.c_str());
            std::printf("  (the run %s observes the data only to %s UTC: the result is provisional, to be processed "
                        "again when a run observing all of it is out)\n",
                        product_run_stamp(sp3_path).c_str(),hhmm_of(observed_until).c_str());
        }
        if(nrt_cut.kept==0)
        {
            std::string m="the near-real-time run "+product_run_stamp(sp3_path)+" is observed only until "+
                hhmm_of(observed_until)+" UTC";
            if(predicted_hours>0)
            {
                char b[96];
                std::snprintf(b,sizeof b," (its predicted part used to %g h after, %s UTC)",predicted_hours,
                              hhmm_of(nrt_win.until).c_str());
                m+=b;
            }
            m+=", before the data's first epoch: none of the data is covered; "
               "process the day again when a newer run is out (--allow-predicted uses all of its predicted part)";
            std::fprintf(stderr,"run: %s\n",m.c_str());
            step(kv("kind","read")+"state=missing "+kv("note",m));
            return 1;
        }
    }
    //(a near-real-time run's too little data, from its window or the day
    //itself: under ppp_min_hours a solution can't converge (day 342's 0.2 h
    //left by the 04:00 run's cut was 3.6 m out, its wet delay -6.5 m). Said
    //plainly, with the run that would help, and no RESULT written. A
    //final's or rapid's day is run as it is: the GUI doesn't start one
    //under that)
    if(runs_set)
    {
        bool data_short=false;
        double newer_from=0;
        if(!ppp_window_enough(nrt_win,data_short,newer_from))
        {
            char b[512];
            //(the data's span in true UTC, its epochs' GPS time less the
            //leap seconds (the GUI shows this note); the runs' times below
            //stay on their GPS hour, as they're named (9 Dec 2026))
            const double leap=gps_utc_leap_seconds(mjd_of_gps(epochs.front().week,epochs.front().tow));
            if(data_short)
                std::snprintf(b,sizeof b,"too little data: the file has only %.1f h (%s to %s UTC); PPP needs at "
                              "least %.1f h to converge, so the day isn't run (a newer run won't help: the day is "
                              "just short)",(data_last_s-data_first_s)/3600.0,hhmm_of(data_first_s-leap).c_str(),
                              hhmm_of(data_last_s-leap).c_str(),ppp_min_hours);
            else
                std::snprintf(b,sizeof b,"too little data covered: the near-real-time run %s is observed until %s "
                              "UTC and its predicted part is used to %s UTC (%g h after), which leaves %.1f h of the "
                              "data's %.1f h; PPP needs at least %.1f h, so the day isn't run. Process it again when "
                              "a newer run is out: the %s UTC run observes all of it (more --predicted-hours uses "
                              "more of this run's predicted part)",
                              product_run_stamp(sp3_path).c_str(),hhmm_of(observed_until).c_str(),
                              hhmm_of(nrt_win.until).c_str(),predicted_hours,nrt_cut.hours_kept,
                              (data_last_s-data_first_s)/3600.0,ppp_min_hours,hhmm_of(newer_from).c_str());
            std::fprintf(stderr,"run: %s\n",b);
            step(kv("kind","read")+"state=missing "+kv("note",b));
            return 1;
        }
    }
    //(the predicted clocks step at the run's observed end (up to about 1 ns
    //a satellite): every arc spanning it begins anew there, its own float
    //ambiguity taking the step up (ppp_guard.h))
    int arcs_broken=0;
    if(runs_set&&(nrt_win.hours_predicted>0)&&!nrt_win.all_predicted)
    {
        arcs_broken=ppp_break_arcs_at(epochs,observed_until,opts.min_arc_seconds);
        if(arcs_broken>0)
            std::printf("  %d phase arc%s begun anew at the run's observed end (%s UTC): the predicted clocks step there\n",
                        arcs_broken,(arcs_broken==1)?"":"s",hhmm_of(observed_until).c_str());
        if(epochs.empty())
        {
            const std::string m="no usable epochs left once the arcs were begun anew at the run's observed end";
            std::fprintf(stderr,"run: %s\n",m.c_str());
            step(kv("kind","read")+"state=missing "+kv("note",m));
            return 1;
        }
    }
    //(the receiver clock is GPS's, the other systems' inter-system biases
    //against it: with no GPS the normal equations are singular)
    if(!ppp_has_gps(epochs))
    {
        const std::string m="no GPS observations: PPP needs GPS (its receiver clock is GPS's; Galileo's and "
                            "BeiDou's are estimated against it)";
        std::fprintf(stderr,"run: %s\n",m.c_str());
        step(kv("kind","read")+"state=missing "+kv("note",m));
        return 1;
    }
    step(kv("kind","read")+"state=ok "+kv("epochs",std::to_string(epochs.size()))+
         (nrt_note.empty()?std::string():kv("note",nrt_note)));
    //(the receiver antenna as applied: its own calibrations or the usual
    //substitutes for the bands the day's systems need, all said; none when
    //a band has no substitute, the position then the phase centre)
    std::string rx_bands_json;
    if(have_antex)
        opts.receiver_antenna=plan_receiver_antenna(antex,antenna,receiver_bands_needed(epochs,band2),rx_bands_json);
    const bool antenna_applied=have_antex&&!opts.receiver_antenna.empty()&&
                               (antex.receiver(opts.receiver_antenna)!=nullptr);
    if(have_antex&&!antenna.empty()&&!opts.receiver_antenna.empty()&&!antenna_applied)
        std::printf("  warning: the antenna \"%s\" isn't in %s: no receiver PCO/PCV, the position is its phase centre\n",
                    antenna.c_str(),antex_path.c_str());
    step("kind=solve state=begin");
    PppResult res;
    if(!ppp_batch(epochs,sp3,clk,antex,have_erp?&erp:nullptr,have_gpt3?&gpt3:nullptr,
                  have_bia?&osb:nullptr,nullptr /*(no ocean loading: validation-only)*/,
                  opts,approx,res,err))
    {
        std::fprintf(stderr,"run: %s\n",err.c_str());
        step(kv("kind","solve")+"state=missing "+kv("note",err));
        return 1;
    }
    //(a solution that can't be one: not finite, or far from the codes' own
    //position (igs-rap on day 340's LC29H file went to 1e19 m and was
    //written as a RESULT). No RESULT then, and the run fails)
    {
        double ref[3]={res.approx_xyz[0],res.approx_xyz[1],res.approx_xyz[2]};
        double bound=ppp_max_from_header_m;
        const char *ref_name=res.approx_from_codes?"the codes' position":"the a priori (the RINEX header's) position";
        if(res.approx_from_codes)bound=ppp_max_from_codes_m;
        else
        {
            std::string cerr;
            double codes[3];
            if(ppp_code_position(epochs,sp3,clk,opts,codes,cerr))
            {
                for(int i=0;i<3;i++)ref[i]=codes[i];
                bound=ppp_max_from_codes_m;
                ref_name="the codes' position";
            }
        }
        double sig[3];
        for(int i=0;i<3;i++)sig[i]=std::sqrt(std::fabs(res.cov_xyz[i][i]));
        std::string why;
        if(!ppp_solution_sane(res.xyz,sig,ref,bound,ref_name,why))
        {
            const std::string m=why+"; no result written (try another product set)";
            std::fprintf(stderr,"run: %s\n",m.c_str());
            step(kv("kind","solve")+"state=missing "+kv("note",m));
            return 1;
        }
    }
    //(what the models left out or started from, said)
    if(res.approx_from_codes)
        std::printf("  the header's approximate position isn't one (%.1f %.1f %.1f): started from the codes' %.1f %.1f %.1f\n",
                    approx[0],approx[1],approx[2],res.approx_xyz[0],res.approx_xyz[1],res.approx_xyz[2]);
    auto sat_list=[](const std::vector<std::string> &v)
    {
        std::string s;
        for(size_t i=0;i<v.size();i++)s+=(i?", ":"")+v[i];
        return s;
    };
    if(!res.left_out_no_antex.empty())
        std::printf("  warning: left out, no antenna calibration for them at the day in %s: %s\n",
                    antex_path.c_str(),sat_list(res.left_out_no_antex).c_str());
    if(!res.left_out_no_band.empty())
        std::printf("  left out, their antenna calibration lacks one of the run's bands: %s\n",
                    sat_list(res.left_out_no_band).c_str());
    if(!res.left_out_bad_orbit.empty())
        std::printf("  warning: left out where their orbit or clock can't be one: %s\n",
                    sat_list(res.left_out_bad_orbit).c_str());
    if(res.dropped_arcs>0)
        std::printf("  warning: %d arcs' phases left out: their ambiguities made the normal equations singular\n",
                    res.dropped_arcs);
    if(res.turn_splits>0)
        std::printf("  %d arcs begun anew after a satellite's noon or midnight turn or shadow\n",res.turn_splits);
    step(kv("kind","solve")+"state=ok "+kv("sigma0",std::to_string(res.sigma0))+
         kv("iterations",std::to_string(res.iterations)));
    //(asked for but refused for the set: the float, and why, in the result)
    if(ar_refused)
    {
        res.ar=PppArResult();
        res.ar.why=ar_refused;
        for(int i=0;i<3;i++)
        {
            res.ar.float_xyz[i]=res.xyz[i];
            for(int k=0;k<3;k++)
            {
                res.ar.float_cov_xyz[i][k]=res.cov_formal_xyz[i][k];
                res.ar.float_cov_blocks_xyz[i][k]=res.cov_blocks_xyz[i][k];
            }
        }
        res.ar.k_float_sigma=res.residual_k;
        res.ar.sigma0_float=res.sigma0;
    }
    //(why the float stands, with the product tier in it: "the
    //near-real-time products have no phase biases for GPS L5 ...")
    if(!res.ar.fixed&&!res.ar.why.empty())
    {
        const char *tier=nullptr;
        if((set==ProductSet::WumFinal)||(set==ProductSet::IgsFinal)||(set==ProductSet::CodFinal))tier="final";
        else if((set==ProductSet::WumRapid)||(set==ProductSet::IgsRapid)||(set==ProductSet::GfzRapid))tier="rapid";
        else if(set==ProductSet::WumUltra)tier="near-real-time";
        else if(set==ProductSet::IgsUltraRapid)tier="ultra-rapid";
        const std::string p="the products";
        if(tier&&(res.ar.why.compare(0,p.size(),p)==0))
            res.ar.why="the "+std::string(tier)+" products"+res.ar.why.substr(p.size());
    }
    //(the step's words: fixed with the counts, or float and why)
    std::string ar_note;
    if(ar)
    {
        if(res.ar.fixed)
        {
            char b[128];
            std::snprintf(b,sizeof b,"fixed: %d of %d narrow lanes, %d of %d wide lanes",res.ar.nl_fixed,
                          res.ar.sd,res.ar.wl_fixed,res.ar.eligible);
            ar_note=b;
        }
        else ar_note="float: "+(res.ar.why.empty()?std::string("not fixed"):res.ar.why);
        step(kv("kind","ar")+"state=ok "+kv("fixed",res.ar.fixed?"1":"0")+
             kv("nl",std::to_string(res.ar.nl_fixed))+kv("wl",std::to_string(res.ar.wl_fixed))+
             kv("note",ar_note));
    }
    else step(kv("kind","ar")+"state=ok "+kv("fixed","0")+kv("note","off: the float alone (--ar off)"));

    //(the day's observations per constellation: the epochs with one of its
    //satellites and the observations (one code and phase each). QZSS
    //counts with GPS: the engine tracks it as a GPS satellite)
    long n_obs[3]={0,0,0},n_ep[3]={0,0,0};
    for(const PppEpoch &e:epochs)
    {
        bool any[3]={false,false,false};
        for(const PppObs &o:e.obs)
        {
            const int k=(o.sat.system==System::Galileo)?1:((o.sat.system==System::BeiDou)?2:0);
            any[k]=true;
            n_obs[k]++;
        }
        for(int k=0;k<3;k++)if(any[k])n_ep[k]++;
    }
    const bool has_sys[3]={n_obs[0]>0,n_obs[1]>0,n_obs[2]>0};

    //(ENU at the solution: ppp_batch's cov_xyz is already scaled by sigma0^2)
    double lat=0,lon=0,h=0;
    ecef_to_lla(res.xyz[0],res.xyz[1],res.xyz[2],lat,lon,h);
    double e[3],n[3],u[3];
    enu_vectors(lat,lon,e,n,u);
    const double *R[3]={e,n,u};
    //(a covariance's east, north and up sigmas at the solution, m)
    auto enu_sigmas=[&](const double c[3][3],double out[3])
    {
        for(int i=0;i<3;i++)
        {
            double sum=0;
            for(int p=0;p<3;p++)
                for(int q=0;q<3;q++)sum+=R[i][p]*c[p][q]*R[i][q];
            out[i]=std::sqrt(std::fabs(sum));
        }
    };
    double sig_enu[3],sig_formal[3],sig_blocks[3],sig_k[3];
    enu_sigmas(res.cov_xyz,sig_enu);
    enu_sigmas(res.cov_formal_xyz,sig_formal);
    enu_sigmas(res.cov_blocks_xyz,sig_blocks);
    for(int i=0;i<3;i++)sig_k[i]=sig_formal[i]*std::sqrt(std::max(1.0,res.residual_k));
    //(the day's mean wet delay's sigma, of the same kind as the position's)
    const double wet_k=res.wet_sigma_formal*std::sqrt(std::max(1.0,res.residual_k));
    const double wet_sigma=(res.sigma_kind==2)?res.wet_sigma_blocks:
                           ((res.sigma_kind==3)?std::max(res.wet_sigma_blocks,wet_k):((res.sigma_kind==1)?wet_k:res.wet_sigma_formal));
    static const char *const sigma_kinds[4]={"formal","residual k","blocks","larger"};
    const char *sigma_kind=sigma_kinds[(res.sigma_kind>=0&&res.sigma_kind<=3)?res.sigma_kind:0];

    //(the marker: the ARP less the RINEX delta H/E/N, in the local frame)
    const double delta_enu[3]={delta[2],delta[1],delta[0]};
    double marker_xyz[3];
    for(int i=0;i<3;i++)
        marker_xyz[i]=res.xyz[i]-(e[i]*delta_enu[0]+n[i]*delta_enu[1]+u[i]*delta_enu[2]);

    //(the day's mean epoch, UTC: the instant the ITRF2020 position is at,
    //and NZGD2000's conversion's)
    double mjd_mean=0;
    {
        const double m0=mjd_of_gps(epochs.front().week,epochs.front().tow);
        double sum=0;
        for(const PppEpoch &ep:epochs)sum+=mjd_of_gps(ep.week,ep.tow)-m0;
        mjd_mean=m0+sum/(double)epochs.size();
        mjd_mean-=gps_utc_leap_seconds(mjd_mean)/86400.0;
    }
    std::string datum_summary;
    const std::string datums_json=result_datums(cache,res.xyz,mjd_mean,want_datum,datum_summary);
    //(the result's inputs: those hashed before the day was read, LINZ's
    //files as the datums found them, and when it was computed)
    PppFingerprint fp=core;
    datum_inputs(res.xyz,false,fp);
    fp.computed=ppp_utc_now();
    fp.antenna_behind=antenna_behind;

    //(RESULT_YYYYDDD.json: the validation kit's solution.xyz and sigma_enu)
    //(extra names the constellations actually in the day's observations,
    //with an inter-system bias for those present)
    std::string systems_json,isb_json;
    {
        static const char *names[3]={"gps","gal","bds"};
        for(int k=0;k<3;k++)
        {
            if(!has_sys[k])continue;
            if(!systems_json.empty())systems_json+=", ";
            systems_json+='"';
            systems_json+=names[k];
            systems_json+='"';
        }
    }
    //(extra.system: the final adjustment's used observations per system,
    //RINEX letters, with the distinct satellites carrying at least one of
    //them. A system with none used has nothing to report and is left out,
    //so every entry has satellites at least 1; the observations sum to
    //n_code+n_phase, code and phase each one)
    std::string system_json;
    {
        static const char *keys[3]={"G","E","C"};
        for(int k=0;k<3;k++)
        {
            if(res.n_obs_sys[k]<=0)continue;
            if(!system_json.empty())system_json+=", ";
            char buf[128];
            std::snprintf(buf,sizeof buf,"\"%s\": {\"satellites\": %ld, \"observations\": %ld}",
                          keys[k],res.n_sats_sys[k],res.n_obs_sys[k]);
            system_json+=buf;
        }
    }
    if(res.isb_galileo!=0.0)addf(isb_json,", \"isb_galileo\": %.6f",res.isb_galileo);
    if(res.isb_beidou!=0.0)addf(isb_json,", \"isb_beidou\": %.6f",res.isb_beidou);
    if(res.isb_qzss!=0.0)addf(isb_json,", \"isb_qzss\": %.6f",res.isb_qzss);
    //(what the result was made with and without: degraded (no antenna file
    //or GPT3 grid: such a result never replaces a whole one), the antenna
    //file's own week and the products' antenna model, the receiver antenna
    //as applied and the bands that stood in for missing ones, the satellites
    //left out and why, a start from the codes, the arcs begun anew)
    {
        auto list=[](const std::vector<std::string> &v)
        {
            std::string s;
            for(size_t i=0;i<v.size();i++)s+=std::string(i?", ":"")+"\""+v[i]+"\"";
            return s;
        };
        addf(isb_json,", \"degraded\": [%s], \"antex_week\": %d, \"products_pcv\": %s",degraded_json.c_str(),
             have_antex?antex.week():0,json_string(clk.pcv_model()).c_str());
        addf(isb_json,", \"antenna_used\": %s, \"antenna_bands\": {%s}",
             json_string(antenna_applied?opts.receiver_antenna:std::string()).c_str(),rx_bands_json.c_str());
        addf(isb_json,", \"left_out\": {\"no_antenna\": [%s], \"no_band\": [%s], \"bad_orbit\": [%s]}",
             list(res.left_out_no_antex).c_str(),list(res.left_out_no_band).c_str(),list(res.left_out_bad_orbit).c_str());
        addf(isb_json,", \"approx_from_codes\": %s, \"turn_splits\": %d, \"dropped_arcs\": %d",
             res.approx_from_codes?"true":"false",res.turn_splits,res.dropped_arcs);
    }
    //(the data's first and last epochs (GPS time, seconds aside): the tab
    //tells from the last which near-real-time run observes all of the data,
    //its first 24 hours reaching past it, to process the day again once
    //when that run is out)
    if(!epochs.empty())
    {
        auto stamp=[](const PppEpoch &e)
        {
            int y=0,mo=0,d=0,h=0,mi=0;
            double s=0;
            calendar_from_gps_time(e.week,e.tow,y,mo,d,h,mi,s);
            char b[32];
            std::snprintf(b,sizeof b,"%04d-%02d-%02dT%02d:%02d:%02d",y,mo,d,h,mi,(int)s);
            return std::string(b);
        };
        addf(isb_json,", \"first_epoch\": \"%s\", \"last_epoch\": \"%s\"",
             stamp(epochs.front()).c_str(),stamp(epochs.back()).c_str());
    }
    //(a near-real-time run's account: when it is observed until, the data's
    //own last epoch (before the cut: the tab's test of a run observing all of
    //it), the window on its predicted part (predicted_window_hours, null
    //with --allow-predicted's no limit), the hours kept on its observed and
    //its predicted products (and how far past the observed end the last
    //kept epoch is), what was left out; and the day's "provisional"
    //reasons, for the time series and the tab's processing again)
    if(runs_set)
    {
        char win[32];
        if(allow_predicted)std::snprintf(win,sizeof win,"null");
        else std::snprintf(win,sizeof win,"%.2f",predicted_hours);
        addf(isb_json,", \"nrt\": {\"run\": %s, \"observed_until\": \"%s\", \"data_last_epoch\": \"%s\", "
                      "\"predicted_window_hours\": %s, \"hours_observed\": %.2f, \"hours_predicted\": %.2f, "
                      "\"predicted_past_end_hours\": %.2f, \"all_predicted\": %s, "
                      "\"predicted_share\": %.3f, \"less_sure\": %s, \"arcs_broken_at_observed_end\": %d, "
                      "\"epochs_left_out\": %ld, \"hours_left_out\": %.2f, \"hours_kept\": %.2f, "
                      "\"more_than_half_left_out\": %s, \"allow_predicted\": %s}",
             json_string(product_run_stamp(sp3_path)).c_str(),iso_of(observed_until).c_str(),iso_of(data_last_s).c_str(),
             win,nrt_win.hours_observed,nrt_win.hours_predicted,nrt_win.past_end_h,
             nrt_win.all_predicted?"true":"false",
             nrt_win.predicted_share,nrt_win.less_sure?"true":"false",arcs_broken,
             nrt_cut.left_out,nrt_cut.hours_left_out,nrt_cut.hours_kept,
             nrt_cut.more_than_half?"true":"false",allow_predicted?"true":"false");
        if(!nrt_note.empty())addf(isb_json,", \"provisional\": [%s]",json_string(nrt_note).c_str());
    }
    std::string j="{";
    addf(j,"\"solution\": {\"xyz\": [%.6f, %.6f, %.6f], \"sigma_enu\": [%.6f, %.6f, %.6f], ",
         res.xyz[0],res.xyz[1],res.xyz[2],sig_enu[0],sig_enu[1],sig_enu[2]);
    //(what sigma_enu is: "blocks", the residuals' own effect on the position
    //in blocks of sigma_block_minutes (sigma_blocks of them: the jackknife
    //over them, sigma_blocks_plain of them by their plain sum, their
    //leave-it-out system singular); "larger", for a session of fewer blocks
    //than sigma_blocks_needed (their jackknife too uncertain alone: nought
    //for one block), the larger of it and the formal one times sqrt(k), east,
    //north and up each; "residual k", the formal one times sqrt(k) (the
    //sigma before 8 Dec 2026); "formal".
    //All three beside it whichever it is: sigma_formal_enu, sigma_k_enu
    //(sigma_scale is the day's residual k), sigma_blocks_enu; and the day's
    //mean wet delay's sigma, of sigma_enu's kind and formal)
    addf(j,"\"sigma_kind\": \"%s\", ",sigma_kind);
    if(opts.sigma_block>0)
        addf(j,"\"sigma_block_minutes\": %.0f, \"sigma_blocks\": %d, \"sigma_blocks_plain\": %d, \"sigma_blocks_needed\": %d, ",
             opts.sigma_block/60.0,res.n_blocks,res.n_blocks_plain,ppp_min_sigma_blocks);
    addf(j,"\"sigma_scale\": %.3f, \"sigma_formal_enu\": [%.6f, %.6f, %.6f], \"sigma_k_enu\": [%.6f, %.6f, %.6f], "
           "\"sigma_blocks_enu\": [%.6f, %.6f, %.6f], \"wet_sigma\": %.6f, \"wet_sigma_formal\": %.6f, ",
         res.residual_k,sig_formal[0],sig_formal[1],sig_formal[2],sig_k[0],sig_k[1],sig_k[2],
         sig_blocks[0],sig_blocks[1],sig_blocks[2],wet_sigma,res.wet_sigma_formal);
    addf(j,"\"date\": \"%04d-%02d-%02d\", \"station\": %s, \"n_epochs\": %ld, \"n_arcs\": %ld, "
            "\"n_arcs_used\": %ld, \"n_rejected\": %ld, \"iterations\": %d, \"sigma0\": %.6f, "
            "\"rms_code\": %.6f, \"rms_phase\": %.6f, \"wet\": %.6f, \"grad_n\": %.6f, \"grad_e\": %.6f},",
         year,month,dom,json_string(station).c_str(),res.n_epochs,res.n_arcs,res.n_arcs_used,
         res.n_rejected,res.iterations,res.sigma0,res.rms_code,res.rms_phase,
         res.wet,res.grad_n,res.grad_e);
    //(ambiguity resolution's account, when it was asked for: "fixed" or
    //"float" (and why), the wide and narrow lanes fixed, the search's ratio
    //and success rate, per system, the wide-lane groups, and the float
    //beside the fixed)
    if(ar)
    {
        const PppArResult &A=res.ar;
        //(the float's sigmas, of the result's kind (its block covariance,
        //its formal one times its own k, or the formal one), and the formal
        //and k ones beside)
        double fe[3]={0,0,0},fe_formal[3]={0,0,0},fe_k[3]={0,0,0};
        {
            double flat=0,flon=0,fh=0;
            ecef_to_lla(A.float_xyz[0],A.float_xyz[1],A.float_xyz[2],flat,flon,fh);
            double ue[3],un[3],uu[3];
            enu_vectors(flat,flon,ue,un,uu);
            const double *Rr[3]={ue,un,uu};
            for(int i=0;i<3;i++)
            {
                double s=0,sb=0;
                for(int p=0;p<3;p++)
                    for(int q=0;q<3;q++)
                    {
                        s+=Rr[i][p]*A.float_cov_xyz[p][q]*Rr[i][q];
                        sb+=Rr[i][p]*A.float_cov_blocks_xyz[p][q]*Rr[i][q];
                    }
                fe_formal[i]=std::sqrt(std::fabs(s));
                fe_k[i]=std::sqrt(std::fabs(s)*std::max(1.0,A.k_float_sigma));
                fe[i]=(res.sigma_kind==2)?std::sqrt(std::fabs(sb)):
                      ((res.sigma_kind==3)?std::max(std::sqrt(std::fabs(sb)),fe_k[i]):((res.sigma_kind==1)?fe_k[i]:fe_formal[i]));
            }
        }
        addf(j,"\"ar\": {\"state\": \"%s\", \"why\": %s, \"detail\": %s, \"wide_lanes\": %d, \"narrow_lanes\": %d, "
                "\"candidates\": %d, \"single_differences\": %d, \"arcs\": %d, \"eligible\": %d, "
                "\"ratio\": %.3f, \"success\": %.6f, \"k\": %.3f, \"dropped\": %d, \"rounds\": %d, \"rejected\": %d, \"split\": %d, ",
             A.fixed?"fixed":"float",json_string(A.why).c_str(),json_string(A.detail).c_str(),A.wl_fixed,A.nl_fixed,A.candidates,A.sd,
             A.arcs,A.eligible,A.ratio,A.success,A.k,A.dropped,A.rounds,A.rejected,A.split);
        addf(j,"\"system\": {");
        {
            static const char *keys[3]={"G","E","C"};
            bool first=true;
            for(int k=0;k<3;k++)
            {
                const PppArSystem &s=A.sys[k];
                if(s.arcs<=0)continue;
                addf(j,"%s\"%s\": {\"arcs\": %d, \"eligible\": %d, \"wide_lanes\": %d, \"single_differences\": %d, "
                        "\"candidates\": %d, \"narrow_lanes\": %d}",
                     first?"":", ",keys[k],s.arcs,s.eligible,s.wl_fixed,s.sd,s.candidates,s.nl_fixed);
                first=false;
            }
        }
        addf(j,"}, \"groups\": [");
        for(size_t g=0;g<A.group_name.size();g++)
            addf(j,"%s{\"name\": %s, \"fraction\": %.4f, \"arcs\": %d}",g?", ":"",
                 json_string(A.group_name[g]).c_str(),
                 std::isfinite(A.group_frac[g])?A.group_frac[g]:0.0,A.group_arcs[g]);
        addf(j,"], \"joined\": [");
        for(size_t g=0;g<A.joined.size();g++)addf(j,"%s%s",g?", ":"",json_string(A.joined[g]).c_str());
        addf(j,"], \"float_xyz\": [%.6f, %.6f, %.6f], \"float_sigma_enu\": [%.6f, %.6f, %.6f], "
                "\"float_sigma_formal_enu\": [%.6f, %.6f, %.6f], \"float_sigma_k_enu\": [%.6f, %.6f, %.6f], "
                "\"fixed_minus_float_enu_mm\": [%.2f, %.2f, %.2f], \"sigma0_float\": %.6f, \"sigma0_fixed\": %.6f, "
                "\"max_sd_residual\": %.4f},",
             A.float_xyz[0],A.float_xyz[1],A.float_xyz[2],fe[0],fe[1],fe[2],
             fe_formal[0],fe_formal[1],fe_formal[2],fe_k[0],fe_k[1],fe_k[2],
             A.fixed_minus_float_enu[0]*1e3,A.fixed_minus_float_enu[1]*1e3,A.fixed_minus_float_enu[2]*1e3,
             A.sigma0_float,A.sigma0_fixed,A.max_sd_residual);
    }
    //(bia: the code biases' file when its OSBs were applied, else empty;
    //sp3_merged: the neighbouring days' orbit files merged around the day's)
    std::string merged_json;
    for(const std::string &p:sp3_neighbours)
    {
        if(!merged_json.empty())merged_json+=", ";
        merged_json+=json_string(p);
    }
    addf(j,"\"extra\": {\"year\": %d, \"doy\": %d, \"frame\": \"%s\", \"marker_xyz\": [%.6f, %.6f, %.6f], "
            "\"antenna\": %s, \"delta_hen\": [%.6f, %.6f, %.6f], \"set\": %s, "
            "\"sp3\": %s, \"sp3_merged\": [%s], \"clk\": %s, \"erp\": %s, \"bia\": %s, \"antex\": %s, \"gpt3\": %s, \"build\": %s, "
            "\"systems\": [%s], \"system\": {%s}%s}",
         year,doy,antenna_applied?"arp":"apc",marker_xyz[0],marker_xyz[1],marker_xyz[2],
         json_string(antenna).c_str(),delta[0],delta[1],delta[2],json_string(set_name).c_str(),
         json_string(sp3_path).c_str(),merged_json.c_str(),json_string(clk_path).c_str(),
         json_string(erp_path).c_str(),json_string(have_bia?bia_path:std::string()).c_str(),
         json_string(antex_path).c_str(),
         json_string(gpt3_path).c_str(),json_string(build_summary()).c_str(),
         systems_json.c_str(),system_json.c_str(),
         (isb_json+(dcb_used?", \"bia_dsb\": "+json_string(dcb_path):std::string())).c_str());
    //(New Zealand's datums, at the day's mean epoch)
    j+=", \"datums\": "+datums_json;
    //(what it was made from (ppp_fingerprint.h): a run with the same keeps it)
    j+=",\n\"fingerprint\": "+fp.json()+"}\n";

    std::error_code ec;
    std::filesystem::create_directories(out,ec);
    if(ec)
    {
        std::fprintf(stderr,"run: can't make %s: %s\n",out.c_str(),ec.message().c_str());
        return 1;
    }
    //(the day's RESULT_YYYYDDD.json is the best result: a better tier, or a
    //newer run of the same, replaces it and the earlier one is kept beside it
    //under its own set and run (this morning's near-real-time solution isn't
    //lost when the rapid one arrives); a worse one (an explicit --set of a
    //lower tier) is kept beside the day's instead; the same set and run is
    //the day processed again and replaces it)
    std::string file,archived;
    {
        std::string serr;
        if(!product_store_result(out,year,doy,j,set_name,product_run_stamp(sp3_path),file,archived,serr))
        {
            std::fprintf(stderr,"run: %s\n",serr.c_str());
            return 1;
        }
        if(!archived.empty())
            std::printf("  the earlier result is kept as %s\n",archived.c_str());
        char name[32];
        std::snprintf(name,sizeof name,"RESULT_%04d%03d.json",year,doy);
        if(std::filesystem::path(file).filename().string()!=name)
            std::printf("  the day's %s is a better result and stays; this one is kept as %s\n",
                        name,file.c_str());
    }

    //(the products this set supersedes, removed now that it is whole: the
    //day's near-real-time files once the rapid set is in, its rapid ones
    //once the final is, and the older runs of a near-real-time set.
    //--keep-superseded keeps them; anything that isn't a lower tier or an
    //older run of this centre (the antenna file, the GPT3 grid, other
    //centres' files, results) is never touched)
    {
        std::string serr;
        const std::function<void(const std::string&)> slog=[](const std::string &m)
        {
            std::printf("  %s\n",m.c_str());
        };
        product_remove_superseded(set,year,doy,cache,serr,slog,product_run_stamp(sp3_path));
        if(!serr.empty())std::printf("  products: %s\n",serr.c_str());
    }

    //(the day's summary, always on stdout)
    std::printf("\nepochs %ld  arcs %ld (used %ld)  rejected %ld  iterations %d\n",
                res.n_epochs,res.n_arcs,res.n_arcs_used,res.n_rejected,res.iterations);
    //(each constellation in the day's observations, with its inter-system
    //bias: its receiver clock less GPS's, when the engine estimated one)
    static const char *system_names[3]={"GPS (QZSS)","Galileo","BeiDou-3"};
    for(int k=0;k<3;k++)
    {
        if(!has_sys[k])continue;
        std::printf("%-10s %6ld epochs %8ld observations",system_names[k],n_ep[k],n_obs[k]);
        if(k==1)std::printf("  isb %+.4f m",res.isb_galileo);
        if(k==2)std::printf("  isb %+.4f m",res.isb_beidou);
        std::printf("\n");
    }
    std::printf("sigma0 %.4f  rms code %.4f m  rms phase %.4f m  (code %ld, phase %ld)\n",
                res.sigma0,res.rms_code,res.rms_phase,res.n_code,res.n_phase);
    std::printf("wet delay %.4f m  grad_n %.4f m  grad_e %.4f m\n",res.wet,res.grad_n,res.grad_e);
    if(ar)
    {
        const PppArResult &A=res.ar;
        static const char *names[3]={"GPS","Galileo","BeiDou-3"};
        std::string per;
        for(int k=0;k<3;k++)
        {
            if(A.sys[k].arcs<=0)continue;
            char b[96];
            std::snprintf(b,sizeof b,"%s%s %d/%d",per.empty()?"":", ",names[k],A.sys[k].nl_fixed,A.sys[k].sd);
            per+=b;
        }
        if(A.fixed)
            std::printf("ambiguities FIXED: narrow lanes %d of %d single differences (%s), wide lanes %d of %d arcs, "
                        "ratio %.1f, success %.6f; fixed - float E %+.1f N %+.1f U %+.1f mm\n",
                        A.nl_fixed,A.sd,per.c_str(),A.wl_fixed,A.eligible,A.ratio,A.success,
                        A.fixed_minus_float_enu[0]*1e3,A.fixed_minus_float_enu[1]*1e3,A.fixed_minus_float_enu[2]*1e3);
        else
            std::printf("ambiguities float: %s (wide lanes %d of %d arcs, %d single differences)\n",
                        A.why.c_str(),A.wl_fixed,A.eligible,A.sd);
    }
    std::printf("xyz %.4f %.4f %.4f m (ECEF)\n",res.xyz[0],res.xyz[1],res.xyz[2]);
    std::printf("sigma E %.2f mm  N %.2f mm  U %.2f mm",sig_enu[0]*1e3,sig_enu[1]*1e3,sig_enu[2]*1e3);
    if(res.sigma_kind==2)
        std::printf("  (the day's own: its residuals' effect in %d %.0f-minute blocks; not the products' day-to-day errors)\n",
                    res.n_blocks,opts.sigma_block/60.0);
    else if(res.sigma_kind==3)
        std::printf("  (the larger, east, north and up each, of the session's own in %d %.0f-minute block%s, too few for it "
                    "alone (%d or more), and the formal sigma times the residual k)\n",
                    res.n_blocks,opts.sigma_block/60.0,(res.n_blocks==1)?"":"s",ppp_min_sigma_blocks);
    else std::printf("  (%s)\n",(res.sigma_kind==1)?"the formal sigma times the residual k":"formal");
    std::printf("  beside it: formal E %.2f N %.2f U %.2f mm, times sqrt(k %.1f) E %.2f N %.2f U %.2f mm, "
                "blocks E %.2f N %.2f U %.2f mm; wet delay sigma %.2f mm (formal %.2f)\n",
                sig_formal[0]*1e3,sig_formal[1]*1e3,sig_formal[2]*1e3,res.residual_k,sig_k[0]*1e3,sig_k[1]*1e3,
                sig_k[2]*1e3,sig_blocks[0]*1e3,sig_blocks[1]*1e3,sig_blocks[2]*1e3,wet_sigma*1e3,
                res.wet_sigma_formal*1e3);
    if(antenna_applied)
        std::printf("the position is the antenna reference point (the antenna \"%s\" was applied from %s)\n",
                    opts.receiver_antenna.c_str(),antex_path.c_str());
    else
        std::printf("the position is the antenna phase centre (no ANTEX receiver antenna was applied)\n");
    std::printf("the marker is the RINEX delta H/E/N (%.4f %.4f %.4f m) below it: xyz %.4f %.4f %.4f m\n",
                delta[0],delta[1],delta[2],marker_xyz[0],marker_xyz[1],marker_xyz[2]);
    std::printf("ITRF2020 at the day's mean epoch, %s UTC\n",datum_epoch_text(mjd_mean).c_str());
    std::printf("%s",datum_summary.c_str());
    std::printf("written %s\n",file.c_str());
    step(kv("kind","write")+"state=ok "+kv("path",file));
    if(json)std::printf("%s",j.c_str());
    return 0;
}

// ---------------------------------------------------------------- sources

//(the built-in sources list, as gnss_ppp writes it to CACHE/sources.conf on
//first use: the GUI's Restore defaults asks for it, so the GUI shows this
//program's own list and the two can't drift apart)
static int run_sources(int argc,char **argv)
{
    bool defaults=false;
    for(int i=2;i<argc;i++)
    {
        const std::string a=argv[i];
        if(a=="--defaults")defaults=true;
        else{usage();return 1;}
    }
    if(!defaults)
    {
        std::fprintf(stderr,"sources: --defaults is needed\n");
        return 1;
    }
    std::printf("%s",Sources::defaults().text().c_str());
    std::fflush(stdout);
    return 0;
}

int main(int argc,char **argv)
{
    if(argc<2)
    {
        usage();
        return 1;
    }
    const std::string cmd=argv[1];
#ifdef _WIN32
    kill_children_with_me();
#endif
    if(cmd=="fetch")return run_fetch(argc,argv);
    if(cmd=="run")return run_day(argc,argv);
    if(cmd=="check")return run_check(argc,argv);
    if(cmd=="sources")return run_sources(argc,argv);
    usage();
    return 1;
}
