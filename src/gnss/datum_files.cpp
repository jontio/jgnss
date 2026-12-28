//The datum files (P3 datums): LINZ's deformation model and NZGeoid2016 in
//the products' cache, fetched once through the programme's sources (kinds
//DEFMODEL and GEOID), and whether their sources have newer copies. Kept
//apart from datum.cpp's conversions, which need no network and no products,
//so the GUI links those alone (gui/CMakeLists.txt). Declared in datum.h.

#include "datum.h"
#include "datums.h"
#include "bias_fetch.h"
#include "product_check.h"
#include "products.h"
#include "sources.h"

#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <limits>
#include <map>
#include <sstream>

namespace gnss {

namespace {

const double kNaN=std::numeric_limits<double>::quiet_NaN();

//(datum.cpp's own small helpers, as they are there)
std::string trimmed(const std::string &s)
{
    const size_t a=s.find_first_not_of(" \t\r\n");
    if(a==std::string::npos)return std::string();
    const size_t b=s.find_last_not_of(" \t\r\n");
    return s.substr(a,b-a+1);
}

std::string lower(std::string s)
{
    for(char &c:s)c=(char)std::tolower((unsigned char)c);
    return s;
}

int days_in_month(int y,int m)
{
    static const int ml[12]={31,28,31,30,31,30,31,31,30,31,30,31};
    const bool leap=((y%4==0)&&((y%100!=0)||(y%400==0)));
    return (m==2&&leap)?29:ml[m-1];
}

}

// ------------------------------------------------------------------- files

std::string datum_file_name(const char *kind)
{
    return datum_url_file_name(product_get_sources().urls(kind,"any","",0,0,0,0));
}

bool datum_fetch(const char *kind,const std::string &cache,std::string &path,std::string &err,
                 const std::function<void(const std::string&)> &log)
{
    const std::string name=datum_file_name(kind);
    if(name.empty())
    {
        err=std::string("no source for ")+kind+": add one under Sources";
        return false;
    }
    return product_fetch_static(kind,cache+"/datum",name,path,err,log);
}

namespace {

//(a kind's file fetched once and loaded. A download is kept only when it
//loads (product_fetch_static reads it first); a cached copy that doesn't
//load (damaged since, or kept by an older version) is set aside as
//NAME.bad, said, and fetched again once, rather than kept and called
//current)
template<class T>
bool load_kind(const char *kind,const char *what,const std::string &cache,T &thing,std::string &path,
               std::string &err,const std::function<void(const std::string&)> &log)
{
    const std::string name=datum_file_name(kind);
    std::error_code ec;
    const bool had=!name.empty()&&std::filesystem::is_regular_file(cache+"/datum/"+name,ec);
    if(!datum_fetch(kind,cache,path,err,log))return false;
    std::string lerr;
    if(thing.load(path,lerr))return true;
    if(!had)
    {
        err=std::string(what)+" "+path+" doesn't load: "+lerr;
        std::filesystem::remove(path,ec);
        return false;
    }
    if(!product_static_damaged(kind,cache+"/datum",name,lerr,path,err,log))
    {
        err=std::string(what)+" "+name+" in the cache doesn't load ("+lerr+") and can't be had again: "+err;
        return false;
    }
    std::string lerr2;
    if(!thing.load(path,lerr2))
    {
        err=std::string(what)+" "+path+" doesn't load: "+lerr2;
        return false;
    }
    return true;
}

}

bool datum_load_model(const std::string &cache,DeformationModel &model,std::string &path,std::string &err,
                      const std::function<void(const std::string&)> &log)
{
    return load_kind("DEFMODEL","the deformation model",cache,model,path,err,log);
}

bool datum_load_geoid(const std::string &cache,GeoidGrid &geoid,std::string &path,std::string &err,
                      const std::function<void(const std::string&)> &log)
{
    return load_kind("GEOID","the geoid",cache,geoid,path,err,log);
}

// ------------------------------------------- the cached files, and newer ones

namespace {

std::string datum_curl()
{
    //(products.cpp's curl: GNSS_CURL (a test's stub, or the user's own)
    //else the system's, on Windows System32's by its full path)
    return curl_command();
}

//(a file's time as a UTC MJD, through the file clock's offset from the
//system clock now: C++17 has no clock_cast)
double file_mjd(const std::string &path)
{
    std::error_code ec;
    const auto ft=std::filesystem::last_write_time(path,ec);
    if(ec)return kNaN;
    const auto sys=std::chrono::system_clock::now()+
        std::chrono::duration_cast<std::chrono::system_clock::duration>(ft-std::filesystem::file_time_type::clock::now());
    const double unix_s=std::chrono::duration<double>(sys.time_since_epoch()).count();
    return 40587.0+unix_s/86400.0;
}

std::string day_text(double mjd)
{
    if(!std::isfinite(mjd))return "an unknown date";
    static const char *months[12]={"Jan","Feb","Mar","Apr","May","Jun","Jul","Aug","Sep","Oct","Nov","Dec"};
    int y=0,mo=0,d=0,h=0,mi=0;
    double s=0;
    datum_calendar(mjd,y,mo,d,h,mi,s);
    char b[32];
    std::snprintf(b,sizeof b,"%d %s %d",d,months[(mo>=1&&mo<=12)?mo-1:0],y);
    return b;
}

//(an instant to the minute, UTC said: the cached copy's download)
std::string when_text(double mjd)
{
    if(!std::isfinite(mjd))return "at an unknown time";
    int y=0,mo=0,d=0,h=0,mi=0;
    double s=0;
    datum_calendar(mjd,y,mo,d,h,mi,s);
    char b[24];
    std::snprintf(b,sizeof b," %02d:%02d UTC",h,mi);
    return day_text(mjd)+b;
}

std::string size_text(long long bytes)
{
    char b[32];
    if(bytes>=1000000)std::snprintf(b,sizeof b,"%.1f MB",bytes/1e6);
    else if(bytes>=1000)std::snprintf(b,sizeof b,"%.0f kB",bytes/1e3);
    else std::snprintf(b,sizeof b,"%lld bytes",bytes);
    return b;
}

//(the last response's status and headers in a curl -D dump: the one after
//the redirects)
struct HttpHead
{
    int status=0;
    std::map<std::string,std::string> fields;
};

HttpHead last_head(const std::string &dump)
{
    HttpHead r;
    std::istringstream in(dump);
    std::string line;
    while(std::getline(in,line))
    {
        if(!line.empty()&&line.back()=='\r')line.pop_back();
        if(line.compare(0,5,"HTTP/")==0)
        {
            r=HttpHead();
            const size_t sp=line.find(' ');
            if(sp!=std::string::npos)r.status=std::atoi(line.c_str()+sp+1);
            continue;
        }
        const size_t c=line.find(':');
        if((c==std::string::npos)||(r.status==0))continue;
        r.fields[lower(trimmed(line.substr(0,c)))]=trimmed(line.substr(c+1));
    }
    return r;
}

//(what a source says about its file without sending it: a local path's
//size and time; a URL's last response to a one-byte ranged GET (206 with
//Content-Range's total, or a 200 whose body curl stops at a megabyte))
bool ask_source(const std::string &url,DatumFileState &st)
{
    std::error_code ec;
    if(url.find("://")==std::string::npos)
    {
        if(!std::filesystem::is_regular_file(url,ec))
        {
            st.error="no file "+url;
            return false;
        }
        st.server_bytes=(long long)std::filesystem::file_size(url,ec);
        st.server_date=file_mjd(url);
        return true;
    }
#ifdef _WIN32
    const char *null_out="NUL";
#else
    const char *null_out="/dev/null";
#endif
    const std::vector<std::string> args={datum_curl(),"-sS","-L","-r","0-0","--connect-timeout","30",
        "--max-time","60","--max-filesize","1000000","-D","-","-o",null_out,url};
    std::string out;
    int rc=0;
    if(!bias_run_capture(args,out,rc))
    {
        st.error=std::string("can't run ")+datum_curl();
        return false;
    }
    const HttpHead h=last_head(out);
    //(63: the size over --max-filesize, a server that sent the whole file
    //rather than the byte: its headers were read)
    if(((rc!=0)&&(rc!=63))||((h.status!=200)&&(h.status!=206)))
    {
        st.error=(h.status>0)?"the server answered "+std::to_string(h.status)
                             :"no answer (curl's code "+std::to_string(rc)+")";
        return false;
    }
    const auto get=[&](const char *k)->std::string
    {
        const auto it=h.fields.find(k);
        return (it==h.fields.end())?std::string():it->second;
    };
    const std::string range=get("content-range");
    const size_t slash=range.find('/');
    if((h.status==206)&&(slash!=std::string::npos))
        st.server_bytes=std::atoll(range.c_str()+slash+1);
    else if(h.status==200&&!get("content-length").empty())
        st.server_bytes=std::atoll(get("content-length").c_str());
    double d=kNaN;
    if(datum_http_date(get("last-modified"),d))st.server_date=d;
    st.server_etag=get("etag");
    return true;
}

}

bool datum_http_date(const std::string &text,double &mjd)
{
    //("Sun, 12 Jan 2020 19:06:33 GMT", RFC 7231's preferred form)
    char wd[8]={0},mon[8]={0},zone[8]={0};
    int d=0,y=0,h=0,mi=0,s=0;
    if(std::sscanf(text.c_str(),"%3s, %d %3s %d %d:%d:%d %3s",wd,&d,mon,&y,&h,&mi,&s,zone)!=8)return false;
    static const char *months[12]={"Jan","Feb","Mar","Apr","May","Jun","Jul","Aug","Sep","Oct","Nov","Dec"};
    int m=0;
    for(int i=0;i<12;i++)if(std::strcmp(mon,months[i])==0)m=i+1;
    if(m==0||y<1970||y>2200||d<1||d>days_in_month(y,m)||h>23||mi>59||s>60||std::strcmp(zone,"GMT")!=0)
        return false;
    mjd=datum_mjd(y,m,d,h,mi,s);
    return true;
}

const char *datum_freshness_name(DatumFreshness f)
{
    switch(f)
    {
    case DatumFreshness::NotCached:return "not-cached";
    case DatumFreshness::Current:return "current";
    case DatumFreshness::Newer:return "newer";
    case DatumFreshness::Unknown:break;
    }
    return "unknown";
}

namespace {

//(a file's cached copy: KIND's file cached as NAME, URLS its sources)
DatumFileState file_state(const std::string &kind,const std::string &name,const std::vector<std::string> &u,
                          const std::string &cache)
{
    DatumFileState st;
    st.kind=kind;
    st.name=name;
    if(!u.empty())st.source=u.front();
    if(st.name.empty()||(u.empty()&&(kind=="GRID")))
    {
        st.verdict=std::string("no source for ")+kind+": add one under Sources";
        return st;
    }
    st.path=cache+"/datum/"+st.name;
    std::error_code ec;
    st.cached=std::filesystem::is_regular_file(st.path,ec);
    if(st.cached)
    {
        st.bytes=(long long)std::filesystem::file_size(st.path,ec);
        st.fetched=file_mjd(st.path);
        st.verdict="in the cache: "+size_text(st.bytes)+", downloaded "+when_text(st.fetched);
    }
    else
    {
        st.freshness=DatumFreshness::NotCached;
        st.verdict="not downloaded yet: it's fetched when a result first needs it";
    }
    return st;
}

//(and its sources asked in turn until one answers)
DatumFileState file_check(const std::string &kind,const std::string &name,const std::vector<std::string> &urls,
                          const std::string &cache)
{
    DatumFileState st=file_state(kind,name,urls,cache);
    if(st.name.empty()||st.source.empty())return st;
    st.asked=true;
    std::string errors;
    for(const std::string &url:urls)
    {
        DatumFileState t=st;
        if(ask_source(url,t))
        {
            t.answered=true;
            t.url=url;
            t.error.clear();
            st=t;
            break;
        }
        if(!errors.empty())errors+="; ";
        errors+=url+": "+t.error;
    }
    //(the server's date, its UTC day, said: Settings, Datums shows this as
    //it is, where every other day is UTC's (9 Dec 2026))
    const std::string theirs=st.answered
        ?(st.server_bytes>=0?size_text(st.server_bytes):std::string("its size not said"))+", dated "+day_text(st.server_date)+
          (std::isfinite(st.server_date)?" UTC":"")
        :std::string();
    if(!st.answered)
    {
        st.error=errors.empty()?std::string("no source to ask"):errors;
        if(st.cached)st.freshness=DatumFreshness::Unknown;
        st.verdict="couldn't ask the source ("+st.error+")";
        return st;
    }
    if(!st.cached)
    {
        st.freshness=DatumFreshness::NotCached;
        st.verdict="not downloaded yet; the source has it ("+theirs+")";
        return st;
    }
    //(a different size, or a copy the server dated after ours was written:
    //an hour's slack for clocks)
    const bool resized=(st.server_bytes>=0)&&(st.server_bytes!=st.bytes);
    const bool later=std::isfinite(st.server_date)&&std::isfinite(st.fetched)&&(st.server_date>st.fetched+1.0/24.0);
    if(resized||later)
    {
        st.freshness=DatumFreshness::Newer;
        st.verdict="the source has a newer copy ("+theirs+"); the cached one ("+size_text(st.bytes)+
                   ") was downloaded "+when_text(st.fetched);
        return st;
    }
    st.freshness=DatumFreshness::Current;
    st.verdict="the cached copy is the source's ("+theirs+")";
    return st;
}

}

DatumFileState datum_file_state(const char *kind,const std::string &cache)
{
    const std::string name=datum_file_name(kind);
    return file_state(kind,name,product_get_sources().urls(kind,"any",name,0,0,0,0),cache);
}

DatumFileState datum_check(const char *kind,const std::string &cache)
{
    const std::string name=datum_file_name(kind);
    return file_check(kind,name,product_get_sources().urls(kind,"any",name,0,0,0,0),cache);
}

namespace {

//(a file fetched again into CACHE/datum, by FETCH into a folder of its own
//first: the cached copy is replaced only once the new one is whole and
//LOADS)
bool refetch_file(const std::string &name,const std::string &cache,std::string &path,std::string &err,
                  const std::function<bool(const std::string &dir,std::string &fresh,std::string &err)> &fetch,
                  const std::function<bool(const std::string &fresh,std::string &err)> &loads_ok)
{
    const std::string dir=cache+"/datum/new";
    std::error_code ec;
    std::filesystem::remove(dir+"/"+name,ec);
    std::string fresh;
    if(!fetch(dir,fresh,err))
    {
        err="the new copy can't be had whole ("+err+"): the cached one is kept";
        std::filesystem::remove_all(dir,ec);
        return false;
    }
    std::string lerr;
    const bool loads=loads_ok(fresh,lerr);
    if(!loads)
    {
        err="the new copy doesn't load ("+lerr+"): the cached one is kept";
        std::filesystem::remove_all(dir,ec);
        return false;
    }
    path=cache+"/datum/"+name;
    std::filesystem::remove(path,ec);
    std::filesystem::rename(fresh,path,ec);
    if(ec)
    {
        err="can't put the new copy in place: "+ec.message();
        return false;
    }
    std::filesystem::remove_all(dir,ec);
    return true;
}

}

bool datum_refetch(const char *kind,const std::string &cache,std::string &path,std::string &err,
                   const std::function<void(const std::string&)> &log)
{
    const std::string name=datum_file_name(kind);
    if(name.empty())
    {
        err=std::string("no source for ")+kind+": add one under Sources";
        return false;
    }
    //(into a folder of its own first: the cached copy stays until the new
    //one is whole and loads)
    const std::string dir=cache+"/datum/new";
    std::error_code ec;
    std::filesystem::remove(dir+"/"+name,ec);
    std::string fresh;
    if(!product_fetch_static(kind,dir,name,fresh,err,log))
    {
        //(a download that doesn't load never reaches even dir/new now)
        err="the new copy can't be had whole ("+err+"): the cached one is kept";
        std::filesystem::remove_all(dir,ec);
        return false;
    }
    std::string lerr;
    bool loads=false;
    if(std::string(kind)=="DEFMODEL")
    {
        DeformationModel m;
        loads=m.load(fresh,lerr);
    }
    else
    {
        GeoidGrid g;
        loads=g.load(fresh,lerr);
    }
    if(!loads)
    {
        err="the new copy doesn't load ("+lerr+"): the cached one is kept";
        std::filesystem::remove_all(dir,ec);
        return false;
    }
    path=cache+"/datum/"+name;
    std::filesystem::remove(path,ec);
    std::filesystem::rename(fresh,path,ec);
    if(ec)
    {
        err="can't put the new copy in place: "+ec.message();
        return false;
    }
    std::filesystem::remove_all(dir,ec);
    return true;
}

// ------------------------------------------------- the framework's files

namespace {

//(the GRID rules one file's fetch tries: those whose SET is the file's id
//(an agency's own copy, a local path), then those for any set (the PROJ
//CDN's {file}), each in the list's order; relabelled "any" for the
//products' fetch, which takes those)
Sources grid_sources(const DatumFileDef &f)
{
    Sources s=product_get_sources();
    std::vector<SourceRule> own,any;
    for(const SourceRule &r:s.rules())
    {
        if(r.kind!="GRID")continue;
        if(r.set==f.id)own.push_back({"GRID","any",r.tmpl});
        else if(r.set=="any")any.push_back(r);
    }
    own.insert(own.end(),any.begin(),any.end());
    s.set_rules(own);
    return s;
}

std::vector<std::string> file_urls(const DatumFileDef &f)
{
    if(f.kind=="GRID")return grid_sources(f).urls("GRID","any",f.name,0,0,0,0);
    const std::string name=datum_file_name(f.kind.c_str());
    return product_get_sources().urls(f.kind,"any",name,0,0,0,0);
}

//(the products' fetch of a GRID file with its own rules in place, the
//list put back after: these programmes fetch on one thread)
bool fetch_grid(const DatumFileDef &f,const std::string &dir,std::string &path,std::string &err,
                const std::function<void(const std::string&)> &log)
{
    const Sources s=grid_sources(f);
    if(s.rules().empty())
    {
        err="no source for GRID: add one under Sources (the PROJ CDN's: GRID any https://cdn.proj.org/{file})";
        return false;
    }
    const Sources saved=product_get_sources();
    product_set_sources(s);
    const bool ok=product_fetch_static("GRID",dir,f.name,path,err,log);
    product_set_sources(saved);
    return ok;
}

}

std::string datum_file_cache_name(const DatumFileDef &f)
{
    if(f.kind=="GRID")return f.name;
    return datum_file_name(f.kind.c_str());
}

bool datum_fetch_file(const DatumFileDef &f,const std::string &cache,std::string &path,std::string &err,
                      const std::function<void(const std::string&)> &log)
{
    if(f.kind!="GRID")return datum_fetch(f.kind.c_str(),cache,path,err,log);
    return fetch_grid(f,cache+"/datum",path,err,log);
}

bool datum_load_geoid_file(const DatumFileDef &f,const std::string &cache,std::unique_ptr<GeoidSurface> &geoid,
                           std::string &path,std::string &err,const std::function<void(const std::string&)> &log)
{
    geoid=geoid_for_format(f.format);
    if(!geoid)
    {
        err=f.id+" isn't a geoid (its format is "+f.format+")";
        return false;
    }
    const std::string name=datum_file_cache_name(f);
    std::error_code ec;
    const bool had=!name.empty()&&std::filesystem::is_regular_file(cache+"/datum/"+name,ec);
    if(!datum_fetch_file(f,cache,path,err,log))
    {
        geoid.reset();
        return false;
    }
    std::string lerr;
    if(geoid->load(path,lerr))return true;
    if(!had)
    {
        err=f.what+" "+path+" doesn't load: "+lerr;
        std::filesystem::remove(path,ec);
        geoid.reset();
        return false;
    }
    //(a cached copy that doesn't load (damaged since, or kept by an older
    //version): set aside as NAME.bad, said, and fetched again once, as
    //LINZ's files are)
    std::string moved,serr;
    product_set_aside(cache+"/datum/"+name,moved,serr);
    if(log)
        log("the cached "+name+" is damaged ("+lerr+"): "+
            (moved.empty()?serr:"set aside as "+std::filesystem::path(moved).filename().string())+"; it is fetched again");
    if(!datum_fetch_file(f,cache,path,err,log))
    {
        err=f.what+" "+name+" in the cache doesn't load ("+lerr+") and can't be had again: "+err;
        geoid.reset();
        return false;
    }
    std::string lerr2;
    if(!geoid->load(path,lerr2))
    {
        err=f.what+" "+path+" doesn't load: "+lerr2;
        geoid.reset();
        return false;
    }
    return true;
}

DatumFileState datum_file_state(const DatumFileDef &f,const std::string &cache)
{
    return file_state(f.kind,datum_file_cache_name(f),file_urls(f),cache);
}

DatumFileState datum_check(const DatumFileDef &f,const std::string &cache)
{
    return file_check(f.kind,datum_file_cache_name(f),file_urls(f),cache);
}

bool datum_refetch(const DatumFileDef &f,const std::string &cache,std::string &path,std::string &err,
                   const std::function<void(const std::string&)> &log)
{
    if(f.kind!="GRID")return datum_refetch(f.kind.c_str(),cache,path,err,log);
    return refetch_file(f.name,cache,path,err,
                        [&](const std::string &dir,std::string &fresh,std::string &e){return fetch_grid(f,dir,fresh,e,log);},
                        [&](const std::string &fresh,std::string &e)
                        {
                            std::unique_ptr<GeoidSurface> g=geoid_for_format(f.format);
                            if(g)return g->load(fresh,e);
                            GeoTiff t;
                            return t.open(fresh,e);
                        });
}

}
