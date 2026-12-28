#include "product_check.h"
#include "antex.h"
#include "datum.h"
#include "erp.h"
#include "geotiff.h"
#include "gps_time.h"
#include "gpt3.h"
#include "rinex_clk.h"
#include "signal_biases.h"
#include "sp3.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <new>
#include <thread>
#include <vector>

#ifdef GNSS_HAVE_ZLIB
#include <zlib.h>
#endif

#ifdef _WIN32
#include <windows.h>
#else
#include <cerrno>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#endif

namespace gnss {

namespace {

std::string base_name(const std::string &path)
{
    const size_t s=path.find_last_of("/\\");
    return (s==std::string::npos)?path:path.substr(s+1);
}

//(the first bytes of a file, for what it plainly is)
std::string head_of(const std::string &path,size_t n)
{
    std::ifstream f(path,std::ios::binary);
    std::string s(n,'\0');
    if(!f)return std::string();
    f.read(&s[0],(std::streamsize)n);
    s.resize((size_t)f.gcount());
    return s;
}

//(an HTML or XML page where a product should be: a login page, a soft 404,
//a mirror's error page, all served with a 200)
bool looks_like_html(const std::string &head)
{
    size_t i=0;
    //(a UTF-8 byte order mark and blank space first)
    if(head.compare(0,3,"\xEF\xBB\xBF")==0)i=3;
    while(i<head.size()&&(head[i]==' '||head[i]=='\t'||head[i]=='\r'||head[i]=='\n'))i++;
    if(i>=head.size()||head[i]!='<')return false;
    std::string t;
    for(size_t k=i;k<head.size()&&k<i+16;k++)t+=(char)std::tolower((unsigned char)head[k]);
    return t.compare(0,9,"<!doctype")==0||t.compare(0,5,"<html")==0||t.compare(0,5,"<?xml")==0||
           t.compare(0,5,"<head")==0||t.compare(0,5,"<body")==0||t.compare(0,6,"<title")==0;
}

//(the span an IGS long name says, CCCCCCCCC_YYYYDDDhhmm_LEN_SMP_...: its
//start (absolute GPS seconds), its length and its sampling (s). false when
//the name isn't one)
bool name_span(const std::string &name,double &start,double &span,double &sample)
{
    std::vector<std::string> tok;
    size_t at=0;
    while(true)
    {
        const size_t e=name.find('_',at);
        tok.push_back(name.substr(at,(e==std::string::npos)?std::string::npos:e-at));
        if(e==std::string::npos)break;
        at=e+1;
    }
    if(tok.size()<4||tok[1].size()!=11||tok[2].size()!=3||tok[3].size()!=3)return false;
    for(char c:tok[1])if(c<'0'||c>'9')return false;
    const int year=std::atoi(tok[1].substr(0,4).c_str());
    const int doy=std::atoi(tok[1].substr(4,3).c_str());
    const int hh=std::atoi(tok[1].substr(7,2).c_str());
    const int mm=std::atoi(tok[1].substr(9,2).c_str());
    if(year<1980||year>2100||doy<1||doy>366||hh>23||mm>59)return false;
    auto unit_s=[](const std::string &t,double &v)
    {
        if(!std::isdigit((unsigned char)t[0])||!std::isdigit((unsigned char)t[1]))return false;
        const double n=(double)std::atoi(t.substr(0,2).c_str());
        switch(t[2])
        {
        case 'S':v=n;return true;
        case 'M':v=n*60;return true;
        case 'H':v=n*3600;return true;
        case 'D':v=n*86400;return true;
        case 'W':v=n*7*86400;return true;
        default:return false;
        }
    };
    if(!unit_s(tok[2],span)||!unit_s(tok[3],sample))return false;
    //(the day of year to a date: GPS time from the year's 1 January)
    int w0=0;
    double s0=0;
    gps_time_from_calendar(year,1,1,hh,mm,0.0,w0,s0);
    start=(double)w0*604800.0+s0+(double)(doy-1)*86400.0;
    return span>0&&sample>0;
}

//(a time in words, UTC-free: the products' own GPS time, said, "2026-12-06
//14:00 GPS time": the GUI shows gnss_ppp's console as it is, and every
//other time there is UTC's (9 Dec 2026))
std::string time_words(double t)
{
    if(!std::isfinite(t))return "an unknown time";
    const int wk=(int)std::floor(t/604800.0);
    int y=0,mo=0,d=0,h=0,mi=0;
    double s=0;
    calendar_from_gps_time(wk,t-(double)wk*604800.0,y,mo,d,h,mi,s);
    char b[48];
    std::snprintf(b,sizeof b,"%04d-%02d-%02d %02d:%02d GPS time",y,mo,d,h,mi);
    return b;
}

//(an orbit or clock file's last epoch against its name's span)
bool span_ok(const std::string &kind,const std::string &name,double last,std::string &why)
{
    double start=0,span=0,sample=0;
    if(name.empty()||!name_span(name,start,span,sample))return true;
    //(the ultra-rapid clocks' span isn't documented: half of it will do;
    //the rest are known to run their whole span)
    const bool ultra_clock=(kind=="CLK")&&(name.compare(0,10,"IGS0OPSULT")==0||name.compare(0,10,"GRG0OPSULT")==0);
    const double need=ultra_clock?(start+0.5*span-2*sample):(start+span-2*sample-60.0);
    if(!std::isfinite(last)||(last<need))
    {
        why="it stops at "+time_words(last)+", short of the "+
            std::to_string((int)std::lround(span/3600.0))+" hours its name says (to "+
            time_words(start+span-sample)+"): cut short";
        return false;
    }
    return true;
}

}

bool product_gunzip(const std::string &gz,const std::string &out,std::string &why,
                    unsigned long long max_bytes)
{
    std::error_code ec;
    std::filesystem::remove(out,ec);
#ifdef GNSS_HAVE_ZLIB
    {
        //(an HTML page is said so: the commonest wrong "download")
        const std::string h=head_of(gz,512);
        if(h.empty())
        {
            why=base_name(gz)+" is empty";
            return false;
        }
        if(looks_like_html(h))
        {
            why=base_name(gz)+" is an HTML page (a login or error page), not the gzip file";
            return false;
        }
    }
    gzFile in=gzopen(gz.c_str(),"rb");
    if(!in)
    {
        why="can't open "+base_name(gz);
        return false;
    }
    gzbuffer(in,1u<<17);
    //(zlib copies a file that isn't gzip through as it is: refused)
    if(gzdirect(in))
    {
        gzclose(in);
        why=base_name(gz)+" isn't a gzip file";
        return false;
    }
    std::ofstream o(out,std::ios::binary|std::ios::trunc);
    if(!o)
    {
        gzclose(in);
        why="can't write "+out;
        return false;
    }
    std::vector<char> buf((size_t)1<<16);
    unsigned long long total=0;
    bool ok=true;
    for(;;)
    {
        const int n=gzread(in,buf.data(),(unsigned)buf.size());
        if(n<0)
        {
            int e=0;
            const char *m=gzerror(in,&e);
            why=base_name(gz)+" is corrupt ("+std::string((m&&*m)?m:"a read error")+")";
            ok=false;
            break;
        }
        if(n==0)break;
        total+=(unsigned long long)n;
        if(total>max_bytes)
        {
            why=base_name(gz)+" unpacks to more than "+std::to_string(max_bytes/1000000ULL)+" MB: refused";
            ok=false;
            break;
        }
        o.write(buf.data(),n);
        if(!o)
        {
            why="writing "+out+" failed (is the disk full?)";
            ok=false;
            break;
        }
    }
    //(Z_BUF_ERROR: the last read ended inside the gzip stream, the trailer
    //missing: a file cut short)
    const int rc=gzclose(in);
    o.close();
    if(ok&&(rc!=Z_OK))
    {
        why=base_name(gz)+" is cut short"+std::string((rc==Z_BUF_ERROR)?"":" or corrupt")+
            " (its end is missing: still being uploaded, or the transfer was cut)";
        ok=false;
    }
    if(ok&&!o)
    {
        why="writing "+out+" failed (is the disk full?)";
        ok=false;
    }
    if(ok&&(total==0))
    {
        why=base_name(gz)+" unpacks to nothing";
        ok=false;
    }
    if(!ok)std::filesystem::remove(out,ec);
    return ok;
#else
    (void)max_bytes;
    why="this build has no zlib: no gunzip";
    return false;
#endif
}

static bool check_file(const std::string &kind,const std::string &path,const std::string &name,
                       std::string &why);

bool product_check_file(const std::string &kind,const std::string &path,const std::string &name,
                        std::string &why)
{
    //(a reader that runs out of memory on a file (one made to, or one too
    //big for this computer) refuses it: it was std::bad_alloc out of the
    //check, and out of the program)
    try
    {
        return check_file(kind,path,name,why);
    }
    catch(const std::bad_alloc &)
    {
        why="not enough memory to read it (damaged, or made to use memory up)";
        return false;
    }
}

static bool check_file(const std::string &kind,const std::string &path,const std::string &name,
                       std::string &why)
{
    why.clear();
    std::error_code ec;
    if(!std::filesystem::is_regular_file(path,ec)||ec)
    {
        why="no file "+path;
        return false;
    }
    const std::uintmax_t size=std::filesystem::file_size(path,ec);
    if(ec||(size==0))
    {
        why="the file is empty";
        return false;
    }
    const std::string head=head_of(path,512);
    if(looks_like_html(head))
    {
        why="it is an HTML page (a login or error page), not the product";
        return false;
    }
    std::string err;
    if(kind=="SP3")
    {
        if(head.empty()||head[0]!='#')
        {
            why="it isn't an SP3 file (no '#' header)";
            return false;
        }
        Sp3Reader r;
        if(!r.read(path,err))
        {
            why=err;
            return false;
        }
        if(r.satellites()==0)
        {
            why="it has no satellite positions";
            return false;
        }
        return span_ok(kind,name,r.last(),why);
    }
    if(kind=="CLK")
    {
        RinexClockReader r;
        if(!r.read(path,err))
        {
            why=err;
            return false;
        }
        if(r.satellites()==0)
        {
            why="it has no satellite clocks";
            return false;
        }
        return span_ok(kind,name,r.last_time(),why);
    }
    if(kind=="ERP")
    {
        ErpReader r;
        if(!r.read(path,err))
        {
            why=err;
            return false;
        }
        return true;
    }
    if(kind=="BIA")
    {
        SignalBiases b;
        if(!b.read(path,err))
        {
            why=err;
            return false;
        }
        return true;
    }
    if(kind=="GIM")
    {
        //(IONEX: no reader here, gnss_ppp doesn't use it; its header's first
        //line and its end)
        if(head.find("IONEX VERSION / TYPE")==std::string::npos)
        {
            why="it isn't an IONEX file";
            return false;
        }
        std::ifstream f(path,std::ios::binary);
        const std::streamoff tail=(std::streamoff)std::min<std::uintmax_t>(size,4096);
        f.seekg(-tail,std::ios::end);
        std::string t((size_t)tail,'\0');
        f.read(&t[0],tail);
        if(t.find("END OF FILE")==std::string::npos)
        {
            why="it has no END OF FILE: cut short";
            return false;
        }
        return true;
    }
    if(kind=="ATX")
    {
        AntexReader a;
        if(!a.read(path,err))
        {
            why=err;
            return false;
        }
        if(!a.complete())
        {
            why="it ends inside an antenna's record: cut short";
            return false;
        }
        if(a.satellite_entries()==0)
        {
            why="it has no satellite antennas";
            return false;
        }
        return true;
    }
    if(kind=="GPT3")
    {
        Gpt3Model g;
        if(!g.load(path,&err))
        {
            why=err;
            return false;
        }
        return true;
    }
    if(kind=="DEFMODEL")
    {
        DeformationModel m;
        if(!m.load(path,err))
        {
            why=err;
            return false;
        }
        return true;
    }
    if(kind=="GEOID")
    {
        GeoidGrid g;
        if(!g.load(path,err))
        {
            why=err;
            return false;
        }
        return true;
    }
    if(kind=="GRID")
    {
        //(one of the PROJ CDN's GeoTIFF grids: its header and every grid's
        //tags read, each tile inside the file, so one cut short is refused)
        GeoTiff t;
        if(!t.open(path,err))
        {
            why=err;
            return false;
        }
        return true;
    }
    //(a kind with no reader: whole as far as can be told)
    return true;
}

bool product_set_aside(const std::string &path,std::string &moved,std::string &err)
{
    std::error_code ec;
    moved=path+".bad";
    std::filesystem::remove(moved,ec);
    ec.clear();
    std::filesystem::rename(path,moved,ec);
    if(!ec)return true;
    err="can't set "+path+" aside ("+ec.message()+"): removed";
    moved.clear();
    std::error_code rec;
    std::filesystem::remove(path,rec);
    return false;
}

// ------------------------------------------------------------------- lock

std::string ProductCacheLock::path_for(const std::string &cache)
{
    return cache+"/.gnss_ppp.lock";
}

ProductCacheLock::~ProductCacheLock()
{
    unlock();
}

bool ProductCacheLock::held() const
{
#ifdef _WIN32
    return handle_!=nullptr;
#else
    return fd_>=0;
#endif
}

void ProductCacheLock::unlock()
{
#ifdef _WIN32
    if(handle_)
    {
        OVERLAPPED ov{};
        UnlockFileEx((HANDLE)handle_,0,1,0,&ov);
        CloseHandle((HANDLE)handle_);
        handle_=nullptr;
    }
#else
    if(fd_>=0)
    {
        flock(fd_,LOCK_UN);
        close(fd_);
        fd_=-1;
    }
#endif
}

bool ProductCacheLock::try_lock(const std::string &cache,std::string &err)
{
    if(held())return true;
    std::error_code ec;
    std::filesystem::create_directories(cache,ec);
    const std::string p=path_for(cache);
#ifdef _WIN32
    //(no SECURITY_ATTRIBUTES: the handle isn't inherited by curl)
    HANDLE h=CreateFileA(p.c_str(),GENERIC_READ|GENERIC_WRITE,
                         FILE_SHARE_READ|FILE_SHARE_WRITE|FILE_SHARE_DELETE,nullptr,
                         OPEN_ALWAYS,FILE_ATTRIBUTE_NORMAL,nullptr);
    if(h==INVALID_HANDLE_VALUE)
    {
        err="can't open the cache's lock file "+p;
        return false;
    }
    OVERLAPPED ov{};
    if(!LockFileEx(h,LOCKFILE_EXCLUSIVE_LOCK|LOCKFILE_FAIL_IMMEDIATELY,0,1,0,&ov))
    {
        CloseHandle(h);
        err="another gnss_ppp is using the cache "+cache;
        return false;
    }
    handle_=(void*)h;
    return true;
#else
    //(O_CLOEXEC: the curl it runs doesn't inherit it, so a curl left behind
    //by a killed run can't hold the cache)
    const int fd=open(p.c_str(),O_RDWR|O_CREAT|O_CLOEXEC,0644);
    if(fd<0)
    {
        err="can't open the cache's lock file "+p;
        return false;
    }
    if(flock(fd,LOCK_EX|LOCK_NB)!=0)
    {
        const int e=errno;
        close(fd);
        err=(e==EWOULDBLOCK)?"another gnss_ppp is using the cache "+cache
                            :"can't lock the cache's lock file "+p+": "+std::strerror(e);
        return false;
    }
    fd_=fd;
    return true;
#endif
}

bool ProductCacheLock::lock(const std::string &cache,int wait_s,std::string &err,
                            const std::function<void(const std::string&)> &log)
{
    const auto t0=std::chrono::steady_clock::now();
    bool said=false;
    for(;;)
    {
        std::string e;
        if(try_lock(cache,e))return true;
        if(e.find("another gnss_ppp")==std::string::npos)
        {
            err=e;
            return false;
        }
        const double waited=std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count();
        if((wait_s>=0)&&(waited>=wait_s))
        {
            err=e+": try again when it has finished";
            return false;
        }
        if(!said&&log)
        {
            log("waiting: another gnss_ppp is using the cache "+cache+
                " (the GUI's automatic run, or one started by hand); this one goes on when it has finished");
            said=true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
}

}
