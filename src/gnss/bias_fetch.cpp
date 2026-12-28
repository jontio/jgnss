#include "bias_fetch.h"
#include "fetch.h"
#include "sources.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <system_error>
#include <thread>

#ifndef _WIN32
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
//(posix_spawnp's)
extern char **environ;
#endif

#ifdef GNSS_HAVE_ZLIB
#include <zlib.h>
#endif

#ifdef _WIN32
#include <windows.h>
#endif

namespace gnss {

namespace {

std::string &bias_url_slot()
{
    static std::string t;
    return t;
}

}

void bias_set_url_template(const std::string &tmpl){bias_url_slot()=tmpl;}
std::string bias_url_template(){return bias_url_slot();}

namespace {

//(Howard Hinnant's days_from_civil/civil_from_days: the UTC day number of a
//date, and back)
long long days_from_civil(long long y,unsigned m,unsigned d)
{
    y-=(m<=2);
    const long long era=(y>=0?y:y-399)/400;
    const unsigned yoe=(unsigned)(y-era*400);
    const unsigned doy=(153*(m+(m>2?-3u:9u))+2)/5+d-1;
    const unsigned doe=yoe*365+yoe/4-yoe/100+doy;
    return era*146097+(long long)doe-719468;
}

void civil_from_days(long long z,int &y,unsigned &m,unsigned &d)
{
    z+=719468;
    const long long era=(z>=0?z:z-146096)/146097;
    const unsigned doe=(unsigned)(z-era*146097);
    const unsigned yoe=(doe-doe/1460+doe/36524-doe/146096)/365;
    y=(int)(yoe+(unsigned)era*400);
    const unsigned doy=doe-(365*yoe+yoe/4-yoe/100);
    const unsigned mp=(5*doy+2)/153;
    d=doy-(153*mp+2)/5+1;
    m=mp+(mp<10?3u:-9u);
    y+=(m<=2);
}

//(one argument as Windows' command line wants it: in double quotes, its
//backslashes doubled before a quote or the closing one, and its quotes
//backslashed)
static std::string windows_quote(const std::string &a)
{
    std::string r="\"";
    size_t bs=0;
    for(char c:a)
    {
        if(c=='\\')
        {
            bs++;
            continue;
        }
        if(c=='"')
        {
            r.append(bs*2+1,'\\');
            r+='"';
            bs=0;
            continue;
        }
        r.append(bs,'\\');
        bs=0;
        r+=c;
    }
    r.append(bs*2,'\\');
    r+='"';
    return r;
}

std::string cas_name(int year,int doy)
{
    char b[64];
    std::snprintf(b,sizeof b,"CAS0OPSRAP_%04d%03d0000_01D_01D_DCB.BIA",year,doy);
    return b;
}

//(CAS0OPSRAP_YYYYDDD0000_01D_01D_DCB.BIA, and only that)
bool cache_name(const std::string &name,int &year,int &doy)
{
    static const std::string prefix="CAS0OPSRAP_",suffix="_01D_01D_DCB.BIA";
    if((name.size()!=(prefix.size()+11+suffix.size()))||(name.rfind(prefix,0)!=0))return false;
    if(name.compare(name.size()-suffix.size(),suffix.size(),suffix)!=0)return false;
    const std::string date=name.substr(prefix.size(),7);
    for(char c:date)if(!std::isdigit((unsigned char)c))return false;
    year=std::atoi(date.substr(0,4).c_str());
    doy=std::atoi(date.substr(4,3).c_str());
    return (year>2000)&&(doy>=1)&&(doy<=366);
}

}

std::string bias_windows_command_line(const std::vector<std::string> &args)
{
    std::string s;
    for(const std::string &a:args)
    {
        if(!s.empty())s+=" ";
        s+=windows_quote(a);
    }
    return s;
}

std::string curl_command()
{
    const char *e=std::getenv("GNSS_CURL");
    if(e&&e[0])return e;
#ifdef _WIN32
    //(System32's, by its full path: CreateProcess given a bare curl.exe
    //looks in the program's folder and the current folder before System32,
    //so a curl.exe left in either would have been run. Windows 10 1803 and
    //later have it there; without it, the first on the PATH's own full
    //folders (never "." or a relative one))
    char dir[MAX_PATH+1];
    const UINT n=GetSystemDirectoryA(dir,MAX_PATH);
    std::string sys32;
    if((n>0)&&(n<MAX_PATH))
    {
        sys32=std::string(dir,n)+"\\curl.exe";
        const DWORD a=GetFileAttributesA(sys32.c_str());
        if((a!=INVALID_FILE_ATTRIBUTES)&&!(a&FILE_ATTRIBUTE_DIRECTORY))return sys32;
    }
    const char *path=std::getenv("PATH");
    std::string rest=path?path:"";
    size_t at=0;
    while(at<=rest.size())
    {
        size_t semi=rest.find(';',at);
        if(semi==std::string::npos)semi=rest.size();
        std::string d=rest.substr(at,semi-at);
        at=semi+1;
        if(d.size()>=2&&d.front()=='"'&&d.back()=='"')d=d.substr(1,d.size()-2);
        //(a full path: X:\... or \\server\...)
        const bool full=((d.size()>=3)&&std::isalpha((unsigned char)d[0])&&(d[1]==':')&&((d[2]=='\\')||(d[2]=='/')))||
                        ((d.size()>=2)&&(d[0]=='\\')&&(d[1]=='\\'));
        if(!full)continue;
        while(!d.empty()&&((d.back()=='\\')||(d.back()=='/')))d.pop_back();
        const std::string c=d+"\\curl.exe";
        const DWORD a=GetFileAttributesA(c.c_str());
        if((a!=INVALID_FILE_ATTRIBUTES)&&!(a&FILE_ATTRIBUTE_DIRECTORY))return c;
    }
    //(none: System32's name all the same, so the error says where it looked)
    return sys32.empty()?std::string("C:\\Windows\\System32\\curl.exe"):sys32;
#else
    return "curl";
#endif
}

long long download_room(const std::string &path,long long cap)
{
    //(the folder the file goes in, or its nearest existing parent)
    std::error_code ec;
    std::filesystem::path d=std::filesystem::path(path).parent_path();
    while(!d.empty()&&!std::filesystem::exists(d,ec))d=d.parent_path();
    if(d.empty())d=".";
    const std::filesystem::space_info sp=std::filesystem::space(d,ec);
    if(ec||(sp.available==(std::uintmax_t)-1))return cap;
    const long long avail=(long long)std::min<std::uintmax_t>(sp.available,(std::uintmax_t)(1LL<<62));
    const long long room=avail-kKeepFreeBytes;
    return std::max(0LL,std::min(cap,room));
}

std::string curl_max_filesize(const std::string &out_path,long long cap)
{
    //(curl's 0 is no limit: a disk with no room left gets 1 byte, and the
    //download fails rather than fills it)
    return std::to_string(std::max(1LL,download_room(out_path,cap)));
}

int bias_run(const std::vector<std::string> &args)
{
    if(args.empty())return -1;
#ifdef _WIN32
    //(no console window: the receiver has none (the GUI starts it with
    //CREATE_NO_WINDOW), and cmd.exe would get one of its own, up for the
    //download's minutes)
    std::string c=bias_windows_command_line(args);
    STARTUPINFOA si{};
    si.cb=sizeof si;
    PROCESS_INFORMATION pi{};
    //(a program given by its full path is run from there, no search)
    const bool full=(args[0].size()>=3)&&(args[0][1]==':')&&((args[0][2]=='\\')||(args[0][2]=='/'));
    if(!CreateProcessA(full?args[0].c_str():nullptr,c.data(),nullptr,nullptr,FALSE,CREATE_NO_WINDOW,nullptr,nullptr,&si,&pi))return -1;
    WaitForSingleObject(pi.hProcess,INFINITE);
    DWORD rc=1;
    GetExitCodeProcess(pi.hProcess,&rc);
    CloseHandle(pi.hProcess);
    CloseHandle(pi.hThread);
    return (int)rc;
#else
    //(no shell at all: a space or a quote in a path is just a character)
    std::vector<char*> argv;
    argv.reserve(args.size()+1);
    for(const std::string &a:args)argv.push_back(const_cast<char*>(a.c_str()));
    argv.push_back(nullptr);
    pid_t pid=0;
    if(posix_spawnp(&pid,args[0].c_str(),nullptr,nullptr,argv.data(),environ)!=0)return -1;
    int st=0;
    if(waitpid(pid,&st,0)<0)return -1;
    if(WIFEXITED(st))return WEXITSTATUS(st);
    return 128+WTERMSIG(st);
#endif
}

bool bias_run_capture(const std::vector<std::string> &args,std::string &out,int &rc)
{
    out.clear();
    rc=-1;
    if(args.empty())return false;
#ifdef _WIN32
    SECURITY_ATTRIBUTES sa{};
    sa.nLength=sizeof sa;
    sa.bInheritHandle=TRUE;
    HANDLE rd=nullptr,wr=nullptr;
    if(!CreatePipe(&rd,&wr,&sa,0))return false;
    SetHandleInformation(rd,HANDLE_FLAG_INHERIT,0);
    std::string c=bias_windows_command_line(args);
    STARTUPINFOA si{};
    si.cb=sizeof si;
    si.dwFlags=STARTF_USESTDHANDLES;
    si.hStdOutput=wr;
    si.hStdError=GetStdHandle(STD_ERROR_HANDLE);
    si.hStdInput=GetStdHandle(STD_INPUT_HANDLE);
    PROCESS_INFORMATION pi{};
    const bool full=(args[0].size()>=3)&&(args[0][1]==':')&&((args[0][2]=='\\')||(args[0][2]=='/'));
    const BOOL ok=CreateProcessA(full?args[0].c_str():nullptr,c.data(),nullptr,nullptr,TRUE,CREATE_NO_WINDOW,nullptr,nullptr,&si,&pi);
    CloseHandle(wr);
    if(!ok)
    {
        CloseHandle(rd);
        return false;
    }
    char buf[512];
    DWORD n=0;
    while(ReadFile(rd,buf,sizeof buf,&n,nullptr)&&(n>0))out.append(buf,n);
    CloseHandle(rd);
    WaitForSingleObject(pi.hProcess,INFINITE);
    DWORD r=1;
    GetExitCodeProcess(pi.hProcess,&r);
    CloseHandle(pi.hProcess);
    CloseHandle(pi.hThread);
    rc=(int)r;
    return true;
#else
    int p[2];
    if(pipe(p)!=0)return false;
    posix_spawn_file_actions_t fa;
    posix_spawn_file_actions_init(&fa);
    posix_spawn_file_actions_adddup2(&fa,p[1],STDOUT_FILENO);
    posix_spawn_file_actions_addclose(&fa,p[0]);
    posix_spawn_file_actions_addclose(&fa,p[1]);
    std::vector<char*> argv;
    argv.reserve(args.size()+1);
    for(const std::string &a:args)argv.push_back(const_cast<char*>(a.c_str()));
    argv.push_back(nullptr);
    pid_t pid=0;
    const int sp=posix_spawnp(&pid,args[0].c_str(),&fa,nullptr,argv.data(),environ);
    posix_spawn_file_actions_destroy(&fa);
    close(p[1]);
    if(sp!=0)
    {
        close(p[0]);
        return false;
    }
    char buf[512];
    ssize_t n=0;
    while((n=read(p[0],buf,sizeof buf))>0)out.append(buf,(size_t)n);
    close(p[0]);
    int st=0;
    if(waitpid(pid,&st,0)<0)return false;
    rc=WIFEXITED(st)?WEXITSTATUS(st):(128+WTERMSIG(st));
    return true;
#endif
}

long long bias_day_from_time(long long unix_s)
{
    //(floor: an instant before 1970 is the day before)
    long long d=unix_s/86400;
    if((unix_s<0)&&(unix_s%86400!=0))d--;
    return d;
}

void bias_year_doy(long long day,int &year,int &doy)
{
    unsigned m=0,d=0;
    civil_from_days(day,year,m,d);
    doy=(int)(day-days_from_civil(year,1,1)+1);
}

long long bias_day_of(int year,int doy)
{
    return days_from_civil(year,1,1)+doy-1;
}

bool bias_cache_find(const std::string &dir,long long now_s,int max_age_days,
                     std::string &path,int &year,int &doy,long &age_days)
{
    std::error_code ec;
    const long long today=bias_day_from_time(now_s);
    long long best_day=-1;
    std::string best_path;
    int best_year=0,best_doy=0;
    std::filesystem::directory_iterator it(dir,ec),end;
    if(ec)return false;
    for(;it!=end;it.increment(ec))
    {
        if(ec)break;
        int y=0,dy=0;
        const std::string name=it->path().filename().string();
        if(!cache_name(name,y,dy))continue;
        const long long day=bias_day_of(y,dy);
        if((day>today)||(day<today-max_age_days))continue;
        std::error_code fe;
        if(!it->is_regular_file(fe)||fe)continue;
        if((it->file_size(fe)<=1000)||fe)continue;
        if(day>best_day)
        {
            best_day=day;
            best_path=it->path().string();
            best_year=y;
            best_doy=dy;
        }
    }
    if(best_day<0)return false;
    path=best_path;
    year=best_year;
    doy=best_doy;
    age_days=(long)(today-best_day);
    return true;
}

bool bias_gunzip(const std::string &gz_path,const std::string &out_path,std::string &err,long long max_bytes)
{
#ifdef GNSS_HAVE_ZLIB
    //(no more than max_bytes, nor than leaves the disk kKeepFreeBytes: a
    //small .gz that expands without end (a decompression bomb from a
    //mirror, or a damaged file) stops there and is removed, rather than
    //filling the disk the receiver records to)
    const long long room=download_room(out_path,max_bytes);
    gzFile in=gzopen(gz_path.c_str(),"rb");
    if(!in)
    {
        err="can't open "+gz_path+" (not a gzip file, or no room?)";
        return false;
    }
    std::ofstream out(out_path,std::ios::binary|std::ios::trunc);
    if(!out)
    {
        gzclose(in);
        err="can't write "+out_path;
        return false;
    }
    char buf[65536];
    int n=0;
    bool ok=true;
    long long total=0;
    while((n=gzread(in,buf,(unsigned)sizeof buf))>0)
    {
        total+=n;
        if(total>room)
        {
            char b[200];
            std::snprintf(b,sizeof b,"%s would be over %.0f MB unpacked (%s): not unpacked",gz_path.c_str(),room/1e6,
                          (room<max_bytes)?"the room the disk has left":"the most a file here may be");
            err=b;
            ok=false;
            break;
        }
        out.write(buf,n);
    }
    if(ok&&(n<0))
    {
        int e=0;
        const char *m=gzerror(in,&e);
        err="gunzip "+gz_path+" failed: "+((m&&*m)?m:"read error");
        ok=false;
    }
    out.close();
    gzclose(in);
    if(ok&&!out)ok=false,err="writing "+out_path+" failed";
    //(a part written before the limit isn't left as if whole)
    if(!ok&&(total>room))std::remove(out_path.c_str());
    return ok;
#else
    (void)gz_path;(void)out_path;(void)max_bytes;
    err="this build has no zlib: no gunzip";
    return false;
#endif
}

bool bias_download(const std::string &dir,long long now_s,std::string &saved,std::string &err,
                   const std::function<void(const std::string&)> &log,
                   const std::atomic<bool> *stop)
{
    const long long today=bias_day_from_time(now_s);
    for(int back=2;back<=21;back++)
    {
        if(stop&&stop->load())
        {
            err="stopped";
            return false;
        }
        int year=0,doy=0;
        bias_year_doy(today-back,year,doy);
        const std::string name=cas_name(year,doy);
        const std::string out=dir+"/"+name;
        //(one from an earlier try, if it's whole)
        std::error_code ec;
        if(std::filesystem::is_regular_file(out,ec)&&!ec&&(std::filesystem::file_size(out,ec)>1000)&&!ec)
        {
            saved=out;
            return true;
        }
        const std::string part=out+".part";
        std::vector<std::string> urls;
        if(!bias_url_template().empty())urls.push_back(Sources::expand(bias_url_template(),name+".gz",0,year,0,0));
        else urls=Sources::defaults().urls("BIAS","any",name+".gz",0,year,0,0);
        for(const std::string &url:urls)
        {
            FetchOptions o;
            o.max_s=180;
            o.max_bytes=kBiasFileMaxBytes;
            std::string why;
            FetchEnd f=FetchEnd::NotThere;
            if(url.find("://")!=std::string::npos)
            {
                if(fetch_skipped(url))continue;
                f=fetch_url(url,part,o,nullptr,&why);
            }
            else if(std::filesystem::is_regular_file(url,ec)&&!ec)
            {
                //(a local source: a path. The file may be plain or gzipped)
                std::error_code ce;
                std::filesystem::copy_file(url,part,std::filesystem::copy_options::overwrite_existing,ce);
                if(!ce)f=FetchEnd::Ok;
            }
            if(f==FetchEnd::Ok)
            {
                std::string gerr;
                if(bias_gunzip(part,out,gerr,kBiasFileMaxBytes))
                {
                    std::remove(part.c_str());
                    saved=out;
                    return true;
                }
                if(log)log("LC29H: "+gerr);
            }
            else if(log)log("LC29H: no biases for "+url+(why.empty()?std::string():" ("+why+")"));
            std::remove(part.c_str());
        }
    }
    err="no CAS daily file answered from day-2 back to day-21";
    return false;
}

BiasFetcher::~BiasFetcher()
{
    stop_=true;
    if(thread_.joinable())thread_.join();
}

void BiasFetcher::start(const std::string &state_dir,long long now_s,bool allow_download)
{
    {
        std::lock_guard<std::mutex> l(mutex_);
        if(running_||thread_.joinable())return;
        running_=true;
    }
    thread_=std::thread([this,state_dir,now_s,allow_download](){run(state_dir,now_s,allow_download);});
}

std::shared_ptr<SignalBiases> BiasFetcher::take()
{
    std::lock_guard<std::mutex> l(mutex_);
    std::shared_ptr<SignalBiases> b=ready_;
    ready_.reset();
    return b;
}

std::string BiasFetcher::take_message()
{
    std::lock_guard<std::mutex> l(mutex_);
    if(!message_pending_)return std::string();
    std::string s=messages_;
    messages_.clear();
    message_pending_=false;
    return s;
}

bool BiasFetcher::running() const
{
    std::lock_guard<std::mutex> l(mutex_);
    return running_;
}

void BiasFetcher::post_message(const std::string &s)
{
    std::lock_guard<std::mutex> l(mutex_);
    if(s.empty())return;
    if(!messages_.empty())messages_+="\n";
    messages_+=s;
    message_pending_=true;
}

void BiasFetcher::run(std::string dir,long long now_s,bool allow_download)
{
    auto finish=[this](std::shared_ptr<SignalBiases> b)
    {
        std::lock_guard<std::mutex> l(mutex_);
        if(b)ready_=b;
        running_=false;
    };
    //(every day failed: try again later in the run, hourly, rather than
    //never. The server is slow and a day's file appears late; meanwhile the
    //model's are used. GNSS_BIAS_RETRY_S for the interval, tests only)
    const char *rs=getenv("GNSS_BIAS_RETRY_S");
    const int retry_s=rs?std::max(60,atoi(rs)):3600;
    for(;;)
    {
        std::string path;
        int year=0,doy=0;
        long age=0;
        if(bias_cache_find(dir,now_s,14,path,year,doy,age))
        {
            auto b=std::make_shared<SignalBiases>();
            std::string err;
            if(b->read(path,err))
            {
                char m[512];
                std::snprintf(m,sizeof m,"LC29H: the satellites' delays between their signals from the cache: CAS %04d day %03d, %ld days old, %d satellites (%s)",year,doy,age,(int)b->satellites(),path.c_str());
                post_message(m);
                finish(b);
                return;
            }
            //(one of ours that came out wrong: gone, and the download tries
            //that day again. It isn't a file the user made: it's the cache)
            post_message("LC29H: the cached biases file can't be used ("+err+"): removed, then downloaded");
            std::error_code ec;
            std::filesystem::remove(path,ec);
        }
        if(!allow_download)
        {
            post_message("LC29H: no biases file cached and the download is off (--no-bias-download): Galileo's broadcast delays only");
            finish(nullptr);
            return;
        }
        std::string saved,err;
        if(bias_download(dir,now_s,saved,err,[this](const std::string &l){post_message(l);},&stop_))
        {
            auto b=std::make_shared<SignalBiases>();
            std::string e2;
            if(b->read(saved,e2))
            {
                post_message("LC29H: the satellites' delays between their signals downloaded ("+saved+"): "+std::to_string((int)b->satellites())+" satellites");
                finish(b);
                return;
            }
            post_message("LC29H: the downloaded biases file can't be used ("+e2+"): removed");
            std::error_code ec;
            std::filesystem::remove(saved,ec);
        }
        else
        {
            if(stop_.load())
            {
                finish(nullptr);
                return;
            }
            post_message("LC29H: "+err+": Galileo's broadcast delays only until then; another try in "+std::to_string(retry_s/60)+" min");
        }
        for(int k=0;k<retry_s;k++)
        {
            if(stop_.load())
            {
                finish(nullptr);
                return;
            }
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }
        //(the day may have rolled over: the next try's dates are now's)
        now_s=(long long)std::time(nullptr);
    }
}

}
