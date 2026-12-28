#include "fetch.h"
#include "bias_fetch.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <sstream>

namespace gnss {

namespace {

constexpr int connect_s=20;
constexpr int stall_s=25;
constexpr long long skip_s=600;

struct Server
{
    int faults=0;          //(since it last answered)
    long long until=0;     //(not asked before this, seconds since 1970; 0: asked)
};

std::mutex g_mutex;
std::map<std::string,Server> g_servers;
std::string g_keep_file;
std::chrono::steady_clock::time_point g_deadline;
bool g_have_deadline=false;

long long now_s(){return (long long)std::time(nullptr);}

//(scheme and server: IGN's web server can be dead while its FTP answers)
std::string server_key(const std::string &url)
{
    const size_t at=url.find("://");
    if(at==std::string::npos)return std::string();
    return url.substr(0,at+3)+fetch_host(url);
}

//(with g_mutex held)
void keep_locked()
{
    if(g_keep_file.empty())return;
    std::ofstream f(g_keep_file,std::ios::trunc);
    for(const auto &e:g_servers)
        if(e.second.until>now_s())f<<e.first<<" "<<e.second.until<<"\n";
}

//(a server's fault: DEAD ones are left alone at once, others at the second)
bool note_fault(const std::string &key,bool dead)
{
    std::lock_guard<std::mutex> l(g_mutex);
    Server &s=g_servers[key];
    s.faults++;
    if(!dead&&(s.faults<2))return false;
    s.until=now_s()+skip_s;
    keep_locked();
    return true;
}

void note_answer(const std::string &key)
{
    std::lock_guard<std::mutex> l(g_mutex);
    g_servers.erase(key);
}

}

std::string fetch_host(const std::string &url)
{
    const size_t at=url.find("://");
    if(at==std::string::npos)return std::string();
    std::string h=url.substr(at+3);
    h=h.substr(0,h.find('/'));
    const size_t user=h.rfind('@');
    return (user==std::string::npos)?h:h.substr(user+1);
}

bool fetch_skipped(const std::string &url)
{
    std::lock_guard<std::mutex> l(g_mutex);
    const auto it=g_servers.find(server_key(url));
    return (it!=g_servers.end())&&(it->second.until>now_s());
}

void fetch_forget_servers()
{
    std::lock_guard<std::mutex> l(g_mutex);
    g_servers.clear();
    keep_locked();
}

void fetch_keep_servers(const std::string &file)
{
    std::lock_guard<std::mutex> l(g_mutex);
    g_keep_file=file;
    if(file.empty())return;
    std::ifstream f(file);
    std::string key;
    long long until=0;
    //(a time further on than one skip is another clock's: not believed)
    while(f>>key>>until)
        if((until>now_s())&&(until<=now_s()+skip_s))g_servers[key].until=until;
}

void fetch_set_deadline(int seconds)
{
    std::lock_guard<std::mutex> l(g_mutex);
    g_have_deadline=(seconds>0);
    g_deadline=std::chrono::steady_clock::now()+std::chrono::seconds(std::max(0,seconds));
}

FetchEnd fetch_judge(int rc,int code)
{
    switch(rc)
    {
    case 0:return FetchEnd::Ok;
    case 2:case 23:case 26:case 27:case 126:case 127:return FetchEnd::Local;
    //(1 and 3: a rule's own mistake; 9 and 78: FTP's no such folder and
    //file; 37: file://; 63: bigger than any product)
    case 1:case 3:case 9:case 37:case 63:case 78:return FetchEnd::NotThere;
    case 22:return ((code>=500)||(code==408)||(code==425)||(code==429))?FetchEnd::Unreachable:FetchEnd::NotThere;
    default:break;
    }
    return ((code==550)||(code==450)||(code==553))?FetchEnd::NotThere:FetchEnd::Unreachable;
}

std::string fetch_reason(int rc,int code)
{
    if((code==421)||(rc==67))return "too many users";
    if((rc==22)&&(code>0))return "error "+std::to_string(code);
    switch(rc)
    {
    case 6:return "its name can't be looked up: no internet?";
    case 7:return "it refused the connection";
    case 28:return "it timed out";
    case 35:case 51:case 58:case 60:case 77:case 83:case 90:case 91:
        return "its certificate can't be checked: is this computer's clock right?";
    case 18:case 52:case 55:case 56:case 92:return "the connection was cut";
    case 23:return "can't write the file: is the disk full?";
    default:break;
    }
    return "curl error "+std::to_string(rc);
}

std::string fetch_join(const std::vector<std::string> &names)
{
    std::string s;
    for(size_t i=0;i<names.size();i++)
        s+=(i==0?"":(i+1==names.size()?" and ":", "))+names[i];
    return s;
}

FetchEnd fetch_url(const std::string &url,const std::string &out,const FetchOptions &o,
                   const FetchLog &log,std::string *reason)
{
    auto say=[&](const std::string &why){if(reason)*reason=why;};
    say(std::string());
    std::remove(out.c_str());
    if(fetch_skipped(url))
    {
        say("it didn't answer a moment ago");
        return FetchEnd::Unreachable;
    }
    int max_s=o.max_s;
    {
        std::lock_guard<std::mutex> l(g_mutex);
        if(g_have_deadline)
        {
            const long long left=std::chrono::duration_cast<std::chrono::seconds>(
                g_deadline-std::chrono::steady_clock::now()).count();
            if(left<2)
            {
                say("no time left for it in this look");
                return FetchEnd::Unreachable;
            }
            max_s=(int)std::min<long long>(max_s,left);
        }
    }
    const long long cap=o.max_bytes?o.max_bytes:(o.list?kListingMaxBytes:kDownloadMaxBytes);
    //(--disable-epsv: Wuhan's server needs it. -L: LINZ's downloads answer
    //with a redirect, whose empty body would be saved as the file)
    std::vector<std::string> args={curl_command(),"--disable-epsv","-f","-s","-L",
        "--connect-timeout",std::to_string(std::min(connect_s,max_s)),
        "--speed-limit","500","--speed-time",std::to_string(stall_s),
        "--max-time",std::to_string(max_s),"--max-filesize",curl_max_filesize(out,cap)};
    if(o.list)args.push_back("--list-only");
    if(o.head)args.push_back("--head");
    for(const std::string &a:{std::string("-o"),out,std::string("-w"),std::string("%{response_code} %{size_download}\n"),url})
        args.push_back(a);
    std::string resp;
    int rc=0;
    const auto begun=std::chrono::steady_clock::now();
    if(!bias_run_capture(args,resp,rc))
    {
        say("can't run "+curl_command());
        if(log)log("can't run "+curl_command()+", which does the downloads");
        return FetchEnd::Local;
    }
    if(o.head)std::remove(out.c_str());
    int code=0;
    double bytes=0;
    {
        std::istringstream in(resp);
        in>>code>>bytes;
    }
    FetchEnd end=fetch_judge(rc,code);
    //(a web server that won't say by HEAD is alive all the same)
    const bool mute=o.head&&((code==405)||(code==501));
    if(mute)end=FetchEnd::Unreachable;
    const std::string key=server_key(url);
    if((end==FetchEnd::Ok)||(end==FetchEnd::NotThere))note_answer(key);
    if(end==FetchEnd::Ok)return end;
    say(fetch_reason(rc,code));
    //(cut short by our own deadline: that says nothing about the server)
    const bool cut=(rc==28)&&(max_s<o.max_s)&&
                   (std::chrono::steady_clock::now()-begun>=std::chrono::milliseconds(max_s*1000-500));
    if((end==FetchEnd::Unreachable)&&!mute&&!cut)
    {
        //(no connection or login: dead, as far as this run goes. One that
        //answered and then failed gets a second chance)
        const bool dead=(code==421)||(rc==5)||(rc==6)||(rc==7)||(rc==67)||(rc==35)||(rc==60)||
                        ((rc==28)&&(bytes<=0));
        if(note_fault(key,dead)&&log)
            log(fetch_host(url)+" can't be reached ("+fetch_reason(rc,code)+"): not asked again for now");
    }
    if((end==FetchEnd::Local)&&log)log(fetch_reason(rc,code));
    return end;
}

}
