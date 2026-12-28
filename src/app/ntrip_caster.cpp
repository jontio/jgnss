#include "ntrip_caster.h"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <mutex>
#include <thread>
#include <vector>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
typedef SOCKET sock_t;
static const sock_t BAD_SOCK=INVALID_SOCKET;
static void close_sock(sock_t s){closesocket(s);}
static int poll_socks(WSAPOLLFD *f,size_t n,int ms){return WSAPoll(f,(ULONG)n,ms);}
typedef WSAPOLLFD pollfd_t;
#define SEND_FLAGS 0
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
typedef int sock_t;
static const sock_t BAD_SOCK=-1;
static void close_sock(sock_t s){::close(s);}
static int poll_socks(pollfd *f,size_t n,int ms){return ::poll(f,(nfds_t)n,ms);}
typedef pollfd pollfd_t;
#define SEND_FLAGS MSG_NOSIGNAL
#endif

namespace gnss {

static const char B64[]="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

std::string base64_encode(const std::string &s)
{
    std::string o;
    size_t i=0;
    for(;i+2<s.size();i+=3)
    {
        const unsigned v=((unsigned char)s[i]<<16)|((unsigned char)s[i+1]<<8)|(unsigned char)s[i+2];
        o+=B64[(v>>18)&63];
        o+=B64[(v>>12)&63];
        o+=B64[(v>>6)&63];
        o+=B64[v&63];
    }
    if(i+1==s.size())
    {
        const unsigned v=(unsigned char)s[i]<<16;
        o+=B64[(v>>18)&63];
        o+=B64[(v>>12)&63];
        o+="==";
    }
    else if(i+2==s.size())
    {
        const unsigned v=((unsigned char)s[i]<<16)|((unsigned char)s[i+1]<<8);
        o+=B64[(v>>18)&63];
        o+=B64[(v>>12)&63];
        o+=B64[(v>>6)&63];
        o+='=';
    }
    return o;
}

std::string base64_decode(const std::string &s)
{
    std::string o;
    unsigned v=0;
    int n=0;
    for(char c:s)
    {
        const char *p=std::strchr(B64,c);
        if(!p||!c)
        {
            if(c=='=')break;
            continue;
        }
        v=(v<<6)|(unsigned)(p-B64);
        if(++n==4)
        {
            o+=(char)((v>>16)&255);
            o+=(char)((v>>8)&255);
            o+=(char)(v&255);
            v=0;
            n=0;
        }
    }
    if(n==2)o+=(char)((v>>4)&255);
    else if(n==3)
    {
        o+=(char)((v>>10)&255);
        o+=(char)((v>>2)&255);
    }
    return o;
}

namespace {

std::string lower(std::string s)
{
    for(char &c:s)if((c>='A')&&(c<='Z'))c=(char)(c-'A'+'a');
    return s;
}

std::string trim(const std::string &s)
{
    size_t a=0,b=s.size();
    while((a<b)&&((s[a]==' ')||(s[a]=='\t')||(s[a]=='\r')))a++;
    while((b>a)&&((s[b-1]==' ')||(s[b-1]=='\t')||(s[b-1]=='\r')))b--;
    return s.substr(a,b-a);
}

//(two strings equal, in a time that doesn't depend on where they differ)
bool same_text(const std::string &a,const std::string &b)
{
    unsigned char d=(unsigned char)(a.size()!=b.size());
    const size_t n=std::max(a.size(),b.size());
    for(size_t i=0;i<n;i++)
        d|=(unsigned char)((i<a.size()?(unsigned char)a[i]:0)^(i<b.size()?(unsigned char)b[i]:0));
    return d==0;
}

//(accept failed because the process or the system has no descriptor or
//buffer left: it will fail again at once while the listener is readable)
bool out_of_descriptors()
{
#ifdef _WIN32
    const int e=WSAGetLastError();
    return (e==WSAEMFILE)||(e==WSAENOBUFS);
#else
    return (errno==EMFILE)||(errno==ENFILE)||(errno==ENOBUFS)||(errno==ENOMEM);
#endif
}

//(accept on the non-blocking listener found nothing more waiting)
bool would_block()
{
#ifdef _WIN32
    return WSAGetLastError()==WSAEWOULDBLOCK;
#else
    return (errno==EAGAIN)||(errno==EWOULDBLOCK);
#endif
}

//(a connection's address, as text: the wrong passwords are counted by it)
std::string address_text(const sockaddr_storage &a)
{
    char host[NI_MAXHOST]="";
    if(getnameinfo((const sockaddr*)&a,(a.ss_family==AF_INET6)?sizeof(sockaddr_in6):sizeof(sockaddr_in),
                   host,sizeof(host),nullptr,0,NI_NUMERICHOST)!=0)return "?";
    return host;
}

}

struct NtripCaster::Impl
{
    typedef std::chrono::steady_clock clock;
    Settings set;
    sock_t listener=BAD_SOCK;
    int port=0;
    std::thread th;
    std::atomic<bool> quit{false};
    mutable std::mutex m;
    struct Client
    {
        sock_t s=BAD_SOCK;
        int state=0;        //0 reading its request, 1 streaming, 2 closing once what's queued has gone,
                            //3 a refusal (a wrong password) held back until release, then 2
        bool v2=false;      //chunked
        std::string in,out;
        clock::time_point since,release;
        std::string addr;   //(where it's from: the wrong passwords are counted by it)
        bool drop=false;
        int mount=0;        //(the mountpoint it streams: 0 the caster's own, else extra's)
    };
    //(add_mount's: mountpoint k is extra[k-1]. The caster's own, 0, keeps
    //its fields below as they were: hello, bytes, served, lat and lon)
    struct Extra
    {
        std::string name;
        MountInfo info;
        std::string hello;
        long long bytes=0,served=0;
    };
    std::vector<Extra> extra;
    std::vector<Client> clients;
    //(wrong passwords from each address: how many in a row, and the last's
    //time. Each refusal is held back longer (1, 2, 4 ... 30 s), so passwords
    //can't be tried quickly; a right one clears it, ten quiet minutes too)
    struct Wrong
    {
        int n=0;
        clock::time_point last;
    };
    std::map<std::string,Wrong> wrong;
    //(accept failing for want of descriptors: the listener is left alone
    //until then, 100 ms doubling to 2 s while it goes on, rather than
    //asked again at once, which spun a core)
    clock::time_point accept_after;
    int accept_pause_ms=0;
    //(what the receiver's log should hear: take_notes)
    std::vector<std::string> notes;
    clock::time_point full_said,fds_said;
    long long turned_away=0,evicted=0;
    double lat=NAN,lon=NAN;
    long long served=0;
    long long bytes=0;
    //(set_hello's: each client's first bytes as its stream starts)
    std::string hello;
    std::chrono::steady_clock::time_point t0=std::chrono::steady_clock::now();
    static const size_t MAX_QUEUED=1<<20;

    //bytes queued for a client streaming: as they are (NTRIP 1), or a chunk (2)
    static void put(Client &c,const char *data,size_t n)
    {
        if(c.v2)
        {
            char h[24];
            snprintf(h,sizeof(h),"%zx\r\n",n);
            c.out+=h;
            c.out.append(data,n);
            c.out+="\r\n";
        }
        else c.out.append(data,n);
    }

    std::string table() const
    {
        //(bits a second over the time since the start)
        const double s=std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count();
        auto bps_of=[&](long long by){return (s>10)?(long long)std::llround(8.0*(double)by/s):0;};
        auto pos_of=[](double la,double lo)
        {
            char pos[64]="0.00;0.00";
            if(std::isfinite(la)&&std::isfinite(lo))snprintf(pos,sizeof(pos),"%.2f;%.2f",la,lo);
            return std::string(pos);
        };
        const bool auth=!set.user.empty()||!set.password.empty();
        std::string t="STR;"+set.mount+";"+set.identifier+";RTCM 3.3;"+set.format_details+";1;"+set.nav_systems+";gnss_receiver;;"+pos_of(lat,lon)+
                      ";0;0;gnss_receiver;none;"+(auth?"B":"N")+";N;"+std::to_string(bps_of(bytes))+";\r\n";
        //(the others: their own lines, but NMEA 0 (no GGA is asked for:
        //none is passed on), a single base (solution 0) and the caster's
        //authentication. A field can't have a ; in it)
        auto field=[](std::string v)
        {
            for(char &c:v)if((c==';')||(c=='\r')||(c=='\n'))c=' ';
            return v;
        };
        for(const Extra &x:extra)
        {
            const MountInfo &i=x.info;
            t+="STR;"+x.name+";"+field(i.identifier)+";"+field(i.format)+";"+field(i.format_details)+";"+field(i.carrier)+";"+field(i.nav_systems)+";"+
               field(i.network)+";"+field(i.country)+";"+pos_of(i.lat,i.lon)+";0;0;"+field(i.generator)+";none;"+(auth?"B":"N")+";N;"+
               std::to_string(bps_of(x.bytes))+";"+field(i.misc)+"\r\n";
        }
        return t+"ENDSOURCETABLE\r\n";
    }
    //(a mountpoint's number by its name: -1 none)
    int mount_of(const std::string &name) const
    {
        if(name==set.mount)return 0;
        for(size_t k=0;k<extra.size();k++)if(extra[k].name==name)return (int)k+1;
        return -1;
    }

    //a client's whole request: what to send back, and whether it streams
    void answer(Client &c)
    {
        const size_t end=c.in.find("\r\n\r\n");
        const std::string head=c.in.substr(0,end);
        c.in.erase(0,end+4);
        std::vector<std::string> lines;
        size_t p=0;
        while(p<=head.size())
        {
            size_t q=head.find('\n',p);
            if(q==std::string::npos)q=head.size();
            lines.push_back(trim(head.substr(p,q-p)));
            p=q+1;
        }
        std::string method,path,version;
        {
            const std::string &l=lines.empty()?std::string():lines[0];
            const size_t a=l.find(' '),b=(a==std::string::npos)?std::string::npos:l.find(' ',a+1);
            if(a!=std::string::npos)
            {
                method=l.substr(0,a);
                path=(b==std::string::npos)?l.substr(a+1):l.substr(a+1,b-a-1);
                if(b!=std::string::npos)version=l.substr(b+1);
            }
        }
        std::string auth;
        for(size_t i=1;i<lines.size();i++)
        {
            const size_t k=lines[i].find(':');
            if(k==std::string::npos)continue;
            const std::string name=lower(trim(lines[i].substr(0,k))),value=trim(lines[i].substr(k+1));
            if((name=="ntrip-version")&&(lower(value).find("ntrip/2")!=std::string::npos))c.v2=true;
            if(name=="authorization")auth=value;
        }
        const std::string server="Server: NTRIP gnss_receiver/1.0\r\n";
        const std::string v2h=c.v2?"Ntrip-Version: Ntrip/2.0\r\n":"";
        const std::string status_ok=c.v2?"HTTP/1.1 200 OK\r\n":"";
        if(method!="GET")
        {
            c.out=(c.v2?"HTTP/1.1":"HTTP/1.0")+std::string(" 400 Bad Request\r\n")+v2h+server+"Connection: close\r\n\r\n";
            c.state=2;
            return;
        }
        std::string mount=path;
        while(!mount.empty()&&(mount[0]=='/'))mount.erase(0,1);
        const int k=mount_of(mount);
        if(k<0)
        {
            const std::string t=table();
            if(c.v2)c.out=status_ok+v2h+server+"Content-Type: gnss/sourcetable\r\nContent-Length: "+std::to_string(t.size())+"\r\nConnection: close\r\n\r\n"+t;
            else c.out="SOURCETABLE 200 OK\r\n"+server+"Content-Type: text/plain\r\nContent-Length: "+std::to_string(t.size())+"\r\n\r\n"+t;
            c.state=2;
            return;
        }
        if(!set.user.empty()||!set.password.empty())
        {
            bool ok=false;
            if(lower(auth).rfind("basic ",0)==0)ok=same_text(base64_decode(trim(auth.substr(6))),set.user+":"+set.password);
            if(!ok)
            {
                c.out=(c.v2?"HTTP/1.1":"HTTP/1.0")+std::string(" 401 Unauthorized\r\n")+v2h+server+"WWW-Authenticate: Basic realm=\"/"+mount+"\"\r\n"
                      "Content-Type: text/html\r\nConnection: close\r\n\r\n<html><head><title>401 Unauthorized</title></head><body>401 Unauthorized</body></html>\r\n";
                //(held back: 1 s (wrong_delay_ms) for the first in a row
                //from its address, doubling to 30 s)
                const clock::time_point now=clock::now();
                Wrong &w=wrong_from(c.addr,now);
                w.n++;
                w.last=now;
                const int ms=(int)std::min<long long>(30000,(long long)std::max(1,set.wrong_delay_ms)<<std::min(w.n-1,5));
                c.state=3;
                c.release=now+std::chrono::milliseconds(ms);
                c.in.clear();
                if((w.n==1)||(w.n%10==0))
                {
                    char b[32];
                    std::snprintf(b,sizeof b,"%.1f s",ms/1000.0);
                    note("NTRIP caster: a wrong user or password from "+c.addr+" ("+std::to_string(w.n)+" in a row): "
                         "its answer held back "+b);
                }
                return;
            }
            wrong.erase(c.addr);
        }
        if(c.v2)c.out=status_ok+v2h+server+"Content-Type: gnss/data\r\nCache-Control: no-store, no-cache, max-age=0\r\nPragma: no-cache\r\nConnection: close\r\nTransfer-Encoding: chunked\r\n\r\n";
        else c.out="ICY 200 OK\r\n";
        c.state=1;
        c.in.clear();
        c.mount=k;
        if(k>0)extra[(size_t)k-1].served++;
        else served++;
        //(its first bytes (the base's datum; a relay's station and datum):
        //before anything send() queues)
        const std::string &h=(k>0)?extra[(size_t)k-1].hello:hello;
        if(!h.empty())put(c,h.data(),h.size());
    }

    //(an address's wrong passwords, forgotten after ten quiet minutes; the
    //table kept small whatever the addresses)
    Wrong &wrong_from(const std::string &addr,clock::time_point now)
    {
        if(wrong.size()>4096)
        {
            for(auto it=wrong.begin();it!=wrong.end();)
                if(now-it->second.last>std::chrono::minutes(10))it=wrong.erase(it);
                else ++it;
            if(wrong.size()>4096)wrong.clear();
        }
        Wrong &w=wrong[addr];
        if((w.n>0)&&(now-w.last>std::chrono::minutes(10)))w.n=0;
        return w;
    }

    void note(const std::string &s)
    {
        if(notes.size()<20)notes.push_back(s);
    }

    //a new connection: taken, or (with max_clients already) the oldest that
    //hasn't asked for anything yet closed to make room, else turned away
    void take(sock_t s,const sockaddr_storage &a,clock::time_point now)
    {
#ifdef _WIN32
        u_long nb=1;
        ioctlsocket(s,FIONBIO,&nb);
#else
        fcntl(s,F_SETFL,fcntl(s,F_GETFL,0)|O_NONBLOCK);
#endif
        const size_t most=(size_t)std::max(1,set.max_clients);
        size_t live=0;
        for(const Client &c:clients)live+=(!c.drop&&(c.s!=BAD_SOCK));
        if(live>=most)
        {
            size_t oldest=clients.size();
            for(size_t i=0;i<clients.size();i++)
                if((clients[i].state==0)&&!clients[i].drop&&((oldest==clients.size())||(clients[i].since<clients[oldest].since)))oldest=i;
            if(oldest<clients.size())
            {
                clients[oldest].drop=true;
                evicted++;
            }
            else
            {
                close_sock(s);
                turned_away++;
                s=BAD_SOCK;
            }
            if(now-full_said>std::chrono::minutes(1))
            {
                full_said=now;
                note("NTRIP caster: "+std::to_string(most)+" connections at once, the most it takes: the oldest still to ask "
                     "for the stream closed for a new one, or the new one turned away (a flood of connections?)");
            }
            if(s==BAD_SOCK)return;
        }
        Client c;
        c.s=s;
        c.since=now;
        c.addr=address_text(a);
        clients.push_back(c);
    }

    void run()
    {
        std::vector<pollfd_t> fds;
        while(!quit)
        {
            fds.clear();
            pollfd_t l{};
            l.fd=listener;
            //(while accept is paused the listener is asked nothing)
            l.events=(clock::now()>=accept_after)?POLLIN:0;
            fds.push_back(l);
            {
                std::lock_guard<std::mutex> lock(m);
                for(const Client &c:clients)
                {
                    pollfd_t f{};
                    f.fd=c.s;
                    f.events=POLLIN|((c.out.empty()||(c.state==3))?0:POLLOUT);
                    fds.push_back(f);
                }
            }
            const int r=poll_socks(fds.data(),fds.size(),50);
            if(r<0)
            {
                //(poll itself failing (a signal, no memory): a moment, not a spin)
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;
            }
            std::lock_guard<std::mutex> lock(m);
            if(fds[0].revents&POLLIN)
            {
                //(every connection waiting, up to 64 a round: a burst is
                //taken at once, not one a round with the rest's SYNs
                //dropped by a full backlog meanwhile)
                for(int k=0;k<64;k++)
                {
                    sockaddr_storage a{};
                    socklen_t al=sizeof(a);
                    sock_t s=accept(listener,(sockaddr*)&a,&al);
                    const bool exhausted=(s==BAD_SOCK)&&out_of_descriptors(),none=(s==BAD_SOCK)&&would_block();
                    const clock::time_point at=clock::now();
                    if(s!=BAD_SOCK)
                    {
                        accept_pause_ms=0;
                        take(s,a,at);
                        continue;
                    }
                    if(exhausted)
                    {
                        accept_pause_ms=accept_pause_ms?std::min(2000,2*accept_pause_ms):100;
                        accept_after=at+std::chrono::milliseconds(accept_pause_ms);
                        if(at-fds_said>std::chrono::minutes(1))
                        {
                            fds_said=at;
                            note("NTRIP caster: no file descriptors left to take a connection (too many open): "
                                 "trying again in a moment");
                        }
                    }
                    //(anything else but none waiting (a connection that went
                    //before it was taken): a short pause all the same, never
                    //a spin)
                    else if(!none)accept_after=at+std::chrono::milliseconds(10);
                    break;
                }
            }
            const auto now=std::chrono::steady_clock::now();
            for(size_t i=1;i<fds.size();i++)
            {
                Client &c=clients[i-1];
                bool drop=c.drop;
                if(fds[i].revents&(POLLERR|POLLNVAL))drop=true;
                if(!drop&&(fds[i].revents&(POLLIN|POLLHUP)))
                {
                    char buf[4096];
                    const int n=(int)recv(c.s,buf,sizeof(buf),0);
                    if(n<=0)drop=true;
                    else if(c.state==0)
                    {
                        c.in.append(buf,(size_t)n);
                        if(c.in.find("\r\n\r\n")!=std::string::npos)answer(c);
                        else if(c.in.size()>8192)drop=true;
                    }
                    //(streaming: an NMEA GGA or anything else, read and left;
                    //a refusal held back: what comes meanwhile is left too)
                }
                //(a request that doesn't come in 15 s)
                if((c.state==0)&&(now-c.since>std::chrono::seconds(15)))drop=true;
                //(a refusal held back: sent once its time has come)
                if((c.state==3)&&(now>=c.release))c.state=2;
                if(!drop&&!c.out.empty()&&(c.state!=3)&&(fds[i].revents&POLLOUT))
                {
                    const int n=(int)::send(c.s,c.out.data(),(int)std::min(c.out.size(),(size_t)65536),SEND_FLAGS);
                    if(n>0)c.out.erase(0,(size_t)n);
                    else drop=true;
                }
                if((c.state==2)&&c.out.empty())drop=true;
                if(drop)
                {
                    close_sock(c.s);
                    c.s=BAD_SOCK;
                }
            }
            for(size_t i=clients.size();i-->0;)if(clients[i].s==BAD_SOCK)clients.erase(clients.begin()+(long)i);
        }
    }
};

NtripCaster::NtripCaster():impl(new Impl)
{
}

NtripCaster::~NtripCaster()
{
    stop();
}

bool NtripCaster::start(const Settings &s,std::string &error)
{
    stop();
    impl->set=s;
#ifdef _WIN32
    WSADATA wsa;
    WSAStartup(MAKEWORD(2,2),&wsa);
#endif
    addrinfo hints{},*res=nullptr;
    hints.ai_family=AF_UNSPEC;
    hints.ai_socktype=SOCK_STREAM;
    hints.ai_flags=AI_PASSIVE;
    const std::string ps=std::to_string(s.port);
    //(an IPv6 address may come in brackets, [::1])
    std::string host=s.host;
    if((host.size()>=2)&&(host.front()=='[')&&(host.back()==']'))host=host.substr(1,host.size()-2);
    if((getaddrinfo(host.empty()?nullptr:host.c_str(),ps.c_str(),&hints,&res)!=0)||!res)
    {
        error="can't listen on "+s.host+":"+ps;
        return false;
    }
    sock_t l=BAD_SOCK;
    for(addrinfo *p=res;p;p=p->ai_next)
    {
        l=socket(p->ai_family,p->ai_socktype,p->ai_protocol);
        if(l==BAD_SOCK)continue;
        int on=1;
        //(Windows: SO_REUSEADDR lets a second listener take the port too, a
        //receiver left running and a new one both on it; its exclusive use
        //refuses the second, as Linux does)
#ifdef _WIN32
        setsockopt(l,SOL_SOCKET,SO_EXCLUSIVEADDRUSE,(const char*)&on,sizeof(on));
#else
        setsockopt(l,SOL_SOCKET,SO_REUSEADDR,(const char*)&on,sizeof(on));
#endif
        //(every address: IPv6's and IPv4's on the one socket. Windows makes
        //an IPv6 socket IPv6 only unless told otherwise (Linux doesn't): its
        //caster listened on [::] alone, and nothing on IPv4 (127.0.0.1, the
        //LAN's, Tailscale's) could connect, 3 December)
        if(p->ai_family==AF_INET6)
        {
            int off=0;
            setsockopt(l,IPPROTO_IPV6,IPV6_V6ONLY,(const char*)&off,sizeof(off));
        }
        if((bind(l,p->ai_addr,(int)p->ai_addrlen)==0)&&(listen(l,32)==0))break;
        close_sock(l);
        l=BAD_SOCK;
    }
    freeaddrinfo(res);
    if(l==BAD_SOCK)
    {
        error="can't listen on "+s.host+":"+ps+" (in use?)";
        return false;
    }
    sockaddr_storage a{};
    socklen_t al=sizeof(a);
    if(getsockname(l,(sockaddr*)&a,&al)==0)
        impl->port=ntohs((a.ss_family==AF_INET6)?((sockaddr_in6*)&a)->sin6_port:((sockaddr_in*)&a)->sin_port);
    //(the listener non-blocking: a connection gone between poll and accept
    //makes accept fail at once rather than wait for the next one, with every
    //client's stream held up meanwhile)
#ifdef _WIN32
    {
        u_long nb=1;
        ioctlsocket(l,FIONBIO,&nb);
    }
#else
    fcntl(l,F_SETFL,fcntl(l,F_GETFL,0)|O_NONBLOCK);
#endif
    impl->listener=l;
    impl->quit=false;
    impl->t0=std::chrono::steady_clock::now();
    impl->wrong.clear();
    impl->notes.clear();
    impl->accept_after=Impl::clock::time_point();
    impl->accept_pause_ms=0;
    impl->full_said=impl->fds_said=impl->t0-std::chrono::hours(1);
    impl->turned_away=impl->evicted=0;
    impl->th=std::thread([this]{impl->run();});
    return true;
}

void NtripCaster::stop()
{
    if(impl->th.joinable())
    {
        impl->quit=true;
        impl->th.join();
    }
    std::lock_guard<std::mutex> lock(impl->m);
    for(Impl::Client &c:impl->clients)close_sock(c.s);
    impl->clients.clear();
    if(impl->listener!=BAD_SOCK)close_sock(impl->listener);
    impl->listener=BAD_SOCK;
}

int NtripCaster::port() const
{
    return impl->port;
}

int NtripCaster::clients() const
{
    std::lock_guard<std::mutex> lock(impl->m);
    int n=0;
    for(const Impl::Client &c:impl->clients)n+=(c.state==1);
    return n;
}

long long NtripCaster::served() const
{
    std::lock_guard<std::mutex> lock(impl->m);
    return impl->served;
}

void NtripCaster::set_position(double lat,double lon)
{
    std::lock_guard<std::mutex> lock(impl->m);
    impl->lat=lat;
    impl->lon=lon;
}

void NtripCaster::send(const uint8_t *data,size_t n)
{
    send(0,data,n,nullptr);
}

void NtripCaster::set_hello(const std::vector<uint8_t> &by)
{
    set_hello(0,by);
}

int NtripCaster::clients(int mount) const
{
    std::lock_guard<std::mutex> lock(impl->m);
    int n=0;
    for(const Impl::Client &c:impl->clients)n+=(c.state==1)&&(c.mount==mount);
    return n;
}

long long NtripCaster::served(int mount) const
{
    std::lock_guard<std::mutex> lock(impl->m);
    if(mount==0)return impl->served;
    return ((mount>0)&&((size_t)mount<=impl->extra.size()))?impl->extra[(size_t)mount-1].served:0;
}

int NtripCaster::add_mount(const std::string &name,const MountInfo &info)
{
    std::lock_guard<std::mutex> lock(impl->m);
    if(name.empty()||(name.size()>100)||(impl->mount_of(name)>=0))return -1;
    for(const char c:name)
        if(!(((c>='A')&&(c<='Z'))||((c>='a')&&(c<='z'))||((c>='0')&&(c<='9'))||(c=='_')||(c=='.')||(c=='-')))return -1;
    Impl::Extra x;
    x.name=name;
    x.info=info;
    impl->extra.push_back(x);
    return (int)impl->extra.size();
}

void NtripCaster::set_mount_info(int mount,const MountInfo &info)
{
    std::lock_guard<std::mutex> lock(impl->m);
    if((mount>0)&&((size_t)mount<=impl->extra.size()))impl->extra[(size_t)mount-1].info=info;
}

void NtripCaster::send(int mount,const uint8_t *data,size_t n,const std::vector<uint8_t> *hello)
{
    std::lock_guard<std::mutex> lock(impl->m);
    if((mount<0)||((size_t)mount>impl->extra.size()))return;
    if(n)
    {
        if(mount==0)impl->bytes+=(long long)n;
        else impl->extra[(size_t)mount-1].bytes+=(long long)n;
        for(Impl::Client &c:impl->clients)
        {
            if((c.state!=1)||c.drop||(c.mount!=mount))continue;
            if(c.out.size()>Impl::MAX_QUEUED)
            {
                c.drop=true;
                c.out.clear();
                continue;
            }
            Impl::put(c,(const char*)data,n);
        }
    }
    if(hello)((mount==0)?impl->hello:impl->extra[(size_t)mount-1].hello).assign(hello->begin(),hello->end());
}

void NtripCaster::set_hello(int mount,const std::vector<uint8_t> &by)
{
    std::lock_guard<std::mutex> lock(impl->m);
    if((mount<0)||((size_t)mount>impl->extra.size()))return;
    ((mount==0)?impl->hello:impl->extra[(size_t)mount-1].hello).assign(by.begin(),by.end());
}

std::vector<std::string> NtripCaster::mounts() const
{
    std::lock_guard<std::mutex> lock(impl->m);
    std::vector<std::string> v{impl->set.mount};
    for(const Impl::Extra &x:impl->extra)v.push_back(x.name);
    return v;
}

std::string NtripCaster::sourcetable() const
{
    std::lock_guard<std::mutex> lock(impl->m);
    return impl->table();
}

std::string NtripCaster::take_notes()
{
    std::lock_guard<std::mutex> lock(impl->m);
    std::string s;
    for(const std::string &n:impl->notes)s+=(s.empty()?"":"\n")+n;
    impl->notes.clear();
    return s;
}

long long NtripCaster::turned_away() const
{
    std::lock_guard<std::mutex> lock(impl->m);
    return impl->turned_away+impl->evicted;
}

int NtripCaster::connections() const
{
    std::lock_guard<std::mutex> lock(impl->m);
    int n=0;
    for(const Impl::Client &c:impl->clients)n+=(c.s!=BAD_SOCK)&&!c.drop;
    return n;
}

}
