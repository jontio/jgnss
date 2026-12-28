#include "nmea_server.h"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdio>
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
#include <netinet/tcp.h>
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

namespace {

void non_blocking(sock_t s)
{
#ifdef _WIN32
    u_long nb=1;
    ioctlsocket(s,FIONBIO,&nb);
#else
    fcntl(s,F_SETFL,fcntl(s,F_GETFL,0)|O_NONBLOCK);
#endif
}

//(accept failed for want of a descriptor or buffer: it fails again at once
//while the listener's readable)
bool out_of_descriptors()
{
#ifdef _WIN32
    const int e=WSAGetLastError();
    return (e==WSAEMFILE)||(e==WSAENOBUFS);
#else
    return (errno==EMFILE)||(errno==ENFILE)||(errno==ENOBUFS)||(errno==ENOMEM);
#endif
}

//(a non-blocking call found nothing to do: nothing waiting, no room)
bool would_block()
{
#ifdef _WIN32
    return WSAGetLastError()==WSAEWOULDBLOCK;
#else
    return (errno==EAGAIN)||(errno==EWOULDBLOCK);
#endif
}

std::string address_text(const sockaddr_storage &a)
{
    char host[NI_MAXHOST]="";
    if(getnameinfo((const sockaddr*)&a,(a.ss_family==AF_INET6)?sizeof(sockaddr_in6):sizeof(sockaddr_in),
                   host,sizeof(host),nullptr,0,NI_NUMERICHOST)!=0)return "?";
    return host;
}

}

struct NmeaServer::Impl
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
        std::string out;          //waiting to go
        clock::time_point since;  //connected
        clock::time_point waiting;//sentences waiting since (or since the last went)
        size_t in=0;              //bytes it's sent
        std::string addr;
        bool drop=false;          //(set by send: closed here, in the server's thread)
        std::string why;          //(and why, for the log)
    };
    std::vector<Client> clients;
    clock::time_point accept_after;
    int accept_pause_ms=0;
    std::vector<std::string> notes;
    clock::time_point full_said,fds_said;
    long long served=0,dropped=0,turned_away=0;

    void note(const std::string &s)
    {
        if(notes.size()<20)notes.push_back(s);
    }

    int live() const
    {
        int n=0;
        for(const Client &c:clients)n+=(c.s!=BAD_SOCK)&&!c.drop;
        return n;
    }

    //a new connection: taken, or with max_clients already, turned away
    void take(sock_t s,const sockaddr_storage &a,clock::time_point now)
    {
        const std::string addr=address_text(a);
        if(live()>=std::max(1,set.max_clients))
        {
            close_sock(s);
            turned_away++;
            if(now-full_said>std::chrono::minutes(1))
            {
                full_said=now;
                note("NMEA over TCP: "+std::to_string(std::max(1,set.max_clients))+" clients at once, the most it takes: one from "+addr+
                     " turned away (more turned away in the next minute aren't said)");
            }
            return;
        }
        non_blocking(s);
        //(each sentence as it's written: Nagle's wait for the last one's
        //acknowledgement held a position back up to 200 ms)
        int on=1;
        setsockopt(s,IPPROTO_TCP,TCP_NODELAY,(const char*)&on,sizeof(on));
        //(and the system's buffer for it kept small, 32 kB, a minute of
        //positions at once a second: on its own Linux makes it megabytes on
        //this computer's loopback, so one that's stopped reading went that
        //far behind before max_queued saw it)
        int sb=32*1024;
        setsockopt(s,SOL_SOCKET,SO_SNDBUF,(const char*)&sb,sizeof(sb));
        Client c;
        c.s=s;
        c.since=c.waiting=now;
        c.addr=addr;
        clients.push_back(c);
        served++;
        note("NMEA over TCP: a client connected from "+addr+" ("+std::to_string(live())+" now)");
    }

    void run()
    {
        std::vector<pollfd_t> fds;
        while(!quit)
        {
            fds.clear();
            pollfd_t l{};
            l.fd=listener;
            l.events=(clock::now()>=accept_after)?POLLIN:0;
            fds.push_back(l);
            {
                std::lock_guard<std::mutex> lock(m);
                for(const Client &c:clients)
                {
                    pollfd_t f{};
                    f.fd=c.s;
                    f.events=POLLIN|(c.out.empty()?0:POLLOUT);
                    fds.push_back(f);
                }
            }
            //(10 ms: what send() queues meanwhile goes on the next round)
            const int r=poll_socks(fds.data(),fds.size(),10);
            if(r<0)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;
            }
            std::lock_guard<std::mutex> lock(m);
            if(fds[0].revents&POLLIN)
            {
                //(those waiting, up to 64 a round)
                for(int k=0;k<64;k++)
                {
                    sockaddr_storage a{};
                    socklen_t al=sizeof(a);
                    const sock_t s=accept(listener,(sockaddr*)&a,&al);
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
                            note("NMEA over TCP: no file descriptors left to take a connection (too many open): trying again in a moment");
                        }
                    }
                    else if(!none)accept_after=at+std::chrono::milliseconds(10);
                    break;
                }
            }
            const clock::time_point now=clock::now();
            for(size_t i=1;i<fds.size();i++)
            {
                //(the clients only change in this thread: the indices hold)
                Client &c=clients[i-1];
                bool drop=c.drop,gone=false;
                if(fds[i].revents&(POLLERR|POLLNVAL))gone=true;
                if(!drop&&!gone&&(fds[i].revents&(POLLIN|POLLHUP)))
                {
                    //(what it sends is left: read, up to 16 kB a round)
                    char buf[4096];
                    for(int k=0;k<4;k++)
                    {
                        const int n=(int)recv(c.s,buf,sizeof(buf),0);
                        if(n>0)
                        {
                            c.in+=(size_t)n;
                            if(n<(int)sizeof(buf))break;
                            continue;
                        }
                        if((n==0)||!would_block())gone=true;
                        break;
                    }
                    const double age=std::chrono::duration<double>(now-c.since).count();
                    if(!gone&&(c.in>set.max_in)&&(c.in>100.0*1024*std::max(1.0,age)))
                    {
                        drop=true;
                        c.why="sending far more than an NMEA client does ("+std::to_string(c.in/1024)+" kB in "+std::to_string((int)age)+" s)";
                    }
                }
                if(!drop&&!gone&&!c.out.empty()&&(fds[i].revents&POLLOUT))
                {
                    const int n=(int)::send(c.s,c.out.data(),(int)std::min(c.out.size(),(size_t)65536),SEND_FLAGS);
                    if(n>0)
                    {
                        c.out.erase(0,(size_t)n);
                        c.waiting=now;
                    }
                    else if((n<0)&&would_block()){}
                    else gone=true;
                }
                //(sentences waiting stall_s with nothing taken: a phone gone
                //without a word, or a client that doesn't read)
                if(!drop&&!gone&&!c.out.empty()&&(std::chrono::duration<double>(now-c.waiting).count()>set.stall_s))
                {
                    drop=true;
                    char b[64];
                    std::snprintf(b,sizeof b,"%.0f",set.stall_s);
                    c.why="it's taken nothing for "+std::string(b)+" s ("+std::to_string(c.out.size())+" bytes waiting): gone, or not reading";
                }
                if(drop||gone)
                {
                    close_sock(c.s);
                    c.s=BAD_SOCK;
                    if(drop)
                    {
                        dropped++;
                        note("NMEA over TCP: "+c.addr+" dropped: "+c.why+" ("+std::to_string(live())+" now)");
                    }
                    else note("NMEA over TCP: "+c.addr+" disconnected ("+std::to_string(live())+" now)");
                }
            }
            for(size_t i=clients.size();i-->0;)if(clients[i].s==BAD_SOCK)clients.erase(clients.begin()+(long)i);
        }
    }
};

NmeaServer::NmeaServer():impl(new Impl)
{
}

NmeaServer::~NmeaServer()
{
    stop();
}

bool NmeaServer::start(const Settings &s,std::string &error)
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
    //(an IPv6 address may come in brackets, [::1]; * is every address)
    std::string host=s.host;
    if((host.size()>=2)&&(host.front()=='[')&&(host.back()==']'))host=host.substr(1,host.size()-2);
    if(host=="*")host.clear();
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
        //(Windows: SO_REUSEADDR lets a second listener take the port too;
        //its exclusive use refuses a second, as Linux does)
#ifdef _WIN32
        setsockopt(l,SOL_SOCKET,SO_EXCLUSIVEADDRUSE,(const char*)&on,sizeof(on));
#else
        setsockopt(l,SOL_SOCKET,SO_REUSEADDR,(const char*)&on,sizeof(on));
#endif
        //(every address: IPv6's and IPv4's on the one socket, which Windows
        //doesn't do unless it's told)
        if(p->ai_family==AF_INET6)
        {
            int off=0;
            setsockopt(l,IPPROTO_IPV6,IPV6_V6ONLY,(const char*)&off,sizeof(off));
        }
        if((bind(l,p->ai_addr,(int)p->ai_addrlen)==0)&&(listen(l,16)==0))break;
        close_sock(l);
        l=BAD_SOCK;
    }
    freeaddrinfo(res);
    if(l==BAD_SOCK)
    {
        error="can't listen on "+s.host+":"+ps+" (in use? an address this computer hasn't?)";
        return false;
    }
    sockaddr_storage a{};
    socklen_t al=sizeof(a);
    if(getsockname(l,(sockaddr*)&a,&al)==0)
        impl->port=ntohs((a.ss_family==AF_INET6)?((sockaddr_in6*)&a)->sin6_port:((sockaddr_in*)&a)->sin_port);
    //(a connection gone between poll and accept: accept fails at once
    //rather than waiting for the next, every client held up meanwhile)
    non_blocking(l);
    impl->listener=l;
    impl->quit=false;
    impl->accept_after=Impl::clock::time_point();
    impl->accept_pause_ms=0;
    impl->notes.clear();
    impl->full_said=impl->fds_said=Impl::clock::now()-std::chrono::hours(1);
    impl->served=impl->dropped=impl->turned_away=0;
    impl->th=std::thread([this]{impl->run();});
    return true;
}

void NmeaServer::stop()
{
    if(impl->th.joinable())
    {
        //(what's queued goes first, for up to half a second: a replay's
        //last positions, given out just before its end, were lost)
        for(int i=0;i<50;i++)
        {
            {
                std::lock_guard<std::mutex> lock(impl->m);
                bool waiting=false;
                for(const Impl::Client &c:impl->clients)waiting|=(c.s!=BAD_SOCK)&&!c.drop&&!c.out.empty();
                if(!waiting)break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        impl->quit=true;
        impl->th.join();
    }
    std::lock_guard<std::mutex> lock(impl->m);
    for(Impl::Client &c:impl->clients)if(c.s!=BAD_SOCK)close_sock(c.s);
    impl->clients.clear();
    if(impl->listener!=BAD_SOCK)close_sock(impl->listener);
    impl->listener=BAD_SOCK;
}

bool NmeaServer::running() const
{
    return impl->th.joinable();
}

int NmeaServer::port() const
{
    return impl->port;
}

const NmeaServer::Settings &NmeaServer::settings() const
{
    return impl->set;
}

int NmeaServer::clients() const
{
    std::lock_guard<std::mutex> lock(impl->m);
    return impl->live();
}

long long NmeaServer::served() const
{
    std::lock_guard<std::mutex> lock(impl->m);
    return impl->served;
}

long long NmeaServer::dropped() const
{
    std::lock_guard<std::mutex> lock(impl->m);
    return impl->dropped;
}

long long NmeaServer::turned_away() const
{
    std::lock_guard<std::mutex> lock(impl->m);
    return impl->turned_away;
}

void NmeaServer::send(const std::string &sentences)
{
    if(sentences.empty())return;
    std::lock_guard<std::mutex> lock(impl->m);
    const Impl::clock::time_point now=Impl::clock::now();
    for(Impl::Client &c:impl->clients)
    {
        if(c.drop||(c.s==BAD_SOCK))continue;
        //(one this far behind is dropped, not queued for without end: its
        //positions are stale)
        if(c.out.size()+sentences.size()>impl->set.max_queued)
        {
            c.drop=true;
            c.why=std::to_string((c.out.size()+sentences.size())/1024)+" kB behind (not reading, or too slow a link)";
            c.out.clear();
            continue;
        }
        if(c.out.empty())c.waiting=now;
        c.out+=sentences;
    }
}

std::string NmeaServer::take_notes()
{
    std::lock_guard<std::mutex> lock(impl->m);
    std::string s;
    for(const std::string &n:impl->notes)s+=(s.empty()?"":"\n")+n;
    impl->notes.clear();
    return s;
}

}
