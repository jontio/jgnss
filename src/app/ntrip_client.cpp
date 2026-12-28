#include "ntrip_client.h"
#include "ntrip_caster.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <vector>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <mutex>
#include <thread>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
typedef SOCKET sock_t;
static const sock_t BAD_SOCK=INVALID_SOCKET;
static void close_sock(sock_t s){closesocket(s);}
static int poll_socks(WSAPOLLFD *f,size_t n,int ms){return WSAPoll(f,(ULONG)n,ms);}
typedef WSAPOLLFD pollfd_t;
static void set_nonblocking(sock_t s,bool on){u_long m=on?1:0;ioctlsocket(s,FIONBIO,&m);}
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
static void set_nonblocking(sock_t s,bool on){int fl=fcntl(s,F_GETFL,0);fcntl(s,F_SETFL,on?(fl|O_NONBLOCK):(fl&~O_NONBLOCK));}
#define SEND_FLAGS MSG_NOSIGNAL
#endif

namespace gnss {

namespace {

double now_s()
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

//an address of host:port, as getaddrinfo gives it
struct Addr
{
    sockaddr_storage a;
    socklen_t len=0;
    int family=0,type=0,proto=0;
};

//host:port's addresses within timeout_s, while *stop isn't set. getaddrinfo
//has no timeout of its own (a phone's hotspot out of coverage can hold it
//tens of seconds, and the receiver couldn't stop meanwhile), so it runs on
//a thread of its own, left to finish by itself if it's too slow
bool resolve(const std::string &host,int port,double timeout_s,const std::atomic<bool> *stop,std::vector<Addr> &out)
{
    struct R
    {
        std::mutex m;
        std::condition_variable cv;
        bool done=false;
        std::vector<Addr> a;
    };
    auto r=std::make_shared<R>();
    std::thread([r,host,port]
    {
        addrinfo hints;
        memset(&hints,0,sizeof(hints));
        hints.ai_family=AF_UNSPEC;
        hints.ai_socktype=SOCK_STREAM;
        addrinfo *res=nullptr;
        std::vector<Addr> v;
        if((getaddrinfo(host.c_str(),std::to_string(port).c_str(),&hints,&res)==0)&&res)
        {
            for(addrinfo *a=res;a;a=a->ai_next)
            {
                if(a->ai_addrlen>sizeof(sockaddr_storage))continue;
                Addr x;
                memset(&x.a,0,sizeof(x.a));
                memcpy(&x.a,a->ai_addr,a->ai_addrlen);
                x.len=(socklen_t)a->ai_addrlen;
                x.family=a->ai_family;
                x.type=a->ai_socktype;
                x.proto=a->ai_protocol;
                v.push_back(x);
            }
            freeaddrinfo(res);
        }
        std::lock_guard<std::mutex> l(r->m);
        r->a=std::move(v);
        r->done=true;
        r->cv.notify_all();
    }).detach();
    const auto until=std::chrono::steady_clock::now()+std::chrono::milliseconds((long long)(timeout_s*1000));
    std::unique_lock<std::mutex> l(r->m);
    while(!r->done)
    {
        if(stop&&*stop)return false;
        const auto now=std::chrono::steady_clock::now();
        if(now>=until)return false;
        r->cv.wait_until(l,std::min(until,now+std::chrono::milliseconds(200)));
    }
    out=r->a;
    return !out.empty();
}

//a TCP connection to host:port within timeout_s, BAD_SOCK if not. Every
//address at once (IPv4's and IPv6's: whichever answers first, so a route
//that's broken on one doesn't hold up the other), polled a fifth of a
//second at a time so *stop ends it. cache (if given): the address that last
//worked, tried when the name can't be looked up (DNS slow or down as a
//hotspot comes back), and set to the one that connects
sock_t connect_to(const std::string &host,int port,double timeout_s,std::string &error,const std::atomic<bool> *stop=nullptr,std::vector<Addr> *cache=nullptr)
{
#ifdef _WIN32
    static bool wsa=false;
    if(!wsa)
    {
        WSADATA d;
        WSAStartup(MAKEWORD(2,2),&d);
        wsa=true;
    }
#endif
    const std::string ps=std::to_string(port);
    std::vector<Addr> addrs;
    if(!resolve(host,port,std::min(timeout_s,10.0),stop,addrs))
    {
        if(stop&&*stop)
        {
            error="stopped";
            return BAD_SOCK;
        }
        if(!cache||cache->empty())
        {
            error="can't find "+host;
            return BAD_SOCK;
        }
        addrs=*cache;
    }
    std::vector<sock_t> socks;
    std::vector<size_t> which;
    sock_t won=BAD_SOCK;
    size_t won_i=0;
    for(size_t i=0;i<addrs.size();i++)
    {
        const Addr &a=addrs[i];
        sock_t s=socket(a.family,a.type,a.proto);
        if(s==BAD_SOCK)continue;
        set_nonblocking(s,true);
        if(::connect(s,(const sockaddr*)&a.a,(int)a.len)==0)
        {
            won=s;
            won_i=i;
            break;
        }
        socks.push_back(s);
        which.push_back(i);
    }
    const double t0=now_s();
    while((won==BAD_SOCK)&&!socks.empty()&&(now_s()-t0<timeout_s)&&!(stop&&*stop))
    {
        std::vector<pollfd_t> p(socks.size());
        for(size_t i=0;i<socks.size();i++)
        {
            p[i].fd=socks[i];
            p[i].events=POLLOUT;
            p[i].revents=0;
        }
        if(poll_socks(p.data(),p.size(),200)<=0)continue;
        for(size_t i=0;i<socks.size();)
        {
            if(!p[i].revents)
            {
                i++;
                continue;
            }
            int err=0;
            socklen_t len=sizeof(err);
            getsockopt(socks[i],SOL_SOCKET,SO_ERROR,(char*)&err,&len);
            if((err==0)&&(won==BAD_SOCK))
            {
                won=socks[i];
                won_i=which[i];
            }
            else close_sock(socks[i]);
            socks.erase(socks.begin()+(long)i);
            which.erase(which.begin()+(long)i);
            p.erase(p.begin()+(long)i);
        }
    }
    for(sock_t s:socks)close_sock(s);
    if(won==BAD_SOCK)
    {
        error=(stop&&*stop)?std::string("stopped"):("can't connect to "+host+":"+ps);
        return BAD_SOCK;
    }
    if(cache)*cache=std::vector<Addr>{addrs[won_i]};
    return won;
}

bool send_all(sock_t s,const std::string &d)
{
    size_t at=0;
    while(at<d.size())
    {
        pollfd_t p;
        p.fd=s;
        p.events=POLLOUT;
        p.revents=0;
        if(poll_socks(&p,1,5000)!=1)return false;
        const long n=(long)::send(s,d.data()+at,(int)(d.size()-at),SEND_FLAGS);
        if(n<=0)return false;
        at+=(size_t)n;
    }
    return true;
}

//up to n bytes within ms: >0 bytes, 0 none yet, -1 closed or an error
long recv_some(sock_t s,char *b,size_t n,int ms)
{
    pollfd_t p;
    p.fd=s;
    p.events=POLLIN;
    p.revents=0;
    const int r=poll_socks(&p,1,ms);
    if(r<0)return -1;
    if(r==0)return 0;
    const long k=(long)::recv(s,b,(int)n,0);
    return (k<=0)?-1:k;
}

std::string lower(std::string s)
{
    for(char &c:s)c=(char)std::tolower((unsigned char)c);
    return s;
}

//a GGA for where the receiver is, at the system clock's time
std::string make_gga(double lat,double lon,double h)
{
    const std::time_t t=std::time(nullptr);
    std::tm u;
#ifdef _WIN32
    gmtime_s(&u,&t);
#else
    gmtime_r(&t,&u);
#endif
    const double alat=std::abs(lat),alon=std::abs(lon);
    const int dlat=(int)alat,dlon=(int)alon;
    char b[160];
    snprintf(b,sizeof(b),"GPGGA,%02d%02d%02d.00,%02d%08.5f,%c,%03d%08.5f,%c,1,10,1.0,%.1f,M,0.0,M,,",u.tm_hour,u.tm_min,u.tm_sec,
             dlat,(alat-dlat)*60,(lat<0)?'S':'N',dlon,(alon-dlon)*60,(lon<0)?'W':'E',h);
    unsigned cs=0;
    for(const char *p=b;*p;p++)cs^=(unsigned char)*p;
    char o[200];
    snprintf(o,sizeof(o),"$%s*%02X\r\n",b,cs);
    return o;
}

}

struct NtripClient::Impl
{
    Settings s;
    std::function<void(const std::string&)> log;
    NtripClient *owner=nullptr;
    std::thread th;
    std::atomic<bool> stop_flag{false},conn{false};
    std::atomic<long long> nbytes{0};
    std::atomic<double> last_data{NAN};
    mutable std::mutex m;
    std::string st="idle";
    double lat=NAN,lon=NAN,h=0;
    FILE *rec=nullptr;
    double rec_flushed=0;
    std::vector<Addr> addr_cache;//(the caster's address that last worked)

    void say(const std::string &x){if(log)log("NTRIP "+s.host+":"+std::to_string(s.port)+"/"+s.mount+": "+x);}
    void set_state(const std::string &x){std::lock_guard<std::mutex> l(m);st=x;}

    //one connection: 0 it ended (connect again), 1 refused (wait long), -1
    //the caster doesn't speak NTRIP 2 (try 1)
    int session(int version)
    {
        std::string err;
        set_state("connecting");
        sock_t so=connect_to(s.host,s.port,10,err,&stop_flag,&addr_cache);
        if(so==BAD_SOCK)
        {
            say(err);
            return 0;
        }
        std::string req;
        const std::string auth=s.user.empty()?std::string():("Authorization: Basic "+base64_encode(s.user+":"+s.password)+"\r\n");
        if(version==2)req="GET /"+s.mount+" HTTP/1.1\r\nHost: "+s.host+"\r\nNtrip-Version: Ntrip/2.0\r\nUser-Agent: NTRIP gnss_receiver/1.0\r\n"+auth+"Connection: close\r\n\r\n";
        else req="GET /"+s.mount+" HTTP/1.0\r\nUser-Agent: NTRIP gnss_receiver/1.0\r\n"+auth+"\r\n";
        if(!send_all(so,req))
        {
            close_sock(so);
            say("the request couldn't be sent");
            return 0;
        }
        //(the answer's header)
        std::string head;
        char b[8192];
        const double t0=now_s();
        bool icy=false;
        size_t body=std::string::npos;
        while(!stop_flag&&(now_s()-t0<15))
        {
            const long k=recv_some(so,b,sizeof(b),500);
            if(k<0)break;
            head.append(b,(size_t)k);
            if((head.size()>=12)&&(head.compare(0,10,"ICY 200 OK")==0))
            {
                const size_t e=head.find("\r\n");
                if(e!=std::string::npos)
                {
                    icy=true;
                    body=e+2;
                    if(head.compare(body,2,"\r\n")==0)body+=2;
                    break;
                }
            }
            const size_t e=head.find("\r\n\r\n");
            if(e!=std::string::npos)
            {
                body=e+4;
                break;
            }
        }
        if(body==std::string::npos)
        {
            close_sock(so);
            say(head.empty()?std::string("no answer"):("an answer that isn't NTRIP: "+head.substr(0,head.find("\r\n"))));
            return head.empty()?0:((version==2)?-1:0);
        }
        const std::string first=head.substr(0,head.find("\r\n"));
        bool chunked=false;
        if(!icy)
        {
            if(first.compare(0,19,"SOURCETABLE 200 OK")==0)
            {
                close_sock(so);
                say("no mount point "+s.mount+" (the caster sent its sourcetable)");
                return 1;
            }
            int code=0;
            {
                const size_t sp=first.find(' ');
                if(sp!=std::string::npos)code=atoi(first.c_str()+sp+1);
            }
            if((code==401)||(code==403))
            {
                close_sock(so);
                say("refused: "+first+(s.user.empty()?" (no user given)":" (the user or password isn't right)"));
                return 1;
            }
            if(code!=200)
            {
                close_sock(so);
                say("refused: "+first);
                return (version==2)?-1:1;
            }
            const std::string hl=lower(head.substr(0,body));
            //(NTRIP 2's answer for a mount it hasn't: its sourcetable)
            if(hl.find("gnss/sourcetable")!=std::string::npos)
            {
                close_sock(so);
                say("no mount point "+s.mount+" (the caster sent its sourcetable)");
                return 1;
            }
            chunked=hl.find("transfer-encoding: chunked")!=std::string::npos;
        }
        say(std::string("connected (")+(icy?"NTRIP 1":"NTRIP 2")+(chunked?", chunked":"")+")");
        conn=true;
        set_state("connected");
        std::string data=head.substr(body);
        //(chunked: the size line, then that many bytes, then CRLF)
        std::string cbuf;
        long long cleft=-1;
        auto deliver=[&](const char *p,size_t n)
        {
            if(!n)return;
            nbytes+=(long long)n;
            last_data=now_s();
            if(rec)
            {
                fwrite(p,1,n,rec);
                //(every few seconds to the disk: a receiver killed keeps its recording)
                if(now_s()-rec_flushed>5)
                {
                    fflush(rec);
                    rec_flushed=now_s();
                }
            }
            if(owner->on_data)owner->on_data((const uint8_t*)p,n);
        };
        //(chunked: cleft -1 waiting for a size line, >0 bytes of a chunk
        //still to come, -2 the CRLF after one)
        auto feed=[&](const char *p,size_t n)->bool
        {
            if(!chunked)
            {
                deliver(p,n);
                return true;
            }
            cbuf.append(p,n);
            size_t i=0;
            while(true)
            {
                if(cleft==-1)
                {
                    const size_t e=cbuf.find("\r\n",i);
                    if(e==std::string::npos)break;
                    const long long sz=strtoll(cbuf.substr(i,e-i).c_str(),nullptr,16);
                    i=e+2;
                    if(sz<=0)return false;
                    cleft=sz;
                }
                else if(cleft>0)
                {
                    const size_t k=(size_t)std::min<long long>(cleft,(long long)(cbuf.size()-i));
                    if(!k)break;
                    deliver(cbuf.data()+i,k);
                    i+=k;
                    cleft-=(long long)k;
                    if(cleft==0)cleft=-2;
                }
                else
                {
                    if(cbuf.size()-i<2)break;
                    i+=2;
                    cleft=-1;
                }
            }
            cbuf.erase(0,i);
            return true;
        };
        bool ok=feed(data.data(),data.size());
        last_data=now_s();
        double gga_t=-1e9;
        while(ok&&!stop_flag)
        {
            if(s.send_gga)
            {
                double la,lo,hh;
                {
                    std::lock_guard<std::mutex> l(m);
                    la=lat;
                    lo=lon;
                    hh=h;
                }
                if(std::isfinite(la)&&(now_s()-gga_t>=10))
                {
                    gga_t=now_s();
                    if(!send_all(so,make_gga(la,lo,hh)))break;
                }
            }
            const long k=recv_some(so,b,sizeof(b),1000);
            if(k<0)
            {
                say("the caster closed the connection");
                break;
            }
            if(k>0)ok=feed(b,(size_t)k);
            //(a phone's hotspot out of coverage: the connection open, nothing
            //coming. The corrections come every second)
            if(now_s()-last_data>15)
            {
                say("no data for 15 s");
                break;
            }
        }
        close_sock(so);
        conn=false;
        return 0;
    }

    void run()
    {
        if(!s.record_file.empty())
        {
            rec=fopen(s.record_file.c_str(),"ab");
            if(!rec)say("can't write "+s.record_file);
        }
        int version=2;
        double wait=2;
        bool delivered=false;//(a session's ever had data)
        int refusals=0;      //(in a row)
        while(!stop_flag)
        {
            const long long before=nbytes;
            const int r=session(version);
            if(stop_flag)break;
            const bool got=nbytes>before;
            if(got)
            {
                delivered=true;
                refusals=0;
                wait=2;
            }
            if(r<0)
            {
                version=1;
                continue;
            }
            //(NTRIP 1 got nothing: NTRIP 2 again next time. A header cut
            //short by a dropout, or a caster restarting, sends it to 1)
            if((version==1)&&!got)version=2;
            //(refused, or no such mount: before it's ever worked, the login
            //or the mount is wrong, so 5 minutes. After, a caster's refusal is
            //often for a while (the base reconnecting to it sends its
            //sourcetable; a caster that takes one connection a login still
            //holding the last, which the hotspot dropped, until it times
            //out), so the usual waits (2 to 10 s) for 5 minutes, then 5
            //minutes between)
            bool long_wait=false;
            if(r==1)long_wait=!delivered||(++refusals>30);
            const double w=long_wait?300:wait;
            if(!long_wait)wait=std::min(10.0,wait*2);
            set_state(long_wait?"refused: waiting 5 minutes":((r==1)?"refused: trying again":"waiting"));
            const double t0=now_s();
            while(!stop_flag&&(now_s()-t0<w))std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
        if(rec)fclose(rec);
        rec=nullptr;
        set_state("stopped");
    }
};

NtripClient::NtripClient(const Settings &s,std::function<void(const std::string&)> log)
    :impl(new Impl)
{
    impl->s=s;
    impl->log=log;
    impl->owner=this;
}

NtripClient::~NtripClient()
{
    stop();
}

void NtripClient::start()
{
    if(impl->th.joinable())return;
    impl->stop_flag=false;
    impl->th=std::thread([this]{impl->run();});
}

void NtripClient::stop()
{
    impl->stop_flag=true;
    if(impl->th.joinable())impl->th.join();
}

void NtripClient::set_position(double lat,double lon,double h)
{
    std::lock_guard<std::mutex> l(impl->m);
    impl->lat=lat;
    impl->lon=lon;
    impl->h=h;
}

bool NtripClient::connected() const {return impl->conn;}
long long NtripClient::bytes() const {return impl->nbytes;}
double NtripClient::seconds_since_data() const
{
    const double t=impl->last_data;
    return std::isfinite(t)?now_s()-t:NAN;
}
std::string NtripClient::state() const
{
    std::lock_guard<std::mutex> l(impl->m);
    return impl->st;
}

bool NtripClient::parse_target(const std::string &s,std::string &host,int &port,std::string &mount)
{
    const size_t sl=s.find('/');
    if((sl==std::string::npos)||(sl+1>=s.size()))return false;
    mount=s.substr(sl+1);
    std::string hp=s.substr(0,sl);
    port=2101;
    const size_t c=hp.rfind(':');
    if(c!=std::string::npos)
    {
        port=atoi(hp.c_str()+c+1);
        hp=hp.substr(0,c);
    }
    host=hp;
    return !host.empty()&&(port>0)&&(port<65536);
}

bool NtripClient::sourcetable(const std::string &host,int port,std::vector<Mount> &out,std::string &error,const std::atomic<bool> *stop)
{
    out.clear();
    sock_t so=connect_to(host,port,10,error,stop);
    if(so==BAD_SOCK)return false;
    const std::string req="GET / HTTP/1.1\r\nHost: "+host+"\r\nNtrip-Version: Ntrip/2.0\r\nUser-Agent: NTRIP gnss_receiver/1.0\r\nConnection: close\r\n\r\n";
    if(!send_all(so,req))
    {
        close_sock(so);
        error="the request couldn't be sent";
        return false;
    }
    std::string all;
    char b[8192];
    const double t0=now_s();
    while((now_s()-t0<20)&&!(stop&&*stop))
    {
        const long k=recv_some(so,b,sizeof(b),1000);
        if(k<0)break;
        all.append(b,(size_t)k);
        if(all.find("ENDSOURCETABLE")!=std::string::npos)break;
    }
    close_sock(so);
    size_t at=0;
    while(at<all.size())
    {
        size_t e=all.find('\n',at);
        if(e==std::string::npos)e=all.size();
        std::string line=all.substr(at,e-at);
        at=e+1;
        if(!line.empty()&&(line.back()=='\r'))line.pop_back();
        if(line.compare(0,4,"STR;")!=0)continue;
        std::vector<std::string> f;
        size_t p=0;
        while(true)
        {
            const size_t q=line.find(';',p);
            f.push_back(line.substr(p,(q==std::string::npos)?std::string::npos:q-p));
            if(q==std::string::npos)break;
            p=q+1;
        }
        if(f.size()<16)continue;
        Mount m;
        m.name=f[1];
        m.identifier=f[2];
        m.format=f[3];
        m.details=f[4];
        m.carrier=f[5];
        m.nav_system=f[6];
        m.network=f[7];
        m.country=f[8];
        m.lat=atof(f[9].c_str());
        m.lon=atof(f[10].c_str());
        m.nmea=(f[11]=="1");
        m.generator=f[13];
        m.authentication=f[15];
        out.push_back(m);
    }
    if(out.empty())error="no mount points in its sourcetable";
    return !out.empty();
}

}
