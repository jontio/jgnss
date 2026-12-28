#include "compact_link.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
typedef SOCKET sock_t;
#define BAD_SOCK INVALID_SOCKET
static void close_sock(sock_t s){closesocket(s);}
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
#define BAD_SOCK (-1)
static void close_sock(sock_t s){close(s);}
#define SEND_FLAGS MSG_NOSIGNAL
#endif

namespace gnss {

namespace {

void net_start()
{
#ifdef _WIN32
    static bool done=false;
    if(!done)
    {
        WSADATA d;
        WSAStartup(MAKEWORD(2,2),&d);
        done=true;
    }
#endif
}

//(a socket ready to read within ms, or a listener with a client waiting)
bool readable(sock_t s,int ms)
{
#ifdef _WIN32
    WSAPOLLFD p;
    p.fd=s;
    p.events=POLLRDNORM;
    p.revents=0;
    return WSAPoll(&p,1,ms)>0;
#else
    pollfd p;
    p.fd=s;
    p.events=POLLIN;
    p.revents=0;
    return poll(&p,1,ms)>0;
#endif
}

bool resolve(const std::string &host,int port,int type,sockaddr_storage &a,socklen_t &len)
{
    addrinfo hints,*res=nullptr;
    memset(&hints,0,sizeof(hints));
    hints.ai_family=AF_UNSPEC;
    hints.ai_socktype=type;
    if(host.empty())hints.ai_flags=AI_PASSIVE;
    const std::string ps=std::to_string(port);
    if(getaddrinfo(host.empty()?nullptr:host.c_str(),ps.c_str(),&hints,&res)!=0||!res)return false;
    memcpy(&a,res->ai_addr,res->ai_addrlen);
    len=(socklen_t)res->ai_addrlen;
    freeaddrinfo(res);
    return true;
}

sock_t tcp_connect(const std::string &host,int port)
{
    sockaddr_storage a;
    socklen_t len;
    if(!resolve(host,port,SOCK_STREAM,a,len))return BAD_SOCK;
    sock_t s=socket(a.ss_family,SOCK_STREAM,0);
    if(s==BAD_SOCK)return BAD_SOCK;
    if(connect(s,(sockaddr*)&a,len)!=0)
    {
        close_sock(s);
        return BAD_SOCK;
    }
    int one=1;
    setsockopt(s,IPPROTO_TCP,TCP_NODELAY,(const char*)&one,sizeof(one));
    return s;
}

sock_t listen_on(int port,int type)
{
    sockaddr_in a;
    memset(&a,0,sizeof(a));
    a.sin_family=AF_INET;
    a.sin_addr.s_addr=htonl(INADDR_ANY);
    a.sin_port=htons((uint16_t)port);
    sock_t s=socket(AF_INET,type,0);
    if(s==BAD_SOCK)return BAD_SOCK;
    int on=1;
    setsockopt(s,SOL_SOCKET,SO_REUSEADDR,(const char*)&on,sizeof(on));
    if(bind(s,(sockaddr*)&a,sizeof(a))!=0||((type==SOCK_STREAM)&&(::listen(s,8)!=0)))
    {
        close_sock(s);
        return BAD_SOCK;
    }
    return s;
}

double now_s()
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

}

bool compact_link_parse(const std::string &s,CompactLinkSpec &o,std::string &error)
{
    o=CompactLinkSpec();
    o.text=s;
    const size_t c=s.find(':');
    if(c==std::string::npos)
    {
        error="a link is serial:PORT[@BAUD], tcp:HOST:PORT, tcp::PORT, udp:HOST:PORT, udp::PORT or file:PATH: "+s;
        return false;
    }
    o.kind=s.substr(0,c);
    const std::string rest=s.substr(c+1);
    if(o.kind=="serial")
    {
        const size_t at=rest.rfind('@');
        o.port=(at==std::string::npos)?rest:rest.substr(0,at);
        if(at!=std::string::npos)o.baud=atoi(rest.c_str()+at+1);
        if(o.port.empty()||(o.baud<300)||(o.baud>4000000)){error="serial:PORT[@BAUD]: "+s;return false;}
        return true;
    }
    if(o.kind=="file")
    {
        o.path=rest;
        if(o.path.empty()){error="file:PATH: "+s;return false;}
        return true;
    }
    if((o.kind=="tcp")||(o.kind=="udp"))
    {
        const size_t pc=rest.rfind(':');
        o.host=(pc==std::string::npos)?std::string():rest.substr(0,pc);
        o.tcp_port=atoi((pc==std::string::npos)?rest.c_str():rest.c_str()+pc+1);
        if(!o.host.empty()&&(o.host.front()=='[')&&(o.host.back()==']'))o.host=o.host.substr(1,o.host.size()-2);
        o.listen=o.host.empty();
        if((o.tcp_port<1)||(o.tcp_port>65535)){error=o.kind+":HOST:PORT or "+o.kind+"::PORT: "+s;return false;}
        return true;
    }
    error="a link is serial:, tcp:, udp: or file: (not "+o.kind+")";
    return false;
}

//---- the base's

CompactSender::~CompactSender()
{
    stop();
}

bool CompactSender::start(const CompactLinkSpec &s,std::string &error)
{
    spec=s;
    net_start();
    if(spec.kind=="serial")
    {
        if(!serial.open(spec.port,spec.baud,error))return false;
    }
    else if(spec.kind=="file")
    {
        file=fopen(spec.path.c_str(),"ab");
        if(!file){error="can't write "+spec.path;return false;}
    }
    else if((spec.kind=="tcp")&&spec.listen)
    {
        sock_t l=listen_on(spec.tcp_port,SOCK_STREAM);
        if(l==BAD_SOCK){error="can't listen on TCP port "+std::to_string(spec.tcp_port);return false;}
        listener=(long long)l;
    }
    else if(spec.kind=="udp")
    {
        sock_t u=socket(AF_INET,SOCK_DGRAM,0);
        if(u==BAD_SOCK){error="no UDP socket";return false;}
        int on=1;
        setsockopt(u,SOL_SOCKET,SO_BROADCAST,(const char*)&on,sizeof(on));
        sock=(long long)u;
    }
    enc.set=set;
    state="sending";
    run=true;
    th=std::thread([this]{loop();});
    return true;
}

void CompactSender::stop()
{
    if(run.exchange(false)&&th.joinable())th.join();
    else if(th.joinable())th.join();
    serial.close();
    if(file){fclose(file);file=nullptr;}
    if(sock>=0){close_sock((sock_t)sock);sock=-1;}
    if(listener>=0){close_sock((sock_t)listener);listener=-1;}
    for(long long c:clients)close_sock((sock_t)c);
    clients.clear();
}

void CompactSender::push(const uint8_t *data,size_t n)
{
    std::vector<std::vector<uint8_t>> pk;
    {
        std::lock_guard<std::mutex> lock(m);
        enc.set=set;
        pk=enc.push(data,n);
        const double t=now_s();
        for(auto &p:pk)
        {
            q_bytes+=p.size();
            q.push_back(std::move(p));
            q_t.push_back(t);
        }
        //(a link far slower than the stream: the oldest go rather than
        //the delay growing; never on a link at its rate)
        while(q_bytes>65536)
        {
            q_bytes-=q.front().size();
            q.pop_front();
            q_t.pop_front();
            dropped++;
        }
    }
}

bool CompactSender::write_out(const std::vector<uint8_t> &p)
{
    if(spec.kind=="serial")
    {
        if(!serial.is_open())
        {
            std::string err;
            if(!serial.open(spec.port,spec.baud,err))return false;
        }
        if(!serial.write(p.data(),p.size()))
        {
            serial.close();
            return false;
        }
        return true;
    }
    if(spec.kind=="file")
    {
        fwrite(p.data(),1,p.size(),file);
        fflush(file);
        return true;
    }
    if(spec.kind=="udp")
    {
        sockaddr_storage a;
        socklen_t len;
        if(!resolve(spec.host,spec.tcp_port,SOCK_DGRAM,a,len))return false;
        return sendto((sock_t)sock,(const char*)p.data(),(int)p.size(),0,(sockaddr*)&a,len)==(int)p.size();
    }
    if(spec.listen)
    {
        for(size_t i=0;i<clients.size();)
        {
            if(send((sock_t)clients[i],(const char*)p.data(),(int)p.size(),SEND_FLAGS)!=(int)p.size())
            {
                close_sock((sock_t)clients[i]);
                clients.erase(clients.begin()+(long)i);
            }
            else i++;
        }
        return true;
    }
    if(sock<0)
    {
        sock_t s=tcp_connect(spec.host,spec.tcp_port);
        if(s==BAD_SOCK)return false;
        sock=(long long)s;
    }
    if(send((sock_t)sock,(const char*)p.data(),(int)p.size(),SEND_FLAGS)!=(int)p.size())
    {
        close_sock((sock_t)sock);
        sock=-1;
        return false;
    }
    return true;
}

void CompactSender::loop()
{
    //(a token bucket at the link's capacity, a packet deep)
    double tokens=0,t_last=now_s();
    while(run)
    {
        if(listener>=0)
        {
            while(readable((sock_t)listener,0))
            {
                sock_t c=accept((sock_t)listener,nullptr,nullptr);
                if(c==BAD_SOCK)break;
                int one=1;
                setsockopt(c,IPPROTO_TCP,TCP_NODELAY,(const char*)&one,sizeof(one));
                clients.push_back((long long)c);
            }
        }
        std::vector<uint8_t> p;
        const double t=now_s();
        {
            std::lock_guard<std::mutex> lock(m);
            //(a packet that's waited 30 s for the link is of no use to a
            //rover, which holds the base's last epoch that long at most:
            //dropped, as a radio would lose it)
            while(!q.empty()&&(t-q_t.front()>30))
            {
                q_bytes-=q.front().size();
                q.pop_front();
                q_t.pop_front();
                dropped++;
            }
            if(!q.empty())p=q.front();
        }
        const double rate=set.rate;
        if(rate>0)tokens=std::min(tokens+(t-t_last)*rate,(double)std::max<size_t>(p.size(),256));
        t_last=t;
        if(p.empty()||((rate>0)&&(tokens<(double)p.size())))
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }
        const bool ok=write_out(p);
        {
            std::lock_guard<std::mutex> lock(m);
            if(ok||(spec.kind!="serial"))
            {
                if(!q.empty()){q_bytes-=q.front().size();q.pop_front();q_t.pop_front();}
                if(rate>0)tokens-=(double)p.size();
                sent_packets++;
                sent_bytes+=(long long)p.size();
                recent.push_back({t,(long long)p.size()});
                while(!recent.empty()&&(t-recent.front().first>60))recent.pop_front();
                state=ok?"sending":"not connected";
            }
            else state="the port can't be written: trying again";
        }
        if(!ok)std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
}

CompactSender::Status CompactSender::status() const
{
    std::lock_guard<std::mutex> lock(m);
    Status s;
    s.link=spec.text;
    s.state=state;
    const CompactEncoderStats e=enc.stats();
    s.rate=set.rate;
    s.packet=set.max_packet;
    s.every=e.every;
    s.refresh_s=e.refresh_s;
    s.whole=e.whole;
    s.fits=e.fits;
    s.packets=sent_packets;
    s.bytes=sent_bytes;
    s.epochs_in=e.epochs_in;
    s.epochs_sent=e.epochs_sent;
    s.queued=q_bytes;
    s.dropped=dropped;
    s.clients=spec.listen&&(spec.kind=="tcp")?(int)clients.size():-1;
    if(recent.size()>=2)
    {
        long long b=0;
        for(const auto &x:recent)b+=x.second;
        const double span=std::max(1.0,now_s()-recent.front().first);
        s.bytes_per_s=b/span;
    }
    return s;
}

//---- a rover's

CompactReceiver::~CompactReceiver()
{
    stop();
}

bool CompactReceiver::start(const CompactLinkSpec &s,std::string &error)
{
    spec=s;
    net_start();
    dec.on_rtcm=[this](const std::vector<uint8_t> &f){if(on_rtcm)on_rtcm(f);};
    //(an epoch given out with 90% of its cells or more: one with fewer, after a
    //loss, is held back and the rover holds the last instead. Measured on
    //kin1 at 1 Hz with 20% of packets lost: 65.0% fixed against 54.8% for
    //whole epochs only)
    dec.min_cells=0.9;
    if(spec.kind=="serial")
    {
        if(!serial.open(spec.port,spec.baud,error))return false;
        connected=true;
        state="listening";
    }
    else if(spec.kind=="udp")
    {
        if(!spec.listen){error="a rover listens: udp::PORT";return false;}
        sock_t u=listen_on(spec.tcp_port,SOCK_DGRAM);
        if(u==BAD_SOCK){error="can't listen on UDP port "+std::to_string(spec.tcp_port);return false;}
        sock=(long long)u;
        connected=true;
        state="listening";
    }
    else if(spec.kind=="tcp")
    {
        if(spec.listen){error="a rover connects: tcp:HOST:PORT";return false;}
        state="connecting";
    }
    else if(spec.kind=="file")
    {
        FILE *f=fopen(spec.path.c_str(),"rb");
        if(!f){error="can't read "+spec.path;return false;}
        uint8_t b[65536];
        size_t n;
        while((n=fread(b,1,sizeof(b),f))>0)push(b,n);
        fclose(f);
        state="read";
        return true;
    }
    run=true;
    th=std::thread([this]{loop();});
    return true;
}

void CompactReceiver::stop()
{
    run=false;
    if(th.joinable())th.join();
    serial.close();
    if(sock>=0){close_sock((sock_t)sock);sock=-1;}
}

void CompactReceiver::push(const uint8_t *data,size_t n)
{
    dec.push(data,n);
    const CompactDecoderStats ds=dec.stats();
    const long long p=ds.packets;
    if(on_every&&(ds.every>0))on_every(ds.every);
    std::lock_guard<std::mutex> lock(m);
    if(p!=last_packets)
    {
        last_packets=p;
        last=std::chrono::steady_clock::now();
        have_last=true;
    }
}

void CompactReceiver::loop()
{
    uint8_t buf[4096];
    while(run)
    {
        if(spec.kind=="serial")
        {
            if(!serial.is_open())
            {
                std::string err;
                if(!serial.open(spec.port,spec.baud,err))
                {
                    {std::lock_guard<std::mutex> lock(m);connected=false;state="the port isn't there: trying again";}
                    std::this_thread::sleep_for(std::chrono::seconds(2));
                    continue;
                }
                std::lock_guard<std::mutex> lock(m);
                connected=true;
                state="listening";
            }
            const int n=serial.read(buf,sizeof(buf),200);
            if(n<0){serial.close();continue;}
            if(n>0)push(buf,(size_t)n);
            continue;
        }
        if(spec.kind=="udp")
        {
            if(!readable((sock_t)sock,200))continue;
            const int n=(int)recv((sock_t)sock,(char*)buf,sizeof(buf),0);
            if(n>0)push(buf,(size_t)n);
            continue;
        }
        //(tcp)
        if(sock<0)
        {
            sock_t s=tcp_connect(spec.host,spec.tcp_port);
            if(s==BAD_SOCK)
            {
                {std::lock_guard<std::mutex> lock(m);connected=false;state="can't connect: trying again";}
                for(int i=0;(i<10)&&run;i++)std::this_thread::sleep_for(std::chrono::milliseconds(200));
                continue;
            }
            sock=(long long)s;
            std::lock_guard<std::mutex> lock(m);
            connected=true;
            state="connected";
        }
        if(!readable((sock_t)sock,200))continue;
        const int n=(int)recv((sock_t)sock,(char*)buf,sizeof(buf),0);
        if(n<=0)
        {
            close_sock((sock_t)sock);
            sock=-1;
            continue;
        }
        push(buf,(size_t)n);
    }
}

CompactReceiver::Status CompactReceiver::status() const
{
    const CompactDecoderStats d=dec.stats();
    std::lock_guard<std::mutex> lock(m);
    Status s;
    s.link=spec.text;
    s.state=state;
    s.connected=connected;
    s.bytes=d.bytes;
    s.packets=d.packets;
    s.lost=d.lost;
    s.bad_crc=d.bad_crc;
    s.epochs=d.epochs;
    s.partial=d.epochs_partial;
    s.joined=d.joined;
    s.every=d.every;
    s.cells_pct=(d.cells+d.cells_missed>0)?100.0*(double)d.cells/(double)(d.cells+d.cells_missed):0;
    if(have_last)s.age_s=std::chrono::duration<double>(std::chrono::steady_clock::now()-last).count();
    return s;
}

}
