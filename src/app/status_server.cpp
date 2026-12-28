#include "status_server.h"
#include "build_info.h"

#include <algorithm>
#include "gps_time.h"

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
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

namespace {

std::string num(double v,int decimals)
{
    if(!std::isfinite(v))return "null";
    char b[64];
    snprintf(b,sizeof(b),"%.*f",decimals,v);
    return b;
}

//(UTF-8 passed on as it is; any other byte (a Windows path in its ANSI code
//page, an antenna name from a caster) as the Latin-1 character it would be:
//one bad byte made a client's JSON parser drop the whole message, every
//snapshot)
std::string text(const std::string &s)
{
    std::string o="\"";
    const size_t n=s.size();
    for(size_t i=0;i<n;i++)
    {
        const unsigned char c=(unsigned char)s[i];
        if(c=='"')o+="\\\"";
        else if(c=='\\')o+="\\\\";
        else if(c=='\n')o+="\\n";
        else if(c=='\t')o+="\\t";
        else if((c<0x20)||(c==0x7F))
        {
            char b[8];
            snprintf(b,sizeof(b),"\\u%04x",c);
            o+=b;
        }
        else if(c<0x80)o+=(char)c;
        else
        {
            //(a whole, shortest-form UTF-8 sequence?)
            size_t k=(c>=0xC2&&c<=0xDF)?1:((c>=0xE0&&c<=0xEF)?2:((c>=0xF0&&c<=0xF4)?3:0));
            bool ok=(k>0)&&(i+k<n);
            for(size_t j=1;ok&&(j<=k);j++)ok=((unsigned char)s[i+j]&0xC0)==0x80;
            if(ok&&(k==2))
            {
                const unsigned char d=(unsigned char)s[i+1];
                ok=!((c==0xE0)&&(d<0xA0))&&!((c==0xED)&&(d>=0xA0));
            }
            if(ok&&(k==3))
            {
                const unsigned char d=(unsigned char)s[i+1];
                ok=!((c==0xF0)&&(d<0x90))&&!((c==0xF4)&&(d>=0x90));
            }
            if(ok)
            {
                o.append(s,i,k+1);
                i+=k;
            }
            else
            {
                char b[8];
                snprintf(b,sizeof(b),"\\u%04x",c);
                o+=b;
            }
        }
    }
    return o+"\"";
}

//(a small chance, 3.12e-04: three figures whatever its size; null if it
//isn't known)
std::string sci(double v)
{
    if(!std::isfinite(v))return "null";
    char b[32];
    snprintf(b,sizeof(b),"%.2e",v);
    return b;
}

const char *yes(bool b){return b?"true":"false";}

std::string utc_of(int week,double tow,int leap)
{
    if((week<=0)||!std::isfinite(tow))return "null";
    int Y,M,D,h,m;
    double s;
    calendar_from_gps_time(week,tow-leap,Y,M,D,h,m,s);
    char b[64];
    snprintf(b,sizeof(b),"\"%04d-%02d-%02dT%02d:%02d:%04.1fZ\"",Y,M,D,h,m,std::floor(s*10)/10);
    return b;
}

}

//(a snapshot's or fix message's start: its type, times and fix; and its
//RTK solution's fields, the position and how it was solved)
static std::string head_and_fix(const char *type,const ReceiverSnapshot &sn)
{
    std::string j="{\"type\":\""+std::string(type)+"\",\"t\":"+num(sn.t,2)+",\"gps_week\":"+std::to_string(sn.gps_week)+",\"gps_tow\":"+num(sn.gps_tow,3)+
                  ",\"utc\":"+utc_of(sn.gps_week,sn.gps_tow,sn.leap_seconds)+",\"leap_seconds\":"+std::to_string(sn.leap_seconds);
    j+=",\"fix\":{\"ok\":"+std::string(yes(sn.fix))+",\"lat\":"+num(sn.lat,8)+",\"lon\":"+num(sn.lon,8)+",\"height\":"+num(sn.height,2)+",\"height_msl\":"+num(sn.height_msl,2)+
       ",\"vel_enu\":["+num(sn.vel_enu[0],3)+","+num(sn.vel_enu[1],3)+","+num(sn.vel_enu[2],3)+"],\"hdop\":"+num(sn.hdop,2)+",\"vdop\":"+num(sn.vdop,2)+
       ",\"sigma_enu\":["+num(sn.sigma_enu[0],2)+","+num(sn.sigma_enu[1],2)+","+num(sn.sigma_enu[2],2)+"]"+
       ",\"used\":{\"G\":"+std::to_string(sn.used_gps)+",\"E\":"+std::to_string(sn.used_galileo)+",\"C\":"+std::to_string(sn.used_beidou)+",\"J\":"+std::to_string(sn.used_qzss)+"}"+
       ",\"sbas\":"+std::to_string(sn.sbas_prn)+",\"solver\":"+text(sn.solver)+",\"iono\":"+text(sn.iono)+",\"first_fix\":"+num(sn.first_fix,1)+
       ",\"clock_bias\":"+num(sn.clock_bias,2)+",\"clock_drift\":"+num(sn.clock_drift,3)+"}";
    return j;
}

//(RtkCandWhy, a display-only reason the best-ratio candidate didn't fix)
static const char *cand_why_name(int w)
{
    switch(w)
    {
        case 1:return "ratio";
        case 2:return "share";
        case 3:return "coherence";
        case 4:return "residuals";
        case 5:return "confirm";
        case 6:return "other";
        default:return "none";
    }
}

static std::string rtk_solution(const ReceiverSnapshot::Rtk &r)
{
    const char *mode=(r.mode==4)?"fixed":((r.mode==5)?"float":((r.mode==2)?"dgnss":((r.mode==1)?"single":"none")));
    //(the SDR's since 5 December: what's held, carried, re-checking; none from an LC29H's)
    const std::string held=(r.held_dd<0)?std::string():
        ",\"held_dd\":"+std::to_string(r.held_dd)+",\"held_s\":"+num(r.t-r.held_since,1)+",\"solved\":"+num(r.solved,1)+",\"carried\":"+yes(r.carried)+
        ",\"rechecking\":"+yes(r.rechecking)+",\"dropped\":"+std::to_string(r.dropped)+",\"known_unchecked\":"+yes(r.known_unchecked);
    std::string j="\"mode\":\""+std::string(mode)+"\",\"t\":"+num(r.t,1)+",\"age\":"+num(r.age,1)+",\"current\":"+yes(r.current)+",\"ratio\":"+num(r.ratio,1)+",\"need\":"+num(r.need,1)+",\"kinematic\":"+yes(r.kinematic)+",\"still\":"+yes(r.still)+",\"holding\":"+yes(r.holding)+",\"float_only\":"+yes(r.float_only)+held+
           ",\"sats\":"+std::to_string(r.sats)+",\"dd\":"+std::to_string(r.dd)+",\"fixed_dd\":"+std::to_string(r.fixed_dd)+
           ",\"lat\":"+num(r.lat,9)+",\"lon\":"+num(r.lon,9)+",\"height\":"+num(r.height,3)+
           ",\"enu\":["+num(r.enu[0],3)+","+num(r.enu[1],3)+","+num(r.enu[2],3)+"],\"baseline\":"+num(r.baseline,1)+
           ",\"sigma_enu\":["+num(r.sigma_enu[0],3)+","+num(r.sigma_enu[1],3)+","+num(r.sigma_enu[2],3)+"]";
    //(display only: the best-ratio candidate a Float tried and why it didn't
    //fix. Only when the receiver computes them (an SDR's; -1 none), so an
    //LC29H's JSON doesn't change)
    if(r.cand_na>=0)
        j+=",\"cand_na\":"+std::to_string(r.cand_na)+",\"cand_of\":"+std::to_string(r.cand_of)+
           ",\"cand_coh\":"+num(r.cand_coh,3)+",\"cand_why\":"+text(cand_why_name(r.cand_why));
    //(display only, an LC29H's: the test its first fixes go by, the chance
    //its best candidate is wrong (null: not tried this epoch) and the most a
    //fix takes. Only from a receiver that fixes so: the SDR's JSON doesn't
    //change)
    if(std::isfinite(r.post_need))j+=",\"post_fail\":"+sci(r.post_fail)+",\"post_need\":"+sci(r.post_need)+",\"post_n\":"+std::to_string(r.post_n);
    //(display only: a Float's position is the integer candidates' places
    //weighed (BIE), not the float's own. Only from a receiver that says)
    if(r.bie>=0)j+=",\"bie\":"+std::string(yes(r.bie>0));
    //(the distance guard, since 8 December: the limit in force, on how many
    //bands, where fixing starts again, the base's distance it went by, and
    //float only for it now (no BIE then either). Last, so what comes before
    //is as it was)
    j+=",\"limit\":{\"km\":"+num(r.max_km,1)+",\"resume_km\":"+num(r.resume_km,1)+",\"bands\":"+std::to_string(r.bands)+
       ",\"base_km\":"+num(r.base_km,2)+",\"too_far\":"+yes(r.too_far)+"}";
    return j;
}

std::string fix_json(const ReceiverSnapshot &sn)
{
    std::string j=head_and_fix("fix",sn);
    if(sn.rtk.on)j+=",\"rtk\":{"+rtk_solution(sn.rtk)+",\"datum\":"+(sn.rtk.datum.empty()?std::string("null"):text(sn.rtk.datum))+"}";
    return j+"}";
}

std::string snapshot_json(const ReceiverSnapshot &sn,long long input_lost,long long input_behind,const NmeaTcpStatus &nmea_tcp,const CasterStatus &caster,
                          const CompactStatus &compact)
{
    std::string j=head_and_fix("snapshot",sn);
    j+=",\"input\":{\"name\":"+text(sn.input)+",\"fs\":"+num(sn.fs,0)+",\"lost\":"+((input_lost>=0)?std::to_string(input_lost):std::string("null"))+
       ",\"behind\":"+((input_behind>=0)?std::to_string(input_behind):std::string("null"))+"}";
    j+=",\"sats\":[";
    for(size_t i=0;i<sn.sats.size();i++)
    {
        const ReceiverSnapshot::Sat &s=sn.sats[i];
        if(i)j+=",";
        j+="{\"id\":"+text(s.sat.str())+",\"sys\":\""+std::string(1,s.sat.qzss()?'J':system_letter(s.sat.system))+"\",\"prn\":"+std::to_string(s.sat.prn)+
           ",\"state\":"+std::to_string(s.state)+",\"cn0\":"+num(s.cn0,1)+",\"el\":"+num(s.el,1)+",\"az\":"+num(s.az,1)+
           ",\"used\":"+yes(s.used)+",\"excluded\":"+yes(s.excluded)+",\"masked\":"+yes(s.masked)+
           ",\"doppler\":"+num(s.doppler,1)+",\"locked_s\":"+num(s.locked_s,1)+",\"pr\":"+num(s.pseudorange,3)+",\"L\":"+num(s.carrier,3)+
           ",\"res\":"+num(s.residual,2)+",\"mp\":"+num(s.multipath,2)+",\"iono\":"+num(s.iono,2)+",\"tropo\":"+num(s.tropo,2)+
           ",\"loop\":"+text(s.loop)+",\"aided\":"+yes(s.aided)+",\"time_from_rx\":"+yes(s.time_from_rx)+",\"nav\":"+std::to_string(s.nav)+
           ",\"eph\":"+text(s.eph)+",\"iod\":"+std::to_string(s.iod)+",\"eph_age\":"+num(s.eph_age,0)+",\"health\":"+std::to_string(s.health)+",\"healthy\":"+yes(s.healthy)+
           //(the signal its range in the fix is from, and its L1C channel)
           ",\"sig\":"+text(!s.sig.empty()?(s.used?s.sig:std::string()):(s.used?(s.on_l1c?"L1C":((s.sat.system==System::GPS)?"L1C/A":((s.sat.system==System::Galileo)?"E1":"B1C"))):""))+
           //(a module's second band: L5, E5a, B2a)
           ",\"band2\":"+(s.sig2.empty()?std::string("null"):"{\"sig\":"+text(s.sig2)+",\"cn0\":"+num(s.cn0_2,1)+",\"pr\":"+num(s.pr2,3)+",\"L\":"+num(s.carrier2,3)+",\"doppler\":"+num(s.doppler2,1)+",\"locked_s\":"+num(s.locked2_s,0)+"}")+
           ",\"l1c\":"+((s.l1c_state>=0)?"{\"state\":"+std::to_string(s.l1c_state)+",\"cn0\":"+num(s.l1c_cn0,1)+",\"alone\":"+yes(s.l1c_only)+
                        //(with a C/A beside it, its L1C channel's own values: a row of its own)
                        (s.l1c_only?std::string():",\"pr\":"+num(s.l1c_pr,3)+",\"L\":"+num(s.l1c_carrier,3)+",\"doppler\":"+num(s.l1c_doppler,1)+
                         ",\"locked_s\":"+num(s.l1c_locked_s,1)+",\"mp\":"+num(s.l1c_multipath,2)+",\"loop\":"+text(s.l1c_loop)+
                         ",\"aided\":"+yes(s.l1c_aided)+",\"nav\":"+std::to_string(s.l1c_nav))+"}":std::string("null"))+"}";
    }
    //(and the SBAS satellites, as RINEX names them, S22 for PRN 122: used
    //when their corrections are in the fix; nav their messages decoded, eph
    //where their position is from)
    for(size_t i=0;i<sn.sbas.size();i++)
    {
        const ReceiverSnapshot::Sbas &b=sn.sbas[i];
        if(i||!sn.sats.empty())j+=",";
        char id[16];
        snprintf(id,sizeof(id),"S%02d",std::max(0,std::min(99,b.prn-100)));
        j+="{\"id\":"+text(id)+",\"sys\":\"S\",\"prn\":"+std::to_string(b.prn)+
           ",\"state\":"+std::to_string(b.locked?3:((b.seconds>0)?1:0))+",\"cn0\":"+num(b.cn0,1)+",\"el\":"+num(b.el,1)+",\"az\":"+num(b.az,1)+
           ",\"used\":"+yes(b.used)+",\"excluded\":false,\"masked\":false"+
           ",\"doppler\":"+num(b.doppler,1)+",\"locked_s\":"+num(b.seconds,1)+",\"pr\":null,\"L\":null"+
           ",\"res\":null,\"mp\":null,\"iono\":null,\"tropo\":null"+
           ",\"loop\":"+text(b.holding?"hold":"pll")+",\"aided\":false,\"time_from_rx\":false,\"nav\":"+std::to_string(b.messages)+
           ",\"eph\":"+text(b.pos)+",\"iod\":-1,\"eph_age\":null,\"health\":0,\"healthy\":true,\"sig\":\"\",\"band2\":null,\"l1c\":null}";
    }
    j+="],\"sbas\":[";
    for(size_t i=0;i<sn.sbas.size();i++)
    {
        const ReceiverSnapshot::Sbas &b=sn.sbas[i];
        if(i)j+=",";
        j+="{\"prn\":"+std::to_string(b.prn)+",\"cn0\":"+num(b.cn0,1)+",\"used\":"+yes(b.used)+",\"el\":"+num(b.el,1)+",\"az\":"+num(b.az,1)+"}";
    }
    //(the state: what it's learnt about this receiver, and the satellites'
    //data it holds)
    j+="],\"state\":{\"dir\":"+text(sn.state_dir)+",\"learned\":[";
    for(size_t i=0;i<sn.learned.size();i++)
    {
        const ReceiverSnapshot::Learned &l=sn.learned[i];
        if(i)j+=",";
        j+="{\"key\":"+text(l.key)+",\"value\":"+num(l.value,3)+",\"this_run\":"+yes(l.this_run)+",\"week\":"+std::to_string(l.week)+
           ",\"tow\":"+num(l.tow,0)+",\"n\":"+std::to_string(l.n)+",\"now\":"+num(l.now,3)+"}";
    }
    j+="],\"held\":[";
    for(size_t i=0;i<sn.held.size();i++)
    {
        const ReceiverSnapshot::Held &h=sn.held[i];
        if(i)j+=",";
        j+="{\"sys\":\""+std::string(1,h.sys)+"\",\"eph\":"+std::to_string(h.ephemerides)+",\"eph_age\":"+num(h.eph_age,0)+
           ",\"alm\":"+std::to_string(h.almanacs)+",\"alm_age\":"+num(h.alm_age,0)+"}";
    }
    j+="]}";
    //(RTK: only with a base; the last epoch solved, the base and its caster)
    if(sn.rtk.on)
    {
        const ReceiverSnapshot::Rtk &r=sn.rtk;
        j+=",\"rtk\":{"+rtk_solution(r)+
           ",\"base\":{\"name\":"+text(r.base_name)+",\"id\":"+std::to_string(r.base_id)+",\"antenna\":"+text(r.base_antenna)+
           ",\"lat\":"+num(r.base_lat,9)+",\"lon\":"+num(r.base_lon,9)+",\"height\":"+num(r.base_height,3)+"}"+
           ",\"caster\":{\"connected\":"+yes(r.connected)+",\"bytes\":"+std::to_string(r.bytes)+",\"state\":"+text(r.caster_state)+"}"+
           ",\"datum\":"+(r.datum.empty()?std::string("null"):text(r.datum))+
           ",\"epochs\":"+std::to_string(r.epochs)+",\"fixed\":"+std::to_string(r.fixed)+",\"floated\":"+std::to_string(r.floated)+
           ",\"first_fix\":"+num(r.first_fix,0)+"}";
    }
    //(the input module's own position: an LC29H's, its own RTK)
    if(sn.ext.on)
    {
        const ReceiverSnapshot::Ext &x=sn.ext;
        const char *mode=(x.quality==4)?"fixed":((x.quality==5)?"float":((x.quality==2)?"dgnss":((x.quality==1)?"single":((x.quality==6)?"dr":"none"))));
        j+=",\"ext\":{\"name\":"+text(x.name)+",\"firmware\":"+text(x.firmware)+",\"mode\":\""+mode+"\",\"quality\":"+std::to_string(x.quality)+
           ",\"t\":"+num(x.t,1)+",\"lat\":"+num(x.lat,9)+",\"lon\":"+num(x.lon,9)+",\"height\":"+num(x.height,3)+",\"height_msl\":"+num(x.height_msl,3)+
           ",\"sats\":"+std::to_string(x.sats)+",\"hdop\":"+num(x.hdop,2)+",\"age\":"+num(x.age,1)+",\"station\":"+std::to_string(x.station)+
           ",\"epe\":["+num(x.epe[0],3)+","+num(x.epe[1],3)+","+num(x.epe[2],3)+"],\"d_h\":"+num(x.d_h,3)+",\"d_v\":"+num(x.d_v,3)+
           ",\"epochs\":"+std::to_string(x.epochs)+",\"fixed\":"+std::to_string(x.fixed)+",\"floated\":"+std::to_string(x.floated)+",\"first_fix\":"+num(x.first_fix,0)+"}";
    }
    //(--nmea-tcp's server: only when there is one)
    if(nmea_tcp.clients>=0)
        j+=",\"nmea_tcp\":{\"listen\":"+text(nmea_tcp.listen)+",\"port\":"+std::to_string(nmea_tcp.port)+",\"clients\":"+std::to_string(nmea_tcp.clients)+
           ",\"served\":"+std::to_string(nmea_tcp.served)+",\"dropped\":"+std::to_string(nmea_tcp.dropped)+"}";
    //(--ntrip-caster's: only when there is one; its mountpoints' clients,
    //and the relay's upstream)
    if(caster.port>=0)
    {
        j+=",\"ntrip_caster\":{\"port\":"+std::to_string(caster.port)+",\"mounts\":[";
        for(size_t i=0;i<caster.mounts.size();i++)
        {
            const CasterStatus::Mount &m=caster.mounts[i];
            j+=std::string(i?",":"")+"{\"name\":"+text(m.name)+",\"clients\":"+std::to_string(m.clients)+",\"served\":"+std::to_string(m.served);
            if(m.relay)j+=",\"relay\":{\"from\":"+text(caster.upstream)+",\"connected\":"+yes(caster.upstream_connected)+",\"bytes\":"+std::to_string(caster.upstream_bytes)+
                          ",\"state\":"+text(caster.upstream_state)+",\"frames\":"+std::to_string(caster.relay_frames)+"}";
            j+="}";
        }
        j+="]}";
    }
    //(the compact radio link's: only when there is one)
    if(compact.out)
    {
        const CompactSender::Status &x=compact.tx;
        j+=",\"radio_out\":{\"link\":"+text(x.link)+",\"state\":"+text(x.state)+",\"rate\":"+num(x.rate,1)+",\"packet\":"+std::to_string(x.packet)+
           ",\"every\":"+std::to_string(x.every)+",\"whole\":"+yes(x.whole)+",\"fits\":"+yes(x.fits)+",\"refresh\":"+num(x.refresh_s,0)+",\"bytes_per_s\":"+num(x.bytes_per_s,1)+
           ",\"packets\":"+std::to_string(x.packets)+",\"bytes\":"+std::to_string(x.bytes)+",\"epochs_in\":"+std::to_string(x.epochs_in)+
           ",\"epochs_sent\":"+std::to_string(x.epochs_sent)+",\"queued\":"+std::to_string(x.queued)+",\"dropped\":"+std::to_string(x.dropped)+",\"clients\":"+std::to_string(x.clients)+
           ",\"source\":"+text(compact.source)+((compact.source=="corrections")?",\"from\":"+text(compact.from)+",\"signals\":"+text(compact.signals):std::string())+"}";
    }
    if(compact.in)
    {
        const CompactReceiver::Status &x=compact.rx;
        j+=",\"radio_in\":{\"link\":"+text(x.link)+",\"state\":"+text(x.state)+",\"connected\":"+yes(x.connected)+",\"bytes\":"+std::to_string(x.bytes)+
           ",\"packets\":"+std::to_string(x.packets)+",\"lost\":"+std::to_string(x.lost)+",\"bad_crc\":"+std::to_string(x.bad_crc)+
           ",\"age\":"+num(x.age_s,1)+",\"joined\":"+yes(x.joined)+",\"every\":"+std::to_string(x.every)+",\"epochs\":"+std::to_string(x.epochs)+
           ",\"partial\":"+std::to_string(x.partial)+",\"cells_pct\":"+num(x.cells_pct,1)+"}";
    }
    j+="}";
    return j;
}

std::string log_json(double t,const std::string &line)
{
    return "{\"type\":\"log\",\"t\":"+num(t,2)+",\"text\":"+text(line)+"}";
}

std::string hello_json(const std::string &input,double fs,const std::string &args)
{
    return "{\"type\":\"hello\",\"program\":\"gnss_receiver\",\"protocol\":1,\"input\":"+text(input)+",\"fs\":"+num(fs,0)+",\"args\":"+text(args)+
           ",\"build\":"+text(build_time_utc)+",\"git\":"+text(build_git)+"}";
}

struct StatusServer::Impl
{
    sock_t listener=BAD_SOCK;
    int port=0;
    std::thread th;
    std::atomic<bool> quit{false};
    mutable std::mutex m;
    struct Client
    {
        sock_t s=BAD_SOCK;
        std::string out;//waiting to go
        std::string in; //a command line coming in
        bool drop=false;//(set by send: closed here, in the server's thread, only)
    };
    std::vector<Client> clients;
    std::string hello;
    std::function<void(const std::string&)> *on_command=nullptr;
    static const size_t MAX_QUEUED=1<<20;
    //(at most this many at once: more are turned away, so a flood can't
    //take the descriptors the receiver's files need)
    static const size_t MAX_CLIENTS=64;
    //(accept failing for want of descriptors: the listener left alone for
    //a while, 100 ms doubling to 2 s, rather than asked again at once,
    //which spun a core)
    std::chrono::steady_clock::time_point accept_after;
    int accept_pause_ms=0;

    static bool out_of_descriptors()
    {
#ifdef _WIN32
        const int e=WSAGetLastError();
        return (e==WSAEMFILE)||(e==WSAENOBUFS);
#else
        return (errno==EMFILE)||(errno==ENFILE)||(errno==ENOBUFS)||(errno==ENOMEM);
#endif
    }
    static bool would_block()
    {
#ifdef _WIN32
        return WSAGetLastError()==WSAEWOULDBLOCK;
#else
        return (errno==EAGAIN)||(errno==EWOULDBLOCK);
#endif
    }

    void run()
    {
        std::vector<pollfd_t> fds;
        while(!quit)
        {
            fds.clear();
            pollfd_t l{};
            l.fd=listener;
            l.events=(std::chrono::steady_clock::now()>=accept_after)?POLLIN:0;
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
            //(50 ms: what's queued meanwhile goes on the next round)
            const int r=poll_socks(fds.data(),fds.size(),50);
            if(r<0)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;
            }
            if(fds[0].revents&POLLIN)
            {
                //(those waiting, up to 16 a round)
                for(int k=0;k<16;k++)
                {
                    sock_t s=accept(listener,nullptr,nullptr);
                    const bool exhausted=(s==BAD_SOCK)&&out_of_descriptors(),none=(s==BAD_SOCK)&&would_block();
                    const auto at=std::chrono::steady_clock::now();
                    if(s!=BAD_SOCK)
                    {
                        accept_pause_ms=0;
#ifdef _WIN32
                        u_long nb=1;
                        ioctlsocket(s,FIONBIO,&nb);
#else
                        fcntl(s,F_SETFL,fcntl(s,F_GETFL,0)|O_NONBLOCK);
#endif
                        std::lock_guard<std::mutex> lock(m);
                        if(clients.size()>=MAX_CLIENTS)close_sock(s);
                        else
                        {
                            Client c;
                            c.s=s;
                            if(!hello.empty())c.out=hello+"\n";
                            clients.push_back(c);
                        }
                        continue;
                    }
                    if(exhausted)
                    {
                        accept_pause_ms=accept_pause_ms?std::min(2000,2*accept_pause_ms):100;
                        accept_after=at+std::chrono::milliseconds(accept_pause_ms);
                    }
                    else if(!none)accept_after=at+std::chrono::milliseconds(10);
                    break;
                }
            }
            std::vector<std::string> commands;
            {
                std::lock_guard<std::mutex> lock(m);
                for(size_t i=1;i<fds.size();i++)
                {
                    //(the clients only change in this thread, so the indices hold)
                    Client &c=clients[i-1];
                    bool drop=c.drop;
                    if(fds[i].revents&(POLLERR|POLLHUP|POLLNVAL))drop=true;
                    if(!drop&&(fds[i].revents&POLLIN))
                    {
                        char buf[4096];
                        const int n=(int)recv(c.s,buf,sizeof(buf),0);
                        if(n<=0)drop=true;
                        else
                        {
                            c.in.append(buf,(size_t)n);
                            size_t p;
                            while((p=c.in.find('\n'))!=std::string::npos)
                            {
                                std::string line=c.in.substr(0,p);
                                if(!line.empty()&&(line.back()=='\r'))line.pop_back();
                                if(!line.empty())commands.push_back(line);
                                c.in.erase(0,p+1);
                            }
                            if(c.in.size()>65536)drop=true;
                        }
                    }
                    if(!drop&&!c.out.empty()&&(fds[i].revents&POLLOUT))
                    {
                        const int n=(int)::send(c.s,c.out.data(),(int)std::min(c.out.size(),(size_t)65536),SEND_FLAGS);
                        if(n>0)c.out.erase(0,(size_t)n);
                        else drop=true;
                    }
                    if(drop)
                    {
                        close_sock(c.s);
                        c.s=BAD_SOCK;
                    }
                }
                for(size_t i=clients.size();i-->0;)if(clients[i].s==BAD_SOCK)clients.erase(clients.begin()+(long)i);
            }
            for(const std::string &c:commands)if(on_command&&*on_command)(*on_command)(c);
        }
    }
};

StatusServer::StatusServer():impl(new Impl)
{
    impl->on_command=&on_command;
}

StatusServer::~StatusServer()
{
    stop();
}

bool StatusServer::start(const std::string &host,int port,std::string &error)
{
    stop();
#ifdef _WIN32
    WSADATA wsa;
    WSAStartup(MAKEWORD(2,2),&wsa);
#endif
    addrinfo hints{},*res=nullptr;
    hints.ai_family=AF_UNSPEC;
    hints.ai_socktype=SOCK_STREAM;
    hints.ai_flags=AI_PASSIVE;
    const std::string ps=std::to_string(port);
    if(getaddrinfo(host.empty()?nullptr:host.c_str(),ps.c_str(),&hints,&res)!=0||!res)
    {
        error="can't listen on "+host+":"+ps;
        return false;
    }
    sock_t s=BAD_SOCK;
    for(addrinfo *p=res;p;p=p->ai_next)
    {
        s=socket(p->ai_family,p->ai_socktype,p->ai_protocol);
        if(s==BAD_SOCK)continue;
        int on=1;
        //(Windows: SO_REUSEADDR lets a second listener take the port too, a
        //receiver left running and a new one both on it; its exclusive use
        //refuses the second, as Linux does)
#ifdef _WIN32
        setsockopt(s,SOL_SOCKET,SO_EXCLUSIVEADDRUSE,(const char*)&on,sizeof(on));
#else
        setsockopt(s,SOL_SOCKET,SO_REUSEADDR,(const char*)&on,sizeof(on));
#endif
        //(every address: IPv6's and IPv4's on the one socket. Windows makes
        //an IPv6 socket IPv6 only unless told otherwise (Linux doesn't): its
        //caster listened on [::] alone, and nothing on IPv4 (127.0.0.1, the
        //LAN's, Tailscale's) could connect, 3 December)
        if(p->ai_family==AF_INET6)
        {
            int off=0;
            setsockopt(s,IPPROTO_IPV6,IPV6_V6ONLY,(const char*)&off,sizeof(off));
        }
        if((bind(s,p->ai_addr,(int)p->ai_addrlen)==0)&&(listen(s,4)==0))break;
        close_sock(s);
        s=BAD_SOCK;
    }
    freeaddrinfo(res);
    if(s==BAD_SOCK)
    {
        error="can't listen on "+host+":"+ps+" (in use?)";
        return false;
    }
    sockaddr_storage a{};
    socklen_t al=sizeof(a);
    if(getsockname(s,(sockaddr*)&a,&al)==0)
        impl->port=ntohs((a.ss_family==AF_INET6)?((sockaddr_in6*)&a)->sin6_port:((sockaddr_in*)&a)->sin_port);
    //(non-blocking: a connection gone between poll and accept fails at once
    //rather than holding the server up until the next one)
#ifdef _WIN32
    {
        u_long nb=1;
        ioctlsocket(s,FIONBIO,&nb);
    }
#else
    fcntl(s,F_SETFL,fcntl(s,F_GETFL,0)|O_NONBLOCK);
#endif
    impl->listener=s;
    impl->quit=false;
    impl->accept_after=std::chrono::steady_clock::time_point();
    impl->accept_pause_ms=0;
    impl->th=std::thread([this]{impl->run();});
    return true;
}

void StatusServer::stop()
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

int StatusServer::port() const
{
    return impl->port;
}

int StatusServer::clients() const
{
    std::lock_guard<std::mutex> lock(impl->m);
    return (int)impl->clients.size();
}

void StatusServer::set_hello(const std::string &json)
{
    std::lock_guard<std::mutex> lock(impl->m);
    impl->hello=json;
}

void StatusServer::send(const std::string &json)
{
    std::lock_guard<std::mutex> lock(impl->m);
    for(Impl::Client &c:impl->clients)
    {
        //(one that isn't keeping up is dropped rather than queued for without end)
        if(c.drop)continue;
        if(c.out.size()>Impl::MAX_QUEUED)
        {
            c.drop=true;
            c.out.clear();
            continue;
        }
        c.out+=json;
        c.out+='\n';
    }
}

}
