#include "lc29h.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace gnss {

//---- NMEA

std::string nmea_sentence(const std::string &body)
{
    unsigned char c=0;
    for(char ch:body)c^=(unsigned char)ch;
    char cs[8];
    snprintf(cs,sizeof(cs),"*%02X\r\n",c);
    return "$"+body+cs;
}

bool nmea_fields(const std::string &line,std::vector<std::string> &f)
{
    f.clear();
    if(line.size()<2||line[0]!='$')return false;
    size_t end=line.size();
    while((end>1)&&((line[end-1]=='\r')||(line[end-1]=='\n')))end--;
    const size_t star=line.find('*');
    if(star!=std::string::npos)
    {
        if(star+3>end)return false;
        unsigned char c=0;
        for(size_t i=1;i<star;i++)c^=(unsigned char)line[i];
        char *e=nullptr;
        const std::string hex=line.substr(star+1,2);
        const long v=strtol(hex.c_str(),&e,16);
        if(!e||*e||(v!=c))return false;
        end=star;
    }
    std::string cur;
    for(size_t i=1;i<end;i++)
    {
        if(line[i]==',')
        {
            f.push_back(cur);
            cur.clear();
        }
        else cur+=line[i];
    }
    f.push_back(cur);
    return !f[0].empty();
}

void NmeaRtcmSplitter::push(const uint8_t *data,size_t n)
{
    if(pos>65536)
    {
        buf.erase(buf.begin(),buf.begin()+(long)pos);
        pos=0;
    }
    buf.insert(buf.end(),data,data+n);
}

int NmeaRtcmSplitter::next(std::string &line,std::vector<uint8_t> &msg)
{
    while(pos<buf.size())
    {
        const uint8_t b=buf[pos];
        if(b==0xD3)
        {
            if(buf.size()-pos<3)return 0;
            //(6 zero bits, then the length)
            if(buf[pos+1]&0xFC)
            {
                pos++;
                skipped++;
                continue;
            }
            const size_t len=((size_t)(buf[pos+1]&3)<<8)|buf[pos+2];
            if(buf.size()-pos<len+6)return 0;
            const uint32_t crc=rtcm_crc24q(&buf[pos],len+3);
            const uint32_t got=((uint32_t)buf[pos+3+len]<<16)|((uint32_t)buf[pos+4+len]<<8)|buf[pos+5+len];
            if(crc!=got)
            {
                bad_crc++;
                pos++;
                skipped++;
                continue;
            }
            msg.assign(buf.begin()+(long)pos+3,buf.begin()+(long)(pos+3+len));
            pos+=len+6;
            messages++;
            return 2;
        }
        if(b=='$')
        {
            //(to its LF: printable characters, up to 300 of them)
            size_t i=pos+1;
            bool bad=false;
            for(;i<buf.size()&&(i-pos<300);i++)
            {
                const uint8_t c=buf[i];
                if(c=='\n')break;
                if((c!='\r')&&((c<0x20)||(c>=0x7F))){bad=true;break;}
            }
            if(!bad&&(i<buf.size())&&(buf[i]=='\n'))
            {
                line.assign((const char*)&buf[pos],i-pos);
                while(!line.empty()&&(line.back()=='\r'))line.pop_back();
                pos=i+1;
                sentences++;
                return 1;
            }
            if(!bad&&(i-pos<300))return 0;//(the rest is to come)
            pos++;
            skipped++;
            continue;
        }
        pos++;
        skipped++;
    }
    return 0;
}

//---- its position

static double num(const std::string &s)
{
    if(s.empty())return NAN;
    char *e=nullptr;
    const double v=strtod(s.c_str(),&e);
    return (e&&!*e)?v:NAN;
}

//ddmm.mmmm (or dddmm.mmmm) to degrees
static double degrees_of(const std::string &s,const std::string &hemi)
{
    const double v=num(s);
    if(!std::isfinite(v))return NAN;
    const double d=std::floor(v/100);
    const double deg=d+(v-100*d)/60;
    return ((hemi=="S")||(hemi=="W"))?-deg:deg;
}

bool lc29h_read_gga(const std::vector<std::string> &f,Lc29hFix &fix)
{
    if((f.size()<15)||(f[0].size()!=5)||(f[0].compare(2,3,"GGA")!=0))return false;
    fix=Lc29hFix();
    const double t=num(f[1]);
    if(std::isfinite(t))
    {
        const double h=std::floor(t/10000),m=std::floor((t-10000*h)/100);
        fix.utc_s=3600*h+60*m+(t-10000*h-100*m);
    }
    fix.quality=f[6].empty()?0:atoi(f[6].c_str());
    fix.sats=f[7].empty()?0:atoi(f[7].c_str());
    fix.hdop=num(f[8]);
    if(fix.quality>0)
    {
        fix.lat=degrees_of(f[2],f[3]);
        fix.lon=degrees_of(f[4],f[5]);
        fix.height_msl=num(f[9]);
        fix.geoid_sep=num(f[11]);
    }
    fix.age=num(f[13]);
    fix.station=f[14].empty()?-1:atoi(f[14].c_str());
    return true;
}

bool lc29h_read_rmc(const std::vector<std::string> &f,int &year,int &month,int &day,double &utc_s)
{
    if((f.size()<10)||(f[0].size()!=5)||(f[0].compare(2,3,"RMC")!=0))return false;
    const double t=num(f[1]);
    const std::string &d=f[9];
    if(!std::isfinite(t)||(d.size()!=6)||(d.find_first_not_of("0123456789")!=std::string::npos))return false;
    day=atoi(d.substr(0,2).c_str());
    month=atoi(d.substr(2,2).c_str());
    year=2000+atoi(d.substr(4,2).c_str());
    if((day<1)||(day>31)||(month<1)||(month>12))return false;
    const double h=std::floor(t/10000),m=std::floor((t-10000*h)/100);
    utc_s=3600*h+60*m+(t-10000*h-100*m);
    return true;
}

bool lc29h_read_epe(const std::vector<std::string> &f,double &n,double &e,double &d)
{
    if((f.size()<6)||(f[0]!="PQTMEPE"))return false;
    n=num(f[2]);
    e=num(f[3]);
    d=num(f[4]);
    return true;
}

//---- its settings

Lc29hSetup::Lc29hSetup(const std::string &restart)
{
    cmds={
        {"PQTMVERNO","its firmware",0},
        {"PQTMCFGRCVRMODE,R","its mode",0},
        {"PAIR432,1","raw measurements as RTCM MSM7",0},
        {"PAIR436,1","its ephemerides as RTCM",0},
        {"PQTMCFGNMEADP,W,3,6,3,2,3,2","heights to the mm in its NMEA",0},
        {"PQTMCFGMSGRATE,W,PQTMEPE,1,2","its error estimates (PQTMEPE)",0},
        {"PAIR433","which MSMs it's sending",0},
    };
    //(a restart: after its firmware's said, before its settings, which a
    //restart may lose)
    if(restart=="cold")cmds.insert(cmds.begin()+1,{"PAIR006","a cold start: its time, position, almanacs and ephemerides forgotten",2.0});
    else if(restart=="warm")cmds.insert(cmds.begin()+1,{"PAIR005","a warm start: its ephemerides forgotten",2.0});
    else if(restart=="hot")cmds.insert(cmds.begin()+1,{"PAIR004","a hot start",2.0});
}

std::string Lc29hSetup::due(double now)
{
    if(done())return "";
    if(now<hold_until)return "";
    if(waiting)
    {
        if(now-sent_at<1.5)return "";
        if(tries>=2)
        {
            said.push_back("LC29H: no answer to $"+cmds[at].body+" ("+cmds[at].what+")");
            next();
            if(done())return "";
        }
    }
    waiting=true;
    tries++;
    sent_at=now;
    return cmds[at].body;
}

void Lc29hSetup::heard(const std::vector<std::string> &f,double now)
{
    if(done()||!waiting||f.empty())return;
    const std::string &body=cmds[at].body;
    const std::string name=body.substr(0,body.find(','));
    if(name.compare(0,4,"PAIR")==0)
    {
        const std::string id=name.substr(4);
        //(a query's own answer comes after its PAIR001)
        if((f[0]==name)&&(id=="433")&&(f.size()>=2))
        {
            msm_mode=atoi(f[1].c_str());
            said.push_back(std::string("LC29H: its raw measurements: ")+((msm_mode==1)?"MSM7":((msm_mode==0)?"MSM4 (not MSM7)":"off")));
            next();
            return;
        }
        if((f[0]!="PAIR001")||(f.size()<3)||(f[1]!=id))return;
        const int r=atoi(f[2].c_str());
        if(r==1)return;//(being done)
        if(r==0)
        {
            if(cmds[at].pause>0)
            {
                said.push_back("LC29H: "+cmds[at].what+" ($"+body+")");
                hold_until=now+cmds[at].pause;
            }
            if(id!="433")next();
            return;
        }
        static const char *why[]={"","","failed","not supported","a parameter's wrong","busy"};
        said.push_back("LC29H didn't take $"+body+" ("+cmds[at].what+"): "+((r>=2&&r<=5)?why[r]:("result "+f[2])));
        next();
        return;
    }
    if(f[0]!=name)return;
    if(name=="PQTMVERNO")
    {
        firmware=(f.size()>1)?f[1]:"";
        if(f.size()>3)firmware+=" "+f[2]+" "+f[3];
        said.push_back("LC29H firmware "+firmware);
        next();
        return;
    }
    if((f.size()>=2)&&(f[1]=="ERROR"))
    {
        said.push_back("LC29H didn't take $"+body+" ("+cmds[at].what+"): error "+((f.size()>2)?f[2]:std::string("?")));
        next();
        return;
    }
    if((f.size()>=2)&&(f[1]=="OK"))
    {
        if((name=="PQTMCFGRCVRMODE")&&(f.size()>=3))
        {
            receiver_mode=atoi(f[2].c_str());
            if(receiver_mode==2)
            {
                said.push_back("LC29H: it's set up as a base station: making it a rover (power it off and on if its own position doesn't come)");
                cmds.insert(cmds.begin()+(long)at+1,Cmd{"PQTMCFGRCVRMODE,W,1","rover mode"});
            }
        }
        next();
    }
}

//---- the link

Lc29hLink::~Lc29hLink()
{
    stop();
}

bool Lc29hLink::open_port(const std::string &p,int baud,std::string &error)
{
    if(!port.open(p,baud,error))return false;
    is_replay=false;
    what="LC29H on "+p+" at "+std::to_string(baud)+" baud";
    return true;
}

bool Lc29hLink::open_replay(const std::string &file,std::string &error)
{
    replay_file=fopen(file.c_str(),"rb");
    if(!replay_file)
    {
        error="can't read "+file;
        return false;
    }
    is_replay=true;
    what="LC29H recording "+file;
    return true;
}

bool Lc29hLink::record(const std::string &file,std::string &error)
{
    rec=fopen(file.c_str(),"ab");
    if(!rec)
    {
        error="can't write "+file;
        return false;
    }
    return true;
}

void Lc29hLink::start()
{
    if(th.joinable())return;
    quit=false;
    th=std::thread([this]{run();});
    if(!is_replay)wth=std::thread([this]{run_writer();});
}

void Lc29hLink::stop()
{
    {
        std::lock_guard<std::mutex> ol(om);
        quit=true;
    }
    cv_room.notify_all();
    ocv.notify_all();
    if(th.joinable())th.join();
    if(wth.joinable())wth.join();
    port.close();
    if(replay_file)fclose(replay_file);
    replay_file=nullptr;
    if(rec)fclose(rec);
    rec=nullptr;
}

void Lc29hLink::run()
{
    uint8_t b[4096];
    auto end=[&](const std::string &why)
    {
        std::lock_guard<std::mutex> lock(m);
        ended=true;
        why_ended=why;
        cv.notify_all();
    };
    auto last_flush=std::chrono::steady_clock::now();
    while(!quit)
    {
        int k=0;
        if(is_replay)
        {
            {
                //(a recording: no more than a MB ahead of the receiver)
                std::unique_lock<std::mutex> lock(m);
                cv_room.wait(lock,[&]{return quit||(q.size()<(1u<<20));});
            }
            if(quit)break;
            k=(int)fread(b,1,sizeof(b),replay_file);
            if(k<=0)
            {
                end("the recording's end");
                return;
            }
        }
        else
        {
            k=port.read(b,sizeof(b),100);
            if(k<0)
            {
                end("its port "+port.name()+" has gone (unplugged?)");
                return;
            }
        }
        if(k>0)
        {
            n_in+=k;
            if(rec)
            {
                fwrite(b,1,(size_t)k,rec);
                const auto now=std::chrono::steady_clock::now();
                if(now-last_flush>std::chrono::seconds(5))
                {
                    fflush(rec);
                    last_flush=now;
                }
            }
            std::lock_guard<std::mutex> lock(m);
            //(live, and nothing taking it: no more than 16 MB kept)
            if(q.size()>(16u<<20))q.clear();
            q.insert(q.end(),b,b+k);
            cv.notify_all();
        }
    }
}

bool Lc29hLink::take(std::vector<uint8_t> &out,int wait_ms)
{
    out.clear();
    std::unique_lock<std::mutex> lock(m);
    if(q.empty()&&!ended)cv.wait_for(lock,std::chrono::milliseconds(wait_ms),[&]{return !q.empty()||ended;});
    out.swap(q);
    cv_room.notify_all();
    return !(out.empty()&&ended);
}

bool Lc29hLink::write(const uint8_t *data,size_t n)
{
    if(is_replay||!port.is_open())return false;
    std::lock_guard<std::mutex> lock(wm);
    const bool ok=port.write(data,n);
    if(ok)n_out+=(long long)n;
    return ok;
}

bool Lc29hLink::write_rtcm(const uint8_t *data,size_t n)
{
    if(is_replay||!port.is_open())return false;
    std::lock_guard<std::mutex> lock(rm);
    rtcm_buf.insert(rtcm_buf.end(),data,data+n);
    std::vector<uint8_t> out;
    size_t pos=0;
    while(pos<rtcm_buf.size())
    {
        if(rtcm_buf[pos]!=0xD3)
        {
            pos++;
            continue;
        }
        if(rtcm_buf.size()-pos<3)break;
        const size_t len=((size_t)(rtcm_buf[pos+1]&0x03)<<8)|rtcm_buf[pos+2];
        if(rtcm_buf.size()-pos<len+6)break;
        const uint32_t crc=rtcm_crc24q(&rtcm_buf[pos],len+3);
        const uint32_t got=((uint32_t)rtcm_buf[pos+len+3]<<16)|((uint32_t)rtcm_buf[pos+len+4]<<8)|rtcm_buf[pos+len+5];
        if(crc!=got)
        {
            //(not a message's start after all)
            pos++;
            continue;
        }
        out.insert(out.end(),rtcm_buf.begin()+(long)pos,rtcm_buf.begin()+(long)(pos+len+6));
        pos+=len+6;
    }
    rtcm_buf.erase(rtcm_buf.begin(),rtcm_buf.begin()+(long)pos);
    //(a stream that never frames: not kept without end)
    if(rtcm_buf.size()>65536)rtcm_buf.clear();
    if(out.empty())return true;
    {
        std::lock_guard<std::mutex> ol(om);
        oq_bytes+=out.size();
        oq.push_back(std::move(out));
        //(some 20 s of a caster's stream: older ones are no use to it)
        while((oq_bytes>40000)&&(oq.size()>1))
        {
            oq_bytes-=oq.front().size();
            n_dropped+=(long long)oq.front().size();
            oq.pop_front();
        }
    }
    ocv.notify_one();
    return true;
}

void Lc29hLink::run_writer()
{
    for(;;)
    {
        std::vector<uint8_t> out;
        {
            std::unique_lock<std::mutex> lock(om);
            ocv.wait(lock,[&]{return quit||!oq.empty();});
            if(quit)return;
            out=std::move(oq.front());
            oq.pop_front();
            oq_bytes-=out.size();
        }
        if(!write(out.data(),out.size()))n_dropped+=(long long)out.size();
    }
}

bool Lc29hLink::set_baud(int baud,std::string &error)
{
    if(is_replay)return false;
    std::lock_guard<std::mutex> lock(wm);
    return port.set_baud(baud,error);
}

bool Lc29hLink::send(const std::string &body)
{
    const std::string s=nmea_sentence(body);
    return write((const uint8_t*)s.data(),s.size());
}

std::string Lc29hLink::description() const
{
    return what;
}

std::string Lc29hLink::end_reason() const
{
    std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(m));
    return why_ended;
}

}
