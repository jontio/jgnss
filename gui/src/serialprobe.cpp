#include "serialprobe.h"

#include <QDir>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QRegularExpression>

#include <atomic>
#include <cstring>

#ifdef Q_OS_UNIX
#include <cerrno>
#include <csignal>
#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>
#endif
#ifdef Q_OS_WIN
#include <windows.h>
#endif

namespace serialprobe {

static std::atomic<int> probes{0};

int probes_run()
{
    return probes.load();
}

const QList<int> &bauds()
{
    //(the receiver's order: lc29h_receiver.cpp's)
    static const QList<int> b={115200,460800,921600,230400,38400,9600};
    return b;
}

//------------------------------------------------------------ what's heard

static quint32 crc24q(const uchar *p,int n)
{
    quint32 crc=0;
    for(int i=0;i<n;i++)
    {
        crc^=(quint32)p[i]<<16;
        for(int b=0;b<8;b++)
        {
            crc<<=1;
            if(crc&0x1000000)crc^=0x1864CFB;
        }
    }
    return crc&0xFFFFFF;
}

//(BITS bits from bit POS of P, the first the most significant)
static quint32 bits(const uchar *p,int pos,int n)
{
    quint32 v=0;
    for(int i=0;i<n;i++)v=(v<<1)|((p[(pos+i)/8]>>(7-(pos+i)%8))&1);
    return v;
}

//(a GSV's signal id, NMEA 4.11, for a second band: GPS and QZSS L5 (7, 8),
//Galileo E5a (1), BeiDou B2a (5))
static bool second_band(const QString &talker,const QString &id)
{
    bool ok=false;
    const int s=id.toInt(&ok,16);
    if(!ok)return false;
    if((talker=="GP")||(talker=="GQ"))return (s==7)||(s==8);
    if(talker=="GA")return s==1;
    if((talker=="GB")||(talker=="BD"))return s==5;
    return false;
}

Heard listen(const QByteArray &bytes)
{
    Heard h;
    h.bytes=bytes.size();
    const uchar *d=(const uchar *)bytes.constData();
    const int n=bytes.size();
    for(int i=0;i<n;i++)
    {
        //NMEA: $ADDRESS,...*HH
        if(d[i]=='$')
        {
            int j=i+1;
            uchar x=0;
            while((j<n)&&(j-i<100)&&(d[j]!='*')&&(d[j]!='\r')&&(d[j]!='\n')&&(d[j]>=0x20)&&(d[j]<0x7f))x^=d[j++];
            if((j+2<n)&&(d[j]=='*'))
            {
                bool ok=false;
                const int cs=QByteArray((const char *)d+j+1,2).toInt(&ok,16);
                if(ok&&(cs==x))
                {
                    h.nmea++;
                    const QString body=QString::fromLatin1((const char *)d+i+1,j-i-1);
                    const QStringList f=body.split(',');
                    const QString addr=f.value(0);
                    if(addr.startsWith("PQTM")||addr.startsWith("PAIR"))h.quectel++;
                    //(GSV: after its three counts, four fields a satellite, then
                    //(NMEA 4.11) the signal's id)
                    if((addr.size()==5)&&addr.endsWith("GSV")&&(f.size()>=5)&&(((f.size()-4)%4)==1))
                        if(second_band(addr.left(2),f.last()))h.dual=true;
                    i=j+2;
                }
            }
            continue;
        }
        //RTCM 3: D3, 6 bits nought, 10 bits of length, the message, CRC-24Q
        if((d[i]==0xD3)&&(i+3<n)&&((d[i+1]&0xFC)==0))
        {
            const int len=((d[i+1]&3)<<8)|d[i+2];
            if((len>=2)&&(i+3+len+3<=n)&&(crc24q(d+i,3+len)==(((quint32)d[i+3+len]<<16)|((quint32)d[i+4+len]<<8)|d[i+5+len])))
            {
                h.rtcm++;
                const uchar *m=d+i+3;
                const int type=(int)bits(m,0,12);
                //(an MSM's signal mask, after its 73 bits of header and its 64
                //satellites' mask: ids 22 to 24 are L5, E5a and B2a)
                const bool msm=((type>=1071)&&(type<=1077))||((type>=1091)&&(type<=1097))||((type>=1111)&&(type<=1117))||
                               ((type>=1121)&&(type<=1127));
                if(msm&&(len*8>=137+32))
                {
                    const quint32 sig=bits(m,137,32);
                    for(int id=22;id<=24;id++)if(sig&(1u<<(32-id)))h.rtcm_l5=true;
                }
                i+=3+len+3-1;
            }
        }
    }
    return h;
}

bool is_gnss(const Heard &h)
{
    return (h.nmea>=2)||(h.rtcm>=1);
}

bool lc29h(const Heard &h)
{
    return is_gnss(h)&&((h.quectel>0)||h.dual||h.rtcm_l5);
}

//("NMEA and RTCM 3, L1 and L5, Quectel's own sentences")
static QString details(const Heard &h)
{
    QStringList how;
    if(h.nmea)how<<"NMEA";
    if(h.rtcm)how<<"RTCM 3";
    QString t=how.join(" and ");
    t+=(h.dual||h.rtcm_l5)?QString(", L1 and L5"):QString(", L1 alone");
    if(h.quectel>0)t+=", Quectel's own sentences";
    return t;
}

QString what(const Heard &h)
{
    if(!is_gnss(h))return QString();
    if(lc29h(h))return QString("an LC29H (%1)").arg(details(h));
    return QString("a GNSS module (%1: not an LC29H, as far as can be told)").arg(details(h));
}

//------------------------------------------------------------ ports

bool same_port(const QString &a,const QString &b)
{
    if(a.trimmed().isEmpty()||b.trimmed().isEmpty())return false;
#ifdef Q_OS_WIN
    auto bare=[](QString s){s=s.trimmed();if(s.startsWith("\\\\.\\"))s=s.mid(4);return s.toUpper();};
    return bare(a)==bare(b);
#else
    if(a.trimmed()==b.trimmed())return true;
    const QString ca=QFileInfo(a.trimmed()).canonicalFilePath(),cb=QFileInfo(b.trimmed()).canonicalFilePath();
    return !ca.isEmpty()&&(ca==cb);
#endif
}

bool busy_elsewhere(const QString &name,QString *why)
{
#ifdef Q_OS_LINUX
    const QString real=QFileInfo(name).canonicalFilePath();
    if(real.isEmpty())return false;
    struct stat ds;
    if(::stat(QFile::encodeName(real).constData(),&ds)!=0)return false;
    //(a lock file, UUCP's, as minicom and others leave: its process alive)
    for(const char *dir:{"/var/lock","/run/lock"})
    {
        QFile f(QString(dir)+"/LCK.."+QFileInfo(real).fileName());
        if(!f.open(QIODevice::ReadOnly))continue;
        const QByteArray t=f.read(64);
        bool ok=false;
        int pid=t.trimmed().toInt(&ok);
        if(!ok&&(t.size()>=4))
        {
            int bin=0;
            memcpy(&bin,t.constData(),sizeof bin);
            pid=bin;
            ok=true;
        }
        if(ok&&(pid>0)&&((::kill((pid_t)pid,0)==0)||(errno==EPERM)))
        {
            if(why)*why=QString("its lock file %1 is process %2's").arg(f.fileName()).arg(pid);
            return true;
        }
    }
    //(another process's open files: this user's (others' can't be read;
    //an exclusive open (TIOCEXCL) or an flock tells those))
    const pid_t me=::getpid();
    for(const QString &n:QDir("/proc").entryList(QDir::Dirs|QDir::NoDotAndDotDot))
    {
        bool ok=false;
        const int pid=n.toInt(&ok);
        if(!ok||(pid==(int)me))continue;
        const QString fd_dir="/proc/"+n+"/fd";
        for(const QString &fd:QDir(fd_dir).entryList(QDir::Files|QDir::System|QDir::NoDotAndDotDot))
        {
            struct stat fs;
            if(::stat(QFile::encodeName(fd_dir+"/"+fd).constData(),&fs)!=0)continue;
            if(S_ISCHR(fs.st_mode)&&(fs.st_rdev==ds.st_rdev))
            {
                QFile c("/proc/"+n+"/comm");
                const QString comm=c.open(QIODevice::ReadOnly)?QString::fromLocal8Bit(c.readAll()).trimmed():QString();
                if(why)*why=QString("process %1%2 has it open").arg(pid).arg(comm.isEmpty()?QString():" ("+comm+")");
                return true;
            }
        }
    }
#else
    (void)name;
    (void)why;
#endif
    return false;
}

#ifdef Q_OS_UNIX
static bool speed_of(int baud,speed_t &s)
{
    switch(baud)
    {
    case 9600:s=B9600;return true;
    case 19200:s=B19200;return true;
    case 38400:s=B38400;return true;
    case 57600:s=B57600;return true;
    case 115200:s=B115200;return true;
    case 230400:s=B230400;return true;
#ifdef B460800
    case 460800:s=B460800;return true;
#endif
#ifdef B921600
    case 921600:s=B921600;return true;
#endif
    default:return false;
    }
}
#endif

//(the words for a port's result)
static void say(Port &p)
{
    if(p.state=="found")
    {
        p.text=lc29h(p.heard)?QString("LC29H on %1 at %2 (%3)").arg(p.name).arg(p.baud).arg(details(p.heard))
                             :QString("A GNSS module on %1 at %2 (%3: not an LC29H, as far as can be told)").arg(p.name).arg(p.baud)
                                  .arg(details(p.heard));
    }
    else if(p.state=="silent")p.text=p.name+": nothing heard (nothing connected, or a module that's off or not sending)";
    else if(p.state=="other")p.text=p.name+": bytes, but no NMEA or RTCM 3 at the baud rates tried";
}

Port probe(const QString &name,const QList<int> &rates,int ms)
{
    Port p;
    p.name=name;
    probes++;
    QString why;
    if(busy_elsewhere(name,&why))
    {
        p.state="busy";
        p.text=QString("%1: in use by another program (%2): left alone").arg(name,why);
        return p;
    }
#ifdef Q_OS_UNIX
    //(read-only: nothing can be sent. Non-blocking, so a port with no
    //carrier doesn't hold the open)
    const int fd=::open(QFile::encodeName(name).constData(),O_RDONLY|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
    if(fd<0)
    {
        const int e=errno;
        if(e==EBUSY)
        {
            p.state="busy";
            p.text=name+": in use by another program (it has it to itself): left alone";
        }
        else
        {
            p.state="error";
            p.text=QString("%1: can't open it: %2").arg(name,QString::fromLocal8Bit(strerror(e)))+
                   ((e==EACCES)?QString(" (on Linux, add yourself to the dialout group, then log in again)"):QString());
        }
        return p;
    }
    //(another program's flock on it: busy, and its settings not touched.
    //Ours while it's listened to, and opened exclusively meanwhile: no one
    //else opens it)
    if(::flock(fd,LOCK_EX|LOCK_NB)!=0)
    {
        ::close(fd);
        p.state="busy";
        p.text=name+": in use by another program (it's locked): left alone";
        return p;
    }
    termios saved;
    if(::tcgetattr(fd,&saved)!=0)
    {
        ::flock(fd,LOCK_UN);
        ::close(fd);
        p.state="error";
        p.text=name+": not a serial port";
        return p;
    }
    //(raw at once, no echo: a tty echoes what it gets back out unless it's
    //told not to; and no XON/XOFF of its own)
    auto raw=[&](speed_t sp)
    {
        termios t=saved;
        cfmakeraw(&t);
        t.c_cflag|=CLOCAL|CREAD;
        t.c_cflag&=~(CSTOPB|PARENB|CRTSCTS);
        t.c_cflag=(t.c_cflag&~CSIZE)|CS8;
        t.c_iflag&=~(IXON|IXOFF|IXANY);
        t.c_lflag&=~(ECHO|ECHONL|ICANON|ISIG|IEXTEN);
        t.c_cc[VMIN]=0;
        t.c_cc[VTIME]=0;
        cfsetispeed(&t,sp);
        cfsetospeed(&t,sp);
        return ::tcsetattr(fd,TCSANOW,&t)==0;
    };
    raw(cfgetispeed(&saved));
    ::ioctl(fd,TIOCEXCL);
    bool any=false;
    for(int i=0;i<rates.size();i++)
    {
        speed_t sp;
        if(!speed_of(rates[i],sp)||!raw(sp))continue;
        //(what came at the last rate isn't this one's)
        ::tcflush(fd,TCIFLUSH);
        QByteArray got;
        QElapsedTimer et;
        et.start();
        while((et.elapsed()<ms)&&(got.size()<65536))
        {
            pollfd pf;
            pf.fd=fd;
            pf.events=POLLIN;
            pf.revents=0;
            const int r=::poll(&pf,1,100);
            if(r<=0)continue;
            char buf[4096];
            const ssize_t k=::read(fd,buf,sizeof buf);
            if(k>0)got.append(buf,(int)k);
            else if((k<0)&&(errno!=EAGAIN)&&(errno!=EINTR))break;
            //(a pseudo terminal's other end closed, a USB adapter pulled)
            else if((k==0)&&(pf.revents&(POLLHUP|POLLERR)))break;
        }
        const Heard h=listen(got);
        any=any||!got.isEmpty();
        if(is_gnss(h))
        {
            p.state="found";
            p.baud=rates[i];
            p.heard=h;
            break;
        }
        //(nothing at all at the first rate: nothing's sending)
        if((i==0)&&got.isEmpty())break;
    }
    //(its rate as it was; raw, no echo, kept)
    {
        termios t;
        if(::tcgetattr(fd,&t)==0)
        {
            cfsetispeed(&t,cfgetispeed(&saved));
            cfsetospeed(&t,cfgetospeed(&saved));
            ::tcsetattr(fd,TCSANOW,&t);
        }
    }
    ::ioctl(fd,TIOCNXCL);
    ::flock(fd,LOCK_UN);
    ::close(fd);
#elif defined(Q_OS_WIN)
    //(a COM port is one program's at a time: one in use can't be opened.
    //Read-only, and no XON/XOFF of the driver's own: nothing is sent)
    const QString dev=name.startsWith("\\\\.\\")?name:"\\\\.\\"+name;
    HANDLE h=CreateFileW((const wchar_t *)dev.utf16(),GENERIC_READ,0,nullptr,OPEN_EXISTING,0,nullptr);
    if(h==INVALID_HANDLE_VALUE)
    {
        const DWORD e=GetLastError();
        if((e==ERROR_ACCESS_DENIED)||(e==ERROR_SHARING_VIOLATION))
        {
            p.state="busy";
            p.text=name+": in use by another program: left alone";
        }
        else
        {
            p.state="error";
            p.text=QString("%1: can't open it (Windows error %2)").arg(name).arg((qulonglong)e);
        }
        return p;
    }
    DCB saved;
    memset(&saved,0,sizeof saved);
    saved.DCBlength=sizeof saved;
    COMMTIMEOUTS saved_t;
    memset(&saved_t,0,sizeof saved_t);
    if(!GetCommState(h,&saved))
    {
        CloseHandle(h);
        p.state="error";
        p.text=name+": not a serial port";
        return p;
    }
    GetCommTimeouts(h,&saved_t);
    COMMTIMEOUTS ct;
    memset(&ct,0,sizeof ct);
    ct.ReadIntervalTimeout=MAXDWORD;
    ct.ReadTotalTimeoutMultiplier=MAXDWORD;
    ct.ReadTotalTimeoutConstant=100;
    SetCommTimeouts(h,&ct);
    bool any=false;
    for(int i=0;i<rates.size();i++)
    {
        DCB d=saved;
        d.BaudRate=(DWORD)rates[i];
        d.ByteSize=8;
        d.Parity=NOPARITY;
        d.StopBits=ONESTOPBIT;
        d.fBinary=TRUE;
        d.fParity=FALSE;
        d.fOutxCtsFlow=FALSE;
        d.fOutxDsrFlow=FALSE;
        d.fOutX=FALSE;
        d.fInX=FALSE;
        if(!SetCommState(h,&d))continue;
        PurgeComm(h,PURGE_RXCLEAR);
        QByteArray got;
        QElapsedTimer et;
        et.start();
        while((et.elapsed()<ms)&&(got.size()<65536))
        {
            char buf[4096];
            DWORD k=0;
            if(!ReadFile(h,buf,sizeof buf,&k,nullptr))break;
            if(k>0)got.append(buf,(int)k);
        }
        const Heard hd=listen(got);
        any=any||!got.isEmpty();
        if(is_gnss(hd))
        {
            p.state="found";
            p.baud=rates[i];
            p.heard=hd;
            break;
        }
        if((i==0)&&got.isEmpty())break;
    }
    SetCommState(h,&saved);
    SetCommTimeouts(h,&saved_t);
    CloseHandle(h);
#else
    bool any=false;
    (void)rates;
    (void)ms;
#endif
    if(p.state.isEmpty())p.state=any?"other":"silent";
    say(p);
    return p;
}

QVector<Port> probe_all(const QStringList &names,const QStringList &skip,int ms)
{
    QVector<Port> v;
    for(const QString &n:names)
    {
        bool ours=false;
        for(const QString &s:skip)if(same_port(n,s))ours=true;
        if(ours)
        {
            Port p;
            p.name=n;
            p.state="skipped";
            p.text=n+": this GUI's receiver uses it: left alone";
            v.push_back(p);
            continue;
        }
        v.push_back(probe(n,bauds(),ms));
    }
    return v;
}

}
