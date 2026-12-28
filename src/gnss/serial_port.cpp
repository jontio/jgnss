#include "serial_port.h"

#include <algorithm>
#include <chrono>
#include <cstring>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <cerrno>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>
#include <climits>
#include <cstdlib>
#endif

namespace gnss {

SerialPort::~SerialPort()
{
    close();
}

#ifdef _WIN32

static std::string win_error(DWORD e)
{
    char buf[256]={0};
    FormatMessageA(FORMAT_MESSAGE_FROM_SYSTEM|FORMAT_MESSAGE_IGNORE_INSERTS,nullptr,e,0,buf,sizeof(buf),nullptr);
    std::string s=buf;
    while(!s.empty()&&((s.back()=='\n')||(s.back()=='\r')||(s.back()==' ')||(s.back()=='.')))s.pop_back();
    return s.empty()?("error "+std::to_string((unsigned long)e)):s;
}

bool SerialPort::open(const std::string &name,int baud,std::string &error)
{
    close();
    //(COM10 and over need the \\.\ form; it works for all)
    std::string path=name;
    if(path.rfind("\\\\.\\",0)!=0)path="\\\\.\\"+path;
    HANDLE hh=CreateFileA(path.c_str(),GENERIC_READ|GENERIC_WRITE,0,nullptr,OPEN_EXISTING,FILE_FLAG_OVERLAPPED,nullptr);
    if(hh==INVALID_HANDLE_VALUE)
    {
        const DWORD e=GetLastError();
        error="can't open "+name+": "+win_error(e)+((e==ERROR_ACCESS_DENIED)?" (another program has it open?)":"");
        return false;
    }
    h=hh;
    port_name=name;
    ev_read=CreateEventA(nullptr,TRUE,FALSE,nullptr);
    ev_write=CreateEventA(nullptr,TRUE,FALSE,nullptr);
    if(!ev_read||!ev_write)
    {
        error="can't open "+name+": "+win_error(GetLastError());
        close();
        return false;
    }
    SetupComm(hh,65536,65536);
    if(!set_baud(baud,error))
    {
        close();
        return false;
    }
    PurgeComm(hh,PURGE_RXCLEAR|PURGE_TXCLEAR);
    //(the write's timeout too, before the first read sets its own)
    read_timeout=-2;
    set_timeouts(100);
    return true;
}

bool SerialPort::set_timeouts(int read_ms)
{
    //(a read: back at once with what's there, else as soon as a byte comes,
    //or after read_ms)
    COMMTIMEOUTS to;
    memset(&to,0,sizeof(to));
    to.ReadIntervalTimeout=MAXDWORD;
    to.ReadTotalTimeoutMultiplier=MAXDWORD;
    to.ReadTotalTimeoutConstant=(DWORD)std::max(1,read_ms);
    to.WriteTotalTimeoutConstant=2000;
    if(!SetCommTimeouts((HANDLE)h,&to))return false;
    read_timeout=read_ms;
    return true;
}

bool SerialPort::set_baud(int baud,std::string &error)
{
    if(!h)
    {
        error="not open";
        return false;
    }
    DCB dcb;
    memset(&dcb,0,sizeof(dcb));
    dcb.DCBlength=sizeof(dcb);
    if(!GetCommState((HANDLE)h,&dcb))
    {
        error="can't read "+port_name+"'s settings: "+win_error(GetLastError());
        return false;
    }
    dcb.BaudRate=(DWORD)baud;
    dcb.ByteSize=8;
    dcb.Parity=NOPARITY;
    dcb.StopBits=ONESTOPBIT;
    dcb.fBinary=TRUE;
    dcb.fParity=FALSE;
    dcb.fOutxCtsFlow=FALSE;
    dcb.fOutxDsrFlow=FALSE;
    dcb.fDtrControl=DTR_CONTROL_ENABLE;
    dcb.fDsrSensitivity=FALSE;
    dcb.fOutX=FALSE;
    dcb.fInX=FALSE;
    dcb.fErrorChar=FALSE;
    dcb.fNull=FALSE;
    dcb.fRtsControl=RTS_CONTROL_ENABLE;
    dcb.fAbortOnError=FALSE;
    if(!SetCommState((HANDLE)h,&dcb))
    {
        error="can't set "+port_name+" to "+std::to_string(baud)+" baud: "+win_error(GetLastError());
        return false;
    }
    port_baud=baud;
    return true;
}

int SerialPort::read(uint8_t *buf,size_t n,int timeout_ms)
{
    if(!h)return -1;
    if((timeout_ms!=read_timeout)&&!set_timeouts(timeout_ms))return -1;
    OVERLAPPED ov;
    memset(&ov,0,sizeof(ov));
    ov.hEvent=(HANDLE)ev_read;
    DWORD got=0;
    bool ok=ReadFile((HANDLE)h,buf,(DWORD)std::min(n,(size_t)65536),&got,&ov)!=0;
    //(under way: until a byte comes or its timeout)
    if(!ok&&(GetLastError()==ERROR_IO_PENDING))ok=GetOverlappedResult((HANDLE)h,&ov,&got,TRUE)!=0;
    if(!ok)
    {
        //(a USB adapter unplugged: its handle's gone)
        DWORD errs=0;
        COMSTAT st;
        if(!ClearCommError((HANDLE)h,&errs,&st))return -1;
        return 0;
    }
    return (int)got;
}

bool SerialPort::write(const uint8_t *data,size_t n)
{
    if(!h)return false;
    size_t done=0;
    while(done<n)
    {
        OVERLAPPED ov;
        memset(&ov,0,sizeof(ov));
        ov.hEvent=(HANDLE)ev_write;
        DWORD w=0;
        if(!WriteFile((HANDLE)h,data+done,(DWORD)(n-done),&w,&ov))
        {
            if(GetLastError()!=ERROR_IO_PENDING)return false;
            if(!GetOverlappedResult((HANDLE)h,&ov,&w,TRUE))return false;
        }
        if(w==0)return false;//(the write timeout)
        done+=w;
    }
    return true;
}

void SerialPort::close()
{
    if(h)
    {
        CancelIoEx((HANDLE)h,nullptr);
        CloseHandle((HANDLE)h);
    }
    h=nullptr;
    if(ev_read)CloseHandle((HANDLE)ev_read);
    if(ev_write)CloseHandle((HANDLE)ev_write);
    ev_read=ev_write=nullptr;
}

bool SerialPort::is_open() const
{
    return h!=nullptr;
}

std::vector<SerialPort::Info> SerialPort::list()
{
    std::vector<Info> out;
    HKEY key;
    if(RegOpenKeyExA(HKEY_LOCAL_MACHINE,"HARDWARE\\DEVICEMAP\\SERIALCOMM",0,KEY_READ,&key)!=ERROR_SUCCESS)return out;
    for(DWORD i=0;;i++)
    {
        char vname[256],data[256];
        DWORD vl=sizeof(vname),dl=sizeof(data),type=0;
        const LONG r=RegEnumValueA(key,i,vname,&vl,nullptr,&type,(LPBYTE)data,&dl);
        if(r!=ERROR_SUCCESS)break;
        if(type!=REG_SZ)continue;
        Info x;
        x.name=std::string(data,strnlen(data,dl));
        x.description=std::string(vname,vl);
        out.push_back(x);
    }
    RegCloseKey(key);
    //(COM3 before COM10)
    std::sort(out.begin(),out.end(),[](const Info &a,const Info &b)
    {
        if(a.name.size()!=b.name.size())return a.name.size()<b.name.size();
        return a.name<b.name;
    });
    return out;
}

#else

static bool speed_of(int baud,speed_t &s)
{
    switch(baud)
    {
    //(the slow ones for LoRa radio modules' UARTs, which the GUI offers:
    //2400 stopped the receiver on 10 Dec, "isn't a baud rate this can set")
    case 300:s=B300;return true;
    case 600:s=B600;return true;
    case 1200:s=B1200;return true;
    case 2400:s=B2400;return true;
    case 4800:s=B4800;return true;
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
#ifdef B3000000
    case 3000000:s=B3000000;return true;
#endif
    default:return false;
    }
}

bool SerialPort::open(const std::string &name,int baud,std::string &error)
{
    close();
    const int f=::open(name.c_str(),O_RDWR|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
    if(f<0)
    {
        const int e=errno;
        error="can't open "+name+": "+strerror(e);
        if(e==EACCES)error+=" (on Linux, add yourself to the dialout group: sudo usermod -aG dialout $USER, then log in again)";
        if(e==EBUSY)error+=" (another program has it open?)";
        return false;
    }
    fd=f;
    port_name=name;
    //(no one else opens it while it's ours)
    ioctl(fd,TIOCEXCL);
    if(!set_baud(baud,error))
    {
        close();
        return false;
    }
    tcflush(fd,TCIOFLUSH);
    return true;
}

bool SerialPort::set_baud(int baud,std::string &error)
{
    if(fd<0)
    {
        error="not open";
        return false;
    }
    speed_t sp;
    if(!speed_of(baud,sp))
    {
        error=std::to_string(baud)+" isn't a baud rate this can set";
        return false;
    }
    termios t;
    if(tcgetattr(fd,&t)!=0)
    {
        error="can't read "+port_name+"'s settings: "+strerror(errno)+" (is it a serial port?)";
        return false;
    }
    cfmakeraw(&t);
    t.c_cflag|=CLOCAL|CREAD;
    t.c_cflag&=~(CSTOPB|PARENB|CRTSCTS);
    t.c_cflag=(t.c_cflag&~CSIZE)|CS8;
    t.c_iflag&=~(IXON|IXOFF|IXANY);
    t.c_cc[VMIN]=0;
    t.c_cc[VTIME]=0;
    cfsetispeed(&t,sp);
    cfsetospeed(&t,sp);
    if(tcsetattr(fd,TCSANOW,&t)!=0)
    {
        error="can't set "+port_name+" to "+std::to_string(baud)+" baud: "+strerror(errno);
        return false;
    }
    port_baud=baud;
    return true;
}

int SerialPort::read(uint8_t *buf,size_t n,int timeout_ms)
{
    if(fd<0)return -1;
    pollfd p;
    p.fd=fd;
    p.events=POLLIN;
    p.revents=0;
    const int r=poll(&p,1,timeout_ms);
    if(r<0)return (errno==EINTR)?0:-1;
    if(r==0)return 0;
    //(unplugged: POLLHUP or POLLERR, and nothing to read)
    if(p.revents&(POLLERR|POLLNVAL))return -1;
    const ssize_t k=::read(fd,buf,n);
    if(k>0)return (int)k;
    if((k<0)&&((errno==EAGAIN)||(errno==EINTR)))return 0;
    //(readable but nothing: the device has gone; a pseudo terminal's other
    //end closed)
    return -1;
}

bool SerialPort::write(const uint8_t *data,size_t n)
{
    if(fd<0)return false;
    size_t done=0;
    const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(2);
    while(done<n)
    {
        const ssize_t k=::write(fd,data+done,n-done);
        if(k>0)
        {
            done+=(size_t)k;
            continue;
        }
        if((k<0)&&(errno!=EAGAIN)&&(errno!=EINTR))return false;
        if(std::chrono::steady_clock::now()>until)return false;
        pollfd p;
        p.fd=fd;
        p.events=POLLOUT;
        p.revents=0;
        poll(&p,1,100);
    }
    return true;
}

void SerialPort::close()
{
    if(fd>=0)::close(fd);
    fd=-1;
}

bool SerialPort::is_open() const
{
    return fd>=0;
}

std::vector<SerialPort::Info> SerialPort::list()
{
    std::vector<Info> out;
    //(each device once: by its /dev name, with /dev/serial/by-id's name for
    //it as the description, which says what it is)
    std::vector<std::pair<std::string,std::string>> by_id;
    if(DIR *d=opendir("/dev/serial/by-id"))
    {
        while(dirent *e=readdir(d))
        {
            const std::string n=e->d_name;
            if(n.empty()||(n[0]=='.'))continue;
            const std::string link="/dev/serial/by-id/"+n;
            char real[PATH_MAX];
            if(realpath(link.c_str(),real))by_id.push_back({real,n});
        }
        closedir(d);
    }
    if(DIR *d=opendir("/dev"))
    {
        while(dirent *e=readdir(d))
        {
            const std::string n=e->d_name;
            if((n.rfind("ttyUSB",0)!=0)&&(n.rfind("ttyACM",0)!=0)&&(n.rfind("ttyAMA",0)!=0)&&(n.rfind("rfcomm",0)!=0))continue;
            Info x;
            x.name="/dev/"+n;
            for(const auto &b:by_id)if(b.first==x.name)x.description=b.second;
            out.push_back(x);
        }
        closedir(d);
    }
    std::sort(out.begin(),out.end(),[](const Info &a,const Info &b)
    {
        if(a.name.size()!=b.name.size())return a.name.size()<b.name.size();
        return a.name<b.name;
    });
    return out;
}

#endif

}
