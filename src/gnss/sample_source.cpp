#include "sample_source.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <fcntl.h>
#include <io.h>
#else
#include <cerrno>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>
#endif

namespace gnss {

bool parse_sample_format(const std::string &text,SampleFormat &format)
{
    if((text=="s16")||(text=="cs16")||(text=="int16"))format=SampleFormat::S16;
    else if((text=="u8")||(text=="cu8")||(text=="uint8"))format=SampleFormat::U8;
    else if((text=="f32")||(text=="cf32")||(text=="float"))format=SampleFormat::F32;
    else return false;
    return true;
}

size_t bytes_per_sample(SampleFormat format)
{
    switch(format)
    {
    case SampleFormat::S16: return 4;
    case SampleFormat::U8: return 2;
    case SampleFormat::F32: return 8;
    }
    return 4;
}

void convert_samples(const unsigned char *in,size_t n,SampleFormat format,cf *out)
{
    switch(format)
    {
    case SampleFormat::S16:
        for(size_t i=0;i<n;i++)
        {
            int16_t re,im;
            memcpy(&re,in+4*i,2);
            memcpy(&im,in+4*i+2,2);
            out[i]=cf(re/32768.0f,im/32768.0f);
        }
        break;
    case SampleFormat::U8:
        for(size_t i=0;i<n;i++)out[i]=cf((in[2*i]-127.5f)/128.0f,(in[2*i+1]-127.5f)/128.0f);
        break;
    case SampleFormat::F32:
        for(size_t i=0;i<n;i++)
        {
            float re,im;
            memcpy(&re,in+8*i,4);
            memcpy(&im,in+8*i+4,4);
            out[i]=cf(re,im);
        }
        break;
    }
}

//---- wav

bool WavSource::open(const std::string &filename,long long first_sample,long long max_samples)
{
    name=filename;
    if(!reader.open(filename))
    {
        err=reader.error();
        return false;
    }
    next=std::max(1LL,first_sample);
    end=reader.total_samples();
    if(max_samples>=0)end=std::min(end,next-1+max_samples);
    return true;
}

size_t WavSource::read(cf *out,size_t n)
{
    long long left=end-next+1;
    if(left<=0)return 0;
    n=(size_t)std::min<long long>((long long)n,left);
    if(!reader.read(next,n,buf))
    {
        err="can't read "+name;
        return 0;
    }
    for(size_t i=0;i<n;i++)out[i]=cf((float)buf[i].real(),(float)buf[i].imag());
    next+=n;
    return n;
}

//---- raw file or stdin

RawSource::~RawSource()
{
    if(fp&&!is_stdin)fclose(fp);
}

bool RawSource::open(const std::string &filename,SampleFormat f,double sample_rate)
{
    name=filename;
    format=f;
    fs=sample_rate;
    if(fs<=0)
    {
        err="raw IQ needs the sample rate (--rate)";
        return false;
    }
    if(filename=="-")
    {
        is_stdin=true;
        fp=stdin;
#ifdef _WIN32
        _setmode(_fileno(stdin),_O_BINARY);
#endif
    }
    else
    {
        fp=fopen(filename.c_str(),"rb");
        if(!fp)
        {
            err="can't open "+filename;
            return false;
        }
    }
#ifdef _WIN32
    //(a pipe, stdin's or a named pipe's (\\.\pipe\NAME): read with ReadFile,
    //which interrupt() can cancel. A file is read as before. (A stdin with
    //no handle at all has no descriptor: -2))
    const int fd=_fileno(fp);
    const HANDLE h=(fd>=0)?(HANDLE)_get_osfhandle(fd):INVALID_HANDLE_VALUE;
    if((h!=INVALID_HANDLE_VALUE)&&(h!=nullptr)&&(GetFileType(h)==FILE_TYPE_PIPE))pipe_handle=h;
#endif
    return true;
}

void RawSource::interrupt()
{
    stopped=true;
#ifdef _WIN32
    //(a read waiting in ReadFile for a pipe gone quiet is cancelled; again
    //every 10 ms until it's out, as it may have been about to start one when
    //stopped was set. Up to 2 s: what it's in, if not that, ends anyway. The
    //thread's id is held while it's cancelled, so it's that thread's.
    //CancelSynchronousIo reaches a read on a pipe opened for synchronous I/O
    //(cmd's |); a pipe opened for overlapped I/O, as Windows' OpenSSH server
    //gives a session's stdin, isn't reached by it, so the read on the handle
    //is cancelled with CancelIoEx too: only this reader reads it)
    for(int i=0;i<200;i++)
    {
        {
            std::lock_guard<std::mutex> l(reading_mutex);
            if(!reading_thread)return;
            if(HANDLE t=OpenThread(THREAD_TERMINATE,FALSE,(DWORD)reading_thread))
            {
                CancelSynchronousIo(t);
                CloseHandle(t);
            }
            CancelIoEx((HANDLE)pipe_handle,nullptr);
        }
        Sleep(10);
    }
#endif
}

size_t RawSource::read(cf *out,size_t n)
{
    if(!fp)return 0;
    size_t bps=bytes_per_sample(format);
    buf.resize(n*bps);
    size_t got=0;
#ifndef _WIN32
    if(is_stdin)
    {
        //(stdin: waiting for it in poll(), 0.2 s at a time, so interrupt()
        //is seen though nothing comes; read(2) rather than stdio's buffer,
        //which poll() can't see into. Whole samples only past a stop)
        const int fd=fileno(fp);
        while(got<n*bps)
        {
            if(stopped)break;
            pollfd p{fd,POLLIN,0};
            const int pr=poll(&p,1,200);
            if(pr<0)
            {
                if(errno==EINTR)continue;
                break;
            }
            if(pr==0)continue;
            const ssize_t r=::read(fd,buf.data()+got,n*bps-got);
            if(r<0)
            {
                if(errno==EINTR)continue;
                break;
            }
            if(r==0)break;
            got+=(size_t)r;
        }
        size_t samples=got/bps;
        convert_samples(buf.data(),samples,format,out);
        return samples;
    }
#else
    if(pipe_handle)
    {
        //(a pipe: ReadFile on its handle, which waits until something comes,
        //the other end closes it (ERROR_BROKEN_PIPE: the end), or interrupt()
        //cancels it (ERROR_OPERATION_ABORTED). Windows' pipes can't be
        //polled, and fread kept the reader, and so a stop, waiting while
        //the pipe was open and quiet. Whole samples only past a stop)
        const HANDLE h=(HANDLE)pipe_handle;
        {
            std::lock_guard<std::mutex> l(reading_mutex);
            reading_thread=GetCurrentThreadId();
        }
        while(got<n*bps)
        {
            if(stopped)break;
            DWORD r=0;
            const DWORD ask=(DWORD)std::min<size_t>(n*bps-got,(size_t)1<<24);
            if(!ReadFile(h,buf.data()+got,ask,&r,nullptr))
            {
                const DWORD e=GetLastError();
                if(e==ERROR_OPERATION_ABORTED)continue;
                //(a pipe left in non-blocking mode with nothing in it yet)
                if(e==ERROR_NO_DATA)
                {
                    Sleep(1);
                    continue;
                }
                break;
            }
            if(r==0)break;
            got+=r;
        }
        {
            std::lock_guard<std::mutex> l(reading_mutex);
            reading_thread=0;
        }
        size_t samples=got/bps;
        convert_samples(buf.data(),samples,format,out);
        return samples;
    }
#endif
    while(got<n*bps)
    {
        size_t r=fread(buf.data()+got,1,n*bps-got,fp);
        if(r==0)break;
        got+=r;
    }
    size_t samples=got/bps;
    convert_samples(buf.data(),samples,format,out);
    return samples;
}

//---- tcp

#ifdef _WIN32
typedef SOCKET socket_t;
static void close_socket(long long s){closesocket((SOCKET)s);}
#else
typedef int socket_t;
static void close_socket(long long s){::close((int)s);}
#endif

TcpSource::~TcpSource()
{
    if(sock>=0)close_socket(sock);
}

bool TcpSource::open(const std::string &host_port,SampleFormat f,double sample_rate)
{
    name=host_port;
    format=f;
    fs=sample_rate;
    if(fs<=0)
    {
        err="TCP IQ needs the sample rate (--rate)";
        return false;
    }
    size_t colon=host_port.rfind(':');
    if(colon==std::string::npos)
    {
        err="TCP needs host:port";
        return false;
    }
    std::string host=host_port.substr(0,colon);
    std::string port=host_port.substr(colon+1);
#ifdef _WIN32
    WSADATA wsa;
    WSAStartup(MAKEWORD(2,2),&wsa);
#endif
    addrinfo hints;
    memset(&hints,0,sizeof(hints));
    hints.ai_family=AF_UNSPEC;
    hints.ai_socktype=SOCK_STREAM;
    addrinfo *res=nullptr;
    if(getaddrinfo(host.c_str(),port.c_str(),&hints,&res)!=0)
    {
        err="can't look up "+host;
        return false;
    }
    for(addrinfo *p=res;p;p=p->ai_next)
    {
        socket_t s=socket(p->ai_family,p->ai_socktype,p->ai_protocol);
#ifdef _WIN32
        if(s==INVALID_SOCKET)continue;
#else
        if(s<0)continue;
#endif
        if(connect(s,p->ai_addr,(int)p->ai_addrlen)==0)
        {
            sock=(long long)s;
            break;
        }
        close_socket((long long)s);
    }
    freeaddrinfo(res);
    if(sock<0)
    {
        err="can't connect to "+host_port;
        return false;
    }
    //(a server gone without closing, its link dropped: the system's
    //keepalive ends the connection in the end)
    {
        int one=1;
        setsockopt((socket_t)sock,SOL_SOCKET,SO_KEEPALIVE,(const char*)&one,sizeof(one));
    }
    return true;
}

size_t TcpSource::read(cf *out,size_t n)
{
    if(sock<0)return 0;
    size_t bps=bytes_per_sample(format);
    buf.resize(n*bps+bps);
    while(buf_have<n*bps)
    {
        //(waiting in poll(), 0.2 s at a time, so interrupt() is seen though
        //nothing comes: a server that went silent with the connection open
        //kept the receiver from stopping until it closed)
        if(stopped)break;
#ifdef _WIN32
        WSAPOLLFD p;
        p.fd=(SOCKET)sock;
        p.events=POLLRDNORM;
        p.revents=0;
        const int pr=WSAPoll(&p,1,200);
        if(pr<0)break;
#else
        pollfd p{(int)sock,POLLIN,0};
        const int pr=poll(&p,1,200);
        if(pr<0)
        {
            if(errno==EINTR)continue;
            break;
        }
#endif
        if(pr==0)continue;
        int r=recv((socket_t)sock,(char*)buf.data()+buf_have,(int)(n*bps-buf_have),0);
        if(r<=0)break;
        buf_have+=r;
    }
    size_t samples=buf_have/bps;
    convert_samples(buf.data(),samples,format,out);
    //keep any part sample for next time
    size_t used=samples*bps;
    memmove(buf.data(),buf.data()+used,buf_have-used);
    buf_have-=used;
    return samples;
}

//---- real time pacing

size_t PacedSource::read(cf *out,size_t n)
{
    if(!started)
    {
        started=true;
        t0=std::chrono::steady_clock::now();
    }
    size_t got=src->read(out,n);
    total+=got;
    //wait until the samples would have arrived
    auto due=t0+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(total/src->sample_rate()));
    std::this_thread::sleep_until(due);
    return got;
}

//---- upsampling

std::vector<float> UpsampleSource::design(int L)
{
    //Kaiser, 60 dB (beta 0.1102*(60-8.7)), the transition a twelfth of the
    //input rate wide about half of it (the ideal interpolator's cutoff): 0.458
    //to 0.542 of the input rate, 2*pi/(12*L) rad at the output's
    const double A=60,beta=0.1102*(A-8.7),dw=2*M_PI/(12.0*L);
    int N=(int)std::ceil((A-8)/(2.285*dw))+1;
    N=((N+L-1)/L)*L;
    auto i0=[](double x)
    {
        double s=1,t=1;
        for(int k=1;k<100;k++)
        {
            t*=(0.5*x/k)*(0.5*x/k);
            s+=t;
            if(t<1e-16*s)break;
        }
        return s;
    };
    const double M=0.5*(N-1),i0b=i0(beta);
    std::vector<float> h((size_t)N);
    for(int n=0;n<N;n++)
    {
        const double x=(n-M)/L;
        const double s=(std::abs(x)<1e-12)?1.0:std::sin(M_PI*x)/(M_PI*x);
        const double r=(n-M)/M;
        h[(size_t)n]=(float)(s*i0(beta*std::sqrt(std::max(0.0,1-r*r)))/i0b);
    }
    return h;
}

UpsampleSource::UpsampleSource(std::unique_ptr<SampleSource> s,int f):src(std::move(s)),factor(std::max(1,f))
{
    h=design(factor);
    tpp=(int)h.size()/factor;
    ph.assign(h.size(),0.0f);
    for(int p=0;p<factor;p++)
    {
        double sum=0;
        for(int k=0;k<tpp;k++)sum+=h[(size_t)(p+factor*k)];
        for(int k=0;k<tpp;k++)ph[(size_t)(p*tpp+k)]=(float)(h[(size_t)(p+factor*k)]/sum);
    }
    delay=(int)std::lround(0.5*(double)(h.size()-1)/factor);
    hist=(size_t)std::max(tpp-1,delay);
    w.assign(hist,cf(0,0));
}

std::string UpsampleSource::description() const
{
    char b[96];
    snprintf(b,sizeof(b),", upsampled x%d to %.4g MS/s",factor,sample_rate()/1e6);
    return src->description()+b;
}

void UpsampleSource::run(size_t first,size_t count,cf *dst)
{
    //(the sums go across a block of outputs, so they vectorise; each output's
    //own sum is always taken in the same order, so it's the same whatever the
    //reads. The build never fuses multiply and add: GNSS_NATIVE has
    //-ffp-contract=off)
    const size_t B=2048;
    ar.resize(B);
    ai.resize(B);
    const size_t L=(size_t)factor;
    for(size_t j0=0;j0<count;j0+=B)
    {
        const size_t nb=std::min(B,count-j0);
        for(size_t p=0;p<L;p++)
        {
            const float *c=&ph[p*(size_t)tpp];
            float *sr=ar.data(),*si=ai.data();
            std::fill(sr,sr+nb,0.0f);
            std::fill(si,si+nb,0.0f);
            for(int k=0;k<tpp;k++)
            {
                const float ck=c[k];
                const float *xrk=&xr[first+j0-(size_t)k];
                const float *xik=&xi[first+j0-(size_t)k];
#pragma omp simd
                for(size_t j=0;j<nb;j++)
                {
                    sr[j]+=ck*xrk[j];
                    si[j]+=ck*xik[j];
                }
            }
            for(size_t j=0;j<nb;j++)
            {
                //(a gap's zeros come out as zeros, after the filter's delay)
                const bool blank=(w[first+j0+j-(size_t)delay]==cf(0,0));
                dst[(j0+j)*L+p]=blank?cf(0,0):cf(sr[j],si[j]);
            }
        }
    }
}

size_t UpsampleSource::read(cf *out,size_t n)
{
    const size_t L=(size_t)factor;
    size_t got=0;
    while(got<n)
    {
        if(pend_at<pend.size())
        {
            const size_t k=std::min(n-got,pend.size()-pend_at);
            std::copy(pend.begin()+(std::ptrdiff_t)pend_at,pend.begin()+(std::ptrdiff_t)(pend_at+k),out+got);
            pend_at+=k;
            got+=k;
            continue;
        }
        const size_t want=(n-got+L-1)/L;
        w.resize(hist+want);
        const size_t r=src->read(w.data()+hist,want);
        if(r==0)
        {
            err=src->error();
            w.resize(hist);
            break;
        }
        w.resize(hist+r);
        xr.resize(w.size());
        xi.resize(w.size());
        for(size_t i=0;i<w.size();i++)
        {
            xr[i]=w[i].real();
            xi[i]=w[i].imag();
        }
        //(outputs that fit go straight out; the rest wait)
        const size_t fit=std::min(r,(n-got)/L);
        if(fit)run(hist,fit,out+got);
        got+=fit*L;
        if(fit<r)
        {
            pend.resize((r-fit)*L);
            run(hist+fit,r-fit,pend.data());
            pend_at=0;
        }
        //(the last hist input samples, for the next read)
        std::copy(w.end()-(std::ptrdiff_t)hist,w.end(),w.begin());
        w.resize(hist);
    }
    return got;
}

}

namespace gnss {

DcBlockSource::DcBlockSource(std::unique_ptr<SampleSource> s,double min_db)
    :src(std::move(s)),min_dbhz(min_db)
{
    B=std::max(1LL,(long long)std::llround(src->sample_rate()/10));
}

void DcBlockSource::end_block()
{
    if(sn>0)
    {
        const double br=sr/sn,bi=si/sn,bp=sp/sn;
        //(averaged over about a second: ten blocks)
        if(!have)
        {
            mr=br;
            mi=bi;
            mp=bp;
            have=true;
        }
        else
        {
            const double a=0.1;
            mr+=a*(br-mr);
            mi+=a*(bi-mi);
            mp+=a*(bp-mp);
        }
        //(the DC's power over the noise's density: the rest over the band)
        const double pdc=mr*mr+mi*mi,pn=mp-pdc;
        const double dbhz=(pn>0)?10*std::log10(pdc/pn*sample_rate()):-INFINITY;
        on=std::isfinite(dbhz)&&(dbhz>=min_dbhz);
        dc=cf((float)mr,(float)mi);
        if(on)max_db=std::max(max_db,dbhz);
    }
    sr=si=sp=0;
    sn=0;
}

size_t DcBlockSource::read(cf *out,size_t n)
{
    const size_t got=src->read(out,n);
    //(a run of samples at a time, up to the block's end: the block's end
    //found once a run rather than with a division a sample. The same sums
    //in the same order)
    size_t j=0;
    while(j<got)
    {
        if(at>0&&(at%B)==0)end_block();
        const size_t run=(size_t)std::min<long long>(B-(at%B),(long long)(got-j));
        const size_t j_end=j+run;
        at+=(long long)run;
        for(;j<j_end;j++)
        {
            const cf x=out[j];
            if((x.real()==0)&&(x.imag()==0))continue;
            sr+=x.real();
            si+=x.imag();
            sp+=(double)x.real()*x.real()+(double)x.imag()*x.imag();
            sn++;
            if(!on)continue;
            cf y=x-dc;
            if((y.real()==0)&&(y.imag()==0))y=cf(1e-9f,0);
            out[j]=y;
            n_removed++;
        }
    }
    return got;
}

//---- the SDRplay sample numbering, tested on a file (--numbering-test)

bool NumberingTestSource::configure(const std::string &spec)
{
    spec_text=spec;
    const double fs=src->sample_rate();
    num=SampleNumbering(fs);
    report=NumberingReport(fs,"the input");
    report.since_start=true;
    auto split=[](const std::string &v,char sep)
    {
        std::vector<std::string> out;
        size_t a=0;
        while(a<v.size())
        {
            size_t b=v.find(sep,a);
            if(b==std::string::npos)b=v.size();
            out.push_back(v.substr(a,b-a));
            a=b+1;
        }
        return out;
    };
    auto pairs=[&](const std::string &v,std::vector<std::pair<double,double>> &out)
    {
        for(const std::string &x:split(v,'/'))
        {
            double p=0,q=0;
            if(sscanf(x.c_str(),"%lf:%lf",&p,&q)!=2)return false;
            out.push_back({p,q});
        }
        return true;
    };
    for(const std::string &item:split(spec,','))
    {
        if(item.empty())continue;
        const size_t eq=item.find('=');
        const std::string k=item.substr(0,eq),v=(eq==std::string::npos)?std::string():item.substr(eq+1);
        bool ok=(eq!=std::string::npos)&&!v.empty();
        if(!ok){}
        else if(k=="n")ok=((cb_n=(unsigned int)atol(v.c_str()))>0);
        else if(k=="burst")ok=((burst=atoi(v.c_str()))>0);
        else if(k=="latency")ok=((latency=atof(v.c_str()))>=0);
        else if(k=="start")
        {
            start=(unsigned int)strtoull(v.c_str(),nullptr,0);
            start_given=true;
        }
        else if(k=="jump")ok=((jump=strtoll(v.c_str(),nullptr,0))>0);
        else if(k=="span")ok=((span=atoi(v.c_str()))>0);
        else if(k=="persist")persist=(atoi(v.c_str())!=0);
        else if(k=="mislabel")for(const std::string &x:split(v,'/'))mislabels.push_back(atof(x.c_str()));
        else if(k=="stall")ok=pairs(v,stalls);
        else if(k=="lose")ok=pairs(v,losses);
        else ok=false;
        if(!ok)
        {
            err="--numbering-test: can't read \""+item+"\" (n, burst, latency, start, mislabel, jump, span, persist, stall, lose)";
            return false;
        }
    }
    if(!start_given)start=(unsigned int)(4294967296.0-std::floor(10*fs));
    std::sort(mislabels.begin(),mislabels.end());
    std::sort(stalls.begin(),stalls.end());
    std::sort(losses.begin(),losses.end());
    set_up=true;
    return true;
}

void NumberingTestSource::next_burst()
{
    const double fs=sample_rate();
    //(a real loss due: left out of the input, the count going on over it)
    while((next_loss<losses.size())&&(pos>=(long long)std::llround(losses[next_loss].first*fs)))
    {
        long long k=std::llround(losses[next_loss].second*1e-3*fs);
        cbuf.resize(cb_n);
        while(k>0)
        {
            const size_t got=src->read(cbuf.data(),(size_t)std::min<long long>(k,cb_n));
            if(got==0)
            {
                ended=true;
                break;
            }
            k-=(long long)got;
            pos+=(long long)got;
        }
        next_loss++;
    }
    //(a mislabel due: this burst's first callbacks; several due at once are one)
    if((next_mislabel<mislabels.size())&&(pos>=(long long)std::llround(mislabels[next_mislabel]*fs)))
    {
        if(persist)offset+=jump;
        else mislabel_left=span;
        while((next_mislabel<mislabels.size())&&(pos>=(long long)std::llround(mislabels[next_mislabel]*fs)))next_mislabel++;
    }
    //(when the host gets the burst: its last sample's time and the latency,
    //or the end of a stall it was made in)
    const double end_t=(double)(pos+(long long)burst*cb_n)/fs;
    double t=end_t+latency;
    for(const auto &s:stalls)if((end_t>=s.first)&&(end_t<s.first+s.second))t=std::max(t,s.first+s.second+latency);
    for(int i=0;(i<burst)&&!ended;i++)
    {
        std::vector<cf> s(cb_n);
        size_t got=0;
        while(got<cb_n)
        {
            const size_t g=src->read(s.data()+got,cb_n-got);
            if(g==0)break;
            got+=g;
        }
        if(got==0)
        {
            ended=true;
            break;
        }
        s.resize(got);
        const unsigned long long label=(unsigned long long)start+(unsigned long long)(pos+offset+((mislabel_left>0)?jump:0));
        if(mislabel_left>0)mislabel_left--;
        pos+=(long long)got;
        num.add((unsigned int)label,std::move(s),t,false,ready);
        if(got<cb_n)ended=true;
    }
    if(ended)num.flush(ready);
    for(const SampleNumbering::Decision &d:num.made)report.add(d,d.t);
    num.made.clear();
    for(std::string &l:report.due(t))notes.push_back(std::move(l));
}

size_t NumberingTestSource::read(cf *out,size_t n)
{
    size_t got=0;
    while(got<n)
    {
        if(ready_at>=ready.size())
        {
            ready.clear();
            ready_at=0;
            piece_at=0;
            if(ended||!set_up)break;
            next_burst();
            continue;
        }
        SampleNumbering::Piece &p=ready[ready_at];
        const size_t len=p.zeros?(size_t)p.zeros:p.s.size();
        const size_t k=std::min(n-got,len-piece_at);
        if(p.zeros)std::fill(out+got,out+got+k,cf(0,0));
        else std::copy(p.s.begin()+(long long)piece_at,p.s.begin()+(long long)(piece_at+k),out+got);
        piece_at+=k;
        got+=k;
        if(piece_at>=len)
        {
            ready_at++;
            piece_at=0;
        }
    }
    if(got==0)err=src->error();
    return got;
}

std::vector<std::string> NumberingTestSource::take_notes(bool all)
{
    if(all)
    {
        for(std::string &l:report.due(0,true))notes.push_back(std::move(l));
        char buf[300];
        snprintf(buf,sizeof(buf),"the numbering test: %lld jumps not filled (%.1f ms), %lld filled (%.1f ms)",
                 num.renumbered_times,1000.0*(double)num.renumbered/sample_rate(),num.filled_times,1000.0*(double)num.filled/sample_rate());
        notes.push_back(buf);
    }
    std::vector<std::string> out;
    out.swap(notes);
    return out;
}

}
