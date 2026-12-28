#include "track.h"

#include <QtMath>
#include <algorithm>
#include <cmath>
#include <cstdio>

//------------------------------------------------------------------ OrderStat

int OrderStat::first_ge(double v) const
{
    int lo=0,hi=(int)blocks.size();
    while(lo<hi)
    {
        const int m=(lo+hi)/2;
        if(blocks[m].back()<v)lo=m+1;
        else hi=m;
    }
    return lo;
}

void OrderStat::insert(double v)
{
    if(blocks.empty())
    {
        blocks.push_back({v});
        n=1;
        return;
    }
    int b=first_ge(v);
    if(b==(int)blocks.size())b--;
    std::vector<double> &bl=blocks[b];
    bl.insert(std::upper_bound(bl.begin(),bl.end(),v),v);
    n++;
    if((int)bl.size()>=2*B)
    {
        std::vector<double> hi(bl.begin()+B,bl.end());
        bl.resize(B);
        blocks.insert(blocks.begin()+b+1,std::move(hi));
    }
}

bool OrderStat::erase(double v)
{
    const int b=first_ge(v);
    if(b>=(int)blocks.size())return false;
    std::vector<double> &bl=blocks[b];
    const auto it=std::lower_bound(bl.begin(),bl.end(),v);
    if((it==bl.end())||(*it!=v))return false;
    bl.erase(it);
    n--;
    if(bl.empty())
    {
        blocks.erase(blocks.begin()+b);
        return true;
    }
    //(a block that's got small joins a neighbour, split again if that's too big)
    if(((int)bl.size()<B/4)&&(blocks.size()>1))
    {
        const int a=(b+1<(int)blocks.size())?b:b-1;
        blocks[a].insert(blocks[a].end(),blocks[a+1].begin(),blocks[a+1].end());
        blocks.erase(blocks.begin()+a+1);
        if((int)blocks[a].size()>=2*B)
        {
            std::vector<double> hi(blocks[a].begin()+B,blocks[a].end());
            blocks[a].resize(B);
            blocks.insert(blocks.begin()+a+1,std::move(hi));
        }
    }
    return true;
}

double OrderStat::kth(int k) const
{
    if((k<0)||(k>=n))return qQNaN();
    for(const std::vector<double> &bl:blocks)
    {
        if(k<(int)bl.size())return bl[k];
        k-=(int)bl.size();
    }
    return qQNaN();
}

size_t OrderStat::memory() const
{
    size_t m=blocks.capacity()*sizeof(std::vector<double>);
    for(const std::vector<double> &b:blocks)m+=b.capacity()*sizeof(double);
    return m;
}

void OrderStat::build(std::vector<double> v)
{
    std::sort(v.begin(),v.end());
    blocks.clear();
    n=(int)v.size();
    for(size_t i=0;i<v.size();i+=B)blocks.emplace_back(v.begin()+i,v.begin()+std::min(v.size(),i+(size_t)B));
}

//------------------------------------------------------------------ UTC
//(the receiver's UTC, yyyy-MM-ddTHH:mm:ss.dZ, kept as tenths of a second:
//8 bytes, not a string of its own a fix. Any other form is kept as it came)

static qint64 floor_div(qint64 a,qint64 b)
{
    qint64 q=a/b;
    if(((a%b)!=0)&&((a<0)!=(b<0)))q--;
    return q;
}

//(Howard Hinnant's days from and to the civil calendar)
static qint64 days_from_civil(qint64 y,int m,int d)
{
    y-=(m<=2);
    const qint64 era=floor_div(y,400);
    const qint64 yoe=y-era*400;
    const qint64 doy=(153*(m+((m>2)?-3:9))+2)/5+d-1;
    const qint64 doe=yoe*365+yoe/4-yoe/100+doy;
    return era*146097+doe-719468;
}

static void civil_from_days(qint64 z,qint64 &y,int &m,int &d)
{
    z+=719468;
    const qint64 era=floor_div(z,146097);
    const qint64 doe=z-era*146097;
    const qint64 yoe=(doe-doe/1460+doe/36524-doe/146096)/365;
    const qint64 doy=doe-(365*yoe+yoe/4-yoe/100);
    const qint64 mp=(5*doy+2)/153;
    d=(int)(doy-(153*mp+2)/5+1);
    m=(int)((mp<10)?mp+3:mp-9);
    y=yoe+era*400+((m<=2)?1:0);
}

static bool utc_parse(const QString &s,qint64 &tenths)
{
    if(s.size()!=22)return false;
    const QChar *c=s.constData();
    for(int i:{0,1,2,3,5,6,8,9,11,12,14,15,17,18,20})if((c[i]<QLatin1Char('0'))||(c[i]>QLatin1Char('9')))return false;
    if((c[4]!=QLatin1Char('-'))||(c[7]!=QLatin1Char('-'))||(c[10]!=QLatin1Char('T'))||(c[13]!=QLatin1Char(':'))||
       (c[16]!=QLatin1Char(':'))||(c[19]!=QLatin1Char('.'))||(c[21]!=QLatin1Char('Z')))return false;
    auto num=[&](int i,int n){int v=0;for(int k=0;k<n;k++)v=v*10+(c[i+k].unicode()-'0');return v;};
    const int y=num(0,4),mo=num(5,2),d=num(8,2),hh=num(11,2),mi=num(14,2),ss=num(17,2),f=num(20,1);
    if((mo<1)||(mo>12)||(d<1)||(d>31)||(hh>23)||(mi>59)||(ss>59))return false;
    tenths=((days_from_civil(y,mo,d)*86400+hh*3600+mi*60+ss)*10+f);
    return true;
}

static QString utc_format(qint64 tenths)
{
    const qint64 secs=floor_div(tenths,10);
    const int f=(int)(tenths-secs*10);
    const qint64 days=floor_div(secs,86400);
    const int sod=(int)(secs-days*86400);
    qint64 y;
    int m,d;
    civil_from_days(days,y,m,d);
    char b[48];
    std::snprintf(b,sizeof b,"%04lld-%02d-%02dT%02d:%02d:%02d.%dZ",(long long)y,m,d,sod/3600,(sod/60)%60,sod%60,f);
    return QString::fromLatin1(b);
}

//------------------------------------------------------------------ Track

Track::Track(int limit):lim(qBound(1,limit,max_limit))
{
}

double Track::world_x(double lon)
{
    return (lon+180.0)/360.0*256.0;
}

double Track::world_y(double lat)
{
    const double s=std::sin(qDegreesToRadians(qBound(-85.05,lat,85.05)));
    return (0.5-std::log((1+s)/(1-s))/(4*M_PI))*256.0;
}

bool Track::of_kind(Kind k,int mode)
{
    const bool rtk=(mode==2)||(mode==4)||(mode==5);
    switch(k)
    {
    case Own:return !rtk;
    case Rtk:return rtk;
    case Fixed:return mode==4;
    }
    return false;
}

void Track::Acc::clear()
{
    n=nh=0;
    lat.clear();
    lon.clear();
    h.clear();
    o_lat=o_lon=o_h=0;
    s_lat=s_lat2=s_lon=s_lon2=s_h=s_h2=0;
    ops=0;
    seqs.clear();
    front=0;
}

void Track::repack(size_t capacity)
{
    std::vector<Item> nb(std::max(capacity,count));
    for(size_t i=0;i<count;i++)nb[i]=item((int)i);
    buf.swap(nb);
    head=0;
}

void Track::add(const TrackPoint &p)
{
    if(!std::isfinite(p.lat)||!std::isfinite(p.lon))return;
    if(count>=(size_t)lim)drop_oldest();
    if(count==buf.size())repack(std::min((size_t)lim,std::max<size_t>(1024,buf.size()*2)));
    Item it;
    it.t=p.t;
    it.lat=p.lat;
    it.lon=p.lon;
    it.h=p.h;
    it.h_msl=p.h_msl;
    it.mode=(qint8)p.mode;
    it.frame=(qint8)p.frame;
    it.s_lat=(float)p.shift_lat;
    it.s_lon=(float)p.shift_lon;
    it.s_h=(float)p.shift_h;
    it.wx=world_x(p.lon);
    it.wy=world_y(p.lat);
    const quint64 seq=next_seq++;
    if(p.utc.isEmpty())it.utc_kind=0;
    else if(utc_parse(p.utc,it.utc_tenths)&&(utc_format(it.utc_tenths)==p.utc))it.utc_kind=1;
    else
    {
        it.utc_kind=2;
        odd_utc.insert(seq,p.utc);
    }
    size_t k=head+count;
    if(k>=buf.size())k-=buf.size();
    buf[k]=it;
    count++;
    //its runs' boxes
    for(int lv=0;lv<2;lv++)
    {
        if(((seq%level_size[lv])==0)||(chunks(lv)==0))cbuf[lv].push_back({it.wx,it.wx,it.wy,it.wy,it.mode,false});
        else
        {
            ChunkRec &c=cbuf[lv].back();
            c.x0=std::min(c.x0,it.wx);
            c.x1=std::max(c.x1,it.wx);
            c.y0=std::min(c.y0,it.wy);
            c.y1=std::max(c.y1,it.wy);
            c.mixed=c.mixed||(it.mode!=c.mode);
        }
    }
    for(int g=0;g<3;g++)if(of_kind((Kind)g,it.mode))acc_add((Kind)g,it,seq);
}

void Track::drop_oldest()
{
    if(count==0)return;
    const Item &it=item(0);
    const quint64 seq=next_seq-count;
    for(int g=0;g<3;g++)if(of_kind((Kind)g,it.mode))acc_remove((Kind)g,it);
    if(it.utc_kind==2)odd_utc.remove(seq);
    head++;
    if(head==buf.size())head=0;
    count--;
    for(int lv=0;lv<2;lv++)
    {
        if(count==0)
        {
            cbuf[lv].clear();
            cfront[lv]=0;
            continue;
        }
        //(a run's box goes with the run's last fix)
        if(((seq+1)%level_size[lv])==0)
        {
            cfront[lv]++;
            if((cfront[lv]>64)&&(2*cfront[lv]>cbuf[lv].size()))
            {
                cbuf[lv].erase(cbuf[lv].begin(),cbuf[lv].begin()+cfront[lv]);
                cfront[lv]=0;
            }
        }
    }
}

void Track::clear()
{
    std::vector<Item>().swap(buf);
    head=count=0;
    next_seq=0;
    odd_utc.clear();
    for(int lv=0;lv<2;lv++)
    {
        cbuf[lv].clear();
        cfront[lv]=0;
    }
    for(Acc &a:acc)a.clear();
}

void Track::set_limit(int n)
{
    lim=qBound(1,n,max_limit);
    if(count>(size_t)lim)
    {
        const size_t drop=count-(size_t)lim;
        if(drop*2<count)
        {
            for(size_t i=0;i<drop;i++)drop_oldest();
        }
        else
        {
            //(most of them: dropped at once, the statistics made again from the rest)
            const quint64 first=next_seq-count;
            for(size_t i=0;i<drop;i++)
            {
                const Item &it=item((int)i);
                if(it.utc_kind==2)odd_utc.remove(first+i);
            }
            head+=drop;
            if(head>=buf.size())head-=buf.size();
            count-=drop;
            const quint64 nfirst=first+drop;
            for(int lv=0;lv<2;lv++)
            {
                const size_t gone=(size_t)(nfirst/level_size[lv]-first/level_size[lv]);
                cfront[lv]+=std::min(gone,cbuf[lv].size()-cfront[lv]);
            }
            rebuild_stats();
        }
    }
    //(the room for more than it keeps given back)
    if(buf.size()>(size_t)lim)repack(count);
}

size_t Track::memory() const
{
    size_t m=buf.capacity()*sizeof(Item)+odd_utc.size()*64;
    for(int lv=0;lv<2;lv++)m+=cbuf[lv].capacity()*sizeof(ChunkRec);
    for(const Acc &a:acc)m+=a.lat.memory()+a.lon.memory()+a.h.memory()+a.seqs.capacity()*sizeof(quint64);
    return m;
}

int Track::chunk_of(int i,int level) const
{
    const quint64 first=next_seq-count,sz=level_size[level];
    return (int)((first+(quint64)i)/sz-first/sz);
}

Track::Chunk Track::chunk_at(int k,int level) const
{
    const quint64 first=next_seq-count,sz=level_size[level];
    const quint64 id=first/sz+(quint64)k;
    const ChunkRec &r=cbuf[level][cfront[level]+k];
    Chunk c;
    c.first=(int)(std::max<quint64>(id*sz,first)-first);
    c.last=(int)(std::min<quint64>((id+1)*sz,next_seq)-1-first);
    c.x0=r.x0;
    c.x1=r.x1;
    c.y0=r.y0;
    c.y1=r.y1;
    c.mixed=r.mixed;
    return c;
}

QString Track::utc(int i) const
{
    const Item &it=item(i);
    if(it.utc_kind==1)return utc_format(it.utc_tenths);
    if(it.utc_kind==2)return odd_utc.value(next_seq-count+(quint64)i);
    return QString();
}

TrackPoint Track::at(int i) const
{
    const Item &it=item(i);
    TrackPoint p;
    p.t=it.t;
    p.lat=it.lat;
    p.lon=it.lon;
    p.h=it.h;
    p.h_msl=it.h_msl;
    p.utc=utc(i);
    p.mode=it.mode;
    p.frame=it.frame;
    p.shift_lat=it.s_lat;
    p.shift_lon=it.s_lon;
    p.shift_h=it.s_h;
    return p;
}

TrackPoint Track::measured(int i) const
{
    TrackPoint p=at(i);
    p.lat-=p.shift_lat;
    p.lon-=p.shift_lon;
    p.h-=p.shift_h;
    p.h_msl-=p.shift_h;
    p.shift_lat=p.shift_lon=p.shift_h=0;
    return p;
}

void Track::reconvert(const std::function<void(TrackPoint &,double)> &f)
{
    const quint64 first=next_seq-count;
    for(size_t i=0;i<count;i++)
    {
        size_t k=head+i;
        if(k>=buf.size())k-=buf.size();
        Item &it=buf[k];
        //(as it was measured; its time straight from the tenths kept, no
        //string made and read again for each of a million)
        TrackPoint p;
        p.t=it.t;
        p.lat=it.lat-it.s_lat;
        p.lon=it.lon-it.s_lon;
        p.h=it.h-it.s_h;
        p.h_msl=it.h_msl-it.s_h;
        p.mode=it.mode;
        p.frame=it.frame;
        double mjd=qQNaN();
        if(it.utc_kind==1)mjd=40587.0+(double)it.utc_tenths/864000.0;
        else if(it.utc_kind==2)p.utc=odd_utc.value(first+(quint64)i);
        f(p,mjd);
        it.lat=p.lat;
        it.lon=p.lon;
        it.h=p.h;
        it.h_msl=p.h_msl;
        it.s_lat=(float)p.shift_lat;
        it.s_lon=(float)p.shift_lon;
        it.s_h=(float)p.shift_h;
        it.wx=world_x(p.lon);
        it.wy=world_y(p.lat);
    }
    rebuild_boxes();
    rebuild_stats();
}

void Track::rebuild_boxes()
{
    //(the runs kept, from the oldest's: a run whose oldest fixes have gone
    //gets the box of those left)
    const quint64 first=next_seq-count;
    for(int lv=0;lv<2;lv++)
    {
        const quint64 sz=level_size[lv];
        for(int k=0;k<chunks(lv);k++)
        {
            const quint64 id=first/sz+(quint64)k;
            const quint64 a=std::max<quint64>(id*sz,first),b=std::min<quint64>((id+1)*sz,next_seq);
            ChunkRec &c=cbuf[lv][cfront[lv]+k];
            for(quint64 s=a;s<b;s++)
            {
                const Item &it=item_seq(s);
                if(s==a)c={it.wx,it.wx,it.wy,it.wy,it.mode,false};
                else
                {
                    c.x0=std::min(c.x0,it.wx);
                    c.x1=std::max(c.x1,it.wx);
                    c.y0=std::min(c.y0,it.wy);
                    c.y1=std::max(c.y1,it.wy);
                    c.mixed=c.mixed||(it.mode!=c.mode);
                }
            }
        }
    }
}

//------------------------------------------------------------------ statistics

void Track::acc_add(Kind k,const Item &it,quint64 seq)
{
    Acc &a=acc[k];
    const bool hf=std::isfinite(it.h_msl);
    if(a.n==0)
    {
        a.o_lat=it.lat;
        a.o_lon=it.lon;
        a.o_h=hf?it.h_msl:0;
    }
    a.lat.insert(it.lat);
    a.lon.insert(it.lon);
    const double dl=it.lat-a.o_lat,dn=it.lon-a.o_lon;
    a.s_lat+=dl;
    a.s_lat2+=dl*dl;
    a.s_lon+=dn;
    a.s_lon2+=dn*dn;
    if(hf)
    {
        a.h.insert(it.h_msl);
        const double dh=it.h_msl-a.o_h;
        a.s_h+=dh;
        a.s_h2+=dh*dh;
        a.nh++;
    }
    a.n++;
    a.seqs.push_back(seq);
    if(++a.ops>(quint64)std::max(4096,2*a.n))rebase(k);
}

void Track::acc_remove(Kind k,const Item &it)
{
    Acc &a=acc[k];
    if(a.n<=1)
    {
        a.clear();
        return;
    }
    a.lat.erase(it.lat);
    a.lon.erase(it.lon);
    const double dl=it.lat-a.o_lat,dn=it.lon-a.o_lon;
    a.s_lat-=dl;
    a.s_lat2-=dl*dl;
    a.s_lon-=dn;
    a.s_lon2-=dn*dn;
    if(std::isfinite(it.h_msl))
    {
        a.h.erase(it.h_msl);
        const double dh=it.h_msl-a.o_h;
        a.s_h-=dh;
        a.s_h2-=dh*dh;
        a.nh--;
    }
    a.n--;
    //(it's the kind's oldest: the track drops its oldest first)
    a.front++;
    if((a.front>1024)&&(2*a.front>a.seqs.size()))
    {
        a.seqs.erase(a.seqs.begin(),a.seqs.begin()+a.front);
        a.front=0;
    }
    if(++a.ops>(quint64)std::max(4096,2*a.n))rebase(k);
}

void Track::rebase(Kind k)
{
    //(the sums done again from the fixes, about the median now: what adding
    //and taking away would otherwise let build up in their last digits)
    Acc &a=acc[k];
    a.ops=0;
    if(a.n==0)return;
    a.o_lat=a.lat.kth(a.n/2);
    a.o_lon=a.lon.kth(a.n/2);
    a.o_h=(a.nh>0)?a.h.kth(a.nh/2):0;
    a.s_lat=a.s_lat2=a.s_lon=a.s_lon2=a.s_h=a.s_h2=0;
    for(size_t j=a.front;j<a.seqs.size();j++)
    {
        const Item &it=item_seq(a.seqs[j]);
        const double dl=it.lat-a.o_lat,dn=it.lon-a.o_lon;
        a.s_lat+=dl;
        a.s_lat2+=dl*dl;
        a.s_lon+=dn;
        a.s_lon2+=dn*dn;
        if(std::isfinite(it.h_msl))
        {
            const double dh=it.h_msl-a.o_h;
            a.s_h+=dh;
            a.s_h2+=dh*dh;
        }
    }
}

void Track::rebuild_stats()
{
    const quint64 first=next_seq-count;
    for(int g=0;g<3;g++)
    {
        Acc &a=acc[g];
        a.clear();
        std::vector<double> la,lo,hh;
        for(size_t i=0;i<count;i++)
        {
            const Item &it=item((int)i);
            if(!of_kind((Kind)g,it.mode))continue;
            a.seqs.push_back(first+i);
            la.push_back(it.lat);
            lo.push_back(it.lon);
            if(std::isfinite(it.h_msl))hh.push_back(it.h_msl);
        }
        a.n=(int)la.size();
        a.nh=(int)hh.size();
        a.lat.build(std::move(la));
        a.lon.build(std::move(lo));
        a.h.build(std::move(hh));
        rebase((Kind)g);
    }
}

TrackSummary Track::summary(Kind k,int r95_most) const
{
    TrackSummary s;
    const Acc &a=acc[k];
    s.n=a.n;
    if(a.n==0)return s;
    s.t_first=item_seq(a.seqs[a.front]).t;
    s.t_last=item_seq(a.seqs.back()).t;
    //(the median as before: the middle one, the upper of the two middle ones)
    s.lat=a.lat.kth(a.n/2);
    s.lon=a.lon.kth(a.n/2);
    s.h_msl=(a.nh>0)?a.h.kth(a.nh/2):qQNaN();
    const double mN=111320.0,mE=111320.0*std::cos(qDegreesToRadians(s.lat));
    //(the mean square about the median, from the sums about their origin)
    auto rms=[](double s1,double s2,int n,double d)
    {
        const double v=s2/n-2*d*s1/n+d*d;
        return std::sqrt(std::max(0.0,v));
    };
    s.rms_n=mN*rms(a.s_lat,a.s_lat2,a.n,s.lat-a.o_lat);
    s.rms_e=mE*rms(a.s_lon,a.s_lon2,a.n,s.lon-a.o_lon);
    s.rms_u=(a.nh>0)?rms(a.s_h,a.s_h2,a.nh,s.h_msl-a.o_h):qQNaN();
    //the circle 95% of them are in: all of them, or past r95_most an evenly
    //spaced r95_most of them
    const int step=(a.n>r95_most)?(a.n+r95_most-1)/r95_most:1;
    scratch.clear();
    scratch.reserve(a.n/step+1);
    for(int j=0;j<a.n;j+=step)
    {
        const Item &it=item_seq(a.seqs[a.front+j]);
        const double de=(it.lon-s.lon)*mE,dn=(it.lat-s.lat)*mN;
        scratch.push_back(de*de+dn*dn);
    }
    const int c=(int)scratch.size();
    const int at=qMin(c-1,(int)(0.95*c));
    std::nth_element(scratch.begin(),scratch.begin()+at,scratch.end());
    s.r95=std::sqrt(scratch[at]);
    s.r95_of=c;
    return s;
}
