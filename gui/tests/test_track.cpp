//gnss_gui_track_tests: the Map tab's track (ctest, offscreen): it keeps its
//limit, the oldest dropped first; its UTC strings back as they came; its
//statistics (medians, rms, the 95% circle) as a brute force over the fixes
//kept gives them, as fixes come and go and the limit changes; and its
//drawing: the runs off the screen and within a pixel passed over without
//changing the picture, the budget of points kept to (the newest drawn),
//the line as QPainter's one path drew it, and a paint at the deepest zoom
//of a day's fixes quick.

#include "look.h"
#include "receiversettings.h"
#include "track.h"
#include "trackdraw.h"

#include <QElapsedTimer>
#include <QGuiApplication>
#include <QImage>
#include <QPainter>
#include <QPainterPath>
#include <QSettings>
#include <QTemporaryDir>
#include <QtMath>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <set>
#include <vector>

static int failures=0;

#define CHECK(c) do{\
    if(!(c)){std::fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#c);++failures;}\
}while(0)

static const double lat0=-41.2880,lon0=174.7790;

//(a static receiver's fixes, a point a second: a first-order Gauss-Markov
//walk on each axis, tau 120 s, 1.2 m across and 2.5 m up, 5 cm of white
//noise; the benchmark's)
static std::vector<TrackPoint> synth(int n,unsigned seed=1,int mode=1)
{
    std::vector<TrackPoint> v;
    v.reserve(n);
    std::mt19937_64 rng(seed);
    std::normal_distribution<double> g(0,1);
    const double tau=120,a=std::exp(-1/tau),q=std::sqrt(1-a*a);
    const double mN=111320.0,mE=111320.0*std::cos(lat0*M_PI/180);
    double e=0,nn=0,u=0;
    for(int i=0;i<n;i++)
    {
        e=a*e+q*1.2*g(rng);
        nn=a*nn+q*1.2*g(rng);
        u=a*u+q*2.5*g(rng);
        TrackPoint t;
        t.t=1000+i;
        t.lat=lat0+(nn+0.05*g(rng))/mN;
        t.lon=lon0+(e+0.05*g(rng))/mE;
        t.h=30+u;
        t.h_msl=t.h-20;
        const int s=i%86400;
        t.utc=QString::asprintf("2026-12-07T%02d:%02d:%02d.%dZ",s/3600,(s/60)%60,s%60,i%10);
        t.mode=mode;
        v.push_back(t);
    }
    return v;
}

static void test_bound()
{
    Track tr(1000);
    const std::vector<TrackPoint> v=synth(2500);
    for(const TrackPoint &p:v)tr.add(p);
    CHECK(tr.size()==1000);
    CHECK(tr.limit()==1000);
    CHECK(tr.added()==2500);
    //(the oldest dropped first)
    CHECK(tr.at(0).t==v[1500].t);
    CHECK(tr.at(999).t==v[2499].t);
    CHECK(tr.back().lat==v[2499].lat);
    int k=0;
    for(const TrackPoint &p:tr)
    {
        if((p.t!=v[1500+k].t)||(p.lat!=v[1500+k].lat)||(p.lon!=v[1500+k].lon)||(p.h!=v[1500+k].h)||(p.h_msl!=v[1500+k].h_msl)||(p.mode!=v[1500+k].mode))
        {
            CHECK(!"a kept fix as it came");
            break;
        }
        k++;
    }
    CHECK(k==1000);
    //the runs' boxes, small and big: one after another over the fixes kept,
    //each round its fixes, a big run's small ones its fixes exactly
    CHECK(tr.chunks(0)>=1000/Track::chunk);
    CHECK(tr.chunks(1)>=1000/Track::big_chunk);
    for(int lv=0;lv<2;lv++)
    {
        int next=0;
        bool boxed=true,joined=true;
        for(int c=0;c<tr.chunks(lv);c++)
        {
            const Track::Chunk ch=tr.chunk_at(c,lv);
            joined=joined&&(ch.first==next)&&(ch.last>=ch.first)&&(tr.chunk_of(ch.first,lv)==c)&&(tr.chunk_of(ch.last,lv)==c);
            for(int i=ch.first;i<=ch.last;i++)
                boxed=boxed&&(tr.wx(i)>=ch.x0)&&(tr.wx(i)<=ch.x1)&&(tr.wy(i)>=ch.y0)&&(tr.wy(i)<=ch.y1);
            if(lv==1)
            {
                const Track::Chunk a=tr.chunk_at(tr.chunk_of(ch.first,0),0),b=tr.chunk_at(tr.chunk_of(ch.last,0),0);
                joined=joined&&(a.first==ch.first)&&(b.last==ch.last);
            }
            next=ch.last+1;
        }
        CHECK(joined);
        CHECK(next==1000);
        CHECK(boxed);
    }
    //(the drawing's walk back over them, across where the ring wraps: as they are)
    {
        int at=999;
        bool same=true;
        tr.each_back(0,999,[&](int i,double wx,double wy,int m)
        {
            same=same&&(i==at)&&(wx==tr.wx(i))&&(wy==tr.wy(i))&&(m==tr.mode(i));
            at--;
            return true;
        });
        CHECK(same&&(at==-1));
        int seen=0;
        tr.each_back(500,999,[&](int,double,double,int){return ++seen<10;});
        CHECK(seen==10);
    }
    //the limit lowered, by a little and by most: the newest kept
    tr.set_limit(900);
    CHECK(tr.size()==900);
    CHECK(tr.at(0).t==v[1600].t);
    tr.set_limit(100);
    CHECK(tr.size()==100);
    CHECK(tr.at(0).t==v[2400].t);
    for(int lv=0;lv<2;lv++)
    {
        CHECK(tr.chunk_at(0,lv).first==0);
        CHECK(tr.chunk_at(tr.chunks(lv)-1,lv).last==99);
    }
    tr.add(v[0]);
    CHECK(tr.size()==100);
    CHECK(tr.at(0).t==v[2401].t);
    //(a fix with no place isn't kept)
    TrackPoint bad=v[1];
    bad.lat=qQNaN();
    tr.add(bad);
    CHECK(tr.size()==100);
    tr.clear();
    CHECK(tr.isEmpty());
    CHECK((tr.chunks(0)==0)&&(tr.chunks(1)==0));
    CHECK(tr.count_of(Track::Own)==0);
    tr.add(v[5]);
    CHECK((tr.size()==1)&&(tr.chunks(0)==1)&&(tr.chunks(1)==1)&&(tr.chunk_at(0).first==0)&&(tr.chunk_at(0,1).last==0));
}

static void test_utc()
{
    Track tr(4);
    const QStringList u={"2026-11-28T00:43:06.2Z","","2016-12-31T23:59:60.5Z","2026-11-28T00:43:06Z","1999-02-28T23:59:59.9Z",
                         "2024-02-29T12:00:00.0Z","not a time","2026-13-01T00:00:00.0Z","0001-01-01T00:00:00.0Z"};
    int at=0;
    for(const QString &s:u)
    {
        TrackPoint p;
        p.t=at++;
        p.lat=-41;
        p.lon=174;
        p.utc=s;
        tr.add(p);
        //(as it came, while it's kept)
        for(int i=0;i<tr.size();i++)
        {
            const QString want=u[at-tr.size()+i];
            if(tr.utc(i)!=want)
            {
                std::fprintf(stderr,"FAIL utc: got '%s' want '%s'\n",qPrintable(tr.utc(i)),qPrintable(want));
                failures++;
            }
        }
    }
}

static void test_orderstat()
{
    std::mt19937 rng(7);
    std::uniform_int_distribution<int> val(0,300),op(0,2);
    OrderStat os;
    std::multiset<double> ms;
    bool ok=true;
    for(int i=0;i<60000;i++)
    {
        //(many the same, so blocks hold equal values across their ends)
        const double v=val(rng)*0.25;
        if((op(rng)>0)||ms.empty())
        {
            os.insert(v);
            ms.insert(v);
        }
        else
        {
            const bool there=ms.count(v)>0;
            ok=ok&&(os.erase(v)==there);
            if(there)ms.erase(ms.find(v));
        }
        if((i%997)==0)
        {
            ok=ok&&(os.size()==(int)ms.size());
            int k=0;
            for(double x:ms)
            {
                if((k%37)==0)ok=ok&&(os.kth(k)==x);
                k++;
            }
        }
    }
    CHECK(ok);
    CHECK(std::isnan(os.kth(-1))&&std::isnan(os.kth(os.size())));
    std::vector<double> b={5,1,3,3,9};
    os.build(b);
    CHECK((os.size()==5)&&(os.kth(0)==1)&&(os.kth(2)==3)&&(os.kth(4)==9));
}

//(the statistics of a kind, worked out from the fixes kept, as refresh_stats did)
static TrackSummary brute(const Track &tr,Track::Kind k,int r95_most)
{
    TrackSummary s;
    std::vector<double> la,lo,hh;
    std::vector<int> idx;
    for(int i=0;i<tr.size();i++)if(Track::of_kind(k,tr.mode(i)))
    {
        idx.push_back(i);
        la.push_back(tr.lat(i));
        lo.push_back(tr.lon(i));
        if(std::isfinite(tr.h_msl(i)))hh.push_back(tr.h_msl(i));
    }
    s.n=(int)idx.size();
    if(!s.n)return s;
    s.t_first=tr.t(idx.front());
    s.t_last=tr.t(idx.back());
    auto med=[](std::vector<double> v){std::nth_element(v.begin(),v.begin()+v.size()/2,v.end());return v[v.size()/2];};
    s.lat=med(la);
    s.lon=med(lo);
    s.h_msl=hh.empty()?qQNaN():med(hh);
    const double mN=111320.0,mE=111320.0*std::cos(qDegreesToRadians(s.lat));
    double se=0,sn=0,su=0;
    for(int i:idx)
    {
        const double de=(tr.lon(i)-s.lon)*mE,dn=(tr.lat(i)-s.lat)*mN;
        se+=de*de;
        sn+=dn*dn;
        if(std::isfinite(tr.h_msl(i)))su+=(tr.h_msl(i)-s.h_msl)*(tr.h_msl(i)-s.h_msl);
    }
    s.rms_e=std::sqrt(se/s.n);
    s.rms_n=std::sqrt(sn/s.n);
    s.rms_u=hh.empty()?qQNaN():std::sqrt(su/hh.size());
    const int step=(s.n>r95_most)?(s.n+r95_most-1)/r95_most:1;
    std::vector<double> d;
    for(int j=0;j<s.n;j+=step)
    {
        const int i=idx[j];
        d.push_back(std::hypot((tr.lon(i)-s.lon)*mE,(tr.lat(i)-s.lat)*mN));
    }
    std::sort(d.begin(),d.end());
    s.r95=d[qMin((int)d.size()-1,(int)(0.95*d.size()))];
    s.r95_of=(int)d.size();
    return s;
}

static bool close(double a,double b,double tol)
{
    if(std::isnan(a)||std::isnan(b))return std::isnan(a)&&std::isnan(b);
    return std::fabs(a-b)<=tol;
}

static bool same(const TrackSummary &a,const TrackSummary &b,const char *what)
{
    const bool ok=(a.n==b.n)&&(a.r95_of==b.r95_of)&&close(a.t_first,b.t_first,0)&&close(a.t_last,b.t_last,0)&&
                  close(a.lat,b.lat,0)&&close(a.lon,b.lon,0)&&close(a.h_msl,b.h_msl,0)&&
                  close(a.rms_e,b.rms_e,1e-7)&&close(a.rms_n,b.rms_n,1e-7)&&close(a.rms_u,b.rms_u,1e-7)&&
                  close(a.r95,b.r95,1e-9);
    if(!ok)std::fprintf(stderr,"FAIL statistics (%s): n %d/%d, median %.9f,%.9f,%.4f / %.9f,%.9f,%.4f, rms %.6f,%.6f,%.6f / %.6f,%.6f,%.6f, r95 %.6f/%.6f of %d/%d\n",what,
                        a.n,b.n,a.lat,a.lon,a.h_msl,b.lat,b.lon,b.h_msl,a.rms_e,a.rms_n,a.rms_u,b.rms_e,b.rms_n,b.rms_u,a.r95,b.r95,a.r95_of,b.r95_of);
    return ok;
}

static void test_statistics()
{
    //(a receiver on its own, then RTK code only, float, fixed, dropping out
    //now and then; some heights unknown; a few far off; the limit 3000, so
    //thousands are dropped as they come)
    std::mt19937 rng(11);
    std::uniform_real_distribution<double> u01(0,1);
    std::vector<TrackPoint> v=synth(20000,3);
    for(int i=0;i<(int)v.size();i++)
    {
        int m=1;
        if(i>=4000)m=2;
        if(i>=5000)m=5;
        if(i>=7000)m=4;
        if((i>=7000)&&(u01(rng)<0.05))m=5;
        if((i>=7000)&&(u01(rng)<0.02))m=1;
        if((i<4000)&&(u01(rng)<0.3))m=3;
        if((i>=16000)&&(i<17000))m=1;
        v[i].mode=m;
        if(u01(rng)<0.01)v[i].h_msl=qQNaN();
        if(u01(rng)<0.002)v[i].lat+=0.01;
    }
    Track tr(3000);
    int checked=0;
    bool ok=true;
    for(int i=0;i<(int)v.size();i++)
    {
        tr.add(v[i]);
        if(((i%613)==0)||(i==(int)v.size()-1))
        {
            for(int k=0;k<3;k++)
            {
                ok=ok&&same(tr.summary((Track::Kind)k),brute(tr,(Track::Kind)k,100000),"all");
                //(the circle from an evenly spaced part of them)
                ok=ok&&same(tr.summary((Track::Kind)k,500),brute(tr,(Track::Kind)k,500),"sampled");
                checked++;
            }
        }
        if(i==12000)
        {
            //the limit changed under it: lowered a little, by most, raised
            tr.set_limit(2900);
            for(int k=0;k<3;k++)ok=ok&&same(tr.summary((Track::Kind)k),brute(tr,(Track::Kind)k,100000),"lowered");
            tr.set_limit(1000);
            for(int k=0;k<3;k++)ok=ok&&same(tr.summary((Track::Kind)k),brute(tr,(Track::Kind)k,100000),"lowered most");
            tr.set_limit(3000);
        }
    }
    CHECK(ok);
    CHECK(checked>90);
    //(the kinds: an RTK fixed position is RTK's and RTK fixed, not the receiver's own)
    CHECK(Track::of_kind(Track::Own,1)&&Track::of_kind(Track::Own,3)&&!Track::of_kind(Track::Own,4));
    CHECK(Track::of_kind(Track::Rtk,2)&&Track::of_kind(Track::Rtk,4)&&Track::of_kind(Track::Rtk,5)&&!Track::of_kind(Track::Rtk,1));
    CHECK(Track::of_kind(Track::Fixed,4)&&!Track::of_kind(Track::Fixed,5));
    //a long run (the sums done again from the fixes now and then): still the brute force's
    Track lt(5000);
    const std::vector<TrackPoint> w=synth(60000,5);
    for(const TrackPoint &p:w)lt.add(p);
    CHECK(same(lt.summary(Track::Own),brute(lt,Track::Own,100000),"long"));
}

//the track put in another datum (mapdatum.h: the model loaded, the datum
//changed): each fix moved by a shift that changes a little with the place
//and the time, as a datum's does. Each fix where it was put, each as it was
//measured back, every run's box the box of its fixes, the statistics the
//brute force's, and fixes added afterwards boxed as before
static void test_reconvert()
{
    std::vector<TrackPoint> v=synth(7000,9);
    for(int i=0;i<(int)v.size();i++)v[i].mode=(i>=3000)?4:1;
    //(as the map does it: a frame each, the shift into the datum kept)
    auto put=[](TrackPoint &p,double k)
    {
        const double s_lat=k*(1.0e-5+(p.lat-lat0)*1e-3),s_lon=k*(-0.5e-5+p.t*1e-12),s_h=k*0.01;
        p.shift_lat=s_lat;
        p.shift_lon=s_lon;
        p.shift_h=s_h;
        p.lat+=s_lat;
        p.lon+=s_lon;
        p.h+=s_h;
        p.h_msl+=s_h;
    };
    Track tr(5000);
    for(TrackPoint p:v)
    {
        p.frame=1;
        put(p,1);
        tr.add(p);
    }
    //(its time from the UTC kept, no string made: synth's are the receiver's form)
    tr.reconvert([&](TrackPoint &p,double mjd){CHECK((p.frame==1)&&std::isfinite(mjd)&&(mjd>61380)&&(mjd<61383)&&p.utc.isEmpty());put(p,-2);});
    const int first=(int)v.size()-tr.size();
    double worst=0,worst_m=0;
    for(int i=0;i<tr.size();i++)
    {
        TrackPoint w=v[first+i];
        put(w,-2);
        worst=std::max({worst,std::fabs(tr.lat(i)-w.lat),std::fabs(tr.lon(i)-w.lon),std::fabs(tr.h(i)-w.h)/1e5});
        const TrackPoint m=tr.measured(i);
        worst_m=std::max({worst_m,std::fabs(m.lat-v[first+i].lat),std::fabs(m.lon-v[first+i].lon),std::fabs(m.h_msl-v[first+i].h_msl)/1e5});
    }
    std::printf("reconvert: each fix within %.2g degrees of where it was put, %.2g of as measured\n",worst,worst_m);
    CHECK((worst<1e-11)&&(worst_m<1e-11));
    //(more fixes after it, put the new way)
    for(int i=0;i<1500;i++)
    {
        TrackPoint p=synth(1,100+i)[0];
        p.t=20000+i;
        p.frame=1;
        put(p,-2);
        tr.add(p);
    }
    //each run's box: its fixes' (those kept)
    bool boxes=true;
    for(int lv=0;lv<2;lv++)for(int k=0;k<tr.chunks(lv);k++)
    {
        const Track::Chunk c=tr.chunk_at(k,lv);
        double x0=1e9,x1=-1e9,y0=1e9,y1=-1e9;
        for(int i=c.first;i<=c.last;i++)
        {
            x0=std::min(x0,tr.wx(i));
            x1=std::max(x1,tr.wx(i));
            y0=std::min(y0,tr.wy(i));
            y1=std::max(y1,tr.wy(i));
        }
        //(a run whose oldest have gone since may hold more: never less)
        boxes=boxes&&(c.x0<=x0)&&(c.x1>=x1)&&(c.y0<=y0)&&(c.y1>=y1);
        if(k>0)boxes=boxes&&(c.x0==x0)&&(c.x1==x1)&&(c.y0==y0)&&(c.y1==y1);
    }
    CHECK(boxes);
    for(int k=0;k<3;k++)CHECK(same(tr.summary((Track::Kind)k),brute(tr,(Track::Kind)k,100000),"reconverted"));
}

//(the track as the old code did it, the newest back: points a pixel and a
//half on from the last, the segments clipped as before; drawn with QPainter
//as one path of each colour)
static void qpainter_track(QImage &img,const Track &tr,const TrackView &v)
{
    QPainter p(&img);
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF clip(-30,-30,v.w+60,v.h+60);
    QPolygonF line;
    for(int i=tr.size()-1;i>=0;i--)
    {
        const QPointF q((tr.wx(i)-v.cx)*v.scale+v.w/2,(tr.wy(i)-v.cy)*v.scale+v.h/2);
        if(line.isEmpty()||((std::fabs(q.x()-line.back().x())+std::fabs(q.y()-line.back().y()))>=1.5))line<<q;
    }
    QPainterPath path;
    for(int i=1;i<line.size();i++)
    {
        QLineF s(line[i-1],line[i]);
        //(clipped: the clip as a box test is enough here, the line never far off)
        if(!clip.intersects(QRectF(s.p1(),s.p2()).normalized().adjusted(-1,-1,1,1)))continue;
        path.moveTo(s.p1());
        path.lineTo(s.p2());
    }
    p.setPen(QPen(QColor(255,255,255,200),5,Qt::SolidLine,Qt::RoundCap,Qt::RoundJoin));
    p.drawPath(path);
    p.setPen(QPen(look::mode_colour(1),2.5,Qt::SolidLine,Qt::RoundCap,Qt::RoundJoin));
    p.drawPath(path);
}

static TrackView view_at(int zoom,double w=800,double h=600)
{
    TrackView v;
    v.cx=Track::world_x(lon0);
    v.cy=Track::world_y(lat0);
    v.scale=std::pow(2.0,zoom);
    v.w=w;
    v.h=h;
    v.dots=false;
    return v;
}

static void diff(const QImage &a,const QImage &b,double &mean,double &big)
{
    double sum=0;
    int nbig=0;
    for(int y=0;y<a.height();y++)for(int x=0;x<a.width();x++)
    {
        const QRgb p=a.pixel(x,y),q=b.pixel(x,y);
        const int d=std::max({std::abs(qRed(p)-qRed(q)),std::abs(qGreen(p)-qGreen(q)),std::abs(qBlue(p)-qBlue(q))});
        sum+=d;
        nbig+=(d>64);
    }
    mean=sum/(a.width()*a.height());
    big=(double)nbig/(a.width()*a.height());
}

static void test_draw()
{
    const std::vector<TrackPoint> v=synth(6000,9);
    Track tr(10000);
    for(const TrackPoint &p:v)tr.add(p);
    const QColor bg(220,225,230);
    TrackPainter tp;
    //as QPainter's one path drew it, zoomed out (the runs within a pixel
    //passed over) and in
    for(int z:{15,18,20,22})
    {
        const TrackView w=view_at(z);
        QImage a(800,600,QImage::Format_RGB32),b(800,600,QImage::Format_RGB32);
        a.fill(bg);
        b.fill(bg);
        const TrackDrawn d=tp.draw(a,tr,w,1000000,&look::mode_colour);
        qpainter_track(b,tr,w);
        double mean,big;
        diff(a,b,mean,big);
        std::printf("  draw z%d: %d segments, %d fixes; against QPainter's path: mean %.3f a pixel, %.3f%% of them out by over 64\n",
                    z,d.segments,d.fixes,mean,100*big);
        CHECK(!d.cut&&(d.fixes==tr.size())&&(d.oldest==0));
        CHECK(mean<0.5);
        CHECK(big<0.004);
    }
    //off the screen: nothing drawn, nothing spent
    {
        TrackView w=view_at(18);
        w.cx+=1;
        QImage a(800,600,QImage::Format_RGB32);
        a.fill(bg);
        const TrackDrawn d=tp.draw(a,tr,w,1000,&look::mode_colour);
        bool blank=true;
        for(int y=0;y<a.height();y++)for(int x=0;x<a.width();x++)blank=blank&&(a.pixel(x,y)==bg.rgb());
        CHECK(blank);
        CHECK((d.segments==0)&&!d.cut&&(d.points==0));
    }
    //the budget: the newest drawn, up to it (a long segment counts more),
    //and from which fix said
    {
        const TrackView w=view_at(24);
        QImage a(800,600,QImage::Format_RGB32);
        a.fill(bg);
        const TrackDrawn d=tp.draw(a,tr,w,2000,&look::mode_colour);
        std::printf("  draw z24, a budget of 2000: %d points (%d segments), the newest %d fixes, cut %d\n",d.points,d.segments,d.fixes,(int)d.cut);
        CHECK(d.cut);
        CHECK((d.points>=2000)&&(d.points<2000+200));
        CHECK((d.fixes<tr.size())&&(d.oldest==tr.size()-d.fixes));
        //(the newest fix is drawn: its pixel is the line's colour)
        const int i=tr.size()-1;
        const int x=(int)((tr.wx(i)-w.cx)*w.scale+w.w/2),y=(int)((tr.wy(i)-w.cy)*w.scale+w.h/2);
        if((x>=0)&&(y>=0)&&(x<800)&&(y<600))CHECK(a.pixel(x,y)!=bg.rgb());
        //(as much again: more of it)
        QImage b(800,600,QImage::Format_RGB32);
        b.fill(bg);
        const TrackDrawn e=tp.draw(b,tr,w,4000,&look::mode_colour);
        CHECK(e.fixes>d.fixes);
    }
    //the dots, closer in: never overlapping (6 px apart at least), and counted
    {
        TrackView w=view_at(23);
        w.dots=true;
        QImage a(800,600,QImage::Format_RGB32);
        a.fill(bg);
        const TrackDrawn d=tp.draw(a,tr,w,1000000,&look::mode_colour);
        CHECK((d.dots>100)&&(d.dots<=d.fixes));
        CHECK(d.points>=d.dots+d.segments);
        //(the fixes a pixel or two apart, in a blob about 60 across: no more
        //dots than 6 pixels apart fit in it)
        w=view_at(20);
        w.dots=true;
        const TrackDrawn e=tp.draw(a,tr,w,1000000,&look::mode_colour);
        std::printf("  dots at z20: %d of %d fixes\n",e.dots,e.fixes);
        CHECK((e.dots>=10)&&(e.dots<300));
        w=view_at(16);
        w.dots=true;
        const TrackDrawn f=tp.draw(a,tr,w,1000000,&look::mode_colour);
        //(zoomed out the fixes are a few pixels: a dot or two)
        CHECK((f.dots>=1)&&(f.dots<10));
    }
    //a mode's change: its own colour (RTK fixed's green after the fix's red)
    {
        Track t2(1000);
        std::vector<TrackPoint> m=synth(400,2);
        for(int i=200;i<400;i++)m[i].mode=4;
        for(const TrackPoint &p:m)t2.add(p);
        const TrackView w=view_at(21);
        QImage a(800,600,QImage::Format_RGB32);
        a.fill(bg);
        tp.draw(a,t2,w,1000000,&look::mode_colour);
        int red=0,green=0;
        const QRgb r=look::mode_colour(1).rgb(),g=look::mode_colour(4).rgb();
        for(int y=0;y<a.height();y++)for(int x=0;x<a.width();x++)
        {
            red+=(a.pixel(x,y)==r);
            green+=(a.pixel(x,y)==g);
        }
        CHECK((red>50)&&(green>50));
    }
}

static void test_draw_time()
{
    //a day's fixes at the deepest zooms: the budget keeps the paint quick
    //(the old code took over a minute at 26 with these; the bound here is
    //loose, for a busy machine)
    const std::vector<TrackPoint> v=synth(86400,1);
    Track tr(86400);
    for(const TrackPoint &p:v)tr.add(p);
    std::printf("  86,400 fixes kept: %.1f MB, %.0f bytes a fix\n",tr.memory()/1048576.0,(double)tr.memory()/tr.size());
    CHECK(tr.memory()<(size_t)tr.size()*200);
    TrackPainter tp;
    QImage a(1600,1000,QImage::Format_RGB32);
    for(int z:{14,20,26,28})
    {
        TrackView w=view_at(z,1600,1000);
        w.dots=(z>=16);
        a.fill(QColor(220,225,230));
        QElapsedTimer t;
        t.start();
        const TrackDrawn d=tp.draw(a,tr,w,20000,&look::mode_colour);
        const double ms=t.nsecsElapsed()/1e6;
        std::printf("  draw 86,400 fixes at z%d: %.1f ms, %d points, the newest %d fixes%s\n",z,ms,d.points,d.fixes,d.cut?" (cut)":"");
        CHECK(ms<3000);
    }
}

static void test_settings()
{
    //(the Map page's two, kept in a test folder's INI file: their defaults,
    //back as saved, and kept within their ranges)
    QTemporaryDir dir;
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,dir.path());
    QCoreApplication::setOrganizationName("gnss_receiver_tests");
    QCoreApplication::setApplicationName("gnss_gui_track_tests");
    MapSettings m=MapSettings::load();
    CHECK((m.track_points==86400)&&(m.drawn_points==20000));
    m.track_points=5000;
    m.drawn_points=3000;
    m.save();
    const MapSettings b=MapSettings::load();
    CHECK((b.track_points==5000)&&(b.drawn_points==3000));
    QSettings().setValue("map/track_points",5);
    QSettings().setValue("map/drawn_points",999999999);
    const MapSettings c=MapSettings::load();
    CHECK((c.track_points==MapSettings::track_min)&&(c.drawn_points==MapSettings::drawn_max));
    //(the default datum: Automatic at first (9 Dec: NZGD2000 until then),
    //each of the views kept and Automatic too, one it doesn't know the
    //default)
    CHECK(m.datum=="auto");
    //(the datum framework's views: New Zealand's six first, as they were)
    CHECK(MapSettings::datums().mid(0,6)==QStringList({"nzgd2000","nztm2000","itrf2020-own","itrf2020-today","wgs84","itrf2014-today"}));
    CHECK((MapSettings::datums().size()==23)&&MapSettings::datums().contains("utm")&&MapSettings::datums().contains("plate-aust"));
    for(const QString &d:MapSettings::datums())
    {
        m.datum=d;
        m.save();
        CHECK(MapSettings::load().datum==d);
    }
    m.datum="auto";
    m.save();
    CHECK(MapSettings::load().datum=="auto");
    QSettings().setValue("map/datum","wgs72");
    CHECK(MapSettings::load().datum=="auto");
    m.datum="nzgd1949";
    m.save();
    CHECK(MapSettings::load().datum=="auto");
}

int main(int argc,char *argv[])
{
    if(qEnvironmentVariableIsEmpty("QT_QPA_PLATFORM"))qputenv("QT_QPA_PLATFORM","offscreen");
    QGuiApplication app(argc,argv);
    test_settings();
    test_bound();
    test_utc();
    test_orderstat();
    test_statistics();
    test_reconvert();
    test_draw();
    test_draw_time();
    if(failures)
    {
        std::fprintf(stderr,"gnss_gui_track_tests: %d check(s) FAILED\n",failures);
        return 1;
    }
    std::printf("gnss_gui_track_tests: all checks passed\n");
    return 0;
}
