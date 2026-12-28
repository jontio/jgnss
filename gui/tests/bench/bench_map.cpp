//The Map tab's costs, before (main 8c722e9, built with OLD_TRACK against its
//gui/src) and after (this tree's), offscreen, with synthetic tracks: a
//static receiver's fixes, a point a second (each axis a first-order
//Gauss-Markov walk, tau 120 s, 1.2 m across, 2.5 m up, plus 5 cm of white
//noise), around -41.2880, 174.7790. Times are wall and the thread's CPU
//(the median of the repeats); no tiles (nothing goes out).
//
//  bench_map paint N...         a paint of the map with N fixes, at zooms 14-26
//                               (28 too after), from scratch as a new fix makes it
//  bench_map circles N...       the same with the median's 95% circle (2.5 m)
//                               and the latest fix's (1.5 m drms) drawn
//  bench_map fix N [--zoom Z]   N fixes through MapTab::update_position: the
//                               time a fix (the statistics every 5th) at sizes
//                               along the way, the repaint then (at zoom Z, else
//                               the settings' last), the memory
//  --budget N (after): the points drawn (after only; its default otherwise)
//  --zooms 14,17,...: these zooms only (a paint over a minute skips the closer ones anyway)
//  --model FILE (after): LINZ's deformation model, so each fix (WGS84) is put
//               in NZGD2000 as it comes (P3 stage 3); without it none is
//  --reconvert (after, with fix): then the whole track put in ITRF2020 as at
//               today and back, timed (the Settings, Map datum changed)

#include "maptab.h"
#include "snapshot.h"
#ifndef OLD_TRACK
#include "mapdatum.h"
#include "receiversettings.h"
#endif

#include <QApplication>
#include <QDateTime>
#include <QElapsedTimer>
#include <QFile>
#include <QNetworkProxy>
#include <QPixmap>
#include <QSettings>
#include <QTimeZone>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <random>
#include <vector>

static const double lat0=-41.2880,lon0=174.7790;

static std::vector<TrackPoint> synth(int n,unsigned seed=1)
{
    std::vector<TrackPoint> v;
    v.reserve(n);
    std::mt19937_64 rng(seed);
    std::normal_distribution<double> g(0,1);
    const double tau=120,a=std::exp(-1/tau),q=std::sqrt(1-a*a);
    const double mN=111320.0,mE=111320.0*std::cos(lat0*M_PI/180);
    double e=0,nn=0,u=0;
    const QDateTime t0(QDate(2026,12,7),QTime(0,0),QTimeZone::utc());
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
        t.utc=t0.addSecs(i).toString("yyyy-MM-ddTHH:mm:ss")+".0Z";
        t.mode=1;
        v.push_back(t);
    }
    return v;
}

static Snapshot snap_of(const TrackPoint &p)
{
    Snapshot s;
    s.t=p.t;
    s.utc=p.utc;
    s.fix.ok=true;
    s.fix.lat=p.lat;
    s.fix.lon=p.lon;
    s.fix.height=p.h;
    s.fix.height_msl=p.h_msl;
    s.fix.vel[0]=0.01;
    s.fix.vel[1]=0.02;
    s.fix.vel[2]=0;
    s.fix.sigma[0]=0.8;
    s.fix.sigma[1]=0.9;
    s.fix.sigma[2]=1.6;
    return s;
}

static double cpu_ms()
{
    timespec t;
    clock_gettime(CLOCK_THREAD_CPUTIME_ID,&t);
    return t.tv_sec*1e3+t.tv_nsec/1e6;
}

static double median(std::vector<double> v)
{
    if(v.empty())return qQNaN();
    std::sort(v.begin(),v.end());
    return v[v.size()/2];
}

static long rss_kb()
{
    QFile f("/proc/self/status");
    if(!f.open(QIODevice::ReadOnly))return -1;
    for(const QByteArray &l:f.readAll().split('\n'))if(l.startsWith("VmRSS:"))return l.mid(6).trimmed().split(' ').value(0).toLong();
    return -1;
}

struct Took
{
    double wall=0,cpu=0;
};

//(a paint of the whole map, its cache made again as a new fix makes it:
//one repeat if it's slow)
static Took paint(MapView *v,int reps)
{
    QPixmap pm(v->size());
    std::vector<double> w,c;
    for(int r=0;r<reps;r++)
    {
        v->refresh();
        QElapsedTimer et;
        et.start();
        const double c0=cpu_ms();
        v->render(&pm);
        c.push_back(cpu_ms()-c0);
        w.push_back(et.nsecsElapsed()/1e6);
        if((r==0)&&(w[0]>2000))break;
    }
    return {median(w),median(c)};
}

#ifdef OLD_TRACK
typedef QVector<TrackPoint> Kept;
static void fill(Kept &k,const std::vector<TrackPoint> &v){k=QVector<TrackPoint>(v.begin(),v.end());}
static const char *which="before";
#else
typedef Track Kept;
static void fill(Kept &k,const std::vector<TrackPoint> &v){k.set_limit((int)v.size());for(const TrackPoint &p:v)k.add(p);}
static const char *which="after";
#endif

int main(int argc,char **argv)
{
    QApplication app(argc,argv);
    QApplication::setApplicationName("jgnss_bench");
    QApplication::setOrganizationName("gnss_receiver");
    //(no tiles: they aren't the track's cost, and nothing goes out)
    QNetworkProxy::setApplicationProxy(QNetworkProxy(QNetworkProxy::HttpProxy,"127.0.0.1",9));
    QStringList a=app.arguments();
    int budget=-1;
    const int bi=a.indexOf("--budget");
    if((bi>0)&&(bi+1<a.size()))
    {
        budget=a[bi+1].toInt();
        a.remove(bi,2);
    }
#ifndef OLD_TRACK
    //(LINZ's model: each fix put in NZGD2000 as it comes)
    const int mi=a.indexOf("--model");
    if((mi>0)&&(mi+1<a.size()))
    {
        QString err;
        if(!MapDatum::shared()->use_model(a[mi+1],err))std::fprintf(stderr,"the model: %s\n",qPrintable(err));
        else std::fprintf(stderr,"the model: %s, version %s\n",qPrintable(a[mi+1]),qPrintable(MapDatum::shared()->model_version()));
        a.remove(mi,2);
    }
    const bool reconvert=a.removeAll("--reconvert")>0;
#endif
#ifdef OLD_TRACK
    QVector<int> zooms={14,17,20,23,26};
#else
    QVector<int> zooms={14,17,20,23,26,28};
#endif
    //(--zooms 14,17: only these)
    const int zi=a.indexOf("--zooms");
    if((zi>0)&&(zi+1<a.size()))
    {
        zooms.clear();
        for(const QString &z:a[zi+1].split(','))zooms.push_back(z.toInt());
        a.remove(zi,2);
    }
    if(a.size()<3)return 2;
    if((a[1]=="paint")||(a[1]=="circles"))
    {
        const bool circles=(a[1]=="circles");
        for(int k=2;k<a.size();k++)
        {
            const int n=a[k].toInt();
            Kept kept;
            fill(kept,synth(n));
            MapView v;
            v.resize(1600,1000);
#ifndef OLD_TRACK
            if(budget>0)v.set_draw_budget(budget);
#endif
            v.set_track(&kept);
            std::printf("%s %s N=%d:",which,circles?"circles":"paint",n);
            bool skip=false;
            for(int z:zooms)
            {
                v.centre_on(lat0,lon0,z);
                if(circles)
                {
                    //(the median's 95% circle, 2.5 m, and the latest fix's, twice 1.5 m)
                    v.set_median(true,lat0+1e-6,lon0+1e-6,2.5);
                    v.set_current(true,lat0-2e-6,lon0+3e-6,1.5);
                }
                if(skip)
                {
                    std::printf("  z%d skipped",z);
                    continue;
                }
                const Took t=paint(&v,(n>=1000000)?3:5);
                std::printf("  z%d %.1f ms (cpu %.1f)",z,t.wall,t.cpu);
                std::fflush(stdout);
                //(past a minute a paint, the closer zooms aren't tried: they only take longer)
                skip=(t.wall>60000);
            }
#ifndef OLD_TRACK
            const TrackDrawn &d=v.track_drawn();
            std::printf("  [at z%d: %d points drawn, the newest %d fixes%s]",v.zoom_level(),d.points,d.fixes,d.cut?", cut":"");
#endif
            std::printf("\n");
            std::fflush(stdout);
        }
        return 0;
    }
    if(a[1]=="fix")
    {
        const int n=a[2].toInt();
        //(--zoom Z: the map's zoom for the repaints; else as the settings have it)
        if(a.size()>=5&&(a[3]=="--zoom"))QSettings().setValue("map/zoom",a[4].toInt());
#ifndef OLD_TRACK
        //(the track keeps them all, as far as the settings let it)
        QSettings().setValue("map/track_points",qBound(MapSettings::track_min,n,MapSettings::track_max));
        if(budget>0)QSettings().setValue("map/drawn_points",budget);
#endif
        const std::vector<TrackPoint> tr=synth(n+400);
        const long rss0=rss_kb();
        MapTab tab;
        tab.resize(1920,1080);
        tab.map_view()->resize(1600,1000);
        QVector<int> at={1000,10000,50000,86400,100000,200000,500000,1000000};
        int next=0;
        QElapsedTimer all;
        all.start();
        for(int i=0;i<(int)tr.size();i++)
        {
            const bool timed=(next<at.size())&&(tab.points()>=at[next]);
            if(!timed)
            {
                tab.update_position(snap_of(tr[i]));
                if((i%50000)==0)std::fprintf(stderr,"  %d fixes, %d in the track, %.0f s\n",i,tab.points(),all.elapsed()/1000.0);
                continue;
            }
            //(200 fixes timed: the statistics every 5th of them)
            std::vector<double> w,c;
            for(int j=0;(j<200)&&(i<(int)tr.size());j++,i++)
            {
                const Snapshot s=snap_of(tr[i]);
                QElapsedTimer et;
                et.start();
                const double c0=cpu_ms();
                tab.update_position(s);
                c.push_back(cpu_ms()-c0);
                w.push_back(et.nsecsElapsed()/1e6);
            }
            //(the map's repaint each fix makes, at the zoom it went to)
            const Took p=paint(tab.map_view(),5);
            double sw=0,sc=0,mw=0,mc=0;
            for(double x:w){sw+=x;mw=std::max(mw,x);}
            for(double x:c){sc+=x;mc=std::max(mc,x);}
#ifdef OLD_TRACK
            const QString kept;
#else
            //(the track's own: its fixes, boxes and statistics)
            const size_t tm=tab.track_points().memory();
            const QString kept=QString(", the track %1 MB, %2 bytes a fix").arg(tm/1048576.0,0,'f',1).arg((double)tm/qMax(1,tab.points()),0,'f',0);
#endif
            std::printf("%s fix at N=%d (asked %d): mean %.3f ms (cpu %.3f), median %.3f ms, max %.2f ms (cpu %.2f; the statistics); repaint at zoom %d %.1f ms (cpu %.1f); memory %.1f MB%s\n",
                        which,tab.points(),at[next],sw/w.size(),sc/c.size(),median(w),mw,mc,tab.map_view()->zoom_level(),p.wall,p.cpu,(rss_kb()-rss0)/1024.0,qPrintable(kept));
            std::fflush(stdout);
            next++;
            while((next<at.size())&&(at[next]<=tab.points()))next++;
        }
        std::printf("%s total %.1f s for %d fixes, %d kept\n",which,all.elapsed()/1000.0,(int)tr.size(),tab.points());
#ifndef OLD_TRACK
        if(reconvert)
        {
            //(the whole track put in ITRF2020 as at today, and back: the
            //Settings, Map datum changed; the latest fix's shift each way)
            const TrackPoint p0=tab.track_points().back();
            for(const MapDatum::Display d:{MapDatum::ShowItrf2020Today,MapDatum::ShowNzgd2000})
            {
                QElapsedTimer et;
                et.start();
                const double c0=cpu_ms();
                MapDatum::shared()->set_display(d);
                const double cpu=cpu_ms()-c0,wall=et.nsecsElapsed()/1e6;
                const TrackPoint p=tab.track_points().back();
                const double mN=111320.0,mE=111320.0*std::cos(p.lat*M_PI/180);
                std::printf("after reconvert to %s: %d fixes in %.1f ms (cpu %.1f); the latest fix %.4f m E, %.4f m N from before\n",
                            qPrintable(MapDatum::shared()->display_name()),tab.points(),wall,cpu,(p.lon-p0.lon)*mE,(p.lat-p0.lat)*mN);
            }
        }
#endif
        return 0;
    }
    return 2;
}
