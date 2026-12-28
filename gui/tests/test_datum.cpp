//gnss_gui_datum_tests: the map's datum (mapdatum.h), the GUI's side of
//LINZ's conversions (P3 stage 3).
//
//On a small model the test writes (a velocity grid, 2 cm a year east and 3
//north since 2000, over 160-190 E, 30-50 S): each frame (WGS84, ITRF2020,
//NZGD2000, not known) put in NZGD2000 and in ITRF2020 as at
//today exactly as the library's own calls put it; the notes for what isn't
//(no model, outside it, no epoch, a datum not known); which pairs are in one
//datum; a round trip; survey points and live positions by their datum and
//date; UTC as the receiver and the points write it; the track put in the
//other datum and back; and, on an offscreen Map tab, the tape measure
//snapped to the PPP tab's result where the map draws it. The default
//datums each (NZTM2000, ITRF2020 at each one's own epoch, WGS84 now,
//ITRF2014 against IERS's own parameters) and the labels coordinates have;
//NZTM2000 against PROJ's and the meridian's length; a point's own choice of
//datum and its measured datum set again, kept in points.json; and a point's
//datum menu (Show in, Copy coordinates in, Set the datum...). The status
//bar's position and the RTK tab's in the default datum, as measured where
//they can't be, heights in NZVD2016 on a small geoid the test writes.
//Automatic, the default's own default (9 Dec): what it chooses where, and
//why; New Zealand's results byte for byte as NZGD2000 chosen.
//
//With LINZ's files (never in the repository):
//  GNSS_DATUM_MODEL=nzgd2000_deformation_20180701_full.zip
//  GNSS_DATUM_PROGRAM=.../gnss_datum
//  GNSS_DATUM_MARKS=a folder of LINZ's geodetic database records, MARK.json
//every PositioNZ mark there, at four dates, against gnss_datum's own
//answers (ITRF2020 to NZGD2000, NZGD2000 to ITRF2020 today, ITRF2020 moved
//to today), a round trip, how much a mark's shift changes over a session
//and over metres, what a conversion costs, and the Map tab's own
//reconversion of a track (an offset per metre and hour) against each fix
//put there by itself, at MRBL (where the shift changes fastest) and AUCK.

#include "datumfetch.h"
#include "geodesy.h"
#include "mapdatum.h"
#include "maptab.h"
#include "navtab.h"
#include "points.h"
#include "pointsexport.h"
#include "pppjob.h"
#include "receiversettings.h"
#include "rtktab.h"
#include "statuspanel.h"
#include "logview.h"
#include "plotstab.h"
#include "statetab.h"
#include "timeshown.h"
#include "timescan.h"
#include "unitscan.h"
#include "track.h"
#include "zipwriter.h"

#include "../../src/gnss/datum.h"
#include "../../src/gnss/datums.h"
#include "../../src/gnss/geoid.h"

#include <QApplication>
#include <QClipboard>
#include <QCoreApplication>
#include <QMenu>
#include <QSettings>
#include <QDir>
#include <QDirIterator>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QFile>
#include <QLabel>
#include <QThread>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QProcess>
#include <QRegularExpression>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QTimeZone>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <functional>
#include <random>
#include <vector>

static int failures=0;

#define CHECK(c) do{\
    if(!(c)){std::fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#c);++failures;}\
}while(0)

static void write_file(const QString &path,const QByteArray &text)
{
    QDir().mkpath(QFileInfo(path).absolutePath());
    QFile f(path);
    if(f.open(QIODevice::WriteOnly))f.write(text);
}

//(the small model, as a folder: LINZ's layout, model/...)
static QString small_model(const QString &dir)
{
    const QString root=dir+"/small";
    const QByteArray head="version_added,version_revoked,reverse_patch,component,priority,min_lon,max_lon,min_lat,max_lat,"
                          "spatial_complete,min_date,max_date,time_complete,npoints1,npoints2,displacement_type,error_type,"
                          "max_displacement,spatial_model,time_function,time0,factor0,time1,factor1,decay,file1,description";
    QByteArray grid="lon,lat,de,dn\n";
    for(int j=0;j<3;j++)for(int i=0;i<4;i++)grid+=QByteArray::number(160+10*i)+","+QByteArray::number(-50+10*j)+",0.02,0.03\n";
    write_file(root+"/model/version.csv","version,release_date,reverse_patch,reason\n20000101,2000-01-01,N,first\n");
    write_file(root+"/model/metadata.csv","item,value\nmodel_name,Small test model\nversion,20000101\n");
    write_file(root+"/model/model.csv","submodel,version_added,version_revoked,reverse_patch,description\nndm,20000101,0,N,secular\n");
    write_file(root+"/model/ndm/component.csv",head+"\n20000101,0,N,0,0,160,190,-50,-30,N,0,0,Y,4,3,horizontal,none,0.1,llgrid,"
                                                "velocity,2000-01-01,0,2001-01-01,1,0,grid.csv,velocity\n");
    write_file(root+"/model/ndm/grid.csv",grid);
    return root;
}

//(metres between two latitudes and longitudes, and between heights)
static double horizontal_m(double lat1,double lon1,double lat2,double lon2)
{
    double me=0,mn=0;
    gnss::grs80_metres_per_degree(lat1,me,mn);
    return std::hypot((lon2-lon1)*me,(lat2-lat1)*mn);
}

static void test_words()
{
    CHECK(MapDatum::frame_of("WGS84")==MapDatum::Wgs84);
    CHECK(MapDatum::frame_of("ITRF2020")==MapDatum::Itrf2020);
    CHECK(MapDatum::frame_of("IGS20")==MapDatum::Itrf2020);
    CHECK(MapDatum::frame_of("igb20")==MapDatum::Itrf2020);
    CHECK(MapDatum::frame_of("NZGD2000")==MapDatum::Nzgd2000);
    //(the map frame there was until 9 Dec: a datum not known, like any)
    CHECK(MapDatum::frame_of("map")==MapDatum::AsMeasured);
    CHECK(MapDatum::frame_of("")==MapDatum::AsMeasured);
    CHECK(MapDatum::frame_of("ITRF2014")==MapDatum::AsMeasured);
    CHECK(MapDatum::frame_of("NAD83")==MapDatum::AsMeasured);
    CHECK(MapDatum::display_of("itrf2020-today")==MapDatum::ShowItrf2020Today);
    CHECK(MapDatum::display_of("nzgd2000")==MapDatum::ShowNzgd2000);
    CHECK(MapDatum::display_of("anything")==MapDatum::ShowNzgd2000);
    //(UTC as the receiver sends it (to 0.1 s), as the points keep it, with
    //an offset, as a QDateTime)
    const double a=MapDatum::mjd_of(QString("2026-11-28T00:43:06.2Z"));
    CHECK(std::fabs(a-gnss::datum_mjd(2026,11,28,0,43,6.2))<1e-9);
    const double b=MapDatum::mjd_of(QString("2026-12-06T12:00:00Z"));
    CHECK(std::fabs(b-gnss::datum_mjd(2026,12,6,12,0,0))<1e-9);
    const double c=MapDatum::mjd_of(QString("2026-12-07T13:00:00+13:00"));
    CHECK(std::fabs(c-gnss::datum_mjd(2026,12,7,0,0,0))<1e-9);
    CHECK(std::isnan(MapDatum::mjd_of(QString())));
    CHECK(std::isnan(MapDatum::mjd_of(QString("not a time"))));
    const QDateTime d(QDate(2026,12,7),QTime(1,2,3),QTimeZone::utc());
    CHECK(std::fabs(MapDatum::mjd_of(d)-gnss::datum_mjd(2026,12,7,1,2,3))<1e-9);
    CHECK(MapDatum::mjd_text(gnss::datum_mjd(2026,12,6,12,0,0))=="6 Dec 2026 12:00 UTC");
}

static void test_no_model()
{
    MapDatum md;
    QString err;
    CHECK(!md.use_model(QString(),err));
    md.set_display(MapDatum::ShowNzgd2000,gnss::datum_mjd(2026,12,7,12,0,0));
    const double t=gnss::datum_mjd(2026,12,7,1,0,0);
    const MapDatum::Placed w=md.place(MapDatum::Wgs84,-41.0,175.0,30.0,t);
    CHECK(!w.in_datum&&(w.note=="no deformation model")&&(w.lat==-41.0)&&(w.lon==175.0)&&(w.h==30.0));
    const MapDatum::Placed n=md.place(MapDatum::Nzgd2000,-41.0,175.0,30.0,t);
    CHECK(n.in_datum&&!n.moved&&(n.lat==-41.0));
    const MapDatum::Placed u=md.place(MapDatum::AsMeasured,-41.0,175.0,30.0,t);
    CHECK(!u.in_datum&&(u.note=="its datum isn't known"));
    //(the fix and an NZGD2000 point: not one datum, and why)
    CHECK(!MapDatum::same_datum(w,n)&&(MapDatum::apart_why(w,n)=="no deformation model"));
    //(two fixes as measured, both WGS84: one datum)
    CHECK(MapDatum::same_datum(w,md.place(MapDatum::Wgs84,-41.1,175.1,20.0,t-365)));
    //(ITRF2020 as at today: a fix of today is in it as it is, with no model;
    //one of two days ago and NZGD2000 aren't)
    md.set_display(MapDatum::ShowItrf2020Today,gnss::datum_mjd(2026,12,7,12,0,0));
    CHECK(md.place(MapDatum::Wgs84,-41.0,175.0,30.0,t).in_datum);
    CHECK(!md.place(MapDatum::Wgs84,-41.0,175.0,30.0,t-2).in_datum);
    CHECK(!md.place(MapDatum::Nzgd2000,-41.0,175.0,30.0,t).in_datum);
    CHECK(md.display_name()=="ITRF2020 at 7 Dec 2026 UTC");
    std::printf("words and notes, no model: ok\n");
}

static void test_small_model(const QString &dir)
{
    MapDatum md;
    QString err;
    const QString root=small_model(dir);
    const bool loaded=md.use_model(root,err);
    if(!loaded)std::fprintf(stderr,"the small model: %s\n",qPrintable(err));
    CHECK(loaded&&md.have_model()&&(md.model_version()=="20000101"));
    gnss::DeformationModel lib;
    std::string lerr;
    CHECK(lib.load(root.toStdString(),lerr));
    const double today=gnss::datum_mjd(2026,12,7,12,0,0);
    const double t=gnss::datum_mjd(2026,12,6,9,20,15);
    const double lat=-41.0,lon=175.0,h=30.0;
    double xyz[3];
    geodesy::lla_to_ecef(lat,lon,h,xyz[0],xyz[1],xyz[2]);

    //WGS84 (and ITRF2020) at t to NZGD2000: the library's own answer
    md.set_display(MapDatum::ShowNzgd2000,today);
    double want[3];
    CHECK(gnss::itrf2020_to_nzgd2000(lib,xyz,t,want));
    for(const MapDatum::Frame f:{MapDatum::Wgs84,MapDatum::Itrf2020})
    {
        const MapDatum::Placed p=md.place(f,lat,lon,h,t);
        CHECK(p.in_datum&&p.moved&&p.note.isEmpty());
        CHECK((std::fabs(p.lat-want[0])<1e-12)&&(std::fabs(p.lon-want[1])<1e-12)&&(std::fabs(p.h-want[2])<1e-9));
        //(its shift: the model's 2 and 3 cm a year for 26.9 years taken off,
        //and LINZ's ITRF2020 to ITRF96 at t, centimetres)
        double x96[3],la96=0,lo96=0,h96=0;
        gnss::itrf_to_itrf96(gnss::Itrf::Itrf2020,xyz,gnss::datum_decimal_year(t),x96);
        gnss::grs80_from_ecef(x96,la96,lo96,h96);
        double me=0,mn=0;
        gnss::grs80_metres_per_degree(lat,me,mn);
        const double years=(t-gnss::datum_mjd(2000,1,1))/365.2425;
        const double helmert_e=(lo96-lon)*me,helmert_n=(la96-lat)*mn;
        CHECK(std::fabs((p.de-helmert_e)+0.02*years)<1e-4);
        CHECK(std::fabs((p.dn-helmert_n)+0.03*years)<1e-4);
        CHECK(std::fabs(p.de)<1.0&&std::fabs(p.dn)<1.5);
        CHECK(md.how(p,t).contains("moved")&&md.how(p,t).contains("deformation model 20000101"));
    }
    //(NZGD2000 stays as it is)
    const MapDatum::Placed nz=md.place(MapDatum::Nzgd2000,want[0],want[1],want[2],t);
    CHECK(nz.in_datum&&!nz.moved&&(nz.lat==want[0]));

    //NZGD2000 to ITRF2020 as at today, and ITRF2020 of another day moved to
    //today: the library's answers, on WGS84's ellipsoid
    md.set_display(MapDatum::ShowItrf2020Today,today);
    {
        const double llh[3]={want[0],want[1],want[2]};
        double x[3],wl=0,wo=0,wh=0;
        CHECK(gnss::nzgd2000_to_itrf2020(lib,llh,today,x));
        geodesy::ecef_to_lla(x[0],x[1],x[2],wl,wo,wh);
        const MapDatum::Placed p=md.place(MapDatum::Nzgd2000,want[0],want[1],want[2],t);
        CHECK(p.in_datum&&p.moved&&(std::fabs(p.lat-wl)<1e-12)&&(std::fabs(p.lon-wo)<1e-12)&&(std::fabs(p.h-wh)<1e-9));
        double mv[3],ml=0,mo=0,mh=0;
        CHECK(gnss::itrf2020_move(lib,xyz,t,today,mv));
        geodesy::ecef_to_lla(mv[0],mv[1],mv[2],ml,mo,mh);
        const MapDatum::Placed q=md.place(MapDatum::Itrf2020,lat,lon,h,t);
        CHECK(q.in_datum&&q.moved&&(std::fabs(q.lat-ml)<1e-12)&&(std::fabs(q.lon-mo)<1e-12)&&(std::fabs(q.h-mh)<1e-9));
        //(a day and a quarter of 3.6 cm a year: 0.12 mm)
        CHECK(horizontal_m(lat,lon,q.lat,q.lon)<2e-4);
        //(a fix of today: as it is)
        const MapDatum::Placed f=md.place(MapDatum::Wgs84,lat,lon,h,today-0.3);
        CHECK(f.in_datum&&!f.moved&&(f.lat==lat));
    }

    //a round trip: NZGD2000 to ITRF2020 as at today and back
    {
        const MapDatum::Placed a=md.place(MapDatum::Nzgd2000,want[0],want[1],want[2],qQNaN());
        md.set_display(MapDatum::ShowNzgd2000,today);
        const MapDatum::Placed b=md.place(MapDatum::Itrf2020,a.lat,a.lon,a.h,today);
        const double dh=horizontal_m(want[0],want[1],b.lat,b.lon),du=std::fabs(b.h-want[2]);
        std::printf("small model: round trip NZGD2000 -> ITRF2020 today -> NZGD2000 closes to %.2g m across, %.2g m up\n",dh,du);
        CHECK((dh<1e-6)&&(du<1e-6));
    }

    //what isn't: outside the region, outside the model's grid, no epoch
    md.set_display(MapDatum::ShowNzgd2000,today);
    {
        const MapDatum::Placed far=md.place(MapDatum::Wgs84,51.5,0.0,30.0,t);
        CHECK(!far.in_datum&&(far.note=="outside LINZ's deformation model")&&(far.lat==51.5));
        const MapDatum::Placed south=md.place(MapDatum::Wgs84,-55.0,175.0,30.0,t);
        CHECK(!south.in_datum&&south.note.contains("outside the deformation model"));
        const MapDatum::Placed no_epoch=md.place(MapDatum::Itrf2020,lat,lon,h,qQNaN());
        CHECK(!no_epoch.in_datum&&(no_epoch.note=="its epoch isn't known"));
        CHECK(md.how(far,t).startsWith("drawn as measured"));
    }

    //survey points by their datum and date; live positions by theirs
    {
        //(an NZGD2000 point, its ITRF2020 at the PPP day's epoch, and a
        //standalone fix of it a year ago and now: all one place in NZGD2000)
        const double pl[3]={-36.8485,174.7622,50.0};
        auto itrf_at=[&](double when,double &la,double &lo,double &hh)
        {
            double x[3];
            gnss::nzgd2000_to_itrf2020(lib,pl,when,x);
            geodesy::ecef_to_lla(x[0],x[1],x[2],la,lo,hh);
        };
        SurveyPoint ppp;
        ppp.datum="ITRF2020";
        ppp.epoch="2026-12-06T12:00:00Z";
        ppp.utc="2026-12-07T01:00:00Z";
        itrf_at(gnss::datum_mjd(2026,12,6,12,0,0),ppp.lat,ppp.lon,ppp.h);
        SurveyPoint old;
        old.datum="WGS84";
        old.utc="2025-12-07T01:00:00Z";
        itrf_at(gnss::datum_mjd(2025,12,7,1,0,0),old.lat,old.lon,old.h);
        SurveyPoint rtk;
        rtk.datum="NZGD2000";
        rtk.mode=4;
        rtk.lat=pl[0];
        rtk.lon=pl[1];
        rtk.h=pl[2];
        Position now;
        now.ok=true;
        now.mode=1;
        now.datum="WGS84";
        now.utc="2026-12-07T01:00:00.0Z";
        itrf_at(gnss::datum_mjd(2026,12,7,1,0,0),now.lat,now.lon,now.h);
        Position rtk_now;
        rtk_now.ok=true;
        rtk_now.mode=4;
        rtk_now.datum="NZGD2000";
        rtk_now.base="AUCK00NZL0";
        rtk_now.lat=pl[0];
        rtk_now.lon=pl[1];
        rtk_now.h=pl[2];
        const MapDatum::Placed a=md.place(ppp),b=md.place(old),c=md.place(rtk),d=md.place(now),e=md.place(rtk_now);
        double worst=0;
        for(const MapDatum::Placed *x:{&a,&b,&c,&d,&e})
        {
            CHECK(x->in_datum);
            worst=std::max(worst,horizontal_m(pl[0],pl[1],x->lat,x->lon));
            worst=std::max(worst,std::fabs(x->h-pl[2]));
        }
        std::printf("small model: an NZGD2000 point, its ITRF2020 a day ago, its WGS84 a year ago and now, RTK's: all within %.2g m\n",worst);
        CHECK(worst<1e-6);
        CHECK(MapDatum::same_datum(a,b)&&MapDatum::same_datum(c,d)&&MapDatum::same_datum(d,e));
        //(as measured they're metres apart: 27 years of the plate)
        CHECK(horizontal_m(ppp.lat,ppp.lon,rtk.lat,rtk.lon)>0.5);
        //(an RTK point of a base whose datum isn't known: as measured, the
        //same base's are one datum, another's aren't; one dropped on the map
        //by a build before 9 Dec, its datum "map": a datum not known, as
        //measured like any, never moved)
        SurveyPoint u1,u2,u3,dropped;
        u1.datum=u2.datum=u3.datum="";
        u1.base=u2.base="BASE1";
        u3.base="BASE2";
        u1.lat=u2.lat=u3.lat=pl[0];
        u1.lon=u2.lon=u3.lon=pl[1];
        dropped.mode=6;
        dropped.datum="map";
        dropped.lat=pl[0];
        dropped.lon=pl[1];
        const MapDatum::Placed p1=md.place(u1),p2=md.place(u2),p3=md.place(u3),pd=md.place(dropped);
        CHECK(!p1.in_datum&&(p1.base=="BASE1")&&MapDatum::same_datum(p1,p2)&&!MapDatum::same_datum(p1,p3));
        CHECK(!MapDatum::same_datum(p1,c)&&(MapDatum::apart_why(p1,c)=="its datum isn't known"));
        CHECK(!pd.in_datum&&(pd.frame==MapDatum::AsMeasured)&&(pd.note=="its datum isn't known")&&(pd.lat==pl[0])&&(pd.lon==pl[1]));
        CHECK(dropped.datum_epoch_text()=="map");
        //(the point's own datum and date, for its labels)
        CHECK(ppp.datum_epoch_text()=="ITRF2020 at 6 Dec 2026 12:00 UTC");
        CHECK(old.datum_epoch_text()=="WGS84 at 7 Dec 2025 01:00 UTC");
        CHECK(rtk.datum_epoch_text()=="NZGD2000");
    }

    //the track: fixes placed as they come, put in ITRF2020 as at today and
    //back, each as a placement from scratch would have it
    {
        Track tr(5000);
        std::mt19937_64 rng(7);
        std::normal_distribution<double> g(0,1);
        std::vector<TrackPoint> measured;
        for(int i=0;i<3000;i++)
        {
            TrackPoint m;
            m.t=i;
            m.lat=-36.8485+g(rng)*1e-5;
            m.lon=174.7622+g(rng)*1e-5;
            m.h=35+g(rng);
            m.h_msl=m.h-34;
            m.utc=QString("2026-12-07T%1:%2:%3.0Z").arg(i/3600,2,10,QChar('0')).arg((i/60)%60,2,10,QChar('0')).arg(i%60,2,10,QChar('0'));
            m.mode=(i%3==0)?4:1;
            m.frame=(m.mode==4)?MapDatum::Nzgd2000:MapDatum::Wgs84;
            measured.push_back(m);
        }
        auto put=[&](TrackPoint &p,double mjd)
        {
            if(!std::isfinite(mjd))mjd=MapDatum::mjd_of(p.utc);
            const MapDatum::Placed pl=md.place((MapDatum::Frame)p.frame,p.lat,p.lon,p.h,mjd);
            const double du=pl.moved?pl.du:0.0;
            p.shift_lat=pl.lat-p.lat;
            p.shift_lon=pl.lon-p.lon;
            p.shift_h=du;
            p.lat=pl.lat;
            p.lon=pl.lon;
            p.h+=du;
            p.h_msl+=du;
        };
        md.set_display(MapDatum::ShowNzgd2000,today);
        for(TrackPoint m:measured)
        {
            put(m,qQNaN());
            tr.add(m);
        }
        md.set_display(MapDatum::ShowItrf2020Today,today);
        tr.reconvert(put);
        double worst=0,worst_m=0;
        for(int i=0;i<tr.size();i++)
        {
            TrackPoint m=measured[(size_t)i];
            put(m,qQNaN());
            worst=std::max(worst,horizontal_m(m.lat,m.lon,tr.lat(i),tr.lon(i)));
            const TrackPoint back=tr.measured(i);
            worst_m=std::max(worst_m,horizontal_m(measured[(size_t)i].lat,measured[(size_t)i].lon,back.lat,back.lon));
        }
        md.set_display(MapDatum::ShowNzgd2000,today);
        tr.reconvert(put);
        double worst2=0;
        for(int i=0;i<tr.size();i++)
        {
            TrackPoint m=measured[(size_t)i];
            put(m,qQNaN());
            worst2=std::max(worst2,horizontal_m(m.lat,m.lon,tr.lat(i),tr.lon(i)));
        }
        std::printf("small model: a track of 3000 put in ITRF2020 today and back: %.2g m and %.2g m from a placement from scratch; "
                    "as measured, %.2g m\n",worst,worst2,worst_m);
        CHECK((worst<1e-6)&&(worst2<1e-6)&&(worst_m<1e-6));
    }
}

//the tape measure snapped to the PPP tab's result on the map (Show on the
//map), as to a survey point: where it's drawn, in the map's datum, so the
//length to a point in another datum is in one datum. On an offscreen Map
//tab, the small model, the PPP result ITRF2020 at its epoch of an NZGD2000
//point that's a survey point too
static void test_ppp_snap(const QString &model_root)
{
    MapDatum *md=MapDatum::shared();
    QString err;
    CHECK(md->use_model(model_root,err));
    const double today=std::floor(MapDatum::now_mjd())+0.5;
    gnss::DeformationModel lib;
    std::string lerr;
    CHECK(lib.load(model_root.toStdString(),lerr));
    //(the point, and its ITRF2020 on the PPP day: about a metre away)
    const double pl[3]={-36.8485,174.7622,50.0};
    const QDateTime epoch(QDate(2026,12,6),QTime(12,0),QTimeZone::utc());
    double x[3],la=0,lo=0,hh=0;
    CHECK(gnss::nzgd2000_to_itrf2020(lib,pl,MapDatum::mjd_of(epoch),x));
    geodesy::ecef_to_lla(x[0],x[1],x[2],la,lo,hh);
    SurveyPoints points;
    SurveyPoint rtk;
    rtk.name="RTK";
    rtk.datum="NZGD2000";
    rtk.mode=4;
    rtk.lat=pl[0];
    rtk.lon=pl[1];
    rtk.h=pl[2];
    rtk.h_msl=pl[2]-34;
    points.add(rtk);
    for(const MapDatum::Display d:{MapDatum::ShowNzgd2000,MapDatum::ShowItrf2020Today})
    {
        //(the datum after the tab: a new one reads the Map settings')
        MapTab tab;
        md->set_display(d,today);
        CHECK(md->display()==d);
        tab.set_points(&points);
        tab.resize(1400,900);
        MapView *v=tab.map_view();
        v->resize(1000,800);
        tab.show_ppp(la,lo,0.01,0.01,"PPP 6 Dec",epoch,hh);
        v->centre_on(pl[0],pl[1],23);
        //(the PPP result to the RTK point: snapped to both)
        v->click_through({"ppp","RTK"});
        CHECK(v->tape_size()==2);
        if(v->tape_size()!=2)continue;
        CHECK(v->tape_name(0).startsWith("PPP 6 Dec")&&(v->tape_name(1)=="RTK"));
        //(where it's drawn: the RTK point's place in this datum, not its
        //ITRF2020 of the PPP day as it was given)
        const MapDatum::Placed want=md->place(MapDatum::Itrf2020,la,lo,hh,MapDatum::mjd_of(epoch));
        const double at_drawn=horizontal_m(v->tape_ll(0).x(),v->tape_ll(0).y(),want.lat,want.lon);
        double s=0,az=0;
        geodesy::inverse(v->tape_ll(0).x(),v->tape_ll(0).y(),v->tape_ll(1).x(),v->tape_ll(1).y(),s,az);
        std::printf("the tape snapped to the PPP result (%s): %.2g m from where it's drawn, %.2g m to the RTK point "
                    "(%.2f m as given)\n",qPrintable(md->display_name()),at_drawn,s,horizontal_m(la,lo,pl[0],pl[1]));
        CHECK(at_drawn<1e-6);
        CHECK(s<1e-6);
        CHECK(horizontal_m(la,lo,pl[0],pl[1])>0.5);
        //(a place 3 m east of it: 3 m, in the map's datum)
        v->set_measuring(false);
        double me=0,mn=0;
        gnss::grs80_metres_per_degree(want.lat,me,mn);
        v->click_through({"ppp",QString("%1,%2").arg(want.lat,0,'f',10).arg(want.lon+3.0/me,0,'f',10)});
        CHECK(v->tape_size()==2);
        if(v->tape_size()==2)
        {
            geodesy::inverse(v->tape_ll(0).x(),v->tape_ll(0).y(),v->tape_ll(1).x(),v->tape_ll(1).y(),s,az);
            CHECK(std::fabs(s-3.0)<1e-3);
        }
    }
    md->set_display(MapDatum::ShowNzgd2000,today);
}

//NZTM2000 (NZGD2000's transverse Mercator grid) against PROJ's (8.2.1,
//its exact transverse Mercator, Poder and Engsager's: proj +proj=tmerc
//+lat_0=0 +lon_0=173 +k=0.9996 +x_0=1600000 +y_0=10000000 +ellps=GRS80, as
//EPSG:2193 defines it) over 166-178.5 E and 34-47.5 S; on the central
//meridian against the meridian's length integrated numerically (Simpson's
//rule); and there and back over a grid wider than New Zealand
static void test_nztm()
{
    struct P {double lon,lat,e,n;};
    static const P proj[]=
    {
        {166.0,-34.0,952959.375186,6215675.540866},{168.5,-34.0,1184273.539601,6228703.632206},{171.0,-34.0,1415290.168867,6236040.860505},
        {173.0,-34.0,1600000.000000,6237844.022509},{175.5,-34.0,1830897.246300,6235026.074454},{178.5,-34.0,2108207.250198,6224178.920326},
        {166.0,-36.5,972655.074475,5937731.160309},{168.5,-36.5,1196879.259279,5951164.360387},{171.0,-36.5,1420878.739182,5958731.912685},
        {173.0,-36.5,1600000.000000,5960591.917535},{175.5,-36.5,1823909.117691,5957685.178089},{178.5,-36.5,2092776.569587,5946498.392889},
        {166.0,-39.0,993543.181034,5659844.679345},{168.5,-39.0,1210253.126809,5673580.433587},{171.0,-39.0,1426809.099684,5681320.707874},
        {173.0,-39.0,1600000.000000,5683223.416902},{175.5,-39.0,1816493.818465,5680249.984729},{178.5,-39.0,2076407.714236,5668808.788407},
        {166.0,-41.0,1011085.159007,5437577.943614},{168.5,-41.0,1221488.427170,5451480.388829},{171.0,-41.0,1431792.114805,5459316.470839},
        {173.0,-41.0,1600000.000000,5461242.938202},{175.5,-41.0,1810263.241697,5458232.413927},{178.5,-41.0,2062657.973163,5446650.354533},
        {166.0,-43.5,1034016.476574,5159798.169721},{168.5,-43.5,1236180.589972,5173813.537800},{171.0,-43.5,1438309.570682,5181715.654015},
        {173.0,-43.5,1600000.000000,5183658.619009},{175.5,-43.5,1802114.277509,5180622.359308},{178.5,-43.5,2044679.895494,5168943.657850},
        {166.0,-46.0,1058021.874903,4882078.243285},{168.5,-46.0,1251566.870754,4896099.818726},{171.0,-46.0,1445136.426596,4904007.829219},
        {173.0,-46.0,1600000.000000,4905952.508039},{175.5,-46.0,1793578.719020,4902913.616064},{178.5,-46.0,2025854.990288,4891227.166292},
        {166.0,-47.5,1072921.560284,4715474.959681},{168.5,-47.5,1261119.784239,4729449.025078},{171.0,-47.5,1449375.769172,4737331.668474},
        {173.0,-47.5,1600000.000000,4739270.267044},{175.5,-47.5,1788278.433563,4736240.903891},{178.5,-47.5,2014168.383878,4724592.515893},
    };
    double worst=0,worst_back=0;
    for(const P &p:proj)
    {
        double e=0,n=0,la=0,lo=0;
        MapDatum::nztm_from_latlon(p.lat,p.lon,e,n);
        worst=std::max(worst,std::hypot(e-p.e,n-p.n));
        MapDatum::nztm_to_latlon(p.e,p.n,la,lo);
        worst_back=std::max(worst_back,horizontal_m(p.lat,p.lon,la,lo));
    }
    //(the central meridian: the false northing less 0.9996 of the
    //meridian's length from the equator, GRS80's)
    const double a=6378137.0,f=1/298.257222101,e2=f*(2-f);
    double worst_arc=0;
    for(double lat=-34.0;lat>=-47.5;lat-=0.5)
    {
        const int steps=20000;
        const double phi=lat*M_PI/180,hstep=phi/steps;
        double sum=0;
        for(int i=0;i<=steps;i++)
        {
            const double s=std::sin(i*hstep);
            const double m=a*(1-e2)/std::pow(1-e2*s*s,1.5);
            sum+=m*((i==0||i==steps)?1:((i%2)?4:2));
        }
        const double arc=sum*hstep/3;
        double e=0,n=0;
        MapDatum::nztm_from_latlon(lat,173.0,e,n);
        worst_arc=std::max(worst_arc,std::hypot(e-1600000.0,n-(10000000.0+0.9996*arc)));
    }
    //(there and back: 160-186 E, 30-52 S, every quarter degree)
    double worst_round=0;
    for(double lat=-30.0;lat>=-52.0;lat-=0.25)for(double lon=160.0;lon<=186.0;lon+=0.25)
    {
        double e=0,n=0,la=0,lo=0;
        MapDatum::nztm_from_latlon(lat,lon,e,n);
        MapDatum::nztm_to_latlon(e,n,la,lo);
        worst_round=std::max(worst_round,horizontal_m(lat,lon,la,lo));
    }
    std::printf("NZTM2000: %.3g mm from PROJ's at %d places (back to latitude and longitude: %.3g mm); %.3g mm from the meridian's "
                "length on the central meridian; there and back %.3g mm at worst over 160-186 E, 30-52 S\n",worst*1e3,
                (int)(sizeof proj/sizeof proj[0]),worst_back*1e3,worst_arc*1e3,worst_round*1e3);
    CHECK(worst<1e-4);
    CHECK(worst_back<1e-4);
    CHECK(worst_arc<1e-4);
    CHECK(worst_round<1e-6);
}

//the default datums each, on the small model: their keys; NZTM2000 drawn as
//NZGD2000; ITRF2020 at each one's own epoch; WGS84 now as ITRF2020 today;
//ITRF2014 as at today against IERS's own ITRF2020 to ITRF2014 parameters
//(not LINZ's table, which the GUI's goes through); a survey point's own
//choice; and the labels coordinates have
static void test_displays(const QString &root)
{
    MapDatum md;
    QString err;
    CHECK(md.use_model(root,err));
    gnss::DeformationModel lib;
    std::string lerr;
    CHECK(lib.load(root.toStdString(),lerr));
    const double today=gnss::datum_mjd(2026,12,7,12,0,0);
    //(the keys, in the Settings' order, and the Map settings' list)
    //(New Zealand's six first, as they were, then the framework's further
    //views: ITRF2008/2005/2000 as at today, UTM, the 13 plates)
    const QList<MapDatum::Display> all=MapDatum::displays();
    CHECK(all.size()==23);
    const QList<MapDatum::Display> ds=all.mid(0,6);
    CHECK(ds==QList<MapDatum::Display>({MapDatum::ShowNzgd2000,MapDatum::ShowNztm2000,MapDatum::ShowItrf2020Own,
                                        MapDatum::ShowItrf2020Today,MapDatum::ShowWgs84Today,MapDatum::ShowItrf2014Today}));
    QStringList keys;
    for(const MapDatum::Display d:all)
    {
        CHECK(MapDatum::display_of(MapDatum::display_key(d))==d);
        keys<<MapDatum::display_key(d);
    }
    CHECK(keys==MapSettings::datums());
    CHECK(keys.first()=="nzgd2000");
    CHECK(keys.mid(0,6)==QStringList({"nzgd2000","nztm2000","itrf2020-own","itrf2020-today","wgs84","itrf2014-today"}));
    CHECK(keys.mid(6,4)==QStringList({"itrf2008-today","itrf2005-today","itrf2000-today","utm"}));
    CHECK(keys.contains("plate-aust")&&keys.contains("plate-pcfc")&&keys.contains("plate-eura"));
    md.set_display(MapDatum::ShowNzgd2000,today);
    CHECK(md.display_name(MapDatum::ShowNztm2000)=="NZTM2000");
    CHECK(md.display_name(MapDatum::ShowItrf2020Own)=="ITRF2020 at its own epoch");
    CHECK(md.display_name(MapDatum::ShowItrf2020Today)=="ITRF2020 at 7 Dec 2026 UTC");
    CHECK(md.display_name(MapDatum::ShowWgs84Today)=="WGS84 now (as ITRF2020 at 7 Dec 2026 UTC)");
    CHECK(md.display_name(MapDatum::ShowItrf2014Today)=="ITRF2014 at 7 Dec 2026 UTC");
    //(as the lists and menus offer them)
    CHECK(md.choice_name(MapDatum::ShowNzgd2000)=="NZGD2000");
    CHECK(md.choice_name(MapDatum::ShowItrf2020Today)=="ITRF2020 as at today (7 Dec 2026 UTC)");
    CHECK(md.choice_name(MapDatum::ShowWgs84Today)=="WGS84 now (ITRF2020 as at today)");
    //(compared in: the default's, but ITRF2020 as at today for each one's own epoch)
    for(const MapDatum::Display d:ds)
    {
        md.set_display(d,today);
        CHECK(md.comparison()==((d==MapDatum::ShowItrf2020Own)?MapDatum::ShowItrf2020Today:d));
    }
    const double pl[3]={-36.8485,174.7622,50.0};
    const double ppp_t=gnss::datum_mjd(2026,12,6,12,0,0),fix_t=gnss::datum_mjd(2026,12,7,1,0,0),old_t=gnss::datum_mjd(2025,12,7,1,0,0);
    double x[3],la=0,lo=0,hh=0;
    gnss::nzgd2000_to_itrf2020(lib,pl,ppp_t,x);
    geodesy::ecef_to_lla(x[0],x[1],x[2],la,lo,hh);
    //NZTM2000: NZGD2000's latitudes and longitudes, its grid only in the text
    {
        md.set_display(MapDatum::ShowNzgd2000,today);
        const MapDatum::Placed a=md.place(MapDatum::Itrf2020,la,lo,hh,ppp_t,MapDatum::ShowNzgd2000);
        const MapDatum::Placed b=md.place(MapDatum::Itrf2020,la,lo,hh,ppp_t,MapDatum::ShowNztm2000);
        CHECK(a.in_datum&&b.in_datum&&(a.lat==b.lat)&&(a.lon==b.lon)&&(a.h==b.h));
        const MapDatum::Placed c=md.place(MapDatum::Nzgd2000,pl[0],pl[1],pl[2],qQNaN(),MapDatum::ShowNztm2000);
        CHECK(c.in_datum&&!c.moved&&(c.lat==pl[0]));
        double e=0,n=0;
        MapDatum::nztm_from_latlon(pl[0],pl[1],e,n);
        const QString t=md.coordinates_text(c,MapDatum::ShowNztm2000,qQNaN());
        CHECK(t==QString("N %1, E %2, %3 m (NZTM2000)").arg(n,0,'f',3).arg(e,0,'f',3).arg(pl[2],0,'f',3));
        CHECK(md.coordinates_text(b,MapDatum::ShowNztm2000,ppp_t).endsWith("(NZTM2000, from ITRF2020 at 6 Dec 2026 12:00 UTC)"));
    }
    //ITRF2020 at each one's own epoch: WGS84 and ITRF2020 as they are, an
    //NZGD2000 one put at its date (a survey point's: when it was marked)
    {
        md.set_display(MapDatum::ShowItrf2020Own,today);
        const MapDatum::Placed a=md.place(MapDatum::Itrf2020,la,lo,hh,ppp_t);
        CHECK(a.in_datum&&!a.moved&&(a.lat==la)&&(a.lon==lo));
        const MapDatum::Placed w=md.place(MapDatum::Wgs84,la,lo,hh,old_t);
        CHECK(w.in_datum&&!w.moved&&(w.lat==la));
        SurveyPoint rtk;
        rtk.datum="NZGD2000";
        rtk.mode=4;
        rtk.utc="2026-12-06T12:00:00Z";
        rtk.lat=pl[0];
        rtk.lon=pl[1];
        rtk.h=pl[2];
        const MapDatum::Placed r=md.place_shown(rtk);
        CHECK(r.in_datum&&r.moved&&(horizontal_m(r.lat,r.lon,la,lo)<1e-9)&&(std::fabs(r.h-hh)<1e-6));
        CHECK(md.coordinates_text(r,MapDatum::ShowItrf2020Own,MapDatum::epoch_of(rtk)).endsWith("(ITRF2020 at 6 Dec 2026 12:00 UTC, from NZGD2000)"));
        CHECK(md.coordinates_text(a,MapDatum::ShowItrf2020Own,ppp_t).endsWith("(ITRF2020 at 6 Dec 2026 12:00 UTC)"));
        //(compared in ITRF2020 as at today: the PPP result and the RTK point
        //one place there too)
        const MapDatum::Placed ac=md.place(MapDatum::Itrf2020,la,lo,hh,ppp_t,md.comparison());
        const MapDatum::Placed rc=md.place(rtk);
        CHECK(ac.in_datum&&rc.in_datum&&(horizontal_m(ac.lat,ac.lon,rc.lat,rc.lon)<1e-6));
    }
    //WGS84 now: ITRF2020 as at today, to the last bit
    {
        md.set_display(MapDatum::ShowWgs84Today,today);
        for(const MapDatum::Frame f:{MapDatum::Wgs84,MapDatum::Itrf2020,MapDatum::Nzgd2000})
        {
            const MapDatum::Placed a=md.place(f,la,lo,hh,old_t,MapDatum::ShowWgs84Today);
            const MapDatum::Placed b=md.place(f,la,lo,hh,old_t,MapDatum::ShowItrf2020Today);
            CHECK(a.in_datum&&b.in_datum&&(a.lat==b.lat)&&(a.lon==b.lon)&&(a.h==b.h));
        }
        const MapDatum::Placed c=md.place(MapDatum::Nzgd2000,pl[0],pl[1],pl[2],qQNaN());
        CHECK(md.coordinates_text(c,MapDatum::ShowWgs84Today,qQNaN()).endsWith("(WGS84 at 7 Dec 2026 UTC (as ITRF2020), from NZGD2000)"));
    }
    //ITRF2014 as at today: ITRF2020 as at today, then IERS's ITRF2020 to
    //ITRF2014 (X' = X + T + D X; at 2015.0 T = -1.4, -0.9, 1.4 mm, D = -0.42
    //ppb, its rates 0.0, -0.1, 0.2 mm and 0 ppb a year; no rotations)
    {
        md.set_display(MapDatum::ShowItrf2014Today,today);
        const double dt=gnss::datum_decimal_year(today)-2015.0;
        const double T[3]={-1.4e-3,(-0.9-0.1*dt)*1e-3,(1.4+0.2*dt)*1e-3},D=-0.42e-9;
        auto iers=[&](const double x20[3],double x14[3]){for(int i=0;i<3;i++)x14[i]=x20[i]+T[i]+D*x20[i];};
        double worst=0,size=0;
        //(a fix of today: ITRF2020 today as it is; an NZGD2000 point and a
        //PPP result of yesterday: put in ITRF2020 today first)
        double x20[3],xn[3],xp[3];
        geodesy::lla_to_ecef(la,lo,hh,x20[0],x20[1],x20[2]);
        CHECK(gnss::nzgd2000_to_itrf2020(lib,pl,today,xn));
        CHECK(gnss::itrf2020_move(lib,x20,ppp_t,today,xp));
        struct C {MapDatum::Frame f;double lat,lon,h,mjd;const double *want20;};
        const C cases[]={{MapDatum::Wgs84,la,lo,hh,today-0.3,x20},{MapDatum::Nzgd2000,pl[0],pl[1],pl[2],qQNaN(),xn},
                         {MapDatum::Itrf2020,la,lo,hh,ppp_t,xp}};
        for(const C &c:cases)
        {
            const MapDatum::Placed p=md.place(c.f,c.lat,c.lon,c.h,c.mjd);
            CHECK(p.in_datum&&p.moved);
            double got[3],want[3];
            geodesy::lla_to_ecef(p.lat,p.lon,p.h,got[0],got[1],got[2]);
            iers(c.want20,want);
            worst=std::max(worst,std::sqrt(std::pow(got[0]-want[0],2)+std::pow(got[1]-want[1],2)+std::pow(got[2]-want[2],2)));
            size=std::max(size,std::sqrt(std::pow(want[0]-c.want20[0],2)+std::pow(want[1]-c.want20[1],2)+std::pow(want[2]-c.want20[2],2)));
            CHECK(md.coordinates_text(p,MapDatum::ShowItrf2014Today,c.mjd).contains("(ITRF2014 at 7 Dec 2026 UTC, from "));
        }
        std::printf("ITRF2014 as at today: %.3g mm from IERS's own ITRF2020 to ITRF2014 (a shift of %.1f mm)\n",worst*1e3,size*1e3);
        CHECK(worst<1e-5);
        CHECK((size>1e-3)&&(size<1e-2));
    }
    //the labels: NZGD2000's epoch-free, one converted from a dated position
    //saying so; ITRF2020's and WGS84's with their epochs; as measured, why
    {
        md.set_display(MapDatum::ShowNzgd2000,today);
        const MapDatum::Placed n=md.place(MapDatum::Nzgd2000,pl[0],pl[1],pl[2],qQNaN());
        CHECK(md.coordinates_text(n,MapDatum::ShowNzgd2000,qQNaN())==QString("%1, %2, %3 m (NZGD2000)").arg(pl[0],0,'f',9).arg(pl[1],0,'f',9).arg(pl[2],0,'f',3));
        const MapDatum::Placed p=md.place(MapDatum::Itrf2020,la,lo,hh,ppp_t);
        CHECK(md.coordinates_text(p,MapDatum::ShowNzgd2000,ppp_t).endsWith("(NZGD2000, from ITRF2020 at 6 Dec 2026 12:00 UTC)"));
        const MapDatum::Placed w=md.place(MapDatum::Wgs84,la,lo,hh,fix_t);
        CHECK(md.datum_label(w,MapDatum::ShowNzgd2000,fix_t)=="NZGD2000, from WGS84 at 7 Dec 2026 01:00 UTC");
        const MapDatum::Placed far=md.place(MapDatum::Wgs84,51.5,-0.1,50,fix_t);
        CHECK(md.datum_label(far,MapDatum::ShowNzgd2000,fix_t)=="WGS84 at 7 Dec 2026 01:00 UTC, as measured: outside LINZ's deformation model");
        MapDatum::Placed rtk=md.place(MapDatum::AsMeasured,pl[0],pl[1],pl[2],fix_t);
        rtk.base="BASE1";
        CHECK(md.datum_label(rtk,MapDatum::ShowNzgd2000,fix_t)=="base BASE1's datum, as measured: its datum isn't known");
        md.set_display(MapDatum::ShowItrf2020Today,today);
        const MapDatum::Placed t=md.place(MapDatum::Wgs84,la,lo,hh,fix_t);
        CHECK(md.datum_label(t,MapDatum::ShowItrf2020Today,fix_t)=="ITRF2020 at 7 Dec 2026 UTC");
        const MapDatum::Placed o=md.place(MapDatum::Wgs84,la,lo,hh,old_t);
        CHECK(md.datum_label(o,MapDatum::ShowItrf2020Today,old_t)=="ITRF2020 at 7 Dec 2026 UTC, from WGS84 at 7 Dec 2025 01:00 UTC");
    }
    //a survey point's own choice: shown in it, the default otherwise
    {
        md.set_display(MapDatum::ShowNzgd2000,today);
        SurveyPoint sp;
        sp.datum="ITRF2020";
        sp.epoch="2026-12-06T12:00:00Z";
        sp.lat=la;
        sp.lon=lo;
        sp.h=hh;
        CHECK(md.shown(sp)==MapDatum::ShowNzgd2000);
        sp.show_datum="itrf2020-own";
        CHECK(md.shown(sp)==MapDatum::ShowItrf2020Own);
        const MapDatum::Placed s=md.place_shown(sp);
        CHECK(s.in_datum&&!s.moved&&(s.lat==la));
        //(compared in the default's all the same)
        const MapDatum::Placed c=md.place(sp);
        CHECK(c.in_datum&&c.moved&&(horizontal_m(c.lat,c.lon,pl[0],pl[1])<1e-6));
    }
    std::printf("the default datums: NZTM2000, ITRF2020 at each one's own epoch, WGS84 now, ITRF2014, a point's own and the labels: ok\n");
}

//a survey point's datum kept: its own choice of datum to be shown in (kept
//in points.json), and the datum it was measured in set again (its
//coordinates kept, what they mean changed, said in its note)
static void test_point_datums()
{
    const QString name="Datum test point";
    auto row=[&](const SurveyPoints &s){for(int i=0;i<s.list().size();i++)if(s.list().at(i).name==name)return i;return -1;};
    {
        SurveyPoints a;
        SurveyPoint p;
        p.name=name;
        p.datum="WGS84";
        p.utc="2025-12-07T01:00:00Z";
        p.mode=1;
        p.lat=-41.1234567;
        p.lon=175.1234567;
        p.h=30;
        a.add(p);
        CHECK(row(a)>=0);
        a.set_show_datum(row(a),"nztm2000");
    }
    {
        SurveyPoints b;
        const int r=row(b);
        CHECK(r>=0);
        if(r<0)return;
        CHECK(b.list().at(r).show_datum=="nztm2000");
        MapDatum md;
        md.set_display(MapDatum::ShowItrf2020Today,gnss::datum_mjd(2026,12,7,12,0,0));
        CHECK(md.shown(b.list().at(r))==MapDatum::ShowNztm2000);
        b.set_show_datum(r,QString());
        CHECK(md.shown(b.list().at(r))==MapDatum::ShowItrf2020Today);
        //(relabelled: the coordinates as they were, read in NZGD2000 now)
        b.set_measured_datum(r,"NZGD2000",QString());
        const SurveyPoint q=b.list().at(r);
        CHECK((q.lat==-41.1234567)&&(q.lon==175.1234567)&&(q.h==30)&&(q.datum=="NZGD2000")&&q.epoch.isEmpty());
        CHECK(q.datum_epoch_text()=="NZGD2000");
        CHECK(q.note.startsWith("measured datum set to NZGD2000 on ")&&q.note.endsWith(", was WGS84 at 7 Dec 2025 01:00 UTC"));
        md.set_display(MapDatum::ShowNzgd2000,gnss::datum_mjd(2026,12,7,12,0,0));
        const MapDatum::Placed pq=md.place(q);
        CHECK(pq.in_datum&&!pq.moved&&(pq.lat==q.lat));
        b.set_measured_datum(r,"ITRF2020","2026-12-06T12:00:00Z");
    }
    {
        SurveyPoints c;
        const int r=row(c);
        CHECK((r>=0)&&(c.list().at(r).datum=="ITRF2020")&&(c.list().at(r).datum_epoch_text()=="ITRF2020 at 6 Dec 2026 12:00 UTC"));
        if(r>=0)CHECK(c.list().at(r).note.count("measured datum set to")==2);
        if(r>=0)c.remove({r});
    }
    std::printf("a point's datum to be shown in kept, and the datum it was measured in set again: ok\n");
}

//a point's datum menu (its right click, on the map and the Points tab): Show
//in the default and the six, its choice kept; Copy coordinates in each,
//labelled, onto the clipboard; Set the datum this point was measured in...
static void test_menus()
{
    MapDatum *md=MapDatum::shared();
    md->set_display(MapDatum::ShowNzgd2000,gnss::datum_mjd(2026,12,7,12,0,0));
    const QString name="Menu test point";
    SurveyPoints pts;
    SurveyPoint p;
    p.name=name;
    p.datum="NZGD2000";
    p.mode=4;
    p.utc="2026-12-06T12:00:00Z";
    p.lat=-36.8485;
    p.lon=174.7622;
    p.h=50.0;
    p.h_msl=16.0;
    pts.add(p);
    int r=-1;
    for(int i=0;i<pts.list().size();i++)if(pts.list().at(i).name==name)r=i;
    CHECK(r>=0);
    if(r<0)return;
    QWidget parent;
    QMenu m;
    add_datum_actions(&m,&pts,r,&parent);
    QMenu *show=nullptr,*copy=nullptr;
    QAction *set=nullptr;
    for(QAction *a:m.actions())
    {
        if(a->menu()&&(a->text()=="Show in"))show=a->menu();
        if(a->menu()&&(a->text()=="Copy coordinates in"))copy=a->menu();
        if(a->text()=="Set the datum this point was measured in...")set=a;
    }
    CHECK(show&&copy&&set);
    if(!show||!copy||!set)return;
    //(the framework's views: the default, New Zealand's six, ITRF2008,
    //ITRF2005 and ITRF2000 as at today, UTM, and the plates in a submenu,
    //every one enabled for a point in New Zealand)
    int flat=0,plates=0;
    for(const MapDatum::Display d:MapDatum::displays())((MapDatum::group_of(d)=="plates")?plates:flat)++;
    CHECK((flat==10)&&(plates==13));
    QStringList st;
    QMenu *show_plates=nullptr;
    for(QAction *a:show->actions())
    {
        if(a->isSeparator())continue;
        if(a->menu())show_plates=a->menu();
        else st<<a->text();
        CHECK(a->isEnabled());
    }
    CHECK((st.size()==1+flat)&&(st.value(0)=="Use the default (NZGD2000)")&&show->actions().value(0)->isChecked());
    CHECK(show_plates&&(show_plates->actions().size()==plates));
    if(show_plates)for(QAction *a:show_plates->actions())CHECK(a->isEnabled()&&a->text().startsWith("ITRF2020 fixed to the "));
    for(QAction *a:show->actions())if(a->text().startsWith("NZTM2000"))a->trigger();
    CHECK(pts.list().at(r).show_datum=="nztm2000");
    QStringList ct;
    for(QAction *a:copy->actions())if(!a->menu())ct<<a->toolTip();
    CHECK(ct.size()==flat);
    CHECK(ct.value(0)==QString("%1: %2, %3, %4 m (NZGD2000)").arg(name).arg(p.lat,0,'f',9).arg(p.lon,0,'f',9).arg(p.h,0,'f',3));
    CHECK(ct.value(1).startsWith(name+": N ")&&ct.value(1).endsWith("(NZTM2000)"));
    CHECK(ct.value(2).endsWith("(ITRF2020 at 6 Dec 2026 12:00 UTC, from NZGD2000)"));
    CHECK(ct.value(3).endsWith("(ITRF2020 at 7 Dec 2026 UTC, from NZGD2000)"));
    copy->actions().value(0)->trigger();
    if(QGuiApplication::clipboard())CHECK(QGuiApplication::clipboard()->text()==ct.value(0));
    pts.remove({r});
    std::printf("a point's datum menu: Show in (the default and six), Copy coordinates in six, Set the datum it was measured in: ok\n");
}

//the datum framework's further views (src/gnss/datums.h): region-tested in
//the lists (New Zealand's alone greyed for a point in Sydney, with the
//reason; UTM refused past 84 N); ITRF2008 as at today the framework's
//Helmert of ITRF2020 as at today; a plate-fixed frame outside New Zealand
//straight from a fix's own epoch, inside it through ITRF2020 as at today;
//UTM's northing and easting with its zone in the label
static void test_framework_views()
{
    MapDatum *md=MapDatum::shared();
    const double today=gnss::datum_mjd(2026,12,7,12,0,0);
    md->set_display(MapDatum::ShowNzgd2000,today);
    const MapDatum::Display d08=MapDatum::display_of("itrf2008-today"),utm=MapDatum::display_of("utm");
    const MapDatum::Display aust=MapDatum::display_of("plate-aust"),pcfc=MapDatum::display_of("plate-pcfc");
    CHECK((int)d08>=6&&(int)utm>=6&&(int)aust>=6&&(MapDatum::display_key(aust)=="plate-aust"));
    CHECK(MapDatum::grid_display(utm)&&MapDatum::grid_display(MapDatum::ShowNztm2000)&&!MapDatum::grid_display(d08));
    CHECK(MapDatum::group_of(aust)=="plates"&&MapDatum::group_of(d08).isEmpty());
    //(the region test: Sydney, Wellington, the north of Greenland)
    QString why;
    CHECK(!MapDatum::available(MapDatum::ShowNzgd2000,-33.8688,151.2093,&why)&&why.contains("New Zealand"));
    CHECK(!MapDatum::available(MapDatum::ShowNztm2000,-33.8688,151.2093));
    CHECK(MapDatum::available(MapDatum::ShowNzgd2000,-41.2866,174.7756)&&MapDatum::available(MapDatum::ShowNzgd2000,-44.0,-176.5));
    for(const MapDatum::Display d:{MapDatum::ShowItrf2020Own,MapDatum::ShowItrf2020Today,MapDatum::ShowWgs84Today,
                                   MapDatum::ShowItrf2014Today,d08,utm,aust})
        CHECK(MapDatum::available(d,-33.8688,151.2093));
    why.clear();
    CHECK(!MapDatum::available(utm,85.0,-30.0,&why)&&why.contains("84 N"));
    //(a point in Sydney: its menus grey New Zealand's two, the reason
    //their tooltip)
    {
        SurveyPoints pts;
        SurveyPoint p;
        p.name="Framework test point";
        p.datum="WGS84";
        p.mode=1;
        p.utc="2026-12-07T12:00:00Z";
        p.lat=-33.8688;
        p.lon=151.2093;
        p.h=40.0;
        pts.add(p);
        int r=-1;
        for(int i=0;i<pts.list().size();i++)if(pts.list().at(i).name==p.name)r=i;
        CHECK(r>=0);
        if(r>=0)
        {
            QWidget parent;
            QMenu m;
            add_datum_actions(&m,&pts,r,&parent);
            QMenu *show=nullptr;
            for(QAction *a:m.actions())if(a->menu()&&(a->text()=="Show in"))show=a->menu();
            CHECK(show!=nullptr);
            int greyed=0,enabled=0;
            if(show)
                for(QAction *a:show->actions())
                {
                    if(a->isSeparator()||a->menu())continue;
                    if(!a->isEnabled())
                    {
                        greyed++;
                        CHECK((a->text().startsWith("NZGD2000")||a->text().startsWith("NZTM2000"))&&a->toolTip().contains("New Zealand"));
                    }
                    else enabled++;
                }
            CHECK((greyed==2)&&(enabled==9));
            pts.remove({r});
        }
    }
    //(ITRF2008 as at today: an ITRF2020 position of today, by IERS's row)
    {
        const double la=-33.8688,lo=151.2093,hh=40.0;
        const MapDatum::Placed q=md->place(MapDatum::Itrf2020,la,lo,hh,today,d08);
        double x[3],x08[3],ela=0,elo=0,eh=0;
        geodesy::lla_to_ecef(la,lo,hh,x[0],x[1],x[2]);
        gnss::helmert_apply(*gnss::helmert_set("iers:itrf2020>itrf2008"),1.0,x,gnss::datum_decimal_year(today),x08);
        geodesy::ecef_to_lla(x08[0],x08[1],x08[2],ela,elo,eh);
        CHECK(q.in_datum&&q.moved&&(std::fabs(q.lat-ela)<1e-12)&&(std::fabs(q.lon-elo)<1e-12)&&(std::fabs(q.h-eh)<1e-6));
        CHECK(md->datum_label(q,d08,today).startsWith("ITRF2008 at 7 Dec 2026 UTC, from ITRF2020"));
        //(a year-old fix outside New Zealand can't be brought to today)
        const MapDatum::Placed o=md->place(MapDatum::Wgs84,la,lo,hh,today-365,d08);
        CHECK(!o.in_datum&&!o.note.isEmpty());
    }
    //(the Australian plate at 2020.0, from Sydney: a fix of 2025 fixed by
    //the plate's motion over its own five years; its tooltip says rigid)
    {
        const double la=-33.8688,lo=151.2093,hh=40.0,t=gnss::datum_mjd(2025,1,1,0,0,0);
        const MapDatum::Placed q=md->place(MapDatum::Wgs84,la,lo,hh,t,aust);
        double x[3],xf[3],ela=0,elo=0,eh=0;
        geodesy::lla_to_ecef(la,lo,hh,x[0],x[1],x[2]);
        gnss::pmm_fix(*gnss::pmm_plate("AUST"),x,gnss::datum_decimal_year(t),2020.0,xf);
        geodesy::ecef_to_lla(xf[0],xf[1],xf[2],ela,elo,eh);
        const double moved=std::hypot(q.de,q.dn);
        CHECK(q.in_datum&&q.moved&&(std::fabs(q.lat-ela)<1e-12)&&(std::fabs(q.lon-elo)<1e-12));
        //(Sydney moves about 5.7 cm a year north-north-east: about 29 cm in
        //five years, taken off)
        CHECK((moved>0.25)&&(moved<0.33)&&(q.dn<0));
        CHECK(md->how(q,t,aust).contains("rigid plate assumed"));
        CHECK(md->datum_label(q,aust,t).contains("Australian plate")&&md->datum_label(q,aust,t).contains("rigid plate assumed"));
        //(the Pacific plate's frame for the same fix: the plates' motions
        //differ by cm a year)
        const MapDatum::Placed qp=md->place(MapDatum::Wgs84,la,lo,hh,t,pcfc);
        CHECK(qp.in_datum&&(std::hypot(qp.de-q.de,qp.dn-q.dn)>0.1));
    }
    //(WGS84 now in UTM: a fix of today in Sydney, zone 56S, PROJ's numbers)
    {
        const double la=-33.8688,lo=151.2093;
        const MapDatum::Placed q=md->place(MapDatum::Wgs84,la,lo,40.0,today,utm);
        const QString t=md->coordinates_text(q,utm,today,9);
        CHECK(q.in_datum&&!q.moved);
        CHECK(t.startsWith("N 6250948.345, E 334368.634")&&t.contains("UTM zone 56S"));
        //(the status bar in UTM: the same fix's northing and easting, its
        //zone in the label)
        md->set_display(utm,today);
        Snapshot s;
        s.t=100;
        s.utc="2026-12-07T12:00:00Z";
        s.fix.ok=true;
        s.fix.lat=la;
        s.fix.lon=lo;
        s.fix.height=40.0;
        s.fix.height_msl=40.0-gnss::geoid_height_egm96(la,lo);
        const QStringList w=StatusPanel::position_text(s).split("  ");
        CHECK((w.value(0)=="N 6250948.3")&&(w.value(1)=="E 334368.6")&&(w.value(2)=="WGS84 now in UTM zone 56S"));
        //(the RTK tab's rows, the Navigate tab's and the Points table's
        //northing and easting say the zone grid_xy gives: until 8 Dec they
        //were "N 6250948.35" alone, which means nothing without it)
        double ue=0,un=0;
        QString uz;
        CHECK(MapDatum::grid_xy(utm,q.lat,q.lon,ue,un,&uz)&&(uz=="56S"));
        auto texts=[](const QWidget &wd){QStringList t;for(QLabel *l:wd.findChildren<QLabel*>())t<<l->text();return t;};
        {
            //(RTK on, nothing solved yet: the RTK tab shows the fix's position)
            RtkTab rt;
            Snapshot rs=s;
            rs.rtk.have=true;
            rs.rtk.mode="none";
            rt.update_from(rs);
            const QStringList t=texts(rt);
            CHECK(t.contains("Northing (56S)")&&t.contains("Easting (56S)")&&t.contains(QString("%1 m").arg(un,0,'f',2)));
        }
        QTemporaryDir pd;
        SurveyPoints pts(nullptr,pd.path()+"/points.json");
        {
            NavTab nav(&pts);
            nav.update_from(s);
            const QStringList t=texts(nav);
            CHECK(t.contains(QString("56S N %1 m").arg(un,0,'f',2))&&t.contains(QString("56S E %1 m").arg(ue,0,'f',2)));
        }
        {
            SurveyPoint p;
            p.name="Sydney";
            p.datum="WGS84";
            p.utc="2026-12-07T12:00:00Z";
            p.mode=1;
            p.lat=la;
            p.lon=lo;
            p.h=40.0;
            pts.add(p);
            PointsTab pt(&pts);
            QTableWidget *tw=pt.findChild<QTableWidget*>();
            bool north=false,east=false;
            for(int r=0;tw&&(r<tw->rowCount());r++)
                for(int c=0;c<tw->columnCount();c++)
                {
                    const QTableWidgetItem *it=tw->item(r,c);
                    if(!it)continue;
                    if(it->text().startsWith("56S N 62509"))north=true;
                    if(it->text().startsWith("56S E 3343"))east=true;
                }
            CHECK(north&&east);
        }
    }
    md->set_display(MapDatum::ShowNzgd2000,today);
    std::printf("the framework's views: New Zealand's two greyed in Sydney, UTM past 84 N refused; ITRF2008 as at today, the "
                "Australian and Pacific plates' frames and UTM zone 56S as the library has them, the status bar in UTM: ok\n");
}

//(a geoid in LINZ's Sideris text, as the survey test writes: 25 to 60 S, 160
//to 190 E every degree, N = 10 + 0.1 (lon - 170) - 0.05 (lat + 40), which the
//grid's bilinear interpolation gives exactly)
static double small_geoid_n(double lat,double lon)
{
    return 10+0.1*(lon-170)-0.05*(lat+40);
}

static QString small_geoid(const QString &dir)
{
    QByteArray t="36 31 -25.0 160.0 60.0 60.0\n";
    for(int r=0;r<36;r++)
    {
        for(int c=0;c<31;c++)t+=QByteArray::number(small_geoid_n(-25.0-r,160.0+c),'f',4)+" ";
        t+="\n";
    }
    const QString f=dir+"/geoid/test_geoid.sid";
    write_file(f,t);
    return f;
}

//the status bar's position (statuspanel.h) and the RTK tab's: in the default
//datum, put there from its own exactly as the map puts it (the fix's WGS84 at
//its time, RTK's its base's NZGD2000), labelled "NZGD2000 (from WGS84 at
//21:30:05)"; NZTM2000's northing and easting; ITRF2020 as at today; heights
//above sea level NZVD2016 on the small geoid, EGM96 outside it; as measured,
//said, outside the model, without it and from a base whose datum isn't known;
//as measured in the tooltip; the panel's own label
//(a text as it should be: said when it isn't)
static void same_text(const QString &got,const QString &want,int line)
{
    if(got==want)return;
    std::fprintf(stderr,"FAIL %s:%d: got \"%s\", want \"%s\"\n",__FILE__,line,qPrintable(got),qPrintable(want));
    ++failures;
}
#define SAME(a,b) same_text((a),(b),__LINE__)

//(the times shown (the user, 9 Dec 2026: "UTC is the standard"; "any local
//time should be in brackets"): every time in UTC first, "UTC" after it;
//Settings, Map's "Also show local time" (off by default) puts the local time
//in brackets after it, never alone or first: the status bar, the log, the
//State tab, the points, the datums' epochs (the RTK tab's, the map's popups,
//the PPP tab's), the plots' axes (UTC). New Zealand's zone given, so the
//words don't depend on the computer's. What's stored keeps its own: the
//points' UTC. Until 9 Dec midday "Show times in" local time (the default) or
//UTC: a saved local time is read as local time in brackets)
static void test_times()
{
    TimeShown::set_local_zone(QTimeZone("Pacific/Auckland"));
    const QDateTime summer(QDate(2026,12,7),QTime(21,30,5),QTimeZone::utc());//(10:30:05 NZDT, 8 Dec)
    const QDateTime winter(QDate(2026,7,1),QTime(0,0,0),QTimeZone::utc());   //(12:00 NZST)
    //(nothing saved: UTC alone, the default)
    QSettings().remove(TimeShown::key);
    QSettings().remove(TimeShown::old_key);
    TimeShown::load();
    CHECK(!TimeShown::local_too()&&!MapSettings::load().local_too);
    SAME(TimeShown::time(summer),"21:30:05 UTC");
    SAME(TimeShown::date_time(summer),"7 Dec 2026 21:30:05 UTC");
    SAME(TimeShown::time(winter,false),"00:00 UTC");
    SAME(TimeShown::range(summer,summer.addSecs(3600)),QString::fromUtf8("21:30–22:30 UTC"));
    //(a span across a UTC midnight: both ends dated; a whole GPS day's
    //epochs, 23:59:42 to 23:59:12 UTC, cut alike to read 24 h)
    {
        const QDateTime a(QDate(2026,12,5),QTime(23,59,42),QTimeZone::utc()),b(QDate(2026,12,6),QTime(23,59,12),QTimeZone::utc());
        SAME(TimeShown::range(a,b),QString::fromUtf8("5 Dec 23:59 – 6 Dec 23:59 UTC"));
        SAME(TimeShown::range(a,b,true),QString::fromUtf8("5 Dec 23:59:42 – 6 Dec 23:59:12 UTC"));
        CHECK(timescan::breaks(TimeShown::range(a,b),{"NZDT"}).isEmpty());
    }
    SAME(TimeShown::local_label(summer),"NZDT");
    SAME(TimeShown::offset_text(summer),"UTC+13");
    SAME(TimeShown::offset_text(winter),"UTC+12");
    //(a tooltip's both, whatever's chosen: local in brackets after UTC)
    SAME(TimeShown::both(summer,"d MMM yyyy HH:mm:ss"),"7 Dec 2026 21:30:05 UTC (8 Dec 2026 10:30:05 NZDT, UTC+13)");
    CHECK(TimeShown::local_choice_text().startsWith("Also show local time, in brackets after UTC (NZ")&&
          TimeShown::local_choice_text().contains(", UTC+1"));
    SAME(TimeShown::from_utc_iso("2026-12-07T21:30:05.2Z").toUTC().toString(Qt::ISODate),"2026-12-07T21:30:05Z");
    CHECK(!TimeShown::from_utc_iso("not a time").isValid());
    //(the earlier "Show times in": local time saved reads as local time in
    //brackets, and OK keeps it under the new key alone; UTC saved, off)
    {
        QSettings().setValue(TimeShown::old_key,"local");
        TimeShown::load();
        CHECK(TimeShown::local_too()&&MapSettings::load().local_too);
        MapSettings::load().save();
        CHECK(QSettings().value(TimeShown::key).toBool()&&!QSettings().contains(TimeShown::old_key));
        QSettings().remove(TimeShown::key);
        QSettings().setValue(TimeShown::old_key,"utc");
        TimeShown::load();
        CHECK(!TimeShown::local_too()&&!MapSettings::load().local_too);
        QSettings().remove(TimeShown::old_key);
    }
    //(local time chosen: in brackets after UTC, its own day when the UTC
    //time has one; saved and read back)
    TimeShown::set_local_too(true);
    SAME(TimeShown::time(summer),"21:30:05 UTC (10:30:05 NZDT)");
    SAME(TimeShown::date_time(summer,false),"7 Dec 2026 21:30 UTC (8 Dec 10:30 NZDT)");
    SAME(TimeShown::time(winter,false),"00:00 UTC (12:00 NZST)");
    SAME(TimeShown::range(summer,summer.addSecs(3600)),QString::fromUtf8("21:30–22:30 UTC (10:30–11:30 NZDT)"));
    //(the local bracket dated by its own days when it crosses its midnight)
    {
        const QDateTime a(QDate(2026,12,5),QTime(23,59,42),QTimeZone::utc()),b(QDate(2026,12,6),QTime(23,59,12),QTimeZone::utc());
        SAME(TimeShown::range(a,b),QString::fromUtf8("5 Dec 23:59 – 6 Dec 23:59 UTC (6 Dec 12:59 – 7 Dec 12:59 NZDT)"));
        SAME(TimeShown::range(a.addSecs(9*3600),a.addSecs(15*3600)),QString::fromUtf8("08:59–14:59 UTC (6 Dec 21:59 – 7 Dec 03:59 NZDT)"));
        CHECK(timescan::breaks(TimeShown::range(a,b),{"NZDT"}).isEmpty());
    }
    SAME(TimeShown::utc_text(summer,"HH:mm"),"21:30 UTC");
    {
        MapSettings m=MapSettings::load();
        m.local_too=true;
        m.save();
        TimeShown::set_local_too(false);
        TimeShown::load();
        CHECK(TimeShown::local_too()&&MapSettings::load().local_too&&QSettings().value(TimeShown::key).toBool());
        m.local_too=false;
        m.save();
        TimeShown::load();
        CHECK(!TimeShown::local_too());
        TimeShown::set_local_too(true);
    }
    //(a zone whose short name is a number, and one 5:45 off UTC: its offset)
    TimeShown::set_local_zone(QTimeZone("America/Sao_Paulo"));
    SAME(TimeShown::local_label(summer),"UTC-3");
    SAME(TimeShown::time(summer,false),"21:30 UTC (18:30 UTC-3)");
    TimeShown::set_local_zone(QTimeZone("Asia/Kathmandu"));
    SAME(TimeShown::local_label(summer),"UTC+5:45");
    SAME(TimeShown::time(summer,false),"21:30 UTC (03:15 UTC+5:45)");
    TimeShown::set_local_zone(QTimeZone("Pacific/Auckland"));
    //(the datums' epochs, as the RTK tab, the map's popups and the PPP tab
    //say them; a date alone stays UTC's day; a kept note's UTC alone)
    SAME(MapDatum::mjd_text(gnss::datum_mjd(2026,12,6,12,0,0)),"6 Dec 2026 12:00 UTC (7 Dec 01:00 NZDT)");
    SAME(MapDatum::mjd_text(gnss::datum_mjd(2026,12,6,12,0,0),true,true),"6 Dec 2026 12:00 UTC");
    SAME(MapDatum::mjd_text(gnss::datum_mjd(2026,12,6,12,0,0),false),"6 Dec 2026 UTC");
    //(a UTC time read as UTC whatever the computer's zone: 02:30 UTC on 27
    //Sep 2026 is in the hour New Zealand's daylight saving skips (02:00 to
    //03:00 local), which read as local time first was moved an hour or lost
    //(the receiver's time on the status bar, the points', the PPP data's
    //span); the computer's zone New Zealand's for it)
    {
#ifndef Q_OS_WIN
        const QByteArray tz_was=qgetenv("TZ");
        const bool had_tz=qEnvironmentVariableIsSet("TZ");
        qputenv("TZ","Pacific/Auckland");
        tzset();
#endif
        const QDateTime gap_local=QDateTime::fromString("2026-09-27T02:30:00","yyyy-MM-ddTHH:mm:ss");
        std::printf("02:30 on 27 Sep 2026 read as local time (New Zealand's), the old way: %s\n",
                    gap_local.isValid()?qPrintable(gap_local.toString("HH:mm")):"invalid (lost)");
        //(compared as UTC's ISO text, "2026-09-27T02:30:00Z")
        auto iso=[](const QDateTime &t){return t.isValid()?t.toUTC().toString(Qt::ISODate):QString("invalid");};
        const QDateTime want(QDate(2026,9,27),QTime(2,30),QTimeZone::utc());
        SAME(iso(want),QString("2026-09-27T02:30:00Z"));
        SAME(iso(TimeShown::from_utc_iso("2026-09-27T02:30:00.4Z")),iso(want));
        SAME(iso(TimeShown::from_utc_iso("2026-09-27T02:30:00")),iso(want));
        CHECK(!TimeShown::from_utc_iso("2026-09-27 02:30:00").isValid()&&!TimeShown::from_utc_iso("2026-13-27T02:30:00").isValid());
        //(a PPP result's data span and run times in that hour, as gnss_ppp
        //writes them, zone-less)
        pppjob::Result r;
        QString err;
        const QByteArray json=R"({"solution":{"xyz":[-5088000.0,466000.0,-3804000.0],"sigma_enu":[0.01,0.01,0.02],"date":"2026-09-27"},
            "extra":{"first_epoch":"2026-09-27T02:30:00","last_epoch":"2026-09-27T05:00:00",
                     "nrt":{"observed_until":"2026-09-27T02:45:00","data_last_epoch":"2026-09-27T05:00:00"}}})";
        if(pppjob::parse_result(json,r,err))
        {
            SAME(iso(r.first_epoch),iso(want));
            SAME(iso(r.nrt_observed_until),QString("2026-09-27T02:45:00Z"));
        }
        else
        {
            std::printf("  (the PPP result didn't parse: %s)\n",qPrintable(err));
            CHECK(false);
        }
#ifndef Q_OS_WIN
        if(had_tz)qputenv("TZ",tz_was);
        else qunsetenv("TZ");
        tzset();
#endif
    }
    //(a point: when it was marked, and its datum's date; its UTC kept as it
    //was)
    {
        SurveyPoint p;
        p.utc="2026-12-07T21:30:05Z";
        p.datum="WGS84";
        p.mode=1;
        p.n=10;
        p.seconds=10;
        SAME(p.shown_time(),"7 Dec 2026 21:30:05 UTC (8 Dec 10:30:05 NZDT)");
        SAME(p.datum_epoch_text(),"WGS84 at 7 Dec 2026 21:30 UTC (8 Dec 10:30 NZDT)");
        SAME(p.datum_epoch_text(true),"WGS84 at 7 Dec 2026 21:30 UTC");
        TimeShown::set_local_too(false);
        SAME(p.shown_time(),"7 Dec 2026 21:30:05 UTC");
        SAME(p.datum_epoch_text(),"WGS84 at 7 Dec 2026 21:30 UTC");
        TimeShown::set_local_too(true);
        SAME(p.utc,"2026-12-07T21:30:05Z");
    }
    //(the status bar's time, both in its tooltip, local in brackets)
    {
        StatusPanel panel;
        panel.resize(1600,30);
        panel.set_connected(true,"the test");
        Snapshot s;
        s.t=10;
        s.utc="2026-12-07T21:30:05.2Z";
        panel.update_from(s);
        QLabel *u=panel.findChild<QLabel *>("status_time");
        CHECK(u);
        if(u)
        {
            SAME(u->text(),"21:30:05 UTC (10:30:05 NZDT)");
            CHECK(u->toolTip().contains("7 Dec 2026 21:30:05 UTC (8 Dec 2026 10:30:05 NZDT, UTC+13)"));
            TimeShown::set_local_too(false);
            panel.update_from(s);
            SAME(u->text(),"21:30:05 UTC");
            CHECK(u->toolTip().contains("7 Dec 2026 21:30:05 UTC (8 Dec 2026 10:30:05 NZDT, UTC+13)"));
            TimeShown::set_local_too(true);
        }
        //(a fix that can't be put in the default datum: its time, UTC first)
        MapDatum *md=MapDatum::shared();
        QString err;
        md->use_model(QString(),err);
        md->set_display(MapDatum::ShowNzgd2000,gnss::datum_mjd(2026,12,7,12,0,0));
        s.fix.ok=true;
        s.fix.lat=-41.2888;
        s.fix.lon=174.7770;
        s.fix.height=32.0;
        SAME(StatusPanel::position_text(s).split("  ").value(2),"WGS84 at 21:30:05 UTC (10:30:05 NZDT) as measured (no deformation model)");
        TimeShown::set_local_too(false);
        SAME(StatusPanel::position_text(s).split("  ").value(2),"WGS84 at 21:30:05 UTC as measured (no deformation model)");
        TimeShown::set_local_too(true);
    }
    //(the log's own lines)
    {
        LogView log;
        log.note("hello");
        CHECK(QRegularExpression("\\[JGNSS \\d\\d:\\d\\d:\\d\\d UTC \\(\\d\\d:\\d\\d:\\d\\d NZ[DS]T\\)\\] hello$").match(log.tail(1).value(0)).hasMatch());
        TimeShown::set_local_too(false);
        log.note("again");
        CHECK(QRegularExpression("\\[JGNSS \\d\\d:\\d\\d:\\d\\d UTC\\] again$").match(log.tail(1).value(0)).hasMatch());
        TimeShown::set_local_too(true);
    }
    //(the State tab: when the state was written)
    {
        StateTab st;
        StateInfo info;
        info.have=true;
        info.dir="/nowhere";
        info.saved_ms=summer.toMSecsSinceEpoch();
        st.show_state(info,"the test's");
        bool found=false;
        for(QLabel *l:st.findChildren<QLabel *>())if(l->text().contains("written 7 Dec 2026 21:30 UTC (8 Dec 10:30 NZDT)"))found=true;
        CHECK(found);
    }
    //(the plots' axis, UTC, drawn with either choice: no crash)
    {
        const double x0=summer.toMSecsSinceEpoch()/1000.0;
        TimePlot plot("test","m",2);
        plot.resize(800,190);
        plot.set_utc(true);
        plot.set_x_range(x0,x0+3600);
        plot.grab();
        TimeShown::set_local_too(false);
        plot.grab();
        TimeShown::set_local_too(true);
    }
    //(the computer's own zone again; UTC alone for the rest of these tests)
    TimeShown::set_local_zone(QTimeZone());
    TimeShown::set_local_too(false);
}

//(the rule over whole screens, filled: every time on the status bar, the
//log, the State tab, the RTK and Navigate tabs and the Points tab is
//followed by UTC, and New Zealand's zone appears only in the brackets after
//a UTC time; with local time chosen and without (timescan.h))
static void test_time_rule()
{
    TimeShown::set_local_zone(QTimeZone("Pacific/Auckland"));
    const QStringList zones{"NZDT","NZST","UTC+13","UTC+12"};
    QTemporaryDir pd;
    SurveyPoints pts(nullptr,pd.path()+"/points.json");
    {
        SurveyPoint p;
        p.name="A WGS84 point";
        p.datum="WGS84";
        p.utc="2026-12-07T21:30:05Z";
        p.mode=1;
        p.n=10;
        p.seconds=10;
        p.lat=-41.2888;
        p.lon=174.7770;
        p.h=32.0;
        pts.add(p);
        SurveyPoint q=p;
        q.name="A PPP point";
        q.datum="ITRF2020";
        q.epoch="2026-12-06T13:28:00Z";
        q.mode=7;
        pts.add(q);
    }
    MapDatum *md=MapDatum::shared();
    md->set_display(MapDatum::ShowWgs84Today,gnss::datum_mjd(2026,12,7,12,0,0));
    Snapshot s;
    s.t=100;
    s.utc="2026-12-07T21:30:05.2Z";
    s.fix.ok=true;
    s.fix.lat=-41.2888;
    s.fix.lon=174.7770;
    s.fix.height=32.0;
    s.fix.height_msl=10.0;
    for(bool local:{false,true})
    {
        TimeShown::set_local_too(local);
        StatusPanel panel;
        panel.resize(1600,30);
        panel.set_connected(true,"the test");
        panel.update_from(s);
        LogView log;
        log.note("hello");
        log.add(12.5,"a line of the receiver's");
        StateTab st;
        StateInfo info;
        info.have=true;
        info.dir="/nowhere";
        info.saved_ms=QDateTime(QDate(2026,12,7),QTime(21,30,5),QTimeZone::utc()).toMSecsSinceEpoch();
        st.show_state(info,"the test's");
        RtkTab rt;
        Snapshot rs=s;
        rs.rtk.have=true;
        rs.rtk.mode="none";
        rt.update_from(rs);
        NavTab nav(&pts);
        nav.update_from(s);
        PointsTab ptab(&pts);
        //(the Map tab's own words too: its notes and the track's panel, a PPP
        //result shown; what it paints is looked at in screenshots)
        MapTab map;
        map.set_points(&pts);
        map.resize(1400,900);
        map.update_from(s);
        map.show_ppp(-41.2888,174.7770,0.01,0.01,"PPP "+pppjob::day_short(QDate(2026,12,6)),
                     QDateTime(QDate(2026,12,6),QTime(12,0),QTimeZone::utc()),32.0);
        int read=0;
        QStringList bad;
        for(QWidget *w:std::initializer_list<QWidget*>{&panel,&log,&st,&rt,&nav,&ptab,&map})
        {
            int n=0;
            bad<<timescan::check(w,zones,&n);
            read+=n;
        }
        for(const QString &b:bad)std::fprintf(stderr,"  time rule (local time %s): %s\n",local?"on":"off",qPrintable(b));
        CHECK(bad.isEmpty()&&(read>50));
        //(and no cm on them: mm, or m (the user, 10 Dec 2026; unitscan.h))
        {
            QStringList cm;
            int seen=0;
            for(QWidget *w:std::initializer_list<QWidget*>{&panel,&log,&st,&rt,&nav,&ptab,&map})
            {
                int n=0;
                cm<<unitscan::check(w,&n);
                seen+=n;
            }
            for(const QString &b:cm)std::fprintf(stderr,"  a cm unit: %s\n",qPrintable(b));
            CHECK(cm.isEmpty()&&(seen>50));
        }
        //(and the scanner sees a break: a time alone, a zone outside, a date
        //without UTC (the datums' "as at today" until 9 Dec 2026 afternoon))
        CHECK(!timescan::breaks("written 21:30",QStringList()).isEmpty());
        CHECK(!timescan::breaks("written 10:30 NZDT",zones).isEmpty());
        CHECK(!timescan::breaks("NZDT 10:30 (21:30 UTC)",zones).isEmpty());
        CHECK(timescan::breaks(QString::fromUtf8("08:17–18:41 UTC (21:17–07:41 NZDT)"),zones).isEmpty());
        CHECK(!timescan::breaks("WGS84 now (as ITRF2020 at 7 Dec 2026)",zones).isEmpty());
        CHECK(!timescan::breaks("PPP 6 Dec 2026",zones).isEmpty());
        CHECK(!timescan::breaks("Sun 6 Dec",zones).isEmpty());
        CHECK(!timescan::breaks("6 Dec 2026 (7 Dec 02:28 NZDT)",zones).isEmpty());
        CHECK(timescan::breaks("WGS84 now (as ITRF2020 at 7 Dec 2026 UTC)",zones).isEmpty());
        CHECK(timescan::breaks("Sun 6 Dec 2026 UTC (GPS day 340)",zones).isEmpty());
        CHECK(timescan::breaks("6 Dec 2026 13:28 UTC (7 Dec 02:28 NZDT)",zones).isEmpty());
        CHECK(timescan::breaks("2 Dec 2026 to 3 Dec 2026 UTC",zones).isEmpty());
        CHECK(timescan::breaks(QString::fromUtf8("7 Dec 08:17–18:41 UTC"),zones).isEmpty());
        CHECK(timescan::breaks("a sigma from before 8 Dec 2026; version 20180701 (released 1 Jul 2018)",zones).isEmpty());
        std::printf("the time rule (local time %s): %d texts read on seven screens, %d breaks\n",local?"on":"off",read,(int)bad.size());
    }
    TimeShown::set_local_zone(QTimeZone());
    TimeShown::set_local_too(false);
}

//(the status bar's lights: "Samples" and "RTK" since 9 Dec, the user's
//names (until then "RF" and "NTRIP"); each tooltip its name, its state,
//and what its colours mean)
static void test_lights()
{
    StatusPanel panel;
    panel.resize(1600,30);
    panel.set_connected(false,"127.0.0.1:7790");
    QWidget *samples=panel.findChild<QWidget *>("samples_light"),*rtk=panel.findChild<QWidget *>("rtk_light");
    CHECK(samples&&rtk);
    if(!samples||!rtk)return;
    CHECK(samples->toolTip().startsWith("Samples: no receiver")&&samples->toolTip().contains("the SDR's samples coming in: green none lost"));
    CHECK(rtk->toolTip().startsWith("RTK: no receiver")&&rtk->toolTip().contains("green fixed, yellow float"));
    for(QWidget *w:panel.findChildren<QWidget *>())
        CHECK(!w->toolTip().startsWith("RF")&&!w->toolTip().startsWith("NTRIP"));
    //(a receiver: the SDR's samples, RTK off)
    Snapshot s;
    s.t=10;
    s.input="SDRplay RSP1A";
    s.lost=0;
    s.behind=0;
    panel.set_connected(true,"127.0.0.1:7790");
    panel.update_from(s);
    CHECK(samples->toolTip().startsWith("Samples: SDRplay RSP1A: 0 samples lost so far.")&&samples->toolTip().contains("red some lost in the last second"));
    CHECK(rtk->toolTip().startsWith("RTK: off: no corrections (Settings, Corrections)")&&rtk->toolTip().contains("green fixed"));
    //(not an SDR: grey, said)
    s.lost=-1;
    panel.update_from(s);
    CHECK(samples->toolTip().contains("not an SDR, nothing to lose")&&samples->toolTip().contains("grey for an input that isn't an SDR"));
    //(RTK fixed against a base)
    s.rtk.have=true;
    s.rtk.mode="fixed";
    s.rtk.t=10;
    s.rtk.age=1.0;
    s.rtk.connected=true;
    s.rtk.base_name="AUCK00NZL0";
    panel.update_from(s);
    CHECK(rtk->toolTip().startsWith("RTK: base AUCK00NZL0")&&rtk->toolTip().contains("RTK, a base station's corrections"));
    //(the base antenna's calibration not applied (antexfetch.h): said in
    //the RTK light's tooltip, and in red on the RTK tab, until it's put away)
    panel.set_antex_warning("RTK heights are about 60 mm low");
    panel.update_from(s);
    CHECK(rtk->toolTip().contains("\nWARNING: RTK heights are about 60 mm low"));
    panel.set_antex_warning(QString());
    panel.update_from(s);
    CHECK(!rtk->toolTip().contains("WARNING"));
    {
        RtkTab rt;
        rt.set_antex_warning("<b>RTK heights are about 60 mm low:</b> the base antenna's calibration isn't applied.");
        QLabel *w=rt.findChild<QLabel *>("rtk_antex_warning");
        CHECK(w&&!w->isHidden()&&w->text().contains("60 mm low"));
        rt.set_antex_warning(QString());
        CHECK(w&&w->isHidden());
    }
    //(the names drawn beside the lights: wide enough for them)
    CHECK(samples->sizeHint().width()>samples->fontMetrics().horizontalAdvance("Samples"));
    CHECK(rtk->sizeHint().width()>rtk->fontMetrics().horizontalAdvance("RTK"));
}

static void test_status_text(const QString &dir)
{
    MapDatum *md=MapDatum::shared();
    QString err;
    CHECK(md->use_model(small_model(dir),err));
    CHECK(md->use_geoid(small_geoid(dir),err));
    const double today=gnss::datum_mjd(2026,12,7,12,0,0);
    md->set_display(MapDatum::ShowNzgd2000,today);
    //(a standalone fix in Wellington, WGS84 at 21:30:05.2 UTC)
    Snapshot s;
    s.t=100;
    s.utc="2026-12-07T21:30:05.2Z";
    s.fix.ok=true;
    s.fix.lat=-41.2888;
    s.fix.lon=174.7770;
    s.fix.height=32.0;
    s.fix.height_msl=32.0-gnss::geoid_height_egm96(-41.2888,174.7770);
    s.fix.sigma[0]=0.9;
    s.fix.sigma[1]=1.2;
    s.fix.sigma[2]=2.3;
    const double mjd=MapDatum::epoch_of(s.position());
    const MapDatum::Placed nz=md->place(s.position(),MapDatum::ShowNzgd2000);
    CHECK(nz.in_datum&&nz.moved&&(horizontal_m(nz.lat,nz.lon,s.fix.lat,s.fix.lon)>0.5));
    const double nzvd=nz.h-small_geoid_n(nz.lat,nz.lon);
    //(its words, two spaces between: latitude, longitude, the datum they're
    //in, "height" and its system, sigmas; RTK's: latitude, longitude, datum,
    //height, its mode and base. Until 8 Dec the datum came after the height,
    //with "(from WGS84 at ..)": "16.250 m NZVD2016  WGS84 now (from NZGD2000)"
    //read as NZGD2000 or NZVD2016 the shown datum)
    auto words=[](const QString &t){return t.split("  ");};
    auto metres=[](const QString &w){return w.section(' ',1,1).toDouble();};
    QString tip;
    QString t=StatusPanel::position_text(s,&tip);
    QStringList w=words(t);
    CHECK(w.size()==6);
    CHECK((w.value(0)==QString::number(nz.lat,'f',7))&&(w.value(1)==QString::number(nz.lon,'f',7)));
    CHECK(w.value(2)=="NZGD2000");
    CHECK(w.value(3).startsWith("height ")&&w.value(3).endsWith(" m NZVD2016")&&(std::fabs(metres(w.value(3))-nzvd)<0.05+1e-4));
    CHECK((w.value(4)==QString::fromUtf8("±1.5 m"))&&(w.value(5)==QString::fromUtf8("±2.3 m")));
    CHECK(!t.contains("(from"));
    CHECK(tip.contains("As measured: -41.2888000, 174.7770000, 32.0 m above the ellipsoid (the receiver's own fix: WGS84 at 7 Dec 2026 21:30:05 UTC)"));
    CHECK(tip.contains(md->how(nz,mjd,MapDatum::ShowNzgd2000))&&tip.contains("shown in NZGD2000: moved"));
    CHECK(tip.contains("Above sea level: NZVD2016"));
    std::printf("the status bar: a standalone fix 2026-12-07 21:30:05 UTC, WGS84 %.7f %.7f, shown %s (%.2f m from it)\n",s.fix.lat,s.fix.lon,qPrintable(t),
                horizontal_m(nz.lat,nz.lon,s.fix.lat,s.fix.lon));
    //(SBAS: the same, its corrections said; another day's: its date)
    Snapshot sb=s;
    sb.fix.sbas=131;
    t=StatusPanel::position_text(sb,&tip);
    CHECK(words(t).value(2)=="NZGD2000");
    CHECK(tip.contains("the receiver's own fix with SBAS S131's corrections: WGS84 at 7 Dec 2026 21:30:05 UTC"));
    Snapshot old=s;
    old.utc="2026-12-05T21:30:05.2Z";
    CHECK(words(StatusPanel::position_text(old,&tip)).value(2)=="NZGD2000");
    CHECK(tip.contains("from its WGS84 at 5 Dec 2026 21:30"));
    //RTK fixed from LINZ's base, NZGD2000: as it is, the same place's NZVD2016
    //height to the mm
    Snapshot r=s;
    r.rtk.have=true;
    r.rtk.mode="fixed";
    r.rtk.t=100;
    r.rtk.age=1.2;
    r.rtk.ratio=8.4;
    r.rtk.says_still=true;
    r.rtk.holding=true;
    r.rtk.lat=nz.lat;
    r.rtk.lon=nz.lon;
    r.rtk.height=nz.h;
    r.rtk.datum="NZGD2000";
    r.rtk.base_name="AUCK00NZL0";
    r.rtk.baseline=25000;
    r.rtk.sigma_enu[0]=0.004;
    r.rtk.sigma_enu[1]=0.003;
    r.rtk.sigma_enu[2]=0.011;
    t=StatusPanel::position_text(r,&tip);
    w=words(t);
    CHECK(w.size()==5);
    CHECK((w.value(0)==QString::number(nz.lat,'f',9))&&(w.value(1)==QString::number(nz.lon,'f',9)));
    CHECK(w.value(2)=="NZGD2000");
    CHECK(w.value(3).endsWith(" m NZVD2016")&&(std::fabs(metres(w.value(3))-nzvd)<0.0005+1e-4));
    CHECK(w.value(4)=="FIXED HELD ratio 8.4, base AUCK00NZL0 25.0 km");
    CHECK(tip.contains("RTK's, in its base AUCK00NZL0's datum (NZGD2000)")&&tip.contains("shown in NZGD2000 as it is"));
    CHECK(tip.contains(QString::fromUtf8("1-sigma: ±0.005 m horizontally, ±0.011 m up")));
    //NZTM2000: northing and easting
    md->set_display(MapDatum::ShowNztm2000,today);
    double e=0,n=0;
    MapDatum::nztm_from_latlon(nz.lat,nz.lon,e,n);
    w=words(StatusPanel::position_text(s));
    CHECK((w.value(0)==QString("N %1").arg(n,0,'f',1))&&(w.value(1)==QString("E %1").arg(e,0,'f',1))&&(w.value(2)=="NZTM2000"));
    //ITRF2020 as at today: the fix of today as it is; RTK's NZGD2000 moved to
    //today, onto the fix within a tenth of a mm
    md->set_display(MapDatum::ShowItrf2020Today,today);
    w=words(StatusPanel::position_text(s));
    CHECK((w.value(0)==QString::number(s.fix.lat,'f',7))&&(w.value(2)=="ITRF2020 at 7 Dec 2026 UTC"));
    const MapDatum::Placed it=md->place(r.position(),MapDatum::ShowItrf2020Today);
    w=words(StatusPanel::position_text(r,&tip));
    CHECK(it.in_datum&&it.moved&&(horizontal_m(it.lat,it.lon,s.fix.lat,s.fix.lon)<1e-4));
    CHECK((w.value(0)==QString::number(it.lat,'f',9))&&(w.value(2)=="ITRF2020 at 7 Dec 2026 UTC"));
    CHECK(tip.contains("from its NZGD2000 by LINZ's deformation model"));
    //WGS84 now as the default (the user, 8 Dec, package 08f: "i selected
    //wg84 and it still says nzgd2000"): RTK fixed from LINZ's NZGD2000 base
    //shows "WGS84 now" as its datum and names NZGD2000 only in the tooltip,
    //as where it came from; the height still NZVD2016's, said as a height
    md->set_display(MapDatum::ShowWgs84Today,today);
    t=StatusPanel::position_text(r,&tip);
    w=words(t);
    CHECK((w.value(0)==QString::number(it.lat,'f',9))&&(w.value(2)=="WGS84 now"));
    CHECK(w.value(3).startsWith("height ")&&w.value(3).endsWith(" m NZVD2016"));
    CHECK(!t.contains("NZGD2000")&&!t.contains("(from"));
    CHECK(tip.contains("shown in WGS84 now")&&tip.contains("from its NZGD2000")&&tip.contains("whatever the default datum"));
    std::printf("the status bar, WGS84 now the default: RTK fixed from NZGD2000 shown \"%s\"\n",qPrintable(t));
    t=StatusPanel::position_text(s);
    CHECK((words(t).value(2)=="WGS84 now")&&!t.contains("NZGD2000"));
    //(pictures with WGS84 now the default, when asked: GNSS_TEST_SHOTS a
    //folder; the status bar with RTK fixed from NZGD2000, and the Points tab
    //with an RTK point kept in NZGD2000 and a standalone one in WGS84)
    const QString shots=qEnvironmentVariable("GNSS_TEST_SHOTS");
    if(!shots.isEmpty())
    {
        QDir().mkpath(shots);
        {
            StatusPanel panel;
            panel.resize(1920,30);
            panel.set_connected(true,"the test");
            panel.update_from(r);
            panel.show();
            QApplication::processEvents();
            panel.grab().save(shots+"/status_bar_wgs84.png");
        }
        SurveyPoints pts(nullptr,dir+"/shots/points.json");
        SurveyPoint a;
        a.name="RTK fixed (kept in NZGD2000)";
        a.datum="NZGD2000";
        a.base="AUCK00NZL0";
        a.utc="2026-12-07T21:30:05Z";
        a.mode=4;
        a.n=60;
        a.seconds=60;
        a.lat=nz.lat;
        a.lon=nz.lon;
        a.h=nz.h;
        pts.add(a);
        SurveyPoint b;
        b.name="Standalone (kept in WGS84)";
        b.datum="WGS84";
        b.utc="2026-12-07T21:30:05Z";
        b.mode=1;
        b.n=60;
        b.seconds=60;
        b.lat=s.fix.lat;
        b.lon=s.fix.lon;
        b.h=s.fix.height;
        pts.add(b);
        PointsTab pt(&pts);
        pt.resize(1920,1080);
        pt.show();
        QApplication::processEvents();
        pt.grab().save(shots+"/points_tab_wgs84.png");
    }
    //as measured, said: outside LINZ's model (London: EGM96 there too), a
    //base whose datum isn't known, no model (RTK's NZGD2000 needs none)
    md->set_display(MapDatum::ShowNzgd2000,today);
    Snapshot far=s;
    far.fix.lat=51.5;
    far.fix.lon=-0.12;
    far.fix.height=60.0;
    far.fix.height_msl=60.0-gnss::geoid_height_egm96(51.5,-0.12);
    w=words(StatusPanel::position_text(far,&tip));
    CHECK((w.value(0)=="51.5000000")&&(w.value(1)=="-0.1200000"));
    CHECK(w.value(3)==QString("height %1 m EGM96").arg(far.fix.height_msl,0,'f',1));
    CHECK(w.value(2)=="WGS84 at 21:30:05 UTC as measured (outside LINZ's deformation model)");
    CHECK(tip.contains("drawn as measured"));
    Snapshot nob=r;
    nob.rtk.datum.clear();
    CHECK(words(StatusPanel::position_text(nob)).value(2)=="base AUCK00NZL0's datum as measured (its datum isn't known)");
    md->use_model(QString(),err);
    CHECK(words(StatusPanel::position_text(s)).value(2)=="WGS84 at 21:30:05 UTC as measured (no deformation model)");
    CHECK(words(StatusPanel::position_text(r)).value(2)=="NZGD2000");
    CHECK(StatusPanel::position_text(Snapshot())=="no fix");
    //the panel's own label and tooltip
    CHECK(md->use_model(small_model(dir),err));
    {
        StatusPanel panel;
        panel.resize(1600,30);
        panel.set_connected(true,"the test");
        panel.update_from(s);
        QLabel *pos=panel.findChild<QLabel*>("status_position");
        QString want_tip;
        const QString want=StatusPanel::position_text(s,&want_tip);
        CHECK(pos&&(pos->text()==want)&&(pos->toolTip()==want_tip)&&want.contains("  NZGD2000  height "));
    }
    //the RTK tab's Where the antenna is: the same, its rows named for NZTM2000
    {
        RtkTab rt;
        auto has=[&rt](const QString &text){for(QLabel *l:rt.findChildren<QLabel*>())if(l->text()==text)return true;return false;};
        //(RTK on, nothing solved yet: the fix's position)
        Snapshot rs=s;
        rs.rtk.have=true;
        rs.rtk.mode="none";
        rt.update_from(rs);
        CHECK(has(QString::number(nz.lat,'f',7)+"&deg;")&&has(QString::number(nz.lon,'f',7)+"&deg;"));
        CHECK(has(md->datum_label(nz,MapDatum::ShowNzgd2000,mjd).toHtmlEscaped())&&has("Latitude"));
        rt.update_from(r);
        CHECK(has(QString::number(nz.lat,'f',9)+"&deg;")&&has("NZGD2000"));
        md->set_display(MapDatum::ShowNztm2000,today);
        rt.update_from(rs);
        CHECK(has("Northing")&&has("Easting")&&!has("Latitude")&&has(QString("%1 m").arg(n,0,'f',2)));
        md->set_display(MapDatum::ShowNzgd2000,today);
        rt.update_from(rs);
        CHECK(has("Latitude")&&!has("Northing"));
    }
    md->use_model(QString(),err);
    md->use_geoid(QString(),err);
    std::printf("the status bar and the RTK tab: in the default datum (NZGD2000, NZTM2000, ITRF2020 today), heights NZVD2016 or EGM96, "
                "as measured outside the model, without it, a base's datum not known: ok\n");
}

//------------------------------------------------------------- LINZ's files

struct Mark
{
    QString code;
    double lat=0,lon=0,h=0;
};

static QVector<Mark> read_marks(const QString &dir)
{
    QVector<Mark> v;
    const QStringList files=QDir(dir).entryList({"*.json"},QDir::Files,QDir::Name);
    for(const QString &f:files)
    {
        QFile in(QDir(dir).filePath(f));
        if(!in.open(QIODevice::ReadOnly))continue;
        const QJsonObject o=QJsonDocument::fromJson(in.readAll()).object();
        const QJsonObject c=o.value("coordinate").toObject();
        if(c.value("coordsys").toString()!="NZGD2000")continue;
        Mark m;
        m.code=o.value("geodetic_code").toString();
        m.lat=c.value("latitude").toDouble(qQNaN());
        m.lon=c.value("longitude").toDouble(qQNaN());
        m.h=c.value("height").toDouble(qQNaN());
        if(std::isfinite(m.lat)&&std::isfinite(m.lon)&&std::isfinite(m.h))v.push_back(m);
    }
    return v;
}

//(gnss_datum's JSON for these arguments; empty with its error)
static QJsonObject gnss_datum(const QString &program,const QStringList &args,QString &error)
{
    QProcess p;
    p.start(program,args);
    if(!p.waitForFinished(60000))
    {
        error="didn't finish";
        p.kill();
        return QJsonObject();
    }
    const QJsonObject o=QJsonDocument::fromJson(p.readAllStandardOutput().trimmed()).object();
    if(o.isEmpty()||o.contains("error"))error=o.value("error").toString("no JSON");
    return o;
}

static bool xyz_of(const QJsonObject &o,double x[3])
{
    const QJsonArray a=o.value("xyz").toArray();
    if(a.size()!=3)return false;
    for(int i=0;i<3;i++)x[i]=a[i].toDouble();
    return true;
}

static QString when(double mjd)
{
    int y=0,mo=0,d=0,h=0,mi=0;
    double s=0;
    gnss::datum_calendar(mjd,y,mo,d,h,mi,s);
    return QString::asprintf("%04d-%02d-%02dT%02d:%02d:%02d",y,mo,d,h,mi,(int)std::lround(s));
}

//the Map tab's own reconversion (MapTab::reconvert: fixes within a metre
//and an hour share one conversion) against each fix put in the datum by
//itself: an hour and a half of fixes a second walking a few metres, at the
//mark whose shift changes fastest over metres (MRBL, by Kaikoura's
//patches) and at AUCK, put in ITRF2020 as at today and back
//Automatic (the user, 9 Dec: the default datum's own default, the local
//datum where the receiver is). NZGD2000 in New Zealand, as before: its
//results byte for byte (coordinates and labels, how each got there, the
//status bar's text, every export's text); elsewhere ITRF2020 fixed to the
//plate on whose stable interior the place is, else WGS84 now: near a
//plate's edge, where the ground deforms, and where the only datum is one
//that needs an account or an approval (Japan's, Canada's NRCan's). What it
//chose, and why; followed as the receiver moves; before anything's known,
//NZGD2000; the setting "auto" the default, an older "nzgd2000" kept
static void test_automatic(const QString &dir)
{
    struct Place
    {
        const char *name;
        double lat,lon;
        const char *key;
    };
    const Place places[]=
    {
        {"Wellington",-41.2865,174.7762,"nzgd2000"},{"the Chatham Islands",-43.95,-176.56,"nzgd2000"},
        {"Sydney",-33.8688,151.2093,"plate-aust"},{"Perth",-31.95,115.86,"plate-aust"},
        {"London",51.507,-0.128,"plate-eura"},{"Madrid",40.42,-3.70,"plate-eura"},{"Moscow",55.76,37.62,"plate-eura"},
        {"New York",40.71,-74.01,"plate-noam"},{"Toronto",43.65,-79.38,"plate-noam"},
        {"Sao Paulo",-23.55,-46.63,"plate-soam"},{"Lagos",6.45,3.39,"plate-nubi"},{"Johannesburg",-26.20,28.05,"plate-nubi"},
        {"Mogadishu",2.05,45.32,"plate-soma"},{"Delhi",28.61,77.21,"plate-indi"},{"Riyadh",24.71,46.68,"plate-arab"},
        {"Honolulu",21.31,-157.86,"plate-pcfc"},{"McMurdo",-77.85,166.67,"plate-anta"},
        //(near a plate's edge, or deforming; Japan's and Canada's datums
        //need GSI's approval or an NRCan account, so never theirs)
        {"Tokyo",35.68,139.69,"wgs84"},{"Vancouver",49.28,-123.12,"wgs84"},{"Los Angeles",34.05,-118.24,"wgs84"},
        {"Santiago",-33.45,-70.67,"wgs84"},{"Rome",41.90,12.50,"wgs84"},{"Athens",37.98,23.73,"wgs84"},
        {"Istanbul",41.01,28.98,"wgs84"},{"Reykjavik",64.15,-21.94,"wgs84"},{"Nairobi",-1.29,36.82,"wgs84"},
        {"Kathmandu",27.72,85.32,"wgs84"},{"Beijing",39.90,116.40,"wgs84"},{"Jakarta",-6.21,106.85,"wgs84"},
        {"Mexico City",19.43,-99.13,"wgs84"},{"Anchorage",61.22,-149.90,"wgs84"},
    };
    int n_nz=0,n_plate=0,n_wgs=0;
    for(const Place &p:places)
    {
        QString why;
        const MapDatum::Display d=MapDatum::automatic_at(p.lat,p.lon,&why);
        (QString(p.key)=="nzgd2000"?n_nz:(QString(p.key)=="wgs84"?n_wgs:n_plate))++;
        const bool right=(MapDatum::display_key(d)==QString(p.key));
        if(!right)std::fprintf(stderr,"  Automatic in %s: %s, not %s\n",p.name,qPrintable(MapDatum::display_key(d)),p.key);
        CHECK(right);
        const QString k=p.key;
        if(k=="nzgd2000")CHECK(why.startsWith("in New Zealand: NZGD2000"));
        else if(k=="wgs84")CHECK(why.endsWith("WGS84 now")&&why.contains("no national datum built in"));
        else CHECK(why.contains("stable interior")&&why.contains("ITRF2020 fixed to that plate")&&why.contains("rigid plate assumed"));
    }
    {
        QString why;
        CHECK(MapDatum::automatic_at(qQNaN(),qQNaN(),&why)==MapDatum::ShowNzgd2000);
        CHECK(why.contains("isn't known yet"));
        QString where;
        CHECK((MapDatum::plate_interior(-33.8688,151.2093,&where)=="AUST")&&(where=="Australia"));
        CHECK(MapDatum::plate_interior(35.68,139.69,&where).isEmpty()&&where.isEmpty());
    }
    //New Zealand: NZGD2000, its results byte for byte as the default's
    //explicitly chosen
    MapDatum *md=MapDatum::shared();
    QString err;
    CHECK(md->use_model(small_model(dir),err));
    const double today=gnss::datum_mjd(2026,12,9,12,0,0);
    QVector<SurveyPoint> pts;
    {
        SurveyPoint a;
        a.id="a";
        a.name="RTK1";
        a.mode=4;
        a.lat=-41.2888;
        a.lon=174.7770;
        a.h=30.0;
        a.datum="NZGD2000";
        a.utc="2026-12-01T01:00:00Z";
        SurveyPoint b=a;
        b.id="b";
        b.name="PPP1";
        b.mode=7;
        b.datum="ITRF2020";
        b.epoch="2026-12-06T12:00:00Z";
        SurveyPoint c=a;
        c.id="c";
        c.name="Fix1";
        c.mode=1;
        c.datum="WGS84";
        c.utc="2025-06-01T01:00:00Z";
        pts<<a<<b<<c;
    }
    Snapshot snap;
    snap.t=100;
    snap.utc="2026-12-09T01:30:05.2Z";
    snap.fix.ok=true;
    snap.fix.lat=-41.2888;
    snap.fix.lon=174.7770;
    snap.fix.height=32.0;
    snap.fix.height_msl=32.0-gnss::geoid_height_egm96(-41.2888,174.7770);
    snap.fix.sigma[0]=0.9;
    snap.fix.sigma[1]=1.2;
    snap.fix.sigma[2]=2.3;
    auto results=[&]
    {
        QStringList r;
        for(const SurveyPoint &p:pts)
        {
            const MapDatum::Placed pl=md->place_shown(p);
            r<<md->coordinates_text(pl,md->display(),MapDatum::epoch_of(p),9)<<md->how(pl,MapDatum::epoch_of(p));
        }
        r<<StatusPanel::position_text(snap);
        for(const pointsexport::Format f:pointsexport::formats())
        {
            pointsexport::Options o=pointsexport::Options::defaults(f);
            o.header=false;
            //(less the clock's lines: GPX's and LandXML's time written)
            QStringList lines=pointsexport::text(pts,{},pts,o,nullptr).split('\n');
            lines.removeIf([](const QString &x){return x.contains("<time>")||x.contains("time=\"")||x.contains("timeStamp=\"");});
            r<<lines.join('\n');
        }
        return r;
    };
    md->set_display(MapDatum::ShowNzgd2000,today);
    const QStringList chosen=results();
    md->set_automatic(-41.2865,174.7762,today);
    CHECK(md->automatic()&&(md->display()==MapDatum::ShowNzgd2000));
    CHECK(md->automatic_why()=="the receiver is in New Zealand: NZGD2000, LINZ's datum, fixed to the ground there");
    CHECK(md->default_name()=="NZGD2000 (automatic)");
    CHECK(md->display_name()=="NZGD2000");
    const QStringList automatic=results();
    CHECK(automatic==chosen);
    for(int k=0;k<qMin(chosen.size(),automatic.size());k++)
        if(chosen[k]!=automatic[k])std::fprintf(stderr,"  differs: %s\n  against %s\n",qPrintable(automatic[k].left(200)),qPrintable(chosen[k].left(200)));
    //(the status bar's tooltip says what it chose and why)
    QString tip;
    StatusPanel::position_text(snap,&tip);
    CHECK(tip.contains("Automatic chose NZGD2000: the receiver is in New Zealand"));
    //followed as the receiver moves: its fix in Sydney, the default the
    //Australian plate's frame once the fix is through; in Tokyo WGS84 now
    int changes=0;
    QObject::connect(md,&MapDatum::changed,md,[&changes]{changes++;});
    Position at;
    at.ok=true;
    at.mode=1;
    at.datum="WGS84";
    at.utc="2026-12-09T01:30:05Z";
    at.lat=-33.8688;
    at.lon=151.2093;
    at.h=50.0;
    md->place(at,md->display());
    CHECK(md->display()==MapDatum::ShowNzgd2000);
    QCoreApplication::processEvents();
    CHECK(MapDatum::display_key(md->display())=="plate-aust");
    CHECK(changes>=1);
    CHECK(md->automatic_why().startsWith("the receiver is in Australia, on the Australian plate's stable interior"));
    CHECK(md->default_name()=="ITRF2020 fixed to the Australian plate (2020.0) (automatic)");
    at.lat=35.68;
    at.lon=139.69;
    md->place(at,md->display());
    QCoreApplication::processEvents();
    CHECK(md->display()==MapDatum::ShowWgs84Today);
    CHECK(md->automatic_why().endsWith("WGS84 now"));
    //(a point dropped there now: kept in WGS84 now's datum, as Automatic chose)
    CHECK(md->kept(md->display(),35.68,139.69).datum=="WGS84");
    //(chosen explicitly: Automatic off, its why gone, the name plain)
    md->set_display(MapDatum::ShowNzgd2000,today);
    CHECK(!md->automatic()&&md->automatic_why().isEmpty()&&(md->default_name()=="NZGD2000"));
    md->use_model(QString(),err);
    //the setting: "auto" the default (nothing stored, or a key it doesn't
    //know), an older "nzgd2000" kept; the map's view before a fix
    {
        QSettings st;
        st.remove("map/datum");
        CHECK(MapSettings::load().datum=="auto");
        st.setValue("map/datum","no such datum");
        CHECK(MapSettings::load().datum=="auto");
        st.setValue("map/datum","nzgd2000");
        CHECK(MapSettings::load().datum=="nzgd2000");
        MapSettings m=MapSettings::load();
        m.datum="auto";
        m.save();
        CHECK(st.value("map/datum").toString()=="auto");
        //(no fix: the map's view, here Sydney's, Web Mercator's world 256 across)
        const double lat=-33.8688,lon=151.2093;
        st.setValue("map/cx",(lon+180.0)/360.0*256.0);
        st.setValue("map/cy",(0.5-std::log(std::tan(M_PI/4+lat*M_PI/360.0))/(2*M_PI))*256.0);
        MapDatum fresh;
        fresh.reload();
        CHECK(fresh.automatic()&&(MapDatum::display_key(fresh.display())=="plate-aust"));
        CHECK(fresh.automatic_why().startsWith("the map's view (no fix yet) is in Australia"));
        st.remove("map/cx");
        st.remove("map/cy");
        fresh.reload();
        CHECK(fresh.automatic()&&(fresh.display()==MapDatum::ShowNzgd2000)&&fresh.automatic_why().contains("isn't known yet"));
        st.remove("map/datum");
    }
    std::printf("Automatic: NZGD2000 in New Zealand (%d places; its results byte for byte), a plate's frame at %d places on 10 "
                "plates' stable interiors, WGS84 now at %d near plates' edges or where only a datum needing an account would do; "
                "followed as the receiver moves; \"auto\" the default: ok\n",n_nz,n_plate,n_wgs);
}

static void test_map_reconvert(const QString &model,const QVector<Mark> &marks)
{
    MapDatum *md=MapDatum::shared();
    MapDatum exact;
    QString err;
    CHECK(md->use_model(model,err)&&exact.use_model(model,err));
    const double today=std::floor(MapDatum::now_mjd())+0.5;
    for(const char *code:{"MRBL","AUCK"})
    {
        const Mark *m=nullptr;
        for(const Mark &k:marks)if(k.code==code)m=&k;
        if(!m)continue;
        MapTab tab;
        md->set_display(MapDatum::ShowNzgd2000,today);
        double me=0,mn=0;
        gnss::grs80_metres_per_degree(m->lat,me,mn);
        std::mt19937_64 rng(5);
        std::normal_distribution<double> g(0,1);
        const qint64 t0=(qint64)std::llround((today-0.5-40587.0)*86400000.0);
        for(int i=0;i<5400;i++)
        {
            Snapshot s;
            s.t=i;
            s.utc=QDateTime::fromMSecsSinceEpoch(t0+i*1000LL,QTimeZone::utc()).toString("yyyy-MM-ddTHH:mm:ss")+".0Z";
            s.fix.ok=true;
            s.fix.lat=m->lat+(3*std::sin(i/300.0)+0.5*g(rng))/mn;
            s.fix.lon=m->lon+(3*std::cos(i/300.0)+0.5*g(rng))/me;
            s.fix.height=m->h;
            s.fix.height_msl=m->h-20;
            s.fix.sigma[0]=s.fix.sigma[1]=0.5;
            s.fix.sigma[2]=1;
            tab.update_position(s);
        }
        for(const MapDatum::Display d:{MapDatum::ShowItrf2020Today,MapDatum::ShowNzgd2000})
        {
            QElapsedTimer t;
            t.start();
            md->set_display(d,today);
            const double ms=t.nsecsElapsed()/1e6;
            exact.set_display(d,today);
            const Track &tr=tab.track_points();
            double worst=0,moved=0;
            for(int i=0;i<tr.size();i++)
            {
                const TrackPoint p=tr.measured(i);
                const MapDatum::Placed e=exact.place(MapDatum::Wgs84,p.lat,p.lon,p.h,MapDatum::mjd_of(p.utc));
                worst=std::max(worst,horizontal_m(e.lat,e.lon,tr.lat(i),tr.lon(i)));
                moved=std::max(moved,std::hypot(e.de,e.dn));
            }
            std::printf("the Map tab's track at %s, %d fixes put in %s in %.0f ms (an offset per metre and hour): "
                        "within %.4f mm of each put there by itself (shifts of %.2f m)\n",code,tr.size(),
                        qPrintable(md->display_name()),ms,worst*1e3,moved);
            CHECK((tr.size()==5400)&&(worst<1e-4));
        }
    }
}

static void test_linz(const QString &model,const QString &program,const QString &marks_dir)
{
    const QVector<Mark> marks=read_marks(marks_dir);
    MapDatum md;
    QString err;
    //(what the GUI's start costs: the model loaded, then the first
    //conversion, which reads the grids it needs from the zip)
    QElapsedTimer load_t;
    load_t.start();
    if(!md.use_model(model,err))
    {
        std::fprintf(stderr,"LINZ's model: %s\n",qPrintable(err));
        CHECK(false);
        return;
    }
    const double load_ms=load_t.nsecsElapsed()/1e6;
    load_t.restart();
    md.set_display(MapDatum::ShowNzgd2000);
    const MapDatum::Placed first=md.place(MapDatum::Wgs84,-41.0,175.0,30.0,MapDatum::now_mjd());
    const double first_ms=load_t.nsecsElapsed()/1e6;
    CHECK(first.in_datum&&first.moved);
    std::printf("LINZ's model %s loaded in %.0f ms, the first conversion %.0f ms (its grids read); %d PositioNZ marks from %s\n",
                qPrintable(md.model_version()),load_ms,first_ms,(int)marks.size(),qPrintable(marks_dir));
    CHECK(load_ms+first_ms<5000);
    CHECK(marks.size()>=10);
    //(before Kaikoura; LINZ's 2024 update's epoch; a PPP day; and today)
    const double today=std::floor(MapDatum::now_mjd())+0.5;
    const double dates[3]={gnss::datum_mjd(2016,11,8,0,0,0),gnss::datum_mjd(2023,7,1,0,0,0),gnss::datum_mjd(2026,12,6,12,0,0)};
    double fwd=0,fwd_h=0,back=0,moved=0,round=0,round_h=0;
    QString fwd_at,back_at,moved_at,round_at;
    int n=0,failed=0;
    const QStringList common={"--model",model,"--no-geoid","--json"};
    for(const Mark &m:marks)
    {
        //NZGD2000 to ITRF2020 as at today: gnss_datum's against the map's
        QString e;
        const QJsonObject t=gnss_datum(program,QStringList(common)<<"--from"<<"nzgd2000"<<"--llh"<<QString::number(m.lat,'f',10)
                                       <<QString::number(m.lon,'f',10)<<QString::number(m.h,'f',4)<<"--epoch"<<when(today),e);
        double xt[3];
        if(!e.isEmpty()||!xyz_of(t.value("itrf2020").toObject(),xt))
        {
            std::printf("  %s: gnss_datum: %s\n",qPrintable(m.code),qPrintable(e));
            failed++;
            continue;
        }
        md.set_display(MapDatum::ShowItrf2020Today,today);
        const MapDatum::Placed pt=md.place(MapDatum::Nzgd2000,m.lat,m.lon,m.h,qQNaN());
        double gx=0,gy=0,gz=0;
        geodesy::lla_to_ecef(pt.lat,pt.lon,pt.h,gx,gy,gz);
        const double db=std::sqrt(std::pow(gx-xt[0],2)+std::pow(gy-xt[1],2)+std::pow(gz-xt[2],2));
        if(db>back){back=db;back_at=m.code;}
        //(and back to NZGD2000: the round trip, LINZ's non-iterative way)
        md.set_display(MapDatum::ShowNzgd2000,today);
        const MapDatum::Placed rt=md.place(MapDatum::Itrf2020,pt.lat,pt.lon,pt.h,today);
        const double dr=horizontal_m(m.lat,m.lon,rt.lat,rt.lon);
        if(dr>round){round=dr;round_at=m.code;}
        round_h=std::max(round_h,std::fabs(rt.h-m.h));
        for(const double d:dates)
        {
            //(its ITRF2020 then, gnss_datum's; then gnss_datum's way back to
            //NZGD2000 and on to today, against the map's from the same XYZ)
            const QJsonObject a=gnss_datum(program,QStringList(common)<<"--from"<<"nzgd2000"<<"--llh"<<QString::number(m.lat,'f',10)
                                           <<QString::number(m.lon,'f',10)<<QString::number(m.h,'f',4)<<"--epoch"<<when(d),e);
            double x[3];
            if(!e.isEmpty()||!xyz_of(a.value("itrf2020").toObject(),x))
            {
                failed++;
                continue;
            }
            const QJsonObject b=gnss_datum(program,QStringList(common)<<"--xyz"<<QString::number(x[0],'f',4)<<QString::number(x[1],'f',4)
                                           <<QString::number(x[2],'f',4)<<"--epoch"<<when(d)<<"--to-epoch"<<when(today),e);
            const QJsonObject nz=b.value("nzgd2000").toObject();
            double xm[3];
            if(!e.isEmpty()||!xyz_of(b.value("moved").toObject(),xm))
            {
                failed++;
                continue;
            }
            double la=0,lo=0,hh=0;
            geodesy::ecef_to_lla(std::round(x[0]*1e4)/1e4,std::round(x[1]*1e4)/1e4,std::round(x[2]*1e4)/1e4,la,lo,hh);
            md.set_display(MapDatum::ShowNzgd2000,today);
            const MapDatum::Placed f=md.place(MapDatum::Itrf2020,la,lo,hh,d);
            const double df=horizontal_m(nz.value("lat").toDouble(),nz.value("lon").toDouble(),f.lat,f.lon);
            if(df>fwd){fwd=df;fwd_at=m.code+" "+when(d).left(10);}
            fwd_h=std::max(fwd_h,std::fabs(f.h-nz.value("h").toDouble()));
            md.set_display(MapDatum::ShowItrf2020Today,today);
            const MapDatum::Placed mv=md.place(MapDatum::Itrf2020,la,lo,hh,d);
            geodesy::lla_to_ecef(mv.lat,mv.lon,mv.h,gx,gy,gz);
            const double dm=std::sqrt(std::pow(gx-xm[0],2)+std::pow(gy-xm[1],2)+std::pow(gz-xm[2],2));
            if(dm>moved){moved=dm;moved_at=m.code+" "+when(d).left(10);}
            n++;
        }
    }
    std::printf("against gnss_datum, %d mark-dates (%d runs failed):\n"
                "  ITRF2020 at the date -> NZGD2000:          %.3f mm across (%s), %.3f mm up\n"
                "  NZGD2000 -> ITRF2020 at %s:          %.3f mm (%s)\n"
                "  ITRF2020 at the date -> ITRF2020 today:    %.3f mm (%s)\n"
                "  round trip NZGD2000 -> ITRF2020 today -> NZGD2000: %.3f mm across (%s), %.3f mm up\n",
                n,failed,fwd*1e3,qPrintable(fwd_at),fwd_h*1e3,qPrintable(when(today).left(10)),back*1e3,qPrintable(back_at),
                moved*1e3,qPrintable(moved_at),round*1e3,qPrintable(round_at),round_h*1e3);
    //(gnss_datum prints 0.1 mm and 1e-10 degrees: the same code, so its
    //rounding is all there is between them)
    CHECK(failed==0);
    CHECK(n==3*marks.size());
    CHECK((fwd<2e-4)&&(fwd_h<2e-4)&&(back<3e-4)&&(moved<3e-4));
    //(LINZ's tools don't iterate: at most 0.74 mm near Kaikoura's patches)
    CHECK((round<1e-3)&&(round_h<1e-3));

    //how much a mark's shift (WGS84 at a time to NZGD2000) changes: over an
    //hour, a day and a year at one place, and over 1, 10 and 100 m at one
    //time. A session's fixes could share one shift: an offset per place and
    //day is exact enough
    md.set_display(MapDatum::ShowNzgd2000,today);
    double per_hour=0,per_day=0,per_year=0,per_1m=0,per_10m=0,per_100m=0;
    QString hour_at,m100_at;
    for(const Mark &m:marks)
    {
        auto shift=[&](double la,double lo,double when_mjd,double &de,double &dn)
        {
            const MapDatum::Placed p=md.place(MapDatum::Wgs84,la,lo,m.h,when_mjd);
            de=p.de;
            dn=p.dn;
        };
        double e0=0,n0=0,e1=0,n1=0;
        shift(m.lat,m.lon,today,e0,n0);
        shift(m.lat,m.lon,today+1.0/24,e1,n1);
        if(std::hypot(e1-e0,n1-n0)>per_hour){per_hour=std::hypot(e1-e0,n1-n0);hour_at=m.code;}
        shift(m.lat,m.lon,today+1,e1,n1);
        per_day=std::max(per_day,std::hypot(e1-e0,n1-n0));
        shift(m.lat,m.lon,today+365.25,e1,n1);
        per_year=std::max(per_year,std::hypot(e1-e0,n1-n0));
        double me=0,mn=0;
        gnss::grs80_metres_per_degree(m.lat,me,mn);
        for(const double dist:{1.0,10.0,100.0})
        {
            double worst=0;
            for(int k=0;k<8;k++)
            {
                const double az=k*M_PI/4;
                shift(m.lat+dist*std::cos(az)/mn,m.lon+dist*std::sin(az)/me,today,e1,n1);
                worst=std::max(worst,std::hypot(e1-e0,n1-n0));
            }
            if(dist==1.0)per_1m=std::max(per_1m,worst);
            else if(dist==10.0)per_10m=std::max(per_10m,worst);
            else if(worst>per_100m){per_100m=worst;m100_at=m.code;}
        }
    }
    std::printf("a mark's shift into NZGD2000 changes by at most: %.4f mm in an hour (%s), %.3f mm in a day, %.1f mm in a year; "
                "%.4f mm over 1 m, %.3f mm over 10 m, %.3f mm over 100 m (%s)\n",
                per_hour*1e3,qPrintable(hour_at),per_day*1e3,per_year*1e3,per_1m*1e3,per_10m*1e3,per_100m*1e3,qPrintable(m100_at));
    CHECK((per_hour<1e-5)&&(per_day<3e-4));

    //what a conversion costs: fixes a few metres about each mark, WGS84 at
    //their time to NZGD2000 (the map's per fix), and the other way
    std::mt19937_64 rng(3);
    std::normal_distribution<double> g(0,1);
    const int per_mark=2000;
    QElapsedTimer et;
    et.start();
    double sink=0;
    for(const Mark &m:marks)for(int i=0;i<per_mark;i++)
    {
        const MapDatum::Placed p=md.place(MapDatum::Wgs84,m.lat+g(rng)*2e-5,m.lon+g(rng)*2e-5,m.h,today+i/86400.0);
        sink+=p.de;
    }
    const double us=et.nsecsElapsed()/1e3/(per_mark*marks.size());
    md.set_display(MapDatum::ShowItrf2020Today,today);
    et.restart();
    for(const Mark &m:marks)for(int i=0;i<per_mark;i++)
    {
        const MapDatum::Placed p=md.place(MapDatum::Nzgd2000,m.lat+g(rng)*2e-5,m.lon+g(rng)*2e-5,m.h,qQNaN());
        sink+=p.de;
    }
    const double us2=et.nsecsElapsed()/1e3/(per_mark*marks.size());
    std::printf("a conversion: %.1f us (WGS84 to NZGD2000), %.1f us (NZGD2000 to ITRF2020 today), %d of each (%.0f)\n",
                us,us2,per_mark*(int)marks.size(),sink*0);
    CHECK((us<100)&&(us2<100));
    test_map_reconvert(model,marks);
}

//(run the event loop until COND, or SECONDS pass; whether it came)
static bool wait_until(const std::function<bool()> &cond,double seconds)
{
    QElapsedTimer t;
    t.start();
    while(t.elapsed()<seconds*1000)
    {
        if(cond())return true;
        QApplication::processEvents(QEventLoop::AllEvents,50);
        QThread::msleep(10);
    }
    return cond();
}

//LINZ's files fetched by themselves (datumfetch.h; 9 Dec 2026, the user on
//the mini PC: Automatic, LINZ's model never downloaded there, so the map said
//"WGS84 as measured (no deformation model)"). Never the network: the
//sources a cache's sources.conf names are local files the test writes (a
//path is a source as a URL is: the small model zipped in LINZ's layout, the
//small geoid), fetched by gnss_datum, the build's (src/build beside
//gui/build, or GNSS_DATUM_PROGRAM), else a stand-in script that copies
//them as gnss_datum would. Then:
//  - NZGD2000 chosen, where not known: both fetched, the note while they
//    come ("downloading LINZ's deformation model and NZGeoid2016, 23 MB…")
//    in the model's and the geoid's notes, the model loaded and the note
//    gone after, the log's lines; not again;
//  - a source that hasn't the file: failed, the note there was kept with
//    why; not tried again by itself (consider again: nothing); Retry (the
//    map's link, MapDatum::request_fetch) once more each time, and once the
//    source has it, fetched;
//  - "Download LINZ's datum files when needed" off: nothing;
//  - Automatic: not where the receiver isn't known yet, not in London, in
//    New Zealand both;
//  - the map: its badge and key say it's downloading; a failure keeps "no
//    deformation model" with why, Retry and Settings, Datums, each link
//    doing what it says
static void test_auto_fetch(const QString &dir)
{
    const QString root=dir+"/auto_fetch";
    QDir(root).removeRecursively();
    QDir().mkpath(root);
    //(the sources' files: the model as LINZ's zip has it, model/..., and the geoid)
    const QString model_dir=small_model(root+"/src");
    QVector<zipwriter::Member> members;
    {
        QDirIterator it(model_dir,QDir::Files,QDirIterator::Subdirectories);
        while(it.hasNext())
        {
            const QString f=it.next();
            QFile x(f);
            if(!x.open(QIODevice::ReadOnly))continue;
            members.push_back({QDir(model_dir).relativeFilePath(f),x.readAll(),QDateTime()});
        }
    }
    QString zerr;
    const QString model_zip=root+"/src/linz_model.zip";
    CHECK(zipwriter::save(model_zip,members,zerr));
    const QString geoid_sid=small_geoid(root+"/src");
    //(gnss_datum: the build's, else a stand-in)
    QString program=qEnvironmentVariable("GNSS_DATUM_PROGRAM");
    const QString built=QDir::cleanPath(QCoreApplication::applicationDirPath()+"/../../src/build/gnss_datum");
    if(program.isEmpty()&&QFileInfo(built).isExecutable())program=built;
    bool stand_in=false;
#ifdef Q_OS_UNIX
    if(program.isEmpty())
    {
        //(gnss_datum --cache C --info --json [--no-geoid], as far as the GUI
        //reads it: each kind's first source copied into C/datum under its
        //name when it isn't there, its answer as JSON)
        program=root+"/bin/gnss_datum";
        write_file(program,
            "#!/bin/sh\n"
            "cache=\"\"; geoid=1\n"
            "while [ $# -gt 0 ]; do case \"$1\" in --cache) cache=\"$2\"; shift;; --no-geoid) geoid=0;; esac; shift; done\n"
            "mkdir -p \"$cache/datum\"\n"
            "one() {\n"
            "  src=$(awk -v k=\"$1\" '$1==k {print $3; exit}' \"$cache/sources.conf\")\n"
            "  name=$(basename \"$src\"); out=\"$cache/datum/$name\"\n"
            "  if [ ! -f \"$out\" ]; then\n"
            "    if [ -f \"$src\" ]; then cp \"$src\" \"$out\"; fi\n"
            "  fi\n"
            "  if [ -f \"$out\" ]; then printf '{\"kind\": \"%s\", \"file\": \"%s\", \"path\": \"%s\", \"cached\": true, \"loaded\": true}' \"$1\" \"$name\" \"$out\"\n"
            "  else printf '{\"kind\": \"%s\", \"file\": \"%s\", \"path\": \"%s\", \"cached\": false, \"loaded\": false, \"action\": \"not downloaded: no source had %s\"}' \"$1\" \"$name\" \"$out\" \"$name\"; fi\n"
            "}\n"
            "printf '{\"model\": '; one DEFMODEL\n"
            "if [ $geoid = 1 ]; then printf ', \"geoid\": '; one GEOID; fi\n"
            "printf '}\\n'\n");
        QFile::setPermissions(program,QFileDevice::ReadOwner|QFileDevice::WriteOwner|QFileDevice::ExeOwner);
        stand_in=true;
    }
#endif
    if(program.isEmpty())
    {
        std::printf("LINZ's files fetched by themselves: no gnss_datum (src/build) and no stand-in here: skipped\n");
        return;
    }
    //(a products' cache whose sources name these files)
    auto cache_with=[&](const QString &name,const QString &model_src,const QString &geoid_src)
    {
        const QString c=root+"/"+name;
        QDir().mkpath(c);
        write_file(pppjob::sources_file(c),pppjob::sources_text({{"DEFMODEL","any",model_src},{"GEOID","any",geoid_src}}));
        QSettings st;
        st.setValue("ppp/cache_dir",c);
        return c;
    };
    QSettings st;
    st.remove("map/cx");
    st.remove("map/cy");
    st.setValue("datums/auto_download",true);
    QStringList said;
    double mb=0;
    for(const char *id:{"nzgd2000-model","nzgeoid2016"})
        if(const gnss::DatumFileDef *f=gnss::datum_file_find(id))mb+=f->bytes/1e6;
    const QString coming=QString::fromUtf8("downloading LINZ's deformation model and NZGeoid2016, %1 MB…").arg(std::round(mb),0,'f',0);

    //1: NZGD2000 chosen, where not known: both fetched
    {
        const QString c=cache_with("cache1",model_zip,geoid_sid);
        st.setValue("map/datum","nzgd2000");
        MapDatum md;
        md.reload();
        CHECK(!md.have_model()&&md.model_path().endsWith("/datum/linz_model.zip")&&md.geoid_path().endsWith("/datum/test_geoid.sid"));
        const QString before=md.model_note();
        DatumFetch f(&md);
        f.set_program(program);
        QObject::connect(&f,&DatumFetch::changed,[&said](const QString &l){if(!l.isEmpty())said<<l;});
        f.consider();
        CHECK(f.state()==DatumFetch::State::Downloading);
        std::printf("  while it comes: \"%s\" (the model's note was \"%s\")\n",qPrintable(md.model_note()),qPrintable(before));
        CHECK((f.note()==coming)&&(md.fetch_note()==coming)&&!md.fetch_failed());
        CHECK((md.model_note()==coming)&&(md.geoid_note()==coming));
        CHECK(wait_until([&]{return f.state()!=DatumFetch::State::Downloading;},30));
        CHECK(f.state()==DatumFetch::State::Done);
        CHECK(md.have_model()&&md.model_note().isEmpty()&&md.fetch_note().isEmpty());
        CHECK(QFileInfo::exists(c+"/datum/linz_model.zip")&&QFileInfo::exists(c+"/datum/test_geoid.sid"));
        //(the geoid read on its thread)
        CHECK(wait_until([&]{return md.have_geoid();},10));
        //(positions in NZGD2000 now: a fix of today moved by the model)
        const MapDatum::Placed p=md.place(MapDatum::Wgs84,-41.0,175.0,30.0,MapDatum::now_mjd());
        CHECK(p.in_datum&&p.moved);
        for(const QString &l:said)std::printf("  the log: %s\n",qPrintable(l));
        CHECK((said.size()==2)&&said.value(0).startsWith(coming.left(1).toUpper()+coming.mid(1)+" into the products' cache")&&
              said.value(1).startsWith("LINZ's deformation model and NZGeoid2016 downloaded into the products' cache: positions "
                                       "are shown in NZGD2000"));
        //(once: nothing more to fetch)
        f.consider();
        CHECK(f.runs()==1);
    }
    //2: a source without the file: failed, said, not again by itself; Retry
    {
        const QString missing_zip=root+"/src/not_yet/linz_model.zip";
        cache_with("cache2",missing_zip,geoid_sid);
        MapDatum md;
        md.reload();
        const QString before=md.model_note();
        DatumFetch f(&md);
        f.set_program(program);
        f.consider();
        CHECK(wait_until([&]{return f.state()!=DatumFetch::State::Downloading;},30));
        CHECK(f.state()==DatumFetch::State::Failed);
        std::printf("  a source without it: \"%s\"\n",qPrintable(md.model_note()));
        CHECK(md.fetch_failed()&&f.note().startsWith("the automatic download failed: the model: ")&&
              f.note().contains("linz_model.zip"));
        CHECK(md.model_note().startsWith(before+"; the automatic download failed: "));
        //(the geoid came, the model didn't)
        CHECK(wait_until([&]{return md.have_geoid();},10)&&!md.have_model());
        //(not again by itself: the default chosen again, the minute's look)
        f.consider();
        md.reload();
        wait_until([]{return false;},0.3);
        CHECK(f.runs()==1);
        //(Retry, the map's link: once more, failing again)
        md.request_fetch();
        CHECK(wait_until([&]{return (f.runs()==2)&&(f.state()!=DatumFetch::State::Downloading);},30));
        CHECK(f.state()==DatumFetch::State::Failed);
        //(the source has it now: Retry fetches it)
        QDir().mkpath(QFileInfo(missing_zip).absolutePath());
        QFile::copy(model_zip,missing_zip);
        md.request_fetch();
        CHECK(wait_until([&]{return (f.runs()==3)&&(f.state()!=DatumFetch::State::Downloading);},30));
        CHECK((f.state()==DatumFetch::State::Done)&&md.have_model()&&!md.fetch_failed()&&md.model_note().isEmpty());
    }
    //3: the tick off: nothing
    {
        cache_with("cache3",model_zip,geoid_sid);
        st.setValue("datums/auto_download",false);
        MapDatum md;
        md.reload();
        DatumFetch f(&md);
        f.set_program(program);
        f.consider();
        wait_until([]{return false;},0.3);
        CHECK((f.runs()==0)&&(f.state()==DatumFetch::State::Idle)&&md.fetch_note().isEmpty());
        st.setValue("datums/auto_download",true);
    }
    //4: Automatic: where not known, nothing yet; in London nothing; in New Zealand both
    {
        const QString c=cache_with("cache4",model_zip,geoid_sid);
        st.setValue("map/datum","auto");
        MapDatum md;
        md.reload();
        DatumFetch f(&md);
        f.set_program(program);
        md.set_automatic(qQNaN(),qQNaN());
        f.consider();
        CHECK((md.display()==MapDatum::ShowNzgd2000)&&(f.runs()==0));
        md.set_automatic(51.507,-0.128);
        f.consider();
        CHECK(f.runs()==0);
        bool model=true,geoid=true;
        DatumFetch::needed(&md,model,geoid);
        CHECK(!model&&!geoid);
        //(a fix in New Zealand: MapDatum's changed() is enough)
        md.set_automatic(-41.2865,174.7762);
        CHECK(f.runs()==1);
        CHECK(wait_until([&]{return f.state()!=DatumFetch::State::Downloading;},30));
        CHECK((f.state()==DatumFetch::State::Done)&&QFileInfo::exists(c+"/datum/linz_model.zip"));
        st.setValue("map/datum","nzgd2000");
    }
    //5: the map's badge and key, and their links
    {
        MapDatum *shared=MapDatum::shared();
        QString err;
        shared->use_model(QString(),err);
        //(the receiver in New Zealand, Automatic: NZGD2000)
        shared->set_automatic(-41.2865,174.7762);
        MapTab tab;
        tab.resize(1200,800);
        tab.show();
        QApplication::processEvents();
        QLabel *key=tab.findChild<QLabel*>("map_key");
        CHECK(key);
        if(key)
        {
            shared->set_fetch_note(coming,false);
            QApplication::processEvents();
            std::printf("  the map, downloading: badge \"%s\"\n",qPrintable(tab.map_view()->datum_badge()));
            //(pictures when AUTO_FETCH_SHOT names a folder)
            const QString shots=qEnvironmentVariable("AUTO_FETCH_SHOT");
            if(!shots.isEmpty())
            {
                QDir().mkpath(shots);
                tab.grab().save(shots+"/map_downloading.png");
            }
            CHECK(tab.map_view()->datum_badge().endsWith(" · "+coming));
            CHECK(key->text().contains((coming.left(1).toUpper()+coming.mid(1)).toHtmlEscaped()+": the map is drawn in NZGD2000 when it's here"));
            shared->set_fetch_note("the automatic download failed: the model: no source had x.zip",true);
            QApplication::processEvents();
            std::printf("  the map, failed: badge \"%s\"\n",qPrintable(tab.map_view()->datum_badge()));
            if(!shots.isEmpty())tab.grab().save(shots+"/map_failed.png");
            CHECK(tab.map_view()->datum_badge().endsWith(" · no deformation model"));
            CHECK(key->text().contains("the automatic download failed: the model: no source had x.zip")&&
                  key->text().contains("<a href='datum-retry'>Retry</a>")&&key->text().contains("<a href='datum-settings'>Settings, Datums</a>"));
            int retries=0,pages=0;
            QObject::connect(shared,&MapDatum::fetch_requested,[&retries]{retries++;});
            QObject::connect(&tab,&MapTab::datums_requested,[&pages]{pages++;});
            emit key->linkActivated("datum-retry");
            emit key->linkActivated("datum-settings");
            CHECK((retries==1)&&(pages==1));
            shared->set_fetch_note(QString(),false);
        }
    }
    std::printf("LINZ's files fetched by themselves (%s): once, the note while they come, the model then used; a failure "
                "said and kept, Retry; not with the tick off; Automatic waits for New Zealand; the map's badge and key\n",
                stand_in?"a stand-in gnss_datum":qPrintable("gnss_datum "+program));
}

int main(int argc,char *argv[])
{
    //(the GUI's folders and settings in a folder of the test's own, never
    //the user's: the map looks for the products' cache in Documents)
    QTemporaryDir dir;
    if(!dir.isValid())
    {
        std::fprintf(stderr,"no temporary folder\n");
        return 1;
    }
    for(const char *v:{"HOME","XDG_CONFIG_HOME","XDG_DATA_HOME","XDG_CACHE_HOME"})qputenv(v,dir.path().toLocal8Bit());
    if(qEnvironmentVariableIsEmpty("QT_QPA_PLATFORM"))qputenv("QT_QPA_PLATFORM","offscreen");
    QApplication app(argc,argv);
    QCoreApplication::setOrganizationName("gnss_receiver_tests");
    QCoreApplication::setApplicationName("gnss_gui_datum_tests");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,dir.path());
#ifdef Q_OS_WIN
    //(Windows: HOME doesn't move Documents, where the products' cache is by
    //default: the user's own. The test's folder's instead, as elsewhere)
    QSettings().setValue("ppp/cache_dir",QDir(dir.path()).filePath("Documents/gnss_products"));
#endif
    //(the times in UTC alone, the default, as these tests' words have them;
    //test_times has local time in brackets too)
    TimeShown::set_local_too(false);
    test_words();
    test_no_model();
    test_small_model(dir.path());
    test_ppp_snap(small_model(dir.path()));
    test_nztm();
    test_displays(small_model(dir.path()));
    test_point_datums();
    test_menus();
    test_framework_views();
    test_lights();
    test_times();
    test_time_rule();
    test_status_text(dir.path());
    test_automatic(dir.path());
    test_auto_fetch(dir.path());
    const QString model=qEnvironmentVariable("GNSS_DATUM_MODEL"),program=qEnvironmentVariable("GNSS_DATUM_PROGRAM"),
                  marks=qEnvironmentVariable("GNSS_DATUM_MARKS");
    if(!model.isEmpty()&&!program.isEmpty()&&!marks.isEmpty())test_linz(model,program,marks);
    else std::printf("LINZ's files not given (GNSS_DATUM_MODEL, GNSS_DATUM_PROGRAM, GNSS_DATUM_MARKS): the PositioNZ marks skipped\n");
    if(failures)
    {
        std::fprintf(stderr,"gnss_gui_datum_tests: %d check(s) FAILED\n",failures);
        return 1;
    }
    std::printf("gnss_gui_datum_tests: all passed\n");
    return 0;
}
