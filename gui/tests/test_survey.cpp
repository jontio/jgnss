//gnss_gui_survey_tests: the survey fixes of 8 December (survey-fixes).
//
//  - points.json from older builds loads unchanged, and keeps its old fields
//    (and their meaning for older builds) when it's saved again; PPP points
//    saved as "standalone" read as PPP's own kind;
//  - two jgnss on one points.json (two SurveyPoints on one file, as two
//    processes have it): nothing either adds, changes or deletes is lost;
//    an edit made in both, the later stands; an edit beats a delete;
//  - the file's earlier versions kept (the newest N), one put back; Undo of
//    deletes and edits, routes and the reference with them;
//  - heights: NZVD2016 = NZGD2000 h - N(NZGeoid2016) on a geoid the test
//    writes, EGM96 outside it; a typed height in each system to ellipsoidal;
//    one typed in NZVD2016 before the geoid's loaded, worked out once it is;
//    a point marked with the antenna on a pole is the mark's;
//  - exports in one datum: each format parsed back (CSV, the surveyors'
//    CSV, GeoJSON, KML, GPX, DXF, LandXML), NZTM2000 against the GUI's own,
//    a point that can't be put in the datum left out and named;
//  - staking out: a typed point within the tolerance with RTK fixed (not a
//    metre), cut and fill with the pole taken off.
//  - (survey-fixes-2) GPX and KML in WGS84 now by default, from the command
//    line and in the dialog, which keeps their datum apart from the other
//    formats' and warns when it's overridden; heights typed before 8
//    December marked, re-interpreted only when asked (NZVD2016,
//    ellipsoidal, or kept EGM96), undoably; the Map's comparison with the
//    reference (and so the RTK tab's) with the pole taken off the fixes.
//  - (datum-decisions-1209) points made on the map (dropped, typed as the
//    map shows them, dragged) kept in the default datum and its epoch then,
//    never moved by a later default; an old map-frame point a datum not
//    known like any. GeoJSON's crs by its EPSG code (the ITRFs' too); a
//    plate's frame, which has none, warned. Points dropped under a plate's
//    frame exported where they were dropped (until 9 Dec read as ITRF2020
//    as at today).
//With LINZ's files (never in the repository):
//  GNSS_DATUM_GEOID=nzgeoid2016_sid.zip GNSS_DATUM_MODEL=...zip
//  GNSS_DATUM_PROGRAM=.../gnss_datum GNSS_DATUM_MARKS=a folder of MARK.json
//every PositioNZ mark's NZVD2016 height, the GUI's against gnss_datum's own
//and LINZ's published one.

#include "exportdialog.h"
#include "geodesy.h"
#include "heights.h"
#include "mapdatum.h"
#include "maptab.h"
#include "points.h"
#include "pointsexport.h"
#include "receiversettings.h"
#include "stakeout.h"
#include "typepointdialog.h"

#include "../../src/gnss/datum.h"
#include "../../src/gnss/datums.h"
#include "../../src/gnss/geoid.h"

#include <QApplication>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDir>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QProcess>
#include <QPushButton>
#include <QSettings>
#include <QTemporaryDir>
#include <QXmlStreamReader>

#include <cmath>
#include <cstdio>

static int failures=0;

#define CHECK(c) do{\
    if(!(c)){std::fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#c);++failures;}\
}while(0)

static QString tmp;

static void write_file(const QString &path,const QByteArray &text)
{
    QDir().mkpath(QFileInfo(path).absolutePath());
    QFile f(path);
    if(f.open(QIODevice::WriteOnly))f.write(text);
}

static QJsonObject read_json(const QString &path)
{
    QFile f(path);
    if(!f.open(QIODevice::ReadOnly))return QJsonObject();
    return QJsonDocument::fromJson(f.readAll()).object();
}

//a points.json as main's builds (before 8 December) wrote it
static QJsonObject old_point(const QString &id,const QString &name,const QString &mode,const QString &datum,double lat,double lon,
                             double h,double h_msl,const QString &note=QString())
{
    QJsonObject o;
    o["id"]=id;
    o["name"]=name;
    o["note"]=note;
    o["utc"]="2026-12-05T02:10:00Z";
    o["lat"]=lat;
    o["lon"]=lon;
    o["height"]=std::isfinite(h)?QJsonValue(h):QJsonValue();
    o["height_msl"]=std::isfinite(h_msl)?QJsonValue(h_msl):QJsonValue();
    o["mode"]=mode;
    o["n"]=(mode=="map")?0:30;
    o["seen"]=(mode=="map")?0:30;
    o["seconds"]=(mode=="map")?QJsonValue():QJsonValue(29.0);
    o["scatter_enu"]=QJsonArray{0.002,0.003,0.004};
    o["sigma_h"]=0.006;
    o["sigma_v"]=0.012;
    o["datum"]=datum;
    o["base"]=(mode=="fixed")?"WGTN00NZL0":"";
    return o;
}

static QJsonObject old_file()
{
    QJsonArray a;
    a.push_back(old_point("a1","P1","fixed","NZGD2000",-41.2888,174.7770,20.5,8.1));
    a.push_back(old_point("a2","Tree","sbas","WGS84",-41.2889,174.7771,21.0,8.6));
    a.push_back(old_point("a3","Fix","standalone","WGS84",-41.2890,174.7772,22.0,9.6));
    //(the PPP tab's point before 8 December: standalone, one over no time)
    QJsonObject ppp=old_point("a4","PPP 6 Dec 2026","standalone","NZGD2000",-41.2891,174.7773,20.4,8.0,
                              "PPP, the antenna reference point, Wuhan final; NZGD2000 by LINZ's deformation model 20180701, heights above sea level NZVD2016");
    ppp["n"]=1;
    ppp["seen"]=1;
    ppp["seconds"]=0.0;
    ppp["epoch"]="2026-12-06T12:00:00Z";
    a.push_back(ppp);
    //(typed: its height above sea level, taken as EGM96's at the receiver)
    QJsonObject typed=old_point("a5","BM1","map","NZGD2000",-41.2892,174.7774,19.25,6.85);
    typed["height_from"]="typed";
    a.push_back(typed);
    QJsonObject shown=old_point("a6","Fence","float","NZGD2000",-41.2893,174.7775,20.9,8.5);
    shown["show_datum"]="nztm2000";
    a.push_back(shown);
    QJsonObject r;
    r["id"]="r1";
    r["name"]="Route 1";
    r["points"]=QJsonArray{"a1","a5","a6"};
    r["at"]=1;
    QJsonObject o;
    o["what"]="JGNSS's survey points";
    o["points"]=a;
    o["routes"]=QJsonArray{r};
    o["reference"]="a5";
    return o;
}

static void test_old_file()
{
    const QString f=tmp+"/old/points.json";
    const QJsonObject was=old_file();
    write_file(f,QJsonDocument(was).toJson());
    {
        SurveyPoints pts(nullptr,f);
        CHECK(pts.list().size()==6);
        CHECK(pts.routes().size()==1);
        CHECK(pts.reference_id()=="a5");
        //each field as it was
        const QJsonArray a=was.value("points").toArray();
        for(int k=0;(k<a.size())&&(k<pts.list().size());k++)
        {
            const QJsonObject o=a[k].toObject();
            const SurveyPoint &p=pts.list().at(k);
            CHECK(p.id==o.value("id").toString());
            CHECK(p.name==o.value("name").toString());
            CHECK(p.note==o.value("note").toString());
            CHECK(p.lat==o.value("lat").toDouble());
            CHECK(p.lon==o.value("lon").toDouble());
            CHECK(p.h==o.value("height").toDouble());
            CHECK(p.h_msl==o.value("height_msl").toDouble());
            CHECK(p.datum==o.value("datum").toString());
            CHECK(p.utc==o.value("utc").toString());
            CHECK(p.n==o.value("n").toInt());
            CHECK(p.sigma_h==o.value("sigma_h").toDouble());
            CHECK(p.antenna_height==0);
        }
        //(the kinds: the PPP point is PPP's; heights' systems as they were had)
        CHECK(pts.list().at(3).mode==7);
        CHECK(pts.list().at(3).height_system=="nzvd2016");
        CHECK(pts.list().at(0).mode==4&&pts.list().at(0).height_system=="egm96");
        CHECK(pts.list().at(4).mode==6&&pts.list().at(4).height_from=="typed");
        CHECK(pts.list().at(5).show_datum=="nztm2000");
        //saved again (a note changed): the old fields kept, as older builds read them
        pts.set_note(0,"changed");
    }
    const QJsonObject now=read_json(f);
    const QJsonArray a0=was.value("points").toArray(),a1=now.value("points").toArray();
    CHECK(a0.size()==a1.size());
    for(int k=0;(k<a0.size())&&(k<a1.size());k++)
    {
        const QJsonObject o=a0[k].toObject(),n=a1[k].toObject();
        for(auto it=o.constBegin();it!=o.constEnd();++it)
        {
            if((k==0)&&(it.key()=="note"))continue;
            if(n.value(it.key())!=it.value())std::fprintf(stderr,"  point %d's %s changed\n",k,qPrintable(it.key()));
            CHECK(n.value(it.key())==it.value());
        }
    }
    //(the PPP point is still "standalone" to an older build, with its kind beside it)
    CHECK(a1[3].toObject().value("mode").toString()=="standalone");
    CHECK(a1[3].toObject().value("kind").toString()=="ppp");
    CHECK(now.value("routes")==was.value("routes"));
    CHECK(now.value("reference")==was.value("reference"));
    //(a field from a newer build, unknown here: kept through a save)
    {
        QJsonObject o=now;
        QJsonArray a=o.value("points").toArray();
        QJsonObject p=a[1].toObject();
        p["from_the_future"]="kept";
        a[1]=p;
        o["points"]=a;
        write_file(f,QJsonDocument(o).toJson());
        SurveyPoints pts(nullptr,f);
        pts.set_name(2,"Fix 2");
    }
    CHECK(read_json(f).value("points").toArray()[1].toObject().value("from_the_future").toString()=="kept");
    std::printf("points.json from older builds: loads unchanged, keeps its fields saved again, a newer build's kept: ok\n");
}

static SurveyPoint point(const QString &name,double lat,double lon,double h,int mode=4,const QString &datum="NZGD2000")
{
    SurveyPoint p;
    p.name=name;
    p.lat=lat;
    p.lon=lon;
    p.h=h;
    p.h_msl=h-12.4;
    p.mode=mode;
    p.datum=datum;
    p.n=p.seen=10;
    p.seconds=9;
    p.sigma_h=0.006;
    p.sigma_v=0.012;
    p.utc="2026-12-07T01:00:00Z";
    return p;
}

static int row_named(const SurveyPoints &s,const QString &name)
{
    for(int i=0;i<s.list().size();i++)if(s.list().at(i).name==name)return i;
    return -1;
}

static void test_two_instances()
{
    const QString f=tmp+"/two/points.json";
    SurveyPoints a(nullptr,f),b(nullptr,f);
    QStringList notes;
    QObject::connect(&b,&SurveyPoints::note,[&notes](const QString &t){notes<<t;});
    //each adds one: both kept (the review's case: B's alone was kept)
    a.add(point("from A",-36.8490,174.7630,30));
    b.add(point("from B",-36.8500,174.7600,31));
    CHECK(read_json(f).value("points").toArray().size()==2);
    CHECK(b.list().size()==2);
    a.sync_now();
    CHECK(a.list().size()==2);
    CHECK(row_named(a,"from B")>=0);
    //A deletes its own, B renames its own: both
    a.remove({row_named(a,"from A")});
    b.set_name(row_named(b,"from B"),"B renamed");
    {
        const QJsonArray p=read_json(f).value("points").toArray();
        CHECK(p.size()==1);
        CHECK(p.at(0).toObject().value("name").toString()=="B renamed");
    }
    a.sync_now();
    CHECK((a.list().size()==1)&&(a.list().at(0).name=="B renamed"));
    //an edit in both: the later (B's) stands, and it's said
    a.add(point("shared",-36.8510,174.7610,32));
    b.sync_now();
    a.set_note(row_named(a,"shared"),"A's note");
    notes.clear();
    b.set_note(row_named(b,"shared"),"B's note");
    a.sync_now();
    CHECK(a.list().at(row_named(a,"shared")).note=="B's note");
    bool said=false;
    for(const QString &t:notes)said|=t.contains("edited in both");
    CHECK(said);
    //deleted in A, edited in B since: the edit stands
    a.remove({row_named(a,"shared")});
    b.set_note(row_named(b,"shared"),"edited after A deleted it");
    a.sync_now();
    CHECK(row_named(a,"shared")>=0);
    //a route made in A, a point dropped in B: both
    a.add_route("A's route",{row_named(a,"shared"),row_named(a,"B renamed")});
    b.add(point("B again",-36.8520,174.7620,33));
    a.sync_now();
    CHECK((a.routes().size()==1)&&(row_named(a,"B again")>=0));
    CHECK(b.routes().size()==1);
    //(the file: everything, once)
    CHECK(read_json(f).value("points").toArray().size()==3);
    //a point dropped in each, named as they're dropped: the second sees the
    //first's (P1) before naming its own (P2), as two GUIs started on a fresh
    //profile do (the review's t_two.sh)
    {
        const QString g=tmp+"/two-fresh/points.json";
        SurveyPoints c(nullptr,g),d(nullptr,g);
        const int rc=c.add_dropped(-36.8490,174.7630);
        const int rd=d.add_dropped(-36.8500,174.7600);
        CHECK((rc>=0)&&(rd>=0));
        CHECK(c.list().value(rc).name=="P1");
        CHECK(d.list().value(rd).name=="P2");
        CHECK(read_json(g).value("points").toArray().size()==2);
        //a delete in C undone after D has saved since: the point's back, and
        //D's change stays
        c.sync_now();
        c.remove({c.row_of(c.list().value(rc).id)});
        d.sync_now();
        CHECK(d.list().size()==1);
        d.set_note(0,"D's note");
        c.undo();
        CHECK(c.list().size()==2);
        const QJsonArray pa=read_json(g).value("points").toArray();
        CHECK(pa.size()==2);
        bool noted=false;
        for(const QJsonValue &v:pa)noted|=(v.toObject().value("note").toString()=="D's note");
        CHECK(noted);
    }
    std::printf("two GUIs on one points.json: adds, deletes, renames, routes all kept; an edit in both, the later; an edit beats a delete; "
                "the second's new point named after the first's; an undo after the other's save: ok\n");
}

static void test_backups_undo()
{
    QSettings().setValue("survey/backups",3);
    const QString f=tmp+"/undo/points.json";
    SurveyPoints s(nullptr,f);
    for(int k=0;k<6;k++)s.add(point(QString("U%1").arg(k),-41.0+k*0.001,174.9,30));
    //(before each change the file as it was: the newest three)
    CHECK(s.backups().size()==3);
    int np=0,nr=0;
    CHECK(SurveyPoints::count_in(s.backups().value(0),np,nr)&&(np==5));
    //a delete taken back: the point where it was, on its route, the reference
    s.add_route("R",{0,1,2});
    s.set_reference(s.list().at(1).id);
    const QString id1=s.list().at(1).id;
    s.remove({1});
    CHECK((s.list().size()==5)&&s.reference_id().isEmpty());
    CHECK(s.routes().at(0).points.size()==2);
    CHECK(s.can_undo()&&s.undo_text()=="delete U1");
    s.undo();
    CHECK((s.list().size()==6)&&(s.list().at(1).id==id1));
    CHECK(s.reference_id()==id1);
    CHECK(s.routes().at(0).points==QStringList({s.list().at(0).id,id1,s.list().at(2).id}));
    //an edit taken back
    s.set_name(2,"renamed");
    s.undo();
    CHECK(s.list().at(2).name=="U2");
    //the antenna height set again: the mark's heights, and back
    const double h=s.list().at(3).h;
    s.set_antenna_height(3,1.5);
    CHECK(std::fabs(s.list().at(3).h-(h-1.5))<1e-9);
    s.undo();
    CHECK(std::fabs(s.list().at(3).h-h)<1e-9);
    //(the file has it too)
    CHECK(read_json(f).value("points").toArray().size()==6);
    //a version put back, and that undone
    const QString oldest=s.backups().last();
    int n_old=0,r_old=0;
    SurveyPoints::count_in(oldest,n_old,r_old);
    QString err;
    CHECK(s.restore(oldest,err));
    CHECK(s.list().size()==n_old);
    s.undo();
    CHECK(s.list().size()==6);
    QSettings().remove("survey/backups");
    std::printf("backups (the newest 3), Undo of delete, edit, antenna height and a version put back: ok\n");
}

//(a geoid in LINZ's Sideris text: 25 to 60 S, 160 to 190 E every degree,
//N = 10 + 0.1 (lon - 170) - 0.05 (lat + 40))
static double geoid_n(double lat,double lon)
{
    return 10+0.1*(lon-170)-0.05*(lat+40);
}

static QString small_geoid()
{
    QByteArray t="36 31 -25.0 160.0 60.0 60.0\n";
    for(int r=0;r<36;r++)
    {
        for(int c=0;c<31;c++)t+=QByteArray::number(geoid_n(-25.0-r,160.0+c),'f',4)+" ";
        t+="\n";
    }
    const QString f=tmp+"/geoid/test_geoid.sid";
    write_file(f,t);
    return f;
}

static void test_heights()
{
    MapDatum *md=MapDatum::shared();
    QString err;
    md->use_model(QString(),err);
    CHECK(md->use_geoid(small_geoid(),err));
    CHECK(md->have_geoid());
    //NZVD2016: NZGD2000 h less N there (the grid's bilinear, the test's linear: exact)
    SurveyPoint p=point("H",-41.25,174.75,20.0);
    const heights::Height sl=heights::sea_level(p);
    CHECK(sl.system==heights::Nzvd2016);
    CHECK(std::fabs(sl.value-(20.0-geoid_n(-41.25,174.75)))<1e-4);
    //(outside the grid: EGM96's, named)
    SurveyPoint q=point("Far",51.5,-0.12,60.0);
    const heights::Height ql=heights::sea_level(q);
    CHECK(ql.system==heights::Egm96);
    CHECK(std::fabs(ql.value-(60.0-gnss::geoid_height_egm96(51.5,-0.12)))<1e-9);
    //a height typed in each system
    CHECK(std::fabs(heights::ellipsoidal_from(6.85,heights::Nzvd2016,-41.25,174.75)-(6.85+geoid_n(-41.25,174.75)))<1e-4);
    CHECK(std::fabs(heights::ellipsoidal_from(6.85,heights::Egm96,-41.25,174.75)-(6.85+gnss::geoid_height_egm96(-41.25,174.75)))<1e-9);
    CHECK(heights::ellipsoidal_from(6.85,heights::Ellipsoidal,-41.25,174.75)==6.85);
    CHECK(!std::isfinite(heights::ellipsoidal_from(6.85,heights::Nzvd2016,51.5,-0.12)));
    //a design point typed in NZVD2016: its ellipsoidal height by the geoid at the point
    const QString f=tmp+"/heights/points.json";
    SurveyPoints s(nullptr,f);
    SurveyPoint d;
    d.name="S1";
    d.lat=-41.30;
    d.lon=174.80;
    d.datum="NZGD2000";
    d.mode=8;
    const int r=s.add_typed(d,6.85,(int)heights::Nzvd2016);
    CHECK(r>=0);
    CHECK(s.list().at(r).design());
    CHECK(std::fabs(s.list().at(r).h-(6.85+geoid_n(-41.30,174.80)))<1e-4);
    CHECK(std::fabs(heights::sea_level(s.list().at(r)).value-6.85)<1e-9);
    CHECK(s.list().at(r).height_typed=="nzvd2016");
    //typed in NZVD2016 before NZGeoid2016's loaded: worked out once it is
    md->use_geoid(QString(),err);
    const int r2=s.add_typed(d,7.25,(int)heights::Nzvd2016);
    CHECK(!std::isfinite(s.list().at(r2).h));
    CHECK(heights::sea_level(s.list().at(r2)).system==heights::Nzvd2016);
    md->use_geoid(small_geoid(),err);
    CHECK(std::fabs(s.list().at(r2).h-(7.25+geoid_n(-41.30,174.80)))<1e-4);
    //an old typed height (before 8 December: EGM96's at the receiver) shown in NZVD2016 from its h
    //marking with the antenna 2 m above the mark: the mark's heights
    Snapshot snap;
    snap.t=100;
    snap.utc="2026-12-07T01:00:00.0Z";
    snap.fix.ok=true;
    snap.fix.lat=-41.29;
    snap.fix.lon=174.78;
    snap.fix.height=32.0;
    snap.fix.height_msl=32.0-gnss::geoid_height_egm96(-41.29,174.78);
    s.update_from(snap);
    s.start_mark("M1","",0,2.0);
    const int m=row_named(s,"M1");
    CHECK(m>=0);
    if(m>=0)
    {
        CHECK(s.list().at(m).antenna_height==2.0);
        CHECK(std::fabs(s.list().at(m).h-30.0)<1e-9);
        CHECK(std::fabs(s.list().at(m).antenna_h()-32.0)<1e-9);
        CHECK(std::fabs(heights::sea_level(s.list().at(m)).value-(30.0-geoid_n(-41.29,174.78)))<1e-4);
    }
    std::printf("heights: NZVD2016 = h - N, EGM96 outside the grid, typed in three systems, one waiting for the geoid, the antenna's height off: ok\n");
}

static void test_linz(const QString &geoid,const QString &model,const QString &program,const QString &marks)
{
    MapDatum *md=MapDatum::shared();
    QString err;
    if(!md->use_geoid(geoid,err)||!md->use_model(model,err))
    {
        std::fprintf(stderr,"LINZ's files didn't load: %s\n",qPrintable(err));
        CHECK(false);
        return;
    }
    int n=0,runs=0,published=0;
    double worst_prog=0,worst_pub=0;
    QString worst_code;
    for(const QString &fn:QDir(marks).entryList({"*.json"},QDir::Files,QDir::Name))
    {
        const QJsonObject o=read_json(QDir(marks).filePath(fn));
        const QJsonObject c=o.value("coordinate").toObject();
        if(c.value("coordsys").toString()!="NZGD2000")continue;
        const double lat=c.value("latitude").toDouble(qQNaN()),lon=c.value("longitude").toDouble(qQNaN()),h=c.value("height").toDouble(qQNaN());
        if(!std::isfinite(lat)||!std::isfinite(lon)||!std::isfinite(h))continue;
        SurveyPoint p=point(o.value("geodetic_code").toString(),lat,lon,h);
        const double gui=heights::nzvd2016(p);
        if(!std::isfinite(gui))continue;
        n++;
        //gnss_datum's own
        QProcess pr;
        pr.start(program,{"--model",model,"--geoid",geoid,"--from","nzgd2000","--llh",QString::number(lat,'f',10),QString::number(lon,'f',10),
                          QString::number(h,'f',4),"--epoch","2026-12-07","--json"});
        if(pr.waitForFinished(60000))
        {
            const QJsonObject j=QJsonDocument::fromJson(pr.readAllStandardOutput().trimmed()).object();
            const double hd=j.value("nzvd2016").toObject().value("height").toDouble(qQNaN());
            if(std::isfinite(hd))
            {
                runs++;
                //(gnss_datum prints 0.1 mm)
                const double dd=std::fabs(gui-hd);
                worst_prog=std::max(worst_prog,dd);
                CHECK(dd<=0.00006);
            }
        }
        //LINZ's published NZVD2016 height (AUTH)
        for(const QJsonValue &v:o.value("vdatum").toArray())
        {
            const QJsonObject vo=v.toObject();
            if(vo.value("coordsys").toString()!="NZVD2016")continue;
            for(const QJsonValue &hv:vo.value("height").toArray())
            {
                const QJsonObject ho=hv.toObject();
                if(ho.value("status").toString()!="AUTH")continue;
                const double hp=ho.value("height").toDouble(qQNaN());
                if(!std::isfinite(hp))continue;
                published++;
                const double dp=std::fabs(gui-hp);
                if(dp>worst_pub)
                {
                    worst_pub=dp;
                    worst_code=p.name;
                }
            }
        }
    }
    CHECK(n>=30);
    CHECK(runs==n);
    std::printf("PositioNZ marks: %d; the GUI's NZVD2016 against gnss_datum's at %d: worst %.4f m; against LINZ's published (AUTH) at %d: worst %.4f m (%s)\n",
                n,runs,worst_prog,published,worst_pub,qPrintable(worst_code));
    //(LINZ's published heights are the same h - N, to its millimetre)
    CHECK(worst_pub<=0.0015);
    QString e2;
    md->use_model(QString(),e2);
}

//(a DXF's group codes and values, a pair a line each)
static bool dxf_pairs(const QString &text,QVector<QPair<int,QString>> &pairs)
{
    QStringList l=text.split('\n');
    if(!l.isEmpty()&&l.last().isEmpty())l.removeLast();
    if(l.size()%2)return false;
    for(int k=0;k<l.size();k+=2)
    {
        bool ok=false;
        const int code=l[k].trimmed().toInt(&ok);
        if(!ok)return false;
        pairs.push_back({code,l[k+1]});
    }
    return true;
}

static void test_exports()
{
    MapDatum *md=MapDatum::shared();
    QString err;
    md->use_model(QString(),err);
    md->use_geoid(small_geoid(),err);
    md->set_display(MapDatum::ShowNzgd2000);
    QVector<SurveyPoint> v;
    v<<point("P1",-41.2888,174.7770,20.5);
    v<<point("P1",-41.2889,174.7771,20.6);          //(a second P1)
    SurveyPoint d=point("S1",-41.2890,174.7772,19.0,8);
    d.note="peg, to set out";
    d.sigma_h=d.sigma_v=qQNaN();
    v<<d;
    v<<point("Tree",-41.2891,174.7773,21.0,3,"WGS84");  //(WGS84: no model, so left out of NZGD2000)
    for(int k=0;k<v.size();k++)v[k].id=QString("id%1").arg(k);
    using namespace pointsexport;
    Options o;
    o.datum=MapDatum::ShowNzgd2000;
    o.heights=HNzvd2016;
    QStringList skipped;
    //CSV, every field
    o.format=CsvAll;
    QString t=text(v,{},v,o,&skipped);
    CHECK((skipped.size()==1)&&skipped.value(0).startsWith("Tree: "));
    {
        const QStringList lines=t.split('\n',Qt::SkipEmptyParts);
        QStringList data;
        for(const QString &x:lines)if(!x.startsWith('#'))data<<x;
        CHECK(data.size()==4);
        CHECK(data.value(0).startsWith("name,kind,lat_deg,lon_deg,height_m,height_system,"));
        const QStringList c=data.value(1).split(',');
        CHECK((c.value(0)=="P1")&&(c.value(1)=="rtk-fixed"));
        CHECK(std::fabs(c.value(2).toDouble()-(-41.2888))<1e-10);
        CHECK(std::fabs(c.value(4).toDouble()-(20.5-geoid_n(-41.2888,174.7770)))<1e-4);
        CHECK(c.value(5)=="NZVD2016");
        CHECK(t.contains("LINZ")&&t.contains("CC BY 4.0"));
        //(the note with a comma: quoted)
        CHECK(data.value(3).contains("\"peg, to set out\""));
    }
    //the surveyors' CSV: NZTM2000, whatever's chosen
    o.format=CsvSurvey;
    o.datum=MapDatum::ShowWgs84Today;
    t=text(v,{},v,o,nullptr);
    {
        const QStringList lines=t.split('\n',Qt::SkipEmptyParts);
        CHECK(lines.value(0)=="code,N,E,RL,description");
        const QStringList c=lines.value(1).split(',');
        double e=0,n=0;
        MapDatum::nztm_from_latlon(-41.2888,174.7770,e,n);
        CHECK(c.value(0)=="P1");
        CHECK(std::fabs(c.value(1).toDouble()-n)<0.0006);
        CHECK(std::fabs(c.value(2).toDouble()-e)<0.0006);
        CHECK(std::fabs(c.value(3).toDouble()-(20.5-geoid_n(-41.2888,174.7770)))<0.0006);
    }
    o.datum=MapDatum::ShowNzgd2000;
    //GeoJSON
    o.format=GeoJson;
    t=text(v,{},v,o,nullptr);
    {
        QJsonParseError pe;
        const QJsonDocument j=QJsonDocument::fromJson(t.toUtf8(),&pe);
        CHECK(j.isObject());
        const QJsonObject fc=j.object();
        CHECK(fc.value("type").toString()=="FeatureCollection");
        CHECK(fc.value("crs").toObject().value("properties").toObject().value("name").toString()=="urn:ogc:def:crs:EPSG::4167");
        const QJsonArray f=fc.value("features").toArray();
        CHECK(f.size()==3);
        const QJsonArray c=f.at(0).toObject().value("geometry").toObject().value("coordinates").toArray();
        CHECK((c.size()==3)&&(std::fabs(c.at(0).toDouble()-174.7770)<1e-12)&&(std::fabs(c.at(1).toDouble()-(-41.2888))<1e-12));
        CHECK(f.at(2).toObject().value("properties").toObject().value("kind").toString()=="design");
    }
    //KML, GPX, LandXML: XML that reads, the coordinates back
    for(const Format fm:{Kml,Gpx,LandXml})
    {
        o.format=fm;
        t=text(v,{},v,o,nullptr);
        QXmlStreamReader x(t);
        int points=0;
        QStringList names;
        while(!x.atEnd())
        {
            x.readNext();
            if(!x.isStartElement())continue;
            if((x.name()==QLatin1String("Placemark"))||(x.name()==QLatin1String("wpt")))points++;
            if(x.name()==QLatin1String("CgPoint"))
            {
                points++;
                names<<x.attributes().value("name").toString();
                const QStringList nez=x.readElementText().split(' ',Qt::SkipEmptyParts);
                CHECK(nez.size()==3);
                if(names.size()==1)
                {
                    double e=0,n=0;
                    MapDatum::nztm_from_latlon(-41.2888,174.7770,e,n);
                    CHECK(std::fabs(nez.value(0).toDouble()-n)<0.00006);
                    CHECK(std::fabs(nez.value(1).toDouble()-e)<0.00006);
                }
            }
        }
        CHECK(!x.hasError());
        CHECK(points==3);
        if(fm==LandXml)CHECK(names==QStringList({"P1","P1_2","S1"}));
    }
    //DXF: pairs, its sections, a POINT and a TEXT a point
    o.format=Dxf;
    t=text(v,{},v,o,nullptr);
    {
        QVector<QPair<int,QString>> pairs;
        CHECK(dxf_pairs(t,pairs));
        int points=0,texts=0,sections=0;
        for(const auto &p:pairs)
        {
            if((p.first==0)&&(p.second=="POINT"))points++;
            if((p.first==0)&&(p.second=="TEXT"))texts++;
            if((p.first==0)&&(p.second=="SECTION"))sections++;
        }
        //(a TEXT a point, and the notes saying the datum and heights, on a
        //layer of their own; no 999 comments, which stop LibreOffice reading it)
        CHECK((points==3)&&(texts>3)&&(sections==3));
        bool comments=false;
        for(const auto &p:pairs)comments|=(p.first==999);
        CHECK(!comments);
        CHECK(pairs.value(0).first==0&&pairs.value(0).second=="SECTION");
        CHECK(!pairs.isEmpty()&&(pairs.last().first==0)&&(pairs.last().second=="EOF"));
    }
    //written whole, with Windows line ends where the format expects them
    {
        QString e2;
        QDir().mkpath(tmp+"/export");
        CHECK(write(tmp+"/export/p.dxf",v,{},v,o,e2,nullptr));
        QFile in(tmp+"/export/p.dxf");
        CHECK(in.open(QIODevice::ReadOnly)&&in.readAll().contains("\r\nPOINT\r\n"));
    }
    std::printf("exports: CSV, surveyors' CSV, GeoJSON, KML, GPX, LandXML and DXF in one datum, parsed back; a WGS84 point left out without a model: ok\n");
    md->use_geoid(QString(),err);
}

static void test_stakeout()
{
    Position now;
    now.ok=true;
    now.mode=4;
    now.sigma_h=0.009;
    SurveyPoint design=point("S1",-37.0,175.0,10.0,8);
    design.sigma_h=qQNaN();
    //(the review's case: RTK fixed and held at 9 mm, 0.39 m from a typed peg:
    //a metre then, 20 mm now)
    stakeout::Radius r=stakeout::arrive_radius(now,design,0.0,0.020,0.0);
    CHECK(std::fabs(r.r-0.020)<1e-12);
    CHECK(r.tolerance&&(r.why=="the stake-out tolerance"));
    CHECK(!(0.39<r.r)&&(0.015<r.r));
    //(a PPP result: its own accuracy, 2 sigma, when that's more)
    SurveyPoint ppp=point("PPP",-37.0,175.0,10.0,7);
    ppp.sigma_h=0.015;
    CHECK(std::fabs(stakeout::arrive_radius(now,ppp,0.0,0.020,0.0).r-0.030)<1e-12);
    //(an SBAS point: a metre; float now: twice its sigma)
    CHECK(stakeout::arrive_radius(now,point("T",-37,175,10,3),0.0,0.020,0.0).r>=1.0);
    Position fl=now;
    fl.mode=5;
    fl.sigma_h=0.12;
    CHECK(std::fabs(stakeout::arrive_radius(fl,design,0.0,0.020,0.0).r-0.24)<1e-12);
    //(moving: 2 s at the speed; as set)
    CHECK(std::fabs(stakeout::arrive_radius(now,design,2.0,0.020,0.0).r-4.0)<1e-12);
    CHECK(stakeout::arrive_radius(now,design,0.0,0.020,0.5).why=="as set");
    //cut and fill: the antenna 2 m up a pole, 12.118 m: the ground's 10.118, the peg's 10.000: cut 0.118
    MapDatum::shared()->set_display(MapDatum::ShowNzgd2000);
    now.lat=-37.0;
    now.lon=175.0;
    now.h=12.118;
    now.datum="NZGD2000";
    const stakeout::CutFill c=stakeout::cut_fill(now,design,2.0);
    CHECK(c.ok);
    CHECK(std::fabs(c.fill-(-0.118))<1e-9);
    CHECK(stakeout::cut_fill_text(c.fill)=="CUT 0.118 m");
    CHECK(stakeout::cut_fill_text(0.004)=="FILL 0.004 m");
    std::printf("staking out: a design point within 20 mm with RTK fixed (0.39 m isn't there), PPP and SBAS targets, float, speed; cut 0.118 m: ok\n");
}

//(a small deformation model, as the map's datum test writes: a velocity
//grid, 2 cm a year east and 3 north since 2000, over 160-190 E, 30-50 S)
static QString small_model()
{
    const QString root=tmp+"/small";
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

static void test_wgs84_exports()
{
    MapDatum *md=MapDatum::shared();
    QString err;
    CHECK(md->use_model(small_model(),err));
    md->set_display(MapDatum::ShowNzgd2000);
    using namespace pointsexport;
    //(GPX and KML: WGS84 now by default; the rest the map's)
    CHECK(Options::defaults(Gpx).datum==MapDatum::ShowWgs84Today);
    CHECK(Options::defaults(Kml).datum==MapDatum::ShowWgs84Today);
    CHECK(Options::defaults(CsvAll).datum==MapDatum::ShowNzgd2000);
    CHECK(Options::defaults(GeoJson).datum==MapDatum::ShowNzgd2000);
    const QString f=tmp+"/wgs/points.json";
    SurveyPoints s(nullptr,f);
    s.add(point("W1",-41.2888,174.7770,20.0));
    //(--export-points p.gpx: WGS84 now, where the model puts it today, not NZGD2000's)
    QString e2;
    CHECK(s.export_to(tmp+"/wgs/p.gpx",e2));
    QFile in(tmp+"/wgs/p.gpx");
    CHECK(in.open(QIODevice::ReadOnly));
    QXmlStreamReader x(in.readAll());
    double la=qQNaN(),lo=qQNaN();
    while(!x.atEnd())
    {
        x.readNext();
        if(x.isStartElement()&&(x.name()==QLatin1String("wpt")))
        {
            la=x.attributes().value("lat").toDouble();
            lo=x.attributes().value("lon").toDouble();
        }
    }
    const MapDatum::Placed w=md->place(s.list().at(0),MapDatum::ShowWgs84Today);
    CHECK(w.in_datum&&(std::fabs(la-w.lat)<1e-9)&&(std::fabs(lo-w.lon)<1e-9));
    double apart=0,az=0;
    distance_to(-41.2888,174.7770,la,lo,apart,az);
    CHECK(apart>0.3);
    //the dialog: GPX and KML's datum WGS84 now unless overridden, kept apart
    //from the other formats', a warning while overridden
    ExportDialog d(&s,{},nullptr);
    QComboBox *fc=d.findChild<QComboBox*>("export_format"),*dc=d.findChild<QComboBox*>("export_datum");
    QLabel *nl=d.findChild<QLabel*>("export_notes");
    CHECK(fc&&dc&&nl);
    if(fc&&dc&&nl)
    {
        CHECK(dc->currentData().toInt()==MapDatum::ShowNzgd2000);
        fc->setCurrentIndex(fc->findData((int)Gpx));
        CHECK(dc->currentData().toInt()==MapDatum::ShowWgs84Today);
        CHECK(!nl->text().contains("1.1 m off"));
        dc->setCurrentIndex(dc->findData((int)MapDatum::ShowNzgd2000));
        CHECK(nl->text().contains("1.1 m off"));
        fc->setCurrentIndex(fc->findData((int)CsvAll));
        CHECK(dc->currentData().toInt()==MapDatum::ShowNzgd2000);
        CHECK(!nl->text().contains("1.1 m off"));
        fc->setCurrentIndex(fc->findData((int)Kml));
        CHECK(dc->currentData().toInt()==MapDatum::ShowNzgd2000);
        CHECK(nl->text().contains("1.1 m off"));
        //(ITRF2020 as at today: warned, but not of NZGD2000's 1.1 m, which
        //until 8 Dec was said for every datum but WGS84 now)
        const int it=dc->findData((int)MapDatum::ShowItrf2020Today);
        if(it>=0)
        {
            dc->setCurrentIndex(it);
            CHECK(nl->text().contains("is defined in WGS84")&&!nl->text().contains("1.1 m off"));
        }
    }
    md->use_model(QString(),err);
    std::printf("GPX and KML: WGS84 now by default (%.2f m from NZGD2000 on the test model), the dialog's choice for them kept apart, warned when overridden: ok\n",apart);
}

//(the map on UTM: the export's list hasn't it (each point would need its
//own zone's northing and easting), so the other formats' default is UTM's
//datum, WGS84 now, not the list's first (NZGD2000, until 8 Dec); NZTM2000
//stays itself)
static void test_utm_export_default()
{
    MapDatum *md=MapDatum::shared();
    MapDatum::Display utm=MapDatum::ShowNzgd2000;
    bool have=false;
    for(const MapDatum::Display d:MapDatum::displays())
        if(MapDatum::display_key(d)=="utm"){utm=d;have=true;}
    CHECK(have);
    if(!have)return;
    using namespace pointsexport;
    CHECK(exportable(utm)==MapDatum::ShowWgs84Today);
    CHECK(exportable(MapDatum::ShowNztm2000)==MapDatum::ShowNztm2000);
    CHECK(exportable(MapDatum::ShowItrf2020Own)==MapDatum::ShowItrf2020Own);
    md->set_display(utm);
    CHECK(Options::defaults(CsvAll).datum==MapDatum::ShowWgs84Today);
    CHECK(Options::defaults(GeoJson).datum==MapDatum::ShowWgs84Today);
    CHECK(Options::defaults().datum==MapDatum::ShowWgs84Today);
    QSettings().remove("export");
    const QString f=tmp+"/utm/points.json";
    SurveyPoints s(nullptr,f);
    s.add(point("U1",-41.2888,174.7770,20.0));
    ExportDialog d(&s,{},nullptr);
    QComboBox *fc=d.findChild<QComboBox*>("export_format"),*dc=d.findChild<QComboBox*>("export_datum");
    CHECK(fc&&dc);
    if(fc&&dc)
    {
        CHECK(dc->findData((int)utm)<0);
        CHECK(dc->currentData().toInt()==MapDatum::ShowWgs84Today);
        fc->setCurrentIndex(fc->findData((int)Gpx));
        fc->setCurrentIndex(fc->findData((int)GeoJson));
        CHECK(dc->currentData().toInt()==MapDatum::ShowWgs84Today);
    }
    //(the map on NZTM2000: itself, in the list)
    md->set_display(MapDatum::ShowNztm2000);
    {
        ExportDialog n(&s,{},nullptr);
        QComboBox *nd=n.findChild<QComboBox*>("export_datum");
        CHECK(nd&&(nd->currentData().toInt()==MapDatum::ShowNztm2000));
    }
    md->set_display(MapDatum::ShowNzgd2000);
    std::printf("the map on UTM: the export's datum WGS84 now (UTM's datum), not NZGD2000; NZTM2000 itself: ok\n");
}

//(a default by its key: the framework's further views have no name here)
static MapDatum::Display display_keyed(const QString &key)
{
    for(const MapDatum::Display d:MapDatum::displays())if(MapDatum::display_key(d)==key)return d;
    CHECK(false);
    return MapDatum::ShowNzgd2000;
}

static double metres_apart(double lat0,double lon0,double lat1,double lon1)
{
    double s=0,az=0;
    distance_to(lat0,lon0,lat1,lon1,s,az);
    return s;
}

//points made on the map (the user, 9 Dec: stored in the default datum, at
//the moment they're made): dropped, typed as the map shows them (Type a
//point's "The map's") and dragged, under every kind of default, each kept
//in the default datum and its epoch then (MapDatum::kept): where the map
//shows it, it's where it was put, to a micrometre; a later change of the
//default never moves it (until 9 Dec the map's own numbers stayed, so in
//another default they meant a place about a metre away). A points.json
//with a point an older build kept in the map frame ("map"): it loads, and
//is a datum not known like any (as measured, never moved), with no code of
//its own: the Points and Map tabs, its menu and the export take it
static void test_made_on_map()
{
    MapDatum *md=MapDatum::shared();
    QString err;
    CHECK(md->use_model(small_model(),err));
    const double today=gnss::datum_mjd(2026,12,9,12,0,0);
    const double la=-41.2888,lo=174.7770;
    struct Want
    {
        QString key,datum;
        bool dated;
    };
    //(NZGD2000 and its grid: NZGD2000, epoch-free; ITRF2020 at its own epoch:
    //ITRF2020 now; as at today and UTM: their datum at today's noon; ITRF2014
    //and older as at today and the plates: ITRF2020 as at today)
    const QList<Want> wants={{"nzgd2000","NZGD2000",false},{"nztm2000","NZGD2000",false},{"itrf2020-own","ITRF2020",true},
                             {"itrf2020-today","ITRF2020",true},{"wgs84","WGS84",true},{"utm","WGS84",true},
                             {"itrf2014-today","ITRF2020",true},{"itrf2000-today","ITRF2020",true},
                             {"plate-pcfc","ITRF2020",true},{"plate-aust","ITRF2020",true}};
    SurveyPoints s(nullptr,tmp+"/made/points.json");
    double worst=0,stayed=0;
    QStringList made;
    for(const Want &w:wants)
    {
        const MapDatum::Display d=display_keyed(w.key);
        md->set_display(d,today);
        const double before=MapDatum::now_mjd();
        const int r=s.add_dropped(la,lo);
        CHECK(r>=0);
        if(r<0)continue;
        made<<s.list().at(r).id;
        const SurveyPoint p=s.list().at(r);
        CHECK(p.dropped()&&(p.datum==w.datum)&&(p.epoch.isEmpty()==!w.dated));
        CHECK(!w.dated||p.epoch.endsWith("Z"));
        if(w.key=="itrf2020-own")CHECK(std::fabs(MapDatum::mjd_of(p.epoch)-before)<2.0/86400);
        else if(w.dated)CHECK(std::fabs(MapDatum::mjd_of(p.epoch)-today)<1e-6);
        //(shown where it was dropped)
        const MapDatum::Placed at=md->place_shown(p);
        CHECK(at.in_datum);
        worst=std::max(worst,metres_apart(la,lo,at.lat,at.lon));
    }
    //(the default changed to each other: each is shown there converted, and
    //a point dropped where it's shown there is the same place: shown in the
    //first's default, where the first was dropped. ITRF2020 at its own epoch
    //is no one datum, so left out)
    for(int i=0;i<made.size();i++)
    {
        if(wants[i].key=="itrf2020-own")continue;
        const MapDatum::Display d=display_keyed(wants[i].key);
        for(const Want &y:wants)
        {
            if((y.key=="itrf2020-own")||(y.key==wants[i].key))continue;
            md->set_display(display_keyed(y.key),today);
            const MapDatum::Placed there=md->place_shown(s.list().at(s.row_of(made[i])));
            CHECK(there.in_datum);
            const int r=s.add_dropped(there.lat,there.lon);
            CHECK(r>=0);
            if(r<0)continue;
            const MapDatum::Placed back=md->place(s.list().at(r),d);
            CHECK(back.in_datum);
            stayed=std::max(stayed,metres_apart(la,lo,back.lat,back.lon));
            s.remove({r});
        }
    }
    std::printf("  dropped in each default: shown where dropped within %.2g m; one dropped where another default shows it, the same "
                "place within %.2g m\n",worst,stayed);
    CHECK(worst<1e-6);
    CHECK(stayed<1e-6);
    //(made in NZGD2000, the default then WGS84 now: converted, the model's
    //metre on the test model (2 and 3 cm a year since 2000), not the same
    //numbers read in another datum as until 9 Dec)
    md->set_display(MapDatum::ShowNzgd2000,today);
    const int nz=s.add_dropped(la,lo);
    md->set_display(MapDatum::ShowWgs84Today,today);
    const MapDatum::Placed moved=md->place_shown(s.list().at(nz));
    CHECK(moved.in_datum&&moved.moved);
    const double metre=metres_apart(la,lo,moved.lat,moved.lon);
    CHECK((metre>0.9)&&(metre<1.1));
    //dragged (or its cells typed): where it's shown now, WGS84 now, kept so
    s.move_dropped(nz,la+0.0001,lo);
    {
        const SurveyPoint q=s.list().at(nz);
        CHECK((q.datum=="WGS84")&&(std::fabs(MapDatum::mjd_of(q.epoch)-today)<1e-6));
        const MapDatum::Placed b=md->place_shown(q);
        CHECK(b.in_datum&&(metres_apart(la+0.0001,lo,b.lat,b.lon)<1e-6));
    }
    //(shown in a datum of its own: dragged there, kept in that one)
    s.set_show_datum(nz,"nzgd2000");
    s.move_dropped(nz,la,lo+0.0001);
    {
        const SurveyPoint q=s.list().at(nz);
        CHECK(q.datum=="NZGD2000"&&(q.lat==la)&&(q.lon==lo+0.0001));
    }
    //typed as the map shows them, on a plate's frame: kept in ITRF2020 as at
    //today, its ellipsoidal height typed carried with it; shown where typed
    {
        const MapDatum::Display pl=display_keyed("plate-pcfc");
        md->set_display(pl,today);
        const int n0=s.list().size();
        TypePointDialog t(&s,-1,nullptr);
        QComboBox *coords=nullptr,*system=nullptr;
        for(QComboBox *c:t.findChildren<QComboBox*>())
        {
            if(c->findData("default")>=0)coords=c;
            if(c->findData((int)heights::Ellipsoidal)>=0)system=c;
        }
        CHECK(coords&&system);
        QLineEdit *a=nullptr,*b=nullptr,*height=nullptr;
        for(QLineEdit *e:t.findChildren<QLineEdit*>())
        {
            if(e->placeholderText()=="none")height=e;
        }
        if(coords)coords->setCurrentIndex(coords->findData("default"));
        for(QLineEdit *e:t.findChildren<QLineEdit*>())
        {
            if(e->placeholderText().startsWith("-41."))a=e;
            if(e->placeholderText().startsWith("174."))b=e;
        }
        CHECK(a&&b&&height);
        if(coords&&system&&a&&b&&height)
        {
            CHECK(coords->currentText().startsWith("The map's, in ITRF2020 fixed to the Pacific plate"));
            system->setCurrentIndex(system->findData((int)heights::Ellipsoidal));
            a->setText(QString::number(la,'f',9));
            b->setText(QString::number(lo,'f',9));
            height->setText("30.000");
            QDialogButtonBox *bb=t.findChild<QDialogButtonBox*>();
            CHECK(bb);
            if(bb)bb->button(QDialogButtonBox::Ok)->click();
            CHECK(s.list().size()==n0+1);
            if(s.list().size()==n0+1)
            {
                const SurveyPoint q=s.list().last();
                CHECK(q.design()&&(q.datum=="ITRF2020")&&(std::fabs(MapDatum::mjd_of(q.epoch)-today)<1e-6));
                //(ITRF2020 as at today: the plate's motion since 2020.0 from it, decimetres)
                CHECK(metres_apart(la,lo,q.lat,q.lon)>0.1);
                const MapDatum::Placed b2=md->place_shown(q);
                CHECK(b2.in_datum&&(metres_apart(la,lo,b2.lat,b2.lon)<1e-6)&&(std::fabs(b2.h-30.0)<1e-6));
                //(typed again: the boxes as the map shows it)
                TypePointDialog again(&s,s.list().size()-1,nullptr);
                bool shown=false;
                for(QLineEdit *e:again.findChildren<QLineEdit*>())shown|=(e->text()==QString::number(la,'f',9));
                CHECK(shown);
            }
        }
    }
    //a points.json an older build wrote, a point in the map frame: loaded,
    //kept as it is, a datum not known
    {
        const QString f=tmp+"/oldmap/points.json";
        QJsonObject o;
        QJsonObject d=old_point("m1","Old drop","map","map",-41.2895,174.7776,qQNaN(),qQNaN());
        d["height_from"]="ground";
        o["points"]=QJsonArray{d,old_point("m2","P2","fixed","NZGD2000",-41.2896,174.7777,20.5,8.1)};
        write_file(f,QJsonDocument(o).toJson());
        SurveyPoints old(nullptr,f);
        CHECK(old.list().size()==2);
        if(old.list().size()==2)
        {
            const SurveyPoint q=old.list().at(0);
            CHECK(q.dropped()&&(q.datum=="map")&&(q.lat==-41.2895));
            md->set_display(MapDatum::ShowNzgd2000,today);
            const MapDatum::Placed b=md->place_shown(q);
            CHECK(!b.in_datum&&(b.note=="its datum isn't known")&&(b.lat==q.lat)&&(b.lon==q.lon));
            CHECK(q.datum_epoch_text()=="map");
            CHECK(point_html(q).contains("map"));
            //(the tabs, its menu, the export: as any datum not known)
            PointsTab tab(&old);
            MapTab map;
            map.set_points(&old);
            QMenu m;
            add_datum_actions(&m,&old,0,nullptr);
            CHECK(!m.actions().isEmpty());
            pointsexport::Options eo;
            eo.datum=MapDatum::ShowNzgd2000;
            const QVector<pointsexport::Row> rs=pointsexport::rows(old.list(),eo);
            CHECK((rs.size()==2)&&!rs[0].ok&&(rs[0].why=="its datum isn't known")&&rs[1].ok);
            //(saved again: its datum as it was)
            old.set_note(0,"kept");
        }
        CHECK(read_json(f).value("points").toArray()[0].toObject().value("datum").toString()=="map");
    }
    md->set_display(MapDatum::ShowNzgd2000);
    md->use_model(QString(),err);
    std::printf("points made on the map: kept in the default datum and its epoch then (dropped, typed, dragged), never moved by "
                "a later default (%.2f m in WGS84 now from NZGD2000's on the test model); an old map-frame point a datum not known: ok\n",metre);
}

//(GeoJSON's "crs" member: its name, empty with none)
static QString geojson_crs(const QString &text)
{
    const QJsonObject fc=QJsonDocument::fromJson(text.toUtf8()).object();
    return fc.value("crs").toObject().value("properties").toObject().value("name").toString();
}

//GeoJSON in an ITRF or a plate's frame (the user, 9 Dec): the crs by its
//EPSG code where there is one, the ITRFs' (their geographic 2D CRSs, as
//NZGD2000's 4167, from PROJ's data: EPSG v13.108); a plate's frame has
//none, so none is written, the file says so, and the dialog warns, saying
//how far off and which datums to export in instead. Until 9 Dec only
//NZGD2000 and NZTM2000 were named, an ITRF's coordinates then read as WGS84's
static void test_geojson_crs()
{
    MapDatum *md=MapDatum::shared();
    QString err;
    CHECK(md->use_model(small_model(),err));
    const double today=gnss::datum_mjd(2026,12,9,12,0,0);
    md->set_display(MapDatum::ShowNzgd2000,today);
    using namespace pointsexport;
    QVector<SurveyPoint> v;
    v<<point("G1",-41.2888,174.7770,20.5);
    v<<point("G2",-41.2900,174.7800,21.0);
    struct Want
    {
        QString key;
        int code;
    };
    const QList<Want> wants={{"nzgd2000",4167},{"nztm2000",2193},{"itrf2020-own",9990},{"itrf2020-today",9990},
                             {"itrf2014-today",9000},{"itrf2008-today",8999},{"itrf2005-today",8998},{"itrf2000-today",8997},
                             {"wgs84",4326},{"plate-pcfc",0},{"plate-aust",0}};
    for(const Want &w:wants)
    {
        const MapDatum::Display d=display_keyed(w.key);
        CHECK(epsg_code(d)==w.code);
        Options o;
        o.format=GeoJson;
        o.datum=d;
        const QString t=text(v,{},v,o,nullptr);
        const QString crs=geojson_crs(t);
        //(WGS84 now: none, GeoJSON being WGS84 by its standard)
        if(w.key=="wgs84")CHECK(crs.isEmpty());
        else if(w.code>0)CHECK(crs==QString("urn:ogc:def:crs:EPSG::%1").arg(w.code));
        else CHECK(crs.isEmpty()&&t.contains("no crs: this datum has no EPSG code"));
        //(the warning: a plate's frame alone)
        const QString warn=geojson_warning(v,o);
        CHECK(warn.isEmpty()==(w.code!=0));
        //(the CSV's lines say the code too)
        if(w.key.startsWith("itrf"))CHECK(datum_text(o).contains(QString("(EPSG:%1)").arg(w.code)));
    }
    //(the plate's warning: how far off as WGS84 (its 2020.0 against now:
    //decimetres), and the datums that have a code)
    Options op;
    op.format=GeoJson;
    op.datum=display_keyed("plate-pcfc");
    const QString warn=geojson_warning(v,op);
    CHECK(warn.startsWith("ITRF2020 fixed to the Pacific plate (2020.0) has no EPSG code"));
    CHECK(warn.contains("read these coordinates as WGS84, up to 0.")&&warn.contains("EPSG:9990")&&warn.contains("WGS84 now"));
    //(and not for another format: KML's own warning is its WGS84)
    op.format=Kml;
    CHECK(geojson_warning(v,op).isEmpty());
    //(NZGD2000's file as it was, byte for byte: its crs named as before)
    Options on;
    on.format=GeoJson;
    on.datum=MapDatum::ShowNzgd2000;
    CHECK(geojson_crs(text(v,{},v,on,nullptr))=="urn:ogc:def:crs:EPSG::4167");
    //the dialog: GeoJSON in the plate's frame warned, in red; in ITRF2014 the code said
    const QString f=tmp+"/crs/points.json";
    SurveyPoints s(nullptr,f);
    for(const SurveyPoint &p:v)s.add(p);
    QSettings().remove("export");
    ExportDialog dlg(&s,{},nullptr);
    QComboBox *fc=dlg.findChild<QComboBox*>("export_format"),*dc=dlg.findChild<QComboBox*>("export_datum");
    QLabel *nl=dlg.findChild<QLabel*>("export_notes");
    CHECK(fc&&dc&&nl);
    if(fc&&dc&&nl)
    {
        fc->setCurrentIndex(fc->findData((int)GeoJson));
        dc->setCurrentIndex(dc->findData((int)display_keyed("plate-pcfc")));
        CHECK(nl->text().contains("has no EPSG code")&&nl->text().contains("#c62828"));
        dc->setCurrentIndex(dc->findData((int)MapDatum::ShowItrf2014Today));
        CHECK(!nl->text().contains("has no EPSG code")&&nl->text().contains("(EPSG:9000)"));
    }
    md->use_model(QString(),err);
    md->set_display(MapDatum::ShowNzgd2000);
    std::printf("GeoJSON: the crs by its EPSG code (NZGD2000 4167, NZTM2000 2193, ITRF2020 9990, ITRF2014 9000, ITRF2008 8999, "
                "ITRF2005 8998, ITRF2000 8997), none for WGS84 now; a plate's frame none, said in the file and warned in the "
                "dialog: ok\n");
}

//points dropped on the map under a plate-fixed default, exported (the
//user's item 3 of 9 Dec): until 9 Dec the export read a dropped point's
//numbers, the plate's frame's, as ITRF2020 as at today, so in the plate's
//frame it came out the plate's motion since 2020.0 away (decimetres), and
//in any other datum too. Now each is kept in ITRF2020 as at today when it's
//dropped (MapDatum::kept): exported in the plate's frame it's where it was
//dropped, and in ITRF2020 as at today it's the library's own way back
//(gnss::pmm_unfix, ITRF2020-PMM), outside New Zealand (Sydney, the
//Australian plate) and inside it, through LINZ's model (the Pacific plate)
static void test_plate_drop_export()
{
    MapDatum *md=MapDatum::shared();
    QString err;
    CHECK(md->use_model(small_model(),err));
    const double today=gnss::datum_mjd(2026,12,9,12,0,0);
    using namespace pointsexport;
    struct Case
    {
        QString key;
        const char *plate;
        double lat,lon;
    };
    const QList<Case> cases={{"plate-aust","AUST",-33.8688,151.2093},{"plate-pcfc","PCFC",-41.2888,174.7770}};
    double moved_most=0,worst=0;
    for(const Case &c:cases)
    {
        const MapDatum::Display d=display_keyed(c.key);
        md->set_display(d,today);
        SurveyPoints s(nullptr,tmp+"/platedrop/"+c.key+".json");
        const int r=s.add_dropped(c.lat,c.lon);
        CHECK(r>=0);
        if(r<0)continue;
        //(in the plate's frame: where it was dropped, the CSV and GeoJSON alike)
        Options o;
        o.datum=d;
        o.heights=HEllipsoidal;
        const QVector<Row> rs=rows(s.list(),o);
        CHECK((rs.size()==1)&&rs[0].ok);
        if(rs.isEmpty()||!rs[0].ok)continue;
        worst=std::max(worst,metres_apart(c.lat,c.lon,rs[0].lat,rs[0].lon));
        o.format=GeoJson;
        const QJsonArray g=QJsonDocument::fromJson(text(s.list(),{},s.list(),o,nullptr).toUtf8()).object().value("features")
                           .toArray().at(0).toObject().value("geometry").toObject().value("coordinates").toArray();
        CHECK((g.size()>=2)&&(metres_apart(c.lat,c.lon,g.at(1).toDouble(),g.at(0).toDouble())<1e-6));
        //(in ITRF2020 as at today: the plate's way back from 2020.0, as the
        //library has it, decimetres from the numbers dropped)
        Options oi;
        oi.datum=MapDatum::ShowItrf2020Today;
        const QVector<Row> ri=rows(s.list(),oi);
        CHECK((ri.size()==1)&&ri[0].ok);
        if(ri.isEmpty()||!ri[0].ok)continue;
        double x[3],u[3],la=0,lo=0,h=0;
        geodesy::lla_to_ecef(c.lat,c.lon,0.0,x[0],x[1],x[2]);
        const gnss::PlatePole *pp=gnss::pmm_plate(c.plate);
        CHECK(pp);
        if(!pp)continue;
        gnss::pmm_unfix(*pp,x,gnss::datum_decimal_year(today),2020.0,u);
        geodesy::ecef_to_lla(u[0],u[1],u[2],la,lo,h);
        worst=std::max(worst,metres_apart(la,lo,ri[0].lat,ri[0].lon));
        const double moved=metres_apart(c.lat,c.lon,ri[0].lat,ri[0].lon);
        moved_most=std::max(moved_most,moved);
        CHECK(moved>0.2);
        //(the old reading, the dropped numbers taken as ITRF2020 as at
        //today, put in the plate's frame: as far off the other way)
        const MapDatum::Placed old=md->place(MapDatum::Itrf2020,c.lat,c.lon,0.0,today,d);
        CHECK(old.in_datum&&(metres_apart(c.lat,c.lon,old.lat,old.lon)>0.2));
    }
    CHECK(worst<1e-6);
    md->use_model(QString(),err);
    md->set_display(MapDatum::ShowNzgd2000);
    std::printf("dropped under a plate's frame and exported: in the frame where dropped, in ITRF2020 as at today as "
                "ITRF2020-PMM has it (within %.2g m; up to %.2f m from the numbers dropped, which until 9 Dec were "
                "read as ITRF2020): ok\n",worst,moved_most);
}

static void test_assumed_heights()
{
    MapDatum *md=MapDatum::shared();
    QString err;
    md->use_geoid(small_geoid(),err);
    const QString f=tmp+"/assumed/points.json";
    write_file(f,QJsonDocument(old_file()).toJson());
    SurveyPoints s(nullptr,f);
    const int bm=row_named(s,"BM1");
    CHECK(bm>=0);
    if(bm<0)return;
    //(the typed one alone, as it was: nothing changed loading it)
    for(int k=0;k<s.list().size();k++)CHECK(s.list().at(k).height_assumed()==(k==bm));
    CHECK((s.list().at(bm).h==19.25)&&(s.list().at(bm).h_msl==6.85));
    const QString id=s.list().at(bm).id;
    //its menu's one click each: NZVD2016, ellipsoidal, kept EGM96; nothing for another point
    QMenu m;
    add_height_actions(&m,&s,bm);
    QStringList t;
    for(QAction *a:m.actions())if(!a->isSeparator())t<<a->text();
    CHECK(t.size()==3);
    QMenu none;
    add_height_actions(&none,&s,row_named(s,"P1"));
    CHECK(none.actions().isEmpty());
    for(QAction *a:m.actions())if(a->text().contains("as NZVD2016"))a->trigger();
    {
        const SurveyPoint q=s.list().at(s.row_of(id));
        CHECK(!q.height_assumed());
        CHECK(q.height_typed=="nzvd2016");
        CHECK(std::fabs(q.h-(6.85+geoid_n(q.lat,q.lon)))<1e-4);
        CHECK(std::fabs(heights::sea_level(q).value-6.85)<1e-9);
        CHECK(q.note.contains("re-interpreted as NZVD2016"));
    }
    //(undone: as it was; as ellipsoidal; kept EGM96, at the point's own N)
    s.undo();
    CHECK(s.list().at(s.row_of(id)).height_assumed()&&(s.list().at(s.row_of(id)).h==19.25));
    s.reinterpret_height(s.row_of(id),(int)heights::Ellipsoidal);
    CHECK(s.list().at(s.row_of(id)).h==6.85);
    s.undo();
    s.reinterpret_height(s.row_of(id),(int)heights::Egm96);
    {
        const SurveyPoint q=s.list().at(s.row_of(id));
        CHECK(!q.height_assumed()&&(std::fabs(q.h-(6.85+gnss::geoid_height_egm96(q.lat,q.lon)))<1e-9));
    }
    //(a point whose height wasn't typed before 8 December: never)
    const int p1=row_named(s,"P1");
    const double h1=s.list().at(p1).h;
    s.reinterpret_height(p1,(int)heights::Nzvd2016);
    CHECK(s.list().at(p1).h==h1);
    md->use_geoid(QString(),err);
    std::printf("heights typed before 8 December: marked, read as EGM96 until re-interpreted (NZVD2016, ellipsoidal, kept EGM96) in one click, undoably: ok\n");
}

//(RTK fixed at a place, the antenna at H above the ellipsoid, the fix's
//geoid 12.4 m)
static Snapshot rtk_at(int k,double lat,double lon,double h)
{
    Snapshot s;
    s.t=100+k;
    s.utc=QString("2026-12-07T01:00:%1.0Z").arg(k,2,10,QChar('0'));
    s.fix.ok=true;
    s.fix.lat=lat;
    s.fix.lon=lon;
    s.fix.height=h;
    s.fix.height_msl=h-12.4;
    s.rtk.have=true;
    s.rtk.mode="fixed";
    s.rtk.t=100+k;
    s.rtk.age=1;
    s.rtk.lat=lat;
    s.rtk.lon=lon;
    s.rtk.height=h;
    s.rtk.datum="NZGD2000";
    s.rtk.base_name="TEST";
    s.rtk.sigma_enu[0]=s.rtk.sigma_enu[1]=0.005;
    s.rtk.sigma_enu[2]=0.01;
    return s;
}

static void test_pole_in_comparisons()
{
    MapDatum *md=MapDatum::shared();
    QString err;
    md->use_model(QString(),err);
    md->set_display(MapDatum::ShowNzgd2000);
    QSettings().setValue("survey/antenna_height",0.0);
    SurveyPoints s(nullptr,tmp+"/pole/points.json");
    //(a mark 2 m under the antenna: the reference)
    s.add(point("BM",-41.2888,174.7770,18.0));
    s.set_reference(s.list().at(0).id);
    MapTab tab;
    tab.set_points(&s);
    for(int k=0;k<5;k++)tab.update_from(rtk_at(k,-41.2888,174.7770,20.0));
    //(the pole 0: the antenna 2 m up from the mark; 2 m: the ground under it, level with it)
    CHECK(std::fabs(tab.track_stats().ref_u-2.0)<1e-6);
    QSettings().setValue("survey/antenna_height",2.0);
    tab.reload_settings();
    CHECK(std::fabs(tab.track_stats().ref_u)<1e-6);
    CHECK(tab.track_stats().pole==2.0);
    QSettings().setValue("survey/antenna_height",0.0);
    tab.reload_settings();
    CHECK(std::fabs(tab.track_stats().ref_u-2.0)<1e-6);
    std::printf("the Map's comparison with the reference (and the RTK tab's): the pole taken off the fixes, 2.000 m up with none, 0.000 m with 2 m: ok\n");
}

int main(int argc,char *argv[])
{
    //(the GUI's folders and settings in a folder of the test's own, never the user's)
    QTemporaryDir dir;
    if(!dir.isValid())
    {
        std::fprintf(stderr,"no temporary folder\n");
        return 1;
    }
    tmp=dir.path();
    for(const char *v:{"HOME","XDG_CONFIG_HOME","XDG_DATA_HOME","XDG_CACHE_HOME"})qputenv(v,dir.path().toLocal8Bit());
    if(qEnvironmentVariableIsEmpty("QT_QPA_PLATFORM"))qputenv("QT_QPA_PLATFORM","offscreen");
    QApplication app(argc,argv);
    QCoreApplication::setOrganizationName("gnss_receiver_tests");
    QCoreApplication::setApplicationName("gnss_gui_survey_tests");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,dir.path());
#ifdef Q_OS_WIN
    //(Windows: HOME doesn't move Documents, where the products' cache is by
    //default: the user's own. The test's folder's instead, as elsewhere)
    QSettings().setValue("ppp/cache_dir",QDir(dir.path()).filePath("Documents/gnss_products"));
#endif
    test_old_file();
    test_two_instances();
    test_backups_undo();
    test_heights();
    test_exports();
    test_stakeout();
    test_wgs84_exports();
    test_utm_export_default();
    test_assumed_heights();
    test_pole_in_comparisons();
    test_made_on_map();
    test_geojson_crs();
    test_plate_drop_export();
    const QString geoid=qEnvironmentVariable("GNSS_DATUM_GEOID"),model=qEnvironmentVariable("GNSS_DATUM_MODEL"),
                  program=qEnvironmentVariable("GNSS_DATUM_PROGRAM"),marks=qEnvironmentVariable("GNSS_DATUM_MARKS");
    if(!geoid.isEmpty()&&!model.isEmpty()&&!program.isEmpty()&&!marks.isEmpty())test_linz(geoid,model,program,marks);
    else std::printf("LINZ's files not given (GNSS_DATUM_GEOID, GNSS_DATUM_MODEL, GNSS_DATUM_PROGRAM, GNSS_DATUM_MARKS): the PositioNZ marks skipped\n");
    if(failures)
    {
        std::fprintf(stderr,"gnss_gui_survey_tests: %d check(s) FAILED\n",failures);
        return 1;
    }
    std::printf("gnss_gui_survey_tests: all passed\n");
    return 0;
}
