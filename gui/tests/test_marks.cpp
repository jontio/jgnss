//gnss_gui_marks_tests: LINZ's geodetic marks (marks.h), offscreen.
//
//Every file here is the test's own, made up in the shapes LINZ's services
//send (the LINZ Data Service's WFS CSV for layers 50787 and 50784, a layer's
//description, a geodetic database record): no code, place or value of
//LINZ's is in the repository, and nothing is downloaded. Checked:
//  - the CSV read: quoted fields with commas, quotes and line ends, CR LF,
//    a byte-order mark, a WKT point when the latitude and longitude columns
//    are empty, longitudes east of 180, rows without a code skipped, a WFS
//    error's XML refused; the vertical layer's NZVD2016 heights alone
//    joined (a local datum's left);
//  - a database record: the authorised coordinate, NZVD2016 height and
//    current condition, LINZ's codes named; another datum's refused;
//  - the conditions (greyed, warned), orders, beacons; codes typed;
//    sources' templates filled and the key kept out of anything shown;
//  - a download from local sources (the sources mechanism): a source that
//    fails tried past, the cache replaced only when the file came whole
//    (one short of the layer's count refused, the old kept), its date kept,
//    no key needed but asked for when the template has one;
//  - the map: thinned at low zoom and never past the budget, all of them
//    close in, greyed ones losing their cell, the time a paint takes over
//    a whole country's worth (133,000 made-up marks); the tape snapped to
//    two marks (their distance), a click's tooltip, a mark's menu
//    (Compare, Copy coordinates in, Add to my points), its copy in the
//    points (mode 7, locked, kept through points.json, never twice, exported
//    with LINZ's credit);
//  - the RTK base on the map: its marker, its popup (clicked, or the mouse
//    resting on it), the tape snapped to it, its menu (Copy coordinates
//    in, Save as survey point: kind RTK base with its datum and date, Go
//    to it), a base in ITRF2020 and one whose datum isn't known. With
//    GNSS_TEST_SHOTS, a folder: pictures of them.
//With LINZ's own rows (never in the repository): GNSS_MARKS_CSV (the marks
//layer's CSV) and GNSS_MARKS_VERTICAL_CSV (the heights layer's): each read.

#include "geodesy.h"
#include "look.h"
#include "mapdatum.h"
#include "maptab.h"
#include "marks.h"
#include "points.h"
#include "pppjob.h"
#include "receiversettings.h"

#include <QAction>
#include <QApplication>
#include <QClipboard>
#include <QCoreApplication>
#include <QDir>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QFile>
#include <QHelpEvent>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMenu>
#include <QPainter>
#include <QSettings>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTemporaryDir>
#include <QTimer>
#include <QToolTip>
#include <QUrl>
#include <QUrlQuery>

#include <cmath>
#include <cstdio>
#include <random>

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

//(made-up marks in layer 50787's columns: WKT first, as the WFS's CSV has
//its geometry)
static QByteArray sample_marks()
{
    QByteArray t="\xEF\xBB\xBF";
    t+="WKT,id,geodetic_code,current_mark_name,description,mark_type,beacon_type,mark_condition,order,land_district,latitude,longitude,ellipsoidal_height\n";
    t+="\"POINT (174.8 -41.3)\",1,TQA1,\"Test pillar, one\",\"A made-up \"\"pillar\"\", for the test\",Other,Pillar,Reliably Placed,2,Wellington,-41.300000000,174.800000000,25.1234\n";
    t+="\"POINT (174.801 -41.301)\",2,TQA2,Test pin,\"Two lines\r\nof description\",Pin,Not Beaconed,,6,Wellington,-41.301000000,174.801000000,\r\n";
    t+="\"POINT (174.802 -41.302)\",3,TQA3,Gone,Destroyed by works,Tube,Not Beaconed,Destroyed,5,Wellington,-41.302000000,174.802000000,30.5\n";
    t+="\"POINT (174.803 -41.303)\",4,TQA4,At risk,N/A,Lead Plug,Two metre beacon,Threatened,4,Wellington,-41.303000000,174.803000000,31.25\n";
    t+="\"POINT (174.804 -41.304)\",5,TQA5,Only WKT,,Other,Unknown,Not Specified,12,Wellington,,,\n";
    t+="\"POINT (183.4 -43.9)\",6,TQA6,East of 180,,Other,Not Beaconed,Reliably Placed,3,Chatham Islands,-43.900000000,183.400000000,10\n";
    t+="\"POINT (174.9 -41.2)\",7,,No code,,Other,Not Beaconed,,6,Wellington,-41.2,174.9,\n";
    return t;
}

static QByteArray sample_heights()
{
    QByteArray t="id,nod_id,geodetic_code,current_mark_name,description,mark_type,beacon_type,mark_condition,order,land_district,"
                 "normal_orthometric_height,coordinate_system,shape\n";
    t+="1,11,TQA1,\"Test pillar, one\",,Other,Pillar,,1V,Wellington,12.3456,New Zealand Vertical Datum 2016,\"POINT (174.8 -41.3)\"\n";
    t+="2,11,TQA1,\"Test pillar, one\",,Other,Pillar,,2V,Wellington,12.9,Wellington Vertical Datum 1953,\"POINT (174.8 -41.3)\"\n";
    t+="3,12,TQA2,Test pin,,Pin,Not Beaconed,,3V,Wellington,7.5,New Zealand Vertical Datum 2016,\"POINT (174.801 -41.301)\"\n";
    t+="4,13,TQZZ,Not a mark here,,Pin,Not Beaconed,,3V,Wellington,1.0,New Zealand Vertical Datum 2016,\"POINT (174.9 -41.2)\"\n";
    return t;
}

static void test_csv()
{
    QVector<GeodeticMark> m;
    QString err;
    int skipped=-1;
    CHECK(marks::parse_csv(sample_marks(),m,err,&skipped));
    CHECK(err.isEmpty());
    CHECK(m.size()==6);
    CHECK(skipped==1);
    if(m.size()!=6)return;
    CHECK(m[0].code=="TQA1"&&m[0].name=="Test pillar, one"&&m[0].description=="A made-up \"pillar\", for the test");
    CHECK(m[0].order=="2"&&(m[0].order_rank()==2)&&m[0].beaconed()&&(m[0].health()==GeodeticMark::Good));
    CHECK((m[0].lat==-41.3)&&(m[0].lon==174.8)&&(m[0].h==25.1234));
    CHECK(m[1].description=="Two lines\r\nof description");
    CHECK(!std::isfinite(m[1].h)&&!m[1].beaconed()&&(m[1].health()==GeodeticMark::Unrecorded));
    CHECK(m[2].bad()&&m[2].condition_note().startsWith("destroyed"));
    CHECK((m[3].health()==GeodeticMark::Warn)&&m[3].beaconed()&&(m[3].condition_note()=="threatened"));
    //(no latitude and longitude: the WKT's, told apart by their sizes)
    CHECK(std::fabs(m[4].lat+41.304)<1e-12&&std::fabs(m[4].lon-174.804)<1e-12);
    CHECK(m[4].health()==GeodeticMark::Unrecorded);
    //(east of 180: as the map has it)
    CHECK(std::fabs(m[5].lon-(183.4-360))<1e-9);
    //(a WFS error, not a CSV)
    QVector<GeodeticMark> none;
    CHECK(!marks::parse_csv("<?xml version=\"1.0\"?><ows:ExceptionReport><ows:Exception><ows:ExceptionText>Unauthorized</ows:ExceptionText>"
                            "</ows:Exception></ows:ExceptionReport>",none,err));
    CHECK(err.contains("Unauthorized"));
    //(the heights: NZVD2016's alone)
    QHash<QString,marks::Height> h;
    int rows=0;
    CHECK(marks::parse_vertical_csv(sample_heights(),h,err,&rows));
    CHECK(rows==4);
    CHECK(h.size()==3);
    CHECK(h.value("TQA1").h==12.3456&&h.value("TQA1").order=="1V");
    CHECK(marks::join_heights(m,h)==2);
    CHECK(m[0].nzvd2016==12.3456&&m[0].nzvd_order=="1V"&&m[1].nzvd2016==7.5&&!std::isfinite(m[2].nzvd2016));
    std::printf("marks CSV: %d marks read, %d row skipped, 2 NZVD2016 heights joined\n",(int)m.size(),skipped);
}

static QByteArray sample_record(const QString &coordsys="NZGD2000")
{
    QJsonObject o;
    o["geodetic_code"]="TQB1";
    o["name"]="Made-up mark";
    QJsonObject md;
    md["description"]="A tube, for the test";
    md["mark_type"]="IT";
    md["beacon_type"]="NB";
    md["land_district"]="Wellington";
    o["mark_data"]=md;
    QJsonObject c;
    c["coordsys"]=coordsys;
    c["status"]="AUTH";
    c["latitude"]=-41.25;
    c["longitude"]=174.75;
    c["height"]=40.125;
    c["crd_order"]="5";
    c["auth_date"]="2020-01-02T03:04:05";
    c["calc_ref"]="a made-up adjustment";
    o["coordinate"]=c;
    QJsonArray vd;
    QJsonObject nz;
    nz["coordsys"]="NZVD2016";
    QJsonArray hs;
    hs.append(QJsonObject{{"status","DECM"},{"height",26.0},{"hgt_order","3V"}});
    hs.append(QJsonObject{{"status","AUTH"},{"height",27.5},{"hgt_order","2V"}});
    nz["height"]=hs;
    vd.append(nz);
    vd.append(QJsonObject{{"coordsys","WELLHT1953"},{"height",QJsonArray{QJsonObject{{"status","AUTH"},{"height",28.0},{"hgt_order","2V"}}}}});
    o["vdatum"]=vd;
    QJsonObject st;
    st["MARK"]=QJsonArray{QJsonObject{{"condition","DMGD"},{"status","CURR"}},QJsonObject{{"condition","RELB"},{"status","HIST"}}};
    o["mark_state"]=st;
    return QJsonDocument(o).toJson();
}

static void test_record()
{
    GeodeticMark m;
    QString err;
    CHECK(marks::parse_record(sample_record(),m,err));
    CHECK(m.code=="TQB1"&&m.name=="Made-up mark"&&m.type=="Tube"&&m.beacon=="Not Beaconed"&&!m.beaconed());
    CHECK(m.lat==-41.25&&m.lon==174.75&&m.h==40.125&&m.order=="5");
    CHECK(m.nzvd2016==27.5&&m.nzvd_order=="2V");
    CHECK(m.condition=="Damaged"&&m.bad());
    CHECK(m.auth_date.startsWith("2020-01-02"));
    CHECK(!marks::parse_record(sample_record("NZGD1949"),m,err)&&err.contains("NZGD1949"));
    CHECK(!marks::parse_record("<html>Not found</html>",m,err));
    QString pub;
    int n=0;
    CHECK(marks::parse_layer_info("{\"published_at\":\"2026-01-01T00:00:00Z\",\"version\":{\"data_published_at\":\"2026-12-06T00:58:18Z\"},"
                                  "\"data\":{\"feature_count\":123}}",pub,n));
    CHECK(pub=="2026-12-06T00:58:18Z"&&n==123);
}

static void test_helpers()
{
    CHECK(marks::normal_code(" tqa1 ")=="TQA1");
    CHECK(marks::normal_code("TQA")=="");
    CHECK(marks::normal_code("TQA1;")=="");
    CHECK((marks::codes_in("tqa1, TQB2;tqa1  tqc3 x")==QStringList{"TQA1","TQB2","TQC3"}));
    const QString key="s3cr3t+key/1";
    const QString u=marks::fill("https://lds.example/services;key={key}/wfs?code={code}",key,"TQA1");
    CHECK(u=="https://lds.example/services;key=s3cr3t%2Bkey%2F1/wfs?code=TQA1");
    //(the key out of anything shown: as typed, as it goes in a URL, and any key= in a URL)
    const QString said=marks::scrub("Error transferring "+u+" - "+key+" refused; https://x/services;key=OTHER/wfs",key);
    CHECK(!said.contains(key)&&!said.contains("s3cr3t")&&!said.contains("OTHER")&&said.contains("{key}"));
    //(the built-in sources: the whole layers by the LDS's WFS, the key left for the GUI)
    const QStringList g=marks::templates(QString(),"MARKS","geodetic");
    CHECK(g.size()==1&&g.first().contains("{key}")&&g.first().contains("layer-50787"));
    CHECK(marks::templates(QString(),"MARK","record").first().contains("{code}"));
    //(the colours: darker, better; one not known grey)
    CHECK(marks::order_colour(0).lightness()<marks::order_colour(5).lightness());
    CHECK(marks::order_colour(5).lightness()<marks::order_colour(9).lightness());
}

//(a download's end: done's ok and text, and what progress said)
struct Done
{
    bool ok=false,came=false;
    QString text;
    QStringList said;
};

static Done run_download(GeodeticMarks &g,const QString &key)
{
    Done d;
    QEventLoop loop;
    QObject ctx;
    QObject::connect(&g,&GeodeticMarks::progress,&ctx,[&](const QString &t){d.said<<t;});
    QObject::connect(&g,&GeodeticMarks::done,&ctx,[&](bool ok,const QString &t){d.ok=ok;d.text=t;d.came=true;loop.quit();});
    QTimer::singleShot(20000,&loop,&QEventLoop::quit);
    g.download(key);
    if(!d.came)loop.exec();
    return d;
}

static void test_download(const QString &dir)
{
    //(the sources: a products' cache of the test's own, its sources.conf's
    //MARKS rules local files; the first marks source missing (its name has
    //the key in it, which must not be said))
    const QString src=dir+"/src",cache=dir+"/cache",folder=dir+"/marks";
    write_file(src+"/marks.csv",sample_marks());
    write_file(src+"/heights.csv",sample_heights());
    write_file(src+"/info_ok.json","{\"version\":{\"data_published_at\":\"2026-12-06T00:58:18Z\"},\"data\":{\"feature_count\":7}}");
    write_file(src+"/info_more.json","{\"version\":{\"data_published_at\":\"2026-12-07T00:58:18Z\"},\"data\":{\"feature_count\":1000}}");
    write_file(src+"/hinfo.json","{\"version\":{\"data_published_at\":\"2026-12-06T00:58:32Z\"},\"data\":{\"feature_count\":4}}");
    auto sources=[&](const QString &info)
    {
        write_file(cache+"/sources.conf",QString("# test\n"
            "MARKS geodetic-info %1/%2\n"
            "MARKS geodetic %1/missing_{key}.csv\n"
            "MARKS geodetic %1/marks.csv\n"
            "MARKS vertical-info %1/hinfo.json\n"
            "MARKS vertical %1/heights.csv\n"
            "MARK record %1/record_{code}.json\n"
            "MARK page https://gdb.example/mark/{code}\n").arg(src,info).toUtf8());
    };
    sources("info_ok.json");
    GeodeticMarks g;
    g.set_folder(folder,cache);
    CHECK(!g.ensure_loaded());
    CHECK(g.info_text().contains("not downloaded"));
    //(a key the template wants and none given: nothing asked)
    const Done nokey=run_download(g,"");
    CHECK(!nokey.ok&&nokey.text.contains("API key"));
    const QString key="k3y-of-the-test";
    const Done d=run_download(g,key);
    CHECK(d.came&&d.ok);
    CHECK(!d.text.contains(key));
    for(const QString &t:d.said)CHECK(!t.contains(key));
    CHECK(g.loaded()&&g.have_file()&&(g.list().size()==6));
    CHECK(QFile::exists(folder+"/"+GeodeticMarks::marks_file_name())&&QFile::exists(folder+"/"+GeodeticMarks::heights_file_name()));
    CHECK(!QFile::exists(folder+"/"+GeodeticMarks::marks_file_name()+".part"));
    QFile inf(folder+"/"+GeodeticMarks::info_file_name());
    CHECK(inf.open(QIODevice::ReadOnly));
    const QByteArray info=inf.readAll();
    CHECK(!info.contains(key.toUtf8()));
    const QJsonObject io=QJsonDocument::fromJson(info).object();
    CHECK(io.value("geodetic").toObject().value("published").toString()=="2026-12-06T00:58:18Z");
    CHECK(io.value("geodetic").toObject().value("marks").toInt()==6);
    CHECK(io.value("vertical").toObject().value("nzvd2016").toInt()==3);
    CHECK(g.info_text().contains("6 marks")&&g.info_text().contains("LINZ's of"));
    const int i=g.find("tqa1");
    CHECK(i>=0&&g.list().at(i).nzvd2016==12.3456);
    CHECK(g.page_url("TQA1")=="https://gdb.example/mark/TQA1");
    std::printf("marks download from local sources: %s\n",qPrintable(d.text));
    //(the layer has more than came: refused, the cached copy kept)
    sources("info_more.json");
    const QByteArray before=[&]{QFile f(folder+"/"+GeodeticMarks::marks_file_name());f.open(QIODevice::ReadOnly);return f.readAll();}();
    const Done shortd=run_download(g,key);
    CHECK(shortd.came&&!shortd.ok&&shortd.text.contains("only 7 of the layer's 1000"));
    CHECK(!shortd.text.contains(key));
    const QByteArray after=[&]{QFile f(folder+"/"+GeodeticMarks::marks_file_name());f.open(QIODevice::ReadOnly);return f.readAll();}();
    CHECK(before==after);
    CHECK(g.loaded()&&(g.list().size()==6));
    //(one mark by its code: the record's source, the code alone in it)
    write_file(src+"/record_TQB1.json",sample_record());
    GeodeticMark got;
    QString gerr="none";
    QEventLoop loop;
    QObject ctx;
    QObject::connect(&g,&GeodeticMarks::record,&ctx,[&](const QString &,const GeodeticMark &m,const QString &e){got=m;gerr=e;loop.quit();});
    QTimer::singleShot(10000,&loop,&QEventLoop::quit);
    g.fetch_record("tqb1");
    loop.exec();
    CHECK(gerr.isEmpty()&&got.code=="TQB1"&&got.nzvd2016==27.5);
    //(put with the others: drawn and found)
    const int k=g.put(got);
    CHECK(k>=0&&g.find("TQB1")==k&&g.list().size()==7);
    //(a file with every row twice, a page sent again say: each mark once)
    {
        QByteArray twice=sample_marks();
        const int nl=twice.indexOf('\n');
        twice+=twice.mid(nl+1);
        write_file(dir+"/twice/"+GeodeticMarks::marks_file_name(),twice);
        GeodeticMarks t;
        t.set_folder(dir+"/twice",cache);
        CHECK(t.ensure_loaded());
        CHECK(t.list().size()==6);
    }
    std::printf("a mark by its code: %s, NZVD2016 %.4f m (%s)\n",qPrintable(got.code),got.nzvd2016,qPrintable(got.nzvd_order));
}

//A stand-in for the LINZ Data Service on 127.0.0.1: a layer's description
//(its feature count), and its WFS's CSV for the right key, a page at a time
//as STARTINDEX and COUNT ask (each page with its header line), HTTP 401 for
//another key. What was asked is kept
class FakeLds:public QObject
{
public:
    QTcpServer server;
    QByteArray header;
    QList<QByteArray> rows;
    QString key;
    QStringList asked;
    explicit FakeLds(const QByteArray &csv,const QString &k):key(k)
    {
        QList<QByteArray> lines=csv.split('\n');
        header=lines.takeFirst();
        for(const QByteArray &l:lines)if(!l.isEmpty())rows<<l;
        server.listen(QHostAddress::LocalHost,0);
        connect(&server,&QTcpServer::newConnection,this,[this]
        {
            while(QTcpSocket *s=server.nextPendingConnection())
            {
                connect(s,&QTcpSocket::readyRead,s,[this,s]
                {
                    const QByteArray req=s->peek(65536);
                    if(!req.contains("\r\n\r\n"))return;
                    s->readAll();
                    const QByteArray path=req.split(' ').value(1);
                    asked<<QString::fromLatin1(path);
                    QByteArray body,status="200 OK";
                    if(path.contains("/services/api/"))
                        body=QString("{\"version\":{\"data_published_at\":\"2026-12-06T00:58:18Z\"},\"data\":{\"feature_count\":%1}}")
                             .arg(rows.size()).toUtf8();
                    else if(!path.contains(("key="+key+"/").toUtf8()))
                    {
                        status="401 Unauthorized";
                        body="<html>Unauthorized</html>";
                    }
                    else
                    {
                        const QUrlQuery q(QUrl::fromEncoded("http://x"+path).query());
                        const int start=q.queryItemValue("STARTINDEX").isEmpty()?0:q.queryItemValue("STARTINDEX").toInt();
                        const int count=q.queryItemValue("COUNT").isEmpty()?rows.size():q.queryItemValue("COUNT").toInt();
                        body=header+"\n";
                        for(int i=start;(i<start+count)&&(i<rows.size());i++)body+=rows[i]+"\n";
                    }
                    s->write("HTTP/1.1 "+status+"\r\nContent-Type: text/plain\r\nContent-Length: "+QByteArray::number(body.size())+
                             "\r\nConnection: close\r\n\r\n"+body);
                    s->disconnectFromHost();
                });
                connect(s,&QTcpSocket::disconnected,s,&QObject::deleteLater);
            }
        });
    }
    QString base() const {return QString("http://127.0.0.1:%1").arg(server.serverPort());}
};

static void test_wfs_pages(const QString &dir)
{
    //(pages of 2: the marks' 7 rows in 4 pages, the heights' 4 in 2, each
    //read as one file; a wrong key refused and never said. One row a line,
    //no byte-order mark: the stand-in's pages are lines)
    QByteArray flat=sample_marks();
    flat.remove(0,3);
    flat.replace("Two lines\r\nof description","Two lines of description");
    flat.replace("\r\n","\n");
    const QString key="the-right-key";
    FakeLds lds(flat,key);
    FakeLds hts(sample_heights(),key);
    CHECK(lds.server.isListening()&&hts.server.isListening());
    const QString cache=dir+"/wfs_cache",folder=dir+"/wfs_marks";
    write_file(cache+"/sources.conf",QString(
        "MARKS geodetic-info %1/services/api/v1.x/layers/50787/\n"
        "MARKS geodetic %1/services;key={key}/wfs?service=WFS&version=2.0.0&request=GetFeature&typeNames=layer-50787&outputFormat=csv\n"
        "MARKS vertical-info %2/services/api/v1.x/layers/50784/\n"
        "MARKS vertical %2/services;key={key}/wfs?service=WFS&version=2.0.0&request=GetFeature&typeNames=layer-50784&outputFormat=csv\n")
        .arg(lds.base(),hts.base()).toUtf8());
    GeodeticMarks g;
    g.set_folder(folder,cache);
    g.set_page_features(2);
    //(a wrong key: refused, the key never said)
    const Done wrong=run_download(g,"a-wrong-key");
    CHECK(wrong.came&&!wrong.ok&&wrong.text.contains("refused the key (HTTP 401)"));
    CHECK(!wrong.text.contains("a-wrong-key"));
    CHECK(!g.loaded());
    lds.asked.clear();
    const Done d=run_download(g,key);
    CHECK(d.came&&d.ok);
    CHECK(!d.text.contains(key));
    CHECK(g.loaded()&&(g.list().size()==6));
    //(the description, then pages 0-1, 2-3, 4-5 (and the row with no
    //code, counted): 7 rows, 4 pages)
    int pages=0;
    for(const QString &a:lds.asked)pages+=a.contains("STARTINDEX=");
    CHECK(pages==4);
    CHECK(lds.asked.size()==5);
    CHECK(!lds.asked.isEmpty()&&lds.asked.last().contains("STARTINDEX=6&COUNT=2"));
    //(the file has one header line)
    QFile f(folder+"/"+GeodeticMarks::marks_file_name());
    CHECK(f.open(QIODevice::ReadOnly));
    CHECK(f.readAll().count("geodetic_code")==1);
    //(the heights: 4 rows, more than a page of 2: paged too)
    int hpages=0;
    for(const QString &a:hts.asked)hpages+=a.contains("STARTINDEX=");
    CHECK(hpages==2);
    const int i=g.find("TQA1");
    CHECK((i>=0)&&(g.list().at(i).nzvd2016==12.3456));
    std::printf("the LDS stand-in: %d pages of marks, %d of heights; %s\n",pages,hpages,qPrintable(d.text));
}

//(a whole country's worth of made-up marks: N over New Zealand's box, a
//few in bad condition, orders 0 to 12)
static QByteArray country(int n,unsigned seed)
{
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> la(-46.6,-34.4),lo(166.4,178.6),u(0,1);
    QByteArray t="geodetic_code,current_mark_name,mark_type,beacon_type,mark_condition,order,latitude,longitude,ellipsoidal_height\n";
    t.reserve(n*90);
    for(int i=0;i<n;i++)
    {
        const double v=u(rng);
        const char *cond=(v<0.05)?"Destroyed":((v<0.07)?"Threatened":"Reliably Placed");
        t+=QString("C%1,Mark %2,Pin,%3,%4,%5,%6,%7,%8\n").arg(i,3,36,QChar('0')).arg(i).arg((u(rng)<0.1)?"Pillar":"Not Beaconed")
           .arg(cond).arg((int)(u(rng)*13)).arg(la(rng),0,'f',9).arg(lo(rng),0,'f',9).arg(u(rng)*500,0,'f',4).toUtf8();
    }
    return t;
}

static void test_map(const QString &dir)
{
    MapDatum *md=MapDatum::shared();
    const double today=std::floor(MapDatum::now_mjd())+0.5;
    md->set_display(MapDatum::ShowNzgd2000,today);
    //(the marks: the sample ones, near each other in Wellington)
    const QString folder=dir+"/map_marks";
    write_file(folder+"/"+GeodeticMarks::marks_file_name(),sample_marks());
    write_file(folder+"/"+GeodeticMarks::heights_file_name(),sample_heights());
    GeodeticMarks *g=GeodeticMarks::shared();
    g->set_folder(folder,dir+"/no_cache");
    CHECK(g->ensure_loaded());
    SurveyPoints points;
    MapTab tab;
    tab.set_points(&points);
    tab.resize(1400,900);
    MapView *v=tab.map_view();
    v->resize(1000,800);
    tab.act({"marks on","at -41.3015,174.8015 17"});
    v->grab();
    //(close in: every one there drawn)
    CHECK(v->marks_there()==5);
    CHECK(v->marks_drawn()==5);
    //(the tape snapped to two of them: their distance, in the map's datum)
    v->click_through({"mark:TQA1","mark:TQA2"});
    CHECK(v->tape_size()==2);
    if(v->tape_size()==2)
    {
        CHECK(v->tape_name(0)=="LINZ TQA1"&&v->tape_name(1)=="LINZ TQA2");
        double s=0,az=0,want=0;
        geodesy::inverse(v->tape_ll(0).x(),v->tape_ll(0).y(),v->tape_ll(1).x(),v->tape_ll(1).y(),s,az);
        geodesy::inverse(-41.3,174.8,-41.301,174.801,want,az);
        CHECK(std::fabs(s-want)<1e-6);
        std::printf("the tape from TQA1 to TQA2: %.3f m (%.3f m between LINZ's coordinates)\n",s,want);
    }
    v->set_measuring(false);
    //(a mark's menu: compare with it (its copy, the reference), copy its
    //coordinates, add it (once))
    tab.act({"markmenu TQA1 copy"});
    QMenu *menu=nullptr;
    for(QWidget *w:QApplication::topLevelWidgets())if(auto *m=qobject_cast<QMenu*>(w))if(m->isVisible()&&!m->actions().isEmpty()&&
        m->actions().first()->text().startsWith("LINZ TQA1"))menu=m;
    CHECK(menu);
    if(menu)
    {
        QAction *cmp=nullptr,*add=nullptr;
        QMenu *copy=nullptr;
        for(QAction *a:menu->actions())
        {
            if(a->text().startsWith("Compare the fixes with it"))cmp=a;
            if(a->text().startsWith("Add to my points"))add=a;
            if(a->menu()&&a->text()=="Copy coordinates in")copy=a->menu();
        }
        CHECK(cmp&&add&&copy);
        if(copy)
        {
            copy->actions().first()->trigger();
            const QString c=QGuiApplication::clipboard()->text();
            CHECK(c.startsWith("LINZ TQA1: -41.300000000, 174.800000000, 25.1234 m (NZGD2000)"));
            CHECK(c.endsWith("NZVD2016 12.3456 m"));
            std::printf("copied: %s\n",qPrintable(c));
        }
        if(cmp)cmp->trigger();
        menu->close();
    }
    CHECK(points.list().size()==1);
    const int r=points.row_of_linz("TQA1");
    CHECK(r==0);
    if(r==0)
    {
        const SurveyPoint p=points.list().at(0);
        CHECK(points.reference_id()==p.id);
        CHECK(p.name=="LINZ TQA1"&&p.mode==9&&p.linz_mark()&&!p.dropped()&&p.datum=="NZGD2000");
        CHECK(p.lat==-41.3&&p.lon==174.8&&p.h==25.1234&&p.h_msl==12.3456&&p.height_from=="NZVD2016");
        CHECK(p.linz.value("order").toString()=="2"&&p.linz.value("credit").toString().contains("CC BY 4.0"));
        //(locked: no other measured datum; kept through points.json)
        points.set_measured_datum(0,"WGS84",QString());
        CHECK(points.list().at(0).datum=="NZGD2000");
        const SurveyPoint back=SurveyPoint::from_json(p.to_json());
        CHECK(back.mode==9&&back.linz_code()=="TQA1"&&back.h_msl==12.3456&&back.linz==p.linz);
        CHECK(Position::kind(9)=="LINZ mark"&&Position::mode_name(9)=="linz");
        CHECK(point_html(p).contains("NZVD2016")&&point_html(p).contains("CC BY 4.0"));
        //(exported with LINZ's credit, as CC BY 4.0 asks: in the map's datum, as CSV. GPX and KML
        //are WGS84 now, which an NZGD2000 point needs the deformation model for: none here)
        for(const char *ext:{"csv"})
        {
            QString err;
            const QString f=dir+"/points."+ext;
            CHECK(points.export_to(f,err));
            QFile in(f);
            CHECK(in.open(QIODevice::ReadOnly)&&in.readAll().contains("LINZ geodetic marks TQA1 as published"));
        }
    }
    //(once: added again, the same row)
    tab.act({"addmark TQA1"});
    CHECK(points.list().size()==1);
    //(a click on one: what it is)
    tab.act({"markclick TQA3"});
    //(greyed and crossed: in bad condition; far out, a cell's better one drawn)
    tab.act({"at -41.3015,174.8015 9"});
    v->grab();
    CHECK(v->marks_there()==5);
    CHECK(v->marks_drawn()==1);
    md->set_display(MapDatum::ShowNzgd2000,today);
}

static void test_country(const QString &dir)
{
    //(133,000 made-up marks, a whole country's worth: read, and a paint at
    //each zoom, thinned and within the budget (Settings, Map: 20,000))
    const QString folder=dir+"/country";
    const QByteArray data=country(133000,7);
    write_file(folder+"/"+GeodeticMarks::marks_file_name(),data);
    GeodeticMarks *g=GeodeticMarks::shared();
    g->set_folder(folder,dir+"/no_cache");
    QElapsedTimer t;
    t.start();
    CHECK(g->ensure_loaded());
    const double read_ms=t.nsecsElapsed()/1e6;
    CHECK(g->list().size()==133000);
    std::printf("133,000 marks (%.1f MB) read and indexed in %.0f ms\n",data.size()/1e6,read_ms);
    SurveyPoints points;
    MapTab tab;
    tab.set_points(&points);
    tab.resize(1400,900);
    MapView *v=tab.map_view();
    v->resize(1280,800);
    v->set_draw_budget(20000);
    tab.act({"marks on"});
    for(int z:{5,8,11,14,17,20})
    {
        tab.act({QString("at -41.29,174.78 %1").arg(z)});
        v->grab();
        double best=1e9;
        for(int k=0;k<3;k++)
        {
            v->refresh();
            t.restart();
            v->grab();
            best=std::min(best,t.nsecsElapsed()/1e6);
        }
        std::printf("zoom %2d: %6d marks here, %5d drawn, a paint %.1f ms\n",z,v->marks_there(),v->marks_drawn(),best);
        CHECK(v->marks_drawn()<=20000);
        CHECK(v->marks_drawn()<=v->marks_there());
        if(z<=8)CHECK(v->marks_drawn()<v->marks_there());
        if(z>=17)CHECK(v->marks_drawn()==v->marks_there());
        CHECK(best<1000);
    }
    //(a smaller budget: never past it)
    v->set_draw_budget(1000);
    tab.act({"at -41.29,174.78 8"});
    v->grab();
    CHECK(v->marks_drawn()<=1000);
    std::printf("budget 1,000 at zoom 8: %d drawn of %d\n",v->marks_drawn(),v->marks_there());
}

//(a snapshot with RTK against a base: its name, station ID, antenna and
//its antenna's place, in DATUM (empty: not known, null as the receiver
//sends it); the rover RTK fixed at RLAT, RLON, RH in it, now)
static Snapshot base_snapshot(const QString &datum,double blat,double blon,double bh,double rlat,double rlon,double rh)
{
    QJsonObject base;
    base["name"]="TEST00NZL0";
    base["id"]=7;
    base["antenna"]="TRM57971.00     NONE";
    base["lat"]=blat;
    base["lon"]=blon;
    base["height"]=bh;
    QJsonObject rtk;
    rtk["mode"]="fixed";
    rtk["t"]=1000.0;
    rtk["age"]=1.2;
    rtk["current"]=true;
    rtk["ratio"]=12.0;
    rtk["lat"]=rlat;
    rtk["lon"]=rlon;
    rtk["height"]=rh;
    rtk["sigma_enu"]=QJsonArray{0.004,0.004,0.010};
    rtk["base"]=base;
    rtk["caster"]=QJsonObject{{"connected",true},{"bytes",1000},{"state","connected"}};
    rtk["datum"]=datum.isEmpty()?QJsonValue():QJsonValue(datum);
    QJsonObject fix;
    fix["ok"]=true;
    fix["lat"]=rlat+0.00001;
    fix["lon"]=rlon-0.00001;
    fix["height"]=rh+1;
    fix["height_msl"]=rh-12;
    QJsonObject o;
    o["t"]=1000.0;
    o["utc"]=QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs);
    o["fix"]=fix;
    o["rtk"]=rtk;
    return Snapshot::from_json(o);
}

//(the visible menu whose first entry (its section) starts with TITLE)
static QMenu *open_menu(const QString &title)
{
    for(QWidget *w:QApplication::topLevelWidgets())if(auto *m=qobject_cast<QMenu*>(w))
        if(m->isVisible()&&!m->actions().isEmpty()&&m->actions().first()->text().startsWith(title))return m;
    return nullptr;
}

//(a picture of the tab with what's open over it (the tooltip, menus), each
//where it is on the screen)
static void shot(QWidget &tab,const QString &file,const QList<QWidget *> &over={})
{
    QImage img=tab.grab().toImage();
    {
        QPainter p(&img);
        const QPoint o=tab.mapToGlobal(QPoint(0,0));
        for(QWidget *w:over)if(w&&w->isVisible())p.drawPixmap(w->mapToGlobal(QPoint(0,0))-o,w->grab());
    }
    CHECK(img.save(file));
    std::printf("  picture: %s\n",qPrintable(QDir::toNativeSeparators(file)));
}

static QWidget *tooltip_window()
{
    for(QWidget *w:QApplication::topLevelWidgets())if(w->inherits("QTipLabel")&&w->isVisible())return w;
    return nullptr;
}

//the RTK base on the map (the user, 9 Dec: "snap to the base station ...
//and/or make it a marker"): its marker in its kind's brown, a click's and a
//rest's popup (its name, where it is in the map's datum and as the base
//gives it, how far from the latest fix, its antenna); the tape measure
//snapped to it, a click a few pixels off too, not one far off; its menu
//(Copy coordinates in, Save as survey point: kind RTK base, its datum and
//date; Go to it); a base in ITRF2020 (its date kept; no model here: drawn as
//measured, said) and one whose datum isn't known (as measured, in the same
//datum as RTK's positions of it). Made-up places; the map's tiles asked of
//a closed port here (nothing fetched from the internet). With
//GNSS_TEST_SHOTS: pictures of the marker, its popup, the tape snapped to it
//and its menu
static void test_base(const QString &dir)
{
    const QString shots=qEnvironmentVariable("GNSS_TEST_SHOTS");
    if(!shots.isEmpty())QDir().mkpath(shots);
    QSettings st;
    const QVariant was_cache=st.value("ppp/cache_dir"),was_source=st.value("map/source"),was_marks=st.value("map/marks");
    const QString cache=dir+"/base_products";
    write_file(pppjob::sources_file(cache),"TILES streets http://127.0.0.1:9/{z}/{x}/{y}.png\n");
    st.setValue("ppp/cache_dir",cache);
    st.setValue("map/source",(int)MapView::Streets);
    st.setValue("map/marks",false);
    st.sync();
    MapDatum *md=MapDatum::shared();
    QString err;
    md->use_model(QString(),err);
    const double today=std::floor(MapDatum::now_mjd())+0.5;
    //(made-up places: the base, and the rover 28 m from it, 5 m lower)
    const double blat=-41.29,blon=174.78,bh=30.0;
    const double rlat=-41.2898,rlon=174.7802,rh=25.0;
    SurveyPoints points(nullptr,dir+"/base_points/points.json");
    int went=-1;
    {
        MapTab tab;
        tab.set_points(&points);
        QObject::connect(&tab,&MapTab::go_to,[&went](int r){went=r;});
        tab.resize(1240,760);
        tab.show();
        md->set_display(MapDatum::ShowNzgd2000,today);
        MapView *v=tab.map_view();
        CHECK(v->tile_templates().value(0).startsWith("http://127.0.0.1:9/"));
        tab.update_from(base_snapshot("NZGD2000",blat,blon,bh,rlat,rlon,rh));
        tab.act({QString("at %1,%2 19").arg(blat+0.0001,0,'f',6).arg(blon+0.0001,0,'f',6)});
        QApplication::processEvents();
        v->grab();
        const MapView::Base &b=v->base();
        CHECK(b.have&&(b.name=="TEST00NZL0")&&(b.id==7)&&(b.antenna=="TRM57971.00 NONE")&&(b.datum=="NZGD2000"));
        CHECK(b.pl.in_datum&&!b.pl.moved&&(b.pl.lat==blat)&&(b.pl.lon==blon)&&(b.pl.h==bh));
        CHECK(b.shown.in_datum&&(b.shown.lat==blat)&&(b.shown.lon==blon));
        //the marker: drawn in the base's brown (inside its triangle, beside
        //the white dot on its point)
        {
            const QImage img=v->grab().toImage();
            const QPointF q=v->base_screen();
            const QColor got=img.pixelColor(QPoint(qRound(q.x()+4),qRound(q.y()+4)));
            const QColor want=look::mode_colour(10);
            CHECK((std::abs(got.red()-want.red())<16)&&(std::abs(got.green()-want.green())<16)&&(std::abs(got.blue()-want.blue())<16));
            const QColor dot=img.pixelColor(q.toPoint());
            CHECK((dot.red()>230)&&(dot.green()>230)&&(dot.blue()>230));
            std::printf("the base's marker at %.0f, %.0f: rgb(%d,%d,%d) in it, rgb(%d,%d,%d) its point\n",q.x(),q.y(),
                        got.red(),got.green(),got.blue(),dot.red(),dot.green(),dot.blue());
        }
        if(!shots.isEmpty())shot(tab,shots+"/base_marker.png");
        //its popup: its name, where it is in the map's datum and as the
        //base gives it, how far from the latest fix, its antenna
        const QString html=v->base_html();
        double s=0,az=0;
        geodesy::inverse(rlat,rlon,blat,blon,s,az);
        std::printf("the base's popup: %s\n",qPrintable(html));
        CHECK(html.contains("RTK base TEST00NZL0</b> (station 7)"));
        CHECK(html.contains("shown: -41.290000000, 174.780000000, 30.000 m (NZGD2000) (the default)"));
        CHECK(html.contains("as the base gives it: -41.290000000, 174.780000000, 30.000 m (NZGD2000)"));
        CHECK(html.contains(QString("%1 m from the latest fix (RTK fixed), towards %2&deg;").arg(s,0,'f',3).arg(az,0,'f',0)));
        CHECK(html.contains("5.000 m up"));
        CHECK(html.contains("antenna: TRM57971.00 NONE"));
        CHECK(!html.contains("aren't both in"));
        //(a click on it: that popup, it ringed)
        QToolTip::hideText();
        tab.act({"baseclick"});
        CHECK(QToolTip::isVisible()&&(QToolTip::text()==html));
        if(!shots.isEmpty())shot(tab,shots+"/base_popup.png",{tooltip_window()});
        //(the mouse resting on it: the same; not off it)
        QToolTip::showText(v->mapToGlobal(QPoint(5,5)),"something else",v);
        {
            const QPoint at=(v->base_screen()+QPointF(2,-3)).toPoint();
            QHelpEvent he(QEvent::ToolTip,at,v->mapToGlobal(at));
            QApplication::sendEvent(v,&he);
            CHECK(QToolTip::text()==html);
        }
        QToolTip::showText(v->mapToGlobal(QPoint(5,5)),"something else",v);
        {
            const QPoint at=(v->base_screen()+QPointF(40,40)).toPoint();
            QHelpEvent he(QEvent::ToolTip,at,v->mapToGlobal(at));
            QApplication::sendEvent(v,&he);
            CHECK(QToolTip::text()=="something else");
        }
        QToolTip::hideText();
        tab.act({QString("at %1,%2 19").arg(blat+0.0001,0,'f',6).arg(blon+0.0001,0,'f',6)});
        //the tape measure snaps to it: from the base to the latest position,
        //in the map's datum
        v->click_through({"base","here"});
        CHECK(v->tape_size()==2);
        if(v->tape_size()==2)
        {
            CHECK((v->tape_name(0)=="base TEST00NZL0")&&(v->tape_name(1)=="here"));
            double t=0,taz=0;
            geodesy::inverse(v->tape_ll(0).x(),v->tape_ll(0).y(),v->tape_ll(1).x(),v->tape_ll(1).y(),t,taz);
            CHECK(std::fabs(t-s)<1e-6);
            std::printf("the tape from the base to here: %.3f m (%.3f m between them)\n",t,s);
        }
        v->set_measuring(false);
        //(a click 1.5 m from it, a few pixels at zoom 19, snaps to it; one 25 m off doesn't)
        const double me=111319.49*std::cos(blat*M_PI/180);
        v->click_through({QString("%1,%2").arg(blat,0,'f',9).arg(blon+1.5/me,0,'f',9),"here"});
        CHECK((v->tape_size()==2)&&(v->tape_name(0)=="base TEST00NZL0"));
        v->set_measuring(false);
        v->click_through({QString("%1,%2").arg(blat,0,'f',9).arg(blon-25/me,0,'f',9),"here"});
        CHECK((v->tape_size()==2)&&v->tape_name(0).isEmpty());
        v->set_measuring(false);
        //(the tape from the latest position, the mouse on the base: its
        //snap ring, and the length to it)
        v->click_through({"here","~base"});
        CHECK(v->tape_size()==1);
        if(!shots.isEmpty())shot(tab,shots+"/base_tape_snapped.png");
        v->set_measuring(false);
        //its right click menu: copy its coordinates (as the base gives
        //them, and in each datum), save it as a survey point, go to it
        tab.act({"basemenu copy"});
        QMenu *menu=open_menu("RTK base TEST00NZL0");
        CHECK(menu);
        if(menu)
        {
            QAction *save=nullptr,*go=nullptr;
            QMenu *copy=nullptr;
            for(QAction *a:menu->actions())
            {
                if(a->text().startsWith("Save as survey point"))save=a;
                if(a->text().startsWith("Go to it"))go=a;
                if(a->menu()&&(a->text()=="Copy coordinates in"))copy=a->menu();
            }
            CHECK(save&&go&&copy);
            if(save)CHECK(save->isEnabled()&&(save->text()=="Save as survey point (base TEST00NZL0, kind RTK base)"));
            if(!shots.isEmpty())shot(tab,shots+"/base_menu.png",{menu,copy});
            if(copy)
            {
                CHECK(copy->actions().first()->text()=="As the base gives it (NZGD2000)");
                copy->actions().first()->trigger();
                const QString c=QGuiApplication::clipboard()->text();
                CHECK(c=="RTK base TEST00NZL0: -41.290000000, 174.780000000, 30.000 m (NZGD2000, as the base gives it)");
                std::printf("copied: %s\n",qPrintable(c));
                //(in the default, NZGD2000: as it is)
                for(QAction *a:copy->actions())if(a->text()=="NZGD2000")
                {
                    a->trigger();
                    CHECK(QGuiApplication::clipboard()->text()=="RTK base TEST00NZL0: -41.290000000, 174.780000000, 30.000 m (NZGD2000)");
                }
            }
            if(save)save->trigger();
            menu->close();
        }
        CHECK(points.list().size()==1);
        if(points.list().size()==1)
        {
            const SurveyPoint p=points.list().at(0);
            CHECK(p.rtk_base()&&(p.mode==10)&&(point_kind(p)=="RTK base")&&!p.by_hand());
            CHECK((p.name=="base TEST00NZL0")&&(p.base=="TEST00NZL0")&&(p.datum=="NZGD2000")&&p.epoch.isEmpty());
            CHECK((p.lat==blat)&&(p.lon==blon)&&(p.h==bh));
            CHECK(p.raw.value("rtk_base").toObject().value("antenna").toString()=="TRM57971.00 NONE");
            CHECK(p.raw.value("rtk_base").toObject().value("id").toInt()==7);
            CHECK(p.datum_epoch_text()=="NZGD2000");
            CHECK(positions_text(p)=="the base's");
            const QString ph=point_html(p);
            CHECK(ph.contains("as the base gives it: -41.290000000, 174.780000000 (NZGD2000)")&&ph.contains("antenna: TRM57971.00 NONE"));
            //(kept through points.json: standalone to older builds, its kind beside)
            const QJsonObject j=p.to_json();
            CHECK((j.value("mode").toString()=="standalone")&&(j.value("kind").toString()=="base"));
            const SurveyPoint back=SurveyPoint::from_json(j);
            CHECK(back.rtk_base()&&(back.datum=="NZGD2000")&&(back.lat==blat)&&(back.h==bh)&&(back.base=="TEST00NZL0"));
            CHECK(back.raw.value("rtk_base").toObject().value("name").toString()=="TEST00NZL0");
            SurveyPoints again(nullptr,dir+"/base_points/points.json");
            CHECK((again.list().size()==1)&&again.list().value(0).rtk_base());
            CHECK((Position::kind(10)=="RTK base")&&(Position::mode_name(10)=="base"));
        }
        //(again: it's in the points already, Go to it goes to that one)
        tab.act({"basemenu"});
        menu=open_menu("RTK base TEST00NZL0");
        CHECK(menu);
        if(menu)
        {
            for(QAction *a:menu->actions())
            {
                if(a->text().startsWith("In your points as"))CHECK(!a->isEnabled()&&(a->text()=="In your points as base TEST00NZL0"));
                if(a->text().startsWith("Save as survey point"))CHECK(false);
                if(a->text().startsWith("Go to it"))
                {
                    CHECK(a->text()=="Go to it (the Navigate tab)");
                    a->trigger();
                }
            }
            menu->close();
        }
        CHECK((went==0)&&(points.list().size()==1));
        //(the saved point and the base: the tape from one to the other, 0 m)
        tab.act({QString("at %1,%2 19").arg(blat+0.0001,0,'f',6).arg(blon+0.0001,0,'f',6)});
        v->click_through({"base TEST00NZL0","base"});
        CHECK(v->tape_size()==2);
        if(v->tape_size()==2)
        {
            CHECK((v->tape_name(0)=="base TEST00NZL0")&&(v->tape_name(1)=="base TEST00NZL0"));
            CHECK((v->tape_ll(0)==v->tape_ll(1)));
        }
        v->set_measuring(false);

        //a base in ITRF2020: its date the day's noon, kept when saved; with
        //no deformation model here, drawn as measured, and said. (The rover
        //a little elsewhere, as a fix a second later is: the map takes a
        //fix it already has once)
        tab.update_from(base_snapshot("ITRF2020",blat,blon,bh,rlat+1e-6,rlon,rh));
        {
            const MapView::Base &bi=v->base();
            CHECK((bi.datum=="ITRF2020")&&!bi.pl.in_datum&&(bi.pl.note=="no deformation model")&&(bi.mjd==today));
            const QString hi=v->base_html();
            CHECK(hi.contains("as the base gives it: -41.290000000, 174.780000000, 30.000 m (ITRF2020 at "+MapDatum::mjd_text(today,false)+")"));
            CHECK(hi.contains("as measured: no deformation model"));
            //(the rover's in ITRF2020 too, as the base's: the same datum)
            CHECK(!hi.contains("aren't both in"));
            tab.act({"basemenu"});
            menu=open_menu("RTK base TEST00NZL0");
            CHECK(menu);
            if(menu)
            {
                for(QAction *a:menu->actions())if(a->text().startsWith("Save as survey point"))a->trigger();
                menu->close();
            }
            CHECK(points.list().size()==2);
            if(points.list().size()==2)
            {
                const SurveyPoint p=points.list().at(1);
                CHECK(p.rtk_base()&&(p.datum=="ITRF2020")&&(p.name=="base TEST00NZL0 (2)"));
                CHECK((std::fabs(MapDatum::mjd_of(p.epoch)-today)<1e-6)&&p.epoch.endsWith("T12:00:00Z"));
                std::printf("saved in ITRF2020: %s, epoch %s\n",qPrintable(p.datum_epoch_text(true)),qPrintable(p.epoch));
            }
        }
        //a base whose datum isn't known: as measured, said; RTK's positions
        //of it in the same datum, so its distance from the fix is good
        tab.update_from(base_snapshot("",blat,blon,bh,rlat+2e-6,rlon,rh));
        {
            double su=0,azu=0;
            geodesy::inverse(rlat+2e-6,rlon,blat,blon,su,azu);
            const MapView::Base &bu=v->base();
            CHECK(bu.datum.isEmpty()&&!bu.pl.in_datum&&(bu.pl.note=="its datum isn't known")&&(bu.pl.base=="TEST00NZL0"));
            const QString hu=v->base_html();
            CHECK(hu.contains("(its datum not known: the receiver isn't told it)"));
            CHECK(hu.contains("shown: -41.290000000, 174.780000000, 30.000 m (base TEST00NZL0's datum, as measured: its datum isn't known)"));
            CHECK(!hu.contains("(the default)")&&!hu.contains("aren't both in"));
            CHECK(hu.contains(QString("%1 m from the latest fix (RTK fixed)").arg(su,0,'f',3)));
            QToolTip::hideText();
            tab.act({QString("at %1,%2 19").arg(blat+0.0001,0,'f',6).arg(blon+0.0001,0,'f',6),"baseclick"});
            CHECK(QToolTip::text()==hu);
            if(!shots.isEmpty())shot(tab,shots+"/base_popup_datum_not_known.png",{tooltip_window()});
            QToolTip::hideText();
        }
        //(no base: no marker, nothing to snap to)
        Snapshot none=base_snapshot("NZGD2000",blat,blon,bh,rlat,rlon,rh);
        none.rtk=RtkInfo();
        tab.update_from(none);
        CHECK(!v->base().have&&v->base_html().isEmpty());
        v->click_through({"base"});
        CHECK(v->tape_size()==0);
        v->set_measuring(false);
    }
    QToolTip::hideText();
    //(the settings as they were)
    auto put_back=[&st](const char *k,const QVariant &v){if(v.isValid())st.setValue(k,v);else st.remove(k);};
    put_back("ppp/cache_dir",was_cache);
    put_back("map/source",was_source);
    put_back("map/marks",was_marks);
    md->set_display(MapDatum::ShowNzgd2000,today);
}

//(with LINZ's own rows, never in the repository: GNSS_MARKS_CSV, the
//marks layer's CSV (the LDS's sample rows as its WFS gives them, say), and
//GNSS_MARKS_VERTICAL_CSV the heights layer's: every row read, the heights
//joined)
static void test_linz_rows(const QString &marks_csv,const QString &vertical_csv)
{
    QFile f(marks_csv);
    CHECK(f.open(QIODevice::ReadOnly));
    QVector<GeodeticMark> m;
    QString err;
    int skipped=-1;
    CHECK(marks::parse_csv(f.readAll(),m,err,&skipped));
    CHECK(skipped==0);
    int n_h=0,n_bad=0,n_beacon=0;
    for(const GeodeticMark &x:m)
    {
        CHECK(!marks::normal_code(x.code).isEmpty());
        CHECK((x.lat<-28)&&(x.lat>-53)&&(std::fabs(x.lon)<=180));
        n_h+=std::isfinite(x.h);
        n_bad+=x.bad();
        n_beacon+=x.beaconed();
    }
    int joined=0,rows=0;
    if(!vertical_csv.isEmpty())
    {
        QFile v(vertical_csv);
        CHECK(v.open(QIODevice::ReadOnly));
        QHash<QString,marks::Height> h;
        CHECK(marks::parse_vertical_csv(v.readAll(),h,err,&rows));
        joined=marks::join_heights(m,h);
        std::printf("LINZ's vertical rows: %d, %d NZVD2016 heights\n",rows,(int)h.size());
    }
    std::printf("LINZ's rows: %d marks, %d skipped, %d with an ellipsoidal height, %d in bad condition, %d beaconed, %d heights joined\n",
                (int)m.size(),skipped,n_h,n_bad,n_beacon,joined);
}

int main(int argc,char *argv[])
{
    //(the GUI's folders and settings in a folder of the test's own, never
    //the user's)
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
    QCoreApplication::setApplicationName("gnss_gui_marks_tests");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,dir.path());
#ifdef Q_OS_WIN
    //(Windows: HOME doesn't move Documents, where the products' cache is by
    //default: the user's own. The test's folder's instead, as elsewhere)
    QSettings().setValue("ppp/cache_dir",QDir(dir.path()).filePath("Documents/gnss_products"));
#endif
    test_csv();
    test_record();
    test_helpers();
    test_download(dir.path());
    test_wfs_pages(dir.path());
    test_map(dir.path());
    test_country(dir.path());
    test_base(dir.path());
    const QString linz=qEnvironmentVariable("GNSS_MARKS_CSV");
    if(!linz.isEmpty())test_linz_rows(linz,qEnvironmentVariable("GNSS_MARKS_VERTICAL_CSV"));
    else std::printf("LINZ's rows not given (GNSS_MARKS_CSV, GNSS_MARKS_VERTICAL_CSV): skipped\n");
    if(failures)
    {
        std::fprintf(stderr,"gnss_gui_marks_tests: %d check(s) FAILED\n",failures);
        return 1;
    }
    std::printf("gnss_gui_marks_tests: all passed\n");
    return 0;
}
