//gnss_gui_tiles_tests: the map's backgrounds (tilesources.h), offscreen.
//
//Nothing is fetched from the internet: a server the test runs on this
//machine stands in for the tile servers, its sources in a products cache's
//sources.conf of the test's own. Checked:
//  - the four layers in the list's order (map/source's numbers as before),
//    which need LINZ Basemaps' key, how far each zooms;
//  - each layer's templates: the built-in list's (OpenStreetMap, Esri's
//    row-first imagery, LINZ Basemaps' aerial JPEG and topo-raster PNG in
//    WebMercatorQuad), a cache's sources.conf's first, the credit pages;
//  - the tiles' URLs; the key in LINZ's X-LINZ-Api-Key header for LINZ's
//    layers alone, never in a URL; a template's {key} percent-encoded;
//  - the key's kinds (a standard key's age from its ULID, a developer key,
//    an LDS key spotted) and what Settings says of it, never the key;
//  - the disk cache filing a {key} template's tiles without the key, and
//    finding them again;
//  - the map: without a key the note says what's needed and nothing's asked;
//    with it, LINZ's tiles asked with the header and drawn; refused (400),
//    the note says so with LINZ's words and nothing's asked again; too many
//    (429), a wait; OpenStreetMap's tiles asked without the key; the
//    background kept as chosen; the attribution a link to the credit page;
//    the key in no message, note, file of the tile cache or request path;
//  - a public example of LINZ's in Wellington, as a mark, placed in NZGD2000 where the
//    WebMercatorQuad tiling puts it, and the map asks for that tile;
//  - Settings, Map: the key field, its status as typed, the sources shown,
//    the key kept protected (the tests' stand-in for DPAPI) or plain in the
//    owner's 0600 file.

#include "mapdatum.h"
#include "maptab.h"
#include "pppjob.h"
#include "receiversettings.h"
#include "settingsdialog.h"
#include "tilesources.h"
#include "track.h"

#include <QApplication>
#include <QBuffer>
#include <QComboBox>
#include <QDesktopServices>
#include <QDialogButtonBox>
#include <QDir>
#include <QDirIterator>
#include <QElapsedTimer>
#include <QFile>
#include <QImage>
#include <QLabel>
#include <QLineEdit>
#include <QMouseEvent>
#include <QNetworkCacheMetaData>
#include <QPushButton>
#include <QSettings>
#include <QStandardPaths>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTemporaryDir>
#include <QThread>
#include <QTimeZone>
#include <QUrl>
#include <QUrlQuery>

#include <cmath>
#include <cstdio>
#include <functional>

static int failures=0;

#define CHECK(c) do{\
    if(!(c)){std::fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#c);++failures;}\
}while(0)

//(a public example of LINZ's in Wellington (NZGD2000))
static const double LAT=-41.284944213,LON=174.774752252;

//(a ULID at a time: its first ten characters the milliseconds, in
//Crockford's base 32; the rest made up)
static QString ulid_at(qint64 ms,const QString &rest="7G4K2M9QXT3VW8YZ")
{
    static const char *a="0123456789ABCDEFGHJKMNPQRSTVWXYZ";
    QString t(10,QChar('0'));
    for(int i=9;i>=0;i--)
    {
        t[i]=QChar(a[ms%32]);
        ms/=32;
    }
    return t+rest.left(16);
}

static const QDateTime NOW=QDateTime(QDate(2026,12,9),QTime(10,0),QTimeZone::utc());
//(standard keys made 12 and 120 days before NOW; a developer one; an LDS
//key's shape; made up)
static const QString KEY="c"+ulid_at(NOW.addDays(-12).toMSecsSinceEpoch()).toLower();
static const QString OLD_KEY="c"+ulid_at(NOW.addDays(-120).toMSecsSinceEpoch()).toLower();
static const QString DEV_KEY="d"+ulid_at(NOW.addDays(-400).toMSecsSinceEpoch(),"ABCDEFGHJKMNPQRS").toLower();
static const QString LDS_KEY="0f1e2d3c4b5a69788796a5b4c3d2e1f0";
//(keys the stand-in server refuses, and one it says has asked too much)
static const QString BAD_KEY="c"+ulid_at(NOW.addDays(-200).toMSecsSinceEpoch(),"BADBADBADBADBADB").toLower();
static const QString BUSY_KEY="c"+ulid_at(NOW.addDays(-3).toMSecsSinceEpoch(),"MANYMANYMANYMANY").toLower();

static QStringList messages;
static void catch_messages(QtMsgType,const QMessageLogContext &,const QString &m)
{
    messages<<m;
}

static void write_file(const QString &path,const QByteArray &text)
{
    QDir().mkpath(QFileInfo(path).absolutePath());
    QFile f(path);
    if(f.open(QIODevice::WriteOnly))f.write(text);
}

static void wait_until(const std::function<bool()> &done,int ms)
{
    QElapsedTimer t;
    t.start();
    while(!done()&&(t.elapsed()<ms))
    {
        QCoreApplication::processEvents(QEventLoop::AllEvents,20);
        QThread::msleep(5);
    }
}

static void pump_events(int ms)
{
    wait_until([]{return false;},ms);
}

//(any file under DIR holding TEXT)
static bool any_file_has(const QString &dir,const QByteArray &text)
{
    QDirIterator it(dir,QDir::Files|QDir::Hidden,QDirIterator::Subdirectories);
    while(it.hasNext())
    {
        QFile f(it.next());
        if(f.open(QIODevice::ReadOnly)&&f.readAll().contains(text))return true;
    }
    return false;
}

static int files_in(const QString &dir)
{
    int n=0;
    QDirIterator it(dir,QDir::Files,QDirIterator::Subdirectories);
    while(it.hasNext())
    {
        it.next();
        n++;
    }
    return n;
}

//the tile servers' stand-in: a red PNG for each tile, a week's caching as
//LINZ's says; 400 for BAD_KEY (as LINZ for an expired key), 429 for
//BUSY_KEY. Each request's path and its X-LINZ-Api-Key header kept
struct Asked
{
    QString path;
    QString key;   //(the header's)
};
class FakeTiles:public QObject
{
public:
    QTcpServer server;
    QVector<Asked> asked;
    QByteArray png;
    FakeTiles()
    {
        QImage im(256,256,QImage::Format_RGB32);
        im.fill(QColor(200,30,30));
        QBuffer b(&png);
        b.open(QIODevice::WriteOnly);
        im.save(&b,"PNG");
        server.listen(QHostAddress::LocalHost,0);
        connect(&server,&QTcpServer::newConnection,this,[this]
        {
            while(QTcpSocket *s=server.nextPendingConnection())
            {
                connect(s,&QTcpSocket::disconnected,s,&QObject::deleteLater);
                connect(s,&QTcpSocket::readyRead,s,[this,s]
                {
                    const QByteArray req=s->peek(65536);
                    if(!req.contains("\r\n\r\n"))return;
                    s->readAll();
                    const QList<QByteArray> lines=req.left(req.indexOf("\r\n\r\n")).split('\n');
                    Asked a;
                    a.path=QString::fromLatin1(lines.value(0).split(' ').value(1));
                    for(int i=1;i<lines.size();i++)
                    {
                        const QByteArray l=lines[i].trimmed();
                        const int c=l.indexOf(':');
                        if((c>0)&&(l.left(c).trimmed().toLower()=="x-linz-api-key"))a.key=QString::fromLatin1(l.mid(c+1).trimmed());
                    }
                    asked<<a;
                    const QString key=a.key.isEmpty()?QUrl(a.path).query().section("api=",1).section('&',0,0):a.key;
                    QByteArray head,body;
                    if(key==BAD_KEY)
                    {
                        body="API Key Invalid: expired";
                        head="HTTP/1.1 400 Bad Request\r\nContent-Type: text/plain\r\n";
                    }
                    else if(key==BUSY_KEY)
                    {
                        body="Too many requests";
                        head="HTTP/1.1 429 Too Many Requests\r\nContent-Type: text/plain\r\n";
                    }
                    else
                    {
                        body=png;
                        head="HTTP/1.1 200 OK\r\nContent-Type: image/png\r\nCache-Control: public, max-age=604800\r\n";
                    }
                    s->write(head+"Content-Length: "+QByteArray::number(body.size())+"\r\nConnection: close\r\n\r\n"+body);
                    s->disconnectFromHost();
                });
            }
        });
    }
    QString base() const {return QString("http://127.0.0.1:%1").arg(server.serverPort());}
    int count(const QString &prefix) const
    {
        int n=0;
        for(const Asked &a:asked)n+=a.path.startsWith(prefix);
        return n;
    }
};

//(a click's URL caught instead of a browser opened)
class Opener:public QObject
{
    Q_OBJECT
public:
    QList<QUrl> urls;
public slots:
    void open(const QUrl &u) {urls<<u;}
};

//(red tiles drawn: the share of the map's pixels that are the stand-in's red)
static double red_share(QWidget *w)
{
    const QImage im=w->grab().toImage().convertToFormat(QImage::Format_RGB32);
    if(im.isNull())return 0;
    qint64 n=0,red=0;
    for(int y=0;y<im.height();y+=4)
        for(int x=0;x<im.width();x+=4)
        {
            const QColor c(im.pixel(x,y));
            n++;
            red+=(c.red()>180)&&(c.green()<60)&&(c.blue()<60);
        }
    return n?(double)red/n:0;
}

static void click(QWidget *w,QPointF at)
{
    QMouseEvent press(QEvent::MouseButtonPress,at,w->mapToGlobal(at),Qt::LeftButton,Qt::LeftButton,Qt::NoModifier);
    QCoreApplication::sendEvent(w,&press);
    QMouseEvent release(QEvent::MouseButtonRelease,at,w->mapToGlobal(at),Qt::LeftButton,Qt::NoButton,Qt::NoModifier);
    QCoreApplication::sendEvent(w,&release);
}

static void set_key(MapTab &tab,const QString &key)
{
    MapSettings m=MapSettings::load();
    m.basemaps_key=key;
    m.save();
    tab.reload_settings();
}

//---------------------------------------------------------------- the rules

static void test_layers()
{
    const QVector<tiles::Layer> &l=tiles::layers();
    CHECK(l.size()==4);
    if(l.size()!=4)return;
    CHECK((l[0].id=="streets")&&(l[1].id=="satellite")&&(l[2].id=="linz-aerial")&&(l[3].id=="linz-topo"));
    CHECK((tiles::index_of("linz-topo")==MapView::LinzTopo)&&(tiles::index_of("streets")==MapView::Streets)&&(tiles::index_of("x")<0));
    CHECK(!l[0].needs_key&&!l[1].needs_key&&l[2].needs_key&&l[3].needs_key);
    CHECK((l[0].max_zoom==19)&&(l[1].max_zoom==19)&&(l[2].max_zoom==22)&&(l[3].max_zoom>=16));
    CHECK(l[2].attribution.contains("LINZ CC BY 4.0")&&l[3].attribution.contains("LINZ CC BY 4.0"));
    CHECK(l[2].about.contains("NZGD2000")&&l[3].about.contains("NZGD2000"));
    CHECK(tiles::layer(99).id=="streets");
}

static void test_templates(const QString &dir)
{
    //(no cache, or one without sources.conf: the built-in list's)
    const QString empty=dir+"/no_cache";
    for(const QString &c:{QString(),empty})
    {
        const QString s=tiles::templates(c,"streets").value(0),e=tiles::templates(c,"satellite").value(0);
        const QString a=tiles::templates(c,"linz-aerial").value(0),t=tiles::templates(c,"linz-topo").value(0);
        CHECK(s.startsWith("https://tile.openstreetmap.org/")&&s.endsWith("/{z}/{x}/{y}.png"));
        CHECK(e.contains("World_Imagery")&&e.endsWith("/tile/{z}/{y}/{x}"));
        CHECK((a=="https://basemaps.linz.govt.nz/v1/tiles/aerial/WebMercatorQuad/{z}/{x}/{y}.jpeg"));
        CHECK((t=="https://basemaps.linz.govt.nz/v1/tiles/topo-raster/WebMercatorQuad/{z}/{x}/{y}.png"));
        CHECK(!tiles::takes_key(a)&&!tiles::takes_key(t));
        CHECK(tiles::credit_page(c,"linz-aerial").startsWith("https://www.linz.govt.nz/"));
        CHECK(tiles::credit_page(c,"streets").contains("openstreetmap.org/copyright"));
        CHECK(tiles::credit_page(c,"satellite").isEmpty());
    }
    //(a cache's sources.conf: its rules first, in order; a layer it hasn't
    //the built-in one)
    const QString cache=dir+"/own_cache";
    write_file(pppjob::sources_file(cache),"SP3 any https://example.invalid/{file}\n"
                                           "TILES linz-aerial https://mirror.invalid/a/{z}/{x}/{y}.png\n"
                                           "TILES linz-aerial /local/tiles/{z}/{x}/{y}.jpeg\n");
    const QStringList a=tiles::templates(cache,"linz-aerial");
    CHECK((a.size()==2)&&(a.value(0)=="https://mirror.invalid/a/{z}/{x}/{y}.png")&&(a.value(1)=="/local/tiles/{z}/{x}/{y}.jpeg"));
    CHECK(tiles::templates(cache,"streets").value(0).startsWith("https://tile.openstreetmap.org/"));
}

static void test_urls()
{
    const QString ua="jgnss/1.0 (test)";
    const tiles::Layer &osm=tiles::layer(MapView::Streets),&esri=tiles::layer(MapView::Satellite);
    const tiles::Layer &aerial=tiles::layer(MapView::LinzAerial),&topo=tiles::layer(MapView::LinzTopo);
    const QString c;
    //(each template's order: z, x, y; Esri's row first)
    CHECK(tiles::tile_url(tiles::templates(c,"streets").value(0),3,7,5)=="https://tile.openstreetmap.org/3/7/5.png");
    CHECK(tiles::tile_url(tiles::templates(c,"satellite").value(0),3,7,5).endsWith("/World_Imagery/MapServer/tile/3/5/7"));
    CHECK(tiles::tile_url(tiles::templates(c,"linz-aerial").value(0),19,516640,328201)==
          "https://basemaps.linz.govt.nz/v1/tiles/aerial/WebMercatorQuad/19/516640/328201.jpeg");
    CHECK(tiles::tile_url(tiles::templates(c,"linz-topo").value(0),12,4036,2564)==
          "https://basemaps.linz.govt.nz/v1/tiles/topo-raster/WebMercatorQuad/12/4036/2564.png");
    //(LINZ's: the key in the header, not the URL; the others: no key at all)
    const QNetworkRequest ra=tiles::tile_request(tiles::templates(c,"linz-aerial").value(0),19,1,2,aerial,KEY,ua);
    CHECK(ra.rawHeader(tiles::key_header())==KEY.toUtf8());
    CHECK(!ra.url().toString().contains(KEY)&&!ra.url().toString().contains("api="));
    CHECK(ra.header(QNetworkRequest::UserAgentHeader).toString()==ua);
    const QNetworkRequest rt=tiles::tile_request(tiles::templates(c,"linz-topo").value(0),12,1,2,topo,"  "+KEY+" ",ua);
    CHECK(rt.rawHeader(tiles::key_header())==KEY.toUtf8());
    for(const tiles::Layer *l:{&osm,&esri})
    {
        const QNetworkRequest r=tiles::tile_request(tiles::templates(c,l->id).value(0),3,1,2,*l,KEY,ua);
        CHECK(!r.hasRawHeader(tiles::key_header())&&!r.url().toString().contains(KEY));
    }
    //(no key: no header)
    CHECK(!tiles::tile_request(tiles::templates(c,"linz-aerial").value(0),3,1,2,aerial,"",ua).hasRawHeader(tiles::key_header()));
    //(a template that takes it: in the URL, percent-encoded, and no header)
    const QString odd="c01 k&y=/?";
    const QNetworkRequest rk=tiles::tile_request("https://example.invalid/{z}/{x}/{y}.png?api={key}",3,1,2,aerial,odd,ua);
    CHECK(rk.url().path()=="/3/1/2.png");
    CHECK(QUrlQuery(rk.url()).queryItemValue("api",QUrl::FullyDecoded)==odd);
    CHECK(!rk.hasRawHeader(tiles::key_header()));
    //(scrubbed: the key, as typed and percent-encoded, and any api=)
    const QString t=tiles::scrub("GET /x?api="+KEY+"&b=1 and "+QString::fromLatin1(QUrl::toPercentEncoding(odd))+" and api=zzz",KEY);
    CHECK(!t.contains(KEY)&&t.contains("api={key}&b=1")&&!t.contains("zzz"));
    CHECK(!tiles::scrub("odd "+QString::fromLatin1(QUrl::toPercentEncoding(odd)),odd).contains("c01%20"));
}

static void test_keys()
{
    using tiles::KeyKind;
    CHECK(tiles::key_kind("")==KeyKind::None);
    CHECK(tiles::key_kind("   ")==KeyKind::None);
    CHECK(tiles::key_kind(KEY)==KeyKind::Standard);
    CHECK(tiles::key_kind(KEY.toUpper().replace(0,1,"c"))==KeyKind::Standard);
    CHECK(tiles::key_kind(" "+KEY+"\n")==KeyKind::Standard);
    CHECK(tiles::key_kind(DEV_KEY)==KeyKind::Developer);
    CHECK(tiles::key_kind(LDS_KEY)==KeyKind::LdsLike);
    CHECK(tiles::key_kind("c0123")==KeyKind::Malformed);
    //(one with a letter Crockford's base 32 hasn't: U)
    CHECK(tiles::key_kind(KEY.left(26)+"u")==KeyKind::Malformed);
    CHECK(tiles::key_kind("x"+KEY.mid(1))==KeyKind::Malformed);
    //(the age from the ULID's time)
    CHECK(std::fabs(tiles::key_age_days(KEY,NOW)-12.0)<1e-6);
    CHECK(std::fabs(tiles::key_age_days(OLD_KEY,NOW)-120.0)<1e-6);
    CHECK(std::isnan(tiles::key_age_days(LDS_KEY,NOW)));
    const QString s=tiles::key_status(KEY,NOW),so=tiles::key_status(OLD_KEY,NOW),sd=tiles::key_status(DEV_KEY,NOW);
    const QString sl=tiles::key_status(LDS_KEY,NOW),sn=tiles::key_status("",NOW),sm=tiles::key_status("hello",NOW);
    std::printf("key status: %s | %s | %s | %s\n",qPrintable(s),qPrintable(so),qPrintable(sd),qPrintable(sl));
    CHECK(s.contains("standard key, made 12 days ago")&&s.contains("90 days")&&s.contains("in 78"));
    CHECK(so.contains("made 120 days ago")&&so.contains("may be refused"));
    CHECK(sd.contains("developer key")&&sd.contains("doesn't expire"));
    CHECK(sl.contains("LINZ Data Service key"));
    CHECK(sn.startsWith("none"));
    CHECK(sm.contains("not the shape"));
    for(const QString &x:{s,so,sd,sl})CHECK(!x.contains(KEY)&&!x.contains(OLD_KEY)&&!x.contains(DEV_KEY)&&!x.contains(LDS_KEY));
    //(how to get one: no account, the page, Menu, api=; from the host the templates name)
    const QString h=tiles::how_to_get_key("basemaps.linz.govt.nz");
    CHECK(h.contains("no account")&&h.contains("basemaps.linz.govt.nz")&&h.contains("Menu")&&h.contains("api=")&&h.contains("90"));
    const QString n=tiles::no_key_note(tiles::layer(MapView::LinzAerial),"basemaps.linz.govt.nz");
    CHECK(n.startsWith("LINZ aerial (Basemaps) needs a LINZ Basemaps API key: Settings, Map."));
}

static void test_disk_cache(const QString &dir)
{
    //(a {key} template's tile, filed as LINZ's documented URL has it: the
    //key out of the cache's files, found again by the URL with it; another
    //key finds the same tile)
    const QString cd=dir+"/disk_cache";
    tiles::DiskCache c;
    c.setCacheDirectory(cd);
    c.set_key(KEY);
    const QUrl u(tiles::tile_url("https://example.invalid/t/{z}/{x}/{y}.png?api={key}",5,6,7,KEY));
    CHECK(u.toString().contains(KEY));
    CHECK(!tiles::DiskCache::keyless(u,KEY).toString().contains(KEY));
    CHECK(tiles::DiskCache::keyless(u,"")==u);
    QNetworkCacheMetaData m;
    m.setUrl(u);
    m.setSaveToDisk(true);
    m.setExpirationDate(QDateTime::currentDateTimeUtc().addDays(7));
    m.setRawHeaders({{"Content-Type","image/png"}});
    QIODevice *d=c.prepare(m);
    CHECK(d);
    if(!d)return;
    d->write("tile bytes");
    c.insert(d);
    CHECK(files_in(cd)>=1);
    CHECK(!any_file_has(cd,KEY.toUtf8()));
    const QNetworkCacheMetaData back=c.metaData(u);
    CHECK(back.isValid()&&(back.url()==u));
    QIODevice *rd=c.data(u);
    CHECK(rd&&(rd->readAll()=="tile bytes"));
    delete rd;
    //(its metadata updated (a 304's): still filed without the key)
    QNetworkCacheMetaData up=back;
    up.setExpirationDate(QDateTime::currentDateTimeUtc().addDays(8));
    c.updateMetaData(up);
    CHECK(!any_file_has(cd,KEY.toUtf8())&&c.metaData(u).isValid());
    //(a new key: the same tile)
    tiles::DiskCache c2;
    c2.setCacheDirectory(cd);
    c2.set_key(DEV_KEY);
    CHECK(c2.metaData(QUrl(tiles::tile_url("https://example.invalid/t/{z}/{x}/{y}.png?api={key}",5,6,7,DEV_KEY))).isValid());
    CHECK(c.remove(u)&&!c.metaData(u).isValid());
}

//------------------------------------------------------------------ the map

static bool any_asked(const FakeTiles &f,const QString &path)
{
    for(const Asked &a:f.asked)
        if(a.path==path)return true;
    return false;
}

//(the requests stop coming: every tile on the screen there)
static void wait_settled(const FakeTiles &f,int ms)
{
    QElapsedTimer t;
    t.start();
    int n=-1;
    while(t.elapsed()<ms)
    {
        n=f.asked.size();
        pump_events(800);
        if(f.asked.size()==n)return;
    }
}

static void test_map(const QString &dir)
{
    FakeTiles fake;
    CHECK(fake.server.isListening());
    const QString b=fake.base();
    const QString cache=dir+"/products";
    write_file(pppjob::sources_file(cache),("SP3 any https://example.invalid/{file}\n"
                                            "TILES streets "+b+"/osm/{z}/{x}/{y}.png\n"
                                            "TILES streets-credit "+b+"/credit/osm\n"
                                            "TILES satellite "+b+"/esri/{z}/{y}/{x}\n"
                                            "TILES linz-aerial "+b+"/aerial/{z}/{x}/{y}.jpeg\n"
                                            "TILES linz-aerial-credit "+b+"/credit/linz\n"
                                            "TILES linz-topo "+b+"/topo/{z}/{x}/{y}.png?api={key}\n"
                                            "TILES linz-topo-credit "+b+"/credit/linz\n").toUtf8());
    {
        QSettings st;
        st.setValue("ppp/cache_dir",cache);
        st.setValue("map/source",(int)MapView::LinzAerial);
        st.setValue("map/cx",Track::world_x(LON));
        st.setValue("map/cy",Track::world_y(LAT));
        st.setValue("map/zoom",16);
    }
    {
        MapSettings m=MapSettings::load();
        m.basemaps_key.clear();
        m.save();
    }
    const QString tiles_dir=QStandardPaths::writableLocation(QStandardPaths::CacheLocation)+"/tiles";
    QStringList notes;
    {
        MapTab tab;
        QObject::connect(&tab,&MapTab::note,[&notes](const QString &t){notes<<t;});
        tab.resize(1000,700);
        tab.show();
        MapView *v=tab.map_view();
        QComboBox *combo=tab.findChild<QComboBox *>("map_source");
        CHECK(combo&&(combo->count()==4)&&(combo->currentIndex()==MapView::LinzAerial));
        if(!combo)return;
        CHECK(combo->itemText(2)=="LINZ aerial (Basemaps)"&&combo->itemText(3)=="LINZ Topo (Basemaps)");
        CHECK(combo->itemData(2,Qt::ToolTipRole).toString().contains("NZGD2000"));
        CHECK(v->current_source()==MapView::LinzAerial);
        CHECK(v->tile_max_zoom()==22);
        CHECK(v->tile_templates().value(0)==b+"/aerial/{z}/{x}/{y}.jpeg");
        //no key: the note says what's needed and how to get it, and LINZ
        //isn't asked
        pump_events(1500);
        const QString nk=v->tile_note();
        std::printf("no key: %s\n",qPrintable(nk));
        CHECK(nk.startsWith("LINZ aerial (Basemaps) needs a LINZ Basemaps API key: Settings, Map."));
        CHECK(nk.contains("open 127.0.0.1 in a web browser")&&nk.contains("api=")&&nk.contains("no account"));
        CHECK(fake.asked.isEmpty());
        CHECK(red_share(v)<0.01);
        //the key, as Settings saves it: LINZ's tiles asked with it in the
        //header, never the URL; drawn
        set_key(tab,KEY);
        wait_until([&]{return (fake.count("/aerial/16/")>=6)&&(red_share(v)>0.8);},10000);
        wait_settled(fake,5000);
        std::printf("aerial: %d tiles asked, %.0f%% of the map drawn from them\n",fake.count("/aerial/"),100*red_share(v));
        CHECK(v->tile_note().isEmpty());
        CHECK(fake.count("/aerial/16/")>=6);
        CHECK(red_share(v)>0.8);
        for(const Asked &a:fake.asked)
            CHECK((a.key==KEY)&&!a.path.contains(KEY)&&a.path.startsWith("/aerial/16/")&&a.path.endsWith(".jpeg"));
        //(kept on disk, the key in no file there)
        CHECK(files_in(tiles_dir)>0);
        CHECK(!any_file_has(tiles_dir,KEY.toUtf8()));
        //the attribution: LINZ's credit, a link to its attribution page
        CHECK(v->attribution().contains("LINZ CC BY 4.0"));
        CHECK(v->credit_page()==b+"/credit/linz");
        {
            Opener op;
            QDesktopServices::setUrlHandler("http",&op,"open");
            const QRectF ar=v->attribution_rect();
            CHECK(!ar.isEmpty()&&v->rect().contains(ar.center().toPoint()));
            click(v,ar.center());
            CHECK((op.urls.size()==1)&&(op.urls.value(0)==QUrl(b+"/credit/linz")));
            QDesktopServices::unsetUrlHandler("http");
        }
        //a mark there (NZGD2000) placed in the
        //default datum as it is, at the Web Mercator pixel the
        //WebMercatorQuad tiling (LINZ's NZGD2000 imagery) has it; the map
        //asks for that tile
        {
            MapDatum md;
            const MapDatum::Placed pl=md.place(MapDatum::Nzgd2000,LAT,LON,48.5,61383.0,MapDatum::ShowNzgd2000);
            CHECK(pl.in_datum&&!pl.moved&&(pl.lat==LAT)&&(pl.lon==LON));
            const int z=22;
            const double n=std::ldexp(1.0,z);
            const double px=(LON+180.0)/360.0*n*256.0;
            const double py=(1.0-std::asinh(std::tan(LAT*M_PI/180.0))/M_PI)/2.0*n*256.0;
            const int tx=(int)std::floor(px/256.0),ty=(int)std::floor(py/256.0);
            CHECK((std::fabs(Track::world_x(pl.lon)*n-px)<1e-3)&&(std::fabs(Track::world_y(pl.lat)*n-py)<1e-3));
            v->centre_on(pl.lat,pl.lon,z);
            const QString want=QString("/aerial/22/%1/%2.jpeg").arg(tx).arg(ty);
            wait_until([&]{return any_asked(fake,want);},8000);
            std::printf("Wellington: tile %s, its pixel %.2f, %.2f there\n",qPrintable(want),px-tx*256.0,py-ty*256.0);
            CHECK(any_asked(fake,want));
            wait_settled(fake,5000);
        }
        //refused (400, as LINZ for an expired key): LINZ's words in the
        //note, the key never; nothing asked again with it
        set_key(tab,BAD_KEY);
        v->centre_on(-45.0,170.0,15);
        wait_until([&]{return v->tile_note().contains("refused");},8000);
        const QString rn=v->tile_note();
        std::printf("refused: %s\n",qPrintable(rn));
        CHECK(rn.startsWith("127.0.0.1 refused the Basemaps API key (HTTP 400: API Key Invalid: expired). Settings, Map has it: a standard key"));
        CHECK(rn.contains("Tiles seen before are shown from the cache"));
        CHECK(!rn.contains(BAD_KEY));
        const int n_bad=fake.asked.size();
        for(int i=0;i<4;i++)
        {
            v->refresh();
            pump_events(200);
        }
        v->centre_on(-44.0,171.0,15);
        pump_events(1000);
        int bad=0;
        for(const Asked &a:fake.asked)bad+=(a.key==BAD_KEY);
        CHECK((fake.asked.size()==n_bad)&&(bad>=1)&&(bad<=2));
        //too many (429): a minute's wait, nothing asked meanwhile
        set_key(tab,BUSY_KEY);
        CHECK(v->tile_note().isEmpty());
        v->centre_on(-43.0,172.0,15);
        wait_until([&]{return v->tile_note().contains("too many");},8000);
        CHECK(v->tile_note().startsWith("127.0.0.1 says too many tiles have been asked for with this key"));
        const int n_busy=fake.asked.size();
        for(int i=0;i<4;i++)
        {
            v->refresh();
            pump_events(200);
        }
        CHECK(fake.asked.size()==n_busy);
        //a template that takes the key (LINZ's documented ?api=): in the
        //URL, no header; the tiles filed on disk without it
        set_key(tab,KEY);
        combo->setCurrentIndex(MapView::LinzTopo);
        CHECK(QSettings().value("map/source").toInt()==MapView::LinzTopo);
        CHECK(v->tile_max_zoom()==tiles::layer(MapView::LinzTopo).max_zoom);
        v->centre_on(LAT,LON,14);
        wait_until([&]{return (fake.count("/topo/14/")>=6)&&(red_share(v)>0.8);},10000);
        wait_settled(fake,5000);
        CHECK(fake.count("/topo/14/")>=6);
        CHECK(red_share(v)>0.8);
        for(const Asked &a:fake.asked)
            if(a.path.startsWith("/topo/"))CHECK(a.path.endsWith("?api="+KEY)&&a.key.isEmpty());
        CHECK(v->tile_note().isEmpty());
        CHECK(!any_file_has(tiles_dir,KEY.toUtf8()));
        //OpenStreetMap's: no key sent, though there's one; its credit page
        combo->setCurrentIndex(MapView::Streets);
        wait_until([&]{return fake.count("/osm/14/")>=6;},10000);
        CHECK(fake.count("/osm/14/")>=6);
        for(const Asked &a:fake.asked)
            if(a.path.startsWith("/osm/"))CHECK(a.key.isEmpty()&&!a.path.contains(KEY));
        CHECK(v->attribution()==QString::fromUtf8("© OpenStreetMap contributors"));
        CHECK(v->credit_page()==b+"/credit/osm");
        CHECK(v->tile_note().isEmpty());
        //Esri's: its row before its column; no credit page, so no link
        combo->setCurrentIndex(MapView::Satellite);
        pump_events(300);
        CHECK(v->tile_request_for(5,10,20).url().toString()==b+"/esri/5/20/10");
        CHECK(!v->tile_request_for(5,10,20).hasRawHeader(tiles::key_header()));
        CHECK(v->credit_page().isEmpty()&&v->attribution_rect().isEmpty());
    }
    //the background kept as chosen: a new map comes up with it; a number
    //out of range is the nearest
    {
        MapView v2;
        CHECK(v2.current_source()==MapView::Satellite);
        QSettings().setValue("map/source",9);
        MapView v3;
        CHECK(v3.current_source()==MapView::LinzTopo);
        QSettings().setValue("map/source",-1);
        MapView v4;
        CHECK(v4.current_source()==MapView::Streets);
    }
    //the topo tiles found on disk by a new map, filed without the key and
    //found with it: the server not asked again
    {
        QSettings st;
        st.setValue("map/source",(int)MapView::LinzTopo);
        st.setValue("map/cx",Track::world_x(LON));
        st.setValue("map/cy",Track::world_y(LAT));
        st.setValue("map/zoom",14);
    }
    {
        const int before=fake.count("/topo/");
        MapTab tab2;
        tab2.resize(1000,700);
        tab2.show();
        wait_until([&]{return red_share(tab2.map_view())>0.8;},8000);
        pump_events(500);
        std::printf("topo from the disk cache: %.0f%% drawn, %d asked\n",100*red_share(tab2.map_view()),fake.count("/topo/")-before);
        CHECK(red_share(tab2.map_view())>0.8);
        CHECK(fake.count("/topo/")==before);
    }
    //the keys in no note
    for(const QString &t:notes)
        for(const QString &k:{KEY,BAD_KEY,BUSY_KEY})CHECK(!t.contains(k));
}

//------------------------------------------------------------ Settings, Map

static bool ok(SettingsDialog &d)
{
    QDialogButtonBox *bb=d.findChild<QDialogButtonBox *>();
    if(!bb)return false;
    bb->button(QDialogButtonBox::Ok)->click();
    return d.result()==QDialog::Accepted;
}

static void test_settings_page(const QString &dir)
{
    {
        QSettings st;
        st.setValue("ppp/cache_dir",dir+"/products_settings");
        st.remove("map/basemaps_key");
        st.remove("map/basemaps_key_protected");
    }
    //(protected, as on Windows: the tests' stand-in for DPAPI)
    qputenv("GNSS_GUI_TEST_PROTECT","1");
    ReceiverSettings s;
    s.load();
    {
        SettingsDialog d(s,{});
        QLineEdit *k=d.findChild<QLineEdit *>("map_basemaps_key");
        QLabel *status=d.findChild<QLabel *>("basemaps_status"),*src=d.findChild<QLabel *>("tiles_sources");
        CHECK(k&&status&&src);
        if(!k||!status||!src)return;
        CHECK(k->echoMode()==QLineEdit::Password);
        CHECK(k->text().isEmpty()&&status->text().startsWith("This key: none"));
        k->setText(LDS_KEY);
        CHECK(status->text().contains("LINZ Data Service key"));
        k->setText(KEY);
        CHECK(status->text().contains("a standard key, made")&&!status->text().contains(KEY));
        std::printf("Settings, Map: %s\n",qPrintable(status->text()));
        CHECK(src->text().startsWith("From (the PPP page's TILES sources):"));
        CHECK(src->text().contains("LINZ aerial (Basemaps): https://basemaps.linz.govt.nz/v1/tiles/aerial/WebMercatorQuad/{z}/{x}/{y}.jpeg"));
        CHECK(src->text().contains("LINZ Topo (Basemaps): https://basemaps.linz.govt.nz/v1/tiles/topo-raster/WebMercatorQuad/{z}/{x}/{y}.png"));
        CHECK(src->text().contains("Streets (OpenStreetMap): https://tile.openstreetmap.org/{z}/{x}/{y}.png"));
        CHECK(!src->text().contains(KEY));
        //(how to get one: no account, LINZ's page)
        bool told=false;
        for(QLabel *l:d.findChildren<QLabel *>())
            told=told||(l->text().contains("no account or sign-up")&&l->text().contains("open basemaps.linz.govt.nz"));
        CHECK(told);
        CHECK(ok(d));
    }
    {
        QSettings st;
        CHECK(st.contains("map/basemaps_key_protected")&&!st.contains("map/basemaps_key"));
        CHECK(!st.value("map/basemaps_key_protected").toString().contains(KEY));
        QFile f(st.fileName());
        CHECK(f.open(QIODevice::ReadOnly)&&!f.readAll().contains(KEY.toUtf8()));
    }
    CHECK(MapSettings::load().basemaps_key==KEY);
    //(emptied: gone, both ways)
    {
        SettingsDialog d(s,{});
        QLineEdit *k=d.findChild<QLineEdit *>("map_basemaps_key");
        CHECK(k&&(k->text()==KEY));
        if(k)k->clear();
        CHECK(ok(d));
        QSettings st;
        CHECK(!st.contains("map/basemaps_key_protected")&&!st.contains("map/basemaps_key"));
    }
#ifndef Q_OS_WIN
    //(Linux's way: plain, in the settings file only its owner can read)
    qunsetenv("GNSS_GUI_TEST_PROTECT");
    {
        MapSettings m=MapSettings::load();
        m.basemaps_key=KEY;
        m.save();
    }
    {
        QSettings st;
        CHECK(st.value("map/basemaps_key").toString()==KEY);
        const QFileDevice::Permissions others=QFileDevice::ReadGroup|QFileDevice::WriteGroup|QFileDevice::ExeGroup|
                                              QFileDevice::ReadOther|QFileDevice::WriteOther|QFileDevice::ExeOther;
        CHECK(!(QFile::permissions(st.fileName())&others));
        st.remove("map/basemaps_key");
    }
#endif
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
    QCoreApplication::setApplicationName("gnss_gui_tiles_tests");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,dir.path());
#ifdef Q_OS_WIN
    //(Windows: HOME doesn't move Documents, where the products' cache is by
    //default: the user's own. The test's folder's instead, as elsewhere)
    QSettings().setValue("ppp/cache_dir",QDir(dir.path()).filePath("Documents/gnss_products"));
#endif
    //(every message Qt or the GUI logs, kept: the keys in none of them)
    qInstallMessageHandler(catch_messages);
    test_layers();
    test_templates(dir.path());
    test_urls();
    test_keys();
    test_disk_cache(dir.path());
    test_map(dir.path());
    test_settings_page(dir.path());
    qInstallMessageHandler(nullptr);
    for(const QString &m:messages)
        for(const QString &k:{KEY,OLD_KEY,DEV_KEY,BAD_KEY,BUSY_KEY})CHECK(!m.contains(k));
    std::printf("%d messages logged, no key in any\n",(int)messages.size());
    if(failures)
    {
        for(QString m:messages)
        {
            for(const QString &k:{KEY,OLD_KEY,DEV_KEY,BAD_KEY,BUSY_KEY})m.replace(k,"{key}");
            std::fprintf(stderr,"  logged: %s\n",qPrintable(m));
        }
        std::fprintf(stderr,"gnss_gui_tiles_tests: %d check(s) FAILED\n",failures);
        return 1;
    }
    std::printf("gnss_gui_tiles_tests: all passed\n");
    return 0;
}

#include "test_tiles.moc"
