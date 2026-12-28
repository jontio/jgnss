#include "tilesources.h"

#include "pppjob.h"
#include "../../src/gnss/sources.h"

#include <QFile>
#include <QFileInfo>
#include <QRegularExpression>
#include <QSettings>
#include <QUrl>

#include <cmath>
#include <limits>

namespace tiles {

const QVector<Layer> &layers()
{
    //(the zooms: OpenStreetMap's and Esri's tiles as far as the map took
    //them before; LINZ's aerial to 22, as LINZ serves it in Web Mercator (its
    //town photos to 7.5 cm); the topo maps to 17, past the 1:50,000
    //sheets' own detail (z16 is 1.8 m a pixel at 41 S))
    static const QVector<Layer> l={
        {"streets","Streets (OpenStreetMap)","internet-web-browser",19,false,
         QString::fromUtf8("© OpenStreetMap contributors"),
         "OpenStreetMap's map. In New Zealand its data is largely LINZ's and traced from LINZ's photos: NZGD2000, "
         "as the map draws by default"},
        {"satellite","Satellite (Esri imagery)","applications-internet",19,false,
         QString::fromUtf8("Tiles © Esri — Source: Esri, Maxar, Earthstar Geographics, and the GIS User Community"),
         "Esri's World Imagery. In New Zealand it's LINZ's aerial photos: NZGD2000, as the map draws by default"},
        {"linz-aerial","LINZ aerial (Basemaps)","applications-internet",22,true,
         QString::fromUtf8("LINZ CC BY 4.0 © Imagery Basemap contributors"),
         "LINZ Basemaps' aerial imagery: New Zealand's latest aerial photos (to 75 mm in towns), satellite imagery "
         "elsewhere. NZGD2000, as LINZ publishes it, so it lines up with the map's default datum. Needs a LINZ Basemaps "
         "API key (Settings, Map: free, no account)"},
        {"linz-topo","LINZ Topo (Basemaps)","internet-web-browser",17,true,
         QString::fromUtf8("LINZ CC BY 4.0 © Topo Gridless Maps: NZ Topo50 and Topo250 contributors"),
         "LINZ Basemaps' NZ Topo50 and Topo250 maps (topo-raster, without the grid): New Zealand's topographic maps. "
         "NZGD2000, as LINZ publishes them. Needs a LINZ Basemaps API key (Settings, Map: free, no account)"}};
    return l;
}

int index_of(const QString &id)
{
    const QVector<Layer> &l=layers();
    for(int i=0;i<l.size();i++)
        if(l[i].id==id)return i;
    return -1;
}

const Layer &layer(int i)
{
    const QVector<Layer> &l=layers();
    return l[((i>=0)&&(i<l.size()))?i:0];
}

QString sources_cache()
{
    QSettings st;
    return pppjob::absolute_dir(pppjob::load_settings(st).cache_dir);
}

QStringList templates(const QString &cache,const QString &id)
{
    std::vector<std::string> u;
    if(!cache.isEmpty())
    {
        const QString sf=pppjob::sources_file(cache);
        gnss::Sources src;
        std::string err;
        if(QFileInfo::exists(sf)&&src.read(QFile::encodeName(sf).toStdString(),err))
            u=src.urls("TILES",id.toStdString(),"",0,0,0,0);
    }
    //(a sources file from before the kind (gnss_ppp adds its rules on its
    //next run): the built-in ones)
    if(u.empty())u=gnss::Sources::defaults().urls("TILES",id.toStdString(),"",0,0,0,0);
    QStringList out;
    for(const std::string &s:u)out<<QString::fromStdString(s);
    return out;
}

QString credit_page(const QString &cache,const QString &id)
{
    return templates(cache,id+"-credit").value(0);
}

QByteArray key_header()
{
    return "X-LINZ-Api-Key";
}

bool takes_key(const QString &tmpl)
{
    return tmpl.contains("{key}");
}

QString tile_url(const QString &tmpl,int z,int x,int y,const QString &key)
{
    QString u=tmpl;
    u.replace("{z}",QString::number(z));
    u.replace("{x}",QString::number(x));
    u.replace("{y}",QString::number(y));
    u.replace("{key}",QString::fromLatin1(QUrl::toPercentEncoding(key.trimmed())));
    return u;
}

QNetworkRequest tile_request(const QString &tmpl,int z,int x,int y,const Layer &l,const QString &key,
                             const QString &user_agent)
{
    QNetworkRequest rq(QUrl(tile_url(tmpl,z,x,y,key)));
    rq.setHeader(QNetworkRequest::UserAgentHeader,user_agent);
    //(LINZ's key in its header: in no URL. Not to a layer that doesn't need
    //it, nor when the template has it in the URL already)
    if(l.needs_key&&!takes_key(tmpl)&&!key.trimmed().isEmpty())rq.setRawHeader(key_header(),key.trimmed().toUtf8());
    return rq;
}

//(a ULID's time: its first ten characters in Crockford's base 32, the
//milliseconds since 1970; false if they aren't)
static bool ulid_time(const QString &ulid,qint64 &ms)
{
    static const QString alphabet="0123456789ABCDEFGHJKMNPQRSTVWXYZ";
    if(ulid.size()!=26)return false;
    qint64 t=0;
    for(int i=0;i<26;i++)
    {
        const int v=alphabet.indexOf(ulid[i].toUpper());
        if(v<0)return false;
        if(i<10)t=t*32+v;
    }
    //(48 bits: the first character at most 7)
    if(t>=(qint64(1)<<48))return false;
    ms=t;
    return true;
}

KeyKind key_kind(const QString &key)
{
    const QString k=key.trimmed();
    if(k.isEmpty())return KeyKind::None;
    static const QRegularExpression lds("^[0-9a-fA-F]{32}$");
    if(lds.match(k).hasMatch())return KeyKind::LdsLike;
    qint64 ms=0;
    if((k.size()==27)&&ulid_time(k.mid(1),ms))
    {
        if(k[0]==QChar('c'))return KeyKind::Standard;
        if(k[0]==QChar('d'))return KeyKind::Developer;
    }
    return KeyKind::Malformed;
}

double key_age_days(const QString &key,const QDateTime &now)
{
    const QString k=key.trimmed();
    qint64 ms=0;
    if((k.size()!=27)||!ulid_time(k.mid(1),ms))return std::numeric_limits<double>::quiet_NaN();
    return (now.toMSecsSinceEpoch()-ms)/86400000.0;
}

QString key_status(const QString &key,const QDateTime &now)
{
    switch(key_kind(key))
    {
    case KeyKind::None:
        return "none: LINZ aerial and LINZ Topo need one (free, no account)";
    case KeyKind::Standard:
    {
        const double d=key_age_days(key,now);
        const int days=std::isfinite(d)?(int)std::floor(qMax(0.0,d)):0;
        const QString age=(days==0)?QString("today"):QString("%1 day%2 ago").arg(days).arg((days==1)?"":"s");
        if(std::isfinite(d)&&(d>90))
            return QString("a standard key, made %1: past the 90 days LINZ gives one, so it may be refused. Get a new one").arg(age);
        return QString("a standard key, made %1. LINZ asks for a new one after 90 days%2")
               .arg(age,std::isfinite(d)?QString(" (in %1)").arg(qMax(0,90-days)):QString());
    }
    case KeyKind::Developer:
        return "a developer key (issued by LINZ on request): it doesn't expire";
    case KeyKind::LdsLike:
        return "this looks like a LINZ Data Service key (32 letters and digits, as the marks' key is): Basemaps refuses those. "
               "A Basemaps key is c and 26 letters and digits";
    case KeyKind::Malformed:
        break;
    }
    return "not the shape of a Basemaps key (c, then 26 letters and digits): LINZ will likely refuse it";
}

QString how_to_get_key(const QString &host)
{
    const QString site=host.isEmpty()?QString("LINZ Basemaps' page"):host;
    return QString("It's free and needs no account or sign-up: open %1 in a web browser, click Menu, and copy the key from "
                   "one of the API links there: the part after api= (c, then 26 letters and digits). The page makes a new one "
                   "every 30 days; LINZ says a key is to be renewed after 90").arg(site);
}

QString no_key_note(const Layer &l,const QString &host)
{
    return QString("%1 needs a LINZ Basemaps API key: Settings, Map.\n%2.").arg(l.name,how_to_get_key(host));
}

QString scrub(const QString &text,const QString &key)
{
    QString t=text;
    const QString k=key.trimmed();
    if(!k.isEmpty())
    {
        t.replace(k,"{key}");
        t.replace(QString::fromLatin1(QUrl::toPercentEncoding(k)),"{key}");
    }
    //(any api=... (a URL's query), whatever it was)
    static const QRegularExpression re("\\b(api=)[^&#\\s\"']+");
    t.replace(re,"\\1{key}");
    return t;
}

//------------------------------------------------------------------ DiskCache

QUrl DiskCache::keyless(const QUrl &url,const QString &key)
{
    const QString k=key.trimmed();
    if(k.isEmpty())return url;
    QString s=url.toString(QUrl::FullyEncoded);
    const QString enc=QString::fromLatin1(QUrl::toPercentEncoding(k));
    if(!s.contains(enc)&&!s.contains(k))return url;
    s.replace(enc,"KEY");
    s.replace(k,"KEY");
    return QUrl(s);
}

QNetworkCacheMetaData DiskCache::metaData(const QUrl &url)
{
    QNetworkCacheMetaData m=QNetworkDiskCache::metaData(keyless(url,key_));
    //(as asked, to the one that asked)
    if(m.isValid())m.setUrl(url);
    return m;
}

void DiskCache::updateMetaData(const QNetworkCacheMetaData &meta)
{
    QNetworkCacheMetaData m=meta;
    m.setUrl(keyless(meta.url(),key_));
    QNetworkDiskCache::updateMetaData(m);
}

QIODevice *DiskCache::data(const QUrl &url)
{
    return QNetworkDiskCache::data(keyless(url,key_));
}

bool DiskCache::remove(const QUrl &url)
{
    return QNetworkDiskCache::remove(keyless(url,key_));
}

QIODevice *DiskCache::prepare(const QNetworkCacheMetaData &meta)
{
    QNetworkCacheMetaData m=meta;
    m.setUrl(keyless(meta.url(),key_));
    return QNetworkDiskCache::prepare(m);
}

}
