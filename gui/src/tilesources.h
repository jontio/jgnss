#ifndef GNSS_GUI_TILESOURCES_H
#define GNSS_GUI_TILESOURCES_H

//The map's backgrounds (the Map tab's list): OpenStreetMap's streets,
//Esri's satellite imagery, and LINZ Basemaps' aerial imagery and NZ Topo50
//and Topo250 maps. Where each comes from is the sources mechanism's
//(src/gnss/sources.h: kind TILES, SET the layer's id; the list on Settings,
//PPP): no URL is kept here. Each is Web Mercator's 256-pixel tiling, {z}
//{x} {y} filled in here.
//
//LINZ's layers need the user's Basemaps API key (Settings, Map: free, no
//account; LINZ's page makes one). It's sent in LINZ's X-LINZ-Api-Key
//header, so it's in no URL, no cache file and nothing shown or logged. (A
//template with {key} puts it in the URL instead, LINZ's documented
//?api={key}: the tiles' disk cache then files each tile with the key taken
//out, DiskCache.)
//
//Datums: LINZ Basemaps' layers are NZGD2000, as LINZ publishes its photos
//and maps, put into Web Mercator with NZGD2000's latitude and longitude as
//they are (no shift: EPSG's NZGD2000 to WGS 84 is a null transformation).
//Esri's imagery in New Zealand is LINZ's photos too, and OpenStreetMap's map
//data there came from them and LINZ's data. The map draws in NZGD2000 by
//default (mapdatum.h) with the same Web Mercator, so every layer lines up
//with what's drawn; in another datum the legend says the photos and map
//data stay in NZGD2000.

#include <QDateTime>
#include <QNetworkDiskCache>
#include <QNetworkRequest>
#include <QString>
#include <QStringList>
#include <QVector>

namespace tiles {

struct Layer
{
    QString id;           //(the sources' SET: streets, satellite, linz-aerial, linz-topo)
    QString name;         //(as the Map tab's list has it)
    QString icon;
    int max_zoom=19;      //(closer in than this its tiles are magnified)
    bool needs_key=false; //(LINZ Basemaps' API key)
    QString attribution;  //(on the map, as its licence asks)
    QString about;        //(the list's tooltip: what it is, its datum)
};
//(in the list's order, which map/source keeps as a number: 0 streets and
//1 satellite as before 9 December, 2 LINZ aerial, 3 LINZ Topo)
const QVector<Layer> &layers();
//(-1: none such)
int index_of(const QString &id);
//(the layer at i, the first if there's none)
const Layer &layer(int i);

//(the folder whose sources.conf has the sources: the products' cache,
//Settings, PPP)
QString sources_cache();
//(a layer's templates in order (the first that answers is used): CACHE's
//sources.conf, else the built-in list's)
QStringList templates(const QString &cache,const QString &id);
//(the page the layer's attribution opens: its LAYER-credit rule's; empty
//when it has none)
QString credit_page(const QString &cache,const QString &id);

//(the header LINZ Basemaps takes the key in)
QByteArray key_header();
//(a template that takes the key itself, {key})
bool takes_key(const QString &tmpl);
//(a tile's URL: {z} {x} {y}; {key} percent-encoded, if the template has it)
QString tile_url(const QString &tmpl,int z,int x,int y,const QString &key=QString());
//(the request for a tile: its URL, the program's name, and the key in
//LINZ's header for a layer that needs one (unless the template takes it))
QNetworkRequest tile_request(const QString &tmpl,int z,int x,int y,const Layer &l,const QString &key,
                             const QString &user_agent);

//the Basemaps key as typed: none; a standard one (c and a ULID, which LINZ's
//page makes); a developer one (d and a ULID, issued by LINZ on request);
//one that looks like a LINZ Data Service key (32 hexadecimal digits: the
//marks' key, which Basemaps refuses); anything else
enum class KeyKind {None,Standard,Developer,LdsLike,Malformed};
KeyKind key_kind(const QString &key);
//(a standard or developer key's age in days, from the time its ULID holds;
//NaN when it holds none)
double key_age_days(const QString &key,const QDateTime &now=QDateTime::currentDateTimeUtc());
//(what Settings, Map says of it: its kind, its age and LINZ's 90 days)
QString key_status(const QString &key,const QDateTime &now=QDateTime::currentDateTimeUtc());
//(how to get a key, from the site LINZ's tiles come from: "basemaps.linz.govt.nz")
QString how_to_get_key(const QString &host);
//(the map's note when a layer needs the key and there's none)
QString no_key_note(const Layer &l,const QString &host);
//(text with the key taken out, as anything shown or logged must be)
QString scrub(const QString &text,const QString &key);

//the tiles kept on disk (as long as their servers say: places seen before
//work offline, and the servers aren't asked again): Qt's disk cache, each
//tile filed under its URL with the key taken out, so a template with
//{key} leaves it in no cache file (and a new key keeps the tiles)
class DiskCache:public QNetworkDiskCache
{
public:
    explicit DiskCache(QObject *parent=nullptr):QNetworkDiskCache(parent) {}
    void set_key(const QString &key) {key_=key;}
    //(the URL as it's filed: the key, in each form it can take in one, out)
    static QUrl keyless(const QUrl &url,const QString &key);
    QNetworkCacheMetaData metaData(const QUrl &url) override;
    void updateMetaData(const QNetworkCacheMetaData &meta) override;
    QIODevice *data(const QUrl &url) override;
    bool remove(const QUrl &url) override;
    QIODevice *prepare(const QNetworkCacheMetaData &meta) override;
private:
    QString key_;
};

}

#endif
