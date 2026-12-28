#ifndef GNSS_GUI_TERRAIN_H
#define GNSS_GUI_TERRAIN_H

//The ground's height at a place, for points dropped on the map: the Terrain
//Tiles on AWS's open data (Mapzen's "terrarium" PNGs: the height in m is
//red*256 + green + blue/256 - 32768), at zoom 15 (about 4 m a pixel here).
//In New Zealand they're LINZ's 8 m DEM (2012), elsewhere SRTM and other
//national ones: heights above sea level, rough: a metre or a few on open
//ground, more by buildings, banks and water (LINZ's grid comes from 20 m
//contours; on one city's waterfront, 8 m on the water). Fetched like the map's tiles: kept on disk, so places seen
//before work offline.

#include <QCache>
#include <QHash>
#include <QImage>
#include <QObject>
#include <QPointer>
#include <QVector>

#include <functional>

class QNetworkAccessManager;
class QNetworkReply;

class Terrain:public QObject
{
    Q_OBJECT
public:
    explicit Terrain(QObject *parent=nullptr);
    //the ground's height above sea level (m) at a place, to done when it's
    //here (NaN: not to be had: offline and not kept, or no data there).
    //done is never called before this returns
    void height_at(double lat,double lon,QObject *context,std::function<void(double)> done);
    static constexpr int zoom=15;
private:
    struct Ask
    {
        double px=0,py=0;      //the place in its tile, pixels
        QPointer<QObject> context;   //(gone: not called)
        std::function<void(double)> done;
    };
    QNetworkAccessManager *net;
    QString user_agent;
    QCache<QString,QImage> tiles;
    QHash<QString,QVector<Ask>> waiting;
    QHash<QNetworkReply*,QPair<QString,bool>> asked;//(its tile, and whether it was the disk's copy alone)
    void request(const QString &key,int x,int y,bool cache_only);
    void got(QNetworkReply *r);
    static double sample(const QImage &im,double px,double py);
};

#endif
