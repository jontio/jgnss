#include "terrain.h"

#include <QNetworkAccessManager>
#include <QNetworkDiskCache>
#include <QNetworkReply>
#include <QPointer>
#include <QStandardPaths>
#include <QTimer>
#include <QtMath>

#include <cmath>

Terrain::Terrain(QObject *parent):QObject(parent)
{
    tiles.setMaxCost(64);
    net=new QNetworkAccessManager(this);
    QNetworkDiskCache *cache=new QNetworkDiskCache(this);
    cache->setCacheDirectory(QStandardPaths::writableLocation(QStandardPaths::CacheLocation)+"/terrain");
    cache->setMaximumCacheSize(100LL*1024*1024);
    net->setCache(cache);
    connect(net,&QNetworkAccessManager::finished,this,&Terrain::got);
    user_agent=QString("jgnss/1.0 (GNSS receiver display; Qt %1)").arg(qVersion());
}

void Terrain::height_at(double lat,double lon,QObject *context,std::function<void(double)> done)
{
    //(Web Mercator, as the map's tiles: the world 256*2^zoom pixels square)
    const double n=std::pow(2.0,zoom);
    const double s=std::sin(qDegreesToRadians(qBound(-85.05,lat,85.05)));
    const double X=(lon+180.0)/360.0*256.0*n,Y=(0.5-std::log((1+s)/(1-s))/(4*M_PI))*256.0*n;
    const int tx=(int)std::floor(X/256),ty=(int)std::floor(Y/256);
    Ask a;
    a.px=X-256.0*tx;
    a.py=Y-256.0*ty;
    a.context=context;
    a.done=done;
    const QString key=QString("%1/%2").arg(tx).arg(ty);
    if(QImage *im=tiles.object(key))
    {
        const double h=sample(*im,a.px,a.py);
        QPointer<QObject> c(context);
        QTimer::singleShot(0,this,[c,done,h]{if(c)done(h);});
        return;
    }
    const bool first=!waiting.contains(key);
    waiting[key].push_back(a);
    if(first)request(key,tx,ty,false);
}

void Terrain::request(const QString &key,int x,int y,bool cache_only)
{
    QNetworkRequest rq(QUrl(QString("https://s3.amazonaws.com/elevation-tiles-prod/terrarium/%1/%2/%3.png").arg(zoom).arg(x).arg(y)));
    rq.setHeader(QNetworkRequest::UserAgentHeader,user_agent);
    rq.setAttribute(QNetworkRequest::CacheLoadControlAttribute,cache_only?QNetworkRequest::AlwaysCache:QNetworkRequest::PreferCache);
    rq.setTransferTimeout(20000);
    asked.insert(net->get(rq),qMakePair(key,cache_only));
}

void Terrain::got(QNetworkReply *r)
{
    r->deleteLater();
    const auto it=asked.find(r);
    if(it==asked.end())return;
    const QString key=it.value().first;
    const bool cache_only=it.value().second;
    asked.erase(it);
    QImage im;
    if((r->error()==QNetworkReply::NoError)&&im.loadFromData(r->readAll())&&(im.width()==256)&&(im.height()==256))
        tiles.insert(key,new QImage(im.convertToFormat(QImage::Format_RGB32)));
    else if(!cache_only)
    {
        //(offline? the copy on disk, even if it's out of date)
        const QStringList xy=key.split('/');
        request(key,xy[0].toInt(),xy[1].toInt(),true);
        return;
    }
    const QVector<Ask> w=waiting.take(key);
    QImage *t=tiles.object(key);
    for(const Ask &a:w)if(a.context)
    {
        const double h=t?sample(*t,a.px,a.py):qQNaN();
        a.done(h);
    }
}

double Terrain::sample(const QImage &im,double px,double py)
{
    //(between the four pixels' centres around it; at a tile's edge, its edge pixels')
    auto v=[&](int x,int y)
    {
        const QRgb c=im.pixel(qBound(0,x,255),qBound(0,y,255));
        return qRed(c)*256.0+qGreen(c)+qBlue(c)/256.0-32768.0;
    };
    const double fx=px-0.5,fy=py-0.5;
    const int x0=(int)std::floor(fx),y0=(int)std::floor(fy);
    const double ax=fx-x0,ay=fy-y0;
    return (1-ay)*((1-ax)*v(x0,y0)+ax*v(x0+1,y0))+ay*((1-ax)*v(x0,y0+1)+ax*v(x0+1,y0+1));
}
