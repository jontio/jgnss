#include "maptab.h"
#include "shortcuts.h"
#include "geodesy.h"
#include "heights.h"
#include "look.h"
#include "receiversettings.h"
#include "timeshown.h"
#include "typepointdialog.h"

#include "../../src/gnss/datums.h"

#include <QAction>
#include <QApplication>
#include <QCheckBox>
#include <QClipboard>
#include <QComboBox>
#include <QDateTime>
#include <QDesktopServices>
#include <QFile>
#include <QGuiApplication>
#include <QUrl>
#include <QHBoxLayout>
#include <QContextMenuEvent>
#include <QHelpEvent>
#include <QInputDialog>
#include <QKeyEvent>
#include <QLocale>
#include <QMenu>
#include <QMessageBox>
#include <QMouseEvent>
#include <QNetworkAccessManager>
#include <QNetworkDiskCache>
#include <QNetworkReply>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QRegularExpression>
#include <QScrollArea>
#include <QStyle>
#include <QSettings>
#include <QStandardPaths>
#include <QTextDocument>
#include <QTextStream>
#include <QTimeZone>
#include <QTimer>
#include <QToolButton>

#include <functional>
#include <QToolTip>
#include <QVBoxLayout>
#include <QtMath>
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <tuple>

//Web Mercator: the world is 256*2^zoom pixels square (the track's fixes are
//kept in these, at zoom 0)
static double world_x(double lon){return Track::world_x(lon);}

//(a line's part inside r: false if none. Closer in than the tiles go,
//places a few km off are millions of pixels away: drawn whole, a dashed
//line that long takes seconds, and the painter's coordinates can run out.
//Liang and Barsky's)
static bool clip_line(QPointF &a,QPointF &b,const QRectF &r)
{
    const double dx=b.x()-a.x(),dy=b.y()-a.y();
    const double pp[4]={-dx,dx,-dy,dy},qq[4]={a.x()-r.left(),r.right()-a.x(),a.y()-r.top(),r.bottom()-a.y()};
    double t0=0,t1=1;
    for(int i=0;i<4;i++)
    {
        if(pp[i]==0)
        {
            if(qq[i]<0)return false;
            continue;
        }
        const double t=qq[i]/pp[i];
        if(pp[i]<0)
        {
            if(t>t1)return false;
            t0=qMax(t0,t);
        }
        else
        {
            if(t<t0)return false;
            t1=qMin(t1,t);
        }
    }
    const QPointF a0=a;
    a=a0+QPointF(dx*t0,dy*t0);
    b=a0+QPointF(dx*t1,dy*t1);
    return true;
}

//(a line through points, its parts inside r)
static QPainterPath clipped_path(const QPolygonF &line,const QRectF &r)
{
    QPainterPath path;
    QPointF at;
    bool any=false;
    for(int i=1;i<line.size();i++)
    {
        QPointF a=line[i-1],b=line[i];
        if(!clip_line(a,b,r))continue;
        if(!any||(a!=at))path.moveTo(a);
        path.lineTo(b);
        at=b;
        any=true;
    }
    return path;
}

//(a circle with the painter's pen and brush, drawn only as far as it's on
//the screen: one wholly on it as it is; one round the whole screen, its
//inside over it; else its arcs on the screen, a point every 2 pixels, and
//its inside there. Closer in than the tiles go, a few metres are thousands
//of pixels: until December a dashed one that long took seconds, and one
//over 100,000 pixels wasn't drawn at all)
static void draw_circle(QPainter &p,const QPointF &c,double r,const QRectF &view)
{
    if(!(r>=0)||!std::isfinite(r)||!std::isfinite(c.x())||!std::isfinite(c.y()))return;
    const double pw=(p.pen().style()==Qt::NoPen)?0:qMax(1.0,p.pen().widthF());
    const QRectF box=view.adjusted(-pw-2,-pw-2,pw+2,pw+2);
    //(none of it on the screen)
    const double nx=qBound(box.left(),c.x(),box.right()),ny=qBound(box.top(),c.y(),box.bottom());
    if(std::hypot(nx-c.x(),ny-c.y())>r)return;
    if(box.contains(QRectF(c.x()-r,c.y()-r,2*r,2*r)))
    {
        p.drawEllipse(c,r,r);
        return;
    }
    const double fx=qMax(c.x()-box.left(),box.right()-c.x()),fy=qMax(c.y()-box.top(),box.bottom()-c.y());
    if(std::hypot(fx,fy)<=r)
    {
        p.save();
        p.setPen(Qt::NoPen);
        p.drawRect(box);
        p.restore();
        return;
    }
    //where it crosses the box's sides, and the arcs between them in the box
    QVector<double> a;
    for(const double x:{box.left(),box.right()})
    {
        const double dx=x-c.x();
        if(std::fabs(dx)>r)continue;
        const double dy=std::sqrt(r*r-dx*dx);
        for(const double y:{c.y()-dy,c.y()+dy})if((y>=box.top())&&(y<=box.bottom()))a.push_back(std::atan2(y-c.y(),dx));
    }
    for(const double y:{box.top(),box.bottom()})
    {
        const double dy=y-c.y();
        if(std::fabs(dy)>r)continue;
        const double dx=std::sqrt(r*r-dy*dy);
        for(const double x:{c.x()-dx,c.x()+dx})if((x>=box.left())&&(x<=box.right()))a.push_back(std::atan2(dy,x-c.x()));
    }
    for(double &t:a)if(t<0)t+=2*M_PI;
    std::sort(a.begin(),a.end());
    if(a.isEmpty())return;
    a.push_back(a.front()+2*M_PI);
    QVector<QPolygonF> arcs;
    QPolygonF inside;
    const double step=2.0/r;
    for(int i=0;i+1<a.size();i++)
    {
        const double t0=a[i],t1=a[i+1];
        if(t1-t0<1e-12)continue;
        const double tm=(t0+t1)/2;
        if(!box.contains(c+QPointF(r*std::cos(tm),r*std::sin(tm))))continue;
        QPolygonF arc;
        const int k=qMax(2,(int)std::ceil((t1-t0)/step)+1);
        for(int j=0;j<k;j++)
        {
            const double t=t0+(t1-t0)*j/(k-1);
            arc<<c+QPointF(r*std::cos(t),r*std::sin(t));
        }
        inside<<arc;
        arcs.push_back(arc);
    }
    //its inside on the screen: the arcs and the box's corners in it, round
    //their middle (the part of a circle in a box is convex)
    if(p.brush().style()!=Qt::NoBrush)
    {
        for(const QPointF &k:{box.topLeft(),box.topRight(),box.bottomRight(),box.bottomLeft()})
            if(std::hypot(k.x()-c.x(),k.y()-c.y())<=r)inside<<k;
        if(inside.size()>=3)
        {
            QPointF m(0,0);
            for(const QPointF &q:inside)m+=q;
            m/=inside.size();
            std::sort(inside.begin(),inside.end(),[m](const QPointF &u,const QPointF &v)
            {
                return std::atan2(u.y()-m.y(),u.x()-m.x())<std::atan2(v.y()-m.y(),v.x()-m.x());
            });
            p.save();
            p.setPen(Qt::NoPen);
            p.drawPolygon(inside);
            p.restore();
        }
    }
    //its edge: the dashes where they'd be on the whole circle
    if(p.pen().style()!=Qt::NoPen)
    {
        p.save();
        p.setBrush(Qt::NoBrush);
        QPen pen=p.pen();
        for(const QPolygonF &arc:arcs)
        {
            if(pen.style()!=Qt::SolidLine)
            {
                const double t0=std::atan2(arc.front().y()-c.y(),arc.front().x()-c.x());
                pen.setDashOffset(((t0<0)?t0+2*M_PI:t0)*r/pen.widthF());
                p.setPen(pen);
            }
            p.drawPolyline(arc);
        }
        p.restore();
    }
}
static double world_y(double lat){return Track::world_y(lat);}
static double lon_of(double x){return x/256.0*360.0-180.0;}
static double lat_of(double y)
{
    const double n=M_PI-2.0*M_PI*y/256.0;
    return qRadiansToDegrees(std::atan(std::sinh(n)));
}

static const QColor fix_colour(67,160,71),median_colour(30,136,229),track_colour(229,57,53),dot_colour(255,170,0);

MapView::MapView(QWidget *parent):QWidget(parent)
{
    setMinimumSize(300,300);
    setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Expanding);
    setMouseTracking(false);
    tiles.setMaxCost(200);//(a tile is 256 kB as a pixmap)
    net=new QNetworkAccessManager(this);
    //(the tiles kept on disk, as long as their servers say: places seen before
    //work offline, and the servers aren't asked again: OpenStreetMap's usage
    //policy, and LINZ's a week's caching. Each filed with any key taken out
    //of its URL: tilesources.h)
    disk=new tiles::DiskCache(this);
    disk->setCacheDirectory(QStandardPaths::writableLocation(QStandardPaths::CacheLocation)+"/tiles");
    disk->setMaximumCacheSize(500LL*1024*1024);
    net->setCache(disk);
    connect(net,&QNetworkAccessManager::finished,this,&MapView::got);
    //(the policy also asks that the program says who it is)
    user_agent=QString("jgnss/1.0 (GNSS receiver display; Qt %1)").arg(qVersion());
    QSettings st;
    cx=st.value("map/cx",cx).toDouble();
    cy=st.value("map/cy",cy).toDouble();
    zoom=qBound(min_zoom,st.value("map/zoom",zoom).toInt(),max_zoom);
    source=(Source)qBound(0,st.value("map/source",0).toInt(),(int)tiles::layers().size()-1);
    reload_sources();
}

void MapView::set_source(Source s)
{
    source=(Source)qBound(0,(int)s,(int)tiles::layers().size()-1);
    failed.clear();
    QSettings().setValue("map/source",(int)source);
    reload_sources();
}

void MapView::reload_sources()
{
    const QString cache=tiles::sources_cache();
    const QString id=tiles::layer(source).id;
    const QStringList t=tiles::templates(cache,id);
    credit=tiles::credit_page(cache,id);
    //(other sources: the tiles from the old ones go, and LINZ is asked again)
    if(t!=tmpls)
    {
        tmpls=t;
        tiles.clear();
        failed.clear();
        key_refused=false;
        refusal.clear();
    }
    refresh();
}

void MapView::set_basemaps_key(const QString &k)
{
    const QString key=k.trimmed();
    if(key==bm_key)return;
    bm_key=key;
    disk->set_key(key);
    //(a new key: LINZ asked again, the tiles it refused asked for afresh)
    key_refused=false;
    refusal.clear();
    hold_until=0;
    failed.clear();
    refresh();
}

bool MapView::needs_key() const
{
    return tiles::layer(source).needs_key||(!tmpls.isEmpty()&&tiles::takes_key(tmpls.first()));
}

bool MapView::can_ask() const
{
    return !needs_key()||(!bm_key.isEmpty()&&!key_refused);
}

QString MapView::tile_note() const
{
    const tiles::Layer &l=tiles::layer(source);
    if(tmpls.isEmpty())
        return QString("%1: no source for it. Settings, PPP's sources need a TILES %2 rule (Restore defaults has one).").arg(l.name,l.id);
    const QString host=QUrl(tmpls.first()).host();
    if(needs_key()&&bm_key.isEmpty())return tiles::no_key_note(l,host);
    if(needs_key()&&key_refused)
    {
        //(what LINZ said (scrubbed as it came), and what Settings, Map says
        //of the key: the key itself never)
        QString t=QString("%1 refused the Basemaps API key%2. Settings, Map has it: %3.\nTiles seen before are shown from the cache. %4.")
                  .arg(host.isEmpty()?QString("LINZ Basemaps"):host,refusal.isEmpty()?QString():QString(" (%1)").arg(refusal),
                       tiles::key_status(bm_key),tiles::how_to_get_key(host));
        t.replace(bm_key,"{key}");
        return t;
    }
    if(hold_until>QDateTime::currentMSecsSinceEpoch())
        return QString("%1 says too many tiles have been asked for with this key: the map waits a minute before asking again.")
               .arg(host.isEmpty()?QString("The tile server"):host);
    return QString();
}

QNetworkRequest MapView::tile_request_for(int z,int x,int y,int t) const
{
    return tiles::tile_request(tmpls.value(t),z,x,y,tiles::layer(source),bm_key,user_agent);
}

QString MapView::attribution() const
{
    //(the background's own credit only; the marks' (LINZ, CC BY 4.0) is in
    //Help, About and the exports: the user, 9 Dec)
    return tiles::layer(source).attribution;
}

QPointF MapView::centre() const
{
    return QPointF(lat_of(cy),lon_of(cx));
}

void MapView::save_view() const
{
    QSettings st;
    st.setValue("map/cx",cx);
    st.setValue("map/cy",cy);
    st.setValue("map/zoom",zoom);
}

QString MapView::key(int z,int x,int y) const
{
    return QString("%1/%2/%3/%4").arg((int)source).arg(z).arg(x).arg(y);
}

QPixmap MapView::tile(int z,int x,int y,double d)
{
    const QString k=key(z,x,y);
    if(QPixmap *p=tiles.object(k))return *p;
    if(in_flight.contains(k))return QPixmap();
    auto f=failed.constFind(k);
    if((f!=failed.constEnd())&&((QDateTime::currentMSecsSinceEpoch()-f.value())<30000))return QPixmap();
    Want w;
    w.z=z;
    w.x=x;
    w.y=y;
    w.k=k;
    w.d=d;
    wanted.push_back(w);
    return QPixmap();
}

void MapView::request(const Want &w,bool cache_only,int t)
{
    //(no source for the layer: nothing to ask; the note says so)
    if(tmpls.isEmpty())
    {
        failed.insert(w.k,QDateTime::currentMSecsSinceEpoch());
        return;
    }
    //(a layer that needs LINZ's key, without one or with one LINZ refused:
    //the copies on disk alone, nothing asked of LINZ)
    if(!can_ask())cache_only=true;
    t=qBound(0,t,(int)tmpls.size()-1);
    QNetworkRequest rq=tile_request_for(w.z,w.x,w.y,t);
    rq.setAttribute(QNetworkRequest::CacheLoadControlAttribute,cache_only?QNetworkRequest::AlwaysCache:QNetworkRequest::PreferCache);
    rq.setTransferTimeout(15000);
    in_flight.insert(w.k);
    Asked a;
    a.w=w;
    a.cache_only=cache_only;
    a.t=t;
    a.src=(int)source;
    asked.insert(net->get(rq),a);
}

void MapView::pump()
{
    //(asked to wait (too many requests): nothing until then)
    const qint64 now=QDateTime::currentMSecsSinceEpoch();
    if(hold_until>now)
    {
        QTimer::singleShot((int)qMin<qint64>(hold_until-now+50,120000),this,[this]{refresh();});
        return;
    }
    //(two at a time at most, the nearest the middle first: the tile servers' policy)
    std::sort(wanted.begin(),wanted.end(),[](const Want &a,const Want &b){return a.d<b.d;});
    while((in_flight.size()<2)&&!wanted.isEmpty())
    {
        const Want w=wanted.takeFirst();
        if(in_flight.contains(w.k)||tiles.contains(w.k))continue;
        request(w,false);
    }
}

void MapView::got(QNetworkReply *r)
{
    r->deleteLater();
    const auto it=asked.find(r);
    if(it==asked.end())return;
    const Asked a=it.value();
    asked.erase(it);
    in_flight.remove(a.w.k);
    QPixmap pm;
    const int status=r->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
    if((r->error()==QNetworkReply::NoError)&&pm.loadFromData(r->readAll()))
    {
        tiles.insert(a.w.k,new QPixmap(pm));
        failed.remove(a.w.k);
    }
    //(another background's, since changed from: left, asked again if it's
    //shown again)
    else if(a.src!=(int)source){}
    else if(!a.cache_only)
    {
        //(the key refused (LINZ: 400 for a key expired or malformed; 401,
        //403): nothing asked again with it. LINZ's first line said, the key
        //out of it)
        if(needs_key()&&((status==400)||(status==401)||(status==403)))
        {
            key_refused=true;
            const QString said=QString::fromUtf8(r->read(300)).section('\n',0,0).simplified().left(120);
            refusal=tiles::scrub(said.isEmpty()?QString("HTTP %1").arg(status):QString("HTTP %1: %2").arg(status).arg(said),bm_key);
        }
        //(too many asked for: a minute's wait)
        else if(status==429)hold_until=QDateTime::currentMSecsSinceEpoch()+60000;
        //(the next source, if there's one; offline? then the copy on disk,
        //even if it's out of date)
        if(can_ask()&&(status!=429)&&(a.t+1<tmpls.size()))request(a.w,false,a.t+1);
        else request(a.w,true,0);
    }
    else failed.insert(a.w.k,QDateTime::currentMSecsSinceEpoch());
    pump();
    refresh();
}

double MapView::metres_per_pixel() const
{
    const double lat=lat_of(cy);
    return 156543.03392*std::cos(qDegreesToRadians(lat))/std::pow(2.0,zoom);
}

QPointF MapView::to_screen(double lat,double lon) const
{
    const double s=std::pow(2.0,zoom);
    return QPointF(width()/2.0+(world_x(lon)-cx)*s,height()/2.0+(world_y(lat)-cy)*s);
}

void MapView::from_screen(QPointF p,double &lat,double &lon) const
{
    const double s=std::pow(2.0,zoom);
    lon=lon_of(cx+(p.x()-width()/2.0)/s);
    lat=lat_of(cy+(p.y()-height()/2.0)/s);
}

void MapView::centre_on(double lat,double lon,int z)
{
    cx=world_x(lon);
    cy=world_y(lat);
    if(z>=0)zoom=qBound(min_zoom,z,max_zoom);
    save_view();
    refresh();
}

void MapView::fit(const QVector<QPointF> &ll,int max_zoom_fit)
{
    if(ll.isEmpty())return;
    //(Web Mercator's world pixels at zoom 0: the box round them, and the
    //zoom that has it in the window less a margin)
    double x0=1e9,x1=-1e9,y0=1e9,y1=-1e9;
    for(const QPointF &p:ll)
    {
        const double x=world_x(p.y()),y=world_y(p.x());
        x0=std::min(x0,x);
        x1=std::max(x1,x);
        y0=std::min(y0,y);
        y1=std::max(y1,y);
    }
    const double margin=70;
    const double w=std::max(50.0,width()-2*margin),h=std::max(50.0,height()-2*margin);
    int z=max_zoom_fit;
    if((x1>x0)||(y1>y0))
    {
        const double s=std::min((x1>x0)?w/(x1-x0):1e12,(y1>y0)?h/(y1-y0):1e12);
        z=qBound(min_zoom,(int)std::floor(std::log2(s)),max_zoom_fit);
    }
    cx=(x0+x1)/2;
    cy=(y0+y1)/2;
    zoom=qBound(min_zoom,z,max_zoom);
    save_view();
    refresh();
}

void MapView::zoom_about(QPointF at,int dz)
{
    //(the place under the mouse stays under it)
    double lat,lon;
    from_screen(at,lat,lon);
    const int old=zoom;
    zoom=qBound(min_zoom,zoom+dz,max_zoom);
    if(zoom==old)return;
    const double s=std::pow(2.0,zoom);
    cx=world_x(lon)-(at.x()-width()/2.0)/s;
    cy=world_y(lat)-(at.y()-height()/2.0)/s;
    save_view();
    refresh();
}

void MapView::zoom_by(int dz)
{
    zoom_about(QPointF(width()/2.0,height()/2.0),dz);
}

QColor MapView::mode_colour(int mode)
{
    return look::mode_colour(mode);
}

void MapView::set_base(const Base &b)
{
    //(the same as it was: nothing drawn again, a snapshot a second)
    auto eq=[](double x,double y){return (x==y)||(std::isnan(x)&&std::isnan(y));};
    auto same_pl=[&eq](const MapDatum::Placed &x,const MapDatum::Placed &y)
    {
        return eq(x.lat,y.lat)&&eq(x.lon,y.lon)&&eq(x.h,y.h)&&(x.frame==y.frame)&&(x.in_datum==y.in_datum)&&(x.moved==y.moved)&&
               (x.note==y.note)&&(x.base==y.base);
    };
    if((b.have==base_.have)&&(b.name==base_.name)&&(b.id==base_.id)&&(b.antenna==base_.antenna)&&(b.datum==base_.datum)&&
       eq(b.lat,base_.lat)&&eq(b.lon,base_.lon)&&eq(b.h,base_.h)&&eq(b.mjd,base_.mjd)&&same_pl(b.pl,base_.pl)&&same_pl(b.shown,base_.shown))return;
    base_=b;
    if(!b.have)base_chosen=false;
    refresh();
}

void MapView::set_ext(bool have,double lat,double lon,int mode,const QString &name)
{
    if((have==have_ext)&&(lat==ext_lat)&&(lon==ext_lon)&&(mode==ext_mode)&&(name==ext_name))return;
    have_ext=have;
    ext_lat=lat;
    ext_lon=lon;
    ext_mode=mode;
    ext_name=name;
    refresh();
}

void MapView::set_current(bool have,double lat,double lon,double drms,int mode,double h_msl)
{
    have_cur=have;
    cur_h=h_msl;
    cur_mode=mode;
    cur_lat=lat;
    cur_lon=lon;
    cur_drms=drms;
    if(have&&follow)
    {
        //(kept in the middle third)
        const QPointF p=to_screen(lat,lon);
        if((p.x()<width()/3.0)||(p.x()>width()*2/3.0)||(p.y()<height()/3.0)||(p.y()>height()*2/3.0))centre_on(lat,lon);
    }
    update();
}

void MapView::set_median(bool show,double lat,double lon,double r95)
{
    show_median=show;
    med_lat=lat;
    med_lon=lon;
    med_r95=r95;
    refresh();
}

void MapView::set_reference(const QString &id)
{
    ref_id=id;
    refresh();
}

void MapView::place_points()
{
    placed.clear();
    cmp.clear();
    own_datum.clear();
    if(survey)
    {
        const MapDatum *d=MapDatum::shared();
        placed.reserve(survey->size());
        cmp.reserve(survey->size());
        for(const SurveyPoint &sp:*survey)
        {
            const MapDatum::Display sd=d->shown(sp),cd=d->comparison();
            cmp.push_back(d->place(sp,cd));
            //(drawn in the default's datum: the same; a choice of its own, or
            //each at its own epoch, where that puts it)
            const bool same=(sd==cd)||((sd==MapDatum::ShowNztm2000)&&(cd==MapDatum::ShowNzgd2000))||
                            ((cd==MapDatum::ShowNztm2000)&&(sd==MapDatum::ShowNzgd2000));
            placed.push_back(same?cmp.back():d->place(sp,sd));
            own_datum.push_back(!sp.show_datum.isEmpty()&&!same);
        }
    }
    refresh();
}

QPointF MapView::point_ll(int i) const
{
    if((i>=0)&&(i<placed.size()))return QPointF(placed[i].lat,placed[i].lon);
    //(not placed yet: where it says it is)
    if(survey&&(i>=0)&&(i<survey->size()))return QPointF(survey->at(i).lat,survey->at(i).lon);
    return QPointF(qQNaN(),qQNaN());
}

const MapDatum::Placed &MapView::point_placed(int i) const
{
    static const MapDatum::Placed none;
    return ((i>=0)&&(i<placed.size()))?placed[i]:none;
}

QPointF MapView::cmp_ll(int i) const
{
    if((i>=0)&&(i<cmp.size()))return QPointF(cmp[i].lat,cmp[i].lon);
    return point_ll(i);
}

const MapDatum::Placed &MapView::cmp_placed(int i) const
{
    return ((i>=0)&&(i<cmp.size()))?cmp[i]:point_placed(i);
}

void MapView::set_ppp(bool have,double lat,double lon,double sigma_e,double sigma_n,const QString &label,
                      double h,const MapDatum::Placed *pl)
{
    have_ppp=have;
    ppp_lat=lat;
    ppp_lon=lon;
    ppp_se=sigma_e;
    ppp_sn=sigma_n;
    ppp_label=label;
    ppp_h=h;
    //(how it got into the map's datum, for the tape measure snapped to it;
    //given none, where it's drawn is taken to be in it)
    if(pl)ppp_pl=*pl;
    else
    {
        ppp_pl=MapDatum::Placed();
        ppp_pl.lat=lat;
        ppp_pl.lon=lon;
        ppp_pl.h=h;
        ppp_pl.frame=MapDatum::Itrf2020;
        ppp_pl.in_datum=true;
    }
    refresh();
}

void MapView::clear_ppp()
{
    if(!have_ppp)return;
    have_ppp=false;
    refresh();
}

void MapView::set_follow(bool f)
{
    follow=f;
    if(f&&have_cur)centre_on(cur_lat,cur_lon);
}

void MapView::start_drop_mode()
{
    set_measuring(false);
    set_routing(false);
    drop_mode=true;
    setCursor(Qt::CrossCursor);
    setFocus();
    update();
}

void MapView::set_measuring(bool on)
{
    if(on==measure_mode)return;
    measure_mode=on;
    tape.clear();
    tape_done=false;
    have_hover=false;
    if(on)
    {
        set_routing(false);
        drop_mode=false;
        setCursor(Qt::CrossCursor);
        //(the mouse followed for the line to it; the keys for Esc and Backspace)
        setMouseTracking(true);
        setFocus();
    }
    else
    {
        unsetCursor();
        setMouseTracking(false);
    }
    update();
    emit measuring_changed(on);
}

void MapView::click_through(const QStringList &places)
{
    set_measuring(true);
    QPointF last_at(-1,-1);
    for(QString pl:places)
    {
        pl=pl.trimmed();
        const bool move=pl.startsWith('~');
        if(move)pl=pl.mid(1).trimmed();
        QPointF at(-1,-1);
        Qt::MouseButton b=Qt::LeftButton;
        if((pl=="end")&&(last_at.x()>=0))
        {
            //(a double click: press, release, double click, release)
            const QPointF g=mapToGlobal(last_at);
            QMouseEvent d(QEvent::MouseButtonDblClick,last_at,g,b,b,Qt::NoModifier);
            QApplication::sendEvent(this,&d);
            QMouseEvent r(QEvent::MouseButtonRelease,last_at,g,b,Qt::NoButton,Qt::NoModifier);
            QApplication::sendEvent(this,&r);
            continue;
        }
        if(pl=="undo")
        {
            b=Qt::RightButton;
            at=QPointF(width()/2.0,height()/2.0);
        }
        else if(pl=="here")at=to_screen(cur_lat,cur_lon)+QPointF(2,2);
        else if((pl=="ppp")&&have_ppp)at=to_screen(ppp_lat,ppp_lon)+QPointF(2,2);
        else if((pl=="base")&&base_.have)at=base_screen()+QPointF(1,1);
        //(a LINZ mark drawn: mark:CODE)
        else if(pl.startsWith("mark:")&&gm)
        {
            const QPointF q=mark_screen(gm->find(pl.mid(5)));
            if(q.x()>=0)at=q+QPointF(1,1);
        }
        else if(survey)
        {
            for(int i=0;i<survey->size();i++)if(survey->at(i).name==pl)at=to_screen(point_ll(i).x(),point_ll(i).y())+QPointF(2,-19);
        }
        if(at.x()<0)
        {
            const QStringList ll=pl.split(',');
            if(ll.size()==2)at=to_screen(ll[0].toDouble(),ll[1].toDouble());
        }
        if(at.x()<0)continue;
        const QPointF g=mapToGlobal(at);
        if(move)
        {
            QMouseEvent m(QEvent::MouseMove,at,g,Qt::NoButton,Qt::NoButton,Qt::NoModifier);
            QApplication::sendEvent(this,&m);
            continue;
        }
        QMouseEvent p(QEvent::MouseButtonPress,at,g,b,b,Qt::NoModifier);
        QApplication::sendEvent(this,&p);
        QMouseEvent r(QEvent::MouseButtonRelease,at,g,b,Qt::NoButton,Qt::NoModifier);
        QApplication::sendEvent(this,&r);
        if(b==Qt::LeftButton)last_at=at;
    }
}

void MapView::click_at(double lat,double lon)
{
    const QPointF at=to_screen(lat,lon),g=mapToGlobal(at);
    QMouseEvent p(QEvent::MouseButtonPress,at,g,Qt::LeftButton,Qt::LeftButton,Qt::NoModifier);
    QApplication::sendEvent(this,&p);
    QMouseEvent r(QEvent::MouseButtonRelease,at,g,Qt::LeftButton,Qt::NoButton,Qt::NoModifier);
    QApplication::sendEvent(this,&r);
}

void MapView::route_click(const QString &what)
{
    static QPointF last_at(-1,-1);
    QPointF at(-1,-1);
    if(what=="esc")
    {
        QKeyEvent k(QEvent::KeyPress,Qt::Key_Escape,Qt::NoModifier);
        QApplication::sendEvent(this,&k);
        return;
    }
    if(what=="undo")
    {
        const QPointF c(width()/2.0,height()/2.0);
        QMouseEvent p(QEvent::MouseButtonPress,c,mapToGlobal(c),Qt::RightButton,Qt::RightButton,Qt::NoModifier);
        QApplication::sendEvent(this,&p);
        QMouseEvent r(QEvent::MouseButtonRelease,c,mapToGlobal(c),Qt::RightButton,Qt::NoButton,Qt::NoModifier);
        QApplication::sendEvent(this,&r);
        return;
    }
    if(what.startsWith('~'))
    {
        const QStringList v=what.mid(1).split(',');
        if(v.size()!=2)return;
        const QPointF m=to_screen(v[0].toDouble(),v[1].toDouble());
        QMouseEvent e(QEvent::MouseMove,m,mapToGlobal(m),Qt::NoButton,Qt::NoButton,Qt::NoModifier);
        QApplication::sendEvent(this,&e);
        return;
    }
    if((what=="end")&&(last_at.x()>=0))
    {
        QMouseEvent d(QEvent::MouseButtonDblClick,last_at,mapToGlobal(last_at),Qt::LeftButton,Qt::LeftButton,Qt::NoModifier);
        QApplication::sendEvent(this,&d);
        QMouseEvent r(QEvent::MouseButtonRelease,last_at,mapToGlobal(last_at),Qt::LeftButton,Qt::NoButton,Qt::NoModifier);
        QApplication::sendEvent(this,&r);
        return;
    }
    if(survey)for(int i=0;i<survey->size();i++)if(survey->at(i).name==what)at=to_screen(point_ll(i).x(),point_ll(i).y())+QPointF(1,-19);
    if(at.x()<0)
    {
        const QStringList v=what.split(',');
        if(v.size()!=2)return;
        at=to_screen(v[0].toDouble(),v[1].toDouble());
    }
    QMouseEvent p(QEvent::MouseButtonPress,at,mapToGlobal(at),Qt::LeftButton,Qt::LeftButton,Qt::NoModifier);
    QApplication::sendEvent(this,&p);
    QMouseEvent r(QEvent::MouseButtonRelease,at,mapToGlobal(at),Qt::LeftButton,Qt::NoButton,Qt::NoModifier);
    QApplication::sendEvent(this,&r);
    last_at=at;
}

void MapView::drag_to(const QString &name,double lat,double lon)
{
    if(!survey)return;
    for(int i=0;i<survey->size();i++)if(survey->at(i).name==name)
    {
        //(by its head, 19 pixels above its point, in a few steps)
        const QPointF from=to_screen(point_ll(i).x(),point_ll(i).y())+QPointF(1,-19),to=to_screen(lat,lon)+QPointF(1,-19);
        QMouseEvent p(QEvent::MouseButtonPress,from,mapToGlobal(from),Qt::LeftButton,Qt::LeftButton,Qt::NoModifier);
        QApplication::sendEvent(this,&p);
        for(int k=1;k<=5;k++)
        {
            const QPointF at=from+(to-from)*(k/5.0);
            QMouseEvent m(QEvent::MouseMove,at,mapToGlobal(at),Qt::NoButton,Qt::LeftButton,Qt::NoModifier);
            QApplication::sendEvent(this,&m);
        }
        QMouseEvent r(QEvent::MouseButtonRelease,to,mapToGlobal(to),Qt::LeftButton,Qt::NoButton,Qt::NoModifier);
        QApplication::sendEvent(this,&r);
        return;
    }
}

void MapView::set_routing(bool on)
{
    if(on==route_mode)return;
    if(on)
    {
        set_measuring(false);
        drop_mode=false;
        route_mode=true;
        route_new.clear();
        route_drops.clear();
        have_hover=false;
        setCursor(Qt::CrossCursor);
        setMouseTracking(true);
        setFocus();
    }
    else
    {
        //(made if it has two points; else no route, and what was dropped for it goes)
        const QStringList rows=route_new,drops=route_drops;
        route_mode=false;
        route_new.clear();
        route_drops.clear();
        unsetCursor();
        setMouseTracking(false);
        if(rows.size()>=2)emit route_finished(rows,drops);
        else if(!drops.isEmpty())emit route_cancelled(drops);
    }
    update();
    emit routing_changed(on);
}

void MapView::cancel_route()
{
    if(!route_mode)return;
    const QStringList drops=route_drops;
    route_new.clear();
    route_drops.clear();
    route_mode=false;
    unsetCursor();
    setMouseTracking(false);
    update();
    if(!drops.isEmpty())emit route_cancelled(drops);
    emit routing_changed(false);
}

void MapView::route_add(int row,bool dropped_for_it)
{
    if(!route_mode||!survey||(row<0)||(row>=survey->size()))return;
    const QString id=survey->at(row).id;
    //(not the same point twice in a row)
    if(!route_new.isEmpty()&&(route_new.back()==id))return;
    route_new.push_back(id);
    if(dropped_for_it&&!route_drops.contains(id))route_drops.push_back(id);
    update();
}

int MapView::row_of(const QString &id) const
{
    if(survey)for(int i=0;i<survey->size();i++)if(survey->at(i).id==id)return i;
    return -1;
}

void MapView::draw_route_making(QPainter &p)
{
    if(!survey)return;
    //its points so far, and the line on to the mouse (snapped to a point
    //if it's over one)
    //(those still there: one deleted meanwhile is left out)
    QVector<int> rows;
    for(const QString &id:route_new)if(row_of(id)>=0)rows.push_back(row_of(id));
    QPolygonF line;
    for(int r:rows)line<<to_screen(point_ll(r).x(),point_ll(r).y());
    double total=0;
    for(int k=1;k<rows.size();k++)
    {
        const QPointF a=point_ll(rows[k-1]),b=point_ll(rows[k]);
        double s,az;
        geodesy::inverse(a.x(),a.y(),b.x(),b.y(),s,az);
        total+=s;
    }
    //(what a click would add, from the first point on: the point under the
    //mouse, else a new one there. Until 2 December only from the second, so
    //the first click's wasn't clear)
    QPointF to;
    QString to_name;
    double to_s=qQNaN();
    const bool have_to=have_hover;
    if(have_to)
    {
        const int i=point_at(hover);
        double la,lo;
        if(i>=0)
        {
            la=point_ll(i).x();
            lo=point_ll(i).y();
            to_name=survey->at(i).name;
        }
        else from_screen(hover,la,lo);
        to=to_screen(la,lo);
        if(!rows.isEmpty())
        {
            double az;
            const QPointF l=point_ll(rows.back());
            geodesy::inverse(l.x(),l.y(),la,lo,to_s,az);
        }
    }
    const QRectF clip=QRectF(rect()).adjusted(-30,-30,30,30);
    p.setBrush(Qt::NoBrush);
    const QPainterPath lp=clipped_path(line,clip);
    p.setPen(QPen(QColor(255,255,255,210),6,Qt::SolidLine,Qt::RoundCap,Qt::RoundJoin));
    p.drawPath(lp);
    p.setPen(QPen(QColor(30,136,229),3,Qt::SolidLine,Qt::RoundCap,Qt::RoundJoin));
    p.drawPath(lp);
    if(std::isfinite(to_s))
    {
        p.setPen(QPen(QColor(30,136,229),2,Qt::DashLine,Qt::RoundCap));
        QPointF a=line.back(),b=to;
        if(clip_line(a,b,clip))p.drawLine(a,b);
    }
    //(an existing point: ringed in yellow, its pin's head; else where the new
    //one would go, ringed in the dropped points' colour)
    if(have_to)
    {
        p.setBrush(Qt::NoBrush);
        if(!to_name.isEmpty())
        {
            p.setPen(QPen(QColor(255,214,0),3));
            p.drawEllipse(to+QPointF(0,-19),12,12);
        }
        else
        {
            p.setPen(QPen(Qt::white,4));
            p.drawEllipse(to,8,8);
            p.setPen(QPen(look::mode_colour(6),2,Qt::DashLine));
            p.drawEllipse(to,8,8);
        }
    }
    //their numbers
    QFont bf=font();
    bf.setBold(true);
    p.setFont(bf);
    for(int k=0;k<line.size();k++)
    {
        const QPointF c=line[k]+QPointF(-16,-19);
        if(!clip.contains(c))continue;
        p.setPen(QPen(Qt::white,1.5));
        p.setBrush(QColor(30,136,229));
        p.drawEllipse(c,9,9);
        p.setPen(Qt::white);
        p.drawText(QRectF(c.x()-9,c.y()-9,18,18),Qt::AlignCenter,QString::number(k+1));
    }
    p.setFont(QFont());
    //the box at the top
    auto len=[](double m){return (m>=1000)?QString("%1 km").arg(m/1000,0,'f',2):QString("%1 m").arg(m,0,'f',(m<100)?1:0);};
    QStringList lines;
    lines<<(rows.isEmpty()?QString("<b>A route:</b> click your points in the order you'll go to them, or anywhere to drop a new one there"):
                                QString("<b>A route of %1 point%2</b>, %3 along it").arg(rows.size()).arg((rows.size()==1)?"":"s").arg(len(total)));
    if(std::isfinite(to_s))lines<<QString("to %1: %2").arg(to_name.isEmpty()?QString("here (a new point)"):to_name.toHtmlEscaped(),len(to_s));
    else if(have_to&&rows.isEmpty())lines<<QString("first: %1").arg(to_name.isEmpty()?QString("here (a new point)"):to_name.toHtmlEscaped());
    lines<<QString("<small>double click (or Enter) to make it: the Navigate tab then takes you along it &middot; right click takes the last off &middot; Esc: no route</small>");
    QTextDocument doc;
    doc.setDefaultFont(font());
    doc.setHtml("<div style='text-align:center'>"+lines.join("<br>")+"</div>");
    doc.setTextWidth(qMin(width()-40.0,640.0));
    const QSizeF ds=doc.size();
    const QRectF box(width()/2.0-ds.width()/2,8,ds.width(),ds.height());
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(227,242,253,240));
    p.drawRoundedRect(box.adjusted(-6,-2,6,2),5,5);
    p.save();
    p.translate(box.topLeft());
    doc.drawContents(&p);
    p.restore();
}

bool MapView::snap(QPointF at,TapePoint &t) const
{
    double best=13;
    bool got=false;
    auto consider=[&](double d,const TapePoint &c)
    {
        if(d<best)
        {
            best=d;
            t=c;
            got=true;
        }
    };
    if(survey)for(int i=0;i<survey->size();i++)
    {
        //(its pin's head or its point, where the map draws it; measured where
        //it's compared, in the default's datum, as the other end is: the
        //same place unless it's shown in a datum of its own)
        const SurveyPoint &sp=survey->at(i);
        const QPointF drawn=point_ll(i),ll=cmp_ll(i);
        const QPointF q=to_screen(drawn.x(),drawn.y());
        TapePoint c;
        c.lat=ll.x();
        c.lon=ll.y();
        //(its heights moved with it)
        c.pl=cmp_placed(i);
        c.clicked=false;
        const double du=c.pl.moved?c.pl.du:0.0;
        c.h_msl=sp.h_msl+du;
        c.h=c.pl.moved?c.pl.h:sp.h;
        c.name=sp.name;
        c.mode=sp.mode;
        //(its tip a little further than it is: a marker drawn at the same
        //place, the latest position's or the PPP result's, is the one a
        //click on it means; the pin's head is the pin's)
        consider(qMin(std::hypot(at.x()-q.x(),at.y()-(q.y()-19)),std::hypot(at.x()-q.x(),at.y()-q.y())+2),c);
    }
    if(have_cur)
    {
        const QPointF q=to_screen(cur_lat,cur_lon);
        TapePoint c;
        c.lat=cur_lat;
        c.lon=cur_lon;
        c.h_msl=cur_h;
        c.pl=cur_pl;
        c.clicked=false;
        c.h=cur_pl.h;
        c.name="here";
        c.mode=cur_mode;
        consider(std::hypot(at.x()-q.x(),at.y()-q.y())+1,c);
    }
    //(the PPP tab's result shown here, as a survey point: where it's drawn,
    //in the map's datum like the other end; its height above the ellipsoid
    //there; the mm a PPP result is good to, as RTK fixed's, when its sigmas
    //are centimetres)
    if(have_ppp)
    {
        //(drawn where it's shown; measured where it's compared: the same
        //place but for the default of each at its own epoch)
        const QPointF q=to_screen(ppp_lat,ppp_lon);
        const bool at_cmp=ppp_pl.in_datum&&std::isfinite(ppp_pl.lat);
        TapePoint c;
        c.lat=at_cmp?ppp_pl.lat:ppp_lat;
        c.lon=at_cmp?ppp_pl.lon:ppp_lon;
        c.h=at_cmp?ppp_pl.h:ppp_h;
        c.pl=ppp_pl;
        c.clicked=false;
        c.name=ppp_label;
        c.mode=((ppp_se<0.05)&&(ppp_sn<0.05))?4:1;
        consider(std::hypot(at.x()-q.x(),at.y()-q.y()),c);
    }
    //(the RTK base, as a survey point: where it's drawn, in the map's datum
    //like the other end; its height above the ellipsoid there; to the mm,
    //as the base sends it. A little further than it is, so a point saved
    //at it, or the latest position on it, is the one a click on that means)
    if(base_.have&&std::isfinite(base_.pl.lat)&&std::isfinite(base_.pl.lon))
    {
        const QPointF q=base_screen();
        TapePoint c;
        c.lat=base_.pl.lat;
        c.lon=base_.pl.lon;
        c.h=base_.pl.h;
        c.h_msl=std::isfinite(base_.pl.h)?base_.pl.h-heights::egm96_n(base_.pl.lat,base_.pl.lon):qQNaN();
        c.pl=base_.pl;
        c.clicked=false;
        c.name="base "+base_.name;
        c.mode=10;
        consider(std::hypot(at.x()-q.x(),at.y()-q.y())+0.5,c);
    }
    //(LINZ's marks drawn, as survey points: a little further than they
    //are, so a point or marker drawn over one is the one meant)
    for(const DrawnMark &dm:drawn_marks)
    {
        const double d=std::hypot(at.x()-dm.at.x(),at.y()-dm.at.y())+1.5;
        if(d<best)consider(d,mark_tape_point(dm.k));
    }
    return got;
}

MapView::TapePoint MapView::mark_tape_point(int k) const
{
    TapePoint c;
    if(!gm||(k<0)||(k>=gm->list().size()))return c;
    const GeodeticMark &m=gm->list().at(k);
    //(where it's compared, in the default's datum, as the other end is; its
    //heights LINZ's, moved with it: above the ellipsoid in that datum, and
    //NZVD2016's above sea level)
    const MapDatum::Placed cp=mark_placed(k,true);
    c.lat=cp.lat;
    c.lon=cp.lon;
    c.pl=cp;
    c.clicked=false;
    const double du=cp.moved?cp.du:0.0;
    c.h=std::isfinite(m.h)?cp.h:qQNaN();
    c.h_msl=m.nzvd2016+du;
    c.name="LINZ "+m.code;
    c.mode=9;
    return c;
}

MapDatum::Placed MapView::mark_placed(int k,bool for_comparison) const
{
    if(!gm||(k<0)||(k>=gm->list().size()))return MapDatum::Placed();
    QHash<int,MapDatum::Placed> &cache=for_comparison?mark_cmp:mark_conv;
    const auto it=cache.constFind(k);
    if(it!=cache.constEnd())return *it;
    //(LINZ's NZGD2000, epoch-free: as it is in NZGD2000 and NZTM2000; else
    //moved to today's date by LINZ's deformation model)
    const GeodeticMark &m=gm->list().at(k);
    const MapDatum *d=MapDatum::shared();
    const MapDatum::Placed p=d->place(MapDatum::Nzgd2000,m.lat,m.lon,m.h,MapDatum::now_mjd(),
                                      for_comparison?d->comparison():d->display());
    cache.insert(k,p);
    return p;
}

QPointF MapView::mark_screen(int k) const
{
    for(const DrawnMark &dm:drawn_marks)if(dm.k==k)return dm.at;
    return QPointF(-1,-1);
}

int MapView::mark_at(QPointF at) const
{
    int best=-1;
    double bd=9;
    for(const DrawnMark &dm:drawn_marks)
    {
        const double d=std::hypot(at.x()-dm.at.x(),at.y()-dm.at.y());
        if(d<bd)
        {
            bd=d;
            best=dm.k;
        }
    }
    return best;
}

void MapView::tape_from_mark(int k)
{
    if(!gm||(k<0)||(k>=gm->list().size()))return;
    set_measuring(true);
    tape.clear();
    tape_done=false;
    tape.push_back(mark_tape_point(k));
    update();
}

void MapView::click_mark(const QString &code)
{
    if(!gm)return;
    const QPointF at=mark_screen(gm->find(code));
    if(at.x()<0)return;
    const QPointF g=mapToGlobal(at);
    QMouseEvent p(QEvent::MouseButtonPress,at,g,Qt::LeftButton,Qt::LeftButton,Qt::NoModifier);
    QApplication::sendEvent(this,&p);
    QMouseEvent r(QEvent::MouseButtonRelease,at,g,Qt::LeftButton,Qt::NoButton,Qt::NoModifier);
    QApplication::sendEvent(this,&r);
}

void MapView::draw_marks(QPainter &p)
{
    const int was_drawn=drawn_marks.size(),was_there=marks_in_view;
    const bool was_cut=marks_cut;
    drawn_marks.clear();
    marks_in_view=0;
    marks_cut=false;
    if(!gm||!show_marks||!gm->loaded())
    {
        if((was_drawn!=0)||(was_there!=0))emit marks_painted();
        return;
    }
    const double s=std::pow(2.0,zoom),w=width(),h=height();
    //(those in the window and a margin: the grid they're kept in, then each)
    double la0,lo0,la1,lo1;
    from_screen(QPointF(-24,h+24),la0,lo0);
    from_screen(QPointF(w+24,-24),la1,lo1);
    QVector<int> cand;
    gm->in_box(la0,lo0,la1,lo1,cand);
    //(drawn where they are in the map's datum: in NZGD2000 (and NZTM2000)
    //as LINZ has them; in another, moved by the deformation model, which
    //shows from zoom 15 (a pixel there is 3 m, the move a metre or two))
    const MapDatum::Display disp=MapDatum::shared()->display();
    const bool exact=(zoom>=15)&&(disp!=MapDatum::ShowNzgd2000)&&(disp!=MapDatum::ShowNztm2000);
    const QVector<GeodeticMark> &ms=gm->list();
    const QVector<QPointF> &wp=gm->world();
    const QVector<GeodeticMarks::Look> &looks=gm->looks();
    //(the better first: in good condition, the lowest order, a beacon)
    auto rank=[&](int k){return looks[k].rank;};
    //(thinned until close in: the best of those in each few pixels)
    const int cell=(zoom>=17)?0:((zoom>=12)?14:20);
    const int cols=cell?(int)(w/cell)+5:0,rows=cell?(int)(h/cell)+5:0;
    QVector<int> best(cols*rows,-1);
    QVector<QPointF> best_at(cols*rows);
    QVector<DrawnMark> all;
    const QRectF in_view=QRectF(rect()).adjusted(-12,-12,12,12);
    //(a mark more than this far outside isn't brought in by the model's few
    //metres: not converted)
    const QRectF near_view=in_view.adjusted(-64,-64,64,64);
    for(int k:cand)
    {
        QPointF q=QPointF(w/2.0+(wp[k].x()-cx)*s,h/2.0+(wp[k].y()-cy)*s);
        if(exact&&near_view.contains(q))
        {
            const MapDatum::Placed pl=mark_placed(k,false);
            q=QPointF(w/2.0+(Track::world_x(pl.lon)-cx)*s,h/2.0+(Track::world_y(pl.lat)-cy)*s);
        }
        if(!in_view.contains(q))continue;
        marks_in_view++;
        if(!cell)
        {
            all.push_back({k,q});
            continue;
        }
        const int c=qBound(0,(int)((q.x()+24)/cell),cols-1)+qBound(0,(int)((q.y()+24)/cell),rows-1)*cols;
        if((best[c]<0)||(rank(k)<rank(best[c])))
        {
            best[c]=k;
            best_at[c]=q;
        }
    }
    if(cell)for(int c=0;c<best.size();c++)if(best[c]>=0)all.push_back({best[c],best_at[c]});
    //(never more than the track's budget: the best of them)
    std::sort(all.begin(),all.end(),[&](const DrawnMark &a,const DrawnMark &b){return rank(a.k)<rank(b.k);});
    if(all.size()>draw_budget)
    {
        all.resize(draw_budget);
        marks_cut=true;
    }
    drawn_marks=all;
    //(drawn the worse first, so the better are on top)
    const double r=(zoom<10)?3.2:((zoom<14)?4.2:5.6);
    const bool labels=(zoom>=15)||(all.size()<=40);
    QFont lf=font();
    lf.setPointSizeF(lf.pointSizeF()*0.85);
    const QFontMetricsF fm(lf);
    for(int i=all.size()-1;i>=0;i--)
    {
        const GeodeticMark &m=ms[all[i].k];
        const GeodeticMarks::Look &lk=looks[all[i].k];
        const QPointF q=all[i].at;
        const bool bad=(lk.health==GeodeticMark::Bad),warn=(lk.health==GeodeticMark::Warn);
        const int order=m.order_rank();
        const QColor fill=bad?QColor(189,189,189):marks::order_colour(order);
        p.setPen(QPen(bad?QColor(117,117,117):(warn?QColor(239,108,0):Qt::white),warn?1.8:1.3));
        p.setBrush(fill);
        //(order 0, a PositioNZ station: a square; a beacon (a trig): a
        //triangle; else a circle)
        if(order==0)p.drawRect(QRectF(q.x()-r,q.y()-r,2*r,2*r));
        else if(lk.beacon)
        {
            QPolygonF tri;
            tri<<q+QPointF(0,-r*1.25)<<q+QPointF(r*1.1,r*0.75)<<q+QPointF(-r*1.1,r*0.75);
            p.drawPolygon(tri);
        }
        else p.drawEllipse(q,r,r);
        //(in bad condition: crossed out, as well as grey)
        if(bad)
        {
            p.setPen(QPen(QColor(97,97,97),1.2));
            p.drawLine(q+QPointF(-r*0.7,-r*0.7),q+QPointF(r*0.7,r*0.7));
            p.drawLine(q+QPointF(-r*0.7,r*0.7),q+QPointF(r*0.7,-r*0.7));
        }
        if(all[i].k==chosen_mark)
        {
            p.setPen(QPen(QColor(30,136,229),2.5));
            p.setBrush(Qt::NoBrush);
            p.drawEllipse(q,r+5,r+5);
        }
        if(labels)
        {
            p.setFont(lf);
            const QRectF tr(q.x()+r+3,q.y()-fm.height()/2,fm.horizontalAdvance(m.code)+4,fm.height());
            p.setPen(QColor(255,255,255,220));
            for(int dx=-1;dx<=1;dx++)for(int dy=-1;dy<=1;dy++)if(dx||dy)p.drawText(tr.translated(dx,dy),Qt::AlignLeft|Qt::AlignVCenter,m.code);
            p.setPen(bad?QColor(117,117,117):QColor(136,14,79));
            p.drawText(tr,Qt::AlignLeft|Qt::AlignVCenter,m.code);
            p.setFont(QFont());
        }
    }
    if((drawn_marks.size()!=was_drawn)||(marks_in_view!=was_there)||(marks_cut!=was_cut))emit marks_painted();
}

//(how far up from one of the tape's points to the next: above the
//ellipsoid when both have it, in the map's datum (heights above sea level
//can be different geoids': the receiver's EGM96, NZVD2016 a PPP point's);
//else above sea level)
static double tape_up(double h_a,double msl_a,double h_b,double msl_b)
{
    return std::isfinite(h_a-h_b)?h_b-h_a:msl_b-msl_a;
}

//a length as it's worth showing: km past a kilometre, else m to dp decimals
static QString length_text(double m,int dp)
{
    if(m>=1000)return QString("%1 km").arg(m/1000,0,'f',qMax(3,dp));
    return QString("%1 m").arg(m,0,'f',dp);
}

void MapView::draw_tape(QPainter &p)
{
    //the points and where the mouse is (snapped, if it's near something)
    QVector<TapePoint> pts_=tape;
    TapePoint hv;
    const bool rubber=have_hover&&!tape.isEmpty()&&!tape_done;
    if(have_hover)
    {
        if(!snap(hover,hv))from_screen(hover,hv.lat,hv.lon);
        if(rubber)pts_.push_back(hv);
    }
    //(as many decimals as can be seen at this zoom; to the mm between RTK fixed points)
    const double mpp=metres_per_pixel();
    const int zoom_dp=(mpp<0.02)?3:((mpp<0.2)?2:((mpp<2)?1:0));
    //(RTK fixed points', PPP results', design points', LINZ's marks' and the RTK base's positions are good to the mm)
    auto precise=[](int m){return (m==4)||(m==7)||(m==8)||(m==9)||(m==10);};
    auto seg_dp=[&](const TapePoint &a,const TapePoint &b){return (!a.name.isEmpty()&&!b.name.isEmpty()&&precise(a.mode)&&precise(b.mode))?3:zoom_dp;};
    QVector<double> len;
    double total=0;
    for(int i=1;i<pts_.size();i++)
    {
        double s,az;
        geodesy::inverse(pts_[i-1].lat,pts_[i-1].lon,pts_[i].lat,pts_[i].lon,s,az);
        len.push_back(s);
        total+=s;
    }
    QFont bf=p.font();
    bf.setBold(true);
    p.setFont(bf);
    const QFontMetricsF fm(bf);
    auto halo_text=[&](const QPointF &at,const QString &t)
    {
        const QRectF r(at.x()-fm.horizontalAdvance(t)/2-2,at.y()-fm.height()/2,fm.horizontalAdvance(t)+4,fm.height());
        p.setPen(QColor(255,255,255,230));
        for(int dx=-1;dx<=1;dx++)for(int dy=-1;dy<=1;dy++)if(dx||dy)p.drawText(r.translated(dx,dy),Qt::AlignCenter,t);
        p.setPen(QColor(33,33,33));
        p.drawText(r,Qt::AlignCenter,t);
    };
    if(!pts_.isEmpty())
    {
        //the line: white under black, the part to the mouse dashed
        QPolygonF line;
        for(const TapePoint &t:pts_)line<<to_screen(t.lat,t.lon);
        const QRectF clip=QRectF(rect()).adjusted(-30,-30,30,30);
        p.setBrush(Qt::NoBrush);
        p.setPen(QPen(QColor(255,255,255,210),5,Qt::SolidLine,Qt::RoundCap,Qt::RoundJoin));
        p.drawPath(clipped_path(line,clip));
        const int fixed_n=rubber?line.size()-1:line.size();
        p.setPen(QPen(QColor(33,33,33),2.2,Qt::SolidLine,Qt::RoundCap,Qt::RoundJoin));
        p.drawPath(clipped_path(QPolygonF(line.mid(0,fixed_n)),clip));
        if(rubber)
        {
            p.setPen(QPen(QColor(33,33,33),2,Qt::DashLine,Qt::RoundCap));
            QPointF a=line[line.size()-2],b=line.back();
            if(clip_line(a,b,clip))p.drawLine(a,b);
        }
        //each part's length at its middle (on the screen)
        for(int i=1;i<line.size();i++)
        {
            QPointF a=line[i-1],b=line[i];
            if((QLineF(a,b).length()>40)&&clip_line(a,b,QRectF(rect()).adjusted(20,20,-20,-20)))halo_text((a+b)/2,length_text(len[i-1],seg_dp(pts_[i-1],pts_[i])));
        }
        //the points: snapped ones bigger
        for(int i=0;i<fixed_n;i++)
        {
            if(!clip.contains(line[i]))continue;
            const bool sn=!pts_[i].name.isEmpty();
            p.setPen(QPen(QColor(33,33,33),1.5));
            p.setBrush(sn?QColor(255,214,0):Qt::white);
            p.drawEllipse(line[i],sn?5.5:4,sn?5.5:4);
        }
    }
    //(what the mouse would snap to: ringed)
    if(have_hover&&!tape_done&&!hv.name.isEmpty())
    {
        p.setPen(QPen(QColor(255,214,0),3));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(to_screen(hv.lat,hv.lon),9,9);
    }
    p.setFont(QFont());
    //the box at the top: the total, the last part, what to do
    QStringList lines;
    if(tape.size()>=2)
    {
        const int n=tape.size()-1;
        bool all_sn=true;
        for(const TapePoint &t:tape)all_sn&=(!t.name.isEmpty()&&precise(t.mode));
        QString l=QString("<b>%1</b> in all").arg(length_text(rubber?total-len.back():total,all_sn?3:zoom_dp));
        if(n>1)l+=QString(", %1 parts").arg(n);
        const TapePoint &a=tape[n-1],&b=tape[n];
        double s,az;
        geodesy::inverse(a.lat,a.lon,b.lat,b.lon,s,az);
        l+=QString("; the last %1 towards %2&deg; (%3)").arg(length_text(s,seg_dp(a,b))).arg(az,0,'f',0).arg(compass_point(az));
        //(split east and north too, the user 9 Dec: "add the east/north/up split")
        const int sdp=(seg_dp(a,b)==3)?3:2;
        auto sgn=[sdp](double m){return QString("%1%2 m").arg((m<0)?"-":"+").arg(std::fabs(m),0,'f',sdp);};
        const double azr=az*M_PI/180;
        l+=QString(": east %1, north %2").arg(sgn(s*std::sin(azr)),sgn(s*std::cos(azr)));
        const double up=tape_up(a.h,a.h_msl,b.h,b.h_msl);
        if(std::isfinite(up))l+=QString(", up %1").arg(sgn(up));
        lines<<l;
        //(with every point's height: along the slope too)
        bool hs=true;
        for(int i=1;i<tape.size();i++)hs&=std::isfinite(tape_up(tape[i-1].h,tape[i-1].h_msl,tape[i].h,tape[i].h_msl));
        if(hs&&n>=1)
        {
            double t3=0,rise=0;
            for(int i=1;i<tape.size();i++)
            {
                double s2,az2;
                geodesy::inverse(tape[i-1].lat,tape[i-1].lon,tape[i].lat,tape[i].lon,s2,az2);
                const double u2=tape_up(tape[i-1].h,tape[i-1].h_msl,tape[i].h,tape[i].h_msl);
                t3+=std::hypot(s2,u2);
                rise+=u2;
            }
            lines<<QString("along the slope %1, from the first to the last up %2 m").arg(length_text(t3,all_sn?3:zoom_dp)).arg(rise,0,'f',all_sn?3:2);
        }
        //(its points in the map's datum, each from its own: the tape is in
        //one datum. One that couldn't be put in it (no model, its datum not
        //known), beside one that was: said, the metre between them in it)
        QString why;
        for(int i=1;i<tape.size()&&why.isEmpty();i++)
            for(int j=0;j<i&&why.isEmpty();j++)
                if(!tape[j].clicked&&!tape[i].clicked)why=MapDatum::apart_why(tape[j].pl,tape[i].pl);
        if(!why.isEmpty())lines<<QString("<span style='color:#c62828'>its points aren't all in %1 (%2): about a metre out</span>")
                                 .arg(MapDatum::shared()->display_name(MapDatum::shared()->comparison()),why.toHtmlEscaped());
    }
    if(rubber)
    {
        double s,az;
        geodesy::inverse(tape.back().lat,tape.back().lon,hv.lat,hv.lon,s,az);
        lines<<QString("to %1: %2 towards %3&deg; (%4), %5 in all").arg(hv.name.isEmpty()?QString("the mouse"):hv.name.toHtmlEscaped(),length_text(s,seg_dp(tape.back(),hv)))
                   .arg(az,0,'f',0).arg(compass_point(az),length_text(total,zoom_dp));
    }
    if(tape_done)lines<<QString("<small>finished &middot; click to start another &middot; right click takes the last point off and goes on &middot; Esc ends the tape measure</small>");
    else lines<<QString("<small>%1 &middot; it snaps to your points, LINZ's marks, the RTK base and the latest position &middot; double click ends the line &middot; right click takes the last off &middot; Esc ends it</small>")
                 .arg(tape.isEmpty()?QString("Tape measure: click where it starts"):QString("click to go on"));
    QTextDocument doc;
    doc.setDefaultFont(font());
    doc.setHtml("<div style='text-align:center'>"+lines.join("<br>")+"</div>");
    doc.setTextWidth(qMin(width()-40.0,640.0));
    const QSizeF ds=doc.size();
    const QRectF box(width()/2.0-ds.width()/2,8,ds.width(),ds.height());
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(255,248,200,235));
    p.drawRoundedRect(box.adjusted(-6,-2,6,2),5,5);
    p.save();
    p.translate(box.topLeft());
    doc.drawContents(&p);
    p.restore();
}

//(a tile magnified to dst, its part on the screen alone: closer in than the
//tiles go, one's 131072 pixels across)
static void draw_part(QPainter &p,const QRectF &dst,const QPixmap &pm,const QRectF &src)
{
    const QRectF vis=dst&QRectF(p.viewport());
    if(vis.isEmpty())return;
    const double kx=src.width()/dst.width(),ky=src.height()/dst.height();
    const QRectF s(src.x()+(vis.x()-dst.x())*kx,src.y()+(vis.y()-dst.y())*ky,vis.width()*kx,vis.height()*ky);
    p.drawPixmap(vis,pm,s);
}

void MapView::paintEvent(QPaintEvent *)
{
    //(the tiles, track and overlays change at the snapshot rate: they're
    //painted into a cache when they do. The latest position changes at the
    //fix rate (--fix-rate): it alone (with the line to the waypoint, the tape)
    //is painted over the cache, so a position a tenth of a second costs a
    //blit and a marker, not the whole map)
    const qreal dpr=devicePixelRatioF();
    const QSize px(qRound(width()*dpr),qRound(height()*dpr));
    if(base_dirty||(base_cache.size()!=px)||(base_cache.devicePixelRatio()!=dpr))
    {
        if(base_cache.size()!=px)base_cache=QImage(px,QImage::Format_RGB32);
        base_cache.setDevicePixelRatio(dpr);
        {
            QPainter bp(&base_cache);
            paint_tiles(bp);
        }
        //the track: drawn into the picture's pixels, the newest of it up to
        //the budget (trackdraw.h)
        drawn=TrackDrawn();
        if(pts&&show_track&&!pts->isEmpty())
        {
            TrackView v;
            v.cx=cx;
            v.cy=cy;
            v.scale=std::pow(2.0,zoom);
            v.w=width();
            v.h=height();
            //(each fix a dot, closer in)
            v.dots=(zoom>=16);
            drawn=track_painter.draw(base_cache,*pts,v,draw_budget,&MapView::mode_colour);
        }
        {
            QPainter bp(&base_cache);
            paint_overlays(bp);
        }
        base_dirty=false;
    }
    QPainter p(this);
    p.drawImage(0,0,base_cache);
    paint_live(p);
}

void MapView::paint_tiles(QPainter &p)
{
    p.fillRect(rect(),QColor(220,225,230));
    //the tiles on the screen (closer in than the tiles go, magnified)
    const double s=std::pow(2.0,zoom);
    const int tz=qMin(zoom,tile_max_zoom());
    const int n=1<<tz;
    const double ts=256.0*std::pow(2.0,zoom-tz);
    //(whole pixels, so there are no seams between the tiles)
    const double left=std::round(cx*s-width()/2.0),top=std::round(cy*s-height()/2.0);
    const int tx0=(int)std::floor(left/ts),ty0=(int)std::floor(top/ts);
    const int tx1=(int)std::floor((left+width())/ts),ty1=(int)std::floor((top+height())/ts);
    const double mid_x=(left+width()/2.0)/ts-0.5,mid_y=(top+height()/2.0)/ts-0.5;
    wanted.clear();
    p.setRenderHint(QPainter::SmoothPixmapTransform,zoom>tz);
    for(int ty=ty0;ty<=ty1;ty++)
    {
        if((ty<0)||(ty>=n))continue;
        for(int tx=tx0;tx<=tx1;tx++)
        {
            const int wx=((tx%n)+n)%n;
            const QRectF dst(tx*ts-left,ty*ts-top,ts,ts);
            QPixmap pm=tile(tz,wx,ty,std::hypot(tx-mid_x,ty-mid_y));
            if(!pm.isNull())
            {
                draw_part(p,dst,pm,QRectF(0,0,pm.width(),pm.height()));
                continue;
            }
            //(not here yet: a tile from further out, magnified, if that's here)
            for(int up=1;(up<=4)&&(tz-up>=0);up++)
            {
                const int f=1<<up;
                QPixmap *pp=tiles.object(key(tz-up,wx/f,ty/f));
                if(!pp)continue;
                const double sub=pp->width()/(double)f;
                p.setRenderHint(QPainter::SmoothPixmapTransform,true);
                draw_part(p,dst,*pp,QRectF((wx%f)*sub,(ty%f)*sub,sub,sub));
                p.setRenderHint(QPainter::SmoothPixmapTransform,zoom>tz);
                break;
            }
        }
    }
    pump();
}

void MapView::paint_overlays(QPainter &p)
{
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF clip=QRectF(rect()).adjusted(-30,-30,30,30);
    //(the track's drawn under these, in paintEvent)
    //the PPP tab's solution: a marker, its 1-sigma ellipse (east and north)
    //and its name. A right click on it clears it; so does the next run
    if(have_ppp)
    {
        const QPointF q=to_screen(ppp_lat,ppp_lon);
        if(rect().adjusted(-80,-40,260,40).contains(q.toPoint()))
        {
            const double mpp=metres_per_pixel();
            const double rx=qMax(ppp_se/mpp,1.5),ry=qMax(ppp_sn/mpp,1.5);
            p.setPen(QPen(QColor(21,101,192,200),1.4,Qt::DashLine));
            p.setBrush(QColor(21,101,192,40));
            p.drawEllipse(q,rx,ry);
            p.setPen(QPen(Qt::white,2));
            p.setBrush(QColor(21,101,192));
            p.drawEllipse(q,5.5,5.5);
            p.setPen(QPen(QColor(21,101,192),1.6));
            p.drawLine(q+QPointF(-10,0),q+QPointF(10,0));
            p.drawLine(q+QPointF(0,-10),q+QPointF(0,10));
            QFont bf=p.font();
            bf.setBold(true);
            p.setFont(bf);
            //(as wide as its label, which says its datum and date)
            const QRectF tr(q.x()+11,q.y()-9,QFontMetricsF(bf).horizontalAdvance(ppp_label)+8,18);
            p.setPen(QColor(255,255,255,220));
            for(int dx=-1;dx<=1;dx++)for(int dy=-1;dy<=1;dy++)if(dx||dy)p.drawText(tr.translated(dx,dy),Qt::AlignLeft|Qt::AlignVCenter,ppp_label);
            p.setPen(QColor(21,101,192));
            p.drawText(tr,Qt::AlignLeft|Qt::AlignVCenter,ppp_label);
            p.setFont(QFont());
        }
    }
    //the route: a line from one of its points to the next, those done grey
    //(not while another's being made)
    if(survey&&(route_rows.size()>=2)&&!route_mode&&show_route)
    {
        for(int k=1;k<route_rows.size();k++)
        {
            const int a=route_rows[k-1],b=route_rows[k];
            if((a<0)||(b<0)||(a>=survey->size())||(b>=survey->size()))continue;
            const QPointF pa=to_screen(point_ll(a).x(),point_ll(a).y()),pb=to_screen(point_ll(b).x(),point_ll(b).y());
            //(leg k ends at point k: done once that's been reached; the one
            //to the next point isn't)
            const bool done=k<route_at;
            QPointF ca=pa,cb=pb;
            if(!clip_line(ca,cb,clip))continue;
            p.setPen(QPen(QColor(255,255,255,200),5,Qt::SolidLine,Qt::RoundCap));
            p.drawLine(ca,cb);
            p.setPen(QPen(done?QColor(158,158,158):QColor(46,125,50),2.5,Qt::SolidLine,Qt::RoundCap));
            p.drawLine(ca,cb);
        }
    }
    //LINZ's geodetic marks, under the survey points (marks.h)
    draw_marks(p);
    p.setRenderHint(QPainter::Antialiasing);
    //the survey points: a pin each, its point at the place, in its mode's
    //colour, and its name
    if(survey&&!survey->isEmpty())
    {
        const double r=7.5,cy=-19;
        const double th=qRadiansToDegrees(std::acos(r/-cy));
        QPainterPath drop;
        drop.moveTo(0,0);
        drop.arcTo(QRectF(-r,cy-r,2*r,2*r),-90+th,360-2*th);
        drop.closeSubpath();
        QFont bf=p.font();
        bf.setBold(true);
        p.setFont(bf);
        const QFontMetricsF fm(bf);
        const MapDatum *md=MapDatum::shared();
        for(int i=0;i<survey->size();i++)
        {
            const SurveyPoint &sp=survey->at(i);
            const QPointF q=(i==drag_point)?to_screen(drag_lat,drag_lon):to_screen(point_ll(i).x(),point_ll(i).y());
            //(one shown in a datum of its own: a dashed line from where it's
            //compared, in the default's, a small ring there)
            const bool own=(i<own_datum.size())&&own_datum[i];
            if(own)
            {
                const QPointF c=to_screen(cmp_ll(i).x(),cmp_ll(i).y());
                QPointF a=c,b=q;
                if(clip_line(a,b,clip))
                {
                    p.setPen(QPen(QColor(55,71,79,200),1.5,Qt::DashLine));
                    p.drawLine(a,b);
                }
                if(clip.contains(c))
                {
                    p.setPen(QPen(QColor(55,71,79),1.5));
                    p.setBrush(QColor(255,255,255,160));
                    p.drawEllipse(c,4,4);
                }
            }
            if(!rect().adjusted(-40,-40,400,40).contains(q.toPoint()))continue;
            if(i==chosen)
            {
                p.setPen(QPen(QColor(30,136,229),3));
                p.setBrush(Qt::NoBrush);
                p.drawEllipse(q+QPointF(0,cy),r+6,r+6);
            }
            //(the reference, the fixes compared with it: ringed in red, and
            //its place)
            if(!ref_id.isEmpty()&&(sp.id==ref_id))
            {
                p.setPen(QPen(QColor(211,47,47),3));
                p.setBrush(Qt::NoBrush);
                p.drawEllipse(q+QPointF(0,cy),r+3,r+3);
                p.setPen(QPen(QColor(211,47,47),2));
                p.drawEllipse(q,4.5,4.5);
            }
            p.setPen(QPen(Qt::white,2));
            p.setBrush(look::mode_colour(sp.mode));
            p.drawPath(drop.translated(q));
            p.setPen(Qt::NoPen);
            p.setBrush(Qt::white);
            p.drawEllipse(q+QPointF(0,cy),2.8,2.8);
            //(its name with a white halo, so it reads on the imagery too; the
            //datum it's shown in when that's its own choice)
            const QString label=own?sp.name+" · "+md->datum_label(point_placed(i),md->shown(sp),MapDatum::epoch_of(sp)):sp.name;
            const QRectF tr(q.x()+r+3,q.y()+cy-fm.height()/2,fm.horizontalAdvance(label)+4,fm.height());
            p.setPen(QColor(255,255,255,220));
            for(int dx=-1;dx<=1;dx++)for(int dy=-1;dy<=1;dy++)if(dx||dy)p.drawText(tr.translated(dx,dy),Qt::AlignLeft|Qt::AlignVCenter,label);
            p.setPen(QColor(33,33,33));
            p.drawText(tr,Qt::AlignLeft|Qt::AlignVCenter,label);
        }
        p.setFont(QFont());
    }
    //(the made route's points numbered, beside their pins)
    if(survey&&(route_rows.size()>=2)&&!route_mode&&show_route)
    {
        QFont bf=font();
        bf.setBold(true);
        p.setFont(bf);
        for(int k=0;k<route_rows.size();k++)
        {
            const int r=route_rows[k];
            if((r<0)||(r>=survey->size()))continue;
            const QPointF c=to_screen(point_ll(r).x(),point_ll(r).y())+QPointF(-16,-19);
            if(!clip.contains(c))continue;
            p.setPen(QPen(Qt::white,1.5));
            p.setBrush((k<route_at)?QColor(158,158,158):QColor(30,136,229));
            p.drawEllipse(c,9,9);
            p.setPen(Qt::white);
            p.drawText(QRectF(c.x()-9,c.y()-9,18,18),Qt::AlignCenter,QString::number(k+1));
        }
        p.setFont(QFont());
    }
    //the input module's own position (an LC29H's): a diamond in its mode's
    //colour, under this receiver's own
    if(have_ext)
    {
        const QPointF q=to_screen(ext_lat,ext_lon);
        if(clip.contains(q))
        {
            QPolygonF d;
            d<<q+QPointF(0,-8)<<q+QPointF(8,0)<<q+QPointF(0,8)<<q+QPointF(-8,0);
            p.setPen(QPen(Qt::white,2.5));
            p.setBrush(((ext_mode==2)||(ext_mode==4)||(ext_mode==5))?mode_colour(ext_mode):fix_colour);
            p.drawPolygon(d);
            p.setPen(QColor(33,33,33));
            p.drawText(q+QPointF(11,-6),ext_name);
        }
    }
    //the RTK base station: its marker and its name
    draw_base(p);
    //the median and its 95% circle (over the latest fix: when it's still,
    //they're the same place, and the median is what matters then)
    if(show_median)
    {
        const QPointF q=to_screen(med_lat,med_lon);
        const double r=med_r95/metres_per_pixel();
        QColor c=median_colour;
        c.setAlpha(40);
        p.setPen(QPen(median_colour,2,Qt::DashLine));
        p.setBrush(c);
        draw_circle(p,q,r,rect());
        p.setPen(QPen(Qt::white,6,Qt::SolidLine,Qt::RoundCap));
        p.drawLine(q+QPointF(-10,0),q+QPointF(10,0));
        p.drawLine(q+QPointF(0,-10),q+QPointF(0,10));
        p.setPen(QPen(median_colour,3,Qt::SolidLine,Qt::RoundCap));
        p.drawLine(q+QPointF(-10,0),q+QPointF(10,0));
        p.drawLine(q+QPointF(0,-10),q+QPointF(0,10));
    }
    //the scale: 1, 2 or 5 times a power of ten, about 120 pixels
    const double mpp=metres_per_pixel();
    double len=120*mpp;
    const double pw=std::pow(10.0,std::floor(std::log10(len)));
    len=(len/pw>=5)?5*pw:((len/pw>=2)?2*pw:pw);
    const double px=len/mpp;
    const QPointF b(14,height()-16);
    //(mm under a metre, no cm (the user, 10 Dec 2026: "cm units should be
    //avoided as its not a standard unit"): 500, 200, 100, 50 ... 1, 0.5 mm)
    const QString lt=(len>=1000)?QString("%1 km").arg(len/1000):((len>=1)?QString("%1 m").arg(len)
                    :QString("%1 mm").arg(len*1000,0,'f',(len<0.001-1e-12)?1:0));
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(255,255,255,190));
    p.drawRoundedRect(QRectF(b.x()-6,b.y()-24,px+12,30),4,4);
    p.setPen(QPen(Qt::black,2,Qt::SolidLine,Qt::FlatCap));
    p.drawLine(b,b+QPointF(px,0));
    p.drawLine(b,b+QPointF(0,-6));
    p.drawLine(b+QPointF(px,0),b+QPointF(px,-6));
    p.drawText(QRectF(b.x(),b.y()-24,px,18),Qt::AlignCenter,lt);
    //the map's datum, beside the scale: what everything's drawn in (and
    //what isn't, and why)
    if(!badge.isEmpty())
    {
        QFont df=font();
        df.setPointSizeF(df.pointSizeF()*0.85);
        p.setFont(df);
        const QFontMetricsF dm(df);
        const QRectF dr(b.x()+px+12,b.y()-24,dm.horizontalAdvance(badge)+14,30);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(255,255,255,190));
        p.drawRoundedRect(dr,4,4);
        p.setPen(Qt::black);
        p.drawText(dr,Qt::AlignCenter,badge);
        p.setFont(font());
    }
    //the attribution the tiles' licences ask for (and LINZ's marks', CC BY
    //4.0, when they're drawn): a link, where the sources give the layer a
    //credit page (LINZ asks for one to its attribution requirements)
    const QString attr=attribution();
    QFont f=font();
    f.setPointSizeF(f.pointSizeF()*0.85);
    f.setUnderline(!credit.isEmpty());
    p.setFont(f);
    const QFontMetrics fm(f);
    const QRectF ar(width()-fm.horizontalAdvance(attr)-12,height()-fm.height()-6,fm.horizontalAdvance(attr)+10,fm.height()+4);
    attr_rect=credit.isEmpty()?QRectF():ar;
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(255,255,255,190));
    p.drawRect(ar);
    p.setPen(credit.isEmpty()?QColor(Qt::black):QColor(13,71,161));
    p.drawText(ar,Qt::AlignCenter,attr);
    f.setUnderline(false);
    p.setFont(f);
    //why the background isn't there, when it can't be (a LINZ layer without
    //its key, the key refused, too many asked for): over the map's top
    const QString tn=tile_note();
    if(!tn.isEmpty())
    {
        const QFont nf=font();
        p.setFont(nf);
        const QFontMetricsF nm(nf);
        const double w=qMin(620.0,width()-40.0);
        const QRectF tr=nm.boundingRect(QRectF(0,0,w-24,10000),Qt::TextWordWrap,tn);
        const QRectF box((width()-w)/2.0,14,w,tr.height()+20);
        p.setPen(QPen(QColor(200,160,0),1));
        p.setBrush(QColor(255,248,200,240));
        p.drawRoundedRect(box,6,6);
        p.setPen(Qt::black);
        p.drawText(box.adjusted(12,10,-12,-10),Qt::TextWordWrap|Qt::AlignLeft|Qt::AlignTop,tn);
        p.setFont(f);
    }
    //the track not all drawn (more points than the Map settings draw): from
    //when it is, over the scale
    if(drawn.cut&&pts&&(drawn.oldest>=0)&&(drawn.oldest<pts->size()))
    {
        const QString u=pts->utc(drawn.oldest);
        const QDateTime d0=TimeShown::from_utc_iso(u);
        QString from;
        //(as the times are shown, UTC: "from 08:30:05 UTC")
        if(d0.isValid())from=" from "+TimeShown::when(d0,true);
        const QString t=QString("The track drawn%1: its newest %2 of %3 fixes (Settings, Map: the points drawn; or zoom out)")
                        .arg(from,QLocale().toString(drawn.fixes),QLocale().toString(pts->size()));
        const QRectF nr(8,height()-16-24-8-fm.height()-6,fm.horizontalAdvance(t)+12,fm.height()+4);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(255,248,200,225));
        p.drawRoundedRect(nr,4,4);
        p.setPen(Qt::black);
        p.drawText(nr,Qt::AlignCenter,t);
    }
}

void MapView::paint_live(QPainter &p)
{
    const QRectF clip=QRectF(rect()).adjusted(-30,-30,30,30);
    //the line to the Navigate tab's waypoint, from the latest position, and
    //how far
    if(have_cur&&survey&&(target>=0)&&(target<survey->size())&&show_route)
    {
        //(both where the map draws them: in its datum)
        const QPointF tp=point_ll(target);
        const QPointF a=to_screen(cur_lat,cur_lon),b=(target==drag_point)?to_screen(drag_lat,drag_lon):to_screen(tp.x(),tp.y());
        QPointF ca=a,cb=b;
        if(clip_line(ca,cb,clip))
        {
            p.setPen(QPen(QColor(255,255,255,210),5,Qt::SolidLine,Qt::RoundCap));
            p.drawLine(ca,cb);
            p.setPen(QPen(QColor(46,125,50),2.5,Qt::DashLine,Qt::RoundCap));
            p.drawLine(ca,cb);
        }
        //(how far: to where it's compared, in the default's datum)
        double s,az;
        const QPointF tc=cmp_ll(target);
        geodesy::inverse(cur_lat,cur_lon,tc.x(),tc.y(),s,az);
        if(QLineF(a,b).length()>60)
        {
            QFont bf=p.font();
            bf.setBold(true);
            p.setFont(bf);
            const QString t=(s>=1000)?QString("%1 km").arg(s/1000,0,'f',2):QString("%1 m").arg(s,0,'f',(s<100)?2:1);
            const QPointF m=(a+b)/2;
            const QRectF tr(m.x()-60,m.y()-10,120,20);
            p.setPen(QColor(255,255,255,230));
            for(int dx=-1;dx<=1;dx++)for(int dy=-1;dy<=1;dy++)if(dx||dy)p.drawText(tr.translated(dx,dy),Qt::AlignCenter,t);
            p.setPen(QColor(46,125,50));
            p.drawText(tr,Qt::AlignCenter,t);
            p.setFont(QFont());
        }
    }
    //the latest fix, and its accuracy (twice its drms: 95% or so); RTK's
    //in its mode's colour
    if(have_cur)
    {
        const QPointF q=to_screen(cur_lat,cur_lon);
        const QColor fc=Position::is_rtk(cur_mode)?mode_colour(cur_mode):fix_colour;
        if(std::isfinite(cur_drms))
        {
            const double r=2*cur_drms/metres_per_pixel();
            QColor c=fc;
            c.setAlpha(50);
            p.setPen(QPen(fc,1.5));
            p.setBrush(c);
            draw_circle(p,q,r,rect());
        }
        if(clip.contains(q))
        {
            p.setPen(QPen(Qt::white,2.5));
            p.setBrush(fc);
            p.drawEllipse(q,7,7);
        }
    }
    //(the tape's labels are drawn in the attribution's smaller font)
    QFont lf=font();
    lf.setPointSizeF(lf.pointSizeF()*0.85);
    p.setFont(lf);
    const QFontMetrics fm(lf);
    //the tape measure, or a route being made
    if(measure_mode)draw_tape(p);
    if(route_mode)draw_route_making(p);
    //where a point dropped on the map goes
    if(drop_mode)
    {
        const QString t("Click where the point goes: its height will be the ground's there (right click or Esc: no)");
        const QRectF tr(width()/2.0-fm.horizontalAdvance(t)/2.0-12,10,fm.horizontalAdvance(t)+24,fm.height()+10);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(255,248,200,230));
        p.drawRoundedRect(tr,5,5);
        p.setPen(Qt::black);
        p.drawText(tr,Qt::AlignCenter,t);
    }
}

void MapView::mousePressEvent(QMouseEvent *e)
{
    if(drop_mode)
    {
        drop_mode=false;
        unsetCursor();
        update();
        if(e->button()==Qt::LeftButton)
        {
            double lat,lon;
            from_screen(e->position(),lat,lon);
            emit point_dropped(lat,lon);
        }
        //(the right click that said no isn't a menu too; a middle click has none)
        else if(e->button()==Qt::RightButton)skip_context=true;
        return;
    }
    //(a route being made: right click takes its last point off, and one
    //dropped for it goes)
    if(route_mode&&(e->button()==Qt::RightButton))
    {
        if(!route_new.isEmpty())
        {
            const QString r=route_new.takeLast();
            //(one dropped for it goes too, unless it's still on it earlier: a loop)
            if(route_drops.contains(r)&&!route_new.contains(r))
            {
                route_drops.removeAll(r);
                emit route_undrop(r);
            }
        }
        update();
        return;
    }
    //(the tape: right click takes its last point off)
    if(measure_mode&&(e->button()==Qt::RightButton))
    {
        if(!tape.isEmpty())tape.removeLast();
        tape_done=false;
        update();
        return;
    }
    drag_from=e->position().toPoint();
    press_at=drag_from;
    dragging=(e->button()==Qt::LeftButton);
    dragged=false;
    //(on a point dropped on the map: that's dragged, not the map)
    drag_point=-1;
    if(dragging&&!measure_mode&&!route_mode)
    {
        const int i=point_at(e->position());
        if((i>=0)&&survey->at(i).dropped())
        {
            //(from where it's drawn: dropped again where it's let go, in the
            //datum it's shown in (SurveyPoints::move_dropped))
            drag_point=i;
            drag_lat=point_ll(i).x();
            drag_lon=point_ll(i).y();
            drag_grab=e->position()-to_screen(drag_lat,drag_lon);
        }
    }
}

void MapView::mouseMoveEvent(QMouseEvent *e)
{
    if(measure_mode||route_mode)
    {
        hover=e->position();
        have_hover=true;
        if(!dragging)
        {
            update();
            return;
        }
    }
    if(!dragging)return;
    const QPoint at=e->position().toPoint();
    //(a click isn't a drag: it has to go a few pixels)
    if(!dragged&&((at-press_at).manhattanLength()<4))return;
    dragged=true;
    if(drag_point>=0)
    {
        from_screen(e->position()-drag_grab,drag_lat,drag_lon);
        setCursor(Qt::ClosedHandCursor);
        refresh();
        return;
    }
    const QPoint d=at-drag_from;
    drag_from=at;
    const double s=std::pow(2.0,zoom);
    cx-=d.x()/s;
    cy-=d.y()/s;
    if(follow)
    {
        follow=false;
        emit follow_changed(false);
    }
    setCursor(Qt::ClosedHandCursor);
    refresh();
}

int MapView::point_at(QPointF at) const
{
    if(!survey)return -1;
    //(the pin's head, or its point)
    int best=-1;
    double bd=12;
    for(int i=0;i<survey->size();i++)
    {
        const QPointF q=to_screen(point_ll(i).x(),point_ll(i).y());
        const double d=qMin(std::hypot(at.x()-q.x(),at.y()-(q.y()-19)),std::hypot(at.x()-q.x(),at.y()-q.y())+4);
        if(d<bd)
        {
            bd=d;
            best=i;
        }
    }
    return best;
}

void MapView::mouseReleaseEvent(QMouseEvent *e)
{
    if(!dragging)return;
    dragging=false;
    if(dragged&&(drag_point>=0))
    {
        const int i=drag_point;
        drag_point=-1;
        unsetCursor();
        emit point_moved(i,drag_lat,drag_lon);
        refresh();
        return;
    }
    drag_point=-1;
    if(dragged)
    {
        if(measure_mode)setCursor(Qt::CrossCursor);
        else unsetCursor();
        save_view();
        return;
    }
    //(a route being made: a click on a point adds it, elsewhere drops one there)
    if(route_mode)
    {
        const int i=point_at(e->position());
        const int k=(i<0)?mark_at(e->position()):-1;
        if(i>=0)route_add(i,false);
        //(a LINZ mark: its copy in the points goes on the route)
        else if(k>=0)emit route_mark(k);
        else
        {
            double lat,lon;
            from_screen(e->position(),lat,lon);
            emit route_drop(lat,lon);
        }
        update();
        return;
    }
    //(the tape: a click is its next point, snapped to what's there)
    if(measure_mode)
    {
        //(after a double click ended the line: a new one)
        if(tape_done)
        {
            tape.clear();
            tape_done=false;
        }
        TapePoint t;
        if(!snap(e->position(),t))from_screen(e->position(),t.lat,t.lon);
        tape.push_back(t);
        update();
        return;
    }
    //(a click on the attribution: the layer's credit page, in the browser)
    if(!attr_rect.isEmpty()&&attr_rect.contains(e->position())&&!credit.isEmpty())
    {
        QDesktopServices::openUrl(QUrl(credit));
        return;
    }
    //(a click on the RTK base: what it is)
    if(on_base(e->position(),10))
    {
        chosen=-1;
        chosen_mark=-1;
        base_chosen=true;
        refresh();
        QToolTip::showText(e->globalPosition().toPoint(),base_html(),this);
        return;
    }
    //(a click on a survey point: what it is)
    const int i=point_at(e->position());
    if(i>=0)
    {
        chosen=i;
        base_chosen=false;
        refresh();
        //(its own datum and date, and how it got where it's drawn)
        const SurveyPoint &sp=survey->at(i);
        double mjd=MapDatum::mjd_of(sp.epoch);
        if(!std::isfinite(mjd))mjd=MapDatum::mjd_of(sp.utc);
        QToolTip::showText(e->globalPosition().toPoint(),point_html(sp)+"<br><small>"+MapDatum::shared()->how(point_placed(i),mjd).toHtmlEscaped()+"</small>",this);
        return;
    }
    //(a click on a LINZ mark: what it is, LINZ's word on it, and where it's
    //drawn)
    const int k=mark_at(e->position());
    if(k>=0)
    {
        chosen=-1;
        chosen_mark=k;
        base_chosen=false;
        refresh();
        //(LINZ's published NZGD2000 first, as LINZ has it; then, with another
        //default, the mark in it, as the Points tab's copy of a mark says:
        //until 8 Dec its only coordinates were NZGD2000's, whatever the default)
        const MapDatum *md=MapDatum::shared();
        const MapDatum::Placed mp=mark_placed(k,false);
        const QString how=md->how(mp,MapDatum::now_mjd());
        const QString shown=(mp.in_datum&&(mp.moved||MapDatum::grid_display(md->display())))
            ?"<br>shown: "+md->coordinates_text(mp,md->display(),MapDatum::now_mjd(),9).toHtmlEscaped()+" (the default)":QString();
        QToolTip::showText(e->globalPosition().toPoint(),marks::mark_html(gm->list().at(k))+shown+"<br><small>"+how.toHtmlEscaped()+
                           "<br>right click: measure from it, compare with it, go to it, copy it, LINZ's page</small>",this);
        return;
    }
    if((chosen>=0)||(chosen_mark>=0)||base_chosen)
    {
        chosen=-1;
        chosen_mark=-1;
        base_chosen=false;
        refresh();
    }
}

void MapView::mouseDoubleClickEvent(QMouseEvent *e)
{
    //(a route being made: a double click makes it, the first click of it
    //having added its last point)
    if(route_mode)
    {
        if((e->button()==Qt::LeftButton)&&(route_new.size()>=2))set_routing(false);
        return;
    }
    //(the tape: a double click ends the line where it is, the first click
    //of it having put its last point there; not a zoom)
    if(measure_mode)
    {
        if(e->button()==Qt::LeftButton)
        {
            if(tape.size()>=2)tape_done=true;
            have_hover=false;
            update();
        }
        return;
    }
    zoom_about(e->position(),(e->button()==Qt::RightButton)?-1:1);
}

void MapView::contextMenuEvent(QContextMenuEvent *e)
{
    //(not while a mode has the right click: the tape's takes a point off;
    //nor for the one that ended a dropped point's)
    if(skip_context||measure_mode||drop_mode||route_mode)
    {
        skip_context=false;
        return;
    }
    //(a right click on the PPP marker takes it off the map)
    if(have_ppp&&(QLineF(e->pos(),to_screen(ppp_lat,ppp_lon)).length()<14))
    {
        clear_ppp();
        return;
    }
    //(the RTK base's: save it, go to it, copy it)
    if(on_base(e->pos(),10))
    {
        emit context_on_base(e->globalPos());
        return;
    }
    const int i=point_at(e->pos());
    const int k=(i<0)?mark_at(e->pos()):-1;
    if(i>=0)emit context_on_point(i,e->globalPos());
    else if(k>=0)emit context_on_mark(k,e->globalPos());
    else
    {
        double lat,lon;
        from_screen(e->pos(),lat,lon);
        emit context_on_map(lat,lon,e->globalPos());
    }
}

void MapView::leaveEvent(QEvent *)
{
    if((measure_mode||route_mode)&&have_hover)
    {
        have_hover=false;
        update();
    }
}

void MapView::keyPressEvent(QKeyEvent *e)
{
    if(route_mode&&(e->key()==Qt::Key_Escape))
    {
        cancel_route();
        return;
    }
    if(route_mode&&((e->key()==Qt::Key_Return)||(e->key()==Qt::Key_Enter)))
    {
        set_routing(false);
        return;
    }
    if(measure_mode&&(e->key()==Qt::Key_Escape))
    {
        set_measuring(false);
        return;
    }
    if(measure_mode&&((e->key()==Qt::Key_Backspace)||(e->key()==Qt::Key_Delete)))
    {
        if(!tape.isEmpty())tape.removeLast();
        tape_done=false;
        update();
        return;
    }
    if(drop_mode&&(e->key()==Qt::Key_Escape))
    {
        drop_mode=false;
        unsetCursor();
        update();
        return;
    }
    QWidget::keyPressEvent(e);
}

void MapView::wheelEvent(QWheelEvent *e)
{
    //(a notch a zoom: touchpads send it in little bits)
    wheel_acc+=e->angleDelta().y();
    if(std::abs(wheel_acc)<120)return;
    const int dz=(wheel_acc>0)?1:-1;
    wheel_acc=0;
    zoom_about(e->position(),dz);
}

QPointF MapView::base_screen() const
{
    if(!base_.have||!std::isfinite(base_.pl.lat)||!std::isfinite(base_.pl.lon))return QPointF(-1,-1);
    return to_screen(base_.pl.lat,base_.pl.lon);
}

bool MapView::on_base(QPointF at,double r) const
{
    if(!base_.have||!std::isfinite(base_.pl.lat)||!std::isfinite(base_.pl.lon))return false;
    const QPointF q=to_screen(base_.pl.lat,base_.pl.lon);
    return std::hypot(at.x()-q.x(),at.y()-q.y())<r;
}

void MapView::draw_base(QPainter &p)
{
    if(!base_.have||!std::isfinite(base_.pl.lat)||!std::isfinite(base_.pl.lon))return;
    const QPointF q=to_screen(base_.pl.lat,base_.pl.lon);
    const QString label=base_.name.isEmpty()?QString("RTK base"):"RTK base "+base_.name;
    QFont f=p.font();
    f.setBold(true);
    const QFontMetricsF fm(f);
    if(!QRectF(rect()).adjusted(-30,-40,fm.horizontalAdvance(label)+40,40).contains(q))return;
    const QColor c=look::mode_colour(10);
    p.save();
    p.setRenderHint(QPainter::Antialiasing);
    //(clicked: ringed, as a point is)
    if(base_chosen)
    {
        p.setPen(QPen(QColor(30,136,229),3));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(q+QPointF(0,-3),17,17);
    }
    //a mast on a triangle, sending: two waves each side of its top (a
    //survey point is a pin, a LINZ mark a small square, triangle or dot)
    const QPointF top=q+QPointF(0,-12);
    for(int pass=0;pass<2;pass++)
    {
        p.setPen(pass?QPen(c,1.8,Qt::SolidLine,Qt::RoundCap):QPen(QColor(255,255,255,230),4.2,Qt::SolidLine,Qt::RoundCap));
        p.setBrush(Qt::NoBrush);
        for(const double r:{5.5,9.5})
        {
            const QRectF box(top.x()-r,top.y()-r,2*r,2*r);
            p.drawArc(box,-40*16,80*16);
            p.drawArc(box,140*16,80*16);
        }
    }
    QPolygonF tri;
    tri<<top<<q+QPointF(9,7)<<q+QPointF(-9,7);
    p.setPen(QPen(Qt::white,2.5));
    p.setBrush(c);
    p.drawPolygon(tri);
    //(the place itself: its antenna, a white dot)
    p.setPen(QPen(c.darker(150),1.2));
    p.setBrush(Qt::white);
    p.drawEllipse(q,2.6,2.6);
    //its name, with a white halo (level with its point: below the name of a
    //survey point saved there, which is beside its pin's head)
    p.setFont(f);
    const QRectF tr(q.x()+14,q.y()-fm.height()/2,fm.horizontalAdvance(label)+4,fm.height());
    p.setPen(QColor(255,255,255,220));
    for(int dx=-1;dx<=1;dx++)for(int dy=-1;dy<=1;dy++)if(dx||dy)p.drawText(tr.translated(dx,dy),Qt::AlignLeft|Qt::AlignVCenter,label);
    p.setPen(c);
    p.drawText(tr,Qt::AlignLeft|Qt::AlignVCenter,label);
    p.restore();
}

QString MapView::base_html() const
{
    if(!base_.have)return QString();
    const MapDatum *md=MapDatum::shared();
    QString h=QString("<b>RTK base %1</b>").arg(base_.name.isEmpty()?QString("(its name not known yet)"):base_.name.toHtmlEscaped());
    if(base_.id>=0)h+=QString(" (station %1)").arg(base_.id);
    h+=QString("<br><span style='color:%1'>&#9650;</span> the base station RTK's positions are measured from").arg(look::mode_colour(10).name());
    //where it is in the map's default datum (its own datum not known: as
    //measured, said)
    h+="<br>shown: "+md->coordinates_text(base_.shown,md->display(),base_.mjd,9).toHtmlEscaped()+
       (base_.shown.in_datum?QString(" (the default)"):QString());
    //and as the base gives it, in its own datum (LINZ's NZGD2000, our
    //caster's, --base-datum's), or not known
    const MapDatum::Frame f=MapDatum::frame_of(base_.datum);
    QString own;
    if(base_.datum.isEmpty())own="its datum not known: the receiver isn't told it";
    else if(f==MapDatum::AsMeasured)own=base_.datum.toHtmlEscaped()+", a datum the map doesn't know";
    else if((f==MapDatum::Wgs84)||(f==MapDatum::Itrf2020))own=base_.datum.toHtmlEscaped()+" at "+MapDatum::mjd_text(base_.mjd,false);
    else own=base_.datum.toHtmlEscaped();
    h+=QString("<br>as the base gives it: %1, %2%3 (%4)").arg(base_.lat,0,'f',9).arg(base_.lon,0,'f',9)
       .arg(std::isfinite(base_.h)?QString(", %1 m").arg(base_.h,0,'f',3):QString(),own);
    //how far from the latest fix, in the map's datum (each put in it from
    //its own); one not in it said
    if(have_cur&&std::isfinite(cur_lat)&&std::isfinite(cur_lon)&&std::isfinite(base_.pl.lat))
    {
        double s=0,az=0;
        geodesy::inverse(cur_lat,cur_lon,base_.pl.lat,base_.pl.lon,s,az);
        const int dp=(cur_mode==4)?3:2;
        h+=QString("<br>%1 from the latest fix (%2), towards %3&deg; (%4)").arg(length_text(s,dp),Position::kind(cur_mode))
           .arg(az,0,'f',0).arg(compass_point(az));
        const double up=base_.pl.h-cur_pl.h;
        if(std::isfinite(up))h+=QString(", %1 m %2").arg(std::fabs(up),0,'f',dp).arg((up>=0)?"up":"down");
        const QString why=MapDatum::apart_why(cur_pl,base_.pl);
        if(!why.isEmpty())h+=QString("<br><span style='color:#c62828'>the fix and the base aren't both in %1 (%2): about a metre out</span>")
                             .arg(md->display_name(md->comparison()),why.toHtmlEscaped());
    }
    else h+="<br>its distance from the latest fix: no fix yet";
    h+="<br>antenna: "+(base_.antenna.isEmpty()?QString("none named"):base_.antenna.toHtmlEscaped());
    h+="<br><small>"+md->how(base_.shown,base_.mjd).toHtmlEscaped()+"</small>";
    h+="<br><small>the tape measure snaps to it &middot; right click: save it as a survey point, go to it, copy its coordinates</small>";
    return h;
}

void MapView::click_base()
{
    if(!base_.have)return;
    const QPointF at=base_screen()+QPointF(1,1),g=mapToGlobal(at);
    QMouseEvent p(QEvent::MouseButtonPress,at,g,Qt::LeftButton,Qt::LeftButton,Qt::NoModifier);
    QApplication::sendEvent(this,&p);
    QMouseEvent r(QEvent::MouseButtonRelease,at,g,Qt::LeftButton,Qt::NoButton,Qt::NoModifier);
    QApplication::sendEvent(this,&r);
}

bool MapView::event(QEvent *e)
{
    //(the mouse resting on the RTK base: what it is, as a click says; not
    //while a mode has the clicks)
    if((e->type()==QEvent::ToolTip)&&!measure_mode&&!route_mode&&!drop_mode)
    {
        const QHelpEvent *he=static_cast<QHelpEvent *>(e);
        if(on_base(he->pos(),10))
        {
            QToolTip::showText(he->globalPos(),base_html(),this);
            return true;
        }
    }
    return QWidget::event(e);
}

//------------------------------------------------------------------ MapTab

MapTab::MapTab(QWidget *parent):QWidget(parent)
{
    QHBoxLayout *l=new QHBoxLayout(this);
    view=new MapView(this);
    //(the map's datum: everything placed in it again when it changes)
    datum=MapDatum::shared();
    connect(datum,&MapDatum::changed,this,&MapTab::reconvert);
    //(LINZ's files being fetched by themselves, or the fetch failed: the
    //badge and the key say so)
    connect(datum,&MapDatum::fetch_changed,this,[this]
    {
        refresh_badge();
        refresh_key();
    });
    //(the times shown, local time in brackets or not: the PPP marker's label and the
    //notes drawn again)
    connect(TimeShown::shared(),&TimeShown::changed,this,[this]
    {
        place_ppp(false);
        view->update();
    });
    reload_settings();
    view->set_track(&track);
    l->addWidget(view,1);
    //(the side panel scrolls if the window's too short for it: its statistics
    //grow with the reference and the fixes, and mustn't make the window taller)
    QScrollArea *side_scroll=new QScrollArea(this);
    side_scroll->setWidgetResizable(true);
    side_scroll->setFrameShape(QFrame::NoFrame);
    side_scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    side_scroll->setFixedWidth(260+side_scroll->style()->pixelMetric(QStyle::PM_ScrollBarExtent)+4);
    QWidget *side=new QWidget(side_scroll);
    QVBoxLayout *sl=new QVBoxLayout(side);
    sl->setContentsMargins(0,0,4,0);
    //(the backgrounds: tilesources.h. LINZ's need the Basemaps key, Settings,
    //Map; without it the map says how to get one)
    source=new QComboBox(side);
    source->setObjectName("map_source");
    for(const tiles::Layer &tl:tiles::layers())
    {
        source->addItem(look::icon(tl.icon),tl.name,tl.id);
        source->setItemData(source->count()-1,tl.about,Qt::ToolTipRole);
    }
    source->setCurrentIndex((int)view->current_source());
    connect(source,QOverload<int>::of(&QComboBox::currentIndexChanged),this,[this](int i){view->set_source((MapView::Source)i);});
    sl->addWidget(source);
    //(two rows of buttons, the map's view and the tools: in one, with the
    //desktop's own style (Breeze), the last of them, the tape measure, was
    //past the panel's edge)
    QHBoxLayout *zb=new QHBoxLayout();
    QHBoxLayout *row=zb;
    auto button=[&](const QString &icon,const QString &tip)
    {
        QToolButton *b=new QToolButton(side);
        b->setIcon(look::icon(icon));
        b->setIconSize(QSize(22,22));
        b->setToolTip(tip);
        b->setAutoRaise(true);
        row->addWidget(b);
        return b;
    };
    connect(button("zoom-in","Zoom in (+, or the wheel, or double click the map)"),&QToolButton::clicked,this,[this]{view->zoom_by(1);});
    connect(button("zoom-out","Zoom out (-, or the wheel, or double right click the map)"),&QToolButton::clicked,this,[this]{view->zoom_by(-1);});
    connect(button("go-home","Go to the latest fix, and follow it"),&QToolButton::clicked,this,[this]
    {
        if(track.isEmpty())return;
        const int last=track.size()-1;
        view->centre_on(track.lat(last),track.lon(last),(view->zoom_level()<15)?18:-1);
        follow->setChecked(true);
    });
    connect(button("edit-clear-history","Clear the track (it asks first)"),&QToolButton::clicked,this,&MapTab::ask_clear_track);
    zb->addStretch();
    sl->addLayout(zb);
    QHBoxLayout *tb=new QHBoxLayout();
    row=tb;
    connect(button("flag-blue","Drop a point on the map: click this, then where it goes (its height: the ground's there). Drag it to move it; right click it for more"),
            &QToolButton::clicked,view,&MapView::start_drop_mode);
    route_button=button("draw-path","Make a route: click this, then your points in the order you'll go to them (a click elsewhere drops a new point there). "
                                     "Double click (or Enter) makes it, and the Navigate tab takes you along it; right click takes the last off; Esc: no route");
    route_button->setCheckable(true);
    connect(route_button,&QToolButton::toggled,view,&MapView::set_routing);
    connect(view,&MapView::routing_changed,route_button,&QToolButton::setChecked);
    tape_button=button("measure","Tape measure: click on the map from place to place (it snaps to your points, LINZ's marks, the RTK base and the latest position) "
                                 "for each part's length and the total. Right click takes the last point off; Esc or this again ends it");
    tape_button->setCheckable(true);
    connect(tape_button,&QToolButton::toggled,view,&MapView::set_measuring);
    connect(view,&MapView::measuring_changed,tape_button,&QToolButton::setChecked);
    tb->addStretch();
    sl->addLayout(tb);
    QPushButton *mark=new QPushButton(look::icon("flag-green"),"Mark point...",side);
    mark->setToolTip("mark where the antenna is now as a survey point (Ctrl+M): kept on the Points tab, and on the map");
    connect(mark,&QPushButton::clicked,this,&MapTab::mark_requested);
    sl->addWidget(mark);
    //(the panel's ticks as they were at exit, each kept as it changes: the
    //user, 10 Dec. Follow too, as its box shows it (dragging the map turns it
    //off): off, the map opens where it was left (map/cx, map/cy, map/zoom);
    //on, it follows the fix as before. Settings from before: all ticked)
    follow=new QCheckBox("Follow the fix",side);
    follow->setObjectName("map_follow");
    follow->setToolTip("keep the latest fix on the screen (dragging the map turns this off; F turns it on and off)");
    follow->setChecked(QSettings().value("map/follow",true).toBool());
    view->set_follow(follow->isChecked());
    connect(follow,&QCheckBox::toggled,view,&MapView::set_follow);
    connect(follow,&QCheckBox::toggled,this,[](bool b){QSettings().setValue("map/follow",b);});
    connect(view,&MapView::follow_changed,follow,&QCheckBox::setChecked);
    //(the map's own keys, while it or what's beside it has the focus (the
    //View menu's Map gives it): + and - zoom, F follows the fix or stops.
    //A box typed in keeps its keys: it takes them first)
    setFocusProxy(view);
    auto key_action=[this](const QString &name,const QList<QKeySequence> &keys,const std::function<void()> &f)
    {
        QAction *a=new QAction(name,this);
        a->setObjectName(name);
        a->setShortcuts(keys);
        a->setShortcutContext(Qt::WidgetWithChildrenShortcut);
        connect(a,&QAction::triggered,this,f);
        addAction(a);
    };
    key_action("map zoom in",shortcuts::map_keys().zoom_in,[this]{view->zoom_by(1);});
    key_action("map zoom out",shortcuts::map_keys().zoom_out,[this]{view->zoom_by(-1);});
    key_action("map follow",{shortcuts::map_keys().follow},[this]{follow->toggle();});
    show_track=new QCheckBox("Show the track",side);
    show_track->setObjectName("map_show_track");
    show_track->setChecked(QSettings().value("map/show_track",true).toBool());
    view->set_show_track(show_track->isChecked());
    connect(show_track,&QCheckBox::toggled,this,[this](bool b){QSettings().setValue("map/show_track",b);view->set_show_track(b);});
    median=new QCheckBox("Show the median",side);
    median->setObjectName("map_median");
    median->setToolTip("the median of the fixes in the track, with the circle 95% of them are in");
    median->setChecked(QSettings().value("map/median",true).toBool());
    connect(median,&QCheckBox::toggled,this,[this](bool b){QSettings().setValue("map/median",b);refresh_stats();});
    show_route_b=new QCheckBox("Show the route",side);
    show_route_b->setObjectName("map_show_route");
    show_route_b->setToolTip("the route being followed (or shown from the Routes tab), and the line to the Navigate tab's waypoint");
    show_route_b->setChecked(QSettings().value("map/show_route",true).toBool());
    view->set_show_route(show_route_b->isChecked());
    connect(show_route_b,&QCheckBox::toggled,this,[this](bool b){QSettings().setValue("map/show_route",b);view->set_show_route(b);});
    sl->addWidget(follow);
    sl->addWidget(show_track);
    sl->addWidget(show_route_b);
    sl->addWidget(median);
    //LINZ's geodetic marks: an overlay of their own, apart from your points
    //(marks.h; Settings, Map downloads the whole country's)
    marks_b=new QCheckBox("Show LINZ's geodetic marks",side);
    marks_b->setObjectName("map_marks");
    marks_b->setToolTip("LINZ's geodetic marks, downloaded in Settings, Map. Click one for what it is; right click to "
        "measure to it or copy it to your points.");
    marks_note=new QLabel(side);
    marks_note->setWordWrap(true);
    marks_note->setTextFormat(Qt::RichText);
    {
        QFont f=marks_note->font();
        f.setPointSizeF(f.pointSizeF()*0.9);
        marks_note->setFont(f);
    }
    marks_note->setVisible(false);
    QPushButton *find_b=new QPushButton(look::icon("go-jump"),"Find a LINZ mark by code...",side);
    find_b->setToolTip("a mark by its four-letter code: from the marks downloaded (nothing sent), or LINZ's geodetic database "
                       "(the code alone sent): shown on the map, or copied into your points");
    connect(find_b,&QPushButton::clicked,this,[this]{find_mark();});
    sl->addWidget(marks_b);
    sl->addWidget(marks_note);
    sl->addWidget(find_b);
    view->set_marks(GeodeticMarks::shared());
    connect(GeodeticMarks::shared(),&GeodeticMarks::changed,this,[this]
    {
        view->place_marks();
        refresh_marks_note();
        //(not while the tab's being made: the key isn't there yet)
        if(key)refresh_key();
    });
    connect(view,&MapView::marks_painted,this,&MapTab::refresh_marks_note);
    connect(view,&MapView::context_on_mark,this,&MapTab::mark_menu);
    marks_b->setChecked(MapSettings::load().marks);
    //(the whole country's file read once the window's up, not before: a
    //second or so for LINZ's 133,000 marks)
    QTimer::singleShot(0,this,[this]{set_marks_shown(marks_b->isChecked());});
    connect(marks_b,&QCheckBox::toggled,this,&MapTab::set_marks_shown);
    QPushButton *typed=new QPushButton(look::icon("flag-blue"),"Type a point...",side);
    typed->setToolTip("Add a point by its coordinates: a design point to stake out, or a rough place.");
    connect(typed,&QPushButton::clicked,this,&MapTab::type_point);
    sl->addWidget(typed);
    rtk_box=new QLabel(side);
    rtk_box->setTextFormat(Qt::RichText);
    rtk_box->setWordWrap(true);
    rtk_box->setTextInteractionFlags(Qt::TextSelectableByMouse);
    rtk_box->setFrameShape(QFrame::StyledPanel);
    rtk_box->setMargin(6);
    rtk_box->setVisible(false);
    sl->addWidget(rtk_box);
    stats=new QLabel(side);
    stats->setTextFormat(Qt::RichText);
    stats->setAlignment(Qt::AlignTop|Qt::AlignLeft);
    stats->setWordWrap(true);
    stats->setTextInteractionFlags(Qt::TextSelectableByMouse);
    sl->addWidget(stats,1);
    //the key
    key=new QLabel(side);
    key->setObjectName("map_key");
    key->setTextFormat(Qt::RichText);
    key->setWordWrap(true);
    //(a failed fetch of LINZ's files: Retry, and the Datums page)
    key->setTextInteractionFlags(Qt::LinksAccessibleByMouse);
    key->setOpenExternalLinks(false);
    connect(key,&QLabel::linkActivated,this,[this](const QString &link)
    {
        if(link=="datum-retry")datum->request_fetch();
        else if(link=="datum-settings")emit datums_requested();
    });
    refresh_key();
    sl->addWidget(key);
    side_scroll->setWidget(side);
    l->addWidget(side_scroll);
    connect(view,&MapView::context_on_point,this,&MapTab::point_menu);
    connect(view,&MapView::context_on_map,this,&MapTab::map_menu);
    connect(view,&MapView::context_on_base,this,&MapTab::base_menu);
    refresh_badge();
    refresh_stats();
}

void MapTab::set_marks_shown(bool on)
{
    QSettings().setValue("map/marks",on);
    if(on)GeodeticMarks::shared()->ensure_loaded();
    view->set_show_marks(on);
    refresh_marks_note();
    if(key)refresh_key();
}

void MapTab::refresh_marks_note()
{
    if(!marks_note)return;
    GeodeticMarks *g=GeodeticMarks::shared();
    const bool on=marks_b&&marks_b->isChecked();
    marks_note->setVisible(on);
    if(!on)return;
    const QLocale l;
    QString t;
    if(!g->loaded())t="<i>Not downloaded yet: Settings, Map downloads the whole country's (an LDS API key, free, is needed).</i>";
    else
    {
        const int d=view->marks_drawn(),n=view->marks_there();
        if(n==0)t=QString("No marks here (%1 in all%2).").arg(l.toString(g->list().size()),g->have_file()?QString():QString(", found by code"));
        else if(d<n)t=QString("%1 of the %2 here drawn: the lowest orders; zoom in for the rest.").arg(l.toString(d),l.toString(n));
        else t=QString("%1 here.").arg(l.toString(n));
    }
    //(LINZ's credit for the marks (CC BY 4.0) is in Help, About and in the
    //exports, not on the map: the user, 9 Dec, "get rid of the copyright
    //notice ... there")
    look::set_text(marks_note,"<small>"+t+"</small>");
}

int MapTab::linz_point(const GeodeticMark &m)
{
    if(!survey)return -1;
    return survey->add_linz(marks::to_point(m));
}

void MapTab::show_mark(const GeodeticMark &m)
{
    //(with the others: one found by code alone is put with them for now)
    GeodeticMarks *g=GeodeticMarks::shared();
    const int k=g->put(m);
    if(k<0)return;
    if(!marks_b->isChecked())marks_b->setChecked(true);
    follow->setChecked(false);
    const MapDatum::Placed pl=view->mark_placed(k,false);
    view->centre_on(pl.lat,pl.lon,qMax(view->zoom_level(),18));
    view->set_chosen_mark(k);
}

void MapTab::find_mark(const QString &codes,bool ask)
{
    if(!finder)
    {
        finder=new MarkCodeDialog(this);
        finder->setAttribute(Qt::WA_DeleteOnClose);
        connect(finder,&MarkCodeDialog::show_on_map,this,&MapTab::show_mark);
        connect(finder,&MarkCodeDialog::add_to_points,this,[this](const GeodeticMark &m)
        {
            const int r=linz_point(m);
            if(r>=0)show_point(r);
        });
    }
    finder->show();
    finder->raise();
    finder->activateWindow();
    if(!codes.isEmpty()||ask)finder->look_up(codes,ask);
}

QMenu *MapTab::make_mark_menu(int k)
{
    QMenu *m=new QMenu(this);
    GeodeticMarks *g=GeodeticMarks::shared();
    if((k<0)||(k>=g->list().size()))return m;
    const GeodeticMark mk=g->list().at(k);
    m->addSection(QString("LINZ %1 (%2)").arg(mk.code,mk.order.isEmpty()?QString("no order"):"order "+mk.order));
    //(in bad condition: said first, it may not be there)
    if(mk.health()==GeodeticMark::Bad||mk.health()==GeodeticMark::Warn)
    {
        QAction *w=m->addAction(look::icon("dialog-warning"),"LINZ: "+mk.condition_note());
        w->setEnabled(false);
    }
    m->addAction(look::icon("measure"),"Measure from it (the tape measure)",this,[this,k]{view->tape_from_mark(k);});
    const QString copy_name="LINZ "+mk.code;
    m->addAction(look::icon("flag-red"),"Compare the fixes with it (as "+copy_name+" in your points)",this,[this,mk]
    {
        const int r=linz_point(mk);
        if(r>=0)survey->set_reference(survey->list().at(r).id);
    });
    m->addAction(look::icon("go-next"),"Go to it (the Navigate tab)",this,[this,mk]
    {
        const int r=linz_point(mk);
        if(r>=0)emit go_to(r);
    });
    //(its coordinates in each datum, LINZ's NZGD2000 converted, labelled)
    QMenu *copy=m->addMenu("Copy coordinates in");
    copy->setToolTipsVisible(true);
    QMenu *copy_plates=nullptr;
    const double now=MapDatum::now_mjd();
    for(const MapDatum::Display d:MapDatum::displays())
    {
        //(the datum framework's plate-fixed frames in a submenu of their own)
        QMenu *into=copy;
        if(MapDatum::group_of(d)=="plates")
        {
            if(!copy_plates)
            {
                copy_plates=copy->addMenu("ITRF2020 fixed to a plate (rigid plate assumed)");
                copy_plates->setToolTipsVisible(true);
            }
            into=copy_plates;
        }
        const MapDatum::Placed s=datum->place(MapDatum::Nzgd2000,mk.lat,mk.lon,mk.h,now,d);
        //(NZGD2000: LINZ's own, as published, its height to the 0.1 mm)
        QString text=copy_name+": "+(((d==MapDatum::ShowNzgd2000)&&!s.moved)?
                     QString("%1, %2%3 (NZGD2000)").arg(mk.lat,0,'f',9).arg(mk.lon,0,'f',9)
                     .arg(std::isfinite(mk.h)?QString(", %1 m").arg(mk.h,0,'f',4):QString()):
                     datum->coordinates_text(s,d,now,9));
        if(std::isfinite(mk.nzvd2016))text+=QString(", NZVD2016 %1 m").arg(mk.nzvd2016,0,'f',4);
        QAction *a=into->addAction(datum->choice_name(d)+(s.in_datum?QString():QString(" (as LINZ has it: ")+s.note+")"));
        a->setToolTip(text);
        connect(a,&QAction::triggered,this,[text]{QGuiApplication::clipboard()->setText(text);});
    }
    const int there=survey?survey->row_of_linz(mk.code):-1;
    QAction *add=m->addAction(look::icon("flag-green"),(there>=0)?"In your points as "+survey->list().at(there).name:
                                                                   "Add to my points (a copy: "+copy_name+", locked)",
                              this,[this,mk]{const int r=linz_point(mk);if(r>=0)view->set_chosen_point(r);});
    add->setEnabled(there<0);
    m->addSeparator();
    m->addAction(look::icon("go-jump"),"LINZ's record of it (the code alone is sent)...",this,[this,mk]{find_mark(mk.code,true);});
    const QString page=g->page_url(mk.code);
    if(!page.isEmpty())
        m->addAction(look::icon("internet-web-browser"),"Its page at LINZ's geodetic database",this,[page]{QDesktopServices::openUrl(QUrl(page));});
    return m;
}

void MapTab::mark_menu(int k,QPoint global)
{
    QMenu *m=make_mark_menu(k);
    m->exec(global);
    m->deleteLater();
}

void MapTab::type_point()
{
    if(!survey)return;
    //(a design point or a place on the map, its coordinates and its height
    //in a system said: typepointdialog.h)
    TypePointDialog d(survey,-1,this);
    if((d.exec()==QDialog::Accepted)&&(d.result_row()>=0))show_point(d.result_row());
}

void MapTab::act(const QStringList &actions)
{
    for(const QString &a0:actions)
    {
        const QStringList w=a0.trimmed().split(' ',Qt::SkipEmptyParts);
        if(w.isEmpty())continue;
        auto place=[](const QString &t,double &la,double &lo){const QStringList v=t.split(',');la=v.value(0).toDouble();lo=v.value(1).toDouble();return v.size()==2;};
        double la=0,lo=0;
        if((w[0]=="drop")&&(w.size()==2)&&place(w[1],la,lo))
        {
            view->start_drop_mode();
            view->click_at(la,lo);
        }
        else if((w[0]=="drag")&&(w.size()==3)&&place(w[2],la,lo))view->drag_to(w[1],la,lo);
        else if(w[0]=="route")
        {
            //(route A LAT,LON B ... end: as the mouse would, its route button first)
            view->set_routing(true);
            for(int k=1;k<w.size();k++)view->route_click(w[k]);
        }
        else if((w[0]=="ref")&&(w.size()==2)&&survey)
        {
            if(w[1]=="-")survey->set_reference(QString());
            else for(const SurveyPoint &p:survey->list())if(p.name==w[1])
            {
                survey->set_reference(p.id);
                break;
            }
        }
        else if((w[0]=="ppp")&&(w.size()>=3))
        {
            //(a PPP result there, ITRF2020 at the epoch, as Show on the map
            //sends it: LAT,LON or LAT,LON,H; a centimetre's sigma)
            const QStringList v=w[1].split(',');
            const QDateTime e=QDateTime::fromString(w[2],Qt::ISODate).toUTC();
            if((v.size()==2)||(v.size()==3))
                show_ppp(v[0].toDouble(),v[1].toDouble(),0.01,0.01,(w.size()>3)?QStringList(w.mid(3)).join(' '):QString("PPP"),e,
                         (v.size()==3)?v[2].toDouble():qQNaN());
        }
        else if((w[0]=="zoom")&&(w.size()==2))
        {
            follow->setChecked(false);
            if(!track.isEmpty())view->centre_on(track.lat(track.size()-1),track.lon(track.size()-1),w[1].toInt());
            else view->zoom_by(w[1].toInt()-view->zoom_level());
        }
        else if((w[0]=="menu")&&(w.size()>=2)&&survey)
        {
            //(a point's right click menu, open on its pin, its Show in open
            //beside it, as the mouse would have them)
            const QString name=QStringList(w.mid(1)).join(' ');
            for(int i=0;i<survey->list().size();i++)if(survey->list().at(i).name==name)
            {
                const QPointF at=view->screen_of(i);
                QMenu *m=make_point_menu(i);
                m->setAttribute(Qt::WA_DeleteOnClose);
                m->popup(view->mapToGlobal(at.toPoint()));
                for(QAction *a:m->actions())if(a->menu()&&(a->text()=="Show in"))
                {
                    m->setActiveAction(a);
                    //(made the active one, the menu opens it as the mouse would; else
                    //opened beside it)
                    if(!a->menu()->isVisible())a->menu()->popup(m->mapToGlobal(m->actionGeometry(a).topRight()));
                }
                break;
            }
        }
        else if((w[0]=="show")&&(w.size()>=3)&&survey)
        {
            //(show NAME KEY: a point shown in another datum, MapSettings' key; "-": the default)
            const QString key=w.last()=="-"?QString():w.last();
            const QString name=QStringList(w.mid(1,w.size()-2)).join(' ');
            for(int i=0;i<survey->list().size();i++)if(survey->list().at(i).name==name)survey->set_show_datum(i,key);
        }
        else if((w[0]=="at")&&(w.size()==3)&&place(w[1],la,lo))
        {
            //(at LAT,LON Z: the map there, not following the fix)
            follow->setChecked(false);
            view->centre_on(la,lo,w[2].toInt());
        }
        else if((w[0]=="marks")&&(w.size()==2))marks_b->setChecked(w[1]=="on");
        else if((w[0]=="markclick")&&(w.size()==2))
        {
            //(painted first: what's drawn is what's clicked)
            view->repaint();
            view->click_mark(w[1]);
        }
        else if((w[0]=="markmenu")&&(w.size()>=2))
        {
            //(markmenu CODE [copy]: its menu; copy: Copy coordinates in open too)
            view->repaint();
            GeodeticMarks *g=GeodeticMarks::shared();
            const int k=g->find(w[1]);
            const QPointF at=view->mark_screen(k);
            if(at.x()>=0)
            {
                QMenu *m=make_mark_menu(k);
                m->setAttribute(Qt::WA_DeleteOnClose);
                m->popup(view->mapToGlobal(at.toPoint()));
                if(w.value(2)=="copy")for(QAction *a:m->actions())if(a->menu()&&(a->text()=="Copy coordinates in"))
                {
                    m->setActiveAction(a);
                    if(!a->menu()->isVisible())a->menu()->popup(m->mapToGlobal(m->actionGeometry(a).topRight()));
                }
            }
        }
        else if((w[0]=="findcode")&&(w.size()>=2))
        {
            const bool ask=(w.last()=="ask");
            find_mark(QStringList(w.mid(1,ask?w.size()-2:w.size()-1)).join(' '),ask);
        }
        else if(w[0]=="baseclick")
        {
            view->repaint();
            view->click_base();
        }
        else if(w[0]=="basemenu")
        {
            //(basemenu [copy]: its menu, open on it; copy: Copy coordinates in open too)
            view->repaint();
            const QPointF at=view->base_screen();
            if(view->base().have)
            {
                QMenu *m=make_base_menu();
                m->setAttribute(Qt::WA_DeleteOnClose);
                m->popup(view->mapToGlobal(at.toPoint()));
                if(w.value(1)=="copy")for(QAction *a:m->actions())if(a->menu()&&(a->text()=="Copy coordinates in"))
                {
                    m->setActiveAction(a);
                    if(!a->menu()->isVisible())a->menu()->popup(m->mapToGlobal(m->actionGeometry(a).topRight()));
                }
            }
        }
        else if((w[0]=="addmark")&&(w.size()==2))
        {
            GeodeticMarks *g=GeodeticMarks::shared();
            const int k=g->find(w[1]);
            if(k>=0)linz_point(g->list().at(k));
        }
        QApplication::processEvents();
    }
}

QMenu *MapTab::make_point_menu(int i)
{
    QMenu *m=new QMenu(this);
    if(!survey||(i<0)||(i>=survey->list().size()))return m;
    const SurveyPoint p=survey->list().at(i);
    m->addSection(p.name+" ("+point_kind(p)+")");
    m->addAction(look::icon("go-next"),"Go to it (the Navigate tab)",this,[this,i]{emit go_to(i);});
    if(p.id==survey->reference_id())m->addAction(look::icon("flag-red"),"Don't compare the fixes with it",this,[this]{survey->set_reference(QString());});
    else m->addAction(look::icon("flag-red"),"Compare the fixes with it (where the antenna is known to be)",this,[this,p]{survey->set_reference(p.id);});
    //(a height typed before 8 December: re-interpreted in one click)
    add_height_actions(m,survey,i);
    if(p.by_hand())m->addAction("Type its position and height...",this,[this,i]{type_dropped(i);});
    if(p.dropped())
    {
        QAction *g=m->addAction("Its height: the ground's here",this,[this,i]{survey->set_dropped_height(i,qQNaN());});
        g->setEnabled(p.height_from!="ground");
    }
    //(the datum it's shown in, its coordinates in each, and the one it was
    //measured in: points.h's, as on the Points tab)
    m->addSeparator();
    add_datum_actions(m,survey,i,this);
    m->addSeparator();
    m->addAction(look::icon("edit-delete"),"Delete...",this,[this,i,p]
    {
        if(QMessageBox::question(this,"Delete a point",QString("Delete %1?\n\nIt can be undone (Edit, Undo: Ctrl+Z), and the points file's earlier versions are kept (the Points tab's Backups...).").arg(p.name))==QMessageBox::Yes)
            survey->remove({survey->row_of(p.id)});
    });
    return m;
}

void MapTab::point_menu(int i,QPoint global)
{
    QMenu *m=make_point_menu(i);
    m->exec(global);
    m->deleteLater();
}

SurveyPoint MapTab::base_as_point() const
{
    //(the base's antenna reference point as it sends it, in its own datum:
    //LINZ's NZGD2000 epoch-free; ITRF2020 or WGS84 at the day the map put
    //it at; one not known as RTK's positions of the base are, its name
    //saying whose)
    const MapView::Base &b=view->base();
    SurveyPoint p;
    p.name="base "+(b.name.isEmpty()?QString("(not named)"):b.name);
    p.mode=10;
    p.utc=QDateTime::currentDateTimeUtc().toString(Qt::ISODate);
    p.lat=b.lat;
    p.lon=b.lon;
    p.h=b.h;
    p.n=0;
    p.seconds=qQNaN();
    p.datum=b.datum;
    p.base=b.name;
    const MapDatum::Frame f=MapDatum::frame_of(b.datum);
    if(((f==MapDatum::Wgs84)||(f==MapDatum::Itrf2020))&&std::isfinite(b.mjd))
        p.epoch=QDateTime::fromMSecsSinceEpoch((qint64)std::llround((b.mjd-40587.0)*86400000.0),QTimeZone::utc()).toString("yyyy-MM-dd'T'HH:mm:ss'Z'");
    p.note=QString("the RTK base's antenna as it sends it%1; antenna %2").arg((b.id>=0)?QString(" (station %1)").arg(b.id):QString(),
                                                                             b.antenna.isEmpty()?QString("none named"):b.antenna);
    QJsonObject r;
    r["name"]=b.name;
    r["id"]=b.id;
    r["antenna"]=b.antenna;
    r["datum"]=b.datum;
    r["saved"]=p.utc;
    p.raw["rtk_base"]=r;
    return p;
}

int MapTab::base_point()
{
    if(!survey||!view->base().have)return -1;
    return survey->add_base(base_as_point());
}

QMenu *MapTab::make_base_menu()
{
    QMenu *m=new QMenu(this);
    m->setToolTipsVisible(true);
    const MapView::Base b=view->base();
    if(!b.have)return m;
    m->addSection(b.name.isEmpty()?QString("RTK base"):"RTK base "+b.name);
    const SurveyPoint sp=base_as_point();
    const int there=survey?survey->row_of_base(sp):-1;
    QAction *save=m->addAction(look::icon("flag-green"),(there>=0)?"In your points as "+survey->list().at(there).name:
                                                                    "Save as survey point ("+sp.name+", kind RTK base)",
                               this,[this]{const int r=base_point();if(r>=0)view->set_chosen_point(r);});
    save->setEnabled(survey&&(there<0));
    save->setToolTip("its antenna as the base sends it, kept with its datum ("+sp.datum_epoch_text(true)+") on the Points tab");
    QAction *go=m->addAction(look::icon("go-next"),(there>=0)?QString("Go to it (the Navigate tab)"):QString("Go to it (the Navigate tab; saved in your points first)"),
                             this,[this]{const int r=base_point();if(r>=0)emit go_to(r);});
    go->setEnabled(survey!=nullptr);
    //(its coordinates as the base gives them, and in each datum, each
    //labelled with it)
    QMenu *copy=m->addMenu("Copy coordinates in");
    copy->setToolTipsVisible(true);
    const QString copy_name="RTK base "+b.name;
    {
        const QString own=b.datum.isEmpty()?QString("its datum not known"):sp.datum_epoch_text(true);
        const QString text=QString("%1: %2, %3%4 (%5, as the base gives it)").arg(copy_name).arg(b.lat,0,'f',9).arg(b.lon,0,'f',9)
                           .arg(std::isfinite(b.h)?QString(", %1 m").arg(b.h,0,'f',3):QString(),own);
        QAction *a=copy->addAction("As the base gives it ("+(b.datum.isEmpty()?QString("its datum not known"):b.datum)+")");
        a->setToolTip(text);
        connect(a,&QAction::triggered,this,[text]{QGuiApplication::clipboard()->setText(text);});
    }
    copy->addSeparator();
    QMenu *copy_plates=nullptr;
    const MapDatum::Frame f=MapDatum::frame_of(b.datum);
    for(const MapDatum::Display d:MapDatum::displays())
    {
        //(the datum framework's plate-fixed frames in a submenu of their own)
        QMenu *into=copy;
        if(MapDatum::group_of(d)=="plates")
        {
            if(!copy_plates)
            {
                copy_plates=copy->addMenu("ITRF2020 fixed to a plate (rigid plate assumed)");
                copy_plates->setToolTipsVisible(true);
            }
            into=copy_plates;
        }
        QString why;
        if(!MapDatum::available(d,b.lat,b.lon,&why))
        {
            QAction *a=into->addAction(datum->choice_name(d));
            a->setEnabled(false);
            a->setToolTip(why);
            continue;
        }
        MapDatum::Placed s=datum->place(f,b.lat,b.lon,b.h,b.mjd,d);
        if(f==MapDatum::AsMeasured)s.base=b.name;
        const QString text=copy_name+": "+datum->coordinates_text(s,d,b.mjd,9);
        QAction *a=into->addAction(datum->choice_name(d)+(s.in_datum?QString():QString(" (as the base gives it: ")+s.note+")"));
        a->setToolTip(text);
        connect(a,&QAction::triggered,this,[text]{QGuiApplication::clipboard()->setText(text);});
    }
    return m;
}

void MapTab::base_menu(QPoint global)
{
    QMenu *m=make_base_menu();
    m->exec(global);
    m->deleteLater();
}

void MapTab::map_menu(double lat,double lon,QPoint global)
{
    QMenu m(this);
    m.addAction(look::icon("flag-blue"),"Drop a point here",this,[this,lat,lon]{if(survey)survey->add_dropped(lat,lon);});
    //(where the antenna is known to be, in one: a point dropped here, the reference)
    m.addAction(look::icon("flag-red"),"Drop a point here and compare the fixes with it",this,[this,lat,lon]
    {
        if(!survey)return;
        const int r=survey->add_dropped(lat,lon);
        if(r>=0)survey->set_reference(survey->list().at(r).id);
    });
    m.exec(global);
}

void MapTab::type_dropped(int i)
{
    if(!survey||(i<0)||(i>=survey->list().size()))return;
    TypePointDialog d(survey,i,this);
    d.exec();
}

void MapTab::update_from(const Snapshot &s)
{
    //RTK: its box, the base, and its positions while it's solving
    const RtkInfo &r=s.rtk;
    if(r.have)
    {
        if(!rtk_seen)
        {
            rtk_seen=true;
            refresh_key();
        }
        rtk_box->setVisible(true);
        QString b="<b>RTK</b><br>";
        if(r.recent())
        {
            b+=QString("<span style='color:%1;font-size:large'>&#9679;</span> <b>%2</b>").arg(MapView::mode_colour((r.mode=="fixed")?4:((r.mode=="float")?5:2)).name(),r.mode.toUpper());
            if(r.mode=="fixed")b+=", ratio "+r.ratio_text();
            if(!r.state_text().isEmpty())b+="<br><b>"+r.state_text().toHtmlEscaped()+"</b>";
            b+=QString("<br>%1 satellites, %2 double differences").arg(r.sats).arg(r.dd);
            if(r.mode=="fixed")b+=QString(" (%1 fixed)").arg(r.fixed_dd);
            if(std::isfinite(r.sigma_enu[0]))b+=QString("<br>&plusmn;%1 m, &plusmn;%2 m up").arg(std::hypot(r.sigma_enu[0],r.sigma_enu[1]),0,'f',3).arg(r.sigma_enu[2],0,'f',3);
            b+=QString("<br>the corrections %1 s old").arg(r.age,0,'f',1);
        }
        else b+=std::isfinite(r.age)?QString("<i>nothing solved for %1 s</i>").arg(r.age,0,'f',0):QString("<i>nothing solved yet</i>");
        b+=QString("<br><br><b>The base</b> %1").arg(r.base_name.isEmpty()?QString("(not known yet)"):r.base_name.toHtmlEscaped());
        if(r.base_id>=0)b+=QString(" (station %1)").arg(r.base_id);
        if(std::isfinite(r.baseline))b+=QString("<br>%1 km away").arg(r.baseline/1000,0,'f',2);
        if(!r.base_antenna.isEmpty())b+="<br>"+r.base_antenna.toHtmlEscaped();
        b+=QString("<br>caster: %1, %2 kB").arg((r.caster_state.isEmpty()?QString(r.connected?"connected":"not connected"):r.caster_state).toHtmlEscaped()).arg(r.bytes/1000.0,0,'f',0);
        if(r.epochs>0)b+=QString("<br><br>this run: %1% fixed of %2 epochs").arg(100.0*r.fixed/r.epochs,0,'f',0).arg(r.epochs);
        if(std::isfinite(r.first_fix))b+=QString("<br>the first fix %1 s in").arg(r.first_fix,0,'f',0);
        //(an LC29H's own RTK beside)
        if(s.ext.have)
        {
            const ExtInfo &x=s.ext;
            const int md=(x.quality==4)?4:((x.quality==5)?5:((x.quality==2)?2:0));
            b+=QString("<br><br><b>The %1's own</b> (&#9670; on the map): ").arg(x.name.toHtmlEscaped());
            if(md)b+=QString("<span style='color:%1'>&#9679;</span> %2").arg(MapView::mode_colour(md).name(),x.mode.toUpper());
            else b+=x.ok()?QString("standalone"):QString("no position");
            if(std::isfinite(x.d_h))b+=QString("<br>%1 m from this receiver's fix (%2 m up), both fixed").arg(x.d_h,0,'f',3).arg(x.d_v,0,'f',3);
            if(x.epochs>0)b+=QString("<br>this run: %1% fixed").arg(100.0*x.fixed/x.epochs,0,'f',0);
        }
        //(its datum, and the map's)
        if(MapDatum::frame_of(r.datum)==MapDatum::AsMeasured)
            b+=QString("<br><small>RTK's positions are in its base's datum%1, which the receiver doesn't know: drawn as measured</small>")
               .arg(r.datum.isEmpty()?QString():" ("+r.datum.toHtmlEscaped()+")");
        else b+=QString("<br><small>RTK's positions are in its base's datum, %1: drawn in %2 with the rest</small>")
                .arg(r.datum.toHtmlEscaped(),datum->display_name());
        look::set_text(rtk_box,b);
        base_m.have=std::isfinite(r.base_lat)&&std::isfinite(r.base_lon);
        base_m.lat=r.base_lat;
        base_m.lon=r.base_lon;
        base_m.h=r.base_height;
        base_m.datum=r.datum;
        base_m.name=r.base_name;
        base_m.antenna=r.base_antenna;
        base_m.id=r.base_id;
        base_m.utc=s.utc;
    }
    //(a receiver with no corrections, after one with them: no RTK box, no base)
    else
    {
        rtk_box->setVisible(false);
        base_m.have=false;
    }
    {
        //(the module's own: its RTK's in the base's datum, its own fix WGS84)
        const ExtInfo &x=s.ext;
        const int md=(x.quality==4)?4:((x.quality==5)?5:((x.quality==2)?2:1));
        ext_m.have=x.ok();
        ext_m.lat=x.lat;
        ext_m.lon=x.lon;
        ext_m.h=x.height;
        ext_m.mode=md;
        ext_m.name=x.name;
        ext_m.utc=s.utc;
        ext_m.datum=Position::is_rtk(md)?(r.have?r.datum:QString()):QString("WGS84");
    }
    place_base_ext();
    update_position(s);
}

void MapTab::place_base_ext()
{
    //(the base doesn't move: placed at its day's noon, so it isn't drawn
    //again every second for a nanometre)
    if(base_m.have)
    {
        double mjd=MapDatum::mjd_of(base_m.utc);
        if(!std::isfinite(mjd))mjd=MapDatum::now_mjd();
        MapView::Base b;
        b.have=true;
        b.name=base_m.name;
        b.id=base_m.id;
        b.antenna=base_m.antenna;
        b.datum=base_m.datum;
        b.lat=base_m.lat;
        b.lon=base_m.lon;
        b.h=base_m.h;
        b.mjd=std::floor(mjd)+0.5;
        //(where it's drawn and compared, and where it's shown: its datum's,
        //else as measured, in the base's own datum as RTK's positions are)
        const MapDatum::Frame f=MapDatum::frame_of(base_m.datum);
        b.pl=datum->place(f,b.lat,b.lon,b.h,b.mjd,datum->comparison());
        b.shown=datum->place(f,b.lat,b.lon,b.h,b.mjd,datum->display());
        if(f==MapDatum::AsMeasured)b.pl.base=b.shown.base=b.name;
        view->set_base(b);
    }
    else view->set_base(MapView::Base());
    if(ext_m.have)
    {
        double mjd=MapDatum::mjd_of(ext_m.utc);
        if(!std::isfinite(mjd))mjd=MapDatum::now_mjd();
        const MapDatum::Placed e=datum->place(MapDatum::frame_of(ext_m.datum),ext_m.lat,ext_m.lon,ext_m.h,mjd,datum->comparison());
        view->set_ext(true,e.lat,e.lon,ext_m.mode,ext_m.name);
    }
    else view->set_ext(false,ext_m.lat,ext_m.lon,ext_m.mode,ext_m.name);
}

void MapTab::update_position(const Snapshot &s)
{
    //(RTK's position while it's solving, else the fix's)
    const Position pos=s.position();
    if(!pos.ok)
    {
        last_pos=Position();
        view->set_current(false,0,0,0);
        return;
    }
    const int mode=pos.mode;
    //(the receiver sends its last fix for up to 2 s: once is enough. As it
    //was measured: placed at the next second's time it'd differ by a
    //nanometre)
    const int last=track.size()-1;
    if((last>=0)&&have_last_added&&(last_added[0]==pos.lat)&&(last_added[1]==pos.lon)&&(last_added[2]==pos.h))return;
    //the map's datum: the position placed in it once, as it comes (the
    //fix's WGS84 at its time, RTK's from the base's datum), never in a paint
    const MapDatum::Placed pl=datum->place(pos);
    const bool was_in=last_placed.in_datum;
    const QString was_note=last_placed.note;
    last_pos=pos;
    last_placed=pl;
    if((pl.in_datum!=was_in)||(pl.note!=was_note))refresh_badge();
    const double du=pl.moved?pl.du:0.0;
    const double lat=pl.lat,lon=pl.lon,he=pos.h+du;
    //(above sea level with the fix's geoid height; the ellipsoid's if it isn't known)
    const double hm=(std::isfinite(pos.h_msl)?pos.h_msl:pos.h)+du;
    view->set_current_placed(pl);
    if(!centred&&follow->isChecked())view->centre_on(lat,lon,(view->zoom_level()<15)?18:-1);
    centred=true;
    speed=std::hypot(s.fix.vel[0],s.fix.vel[1]);
    heading=std::fmod(qRadiansToDegrees(std::atan2(s.fix.vel[0],s.fix.vel[1]))+360.0,360.0);
    //(the latest at every fix; the track and its statistics a point a second
    //at most, faster positions or not (--fix-rate))
    const bool to_track=(last<0)||!std::isfinite(track.t(last))||!std::isfinite(pos.t)||(pos.t-track.t(last)>=0.9)||(pos.t<track.t(last))||(mode!=track.mode(last));
    if(!to_track)
    {
        view->set_current(true,lat,lon,pos.sigma_h,mode,pos.h_msl+du);
        return;
    }
    TrackPoint t;
    t.t=pos.t;
    t.lat=lat;
    t.lon=lon;
    t.h=he;
    t.h_msl=hm;
    t.utc=s.utc;
    t.mode=mode;
    //(how it got into the map's datum, so it can be put in another)
    t.shift_lat=lat-pos.lat;
    t.shift_lon=lon-pos.lon;
    t.shift_h=du;
    t.frame=(int)pl.frame;
    //(the oldest dropped past the Map settings' limit: a day's at first)
    track.add(t);
    have_last_added=true;
    last_added[0]=pos.lat;
    last_added[1]=pos.lon;
    last_added[2]=pos.h;
    //(a point a second: the track is part of the cached map, so it's painted
    //when it changes, not on the fixes in between)
    view->refresh();
    view->set_current(true,lat,lon,pos.sigma_h,mode,pos.h_msl+du);
    //(the statistics every 5 s once there are a few: the track keeps them as
    //the fixes come, the panel's text is made again then. Counted apart from
    //the track's size, which stops growing at its limit and was then a
    //multiple of 5 every time)
    if((track.size()<20)||(track.added()%5==0))refresh_stats();
}

void MapTab::reload_settings()
{
    const MapSettings m=MapSettings::load();
    if(m.track_points!=track.limit())track.set_limit(m.track_points);
    //(the statistics again: the track's limit, or the pole (Settings, Survey))
    if(stats)refresh_stats();
    view->set_draw_budget(m.drawn_points);
    //(the background's sources (Settings, PPP's TILES rules) and LINZ's
    //Basemaps key, as Settings has them now)
    view->set_basemaps_key(m.basemaps_key);
    view->reload_sources();
    //(LINZ's marks shown or not, as Settings, Map has it now; the cache
    //looked at again: a download there, or the products' cache moved)
    if(marks_b)
    {
        if(marks_b->isChecked()!=m.marks)marks_b->setChecked(m.marks);
        else if(m.marks)GeodeticMarks::shared()->ensure_loaded();
    }
    //(the datum chosen, and the products' cache's model: everything placed
    //again if either changed, through its changed())
    datum->reload();
}

void MapTab::reconvert()
{
    //(not while the tab's being made: nothing's placed yet)
    if(!stats||!key)return;
    //the track: each fix put in the datum again from its own and its time.
    //(An offset per place and hour: a fix within the same 1e-5 degrees (a
    //metre) and hour as one already put there, in the same datum, takes its
    //shift. A shift changes by at most 0.024 mm over a metre (MRBL, the
    //steepest of the PositioNZ marks, by Kaikoura's patches) and 0.006 mm
    //in an hour (gnss_gui_datum_tests): so a million fixes of an antenna
    //that stays put are a few thousand conversions. Fixes as they come are
    //each converted)
    if(!track.isEmpty())
    {
        const double now=MapDatum::now_mjd();
        std::map<std::tuple<int,qint64,qint64,qint64>,std::array<double,3>> cells;
        track.reconvert([this,now,&cells](TrackPoint &p,double mjd)
        {
            if(!std::isfinite(mjd))mjd=MapDatum::mjd_of(p.utc);
            if(!std::isfinite(mjd))mjd=now;
            const auto key=std::make_tuple(p.frame,(qint64)std::llround(p.lat*1e5),(qint64)std::llround(p.lon*1e5),(qint64)std::floor(mjd*24));
            auto c=cells.find(key);
            if(c==cells.end())
            {
                const MapDatum::Placed pl=datum->place((MapDatum::Frame)p.frame,p.lat,p.lon,p.h,mjd,datum->comparison());
                c=cells.emplace(key,std::array<double,3>{pl.lat-p.lat,pl.lon-p.lon,pl.moved?pl.du:0.0}).first;
            }
            p.shift_lat=c->second[0];
            p.shift_lon=c->second[1];
            p.shift_h=c->second[2];
            p.lat+=p.shift_lat;
            p.lon+=p.shift_lon;
            p.h+=p.shift_h;
            p.h_msl+=p.shift_h;
        });
    }
    //the latest position (if there's one now), the base's and the module's,
    //the PPP result and the survey points
    if(last_pos.ok)
    {
        last_placed=datum->place(last_pos);
        const double du=last_placed.moved?last_placed.du:0.0;
        view->set_current_placed(last_placed);
        view->set_current(true,last_placed.lat,last_placed.lon,last_pos.sigma_h,last_pos.mode,last_pos.h_msl+du);
    }
    else if(!track.isEmpty())
    {
        //(no position now: the track's last fix says how the fixes were put
        //in the datum, for the comparison with the reference)
        const TrackPoint m=track.measured(track.size()-1);
        double mjd=MapDatum::mjd_of(m.utc);
        if(!std::isfinite(mjd))mjd=MapDatum::now_mjd();
        last_placed=datum->place((MapDatum::Frame)m.frame,m.lat,m.lon,m.h,mjd,datum->comparison());
    }
    place_base_ext();
    place_ppp(false);
    view->place_points();
    view->place_marks();
    refresh_badge();
    refresh_stats();
    refresh_key();
    view->refresh();
}

//(where the map is (the receiver, else the map's view) inside LINZ's
//deformation model's region: its notes on the model and on New Zealand's
//photos are New Zealand's alone. Not known: as inside, as before)
static bool near_nz(const MapDatum *d)
{
    double la=0,lo=0;
    return !d->here(la,lo)||MapDatum::available(MapDatum::ShowNzgd2000,la,lo);
}

void MapTab::refresh_badge()
{
    //(the map's datum by its scale; the latest position not in it: what it's
    //in, and why)
    QString b=datum->default_name();
    //(outside LINZ's model, without it, a base's datum not known: what
    //it's drawn in, as measured, and why)
    //(while LINZ's model is being fetched by itself, that instead of "no
    //deformation model"; a failed fetch keeps "no deformation model", the
    //key says why)
    const bool fetching=!datum->have_model()&&!datum->fetch_note().isEmpty()&&!datum->fetch_failed();
    if(last_pos.ok&&!last_placed.in_datum)
        b=QString("%1 as measured (%2)").arg(MapDatum::frame_name(last_placed.frame),
              (fetching&&(last_placed.note=="no deformation model"))?datum->fetch_note():last_placed.note);
    else if(!datum->have_model()&&!last_pos.ok&&near_nz(datum))b+=" · "+(fetching?datum->fetch_note():QString("no deformation model"));
    view->set_datum_badge(b);
}

void MapTab::refresh_key()
{
    //(the median's circle: past 100,000 fixes, 95% of an evenly spaced
    //100,000 of them. The track not all drawn says so on the map)
    QString k=QString("<small><span style='color:%1;font-size:large'>&#9679;</span> the latest fix, its circle twice its drms (~95%)<br>"
                      "<span style='color:%2;font-size:large'>&#10010;</span> the median of the fixes, its circle 95% of %5<br>"
                      "<span style='color:%3;font-size:large'>&#9135;</span> the track &nbsp;<span style='color:%4;font-size:large'>&#9679;</span> each fix (closer in; the dots never overlap)<br>")
                  .arg(fix_colour.name(),median_colour.name(),track_colour.name(),dot_colour.name(),
                       r95_sampled?QString("an evenly spaced 100,000 of them"):QString("them"));
    if(rtk_seen)
        k+=QString("RTK: <span style='color:%1;font-size:large'>&#9135;</span> fixed <span style='color:%2;font-size:large'>&#9135;</span> float "
                   "<span style='color:%3;font-size:large'>&#9135;</span> code only <span style='color:%4;font-size:large'>&#9135;</span> none<br>"
                   "<span style='color:%5;font-size:large'>&#9650;</span> the RTK base (click it; right click to save it as a point, go to it, copy it)<br>")
             .arg(MapView::mode_colour(4).name(),MapView::mode_colour(5).name(),MapView::mode_colour(2).name(),MapView::mode_colour(1).name(),
                  look::mode_colour(10).name());
    if(survey&&!survey->list().isEmpty())
        k+=QString("<span style='color:%1;font-size:large'>&#9660;</span> your survey points (as the track's colours; click one, right click for more), "
                   "<span style='color:%2;font-size:large'>&#9660;</span> those dropped on the map (drag them)<br>").arg(look::mode_colour(4).name(),look::mode_colour(6).name());
    if(survey&&!survey->reference_id().isEmpty())k+="<span style='color:#d32f2f;font-size:large'>&#9711;</span> the reference: the fixes are compared with it<br>";
    //(LINZ's marks, when they're shown: order by shade, beacon by shape)
    if(marks_b&&marks_b->isChecked())
        k+=QString("<span style='color:%1;font-size:large'>&#9650;</span><span style='color:%2;font-size:large'>&#9679;</span>"
                   "<span style='color:%3;font-size:large'>&#9679;</span> LINZ's geodetic marks: orders 0&ndash;2, 3&ndash;5, 6 and lower "
                   "(&#9632; a PositioNZ station, &#9650; beaconed); <span style='color:#9e9e9e;font-size:large'>&#9679;</span> grey: LINZ says "
                   "destroyed, damaged or not found<br>")
             .arg(marks::order_colour(1).name(),marks::order_colour(4).name(),marks::order_colour(8).name());
    //(the datum it's all drawn in, and from what)
    const QString v=datum->model_version();
    const QString by=QString("LINZ's deformation model%1").arg(v.isEmpty()?QString():" "+v);
    const MapDatum::Display dd=datum->display();
    const bool nz=(dd==MapDatum::ShowNzgd2000)||(dd==MapDatum::ShowNztm2000);
    //(elsewhere, as Automatic now has it: what it's drawn in, without New
    //Zealand's model and photos; a plate's frame from each one's own date)
    const gnss::DatumView *vw=MapDatum::view_of(dd);
    const gnss::DatumDef *df=vw?gnss::datum_find(vw->datum):nullptr;
    if(!near_nz(datum))
    {
        if(df&&(df->kind==gnss::DatumKind::PlateFixed))
            k+=QString("Drawn in <b>%1</b>: fixes, PPP results and points each from their own date by the plate's motion "
                       "(ITRF2020-PMM, rigid plate assumed)").arg(datum->display_name());
        else if(dd==MapDatum::ShowItrf2020Own)
            k+="Drawn in <b>ITRF2020 at each one's own epoch</b>: fixes, PPP results and points as measured (WGS84 taken as ITRF2020)";
        else k+=QString("Drawn in <b>%1</b>: today's fixes and points as they are; those of other days as measured, there being "
                        "no deformation model here to bring them to today").arg(datum->display_name());
    }
    else if(!datum->have_model()&&!datum->fetch_note().isEmpty()&&!datum->fetch_failed())
        //(LINZ's files coming by themselves: said, and that the map follows)
        k+=QString("<span style='color:#1565c0'>%1: the map is drawn in %2 when it's here. Until then fixes in WGS84 and points "
                   "in ITRF2020 are drawn as measured</span>")
           .arg((datum->fetch_note().left(1).toUpper()+datum->fetch_note().mid(1)).toHtmlEscaped(),datum->display_name());
    else if(!datum->have_model())
    {
        k+=QString("<span style='color:#c62828'>No deformation model: %1 (%2)</span>")
           .arg(nz?QString("fixes in WGS84 and points in ITRF2020 are drawn as measured, about a metre from NZGD2000's photos and map data")
                  :QString("NZGD2000 positions (RTK's from LINZ's bases) and fixes and points of other days are drawn as measured"),
                datum->model_note().toHtmlEscaped());
        //(the fetch failed: try again, or the Datums page)
        if(datum->fetch_failed())k+=" <a href='datum-retry'>Retry</a> · <a href='datum-settings'>Settings, Datums</a>";
    }
    else if(nz)
        k+=QString("Drawn in <b>NZGD2000</b>%1, as New Zealand's photos and map data are: the fixes from WGS84 at their own time, "
                   "PPP results and points from their own datum and date, by %2. Labels keep each one's own")
           .arg((dd==MapDatum::ShowNztm2000)?QString(" (coordinates as NZTM2000's northing and easting)"):QString(),by);
    else if(dd==MapDatum::ShowItrf2020Own)
        k+=QString("Drawn in <b>ITRF2020 at each one's own epoch</b>: fixes, PPP results and points as measured (WGS84 taken as ITRF2020), "
                   "NZGD2000 ones (RTK's from LINZ's bases) put at their own dates by %1; compared in ITRF2020 as at today. "
                   "The photos and map data stay in NZGD2000, about a metre away").arg(by);
    else k+=QString("Drawn in <b>%1</b>: NZGD2000 positions (RTK's from LINZ's bases) and older fixes and points moved to today "
                    "by %2%3; the photos and map data stay in NZGD2000, about a metre away")
            .arg(datum->display_name(),by,datum->then_text(dd));
    //(Automatic: what it chose, and why)
    if(datum->automatic())k+="<br><b>Automatic</b> (Settings, Map): "+datum->automatic_why().toHtmlEscaped();
    k+="</small>";
    key->setText(k);
}

void MapTab::clear_track()
{
    track.clear();
    view->refresh();
    refresh_stats();
}

QString MapTab::clear_question() const
{
    //(how many and over how long: its oldest's and newest's seconds of signal)
    const int n=track.size();
    const QString fixes=QLocale().toString(n)+((n==1)?" fix":" fixes");
    const double span=(n>=2)?track.t(n-1)-track.t(0):0.0;
    QString over;
    if(std::isfinite(span)&&(span>=3600))over=QString(" over %1 h").arg(span/3600,0,'f',1);
    else if(std::isfinite(span)&&(span>=60))over=QString(" over %1 min").arg(span/60,0,'f',0);
    else if(std::isfinite(span)&&(span>=1))over=QString(" over %1 s").arg(span,0,'f',0);
    return QString("Clear the track (%1%2) and its median?").arg(fixes,over);
}

QMessageBox *MapTab::clear_box(QWidget *parent)
{
    QMessageBox *box=new QMessageBox(QMessageBox::Question,"Clear the track",clear_question(),QMessageBox::NoButton,parent);
    box->setInformativeText("It can't be undone: export it first to keep it (GPX, KML or CSV). "
                            "Your survey points and routes stay as they are.");
    QPushButton *exp=box->addButton("Export first...",QMessageBox::ActionRole);
    exp->setObjectName("export first");
    QPushButton *clear=box->addButton("Clear",QMessageBox::DestructiveRole);
    clear->setObjectName("clear");
    box->addButton(QMessageBox::Cancel);
    box->setDefaultButton(QMessageBox::Cancel);
    return box;
}

void MapTab::ask_clear_track()
{
    //(until 8 Dec one click on the main toolbar dropped up to a day of fixes
    //and their median, unasked)
    if(track.isEmpty())return;
    for(int tries=0;tries<3;tries++)
    {
        QMessageBox *box=clear_box(window());
        box->exec();
        const QString chosen=box->clickedButton()?box->clickedButton()->objectName():QString();
        delete box;
        if(chosen=="clear")
        {
            clear_track();
            return;
        }
        if(chosen!="export first")return;
        //(exported, or not: asked again, with what's there now)
        emit export_requested();
        if(track.isEmpty())return;
    }
}

static QString compass(double deg)
{
    return compass_point(deg);
}

void MapTab::refresh_stats()
{
    //(the reference: the survey point the fixes are compared with. Its
    //coordinates are shown where it's shown, labelled; it's compared in the
    //default's datum, as the fixes are, each from its own)
    SurveyPoint ref;
    const bool have_ref=survey&&survey->reference_point(ref);
    const MapDatum::Placed rp=have_ref?datum->place(ref):MapDatum::Placed();
    const double ref_lat=rp.lat,ref_lon=rp.lon,ref_h=ref.h_msl;
    QString ref_text;
    if(have_ref)
    {
        const MapDatum::Display sd=datum->shown(ref);
        ref_text=QString("<br><b>Compared with %1</b> (the reference)<br>%2").arg(ref.name.toHtmlEscaped(),
                 datum->coordinates_text(datum->place(ref,sd),sd,MapDatum::epoch_of(ref),ref.dropped()?7:9).toHtmlEscaped());
        const heights::Height rsl=heights::sea_level(ref);
        if(rsl.ok())ref_text+="<br>"+rsl.text(point_m_dp(ref)).toHtmlEscaped();
        st.ref_h_sea=rsl.ok()?rsl.text(point_m_dp(ref)):QString();
        ref_text+=QString("<br><small>%1, measured in %2</small>").arg(point_kind(ref),ref.datum_epoch_text().toHtmlEscaped());
    }
    const QString ref_h_sea=st.ref_h_sea;
    st=TrackStats();
    st.ref_h_sea=have_ref?ref_h_sea:QString();
    st.have_ref=have_ref;
    st.cmp_datum=datum->display_name(datum->comparison());
    if(have_ref)
    {
        st.ref_name=ref.name;
        st.ref_datum=ref.datum_epoch_text();
        st.ref_lat=ref.lat;
        st.ref_lon=ref.lon;
        st.ref_h=ref_h;
        const MapDatum::Display sd=datum->shown(ref);
        MapDatum::Placed sp=datum->place(ref,sd);
        sp.h=qQNaN();
        st.ref_shown=datum->coordinates_text(sp,sd,MapDatum::epoch_of(ref),ref.dropped()?7:9);
    }
    st.total=track.size();
    if(track.isEmpty())
    {
        view->set_median(false,0,0,0);
        look::set_text(stats,"<i>No fixes yet.</i><br>"+ref_text);
        emit stats_changed();
        return;
    }
    //the median, and the spread about it: of the positions of the kind there
    //is now, never two datums at once. RTK solving: its fixed positions if
    //there are any (the rest are metres out), else its others; not: the
    //receiver's own (standalone and SBAS), not RTK's from before (another
    //datum: until 1 December a run without RTK after one with it went on
    //showing the RTK fixed ones' median). The track keeps each kind's
    //statistics as the fixes come and go (track.h): the medians exact, the
    //circle 95% of them are in exact up to 100,000 of them
    const int last=track.size()-1;
    const bool now_rtk=Position::is_rtk(track.mode(last));
    const bool any_fixed=now_rtk&&(track.count_of(Track::Fixed)>0);
    const TrackSummary sm=track.summary(now_rtk?(any_fixed?Track::Fixed:Track::Rtk):Track::Own);
    const int n=sm.n;
    const int left_out=track.size()-n;
    const double mlat=sm.lat,mlon=sm.lon,mh=sm.h_msl;
    const double mN=111320.0,mE=111320.0*std::cos(qDegreesToRadians(mlat));
    const double r95=sm.r95;
    view->set_median(median->isChecked(),mlat,mlon,r95);
    st.n=n;
    st.fixed_only=any_fixed;
    st.minutes=(sm.t_last-sm.t_first)/60.0;
    st.lat=mlat;
    st.lon=mlon;
    st.h_msl=mh;
    st.rms_e=sm.rms_e;
    st.rms_n=sm.rms_n;
    st.rms_u=sm.rms_u;
    st.r95=r95;
    st.r95_of=sm.r95_of;
    st.speed=speed;
    st.heading=heading;
    QString h=any_fixed?QString("<b>%1 RTK fixed positions</b> of %2 over %3 min<br>").arg(n).arg(track.size()).arg(st.minutes,0,'f',1):
              (now_rtk?QString("<b>%1 RTK positions</b> (none fixed yet) over %2 min<br>").arg(n).arg(st.minutes,0,'f',1):
                       QString("<b>%1 fixes</b> over %2 min<br>").arg(n).arg(st.minutes,0,'f',1));
    if(!now_rtk&&(left_out>0))h+=QString("<small>(the %1 RTK position%2 before them left out)</small><br>").arg(left_out).arg((left_out==1)?"":"s");
    //(the track full: the oldest are going)
    if(track.size()>=track.limit())h+=QString("<small>(the track keeps the newest %1 fixes, the older dropped: Settings, Map)</small><br>").arg(QLocale().toString(track.limit()));
    if(std::isfinite(speed)&&(speed>=0.3))h+=QString("moving %1 m/s towards %2&deg; (%3)<br>").arg(speed,0,'f',1).arg(heading,0,'f',0).arg(compass(heading));
    const int dp=any_fixed?9:7,dm=any_fixed?3:2;//(RTK's to the mm)
    //(the track's datum: the comparisons', each fix put in it as it came;
    //the latest not put in it (no model, outside it): as measured, said)
    st.track_datum=last_placed.in_datum?datum->display_name(datum->comparison()):
                   (MapDatum::frame_name(last_placed.frame)+(((last_placed.frame==MapDatum::Wgs84)||(last_placed.frame==MapDatum::Itrf2020))?
                                                             QString(" at each fix's time"):QString())+", as measured");
    //(its height above sea level in the one system: NZVD2016 from its height
    //above the ellipsoid (the track's EGM96 and the receiver's geoid there)
    //where NZGeoid2016 covers, else EGM96)
    QString mhs=QString("%1 m EGM96").arg(mh,0,'f',any_fixed?3:1);
    {
        const double ng=track.h(last)-track.h_msl(last);
        const heights::Height ms=(std::isfinite(ng)&&std::isfinite(mh))?heights::sea_level_at(mlat,mlon,mh+ng):heights::Height();
        if(ms.ok())mhs=ms.text(any_fixed?3:1);
    }
    st.h_sea=mhs;
    //(NZTM2000 or UTM the default: northing and easting, as the label names
    //the grid; until 8 Dec degrees under "(NZTM2000)" or "(WGS84 now in UTM ..)")
    {
        double ge=0,gn=0;
        QString gz;
        if(last_placed.in_datum&&MapDatum::grid_xy(datum->comparison(),mlat,mlon,ge,gn,&gz))
        {
            const QString z=gz.isEmpty()?QString():gz+" ";
            st.med_shown=QString("%1N %2 m, %1E %3 m").arg(z).arg(gn,0,'f',any_fixed?3:1).arg(ge,0,'f',any_fixed?3:1);
        }
        else st.med_shown=QString("%1&deg;, %2&deg;").arg(mlat,0,'f',dp).arg(mlon,0,'f',dp);
    }
    h+=QString("<br><b>Median</b> <small>(%3)</small><br>%1<br>%2<br>").arg(st.med_shown,mhs.toHtmlEscaped(),st.track_datum.toHtmlEscaped());
    //(past 100,000 of them, the circle's from an evenly spaced 100,000: said)
    const bool sampled=(sm.r95_of<n);
    const QString of=sampled?QString(" (of %1 of them, evenly spaced)").arg(QLocale().toString(sm.r95_of)):QString();
    h+=QString("<br><b>Spread about it</b> (rms)<br>east %1 m, north %2 m, up %3 m<br>95% of them within %4 m of it%5<br>")
       .arg(st.rms_e,0,'f',dm).arg(st.rms_n,0,'f',dm).arg(st.rms_u,0,'f',dm).arg(r95,0,'f',dm).arg(of);
    if(sampled!=r95_sampled)
    {
        r95_sampled=sampled;
        refresh_key();
    }
    if(have_ref)
    {
        //(both in the map's datum: the fixes as they came, the reference
        //placed there)
        const double pe=(mlon-ref_lon)*mE,pn=(mlat-ref_lat)*mN;
        const double le=(track.lon(last)-ref_lon)*mE,ln=(track.lat(last)-ref_lat)*mN;
        st.ref_e=pe;
        st.ref_n=pn;
        //(up above the ellipsoid, both in the map's datum: the median's from
        //its height above sea level and the receiver's geoid there, so a
        //reference whose height above sea level is another geoid's
        //(NZVD2016, a PPP point's) is compared all the same; else above sea
        //level)
        //The fixes are the antenna's and the reference is a mark's (a point's
        //heights are its mark's): the pole (Settings, Survey: the antenna's
        //height above the mark) is taken off the fixes, as Navigate's cut and
        //fill and Mark point take it off
        const double n_geoid=track.h(last)-track.h_msl(last);
        const double pole=SurveySettings::load().antenna_height;
        double up=qQNaN();
        if(std::isfinite(rp.h)&&std::isfinite(mh+n_geoid))up=(mh+n_geoid-pole)-rp.h;
        else if(std::isfinite(ref_h))up=(mh-pole)-(ref_h+(rp.moved?rp.du:0.0));
        st.ref_u=up;
        st.pole=pole;
        st.latest_from_ref=std::hypot(le,ln);
        h+=ref_text;
        h+=QString("<br>the median is <b>%1 m</b> %2 of it<br>(east %3 m, north %4 m")
           .arg(std::hypot(pe,pn),0,'f',2).arg(compass(qRadiansToDegrees(std::atan2(pe,pn)))).arg(pe,0,'f',2).arg(pn,0,'f',2);
        if(std::isfinite(up))h+=QString(", up %1 m").arg(up,0,'f',any_fixed?3:1);
        h+=QString(")<br>the latest fix is %1 m from it").arg(st.latest_from_ref,0,'f',2);
        if(std::isfinite(up)&&(pole!=0))h+=QString("<br><small>up from the ground under the pole: its %1 m (Settings, Survey) taken off the fixes</small>").arg(pole,0,'f',3);
        //(in one datum, the map's; or, one of them not in it, why: about a
        //metre between NZGD2000 and WGS84 here)
        st.cmp_note=MapDatum::apart_why(last_placed,rp);
        if(st.cmp_note.isEmpty())h+=QString("<br><small>both in %1</small>").arg(st.cmp_datum.toHtmlEscaped());
        else h+=QString("<br><small>(it and the fixes aren't both in %1: %2; about a metre out)</small>").arg(st.cmp_datum.toHtmlEscaped(),st.cmp_note.toHtmlEscaped());
    }
    look::set_text(stats,h);
    emit stats_changed();
}

void MapTab::set_points(SurveyPoints *p)
{
    survey=p;
    //(the points placed in the map's datum again before anything else
    //looks at them: connected first)
    connect(p,&SurveyPoints::changed,view,&MapView::place_points);
    view->set_points(&p->list());
    //(the reference: ringed, and the statistics against it)
    auto ref=[this]
    {
        view->set_reference(survey->reference_id());
        refresh_stats();
        refresh_key();
    };
    connect(p,&SurveyPoints::reference_changed,this,ref);
    connect(p,&SurveyPoints::changed,this,ref);
    ref();
    connect(view,&MapView::point_dropped,p,&SurveyPoints::add_dropped);
    //(a route made on the map: points dropped for it, taken off, or not wanted)
    connect(view,&MapView::route_drop,this,[this](double lat,double lon){view->route_add(survey->add_dropped(lat,lon),true);});
    //(a LINZ mark on the route: its copy in the points, kept with the route
    //or not, as a point that was there before)
    connect(view,&MapView::route_mark,this,[this](int k)
    {
        GeodeticMarks *g=GeodeticMarks::shared();
        if((k>=0)&&(k<g->list().size()))view->route_add(linz_point(g->list().at(k)),false);
    });
    //(the route tool's points are ids: their rows now, those still there)
    auto rows_of=[this](const QStringList &ids)
    {
        QList<int> r;
        for(const QString &id:ids)if(survey->row_of(id)>=0)r.push_back(survey->row_of(id));
        return r;
    };
    //(points dropped for it, not wanted: those that have since gone on a
    //route (the Routes tab, while this one was being made) stay)
    auto not_on_routes=[this](const QStringList &ids)
    {
        QStringList o;
        for(const QString &id:ids)
        {
            bool on=false;
            for(const SurveyRoute &r:survey->routes())on=on||r.points.contains(id);
            if(!on)o.push_back(id);
        }
        return o;
    };
    connect(view,&MapView::route_undrop,this,[this,rows_of,not_on_routes](const QString &id){survey->remove(rows_of(not_on_routes({id})));});
    connect(view,&MapView::route_cancelled,this,[this,rows_of,not_on_routes](const QStringList &ids){survey->remove(rows_of(not_on_routes(ids)));});
    connect(view,&MapView::route_finished,this,[this,rows_of,not_on_routes](const QStringList &ids,const QStringList &dropped)
    {
        const QList<int> rows=rows_of(ids);
        if(rows.size()<2)
        {
            //(points deleted meanwhile: too few left for a route, those dropped for it go)
            survey->remove(rows_of(not_on_routes(dropped)));
            return;
        }
        const QString name=survey->next_route_name();
        const QString id=survey->add_route(name,rows,rows_of(dropped));
        QStringList names;
        for(int r:rows)if((r>=0)&&(r<survey->list().size()))names<<survey->list().at(r).name;
        emit note(name+" made: "+names.join(", ")+" (the Navigate tab takes you along it; renamed, reordered or run again on the Routes tab)");
        emit route_made(id);
    });
    connect(p,&SurveyPoints::routes_changed,this,&MapTab::redraw_route);
    connect(p,&SurveyPoints::changed,this,&MapTab::redraw_route);
    redraw_route();
    connect(view,&MapView::point_moved,p,&SurveyPoints::move_dropped);
    connect(p,&SurveyPoints::changed,this,[this]
    {
        view->set_chosen_point(-1);
        view->refresh();
        refresh_key();
    });
    refresh_key();
}

void MapTab::show_route(const QString &route_id,bool go)
{
    shown_route=route_id;
    redraw_route();
    if(!go||!survey)return;
    //(the map on all of it, not following the fix away from it, its first point ringed)
    show_route_b->setChecked(true);
    QVector<QPointF> ll;
    int first=-1;
    for(int r:survey->route_rows(route_id))if((r>=0)&&(r<survey->list().size()))
    {
        ll.push_back(view->point_ll(r));
        if(first<0)first=r;
    }
    if(ll.isEmpty())return;
    follow->setChecked(false);
    view->fit(ll);
    view->set_chosen_point(first);
}

void MapTab::set_followed_route(const QString &route_id)
{
    followed_route=route_id;
    shown_route.clear();
    redraw_route();
}

void MapTab::redraw_route()
{
    //(the one shown from the Routes tab, else the one followed: one shown
    //and then deleted gave none at all, with one still followed)
    int i=survey?survey->route_index(shown_route):-1;
    const QString id=(i>=0)?shown_route:followed_route;
    if(i<0)i=survey?survey->route_index(followed_route):-1;
    if(i<0)view->set_route({},0);
    else view->set_route(survey->route_rows(id),survey->routes().at(i).at);
}

void MapTab::show_point(int row)
{
    if(!survey||(row<0)||(row>=survey->list().size()))return;
    follow->setChecked(false);
    //(where the map draws it: in its datum)
    const QPointF ll=view->point_ll(row);
    view->centre_on(ll.x(),ll.y(),qMax(view->zoom_level(),19));
    view->set_chosen_point(row);
}

void MapTab::show_ppp(double lat,double lon,double sigma_e,double sigma_n,const QString &label,const QDateTime &epoch,double h)
{
    ppp_m.have=true;
    ppp_m.lat=lat;
    ppp_m.lon=lon;
    ppp_m.h=h;
    ppp_m.se=sigma_e;
    ppp_m.sn=sigma_n;
    ppp_m.epoch=epoch;
    ppp_m.label=label;
    //(the fix following would move the map away from it)
    follow->setChecked(false);
    place_ppp(true);
}

void MapTab::place_ppp(bool centre)
{
    //(not one taken off the map since, with a right click)
    if(!ppp_m.have||(!centre&&!view->showing_ppp()))return;
    //(ITRF2020 at its epoch, drawn in the default datum (NZGD2000: on the
    //photo, with the NZGD2000 points), measured where it's compared; its
    //label says what it was and what it's shown in)
    const double mjd=MapDatum::mjd_of(ppp_m.epoch);
    const MapDatum::Placed pl=datum->place(MapDatum::Itrf2020,ppp_m.lat,ppp_m.lon,ppp_m.h,mjd);
    const MapDatum::Placed cp=datum->place(MapDatum::Itrf2020,ppp_m.lat,ppp_m.lon,ppp_m.h,mjd,datum->comparison());
    //("PPP 6 Dec · NZGD2000, from ITRF2020 at 6 Dec 2026 12:00 UTC")
    const QString label=ppp_m.label+" · "+datum->datum_label(pl,datum->display(),mjd);
    view->set_ppp(true,pl.lat,pl.lon,ppp_m.se,ppp_m.sn,label,pl.h,&cp);
    if(centre)view->centre_on(pl.lat,pl.lon,qMax(view->zoom_level(),17));
}

void MapTab::clear_ppp()
{
    ppp_m.have=false;
    view->clear_ppp();
}

bool MapTab::export_track(const QString &file,QString &error) const
{
    QFile f(file);
    if(!f.open(QIODevice::WriteOnly|QIODevice::Text))
    {
        error="Can't write "+file+": "+f.errorString();
        return false;
    }
    QTextStream o(&f);
    //(each fix as the receiver gave it, in its own datum: the map's datum is
    //the map's)
    if(file.endsWith(".kml",Qt::CaseInsensitive))
    {
        o<<"<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<kml xmlns=\"http://www.opengis.net/kml/2.2\"><Document><name>JGNSS track</name>\n"
           "<Placemark><name>track</name><LineString><altitudeMode>absolute</altitudeMode><coordinates>\n";
        for(int i=0;i<track.size();i++)
        {
            const TrackPoint t=track.measured(i);
            o<<QString::number(t.lon,'f',8)<<","<<QString::number(t.lat,'f',8)<<","<<QString::number(t.h_msl,'f',2)<<"\n";
        }
        o<<"</coordinates></LineString></Placemark></Document></kml>\n";
    }
    else if(file.endsWith(".csv",Qt::CaseInsensitive))
    {
        o<<"t_s,utc,lat_deg,lon_deg,height_m,height_msl_m\n";
        for(int i=0;i<track.size();i++)
        {
            const TrackPoint t=track.measured(i);
            o<<QString::number(t.t,'f',3)<<","<<t.utc<<","<<QString::number(t.lat,'f',9)<<","<<QString::number(t.lon,'f',9)<<","
             <<QString::number(t.h,'f',3)<<","<<QString::number(t.h_msl,'f',3)<<"\n";
        }
    }
    else
    {
        //(GPX's elevation is above sea level)
        o<<"<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"JGNSS\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n<trk><name>JGNSS track</name><trkseg>\n";
        for(int i=0;i<track.size();i++)
        {
            const TrackPoint t=track.measured(i);
            o<<"<trkpt lat=\""<<QString::number(t.lat,'f',8)<<"\" lon=\""<<QString::number(t.lon,'f',8)<<"\"><ele>"<<QString::number(t.h_msl,'f',2)<<"</ele>";
            if(!t.utc.isEmpty())o<<"<time>"<<t.utc<<"</time>";
            o<<"</trkpt>\n";
        }
        o<<"</trkseg></trk>\n</gpx>\n";
    }
    o.flush();
    if(f.error()!=QFileDevice::NoError)
    {
        error="Couldn't write all of "+file+": "+f.errorString();
        return false;
    }
    return true;
}
