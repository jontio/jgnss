#include "mapdatum.h"
#include "geodesy.h"
#include "points.h"
#include "pppjob.h"
#include "receiversettings.h"
#include "timeshown.h"

#include "../../src/gnss/datum.h"
#include "../../src/gnss/datums.h"
#include "../../src/gnss/sources.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QSettings>
#include <QTimeZone>
#include <QTimer>

#include <cmath>
#include <mutex>
#include <thread>
#include <vector>

namespace {

//(the framework's New Zealand datum, grid and heights, and the ITRF2014
//it's compared in: the catalogue's, looked up once)
const gnss::DatumDef &nz_def()
{
    static const gnss::DatumDef *d=gnss::datum_find("nzgd2000");
    return *d;
}

const gnss::DatumDef &itrf2014_def()
{
    static const gnss::DatumDef *d=gnss::datum_find("itrf2014");
    return *d;
}

const gnss::HeightDef &nzvd2016_def()
{
    static const gnss::HeightDef *h=gnss::height_find("nzvd2016");
    return *h;
}

const gnss::GridDef &nztm_def()
{
    static const gnss::GridDef *g=gnss::grid_find("nztm2000");
    return *g;
}

//(the framework's views by display number: the six the GUI always had
//keep theirs, the rest follow from 6 in the catalogue's order)
const std::vector<const gnss::DatumView*> &views_by_display()
{
    static const std::vector<const gnss::DatumView*> v=[]
    {
        static const char *classic[6]={"nzgd2000","itrf2020-today","nztm2000","itrf2020-own","wgs84","itrf2014-today"};
        std::vector<const gnss::DatumView*> w;
        for(const char *k:classic)w.push_back(gnss::datum_view_find(k));
        for(const gnss::DatumView &x:gnss::datum_views())
        {
            bool c=false;
            for(const char *k:classic)c=c||(x.key==k);
            if(!c)w.push_back(&x);
        }
        return w;
    }();
    return v;
}

}

//(whether the MapDatum a geoid's being read for is still there: the thread
//reading it tells it only while it is)
struct MapDatum::Life
{
    std::mutex m;
    bool alive=true;
};

//(today's noon, UTC: ITRF2020's date "as at today")
static double today_noon()
{
    return std::floor(MapDatum::now_mjd())+0.5;
}

MapDatum::Frame MapDatum::frame_of(const QString &datum)
{
    const QString d=datum.trimmed();
    const QString u=d.toUpper();
    if((u=="WGS84")||(u=="WGS 84"))return Wgs84;
    if(u=="NZGD2000")return Nzgd2000;
    gnss::Itrf f=gnss::Itrf::Itrf96;
    if(!d.isEmpty()&&gnss::itrf_from_name(d.toStdString(),f)&&(f==gnss::Itrf::Itrf2020))return Itrf2020;
    return AsMeasured;
}

MapDatum::Display MapDatum::display_of(const QString &key)
{
    for(const Display d:displays())if(display_key(d)==key)return d;
    return ShowNzgd2000;
}

QString MapDatum::display_key(Display d)
{
    const gnss::DatumView *v=view_of(d);
    return v?QString::fromStdString(v->key):QString("nzgd2000");
}

QList<MapDatum::Display> MapDatum::displays()
{
    //(the catalogue's order: New Zealand's, the ITRFs, UTM, the plates)
    QList<Display> l;
    const std::vector<const gnss::DatumView*> &v=views_by_display();
    for(const gnss::DatumView &x:gnss::datum_views())
        for(size_t i=0;i<v.size();i++)
            if(v[i]==&x)l<<(Display)i;
    return l;
}

const gnss::DatumView *MapDatum::view_of(Display d)
{
    const std::vector<const gnss::DatumView*> &v=views_by_display();
    const int i=(int)d;
    return ((i>=0)&&((size_t)i<v.size()))?v[(size_t)i]:nullptr;
}

QString MapDatum::group_of(Display d)
{
    const gnss::DatumView *v=view_of(d);
    return v?QString::fromStdString(v->group):QString();
}

bool MapDatum::grid_display(Display d)
{
    const gnss::DatumView *v=view_of(d);
    return v&&!v->grid.empty();
}

bool MapDatum::available(Display d,double lat,double lon,QString *why)
{
    const gnss::DatumView *v=view_of(d);
    if(!v||!std::isfinite(lat)||!std::isfinite(lon))return true;
    std::string w;
    if(gnss::datum_view_covers(*v,lat,lon,&w))return true;
    if(why)*why=QString::fromStdString(w);
    return false;
}

bool MapDatum::here(double &lat,double &lon,bool *receiver) const
{
    if(receiver)*receiver=false;
    if(std::isfinite(here_lat)&&std::isfinite(here_lon))
    {
        lat=here_lat;
        lon=here_lon;
        if(receiver)*receiver=true;
        return true;
    }
    //(the map's view, as it keeps it: its centre in the map's world
    //coordinates, 256 across, Web Mercator's)
    QSettings st;
    if(!st.contains("map/cx")||!st.contains("map/cy"))return false;
    const double cx=st.value("map/cx").toDouble(),cy=st.value("map/cy").toDouble();
    if(!std::isfinite(cx)||!std::isfinite(cy))return false;
    lon=cx/256.0*360.0-180.0;
    lat=std::asin(std::tanh((0.5-cy/256.0)*2*M_PI))*180/M_PI;
    return std::isfinite(lat)&&std::isfinite(lon);
}

namespace {

//(the plates' stable interiors, where Automatic takes ITRF2020 fixed to the
//plate (ITRF2020-PMM's code): boxes, south to north and west to east in
//degrees (east past 180 as New Zealand's box is), typed by hand from the
//plates' outlines (nothing downloaded), each kept well inside its plate,
//off the zones along its edges that deform by more than a few mm a year,
//where a rigid plate drifts by cm a year and WGS84 now is taken instead.
//Conservative on purpose: a place near an edge, even a city on the plate
//(Lahore, Almaty, Cordoba, Nairobi), gets WGS84 now)
struct PlateBox
{
    const char *plate;
    gnss::DatumBox box;
    const char *where;
};
const PlateBox kInteriors[]=
{
    {"AUST",{-44.0,-10.0,112.0,154.0},"Australia"},
    {"EURA",{43.0,63.0,-11.0,30.0},"western, central or northern Europe"},
    {"EURA",{63.0,81.0,4.0,34.0},"Scandinavia's north or Svalbard"},
    {"EURA",{36.0,43.0,-10.0,3.5},"Iberia"},
    {"EURA",{45.0,78.0,30.0,87.0},"eastern Europe, Russia or Kazakhstan west of the Altai"},
    {"EURA",{50.0,78.0,87.0,100.0},"Siberia west of Lake Baikal"},
    {"NOAM",{24.0,84.0,-105.5,-50.0},"North America east of the Rockies"},
    {"NOAM",{49.0,72.0,-120.0,-105.5},"the Canadian prairies"},
    {"NOAM",{67.0,84.0,-74.0,-10.0},"northern Greenland"},
    {"NOAM",{59.0,67.0,-74.0,-30.0},"southern Greenland"},
    {"SOAM",{-35.0,9.0,-62.0,-30.0},"South America east of the Andes"},
    {"SOAM",{-52.0,-35.0,-68.0,-56.0},"the Pampas or eastern Patagonia"},
    {"NUBI",{5.0,31.0,-26.0,28.0},"Africa west of the East African Rift"},
    {"NUBI",{-35.0,5.0,-10.0,28.0},"Africa west of the East African Rift"},
    {"NUBI",{-35.0,-10.0,28.0,33.5},"southern Africa"},
    {"NUBI",{-35.0,-16.0,33.5,36.0},"southern Africa"},
    {"NUBI",{22.0,31.6,28.0,32.0},"Egypt west of the Gulf of Suez"},
    {"SOMA",{-12.0,4.0,38.5,52.0},"Africa east of the Rift"},
    {"SOMA",{4.0,11.0,42.5,52.0},"Somalia"},
    {"INDI",{5.0,29.0,69.0,80.0},"India south of the Himalaya"},
    {"INDI",{5.0,27.5,80.0,84.0},"India south of the Himalaya"},
    {"INDI",{5.0,26.3,84.0,88.5},"India south of the Himalaya"},
    {"ARAB",{21.0,28.0,39.0,56.0},"Arabia"},
    {"ARAB",{16.0,21.0,42.0,56.0},"Arabia"},
    {"ARAB",{14.0,16.0,43.5,52.0},"Yemen"},
    {"ARAB",{16.0,24.5,56.0,60.0},"Oman"},
    {"ANTA",{-90.0,-65.0,-180.0,180.0},"Antarctica"},
    {"PCFC",{0.0,35.0,160.0,190.0},"the central Pacific"},
    {"PCFC",{-30.0,35.0,190.0,230.0},"the central Pacific"},
};

}

QString MapDatum::plate_interior(double lat,double lon,QString *where)
{
    for(const PlateBox &b:kInteriors)
        if(gnss::datum_boxes_cover({b.box},lat,lon))
        {
            if(where)*where=b.where;
            return b.plate;
        }
    if(where)where->clear();
    return QString();
}

MapDatum::Display MapDatum::automatic_at(double lat,double lon,QString *why)
{
    if(!std::isfinite(lat)||!std::isfinite(lon))
    {
        if(why)*why="where the receiver is isn't known yet: NZGD2000 until it is";
        return ShowNzgd2000;
    }
    //(a national datum fixed to the ground, built in, needing no account:
    //New Zealand's)
    if(gnss::datum_covers(nz_def(),lat,lon))
    {
        if(why)*why="in New Zealand: NZGD2000, LINZ's datum, fixed to the ground there";
        return ShowNzgd2000;
    }
    QString where;
    const QString plate=plate_interior(lat,lon,&where);
    const gnss::PlatePole *pole=plate.isEmpty()?nullptr:gnss::pmm_plate(plate.toStdString());
    if(pole)
    {
        const QString key="plate-"+plate.toLower();
        for(const Display d:displays())
            if(display_key(d)==key)
            {
                if(why)*why=QString("in %1, on the %2 plate's stable interior, where no national datum is built in yet: "
                                    "ITRF2020 fixed to that plate, which holds still with the ground there (rigid plate "
                                    "assumed: ITRF2020-PMM fits it to under half a mm a year)").arg(where,QString::fromLatin1(pole->name));
                return d;
            }
    }
    if(why)*why="on no plate's stable interior (near a plate's edge, or where the ground deforms by tens of mm a year against any "
                "rigid plate), with no national datum built in: WGS84 now";
    return ShowWgs84Today;
}

bool MapDatum::choose_automatic()
{
    double la=qQNaN(),lo=qQNaN();
    bool rx=false;
    const bool known=here(la,lo,&rx);
    QString why;
    const Display d=automatic_at(known?la:qQNaN(),known?lo:qQNaN(),&why);
    if(known)why=(rx?"the receiver is ":"the map's view (no fix yet) is ")+why;
    auto_rx=known&&rx;
    const bool ch=(d!=disp)||(why!=auto_why_);
    disp=d;
    auto_why_=why;
    return ch;
}

QString MapDatum::default_name() const
{
    return display_name(disp)+(auto_?" (automatic)":"");
}

void MapDatum::set_automatic(double lat,double lon,double t)
{
    here_lat=lat;
    here_lon=lon;
    auto_=true;
    today_mjd=std::isfinite(t)?t:today_noon();
    choose_automatic();
    emit changed();
}

MapDatum::Display MapDatum::comparison() const
{
    return (disp==ShowItrf2020Own)?ShowItrf2020Today:disp;
}

MapDatum::Display MapDatum::shown(const SurveyPoint &p) const
{
    return p.show_datum.isEmpty()?disp:display_of(p.show_datum);
}

double MapDatum::epoch_of(const SurveyPoint &p)
{
    const double e=mjd_of(p.epoch);
    return std::isfinite(e)?e:mjd_of(p.utc);
}

MapDatum::MapDatum(QObject *parent):QObject(parent),engine(new gnss::DatumEngine),life(std::make_shared<Life>())
{
    today_mjd=today_noon();
    note_="no deformation model loaded";
    geoid_note_="NZGeoid2016 not loaded";
}

MapDatum::~MapDatum()
{
    //(a geoid still being read: its thread tells nothing to this one gone)
    std::lock_guard<std::mutex> l(life->m);
    life->alive=false;
}

bool MapDatum::geoid_n(double lat,double lon,double &n) const
{
    //(NZVD2016's geoid, through the framework: NZGeoid2016 as given it)
    return geoid_&&engine->undulation(nzvd2016_def(),lat,lon,n);
}

QString MapDatum::geoid_name() const
{
    return geoid_?QString::fromStdString(geoid_->name()):QString();
}

bool MapDatum::use_geoid(const QString &path,QString &error)
{
    geoid_pinned=true;
    geoid_.reset();
    engine->set_geoid("nzgeoid2016",nullptr);
    geoid_path_=path;
    if(path.isEmpty())
    {
        geoid_note_="no geoid";
        error=geoid_note_;
        emit changed();
        return false;
    }
    auto g=std::make_shared<gnss::GeoidGrid>();
    std::string err;
    const bool ok=g->load(QFile::encodeName(path).toStdString(),err);
    if(ok)
    {
        geoid_=g;
        engine->set_geoid("nzgeoid2016",geoid_.get());
        geoid_note_.clear();
    }
    else geoid_note_=QString("NZGeoid2016 %1 doesn't load (%2)").arg(QDir::toNativeSeparators(path),QString::fromStdString(err));
    error=geoid_note_;
    emit changed();
    return ok;
}

void MapDatum::load_geoid(const QString &path)
{
    geoid_path_=path;
    const QFileInfo fi(path);
    const bool there=!path.isEmpty()&&fi.exists();
    geoid_size_=there?fi.size():-1;
    geoid_time_=there?fi.lastModified():QDateTime();
    if(!there)
    {
        //(none, or not fetched yet: heights above sea level are EGM96's)
        const bool had=(bool)geoid_;
        geoid_.reset();
        engine->set_geoid("nzgeoid2016",nullptr);
        geoid_note_=path.isEmpty()?QString("no GEOID source (Settings, PPP: Sources) for NZGeoid2016")
                                  :QString("NZGeoid2016 isn't in the products' cache yet (%1): Settings, Datums downloads it")
                                   .arg(QDir::toNativeSeparators(path));
        if(had)emit changed();
        return;
    }
    if(geoid_loading_==path)return;
    geoid_loading_=path;
    //(read on a thread of its own: 38 MB of text, a second or so; the one
    //loaded before stays in use meanwhile)
    std::shared_ptr<Life> lf=life;
    MapDatum *self=this;
    const std::string p=QFile::encodeName(path).toStdString();
    std::thread([lf,self,p,path]
    {
        auto g=std::make_shared<gnss::GeoidGrid>();
        std::string err;
        const bool ok=g->load(p,err);
        std::shared_ptr<const gnss::GeoidGrid> got;
        if(ok)got=g;
        const QString e=QString::fromStdString(err);
        std::lock_guard<std::mutex> l(lf->m);
        if(lf->alive)QMetaObject::invokeMethod(self,[self,path,got,e]{self->geoid_read(path,got,e);},Qt::QueuedConnection);
    }).detach();
}

void MapDatum::geoid_read(const QString &path,std::shared_ptr<const gnss::GeoidGrid> g,const QString &error)
{
    if(geoid_loading_==path)geoid_loading_.clear();
    //(another file asked for since, or one given by use_geoid: not this)
    if(geoid_pinned||(path!=geoid_path_))return;
    geoid_=g;
    engine->set_geoid("nzgeoid2016",geoid_.get());
    geoid_note_=g?QString():QString("NZGeoid2016 %1 doesn't load (%2)").arg(QDir::toNativeSeparators(path),error);
    emit changed();
}

MapDatum *MapDatum::shared()
{
    static MapDatum *one=nullptr;
    if(!one)
    {
        one=new MapDatum(QCoreApplication::instance());
        QObject::connect(one,&QObject::destroyed,[]{one=nullptr;});
        one->reload();
        //(the model's file looked at every minute: one gnss_ppp or the
        //Datums page has fetched since, or replaced with a newer, is loaded;
        //and ITRF2020's "today" kept today)
        one->timer=new QTimer(one);
        connect(one->timer,&QTimer::timeout,one,&MapDatum::reload);
        one->timer->start(60000);
    }
    return one;
}

bool MapDatum::load(const QString &path)
{
    model.reset();
    engine->set_model("nzgd2000-model",nullptr);
    path_=path;
    //(LINZ's zip, or a folder holding its model.csv, as the library reads)
    const QFileInfo fi(path);
    const bool there=!path.isEmpty()&&fi.exists();
    size_=there?fi.size():-1;
    time_=there?fi.lastModified():QDateTime();
    if(path.isEmpty())
    {
        note_="no deformation model";
        return false;
    }
    if(!there)
    {
        note_=QString("LINZ's deformation model isn't in the products' cache yet (%1): Settings, Datums downloads it")
              .arg(QDir::toNativeSeparators(path));
        return false;
    }
    auto m=std::make_shared<gnss::DeformationModel>();
    std::string err;
    if(!m->load(QFile::encodeName(path).toStdString(),err))
    {
        note_=QString("LINZ's deformation model %1 doesn't load (%2)").arg(QDir::toNativeSeparators(path),QString::fromStdString(err));
        return false;
    }
    model=m;
    engine->set_model("nzgd2000-model",model.get());
    note_.clear();
    return true;
}

void MapDatum::reload()
{
    bool ch=false;
    //(Automatic: chosen where the receiver is, again each time, so a fix
    //gone elsewhere, or the map's view before one, is followed)
    const QString key=MapSettings::load().datum;
    const bool a=(key=="auto");
    if(a!=auto_)
    {
        auto_=a;
        ch=true;
    }
    if(auto_)ch=choose_automatic()||ch;
    else
    {
        auto_why_.clear();
        const Display d=display_of(key);
        if(d!=disp)
        {
            disp=d;
            ch=true;
        }
    }
    const double t=today_noon();
    if(t!=today_mjd)
    {
        today_mjd=t;
        ch=ch||(disp==ShowItrf2020Today);
    }
    //(the model's file and the geoid's: the products' cache's datum folder,
    //each named by its source as gnss_datum names it (a sources.conf from
    //before the kinds has none yet: gnss_ppp adds the defaults on its next
    //run, so those are the ones)
    QSettings st;
    const QString cache=pppjob::absolute_dir(pppjob::load_settings(st).cache_dir);
    auto cached=[&cache](const char *kind)
    {
        QString path;
        if(cache.isEmpty())return path;
        gnss::Sources src;
        std::string err;
        const QString sf=pppjob::sources_file(cache);
        std::vector<std::string> urls;
        if(QFileInfo::exists(sf)&&src.read(QFile::encodeName(sf).toStdString(),err))urls=src.urls(kind,"any","",0,0,0,0);
        if(urls.empty())urls=gnss::Sources::defaults().urls(kind,"any","",0,0,0,0);
        const std::string name=gnss::datum_url_file_name(urls);
        if(!name.empty())path=QDir(cache).filePath("datum/"+QString::fromStdString(name));
        return path;
    };
    //(the geoid given by use_geoid: kept)
    if(!geoid_pinned)
    {
        const QString gp=cached("GEOID");
        const QFileInfo gi(gp);
        const bool gthere=!gp.isEmpty()&&gi.exists();
        const bool gsame=(gp==geoid_path_)&&(gthere?((gi.size()==geoid_size_)&&(gi.lastModified()==geoid_time_)):(geoid_size_<0));
        if(!gsame)load_geoid(gp);
        if(gp.isEmpty()&&cache.isEmpty())geoid_note_="no products' cache (Settings, PPP), where NZGeoid2016 is kept";
    }
    //(a model given by use_model: kept)
    if(pinned)
    {
        if(ch)emit changed();
        return;
    }
    //the model's file: the products' cache's datum folder, named by its
    //DEFMODEL source
    const QString path=cached("DEFMODEL");
    const QFileInfo fi(path);
    const bool there=!path.isEmpty()&&fi.exists();
    const bool same=(path==path_)&&(there?((fi.size()==size_)&&(fi.lastModified()==time_)):(size_<0));
    if(!looked||!same)
    {
        looked=true;
        load(path);
        if(path.isEmpty())note_=cache.isEmpty()?QString("no products' cache (Settings, PPP), where LINZ's deformation model is kept")
                                                :QString("no DEFMODEL source (Settings, PPP: Sources) for LINZ's deformation model");
        ch=true;
    }
    if(ch)emit changed();
}

bool MapDatum::use_model(const QString &path,QString &error)
{
    pinned=true;
    const bool ok=load(path);
    error=note_;
    emit changed();
    return ok;
}

void MapDatum::set_display(Display d,double t)
{
    auto_=false;
    auto_why_.clear();
    disp=d;
    today_mjd=std::isfinite(t)?t:today_noon();
    emit changed();
}

QString MapDatum::model_version() const
{
    return model?QString::fromStdString(model->version()):QString();
}

QString MapDatum::model_note() const
{
    if(model||fetch_note_.isEmpty())return note_;
    return fetch_failed_?note_+"; "+fetch_note_:fetch_note_;
}

QString MapDatum::geoid_note() const
{
    if(geoid_||fetch_note_.isEmpty()||geoid_note_.isEmpty())return geoid_note_;
    return fetch_failed_?geoid_note_+"; "+fetch_note_:fetch_note_;
}

void MapDatum::set_fetch_note(const QString &note,bool failed)
{
    if((note==fetch_note_)&&(failed==fetch_failed_))return;
    fetch_note_=note;
    fetch_failed_=failed;
    emit fetch_changed();
}

//(a further view's names: its catalogue name, "as at today" dated)
static bool further(MapDatum::Display d)
{
    return (int)d>=6&&MapDatum::view_of(d);
}

QString MapDatum::display_name(Display d) const
{
    const QString today=mjd_text(today_mjd,false);
    if(further(d))
    {
        const gnss::DatumView *v=view_of(d);
        const gnss::DatumDef *dd=gnss::datum_find(v->datum);
        if(v->grid=="utm")return "WGS84 now in UTM (as ITRF2020 at "+today+")";
        if(dd&&(dd->kind==gnss::DatumKind::Dynamic))return QString::fromStdString(dd->name)+" at "+today;
        return dd?QString::fromStdString(dd->name):QString::fromStdString(v->name);
    }
    switch(d)
    {
    case ShowNztm2000:return "NZTM2000";
    case ShowItrf2020Own:return "ITRF2020 at its own epoch";
    case ShowItrf2020Today:return "ITRF2020 at "+today;
    case ShowWgs84Today:return "WGS84 now (as ITRF2020 at "+today+")";
    case ShowItrf2014Today:return "ITRF2014 at "+today;
    case ShowNzgd2000:break;
    }
    return "NZGD2000";
}

QString MapDatum::choice_name(Display d) const
{
    const QString today=mjd_text(today_mjd,false);
    if(further(d))
    {
        const gnss::DatumView *v=view_of(d);
        const QString n=QString::fromStdString(v->name);
        return (v->epoch=="today")&&(v->grid.empty())?n+" ("+today+")":n;
    }
    switch(d)
    {
    case ShowNztm2000:return "NZTM2000 (northing, easting)";
    case ShowItrf2020Own:return "ITRF2020 at its own epoch";
    case ShowItrf2020Today:return "ITRF2020 as at today ("+today+")";
    case ShowWgs84Today:return "WGS84 now (ITRF2020 as at today)";
    case ShowItrf2014Today:return "ITRF2014 as at today ("+today+")";
    case ShowNzgd2000:break;
    }
    return "NZGD2000";
}

MapDatum::Placed MapDatum::place(Frame f,double lat,double lon,double h,double mjd,Display d) const
{
    Placed p;
    p.lat=lat;
    p.lon=lon;
    p.h=h;
    p.frame=f;
    if(!std::isfinite(lat)||!std::isfinite(lon))
    {
        p.note="no position";
        return p;
    }
    if(f==AsMeasured)
    {
        p.note="its datum isn't known";
        return p;
    }
    //(the framework's further views: their own way)
    if(further(d))return place_view(f,lat,lon,h,mjd,d);
    //ITRF2014 as at today: ITRF2020 as at today, then the framework's
    //ITRF2014 at today's date (LINZ's two rows through ITRF96, which are
    //IERS's ITRF2020 to ITRF2014 to 2 nm)
    if(d==ShowItrf2014Today)
    {
        Placed q=place(f,lat,lon,h,mjd,ShowItrf2020Today);
        if(!q.in_datum)return q;
        const double h0=std::isfinite(h)?h:0.0;
        const double qh=std::isfinite(q.h)?q.h:h0+q.du;
        double x[3];
        geodesy::lla_to_ecef(q.lat,q.lon,qh,x[0],x[1],x[2]);
        gnss::DatumCoords c14;
        engine->to_datum(itrf2014_def(),x,today_mjd,c14);
        const double *x14=c14.xyz;
        double olat=0,olon=0,oh=0;
        geodesy::ecef_to_lla(x14[0],x14[1],x14[2],olat,olon,oh);
        double me=0,mn=0;
        gnss::grs80_metres_per_degree(lat,me,mn);
        q.de=(olon-lon)*me;
        q.dn=(olat-lat)*mn;
        q.du=oh-h0;
        q.lat=olat;
        q.lon=olon;
        q.h=std::isfinite(h)?oh:qQNaN();
        q.moved=true;
        return q;
    }
    const bool to_nz=(d==ShowNzgd2000)||(d==ShowNztm2000);
    const bool global=(f==Wgs84)||(f==Itrf2020);
    //(the ITRF2020 epoch wanted: today, or the position's own)
    const double target=(d==ShowItrf2020Own)?mjd:today_mjd;
    if(to_nz&&(f==Nzgd2000))
    {
        p.in_datum=true;
        return p;
    }
    //(WGS84 or ITRF2020 at its own epoch: as it is, whatever that is)
    if((d==ShowItrf2020Own)&&global)
    {
        p.in_datum=true;
        return p;
    }
    //(WGS84 or ITRF2020 of today already: half a day is under a tenth of a mm)
    if(!to_nz&&global&&std::isfinite(mjd)&&(std::fabs(mjd-target)<=0.5+1e-9))
    {
        p.in_datum=true;
        return p;
    }
    if(!std::isfinite(mjd)&&(global||(d==ShowItrf2020Own)))
    {
        p.note="its epoch isn't known";
        return p;
    }
    if(!model)
    {
        p.note="no deformation model";
        return p;
    }
    if(!gnss::datum_covers(nz_def(),lat,lon))
    {
        p.note="outside LINZ's deformation model";
        return p;
    }
    //(its height when it has one; else the ellipsoid's, which changes the
    //latitude and longitude by nothing that shows)
    const double h0=std::isfinite(h)?h:0.0;
    double olat=0,olon=0,oh=0;
    std::string why;
    bool ok=false;
    //(each through the framework's NZGD2000: LINZ's method, LINZ's model)
    if(global)
    {
        //(WGS84 and ITRF2020 latitudes and longitudes are on WGS84's
        //ellipsoid, as the receiver and the PPP tab write them; WGS84 is
        //taken as ITRF2020, which it follows within a few cm)
        double xyz[3];
        geodesy::lla_to_ecef(lat,lon,h0,xyz[0],xyz[1],xyz[2]);
        if(to_nz)
        {
            gnss::DatumCoords c;
            ok=engine->to_datum(nz_def(),xyz,mjd,c,&why);
            olat=c.llh[0];
            olon=c.llh[1];
            oh=c.llh[2];
        }
        else
        {
            double out[3];
            ok=engine->move(nz_def(),xyz,mjd,target,out,&why);
            if(ok)geodesy::ecef_to_lla(out[0],out[1],out[2],olat,olon,oh);
        }
    }
    else
    {
        //(NZGD2000, on GRS80, to ITRF2020 at the epoch wanted: today, or
        //its own)
        gnss::DatumCoords c;
        c.llh[0]=lat;
        c.llh[1]=lon;
        c.llh[2]=h0;
        c.geodetic=true;
        double xyz[3];
        ok=engine->from_datum(nz_def(),c,target,xyz,&why);
        if(ok)geodesy::ecef_to_lla(xyz[0],xyz[1],xyz[2],olat,olon,oh);
    }
    if(!ok)
    {
        p.note=QString::fromStdString(why);
        return p;
    }
    double me=0,mn=0;
    gnss::grs80_metres_per_degree(lat,me,mn);
    p.de=(olon-lon)*me;
    p.dn=(olat-lat)*mn;
    p.du=oh-h0;
    p.lat=olat;
    p.lon=olon;
    p.h=std::isfinite(h)?oh:qQNaN();
    p.in_datum=p.moved=true;
    return p;
}

MapDatum::Placed MapDatum::place_view(Frame f,double lat,double lon,double h,double mjd,Display d) const
{
    const gnss::DatumView *v=view_of(d);
    const gnss::DatumDef *dd=gnss::datum_find(v->datum);
    //(WGS84 now in UTM: drawn as WGS84 now; the grid is its coordinates')
    if(v->grid=="utm"||!dd)return place(f,lat,lon,h,mjd,ShowWgs84Today);
    const double h0=std::isfinite(h)?h:0.0;
    const bool global=(f==Wgs84)||(f==Itrf2020);
    //(ITRF2020 xyz at an epoch to put in the view's datum: as at today
    //(through LINZ's model inside it, so NZGD2000's points and today's fixes
    //agree), or, for a plate-fixed frame outside the model, a fix from its
    //own epoch)
    Placed q;
    double x[3];
    double at=today_mjd;
    const bool plate=(dd->kind==gnss::DatumKind::PlateFixed);
    const bool direct=plate&&global&&std::isfinite(mjd)&&!(model&&gnss::datum_covers(nz_def(),lat,lon));
    if(direct)
    {
        q.lat=lat;
        q.lon=lon;
        q.h=h;
        q.frame=f;
        q.in_datum=true;
        geodesy::lla_to_ecef(lat,lon,h0,x[0],x[1],x[2]);
        at=mjd;
    }
    else
    {
        q=place(f,lat,lon,h,mjd,ShowItrf2020Today);
        if(!q.in_datum)return q;
        const double qh=std::isfinite(q.h)?q.h:h0+q.du;
        geodesy::lla_to_ecef(q.lat,q.lon,qh,x[0],x[1],x[2]);
    }
    gnss::DatumCoords c;
    std::string why;
    if(!engine->to_datum(*dd,x,at,c,&why))
    {
        Placed p;
        p.lat=lat;
        p.lon=lon;
        p.h=h;
        p.frame=f;
        p.note=QString::fromStdString(why);
        return p;
    }
    double olat=0,olon=0,oh=0;
    geodesy::ecef_to_lla(c.xyz[0],c.xyz[1],c.xyz[2],olat,olon,oh);
    double me=0,mn=0;
    gnss::grs80_metres_per_degree(lat,me,mn);
    q.de=(olon-lon)*me;
    q.dn=(olat-lat)*mn;
    q.du=oh-h0;
    q.lat=olat;
    q.lon=olon;
    q.h=std::isfinite(h)?oh:qQNaN();
    q.in_datum=q.moved=true;
    return q;
}

MapDatum::Placed MapDatum::place(const SurveyPoint &sp,Display d) const
{
    const Frame f=frame_of(sp.datum);
    //(its coordinates' epoch: its own (a PPP result's), else when it was
    //marked, which is the receiver's own's)
    Placed p=place(f,sp.lat,sp.lon,sp.h,epoch_of(sp),d);
    if(f==AsMeasured)p.base=sp.base;
    return p;
}

MapDatum::Kept MapDatum::kept(Display d,double lat,double lon,double h) const
{
    Kept k;
    if(!std::isfinite(lat)||!std::isfinite(lon)||(std::fabs(lat)>90))
    {
        k.why="not a place";
        return k;
    }
    k.ok=true;
    k.lat=lat;
    k.lon=lon;
    k.h=h;
    //(ISO 8601 UTC with a Z, as the points' other times are written)
    auto iso=[](double mjd)
    {
        return QDateTime::fromMSecsSinceEpoch((qint64)std::llround((mjd-40587.0)*86400000.0),QTimeZone::utc())
               .toString("yyyy-MM-dd'T'HH:mm:ss'Z'");
    };
    //(where D can't show the place (New Zealand's datums elsewhere), the map
    //draws positions as measured: WGS84 now there)
    if(!available(d,lat,lon))d=ShowWgs84Today;
    if((d==ShowNzgd2000)||(d==ShowNztm2000))
    {
        k.datum="NZGD2000";
        return k;
    }
    if(d==ShowItrf2020Own)
    {
        k.datum="ITRF2020";
        k.epoch=QDateTime::currentDateTimeUtc().toString(Qt::ISODate);
        return k;
    }
    //(as at today: today's noon, the map's "today")
    k.epoch=iso(today_mjd);
    const gnss::DatumView *v=view_of(d);
    if(d==ShowItrf2020Today)
    {
        k.datum="ITRF2020";
        return k;
    }
    if((d==ShowWgs84Today)||(v&&(v->grid=="utm")))
    {
        k.datum="WGS84";
        return k;
    }
    //(any other: from its numbers to ITRF2020 as at today, the way back of
    //the map's own (place_view): its latitude and longitude on WGS84's
    //ellipsoid, as the map gives them)
    const gnss::DatumDef *dd=v?gnss::datum_find(v->datum):nullptr;
    gnss::DatumCoords c;
    geodesy::lla_to_ecef(lat,lon,std::isfinite(h)?h:0.0,c.xyz[0],c.xyz[1],c.xyz[2]);
    double x[3];
    std::string why;
    if(!dd||!engine->from_datum(*dd,c,today_mjd,x,&why))
    {
        //(never expected: the ITRFs' tables and the plates' poles are built
        //in. Kept as the map would then draw it: WGS84 now)
        k.datum="WGS84";
        k.why=QString::fromStdString(why);
        return k;
    }
    double olat=0,olon=0,oh=0;
    geodesy::ecef_to_lla(x[0],x[1],x[2],olat,olon,oh);
    k.datum="ITRF2020";
    k.lat=olat;
    k.lon=olon;
    k.h=std::isfinite(h)?oh:qQNaN();
    return k;
}

double MapDatum::epoch_of(const Position &p)
{
    const double mjd=mjd_of(p.utc);
    return std::isfinite(mjd)?mjd:now_mjd();
}

MapDatum::Placed MapDatum::place(const Position &pos,Display d) const
{
    Frame f=frame_of(pos.datum);
    if((f==AsMeasured)&&!Position::is_rtk(pos.mode)&&pos.datum.isEmpty())f=Wgs84;
    Placed p=place(f,pos.lat,pos.lon,pos.h,epoch_of(pos),d);
    if(f==AsMeasured)p.base=pos.base;
    //(the receiver's latest: where the lists are region-tested, and where
    //Automatic chooses. Gone where it would choose another (or its first
    //fix, the map's view chosen from until then): chosen again, once the
    //fix is through)
    if(pos.ok&&std::isfinite(pos.lat)&&std::isfinite(pos.lon))
    {
        here_lat=pos.lat;
        here_lon=pos.lon;
        if(auto_&&!auto_queued&&(!auto_rx||(automatic_at(pos.lat,pos.lon)!=disp)))
        {
            auto_queued=true;
            MapDatum *self=const_cast<MapDatum*>(this);
            QTimer::singleShot(0,self,[self]
            {
                self->auto_queued=false;
                if(self->auto_&&self->choose_automatic())emit self->changed();
            });
        }
    }
    return p;
}

QString MapDatum::datum_label(const Placed &p,Display d,double mjd) const
{
    const bool dated=(p.frame==Wgs84)||(p.frame==Itrf2020);
    const QString own=((p.frame==AsMeasured)&&!p.base.isEmpty())?QString("base %1's datum").arg(p.base):
                      frame_name(p.frame)+((dated&&std::isfinite(mjd))?" at "+mjd_text(mjd):QString());
    if(!p.in_datum)return own+", as measured: "+p.note;
    if(further(d))
    {
        const gnss::DatumView *v=view_of(d);
        const gnss::DatumDef *dd=gnss::datum_find(v->datum);
        QString n=display_name(d);
        if(v->grid=="utm")
        {
            int zone=0;
            bool south=false;
            double e=0,no=0;
            if(gnss::utm_forward(gnss::wgs84_ellipsoid(),p.lat,p.lon,zone,south,e,no))
                n=QString("WGS84 at %1 (as ITRF2020) / UTM zone %2%3").arg(mjd_text(today_mjd,false)).arg(zone).arg(south?"S":"N");
        }
        if(dd&&(dd->kind==gnss::DatumKind::PlateFixed))n+=", rigid plate assumed";
        return n+(p.moved?", from "+own:QString());
    }
    switch(d)
    {
    case ShowNzgd2000:
    case ShowNztm2000:
        //(NZGD2000's own are epoch-free; one from a dated position says so)
        return QString((d==ShowNztm2000)?"NZTM2000":"NZGD2000")+(p.moved?", from "+own:QString());
    case ShowItrf2020Own:
        return p.moved?QString("ITRF2020 at %1, from NZGD2000").arg(mjd_text(mjd)):own;
    case ShowWgs84Today:
        return QString("WGS84 at %1 (as ITRF2020)").arg(mjd_text(today_mjd,false))+(p.moved?", from "+own:QString());
    case ShowItrf2020Today:
    case ShowItrf2014Today:
        return display_name(d)+(p.moved?", from "+own:QString());
    }
    return own;
}

QString MapDatum::coordinates_text(const Placed &p,Display d,double mjd,int dp) const
{
    const QString label=datum_label(p,d,mjd);
    const QString hh=std::isfinite(p.h)?QString(", %1 m").arg(p.h,0,'f',(dp>=9)?3:((dp>=8)?2:1)):QString();
    //(a grid's northing and easting: NZTM2000's, UTM's labelled with its zone)
    double e=0,n=0;
    if(p.in_datum&&grid_xy(d,p.lat,p.lon,e,n))
        return QString("N %1, E %2%3 (%4)").arg(n,0,'f',(dp>=9)?3:2).arg(e,0,'f',(dp>=9)?3:2).arg(hh,label);
    return QString("%1, %2%3 (%4)").arg(p.lat,0,'f',dp).arg(p.lon,0,'f',dp).arg(hh,label);
}

bool MapDatum::grid_xy(Display d,double lat,double lon,double &east,double &north,QString *zone)
{
    if(zone)zone->clear();
    if(d==ShowNztm2000)
    {
        nztm_from_latlon(lat,lon,east,north);
        return true;
    }
    if(further(d)&&(view_of(d)->grid=="utm"))
    {
        int z=0;
        bool south=false;
        if(!gnss::utm_forward(gnss::wgs84_ellipsoid(),lat,lon,z,south,east,north))return false;
        if(zone)*zone=QString("%1%2").arg(z).arg(south?"S":"N");
        return true;
    }
    return false;
}

//------------------------------------------------------------- NZTM2000

//(the framework's NZTM2000 grid: GRS80, central meridian 173 E, scale
//0.9996, false easting 1,600,000 m and northing 10,000,000 m, by Krueger's
//series to the sixth order, the code this file had)
void MapDatum::nztm_from_latlon(double lat,double lon,double &east,double &north)
{
    gnss::tm_forward(nztm_def().tm,lat,lon,east,north);
}

void MapDatum::nztm_to_latlon(double east,double north,double &lat,double &lon)
{
    gnss::tm_inverse(nztm_def().tm,east,north,lat,lon);
}

bool MapDatum::same_datum(const Placed &a,const Placed &b)
{
    if(a.in_datum&&b.in_datum)return true;
    if(a.in_datum!=b.in_datum)return false;
    if(a.frame!=b.frame)return false;
    return (a.frame!=AsMeasured)||(a.base==b.base);
}

QString MapDatum::apart_why(const Placed &a,const Placed &b)
{
    if(same_datum(a,b))return QString();
    const Placed &x=!a.in_datum?a:b;
    return x.note.isEmpty()?QString("in different datums"):x.note;
}

QString MapDatum::frame_name(Frame f)
{
    switch(f)
    {
    case Wgs84:return "WGS84";
    case Itrf2020:return "ITRF2020";
    case Nzgd2000:return "NZGD2000";
    case AsMeasured:break;
    }
    return "its own datum";
}

//("0.50 m W, 0.90 m S, 0.01 m up")
static QString shift_words(double de,double dn,double du)
{
    auto one=[](double v,const char *pos,const char *neg){return QString("%1 m %2").arg(std::fabs(v),0,'f',(std::fabs(v)<0.1)?3:2).arg((v>=0)?pos:neg);};
    return one(de,"E","W")+", "+one(dn,"N","S")+", "+one(du,"up","down");
}

QString MapDatum::how(const Placed &p,double mjd,Display d) const
{
    const QString from=frame_name(p.frame)+(std::isfinite(mjd)&&((p.frame==Wgs84)||(p.frame==Itrf2020))?" at "+mjd_text(mjd):QString());
    if(!p.in_datum)
    {
        QString why=p.note;
        if((why=="no deformation model")&&!note_.isEmpty())why=note_;
        return QString("drawn as measured, in %1: %2").arg(from,why);
    }
    if(!p.moved)return QString("shown in %1 as it is (%2)").arg(display_name(d),from);
    const QString v=model_version();
    if(further(d))
    {
        //(the framework's further views: how each got there)
        const gnss::DatumView *w=view_of(d);
        const gnss::DatumDef *dd=gnss::datum_find(w->datum);
        const bool nz=model&&gnss::datum_covers(nz_def(),p.lat,p.lon);
        const QString lm=nz?QString("LINZ's deformation model%1 to today, then ").arg(v.isEmpty()?QString():" "+v):QString();
        QString by;
        if(dd&&dd->kind==gnss::DatumKind::PlateFixed)
            by=lm+QString("ITRF2020-PMM's %1 plate back to %2 (rigid plate assumed%3)")
                  .arg(QString::fromStdString(gnss::pmm_plate(dd->plate)->name)).arg(dd->epoch,0,'f',1)
                  .arg(nz?QString(": New Zealand deforms, tens of mm a year from any rigid plate"):QString());
        else if(w->grid=="utm")by=nz?QString("LINZ's deformation model%1").arg(v.isEmpty()?QString():" "+v):QString("its date being today's");
        else by=lm+"IERS's ITRF2020 to "+QString::fromStdString(dd?dd->name:std::string("ITRF"));
        return QString("shown in %1: moved %2 from its %3 by %4").arg(display_name(d),shift_words(p.de,p.dn,p.du),from,by);
    }
    return QString("shown in %1: moved %2 from its %3 by LINZ's deformation model%4")
           .arg(display_name(d),shift_words(p.de,p.dn,p.du),from,v.isEmpty()?QString():" "+v);
}

QString MapDatum::then_text(Display d) const
{
    if(d==ShowItrf2014Today)return ", then to ITRF2014 by IERS's transformation";
    if(!further(d))return QString();
    const gnss::DatumView *v=view_of(d);
    const gnss::DatumDef *dd=gnss::datum_find(v->datum);
    if(v->grid=="utm")return ", its coordinates UTM's northing and easting";
    if(dd&&dd->kind==gnss::DatumKind::PlateFixed)
        return QString(", then back to %1 by ITRF2020-PMM's %2 plate (rigid plate assumed: New Zealand deforms, tens of mm a year)")
               .arg(dd->epoch,0,'f',1).arg(QString::fromStdString(gnss::pmm_plate(dd->plate)->name));
    return dd?", then to "+QString::fromStdString(dd->name)+" by IERS's table":QString();
}

double MapDatum::mjd_of(const QDateTime &utc)
{
    if(!utc.isValid())return qQNaN();
    return 40587.0+(double)utc.toMSecsSinceEpoch()/86400000.0;
}

double MapDatum::mjd_of(const QString &iso)
{
    const QString s=iso.trimmed();
    if(s.isEmpty())return qQNaN();
    double m=0;
    //(the receiver's "2026-11-28T00:43:06.2Z", the points' ISO 8601 UTC)
    if((s.size()>=10)&&(s[4]=='-')&&gnss::datum_parse_epoch(s.toStdString(),m))return m;
    const QDateTime d=QDateTime::fromString(s,Qt::ISODateWithMs);
    return d.isValid()?mjd_of(d.toUTC()):qQNaN();
}

double MapDatum::now_mjd()
{
    return mjd_of(QDateTime::currentDateTimeUtc());
}

QString MapDatum::mjd_text(double mjd,bool with_time,bool utc_only)
{
    if(!std::isfinite(mjd))return "an unknown date";
    const QDateTime d=QDateTime::fromMSecsSinceEpoch((qint64)std::llround((mjd-40587.0)*86400000.0),QTimeZone::utc());
    //(a date alone, UTC's day, said: "ITRF2020 at 7 Dec 2026 UTC", never a
    //local bracket (an epoch's day, not a time); until 9 Dec 2026 afternoon
    //"7 Dec 2026", which in New Zealand's morning (8 Dec) read as a day out)
    if(!with_time)return TimeShown::utc_text(d,"d MMM yyyy");
    return utc_only?TimeShown::utc_text(d,"d MMM yyyy HH:mm"):TimeShown::text(d,"d MMM yyyy HH:mm");
}
