#include "points.h"
#include "exportdialog.h"
#include "geodesy.h"
#include "heights.h"
#include "look.h"
#include "mapdatum.h"
#include "pointsexport.h"
#include "receiversettings.h"
#include "terrain.h"
#include "timeshown.h"
#include "typepointdialog.h"

#include <QClipboard>
#include <QComboBox>
#include <QDateTime>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileSystemWatcher>
#include <QGuiApplication>
#include <QMenu>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHash>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QLockFile>
#include <QMessageBox>
#include <QPushButton>
#include <QSaveFile>
#include <QSet>
#include <QSettings>
#include <QSpinBox>
#include <QStandardItemModel>
#include <QStandardPaths>
#include <QAbstractItemView>
#include <QStyle>
#include <QStyleOptionComboBox>
#include <QTableWidget>
#include <QTextStream>
#include <QTimer>
#include <QTimeZone>
#include <QUuid>
#include <QVBoxLayout>
#include <QtMath>

#include <algorithm>
#include <cmath>
#include <cstring>

//------------------------------------------------------------ SurveyPoint

static QJsonValue jnum(double v)
{
    return std::isfinite(v)?QJsonValue(v):QJsonValue();
}

static double num(const QJsonValue &v)
{
    return v.isDouble()?v.toDouble():qQNaN();
}

QJsonObject SurveyPoint::to_json() const
{
    //(what this build doesn't know, as it was read: a newer build's fields
    //survive this one's saving)
    QJsonObject o=raw;
    auto put=[&o](const char *k,const QString &v){if(v.isEmpty())o.remove(k);else o[k]=v;};
    o["id"]=id;
    o["name"]=name;
    o["note"]=note;
    o["utc"]=utc;
    o["lat"]=jnum(lat);
    o["lon"]=jnum(lon);
    o["height"]=jnum(h);
    o["height_msl"]=jnum(h_msl);
    //(the kinds older builds don't know written as the one they'd show it
    //as before: a PPP result standalone, a design point one on the map)
    if(mode==7)
    {
        o["mode"]="standalone";
        o["kind"]="ppp";
    }
    else if(mode==8)
    {
        o["mode"]="map";
        o["kind"]="design";
    }
    //(a LINZ mark's copy: standalone to older builds, so never dragged there)
    else if(mode==9)
    {
        o["mode"]="standalone";
        o["kind"]="linz";
    }
    //(the RTK base's position: standalone to older builds too)
    else if(mode==10)
    {
        o["mode"]="standalone";
        o["kind"]="base";
    }
    else
    {
        o["mode"]=Position::mode_name(mode);
        const QString k=o.value("kind").toString();
        if((k=="ppp")||(k=="design")||(k=="linz")||(k=="base"))o.remove("kind");
    }
    o["n"]=n;
    o["seen"]=seen;
    o["seconds"]=jnum(seconds);
    o["scatter_enu"]=QJsonArray{jnum(sd_e),jnum(sd_n),jnum(sd_u)};
    o["sigma_h"]=jnum(sigma_h);
    o["sigma_v"]=jnum(sigma_v);
    o["datum"]=datum;
    //(only when there is one: older points and the receiver's have none)
    put("epoch",epoch);
    put("show_datum",show_datum);
    o["base"]=base;
    put("height_from",height_from);
    put("height_system",height_system);
    put("height_typed",height_typed);
    if(std::isfinite(antenna_height)&&(antenna_height!=0))
    {
        QJsonObject a=o.value("antenna").toObject();
        a["height"]=antenna_height;
        a["to"]="ARP";
        o["antenna"]=a;
    }
    else o.remove("antenna");
    if(!ppp.isEmpty())o["ppp"]=ppp;
    else o.remove("ppp");
    if(!linz.isEmpty())o["linz"]=linz;
    else o.remove("linz");
    return o;
}

SurveyPoint SurveyPoint::from_json(const QJsonObject &o)
{
    SurveyPoint p;
    p.raw=o;
    p.id=o.value("id").toString();
    p.name=o.value("name").toString();
    p.note=o.value("note").toString();
    p.utc=o.value("utc").toString();
    p.lat=num(o.value("lat"));
    p.lon=num(o.value("lon"));
    p.h=num(o.value("height"));
    p.h_msl=num(o.value("height_msl"));
    const QString m=o.value("mode").toString();
    p.mode=(m=="fixed")?4:((m=="float")?5:((m=="code only")?2:((m=="sbas")?3:((m=="map")?6:((m=="linz")?7:1)))));
    p.n=o.value("n").toInt();
    p.seen=o.value("seen").toInt();
    p.seconds=num(o.value("seconds"));
    const QJsonArray s=o.value("scatter_enu").toArray();
    p.sd_e=num(s.at(0));
    p.sd_n=num(s.at(1));
    p.sd_u=num(s.at(2));
    p.sigma_h=num(o.value("sigma_h"));
    p.sigma_v=num(o.value("sigma_v"));
    p.datum=o.value("datum").toString();
    p.epoch=o.value("epoch").toString();
    p.show_datum=o.value("show_datum").toString();
    p.base=o.value("base").toString();
    p.height_from=o.value("height_from").toString();
    //the kinds since 8 December; and PPP results saved before then (as
    //standalone: one position over no time, their note says PPP)
    const QString kind=o.value("kind").toString();
    if((kind=="ppp")&&(p.mode==1))p.mode=7;
    else if((kind=="design")&&(p.mode==6))p.mode=8;
    else if((kind=="linz")&&(p.mode==1))p.mode=9;
    else if((kind=="base")&&(p.mode==1))p.mode=10;
    else if(kind.isEmpty()&&(p.mode==1)&&p.note.startsWith("PPP, ")&&(p.n<=1)&&(!std::isfinite(p.seconds)||(p.seconds==0)))p.mode=7;
    const double a=num(o.value("antenna").toObject().value("height"));
    p.antenna_height=std::isfinite(a)?a:0.0;
    p.height_typed=o.value("height_typed").toString();
    p.height_system=o.value("height_system").toString();
    //(older points' heights above sea level: the receiver's EGM96, but a PPP
    //result's NZVD2016, as its note says)
    if(p.height_system.isEmpty())p.height_system=(((p.mode==7)&&p.note.contains("NZVD2016"))||(p.mode==9))?"nzvd2016":"egm96";
    p.ppp=o.value("ppp").toObject();
    p.linz=o.value("linz").toObject();
    return p;
}

QString SurveyPoint::datum_text() const
{
    if(!datum.isEmpty())return datum;
    return base.isEmpty()?QString("the base's"):"base "+base+"'s";
}

QString SurveyPoint::datum_epoch_text(bool utc_only) const
{
    QString t=datum_text();
    const MapDatum::Frame f=MapDatum::frame_of(datum);
    if((f==MapDatum::Wgs84)||(f==MapDatum::Itrf2020))
    {
        double e=MapDatum::mjd_of(epoch);
        if(!std::isfinite(e))e=MapDatum::mjd_of(utc);
        if(std::isfinite(e))t+=" at "+MapDatum::mjd_text(e,true,utc_only);
    }
    return t;
}

QString SurveyPoint::shown_time(const QString &format) const
{
    if(utc.size()<19)return utc;
    const QDateTime u=TimeShown::from_utc_iso(utc);
    return u.isValid()?TimeShown::text(u,format):utc;
}

static QString metres(double v,int dp)
{
    return std::isfinite(v)?QString::number(v,'f',dp):QString("-");
}

//(RTK's to the mm and the tenth of a mm in degrees; the fix's to the cm and
//dm, which is more than it knows; a PPP result's by its sigma; a design
//point's as typed: mm; a LINZ mark's as LINZ publishes it; the RTK base's
//as it sends it: mm)
static int deg_dp(int mode){return ((mode==4)||(mode==8)||(mode==9)||(mode==10))?9:((mode==5)?8:7);}
static int m_dp(int mode){return (mode==9)?4:(((mode==4)||(mode==8)||(mode==10))?3:((mode==6)?1:2));}

int point_deg_dp(const SurveyPoint &p)
{
    if(p.is_ppp())return (std::isfinite(p.sigma_h)&&(p.sigma_h<0.05))?9:8;
    return deg_dp(p.mode);
}

int point_m_dp(const SurveyPoint &p)
{
    if(p.is_ppp())return (std::isfinite(p.sigma_h)&&(p.sigma_h<0.05))?3:2;
    //(a dropped one's typed height: as typed, to the cm)
    if(p.dropped()&&(p.height_from=="typed"))return 2;
    return m_dp(p.mode);
}

QString point_kind(const SurveyPoint &p)
{
    return Position::kind(p.mode);
}

QString positions_text(const SurveyPoint &p)
{
    if(p.dropped())return "-";
    if(p.design())return "typed";
    if(p.linz_mark())return "LINZ's";
    if(p.rtk_base())return "the base's";
    if(p.is_ppp()&&p.ppp.value("combined").toBool())
    {
        //(the PPP tab's Time series combined position: "PPP 28 days, final",
        //"PPP 12 days, 3 provisional")
        const int days=p.ppp.value("days").toInt();
        QStringList w;
        w<<QString("PPP %1 day%2").arg(days).arg(days==1?"":"s");
        const int prov=p.ppp.value("provisional").toInt();
        if(prov>0)w<<QString("%1 provisional").arg(prov);
        else if(!p.ppp.value("tier").toString().isEmpty())w<<p.ppp.value("tier").toString();
        return w.join(", ");
    }
    if(p.is_ppp())
    {
        //("PPP 10.4 h, final, AR fixed")
        QStringList w;
        const double hours=p.ppp.value("hours").toDouble(qQNaN());
        w<<(std::isfinite(hours)?QString("PPP %1 h").arg(hours,0,'f',1):QString("PPP"));
        const QString tier=p.ppp.value("tier").toString();
        if(!tier.isEmpty())w<<tier;
        const QString ar=p.ppp.value("ar").toString();
        if(ar=="fixed")w<<"AR fixed";
        else if(ar=="float")w<<"AR float";
        return w.join(", ");
    }
    return QString("%1 over %2 s").arg(p.n).arg(std::isfinite(p.seconds)?p.seconds:0.0,0,'f',0);
}

//(a LINZ mark's copy: LINZ's details, as published, and the credit)
static QString linz_html(const SurveyPoint &p)
{
    const QJsonObject &l=p.linz;
    QString h=QString("<b>%1</b>").arg(p.name.toHtmlEscaped());
    if(!p.note.isEmpty())h+=" &mdash; "+p.note.toHtmlEscaped();
    QStringList what;
    const QString order=l.value("order").toString();
    what<<(order.isEmpty()?QString("no coordinate order"):"order "+order.toHtmlEscaped());
    //(LINZ's names in lower case; a code not known (FCTR) as it is)
    const QString type=l.value("type").toString();
    if(!type.isEmpty())what<<((type==type.toUpper())?type:type.toLower()).toHtmlEscaped();
    h+=QString("<br><span style='color:%1'>&#9679;</span> a copy of LINZ's geodetic mark %2 (%3): locked, LINZ's values as published")
       .arg(look::mode_colour(9).name(),l.value("code").toString().toHtmlEscaped(),what.join(", "));
    const QString cond=l.value("condition").toString();
    if(!cond.isEmpty())h+="<br>LINZ's condition: "+cond.toLower().toHtmlEscaped();
    h+=QString("<br>NZGD2000: %1, %2").arg(p.lat,0,'f',9).arg(p.lon,0,'f',9);
    if(std::isfinite(p.h))h+=QString(", %1 m above the ellipsoid").arg(p.h,0,'f',4);
    if(std::isfinite(p.h_msl))
    {
        const QString ho=l.value("nzvd2016_order").toString();
        h+=QString("<br>NZVD2016: %1 m above sea level%2").arg(p.h_msl,0,'f',4).arg(ho.isEmpty()?QString():" (order "+ho.toHtmlEscaped()+")");
    }
    {
        const MapDatum *md=MapDatum::shared();
        const MapDatum::Display d=md->shown(p);
        const MapDatum::Placed s=md->place(p,d);
        if(s.moved||MapDatum::grid_display(d))
            h+="<br>shown: "+md->coordinates_text(s,d,MapDatum::epoch_of(p),9).toHtmlEscaped()+
               (p.show_datum.isEmpty()?QString(" (the default)"):QString(" (its own choice)"));
    }
    const QString auth=l.value("auth_date").toString();
    if(!auth.isEmpty())h+="<br>authorised "+auth.left(10).toHtmlEscaped();
    const QString src=l.value("source").toString();
    if(!src.isEmpty())h+="<br><small>"+src.toHtmlEscaped()+"; copied "+p.shown_time("d MMM yyyy HH:mm")+"</small>";
    const QString credit=l.value("credit").toString();
    if(!credit.isEmpty())h+="<br><small>"+credit.toHtmlEscaped()+"</small>";
    return h;
}

//(where it's shown, when that isn't its own datum: "<br>shown: ...")
static QString shown_html(const SurveyPoint &p)
{
    const MapDatum *md=MapDatum::shared();
    const MapDatum::Display d=md->shown(p);
    const MapDatum::Placed s=md->place(p,d);
    if(!s.moved&&!MapDatum::grid_display(d))return QString();
    return "<br>shown: "+md->coordinates_text(s,d,MapDatum::epoch_of(p),point_deg_dp(p)).toHtmlEscaped()+
           (p.show_datum.isEmpty()?QString(" (the default)"):QString(" (its own choice)"));
}

QString point_html(const SurveyPoint &p)
{
    if(p.linz_mark())return linz_html(p);
    QString h=QString("<b>%1</b>").arg(p.name.toHtmlEscaped());
    if(!p.note.isEmpty())h+=" &mdash; "+p.note.toHtmlEscaped();
    const heights::Height sl=heights::sea_level(p);
    const int mdp=point_m_dp(p);
    if(p.by_hand())
    {
        if(p.dropped())
        {
            h+=QString("<br><span style='color:%1'>&#9679;</span> dropped on the map (drag it to move it)").arg(look::mode_colour(6).name());
            h+=QString("<br>%1, %2 (%3)").arg(p.lat,0,'f',7).arg(p.lon,0,'f',7).arg(p.datum_epoch_text().toHtmlEscaped());
        }
        else
        {
            h+=QString("<br><span style='color:%1'>&#9679;</span> a design point, typed: exact").arg(look::mode_colour(8).name());
            h+=QString("<br>%1, %2 (%3)").arg(p.lat,0,'f',9).arg(p.lon,0,'f',9).arg(p.datum_epoch_text().toHtmlEscaped());
        }
        if(sl.ok())
        {
            h+="<br>"+sl.text(mdp).toHtmlEscaped();
            if(p.height_from=="typed")
            {
                const heights::System ts=heights::from_key(p.height_typed);
                if(ts!=heights::None)h+=QString(", typed as %1 m %2").arg(p.height_typed=="ellipsoidal"?p.h:p.h_msl,0,'f',3).arg(heights::name(ts));
                else h+=QString("<br><span style='color:#e65100'><b>height system: EGM96 (typed before 8 Dec)</b></span>: typed as %1 m above sea level, "
                                "which builds then read as EGM96's, and it's still read so. If it was LINZ's NZVD2016 height (or an ellipsoidal one), "
                                "re-interpret it: a right click on it").arg(p.h_msl,0,'f',3);
            }
            else h+=", the ground's there (the terrain tiles: rough, metres out by buildings, banks and water)";
            if(std::isfinite(p.h))h+=QString(" (%1 m above the ellipsoid)").arg(p.h,0,'f',mdp);
        }
        else if(p.dropped())h+=(p.height_from=="ground")?QString("<br>its height: the ground's there, being looked up (or not to be had offline)"):QString("<br>its height not known");
        else h+="<br>no height";
        if(!sl.note.isEmpty()&&sl.ok())h+="<br><small>"+sl.note.toHtmlEscaped()+"</small>";
        //(kept in the default datum it was made in: shown in another since, said)
        h+=shown_html(p);
        h+="<br>placed "+p.shown_time();
        return h;
    }
    h+=QString("<br><span style='color:%1'>&#9679;</span> %2").arg(look::mode_colour(p.mode).name(),point_kind(p));
    if(std::isfinite(p.sigma_h))h+=QString(", &plusmn;%1 m (&plusmn;%2 m up)").arg(p.sigma_h,0,'f',mdp).arg(metres(p.sigma_v,mdp));
    //(as it was measured, kept as it was: its datum, and its epoch for a
    //datum that moves with the plate)
    h+=QString("<br>%1: %2, %3 (%4)").arg(p.rtk_base()?"as the base gives it":"as measured").arg(p.lat,0,'f',point_deg_dp(p))
       .arg(p.lon,0,'f',point_deg_dp(p)).arg(p.datum_epoch_text().toHtmlEscaped());
    if(sl.ok())h+="<br>"+sl.text(mdp).toHtmlEscaped();
    if(std::isfinite(p.h))h+=QString(" (%1 m above the ellipsoid)").arg(p.h,0,'f',mdp);
    if(sl.ok()&&!sl.note.isEmpty())h+="<br><small>"+sl.note.toHtmlEscaped()+"</small>";
    //(the mark's, the antenna's height taken off)
    if(p.antenna_height!=0)h+=QString("<br>the mark's: the antenna was %1 m above it (to its reference point); the antenna's own height %2 m above the ellipsoid")
                               .arg(p.antenna_height,0,'f',3).arg(metres(p.antenna_h(),mdp));
    h+=shown_html(p);
    if(p.is_ppp())h+="<br>"+positions_text(p).toHtmlEscaped()+(p.ppp.value("set").toString().isEmpty()?QString():", "+p.ppp.value("set").toString().toHtmlEscaped());
    else if(p.rtk_base())
    {
        //(its antenna reference point as the base sent it, and its antenna)
        const QJsonObject b=p.raw.value("rtk_base").toObject();
        const QString ant=b.value("antenna").toString();
        h+="<br>the base's antenna reference point, as it sends it (RTCM 1005/1006)";
        h+="<br>antenna: "+(ant.isEmpty()?QString("none named"):ant.toHtmlEscaped());
        h+="<br>saved "+p.shown_time();
        return h;
    }
    else
    {
        h+=QString("<br>the average of %1 position%2 over %3 s").arg(p.n).arg((p.n==1)?"":"s").arg(std::isfinite(p.seconds)?p.seconds:0.0,0,'f',0);
        if(p.seen>p.n)h+=QString(" (%1 worse left out)").arg(p.seen-p.n);
    }
    if(std::isfinite(p.sd_e))h+=QString("<br>their scatter %1 m east, %2 m north, %3 m up").arg(p.sd_e,0,'f',mdp).arg(p.sd_n,0,'f',mdp).arg(metres(p.sd_u,mdp));
    h+=(p.is_ppp()?"<br>its epoch ":"<br>marked ")+p.shown_time();
    return h;
}

void distance_to(double lat0,double lon0,double lat1,double lon1,double &dist,double &bearing)
{
    geodesy::inverse(lat0,lon0,lat1,lon1,dist,bearing);
}

QString compass_point(double deg)
{
    static const char *const p[]={"N","NE","E","SE","S","SW","W","NW"};
    return p[((int)std::lround(std::fmod(deg+360.0,360.0)/45.0))%8];
}

//----------------------------------------------------------- SurveyPoints

static QJsonObject route_json(const SurveyRoute &r)
{
    QJsonObject x;
    x["id"]=r.id;
    x["name"]=r.name;
    x["points"]=QJsonArray::fromStringList(r.points);
    x["at"]=r.at;
    if(!r.made.isEmpty())x["made"]=QJsonArray::fromStringList(r.made);
    return x;
}

static SurveyRoute route_from(const QJsonObject &o)
{
    SurveyRoute r;
    r.id=o.value("id").toString();
    r.name=o.value("name").toString();
    for(const QJsonValue &p:o.value("points").toArray())r.points.push_back(p.toString());
    r.at=qBound(0,o.value("at").toInt(),(int)r.points.size());
    for(const QJsonValue &p:o.value("made").toArray())r.made.push_back(p.toString());
    return r;
}

SurveyPoints::SurveyPoints(QObject *parent,const QString &f):QObject(parent)
{
    path=f.isEmpty()?QStandardPaths::writableLocation(QStandardPaths::AppDataLocation)+"/points.json":f;
    terrain=new Terrain(this);
    load();
    //(dropped ones whose ground height wasn't had last time: again)
    for(int i=0;i<pts.size();i++)if(pts[i].dropped()&&(pts[i].height_from=="ground")&&!std::isfinite(pts[i].h_msl))ground_height(i);
    //(heights typed in NZVD2016 wait for NZGeoid2016: when it's loaded)
    resolve_heights();
    connect(MapDatum::shared(),&MapDatum::changed,this,&SurveyPoints::resolve_heights);
    watch();
}

QString SurveyPoints::file() const
{
    return path;
}

QString SurveyPoints::backup_dir() const
{
    return QFileInfo(file()).absolutePath()+"/points-backups";
}

//(a typed height in system S on P: its ellipsoidal height by that system's
//geoid at the point; h_msl what older builds show as its sea level)
static void typed_height(SurveyPoint &p,double height,heights::System s)
{
    if(!std::isfinite(height)||(s==heights::None))
    {
        p.height_typed.clear();
        p.height_system.clear();
        p.h=p.h_msl=qQNaN();
        p.height_from=p.dropped()?QString("ground"):QString();
        return;
    }
    p.height_from="typed";
    p.height_typed=heights::key(s);
    p.h=heights::ellipsoidal_from(height,s,p.lat,p.lon);
    if(s==heights::Ellipsoidal)
    {
        const heights::Height sl=heights::sea_level_at(p.lat,p.lon,p.h);
        p.h_msl=sl.value;
        p.height_system=heights::key(sl.system);
    }
    else
    {
        p.h_msl=height;
        p.height_system=heights::key(s);
    }
}

void SurveyPoints::resolve_heights()
{
    //(an ellipsoidal height from a height above sea level: one typed in
    //NZVD2016 once NZGeoid2016 is loaded; one typed or the ground's from
    //before 8 December, which waited for the receiver's EGM96 there, with
    //EGM96's at the point itself)
    bool any=false;
    for(SurveyPoint &p:pts)
    {
        if(std::isfinite(p.h)||!std::isfinite(p.h_msl)||!p.by_hand())continue;
        heights::System s=heights::from_key(p.height_system);
        if((s==heights::None)||(s==heights::Ellipsoidal))s=heights::Egm96;
        const double h=heights::ellipsoidal_from(p.h_msl,s,p.lat,p.lon);
        if(!std::isfinite(h))continue;
        p.h=h;
        any=true;
    }
    if(any)
    {
        save();
        emit changed();
    }
}

int SurveyPoints::add_dropped(double lat,double lon)
{
    sync_if_changed();
    //(where the map draws it: in the default datum now, kept in it and its
    //epoch, so a later change of the default never moves it)
    const MapDatum::Kept k=MapDatum::shared()->kept(MapDatum::shared()->display(),lat,lon);
    if(!k.ok)return -1;
    SurveyPoint p;
    p.id=QUuid::createUuid().toString(QUuid::WithoutBraces);
    p.name=next_name();
    p.utc=QDateTime::currentDateTimeUtc().toString(Qt::ISODate);
    p.lat=k.lat;
    p.lon=k.lon;
    p.mode=6;
    p.seconds=qQNaN();
    p.datum=k.datum;
    p.epoch=k.epoch;
    p.height_from="ground";
    p.height_system="egm96";
    begin_undo("add "+p.name,{p.id});
    pts.push_back(p);
    save();
    emit changed();
    const int r=row_of(p.id);
    ground_height(r);
    return r;
}

int SurveyPoints::add_typed(SurveyPoint p,double height,int system)
{
    sync_if_changed();
    if(p.id.isEmpty())p.id=QUuid::createUuid().toString(QUuid::WithoutBraces);
    if(p.name.trimmed().isEmpty())p.name=next_name();
    if(p.utc.isEmpty())p.utc=QDateTime::currentDateTimeUtc().toString(Qt::ISODate);
    if(!p.by_hand())p.mode=8;
    p.n=p.seen=0;
    p.seconds=qQNaN();
    typed_height(p,height,(heights::System)system);
    begin_undo("add "+p.name,{p.id});
    pts.push_back(p);
    save();
    emit changed();
    const int r=row_of(p.id);
    if((r>=0)&&pts[r].dropped()&&(pts[r].height_from=="ground"))ground_height(r);
    return r;
}

void SurveyPoints::set_typed(int i,double lat,double lon,const QString &datum,const QString &epoch,double height,int system,
                             bool design,const QString &name,const QString &note)
{
    if((i<0)||(i>=pts.size())||!pts[i].by_hand()||!std::isfinite(lat)||!std::isfinite(lon))return;
    const QString id=pts[i].id;
    begin_undo("type "+pts[i].name+" again",{id});
    SurveyPoint &p=pts[i];
    if(!name.trimmed().isEmpty())p.name=name.trimmed();
    p.note=note.trimmed();
    p.lat=lat;
    p.lon=lon;
    p.datum=datum;
    p.epoch=epoch;
    p.mode=design?8:6;
    typed_height(p,height,(heights::System)system);
    save();
    emit changed();
    const int r=row_of(id);
    if((r>=0)&&pts[r].dropped()&&(pts[r].height_from=="ground"))ground_height(r);
}

void SurveyPoints::move_dropped(int i,double lat,double lon)
{
    if((i<0)||(i>=pts.size())||!pts[i].dropped()||!std::isfinite(lat)||!std::isfinite(lon))return;
    const QString id=pts[i].id;
    //(put where it's shown: kept in that datum and its epoch now, as one
    //dropped there is; one that couldn't be shown there is drawn as
    //measured, so moved in its own)
    const MapDatum *md=MapDatum::shared();
    const MapDatum::Display sd=md->shown(pts[i]);
    MapDatum::Kept k;
    if(md->place(pts[i],sd).in_datum)k=md->kept(sd,lat,lon);
    begin_undo("move "+pts[i].name,{id});
    if(k.ok)
    {
        pts[i].lat=k.lat;
        pts[i].lon=k.lon;
        pts[i].datum=k.datum;
        pts[i].epoch=k.epoch;
    }
    else
    {
        pts[i].lat=lat;
        pts[i].lon=lon;
    }
    if(pts[i].height_from=="typed")
    {
        //(a height typed stays: its ellipsoidal height by the geoid here)
        heights::System s=heights::from_key(pts[i].height_typed);
        if(s==heights::None)s=heights::from_key(pts[i].height_system);
        if((s==heights::None)||(s==heights::Ellipsoidal))s=heights::Egm96;
        pts[i].h=heights::ellipsoidal_from(pts[i].h_msl,s,lat,lon);
    }
    else
    {
        pts[i].height_from="ground";
        pts[i].h_msl=pts[i].h=qQNaN();
    }
    save();
    emit changed();
    const int r=row_of(id);
    if((r>=0)&&(pts[r].height_from=="ground"))ground_height(r);
}

void SurveyPoints::set_dropped_height(int i,double h_msl)
{
    if((i<0)||(i>=pts.size())||!pts[i].by_hand())return;
    const QString id=pts[i].id;
    begin_undo("height of "+pts[i].name,{id});
    //(typed in the system heights are shown in now: NZVD2016 with the geoid)
    typed_height(pts[i],h_msl,std::isfinite(h_msl)?heights::shown_system():heights::None);
    save();
    emit changed();
    const int r=row_of(id);
    if(!std::isfinite(h_msl)&&(r>=0)&&pts[r].dropped())ground_height(r);
}

void SurveyPoints::reinterpret_height(int i,int system)
{
    if((i<0)||(i>=pts.size())||!pts[i].height_assumed())return;
    const heights::System s=(heights::System)system;
    if((s!=heights::Nzvd2016)&&(s!=heights::Ellipsoidal)&&(s!=heights::Egm96))return;
    const QString id=pts[i].id;
    begin_undo("re-interpret the height of "+pts[i].name,{id});
    SurveyPoint &p=pts[i];
    const double typed=p.h_msl;
    typed_height(p,typed,s);
    //(said in its note: what it was, and when)
    const QString said=QString("its height %1 m (typed before 8 December, read as EGM96) re-interpreted as %2 on %3")
                       .arg(typed,0,'f',3).arg(heights::name(s),TimeShown::utc_text(QDateTime::currentDateTimeUtc(),"d MMM yyyy"));
    p.note=p.note.isEmpty()?said:p.note+"; "+said;
    save();
    emit changed();
}

void SurveyPoints::set_legacy_height(int i,double h_msl)
{
    if((i<0)||(i>=pts.size())||!pts[i].by_hand()||!std::isfinite(h_msl))return;
    SurveyPoint &p=pts[i];
    p.height_from="typed";
    p.height_typed.clear();
    p.height_system="egm96";
    p.h_msl=h_msl;
    p.h=h_msl+heights::egm96_n(p.lat,p.lon);
    save();
    emit changed();
}

void SurveyPoints::set_antenna_height(int i,double a)
{
    if((i<0)||(i>=pts.size())||pts[i].by_hand()||!std::isfinite(a)||(pts[i].antenna_height==a))return;
    begin_undo("antenna height of "+pts[i].name,{pts[i].id});
    SurveyPoint &p=pts[i];
    //(the mark's heights: the antenna's less the new height)
    const double d=a-p.antenna_height;
    if(std::isfinite(p.h))p.h-=d;
    if(std::isfinite(p.h_msl))p.h_msl-=d;
    p.antenna_height=a;
    save();
    emit changed();
}

int SurveyPoints::row_of_linz(const QString &code) const
{
    if(code.isEmpty())return -1;
    for(int i=0;i<pts.size();i++)if(pts[i].linz_mark()&&(pts[i].linz_code()==code))return i;
    return -1;
}

int SurveyPoints::row_of_base(const SurveyPoint &p) const
{
    for(int i=0;i<pts.size();i++)
    {
        const SurveyPoint &x=pts[i];
        if(x.rtk_base()&&(x.base==p.base)&&(x.datum==p.datum)&&(x.lat==p.lat)&&(x.lon==p.lon)&&
           ((x.h==p.h)||(!std::isfinite(x.h)&&!std::isfinite(p.h))))return i;
    }
    return -1;
}

int SurveyPoints::add_base(const SurveyPoint &p)
{
    //(another GUI's points first: one copy of a base, the one there already)
    sync_if_changed();
    const int there=row_of_base(p);
    if(there>=0)return there;
    SurveyPoint q=p;
    q.mode=10;
    if(q.id.isEmpty())q.id=QUuid::createUuid().toString(QUuid::WithoutBraces);
    //(a name that's already there: the copy's another)
    QString name=q.name;
    for(int k=2;[&]{for(const SurveyPoint &x:pts)if(x.name==name)return true;return false;}();k++)name=QString("%1 (%2)").arg(q.name).arg(k);
    q.name=name;
    begin_undo("add "+q.name,{q.id});
    pts.push_back(q);
    save();
    emit changed();
    emit note(QString("%1 added to your points: the RTK base's antenna as it sends it (%2)").arg(q.name,q.datum_epoch_text(true)));
    return row_of(q.id);
}

int SurveyPoints::add_linz(const SurveyPoint &p)
{
    //(another GUI's points first: one copy of a mark, the one there already)
    sync_if_changed();
    const int there=row_of_linz(p.linz_code());
    if(there>=0)return there;
    SurveyPoint q=p;
    if(q.id.isEmpty())q.id=QUuid::createUuid().toString(QUuid::WithoutBraces);
    //(a name of the user's own that's already "LINZ CODE": the copy's another)
    QString name=q.name;
    for(int k=2;[&]{for(const SurveyPoint &x:pts)if(x.name==name)return true;return false;}();k++)name=QString("%1 (%2)").arg(q.name).arg(k);
    q.name=name;
    begin_undo("add "+q.name,{q.id});
    pts.push_back(q);
    save();
    emit changed();
    emit note(QString("%1 added to your points: LINZ's mark %2 as published (NZGD2000%3), locked")
              .arg(q.name,q.linz_code(),std::isfinite(q.h_msl)?QString(", its NZVD2016 height"):QString()));
    return row_of(q.id);
}

void SurveyPoints::ground_height(int i)
{
    if((i<0)||(i>=pts.size()))return;
    //(found again by where it is when the height comes: it may have been
    //moved, or others deleted, meanwhile)
    const double lat=pts[i].lat,lon=pts[i].lon;
    const QString name=pts[i].name,id=pts[i].id;
    terrain->height_at(lat,lon,this,[this,lat,lon,name,id](double h)
    {
        for(SurveyPoint &p:pts)if(p.dropped()&&(p.lat==lat)&&(p.lon==lon)&&(p.id==id)&&(p.height_from=="ground"))
        {
            if(!std::isfinite(h))
            {
                emit note("the ground's height at "+name+" couldn't be had (offline?): it's tried again when the GUI starts");
                return;
            }
            //(the terrain's heights are above sea level, rough: EGM96's at
            //the point for its height above the ellipsoid)
            p.h_msl=h;
            p.height_system="egm96";
            p.h=h+heights::egm96_n(lat,lon);
            save();
            emit changed();
            return;
        }
    });
}

//------------------------------------------------- points.json, shared safely

bool SurveyPoints::read_doc(Doc &d,QByteArray *bytes,QString &why) const
{
    d=Doc();
    QFile f(file());
    if(!f.exists())
    {
        why="not there";
        return false;
    }
    if(!f.open(QIODevice::ReadOnly))
    {
        why=f.errorString();
        return false;
    }
    const QByteArray b=f.readAll();
    f.close();
    if(bytes)*bytes=b;
    QJsonParseError pe;
    const QJsonDocument j=QJsonDocument::fromJson(b,&pe);
    if(!j.isObject())
    {
        why="not JSON: "+pe.errorString();
        return false;
    }
    const QJsonObject o=j.object();
    //(each as this build writes it, so both sides compare alike)
    for(const QJsonValue &v:o.value("points").toArray())
    {
        if(!v.isObject())continue;
        const SurveyPoint sp=SurveyPoint::from_json(v.toObject());
        if(!std::isfinite(sp.lat)||!std::isfinite(sp.lon))continue;
        d.pts.push_back(sp.to_json());
    }
    for(const QJsonValue &v:o.value("routes").toArray())d.rts.push_back(route_json(route_from(v.toObject())));
    d.reference=o.value("reference").toString();
    d.top=o;
    for(const char *k:{"points","routes","reference"})d.top.remove(k);
    return true;
}

void SurveyPoints::remember(const Doc &d)
{
    base_pts.clear();
    base_rts.clear();
    for(const QJsonObject &o:d.pts)base_pts.insert(o.value("id").toString(),o);
    for(const QJsonObject &o:d.rts)base_rts.insert(o.value("id").toString(),o);
    base_ref=d.reference;
    have_base=true;
}

SurveyPoints::Doc SurveyPoints::doc() const
{
    Doc d;
    for(const SurveyPoint &p:pts)d.pts.push_back(p.to_json());
    for(const SurveyRoute &r:rts)d.rts.push_back(route_json(r));
    d.reference=reference;
    d.top=top;
    return d;
}

bool SurveyPoints::merge(const Doc &theirs,QString &what)
{
    what.clear();
    if(!have_base)return false;
    //three ways, by id: the file now (theirs), what's here (ours), and the
    //file as this last read or wrote it (the base). A side that's the
    //base's hasn't changed it, so the other's change stands; both changed,
    //this one's (the later) stands; deleted on one side and changed on the
    //other, the change stands; new on either side, it's added
    int added=0,changed=0,deleted=0,both=0;
    QHash<QString,QJsonObject> tp;
    QStringList t_order;
    for(const QJsonObject &o:theirs.pts)
    {
        const QString id=o.value("id").toString();
        if(id.isEmpty()||tp.contains(id))continue;
        tp.insert(id,o);
        t_order<<id;
    }
    QHash<QString,QJsonObject> op;
    for(const SurveyPoint &p:pts)op.insert(p.id,p.to_json());
    QVector<SurveyPoint> out;
    for(const SurveyPoint &p:pts)
    {
        const QJsonObject &o=op[p.id];
        const auto b=base_pts.constFind(p.id);
        const bool in_base=(b!=base_pts.constEnd());
        const auto t=tp.constFind(p.id);
        if(t!=tp.constEnd())
        {
            if(*t==o)
            {
                out.push_back(p);
                continue;
            }
            const bool ours_changed=!in_base||(*b!=o);
            const bool theirs_changed=!in_base||(*b!=*t);
            if(theirs_changed&&!ours_changed)
            {
                out.push_back(SurveyPoint::from_json(*t));
                changed++;
            }
            else
            {
                out.push_back(p);
                if(theirs_changed)both++;
            }
        }
        //(not in the file: deleted there if it was in the base and isn't
        //changed here since; else new here, or changed here since)
        else if(in_base&&(*b==o))deleted++;
        else out.push_back(p);
    }
    for(const QString &id:t_order)
    {
        if(op.contains(id))continue;
        const QJsonObject &t=tp[id];
        //(deleted here, unchanged there since: it stays deleted)
        const auto b=base_pts.constFind(id);
        if((b!=base_pts.constEnd())&&(*b==t))continue;
        out.push_back(SurveyPoint::from_json(t));
        added++;
    }
    //the routes, the same way
    QHash<QString,QJsonObject> tr;
    QStringList tr_order;
    for(const QJsonObject &o:theirs.rts)
    {
        const QString id=o.value("id").toString();
        if(id.isEmpty()||tr.contains(id))continue;
        tr.insert(id,o);
        tr_order<<id;
    }
    QVector<SurveyRoute> rout;
    QSet<QString> ours_r;
    int r_changed=0;
    for(const SurveyRoute &r:rts)
    {
        ours_r.insert(r.id);
        const QJsonObject o=route_json(r);
        const auto b=base_rts.constFind(r.id);
        const bool in_base=(b!=base_rts.constEnd());
        const auto t=tr.constFind(r.id);
        if(t!=tr.constEnd())
        {
            const bool ours_changed=!in_base||(*b!=o);
            const bool theirs_changed=!in_base||(*b!=*t);
            if((*t!=o)&&theirs_changed&&!ours_changed)
            {
                rout.push_back(route_from(*t));
                r_changed++;
            }
            else rout.push_back(r);
        }
        else if(in_base&&(*b==o))r_changed++;
        else rout.push_back(r);
    }
    for(const QString &id:tr_order)
    {
        if(ours_r.contains(id))continue;
        const auto b=base_rts.constFind(id);
        if((b!=base_rts.constEnd())&&(*b==tr[id]))continue;
        rout.push_back(route_from(tr[id]));
        r_changed++;
    }
    //the reference: theirs if only they changed it
    QString ref=reference;
    if((theirs.reference!=reference)&&(theirs.reference!=base_ref)&&(reference==base_ref))ref=theirs.reference;
    //(the top level's other keys: theirs added to ours)
    for(auto k=theirs.top.constBegin();k!=theirs.top.constEnd();++k)if(!top.contains(k.key()))top.insert(k.key(),k.value());
    //what changed here
    bool any=(out.size()!=pts.size())||(rout.size()!=rts.size())||(ref!=reference);
    if(!any)for(int k=0;k<out.size();k++)if(out[k].to_json()!=op.value(pts[k].id)||(out[k].id!=pts[k].id)){any=true;break;}
    if(!any)for(int k=0;k<rout.size();k++)if(route_json(rout[k])!=route_json(rts[k])){any=true;break;}
    pts=out;
    rts=rout;
    reference=ref;
    //(routes' points that are gone, from both: out of them)
    QSet<QString> ids;
    for(const SurveyPoint &p:pts)ids.insert(p.id);
    for(SurveyRoute &rt:rts)
    {
        for(int k=rt.points.size()-1;k>=0;k--)if(!ids.contains(rt.points[k]))
        {
            rt.points.removeAt(k);
            if(k<rt.at)rt.at--;
        }
        rt.at=qBound(0,rt.at,(int)rt.points.size());
        for(int k=rt.made.size()-1;k>=0;k--)if(!ids.contains(rt.made[k]))rt.made.removeAt(k);
    }
    if(!reference.isEmpty()&&(row_of(reference)<0))reference.clear();
    //(said when anything came from the other, or an edit in both was decided)
    if(any||both)
    {
        QStringList w;
        if(added)w<<QString("%1 new").arg(added);
        if(changed)w<<QString("%1 changed").arg(changed);
        if(deleted)w<<QString("%1 deleted").arg(deleted);
        if(r_changed)w<<QString("%1 route%2 changed").arg(r_changed).arg((r_changed==1)?"":"s");
        if(both)w<<QString("%1 edited in both, this one's edit kept").arg(both);
        what="another JGNSS window changed the survey points ("+file()+"): merged here"+(w.isEmpty()?QString():": "+w.join(", "));
    }
    return any;
}

void SurveyPoints::watch()
{
    if(no_save)return;
    if(!watcher)
    {
        watcher=new QFileSystemWatcher(this);
        sync_timer=new QTimer(this);
        sync_timer->setSingleShot(true);
        sync_timer->setInterval(300);
        connect(sync_timer,&QTimer::timeout,this,&SurveyPoints::sync);
        connect(watcher,&QFileSystemWatcher::fileChanged,this,[this]{sync_timer->start();});
        //(the folder: the file made or replaced there, not the lock file or
        //the backups coming and going)
        connect(watcher,&QFileSystemWatcher::directoryChanged,this,[this]
        {
            const QFileInfo fi(file());
            if((fi.exists()?fi.lastModified():QDateTime())!=seen_time||(fi.exists()?fi.size():-1)!=seen_size)sync_timer->start();
        });
    }
    //(the file, and its folder: a file replaced whole (QSaveFile's rename)
    //is watched again; the folder made, so another GUI's first file is seen)
    const QString dir=QFileInfo(file()).absolutePath();
    if(!QFileInfo::exists(dir))QDir().mkpath(dir);
    if(QFileInfo::exists(dir)&&!watcher->directories().contains(dir))watcher->addPath(dir);
    if(QFileInfo::exists(file())&&!watcher->files().contains(file()))watcher->addPath(file());
}

void SurveyPoints::sync()
{
    if(no_save)return;
    watch();
    //(no lock to read: the file's only ever replaced whole)
    const QFileInfo fi(file());
    seen_time=fi.exists()?fi.lastModified():QDateTime();
    seen_size=fi.exists()?fi.size():-1;
    Doc theirs;
    QString why;
    if(!read_doc(theirs,nullptr,why))return;
    //(the file as this last had it: nothing new)
    bool same=have_base&&(theirs.pts.size()==base_pts.size())&&(theirs.rts.size()==base_rts.size())&&(theirs.reference==base_ref);
    if(same)for(const QJsonObject &o:theirs.pts)if(base_pts.value(o.value("id").toString())!=o){same=false;break;}
    if(same)for(const QJsonObject &o:theirs.rts)if(base_rts.value(o.value("id").toString())!=o){same=false;break;}
    if(same)return;
    QString what;
    const bool ch=merge(theirs,what);
    remember(theirs);
    if(!what.isEmpty())emit note(what);
    if(ch)
    {
        emit changed();
        emit routes_changed();
        emit reference_changed();
    }
}

void SurveyPoints::sync_now()
{
    sync();
}

void SurveyPoints::sync_if_changed()
{
    //(another GUI's changes, if the file's changed since this one read or
    //wrote it: before a new point's named, so two aren't both P1)
    const QFileInfo fi(file());
    if((fi.exists()?fi.lastModified():QDateTime())!=seen_time||(fi.exists()?fi.size():-1)!=seen_size)sync();
}

void SurveyPoints::back_up(const QByteArray &bytes)
{
    const int keep=SurveySettings::load().backups;
    if((keep<=0)||bytes.isEmpty())return;
    QDir d(backup_dir());
    if(!d.mkpath("."))return;
    //(the same as the newest kept: not again)
    const QStringList old=backups();
    if(!old.isEmpty())
    {
        QFile nf(old.first());
        if(nf.open(QIODevice::ReadOnly)&&(nf.readAll()==bytes))return;
    }
    //(named by the time, UTC, and a two-digit count within the same
    //millisecond: they sort by name in time order, so the newest is first
    //and the oldest are the ones dropped. A bare "-2" after the time sorted
    //before the first save of that millisecond, and could drop the newest)
    const QString stamp=QDateTime::currentDateTimeUtc().toString("yyyyMMdd-HHmmss-zzz");
    QString name;
    for(int k=0;k<100;k++)
    {
        name=d.filePath(QString("points-%1-%2.json").arg(stamp).arg(k,2,10,QChar('0')));
        if(!QFileInfo::exists(name))break;
    }
    QSaveFile s(name);
    if(!s.open(QIODevice::WriteOnly)||(s.write(bytes)<0)||!s.commit())
    {
        emit note("couldn't keep a copy of the survey points in "+backup_dir()+": "+s.errorString());
        return;
    }
    const QStringList now=backups();
    for(int k=keep;k<now.size();k++)QFile::remove(now[k]);
}

QStringList SurveyPoints::backups() const
{
    QStringList v;
    const QDir d(backup_dir());
    for(const QString &n:d.entryList({"points-*.json"},QDir::Files,QDir::Name|QDir::Reversed))v<<d.filePath(n);
    return v;
}

bool SurveyPoints::count_in(const QString &f,int &n_points,int &n_routes)
{
    n_points=n_routes=0;
    QFile x(f);
    if(!x.open(QIODevice::ReadOnly))return false;
    const QJsonDocument j=QJsonDocument::fromJson(x.readAll());
    if(!j.isObject())return false;
    n_points=j.object().value("points").toArray().size();
    n_routes=j.object().value("routes").toArray().size();
    return true;
}

bool SurveyPoints::restore(const QString &backup,QString &error)
{
    QFile f(backup);
    if(!f.open(QIODevice::ReadOnly))
    {
        error="can't open "+backup+": "+f.errorString();
        return false;
    }
    const QJsonDocument j=QJsonDocument::fromJson(f.readAll());
    if(!j.isObject())
    {
        error=backup+" isn't a survey points file";
        return false;
    }
    QVector<SurveyPoint> np;
    for(const QJsonValue &v:j.object().value("points").toArray())
    {
        if(!v.isObject())continue;
        SurveyPoint sp=SurveyPoint::from_json(v.toObject());
        if(!std::isfinite(sp.lat)||!std::isfinite(sp.lon))continue;
        if(sp.id.isEmpty())sp.id=QUuid::createUuid().toString(QUuid::WithoutBraces);
        np.push_back(sp);
    }
    QVector<SurveyRoute> nr;
    for(const QJsonValue &v:j.object().value("routes").toArray())
    {
        SurveyRoute r=route_from(v.toObject());
        if(r.id.isEmpty())r.id=QUuid::createUuid().toString(QUuid::WithoutBraces);
        nr.push_back(r);
    }
    //(undoable: everything there now, and everything it brings back)
    QStringList pid,rid;
    for(const SurveyPoint &p:pts)pid<<p.id;
    for(const SurveyPoint &p:np)if(!pid.contains(p.id))pid<<p.id;
    for(const SurveyRoute &r:rts)rid<<r.id;
    for(const SurveyRoute &r:nr)if(!rid.contains(r.id))rid<<r.id;
    begin_undo("put back "+QFileInfo(backup).fileName(),pid,rid,true);
    pts=np;
    rts=nr;
    reference=j.object().value("reference").toString();
    if(row_of(reference)<0)reference.clear();
    save();
    emit changed();
    emit routes_changed();
    emit reference_changed();
    return true;
}

void SurveyPoints::begin_undo(const QString &text,const QStringList &point_ids,const QStringList &route_ids,bool ref)
{
    UndoStep u;
    u.text=text;
    for(const QString &id:point_ids)
    {
        const int r=row_of(id);
        u.pts.push_back({id,(r>=0)?pts[r].to_json():QJsonObject()});
        u.rows.push_back((r>=0)?r:pts.size());
    }
    for(const QString &id:route_ids)
    {
        const int i=route_index(id);
        u.rts.push_back({id,(i>=0)?route_json(rts[i]):QJsonObject()});
    }
    u.ref=ref;
    u.ref_id=reference;
    undos.push_back(u);
    //(the newest hundred)
    while(undos.size()>100)undos.removeFirst();
    emit undo_changed();
}

void SurveyPoints::drop_undo()
{
    if(undos.isEmpty())return;
    undos.removeLast();
    emit undo_changed();
}

void SurveyPoints::undo()
{
    if(undos.isEmpty())return;
    const UndoStep u=undos.takeLast();
    //the points as they were: those that weren't there go, the others come
    //back where they were (in their rows' order, so each lands there)
    QVector<int> order(u.pts.size());
    for(int k=0;k<order.size();k++)order[k]=k;
    std::stable_sort(order.begin(),order.end(),[&u](int a,int b){return u.rows[a]<u.rows[b];});
    for(int k:order)if(u.pts[k].second.isEmpty())
    {
        const int r=row_of(u.pts[k].first);
        if(r>=0)pts.remove(r);
    }
    for(int k:order)if(!u.pts[k].second.isEmpty())
    {
        const SurveyPoint p=SurveyPoint::from_json(u.pts[k].second);
        const int r=row_of(p.id);
        if(r>=0)pts[r]=p;
        else pts.insert(qBound(0,u.rows[k],(int)pts.size()),p);
    }
    for(const auto &x:u.rts)
    {
        const int i=route_index(x.first);
        if(x.second.isEmpty())
        {
            if(i>=0)rts.remove(i);
        }
        else if(i>=0)rts[i]=route_from(x.second);
        else rts.push_back(route_from(x.second));
    }
    if(u.ref)reference=(row_of(u.ref_id)>=0)?u.ref_id:QString();
    //(routes' points that aren't there: out of them)
    QSet<QString> ids;
    for(const SurveyPoint &p:pts)ids.insert(p.id);
    for(SurveyRoute &rt:rts)
    {
        for(int k=rt.points.size()-1;k>=0;k--)if(!ids.contains(rt.points[k]))
        {
            rt.points.removeAt(k);
            if(k<rt.at)rt.at--;
        }
        rt.at=qBound(0,rt.at,(int)rt.points.size());
    }
    if(!reference.isEmpty()&&(row_of(reference)<0))reference.clear();
    save();
    emit note("undone: "+u.text);
    emit changed();
    emit routes_changed();
    emit reference_changed();
    emit undo_changed();
}

void SurveyPoints::load()
{
    QFile f(file());
    if(!f.exists())
    {
        remember(Doc());
        return;
    }
    QJsonParseError pe;
    QJsonDocument d;
    if(!f.open(QIODevice::ReadOnly))
    {
        //(there, but not opened (its permissions, the disk): not unreadable,
        //so left as it is, and not written over with none)
        no_save=true;
        const QString why=f.errorString();
        QTimer::singleShot(0,this,[this,why]{emit note("the survey points' file couldn't be opened ("+why+"): "+file()+" is left as it is, and nothing's saved to it this run");});
        return;
    }
    d=QJsonDocument::fromJson(f.readAll(),&pe);
    f.close();
    {
        const QFileInfo fi(file());
        seen_time=fi.lastModified();
        seen_size=fi.size();
    }
    if(!d.isObject())
    {
        //(not read: kept aside, never written over; named by the time, UTC,
        //its Z said (the log shows the name); until 9 Dec 2026 local time)
        const QString aside=file()+".unreadable-"+QDateTime::currentDateTimeUtc().toString("yyyyMMdd-HHmmss")+"Z";
        QFile::rename(file(),aside);
        QTimer::singleShot(0,this,[this,aside]{emit note("the survey points' file couldn't be read: it's kept as "+aside);});
        remember(Doc());
        return;
    }
    bool given=false;
    for(const QJsonValue &v:d.object().value("points").toArray())
    {
        //(not a point: left out, never a point with no place)
        if(!v.isObject())continue;
        const SurveyPoint sp=SurveyPoint::from_json(v.toObject());
        if(!std::isfinite(sp.lat)||!std::isfinite(sp.lon))continue;
        pts.push_back(sp);
        //(files from before 1 December's route have no ids)
        if(pts.back().id.isEmpty())
        {
            pts.back().id=QUuid::createUuid().toString(QUuid::WithoutBraces);
            given=true;
        }
    }
    for(const QJsonValue &v:d.object().value("routes").toArray())
    {
        SurveyRoute r=route_from(v.toObject());
        if(r.id.isEmpty())
        {
            r.id=QUuid::createUuid().toString(QUuid::WithoutBraces);
            given=true;
        }
        rts.push_back(r);
    }
    //(the one route of the builds of the evening of 1 December: Route 1)
    if(d.object().contains("route"))
    {
        SurveyRoute r;
        r.id=QUuid::createUuid().toString(QUuid::WithoutBraces);
        r.name=next_route_name();
        for(const QJsonValue &p:d.object().value("route").toArray())r.points.push_back(p.toString());
        r.at=qBound(0,d.object().value("route_at").toInt(),(int)r.points.size());
        if(!r.points.isEmpty())
        {
            rts.push_back(r);
            old_route_id=r.id;
        }
        given=true;
    }
    //(the point the fixes are compared with: the Map's statistics, the RTK
    //and Plots tabs, Settings' positions)
    reference=d.object().value("reference").toString();
    if(!reference.isEmpty()&&(row_of(reference)<0))reference.clear();
    top=d.object();
    for(const char *k:{"points","routes","reference","route","route_at"})top.remove(k);
    //(the base: the file as read, each point as this build writes it)
    remember(doc());
    //(ids given: the file has them now. Written as it is, not merged: its
    //points had no ids to merge by)
    if(given)
    {
        have_base=false;
        save();
    }
}

void SurveyPoints::set_reference(const QString &id)
{
    const QString v=(row_of(id)>=0)?id:QString();
    if(v==reference)return;
    reference=v;
    save();
    emit reference_changed();
}

bool SurveyPoints::reference_point(SurveyPoint &p) const
{
    const int r=row_of(reference);
    if(r<0)return false;
    p=pts[r];
    return true;
}

void SurveyPoints::save()
{
    if(no_save)return;
    const QString f=file();
    QDir().mkpath(QFileInfo(f).absolutePath());
    //(one jgnss at a time: read, merged, written)
    QLockFile lock(f+".lock");
    lock.setStaleLockTime(15000);
    const bool locked=lock.tryLock(3000);
    //the file as it is now: another jgnss's changes since this one last
    //read or wrote it merged in first, so none of them is lost
    QByteArray bytes;
    Doc theirs;
    QString why,what;
    bool merged=false;
    if(QFileInfo::exists(f))
    {
        if(read_doc(theirs,&bytes,why))merged=merge(theirs,what);
        else if(!bytes.isEmpty())
        {
            //(there and not survey points (something else wrote it): kept
            //aside, never written over)
            const QString aside=f+".unreadable-"+QDateTime::currentDateTimeUtc().toString("yyyyMMdd-HHmmss")+"Z";
            QFile::rename(f,aside);
            emit note("the survey points' file had become unreadable: it's kept as "+aside);
            bytes.clear();
        }
    }
    //(kept as it was, before it's written over)
    back_up(bytes);
    const Doc d=doc();
    QJsonObject o=d.top;
    o["what"]="JGNSS's survey points";
    QJsonArray a;
    for(const QJsonObject &p:d.pts)a.push_back(p);
    o["points"]=a;
    QJsonArray ra;
    for(const QJsonObject &r:d.rts)ra.push_back(r);
    if(!ra.isEmpty())o["routes"]=ra;
    else o.remove("routes");
    if(!d.reference.isEmpty())o["reference"]=d.reference;
    else o.remove("reference");
    //(written whole and then put in place: a crash can't leave half a file)
    QSaveFile sf(f);
    if(!sf.open(QIODevice::WriteOnly)||(sf.write(QJsonDocument(o).toJson(QJsonDocument::Indented))<0)||!sf.commit())
        emit note("couldn't save the survey points to "+f+": "+sf.errorString());
    else remember(d);
    {
        const QFileInfo fi(f);
        seen_time=fi.exists()?fi.lastModified():QDateTime();
        seen_size=fi.exists()?fi.size():-1;
    }
    if(locked)lock.unlock();
    else emit note("the survey points' lock ("+f+".lock) wasn't had in 3 s: saved without it");
    watch();
    //(what came from another jgnss: said, and shown once this change is done)
    if(!what.isEmpty())emit note(what);
    if(merged)QTimer::singleShot(0,this,[this]{emit changed();emit routes_changed();emit reference_changed();});
}

int SurveyPoints::add(const SurveyPoint &p)
{
    SurveyPoint q=p;
    if(q.id.isEmpty())q.id=QUuid::createUuid().toString(QUuid::WithoutBraces);
    begin_undo("add "+q.name,{q.id});
    pts.push_back(q);
    save();
    emit changed();
    return row_of(q.id);
}

void SurveyPoints::remove(QList<int> rows)
{
    std::sort(rows.begin(),rows.end(),std::greater<int>());
    rows.erase(std::unique(rows.begin(),rows.end()),rows.end());
    //(undoable: the points, the routes they're on, the reference)
    QStringList ids,names,rids;
    for(int r:rows)if((r>=0)&&(r<pts.size()))
    {
        ids<<pts[r].id;
        names.prepend(pts[r].name);
    }
    if(ids.isEmpty())return;
    for(const SurveyRoute &rt:rts)for(const QString &id:ids)if(rt.points.contains(id)||rt.made.contains(id))
    {
        rids<<rt.id;
        break;
    }
    begin_undo((names.size()==1)?"delete "+names.first():QString("delete %1 points").arg(names.size()),ids,rids,true);
    bool route=false;
    for(int r:rows)if((r>=0)&&(r<pts.size()))
    {
        //(out of the routes too; each one's next stays its next)
        for(SurveyRoute &rt:rts)rt.made.removeAll(pts[r].id);
        for(SurveyRoute &rt:rts)for(int k=rt.points.size()-1;k>=0;k--)if(rt.points[k]==pts[r].id)
        {
            rt.points.removeAt(k);
            if(k<rt.at)rt.at--;
            rt.at=qBound(0,rt.at,(int)rt.points.size());
            route=true;
        }
        pts.remove(r);
    }
    const bool ref_gone=!reference.isEmpty()&&(row_of(reference)<0);
    if(ref_gone)reference.clear();
    save();
    emit changed();
    if(route)emit routes_changed();
    if(ref_gone)emit reference_changed();
}

int SurveyPoints::row_of(const QString &id) const
{
    if(id.isEmpty())return -1;
    for(int i=0;i<pts.size();i++)if(pts[i].id==id)return i;
    return -1;
}

int SurveyPoints::route_index(const QString &id) const
{
    for(int i=0;i<rts.size();i++)if(rts[i].id==id)return i;
    return -1;
}

QString SurveyPoints::next_route_name() const
{
    int top_n=0;
    for(const SurveyRoute &r:rts)
    {
        bool ok=false;
        const int k=r.name.startsWith("Route ")?r.name.mid(6).toInt(&ok):0;
        if(ok)top_n=qMax(top_n,k);
    }
    return QString("Route %1").arg(top_n+1);
}

QString SurveyPoints::add_route(const QString &name,const QList<int> &rows,const QList<int> &made)
{
    SurveyRoute r;
    r.id=QUuid::createUuid().toString(QUuid::WithoutBraces);
    r.name=name.trimmed().isEmpty()?next_route_name():name.trimmed();
    for(int x:rows)if((x>=0)&&(x<pts.size()))r.points.push_back(pts[x].id);
    for(int x:made)if((x>=0)&&(x<pts.size()))r.made.push_back(pts[x].id);
    begin_undo("add "+r.name,{},{r.id});
    rts.push_back(r);
    save();
    emit routes_changed();
    return r.id;
}

void SurveyPoints::rename_route(const QString &id,const QString &name)
{
    const int i=route_index(id);
    if((i<0)||name.trimmed().isEmpty()||(rts[i].name==name.trimmed()))return;
    begin_undo("rename "+rts[i].name,{},{id});
    rts[i].name=name.trimmed();
    save();
    emit routes_changed();
}

QList<int> SurveyPoints::made_for(const QString &id,int *kept) const
{
    QList<int> rows;
    if(kept)*kept=0;
    const int i=route_index(id);
    if(i<0)return rows;
    for(const QString &p:rts[i].made)
    {
        const int row=row_of(p);
        if((row<0)||!rts[i].points.contains(p))continue;
        //(another route has it too: it stays)
        bool other=false;
        for(int k=0;k<rts.size();k++)if((k!=i)&&rts[k].points.contains(p))other=true;
        if(other)
        {
            if(kept)(*kept)++;
        }
        else rows.push_back(row);
    }
    return rows;
}

void SurveyPoints::delete_route(const QString &id,bool with_made)
{
    const int i=route_index(id);
    if(i<0)return;
    const QList<int> made=with_made?made_for(id):QList<int>();
    //(undoable, with the points made for it: one step)
    QStringList pid,rid{id};
    for(int r:made)pid<<pts[r].id;
    for(const SurveyRoute &rt:rts)if(rt.id!=id)for(const QString &p:pid)if(rt.points.contains(p)||rt.made.contains(p))
    {
        rid<<rt.id;
        break;
    }
    begin_undo("delete "+rts[i].name,pid,rid,true);
    rts.remove(i);
    //(its points too, in the same step: not one of their own)
    if(!made.isEmpty())
    {
        QList<int> rows=made;
        std::sort(rows.begin(),rows.end(),std::greater<int>());
        for(int r:rows)
        {
            for(SurveyRoute &rt:rts)
            {
                rt.made.removeAll(pts[r].id);
                for(int k=rt.points.size()-1;k>=0;k--)if(rt.points[k]==pts[r].id)
                {
                    rt.points.removeAt(k);
                    if(k<rt.at)rt.at--;
                    rt.at=qBound(0,rt.at,(int)rt.points.size());
                }
            }
            pts.remove(r);
        }
        if(!reference.isEmpty()&&(row_of(reference)<0))
        {
            reference.clear();
            emit reference_changed();
        }
    }
    save();
    emit routes_changed();
    if(!made.isEmpty())emit changed();
}

void SurveyPoints::set_route_points(const QString &id,const QStringList &point_ids)
{
    const int i=route_index(id);
    if((i<0)||(rts[i].points==point_ids))return;
    begin_undo("change "+rts[i].name,{},{id});
    //(those done stay done: the next is the first in the new order past
    //those of them at its start, each visit once (a route that comes back to
    //a point has it more than once). So none not reached is ever passed
    //over: a point moved before those done is next, and those done after it
    //are visited again. Until 2 December the next one stayed the next, and a
    //point moved past it counted as done without being visited)
    QHash<QString,int> done;
    for(int j=0;(j<rts[i].at)&&(j<rts[i].points.size());j++)done[rts[i].points[j]]++;
    int k=0;
    while((k<point_ids.size())&&(done.value(point_ids[k])>0))done[point_ids[k++]]--;
    rts[i].at=k;
    rts[i].points=point_ids;
    save();
    emit routes_changed();
}

void SurveyPoints::set_route_at(const QString &id,int at)
{
    const int i=route_index(id);
    if(i<0)return;
    at=qBound(0,at,(int)rts[i].points.size());
    if(at==rts[i].at)return;
    rts[i].at=at;
    save();
    emit routes_changed();
}

void SurveyPoints::reverse_route(const QString &id)
{
    const int i=route_index(id);
    if(i<0)return;
    begin_undo("reverse "+rts[i].name,{},{id});
    std::reverse(rts[i].points.begin(),rts[i].points.end());
    rts[i].at=0;
    save();
    emit routes_changed();
}

QList<int> SurveyPoints::route_rows(const QString &id) const
{
    QList<int> r;
    const int i=route_index(id);
    if(i>=0)for(const QString &p:rts[i].points)r.push_back(row_of(p));
    return r;
}

double SurveyPoints::route_length(const QString &id) const
{
    const QList<int> r=route_rows(id);
    double total=0;
    for(int k=1;k<r.size();k++)if((r[k-1]>=0)&&(r[k]>=0))
    {
        double d,b;
        distance_to(pts[r[k-1]].lat,pts[r[k-1]].lon,pts[r[k]].lat,pts[r[k]].lon,d,b);
        total+=d;
    }
    return total;
}

void SurveyPoints::set_name(int i,const QString &s)
{
    if((i<0)||(i>=pts.size())||(pts[i].name==s))return;
    begin_undo("rename "+pts[i].name,{pts[i].id});
    pts[i].name=s;
    save();
    emit changed();
}

void SurveyPoints::set_note(int i,const QString &s)
{
    if((i<0)||(i>=pts.size())||(pts[i].note==s))return;
    begin_undo("the note of "+pts[i].name,{pts[i].id});
    pts[i].note=s;
    save();
    emit changed();
}

void SurveyPoints::set_show_datum(int i,const QString &key)
{
    if((i<0)||(i>=pts.size())||(pts[i].show_datum==key))return;
    pts[i].show_datum=key;
    save();
    emit changed();
}

void SurveyPoints::set_measured_datum(int i,const QString &datum,const QString &epoch)
{
    if((i<0)||(i>=pts.size()))return;
    SurveyPoint &p=pts[i];
    //(a LINZ mark's copy: LINZ's NZGD2000, locked)
    if(p.linz_mark())return;
    if((p.datum==datum)&&(p.epoch==epoch))return;
    begin_undo("the datum of "+p.name,{p.id});
    const QString was=p.datum_epoch_text(true);
    p.datum=datum;
    p.epoch=epoch;
    //(said in its note, kept: what it was, and when it was set)
    const QString said=QString("measured datum set to %1 on %2, was %3").arg(p.datum_epoch_text(true),
                       TimeShown::utc_text(QDateTime::currentDateTimeUtc(),"d MMM yyyy"),was);
    p.note=p.note.isEmpty()?said:p.note+"; "+said;
    save();
    emit changed();
}

//(Set the datum it was measured in...: a choice, with what it means)
static void measured_datum_dialog(SurveyPoints *points,const QString &id,QWidget *parent)
{
    const int row=points->row_of(id);
    if(row<0)return;
    const SurveyPoint p=points->list().at(row);
    QDialog d(parent);
    d.setWindowTitle("Set the datum "+p.name+" was measured in");
    QVBoxLayout *l=new QVBoxLayout(&d);
    QLabel *warn=new QLabel("<b>This changes what its coordinates mean</b>, not the coordinates: they stay as they are and are read "
                            "in the datum chosen here from now on. It's for a point saved with the wrong datum (a mark's NZGD2000 "
                            "coordinates typed in, say). To see a point in another datum, use <b>Show in</b>: that converts it and "
                            "changes nothing that's kept.",&d);
    warn->setWordWrap(true);
    warn->setStyleSheet("color:#c62828");
    l->addWidget(warn);
    QLabel *now=new QLabel(QString("Now: %1, %2 (%3)").arg(p.lat,0,'f',9).arg(p.lon,0,'f',9).arg(p.datum_epoch_text()),&d);
    now->setTextInteractionFlags(Qt::TextSelectableByMouse);
    l->addWidget(now);
    QFormLayout *f=new QFormLayout();
    QComboBox *datum=new QComboBox(&d);
    datum->addItem("NZGD2000 (no epoch: fixed to the ground)","NZGD2000");
    datum->addItem("ITRF2020, at an epoch","ITRF2020");
    datum->addItem("WGS84, at an epoch","WGS84");
    datum->addItem("Not known (as measured, never converted)","");
    const int at=datum->findData(p.datum);
    datum->setCurrentIndex((at>=0)?at:datum->count()-1);
    f->addRow("Measured in:",datum);
    QLineEdit *epoch=new QLineEdit(p.epoch.isEmpty()?p.utc:p.epoch,&d);
    epoch->setPlaceholderText("YYYY-MM-DDTHH:MM:SSZ (UTC)");
    epoch->setToolTip("the date its coordinates are at: ITRF2020's and WGS84's move with the plate, about 50 mm a year in New Zealand");
    f->addRow("Its epoch (UTC):",epoch);
    l->addLayout(f);
    auto dated=[datum,epoch]{const QString k=datum->currentData().toString();epoch->setEnabled((k=="ITRF2020")||(k=="WGS84"));};
    QObject::connect(datum,QOverload<int>::of(&QComboBox::currentIndexChanged),&d,dated);
    dated();
    QDialogButtonBox *bb=new QDialogButtonBox(QDialogButtonBox::Ok|QDialogButtonBox::Cancel,&d);
    bb->button(QDialogButtonBox::Ok)->setText("Set it");
    QObject::connect(bb,&QDialogButtonBox::accepted,&d,&QDialog::accept);
    QObject::connect(bb,&QDialogButtonBox::rejected,&d,&QDialog::reject);
    l->addWidget(bb);
    if(d.exec()!=QDialog::Accepted)return;
    const QString k=datum->currentData().toString();
    QString e;
    if((k=="ITRF2020")||(k=="WGS84"))
    {
        const double m=MapDatum::mjd_of(epoch->text());
        if(std::isfinite(m))e=QDateTime::fromMSecsSinceEpoch((qint64)std::llround((m-40587.0)*86400000.0),QTimeZone::utc()).toString(Qt::ISODate);
    }
    points->set_measured_datum(points->row_of(id),k,e);
}

void add_height_actions(QMenu *m,SurveyPoints *points,int row)
{
    if(!points||(row<0)||(row>=points->list().size()))return;
    const SurveyPoint p=points->list().at(row);
    if(!p.height_assumed())return;
    const QString id=p.id;
    m->addSection(QString("Its height %1 m, typed before 8 Dec, is read as EGM96").arg(p.h_msl,0,'f',3));
    QAction *nz=m->addAction(QString("Re-interpret %1 m as NZVD2016 (what LINZ publishes)").arg(p.h_msl,0,'f',3),points,
                             [points,id]{points->reinterpret_height(points->row_of(id),(int)heights::Nzvd2016);});
    double n=0;
    const bool have=heights::nzgeoid_n(p.lat,p.lon,n);
    nz->setToolTip(have?QString("its height above the ellipsoid then %1 m (NZGeoid2016's N %2 m here); now %3 m")
                         .arg(p.h_msl+n,0,'f',3).arg(n,0,'f',3).arg(p.h,0,'f',3)
                       :QString("worked out once NZGeoid2016 is loaded (Settings, Datums)"));
    QAction *el=m->addAction(QString("Re-interpret %1 m as ellipsoidal").arg(p.h_msl,0,'f',3),points,
                             [points,id]{points->reinterpret_height(points->row_of(id),(int)heights::Ellipsoidal);});
    el->setToolTip("the number is its height above the ellipsoid (GRS80) itself");
    QAction *keep=m->addAction("Keep it as EGM96",points,[points,id]{points->reinterpret_height(points->row_of(id),(int)heights::Egm96);});
    keep->setToolTip("it was EGM96's: kept so, and no longer marked");
}

void add_datum_actions(QMenu *m,SurveyPoints *points,int row,QWidget *parent)
{
    if(!points||(row<0)||(row>=points->list().size()))return;
    const SurveyPoint p=points->list().at(row);
    const QString id=p.id;
    const MapDatum *md=MapDatum::shared();
    QMenu *show=m->addMenu("Show in");
    show->setToolTip("this point's coordinates, and its pin, in another datum: converted from its own, which stays as it was measured");
    QAction *def=show->addAction(md->automatic()?QString("Use the default (%1, automatic)").arg(md->display_name())
                                               :QString("Use the default (%1)").arg(md->display_name()));
    if(md->automatic())def->setToolTip("Automatic (Settings, Map): "+md->automatic_why());
    def->setCheckable(true);
    def->setChecked(p.show_datum.isEmpty());
    QObject::connect(def,&QAction::triggered,points,[points,id]{points->set_show_datum(points->row_of(id),QString());});
    show->addSeparator();
    //(the datum framework's views, each region-tested at the point: New
    //Zealand's alone greyed elsewhere, the reason in the tooltip; the
    //plate-fixed frames in a submenu)
    show->setToolTipsVisible(true);
    QMenu *show_plates=nullptr;
    for(const MapDatum::Display d:MapDatum::displays())
    {
        QMenu *into=show;
        if(MapDatum::group_of(d)=="plates")
        {
            if(!show_plates)
            {
                show_plates=show->addMenu("ITRF2020 fixed to a plate (rigid plate assumed)");
                show_plates->setToolTipsVisible(true);
            }
            into=show_plates;
        }
        QAction *a=into->addAction(md->choice_name(d));
        a->setCheckable(true);
        a->setChecked(p.show_datum==MapDatum::display_key(d));
        QString why;
        if(!MapDatum::available(d,p.lat,p.lon,&why))
        {
            a->setEnabled(false);
            a->setToolTip(why);
        }
        const QString key=MapDatum::display_key(d);
        QObject::connect(a,&QAction::triggered,points,[points,id,key]{points->set_show_datum(points->row_of(id),key);});
    }
    //(its coordinates in each, as text: each labelled with its datum)
    QMenu *copy=m->addMenu("Copy coordinates in");
    copy->setToolTipsVisible(true);
    QMenu *copy_plates=nullptr;
    const double mjd=MapDatum::epoch_of(p);
    for(const MapDatum::Display d:MapDatum::displays())
    {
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
        if(!MapDatum::available(d,p.lat,p.lon,&why))
        {
            QAction *a=into->addAction(md->choice_name(d));
            a->setEnabled(false);
            a->setToolTip(why);
            continue;
        }
        const MapDatum::Placed s=md->place(p,d);
        const QString text=p.name+": "+md->coordinates_text(s,d,mjd,9);
        QAction *a=into->addAction(md->choice_name(d)+(s.in_datum?QString():QString(" (as measured: ")+s.note+")"));
        a->setToolTip(text);
        QObject::connect(a,&QAction::triggered,points,[text]{QGuiApplication::clipboard()->setText(text);});
    }
    QAction *set=m->addAction("Set the datum this point was measured in...",parent,[points,id,parent]{measured_datum_dialog(points,id,parent);});
    set->setToolTip("rarely needed: for a point saved with the wrong datum. It changes what its coordinates mean (Show in converts them instead)");
    //(a LINZ mark's copy is LINZ's NZGD2000, locked)
    if(p.linz_mark())
    {
        set->setEnabled(false);
        set->setToolTip("a copy of LINZ's mark: its coordinates are LINZ's NZGD2000 as published, and stay so");
    }
}

QString SurveyPoints::next_name() const
{
    int top=0;
    for(const SurveyPoint &p:pts)
    {
        bool ok=false;
        const int k=(p.name.startsWith('P'))?p.name.mid(1).toInt(&ok):0;
        if(ok)top=qMax(top,k);
    }
    return QString("P%1").arg(top+1);
}

Position SurveyPoints::now() const
{
    if(QDateTime::currentMSecsSinceEpoch()-last_ms>3000)return Position();
    return last;
}

RtkInfo SurveyPoints::rtk_now() const
{
    if(QDateTime::currentMSecsSinceEpoch()-last_rtk_ms>3000)return RtkInfo();
    return last_rtk;
}

QString SurveyPoints::hold_summary(const Marking &m)
{
    if((m.fixed==0)||!m.said)return QString();
    QString t;
    if(m.held==m.fixed)t="held throughout";
    else if(m.held==0)t=QString("not held (%1 position%2)").arg(m.fixed).arg((m.fixed==1)?"":"s");
    else t=QString("held for %1 of %2 positions").arg(m.held).arg(m.fixed);
    if(m.rechecking)t+=QString(", re-checking for %1").arg(m.rechecking);
    if(m.unchecked)t+=QString(", at the known place unchecked for %1").arg(m.unchecked);
    return t;
}

void SurveyPoints::update_from(const Snapshot &s)
{
    //(RTK's state, for Mark point's word on the fix)
    last_rtk=s.rtk;
    last_rtk_ms=QDateTime::currentMSecsSinceEpoch();
    const Position p=s.position();
    if(!p.ok)
    {
        if(mk.on)emit marking_changed();
        return;
    }
    //(a new position: RTK's a new epoch; the fix's, which the receiver
    //sends again for up to 2 s, somewhere else)
    const bool fresh=!last.ok||(p.mode!=last.mode)||(!Position::is_rtk(p.mode)?((p.lat!=last.lat)||(p.lon!=last.lon)||(p.h!=last.h)):(p.t!=last.t));
    last=p;
    last_ms=QDateTime::currentMSecsSinceEpoch();
    if(!mk.on)return;
    //(the receiver started again while marking: its time from 0 again. The
    //positions so far are another run's: start again from this one's, or the
    //span went negative and the mark never finished)
    if(!mk.got.isEmpty()&&std::isfinite(p.t)&&std::isfinite(mk.got.back().t)&&(p.t<mk.got.back().t-1))
    {
        mk.got.clear();
        mk.fixed=mk.held=mk.not_held=mk.rechecking=mk.unchecked=0;
        mk.said=false;
    }
    if(fresh)
    {
        mk.got.push_back(p);
        //(an RTK fixed one: held or not, as the receiver says)
        if(p.mode==4)
        {
            const QString w=s.rtk.hold_word();
            mk.fixed++;
            if(!w.isEmpty())mk.said=true;
            if(w=="held")mk.held++;
            else if(w=="not held")mk.not_held++;
            else if(w=="re-checking")mk.rechecking++;
            if((w=="held")&&s.rtk.known_unchecked)mk.unchecked++;
        }
    }
    const double span=mk.got.isEmpty()?0:mk.got.back().t-mk.got.front().t;
    if(!mk.got.isEmpty()&&((mk.seconds<=1)||(span>=mk.seconds-1-0.01)))finish();
    else emit marking_changed();
}

void SurveyPoints::start_mark(const QString &name,const QString &note,int seconds,double antenna)
{
    sync_if_changed();
    mk=Marking();
    mk.on=true;
    mk.name=name.trimmed().isEmpty()?next_name():name.trimmed();
    mk.note=note.trimmed();
    mk.seconds=qMax(0,seconds);
    //(the antenna's height above the mark: taken off its heights)
    mk.antenna=std::isfinite(antenna)?qBound(0.0,antenna,SurveySettings::antenna_max):SurveySettings::load().antenna_height;
    mk.started_ms=QDateTime::currentMSecsSinceEpoch();
    //(the latest position, if it's that and it's recent)
    if((mk.seconds<=1)&&now().ok)
    {
        mk.got.push_back(last);
        if(last.mode==4)
        {
            const RtkInfo r=rtk_now();
            const QString w=r.hold_word();
            mk.fixed=1;
            mk.said=!w.isEmpty();
            mk.held=(w=="held");
            mk.not_held=(w=="not held");
            mk.rechecking=(w=="re-checking");
            mk.unchecked=(w=="held")&&r.known_unchecked;
        }
        finish();
        return;
    }
    emit marking_changed();
}

void SurveyPoints::finish_now()
{
    if(!mk.on)return;
    if(mk.got.isEmpty())
    {
        cancel_mark();
        return;
    }
    finish();
}

void SurveyPoints::cancel_mark()
{
    if(!mk.on)return;
    mk=Marking();
    emit marking_changed();
}

void SurveyPoints::finish()
{
    //the best mode it had, those positions alone (never two datums at once)
    int best=0;
    for(const Position &p:mk.got)if(Position::rank(p.mode)>Position::rank(best))best=p.mode;
    QVector<Position> u;
    for(const Position &p:mk.got)if(p.mode==best)u.push_back(p);
    SurveyPoint sp;
    sp.id=QUuid::createUuid().toString(QUuid::WithoutBraces);
    sp.name=mk.name;
    sp.note=mk.note;
    sp.mode=best;
    sp.n=u.size();
    sp.seen=mk.got.size();
    sp.seconds=u.back().t-u.front().t;
    sp.datum=u.back().datum;
    sp.base=u.back().base;
    sp.utc=u.back().utc.isEmpty()?QDateTime::currentDateTimeUtc().toString(Qt::ISODate):u.back().utc;
    double la=0,lo=0,h=0,hm=0;
    int nh=0,nm=0;
    QVector<double> sh,sv;
    for(const Position &p:u)
    {
        la+=p.lat;
        lo+=p.lon;
        if(std::isfinite(p.h))
        {
            h+=p.h;
            nh++;
        }
        if(std::isfinite(p.h_msl))
        {
            hm+=p.h_msl;
            nm++;
        }
        if(std::isfinite(p.sigma_h))sh.push_back(p.sigma_h);
        if(std::isfinite(p.sigma_v))sv.push_back(p.sigma_v);
    }
    sp.lat=la/u.size();
    sp.lon=lo/u.size();
    //(the mark's: the antenna's height above it taken off; h_msl the
    //receiver's EGM96, as it was had)
    sp.antenna_height=mk.antenna;
    sp.h=nh?h/nh-mk.antenna:qQNaN();
    sp.h_msl=nm?hm/nm-mk.antenna:qQNaN();
    sp.height_system="egm96";
    auto med=[](QVector<double> v){if(v.isEmpty())return qQNaN();std::nth_element(v.begin(),v.begin()+v.size()/2,v.end());return v[v.size()/2];};
    sp.sigma_h=med(sh);
    sp.sigma_v=med(sv);
    if(u.size()>=2)
    {
        double se=0,sn=0,su=0;
        int nu=0;
        for(const Position &p:u)
        {
            double d,b;
            distance_to(sp.lat,sp.lon,p.lat,p.lon,d,b);
            const double br=qDegreesToRadians(b);
            se+=std::pow(d*std::sin(br),2);
            sn+=std::pow(d*std::cos(br),2);
            if(std::isfinite(p.h)&&std::isfinite(sp.h))
            {
                su+=std::pow(p.h-sp.antenna_h(),2);
                nu++;
            }
        }
        sp.sd_e=std::sqrt(se/u.size());
        sp.sd_n=std::sqrt(sn/u.size());
        sp.sd_u=nu?std::sqrt(su/nu):qQNaN();
    }
    //(how its RTK fixed positions were held, for the log: the fixed are
    //the ones kept when there were any)
    last_hold=(best==4)?hold_summary(mk):QString();
    mk=Marking();
    begin_undo("add "+sp.name,{sp.id});
    pts.push_back(sp);
    save();
    emit changed();
    emit marking_changed();
    emit marked(row_of(sp.id));
}

QString SurveyPoints::progress() const
{
    if(!mk.on)return QString();
    if(mk.got.isEmpty())
    {
        const qint64 w=(QDateTime::currentMSecsSinceEpoch()-mk.started_ms)/1000;
        return QString("Marking %1: waiting for a position%2").arg(mk.name).arg((w>=3)?QString(" (%1 s)").arg(w):QString());
    }
    int best=0,nb=0;
    for(const Position &p:mk.got)if(Position::rank(p.mode)>Position::rank(best))best=p.mode;
    for(const Position &p:mk.got)nb+=(p.mode==best);
    const double span=mk.got.back().t-mk.got.front().t;
    QString t=QString("Marking %1: %2 s of %3, ").arg(mk.name).arg(span+1,0,'f',0).arg(qMax(1,mk.seconds));
    t+=Position::kind(best);
    if(nb<mk.got.size())t+=QString(" (%1 of %2 positions)").arg(nb).arg(mk.got.size());
    //(RTK fixed: held throughout, or for how many)
    const QString held=(best==4)?hold_summary(mk):QString();
    if(!held.isEmpty())t+=", "+held;
    if(!now().ok)t+=", no position now";
    return t;
}

double SurveyPoints::progress_fraction() const
{
    if(!mk.on||mk.got.isEmpty())return 0;
    return qBound(0.0,(mk.got.back().t-mk.got.front().t+1)/qMax(1,mk.seconds),1.0);
}

bool SurveyPoints::export_to(const QString &file,QString &error,const QList<int> &rows) const
{
    //(by the name's ending, in the format's default datum (WGS84 now for GPX
    //and KML, else the map's), heights NZVD2016 where it can: the Export
    //dialog's defaults; --export-points's)
    const pointsexport::Options o=pointsexport::Options::defaults(pointsexport::format_of(file));
    QVector<SurveyPoint> v;
    if(rows.isEmpty())v=pts;
    else for(int r:rows)if((r>=0)&&(r<pts.size()))v.push_back(pts[r]);
    QStringList skipped;
    return pointsexport::write(file,v,rows.isEmpty()?rts:QVector<SurveyRoute>(),pts,o,error,&skipped);
}

//-------------------------------------------------------------- PointsTab

//(the coordinates are in the datum each point's shown in, C_shown: the
//default (Settings, Map) unless it's chosen; C_datum is the one it was
//measured in, kept as it was)
enum Col {C_name,C_mode,C_shown,C_lat,C_lon,C_hmsl,C_h,C_sigma,C_n,C_here,C_when,C_datum,C_note,C_count};

PointsTab::PointsTab(SurveyPoints *p,QWidget *parent):QWidget(parent),points(p)
{
    QVBoxLayout *l=new QVBoxLayout(this);
    QHBoxLayout *bl=new QHBoxLayout();
    show_b=new QPushButton(look::icon("go-jump"),"Show on the map",this);
    show_b->setToolTip("the point chosen, on the map (or double click it)");
    connect(show_b,&QPushButton::clicked,this,[this]{const QList<int> r=selected_rows();if(!r.isEmpty())emit show_on_map(r.first());});
    go_b=new QPushButton(look::icon("go-next"),"Go to",this);
    go_b->setToolTip("go to the point chosen: the Navigate tab, how far and which way");
    connect(go_b,&QPushButton::clicked,this,[this]{const QList<int> r=selected_rows();if(r.size()==1)emit go_to(r.first());});
    ref_b=new QPushButton(look::icon("flag-red"),"Compare with this",this);
    ref_b->setToolTip("The antenna is known to be at this point: fixes are compared with it (Map, RTK, Plots). One at a "
        "time, ringed in red.");
    connect(ref_b,&QPushButton::clicked,this,[this]
    {
        const QList<int> r=selected_rows();
        if(r.size()!=1)return;
        const QString id=points->list().at(r.first()).id;
        points->set_reference((id==points->reference_id())?QString():id);
    });
    delete_b=new QPushButton(look::icon("edit-delete"),"Delete",this);
    delete_b->setToolTip("delete the points chosen");
    connect(delete_b,&QPushButton::clicked,this,&PointsTab::delete_points);
    export_b=new QPushButton(look::icon("document-export"),"Export...",this);
    export_b->setToolTip("save the points in one datum and height system: CSV, CSV for surveyors (NZTM2000), GeoJSON, KML, GPX, DXF or LandXML");
    connect(export_b,&QPushButton::clicked,this,&PointsTab::export_points);
    undo_b=new QPushButton(look::icon("edit-undo"),"Undo",this);
    undo_b->setToolTip("take back the last delete or edit of the points and routes (Edit, Undo: Ctrl+Z)");
    connect(undo_b,&QPushButton::clicked,points,&SurveyPoints::undo);
    backups_b=new QPushButton(look::icon("document-open-recent"),"Backups...",this);
    backups_b->setToolTip("the points file's earlier versions, kept before each change (how many: Settings, Survey): one can be put back");
    connect(backups_b,&QPushButton::clicked,this,&PointsTab::backups_dialog);
    auto undo_state=[this]
    {
        undo_b->setEnabled(points->can_undo());
        undo_b->setText(points->can_undo()?"Undo "+points->undo_text():QString("Undo"));
    };
    connect(points,&SurveyPoints::undo_changed,this,undo_state);
    bl->addWidget(show_b);
    bl->addWidget(go_b);
    bl->addWidget(ref_b);
    bl->addWidget(delete_b);
    bl->addWidget(undo_b);
    bl->addStretch();
    bl->addWidget(backups_b);
    bl->addWidget(export_b);
    l->addLayout(bl);
    undo_state();
    head=new QLabel(this);
    head->setWordWrap(true);
    head->setTextInteractionFlags(Qt::TextSelectableByMouse);
    l->addWidget(head);
    table=new QTableWidget(0,C_count,this);
    table->setHorizontalHeaderLabels({"Name","Mode","Shown in","Latitude / N","Longitude / E","Height (sea level)","Height (ellipsoid)","± (1σ)","Positions","From here","Marked","Measured in","Note"});
    table->horizontalHeaderItem(C_shown)->setToolTip("The datum its coordinates are shown in (right click to change it). In orange with a *: it "
        "couldn't be converted, so it's as measured.");
    table->horizontalHeaderItem(C_lat)->setToolTip("its latitude in the datum it's shown in; in NZTM2000 (NZGD2000's grid) its northing, m");
    table->horizontalHeaderItem(C_lon)->setToolTip("its longitude in the datum it's shown in; in NZTM2000 its easting, m");
    table->horizontalHeaderItem(C_name)->setToolTip("double click to change it");
    table->horizontalHeaderItem(C_mode)->setToolTip("How it was made: RTK fixed (10 to 20 mm), RTK float, SBAS or standalone (a metre or two), PPP, "
        "typed in (Design), dropped on the map, or copied.");
    table->horizontalHeaderItem(C_hmsl)->setToolTip("above sea level in one system for every point: NZVD2016 (LINZ's NZGeoid2016) where its grid covers, "
                                                    "else EGM96's, said beside the number; of the mark (an antenna height taken off), m");
    table->horizontalHeaderItem(C_h)->setToolTip("above the ellipsoid, m, in the datum it's shown in");
    table->horizontalHeaderItem(C_sigma)->setToolTip("the solutions' own 1 sigma: horizontal and up, m");
    table->horizontalHeaderItem(C_n)->setToolTip("how many positions were averaged, over how long");
    table->horizontalHeaderItem(C_here)->setToolTip("How far and which way from the antenna. *: the two couldn't be put in one datum, so it may be a "
        "metre out.");
    table->horizontalHeaderItem(C_datum)->setToolTip("The datum it was measured in, and the date where the datum moves with the plate. Right click to "
        "correct it.");
    //(a right click on a point: its menu, as on the map)
    table->setContextMenuPolicy(Qt::CustomContextMenu);
    connect(table,&QTableWidget::customContextMenuRequested,this,[this](const QPoint &at)
    {
        const int r=table->rowAt(at.y());
        if(r<0)return;
        QMenu *m=row_menu(r);
        m->exec(table->viewport()->mapToGlobal(at));
        m->deleteLater();
    });
    table->horizontalHeaderItem(C_note)->setToolTip("double click to change it");
    table->verticalHeader()->hide();
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    table->setSelectionMode(QAbstractItemView::ExtendedSelection);
    table->setEditTriggers(QAbstractItemView::DoubleClicked|QAbstractItemView::EditKeyPressed);
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::Interactive);
    table->horizontalHeader()->setStretchLastSection(true);
    table->setAlternatingRowColors(true);
    l->addWidget(table,1);
    //(two or more chosen: the distance from one to the next, and in all)
    between=new QLabel(this);
    between->setWordWrap(true);
    between->setTextFormat(Qt::RichText);
    between->setTextInteractionFlags(Qt::TextSelectableByMouse);
    l->addWidget(between);
    foot=new QLabel(this);
    foot->setWordWrap(true);
    foot->setTextInteractionFlags(Qt::TextSelectableByMouse);
    foot->setText("<small>A point is the average of its positions, of the best kind it had (RTK fixed, else float, and so on), kept in the datum it was measured in. "
                  "Heights are the mark's: an antenna pole's height is taken off. Those in italics are the ground's from a terrain model, and rough. "
                  "Edits and deletes can be undone (Ctrl+Z), and earlier versions of the file are under Backups.</small>");
    l->addWidget(foot);
    connect(table,&QTableWidget::itemChanged,this,[this](QTableWidgetItem *it)
    {
        if(filling)return;
        //(a name can't be emptied: it goes back)
        const int r=it->row();
        if((it->column()==C_name)&&it->text().trimmed().isEmpty())QTimer::singleShot(0,this,&PointsTab::refill);
        else if(it->column()==C_name)points->set_name(r,it->text().trimmed());
        else if(it->column()==C_note)points->set_note(r,it->text().trimmed());
        else if((r<points->list().size())&&points->list().at(r).by_hand())
        {
            //(a dropped point's position typed, or a hand-placed one's height
            //in the system shown; anything else: as it was)
            bool ok=false;
            QString t=it->text().trimmed();
            for(const char *sys:{"NZVD2016","EGM96"})if(t.endsWith(sys))t=t.left(t.size()-(int)strlen(sys)).trimmed();
            const double v=t.toDouble(&ok);
            const SurveyPoint p=points->list().at(r);
            //(the cells are where it's shown, as move_dropped takes them: the
            //other coordinate as shown there too)
            const MapDatum::Placed s=MapDatum::shared()->place_shown(p);
            if((it->column()==C_lat)&&p.dropped()&&ok&&(std::fabs(v)<=90))points->move_dropped(r,v,s.lon);
            else if((it->column()==C_lon)&&p.dropped()&&ok&&(std::fabs(v)<=180))points->move_dropped(r,s.lat,v);
            else if((it->column()==C_hmsl)&&(ok||t.isEmpty()))points->set_dropped_height(r,ok?v:qQNaN());
            else QTimer::singleShot(0,this,&PointsTab::refill);
        }
    });
    //(a double click on a cell that can be typed in edits it: the name and
    //note, and a dropped point's position and height; on the rest it's the
    //point on the map)
    connect(table,&QTableWidget::cellDoubleClicked,this,[this](int r,int c)
    {
        const QTableWidgetItem *it=table->item(r,c);
        if(it&&(it->flags()&Qt::ItemIsEditable))return;
        emit show_on_map(r);
    });
    connect(table,&QTableWidget::itemSelectionChanged,this,[this]
    {
        const bool any=!selected_rows().isEmpty();
        show_b->setEnabled(any);
        refresh_ref_b();
        go_b->setEnabled(selected_rows().size()==1);
        delete_b->setEnabled(any);
        track_picks();
        refresh_between();
    });
    connect(points,&SurveyPoints::changed,this,&PointsTab::refill);
    connect(points,&SurveyPoints::reference_changed,this,&PointsTab::refill);
    //(the map's datum changed, or its model came: the distances again)
    connect(MapDatum::shared(),&MapDatum::changed,this,&PointsTab::refill);
    //(the times marked, as the times are shown: Settings, Map)
    connect(TimeShown::shared(),&TimeShown::changed,this,&PointsTab::refill);
    refill();
}

QList<int> PointsTab::selected_rows() const
{
    QList<int> r;
    for(const QModelIndex &i:table->selectionModel()->selectedRows())r.push_back(i.row());
    std::sort(r.begin(),r.end());
    return r;
}

void PointsTab::refresh_ref_b()
{
    const QList<int> r=selected_rows();
    ref_b->setEnabled(r.size()==1);
    const bool is=(r.size()==1)&&(points->list().at(r.first()).id==points->reference_id());
    ref_b->setText(is?"Don't compare with it":"Compare with this");
}

//(the points whose heights were typed before 8 December, read as EGM96's:
//a line for the Points tab's head)
static QString assumed_note(const QVector<SurveyPoint> &v)
{
    QStringList names;
    for(const SurveyPoint &p:v)if(p.height_assumed())names<<p.name.toHtmlEscaped();
    if(names.isEmpty())return QString();
    return QString("<br><span style='color:#e65100'><b>Height system: EGM96 (typed before 8 Dec)</b> for %1 (marked *): builds then read a typed "
                   "height as EGM96's, and it's still read so. A right click on %2 re-interprets it as NZVD2016 or ellipsoidal.</span>")
           .arg(names.join(", "),(names.size()==1)?QString("it"):QString("one"));
}

void PointsTab::refill()
{
    filling=true;
    const QVector<SurveyPoint> &v=points->list();
    //(the points chosen, by their ids in the rows as they were: rows move
    //when one's deleted)
    QStringList sel;
    for(int r:selected_rows())if(QTableWidgetItem *it=table->item(r,C_name))sel.push_back(it->data(Qt::UserRole).toString());
    const bool grow=table->rowCount()<v.size();
    table->setRowCount(v.size());
    for(int r=0;r<v.size();r++)
    {
        const SurveyPoint &p=v[r];
        auto cell=[&](int c,const QString &t,bool editable=false,Qt::Alignment a=Qt::AlignLeft|Qt::AlignVCenter)
        {
            QTableWidgetItem *it=table->item(r,c);
            if(!it)
            {
                it=new QTableWidgetItem();
                table->setItem(r,c,it);
            }
            it->setText(t);
            it->setTextAlignment(a);
            it->setFlags(editable?(Qt::ItemIsSelectable|Qt::ItemIsEnabled|Qt::ItemIsEditable):(Qt::ItemIsSelectable|Qt::ItemIsEnabled));
            it->setToolTip(point_html(p));
            return it;
        };
        const Qt::Alignment right=Qt::AlignRight|Qt::AlignVCenter;
        QFont bold=table->font();
        bold.setBold(true);
        QTableWidgetItem *nm=cell(C_name,p.name,true);
        nm->setFont(bold);
        nm->setData(Qt::UserRole,p.id);
        //(the reference: its red flag; the cells are kept from one fill to
        //the next, so one that isn't any more has it taken off)
        if(p.id==points->reference_id())
        {
            nm->setIcon(look::icon("flag-red"));
            nm->setToolTip(point_html(p)+"<br><b>The reference</b>: the fixes are compared with it");
        }
        else nm->setIcon(QIcon());
        QTableWidgetItem *m=cell(C_mode,point_kind(p));
        m->setForeground(look::mode_colour(p.mode));
        m->setFont(bold);
        //(a dropped point's position and height can be typed; its height
        //from the ground in italics, as it's rough. The coordinates are in
        //the datum it's shown in: NZTM2000's (and UTM's) northing and easting there)
        const bool d=p.dropped();
        const MapDatum *md=MapDatum::shared();
        const MapDatum::Display sd=md->shown(p);
        const MapDatum::Placed sp=md->place(p,sd);
        double ge=0,gn=0;
        QString zone;
        const bool grid=sp.in_datum&&MapDatum::grid_xy(sd,sp.lat,sp.lon,ge,gn,&zone);
        const int mdp=point_m_dp(p);
        if(grid)
        {
            //(UTM's with its zone, which its northing and easting mean
            //nothing without: "60S N 5428654.32"; NZTM2000's has none)
            const QString z=zone.isEmpty()?QString():zone+" ";
            cell(C_lat,QString("%1N %2").arg(z).arg(gn,0,'f',(mdp>=3)?3:2),false,right);
            cell(C_lon,QString("%1E %2").arg(z).arg(ge,0,'f',(mdp>=3)?3:2),false,right);
        }
        else
        {
            cell(C_lat,QString::number(sp.lat,'f',point_deg_dp(p)),d,right);
            cell(C_lon,QString::number(sp.lon,'f',point_deg_dp(p)),d,right);
        }
        //(one that couldn't be put in the datum it's shown in (no model, or
        //outside it): its numbers are as it was measured, in orange, the
        //tooltip saying why; the Shown in box says so below. Until 8 Dec the
        //box said "default: NZGD2000" over WGS84's numbers, a metre apart here)
        const bool as_measured=!sp.in_datum;
        const QString why=as_measured?QString("<br><b style='color:#e65100'>As measured</b>: %1 (%2), not in %3")
                                       .arg(p.datum_epoch_text().toHtmlEscaped(),sp.note.toHtmlEscaped(),md->display_name(sd).toHtmlEscaped())
                                     :QString();
        for(const int c:{(int)C_lat,(int)C_lon})
        {
            QTableWidgetItem *x=table->item(r,c);
            x->setForeground(as_measured?QBrush(QColor(230,81,0)):QBrush());
            if(as_measured)x->setToolTip(x->toolTip()+why);
        }
        //(above sea level in the one system shown: NZVD2016 where it can be,
        //else EGM96's, named beside the number when it isn't the column's)
        const heights::Height sl=heights::sea_level(p);
        QString hs=sl.ok()?QString::number(sl.value,'f',mdp):((p.by_hand()&&!std::isfinite(p.h_msl))?QString():QString("-"));
        if(sl.ok()&&(sl.system!=heights::shown_system()))hs+=" "+heights::name(sl.system);
        //(a height typed before 8 December, read as EGM96's: marked, in
        //orange, until it's re-interpreted or kept so)
        if(p.height_assumed()&&!hs.isEmpty())hs+=" *";
        QTableWidgetItem *hm=cell(C_hmsl,hs,p.by_hand(),right);
        hm->setToolTip(point_html(p)+(sl.note.isEmpty()?QString():"<br><b>"+heights::name(sl.system)+"</b>: "+sl.note.toHtmlEscaped()));
        hm->setForeground(p.height_assumed()?QBrush(QColor(230,81,0)):QBrush());
        QFont it=table->font();
        it.setItalic(d&&(p.height_from=="ground"));
        hm->setFont(it);
        {
            QTableWidgetItem *x=cell(C_h,metres(sp.h,mdp),false,right);
            x->setFont(it);
            x->setForeground(as_measured?QBrush(QColor(230,81,0)):QBrush());
            if(as_measured)x->setToolTip(x->toolTip()+why);
        }
        //(the datum it's shown in: the default's, or its own choice)
        QTableWidgetItem *shown_it=cell(C_shown,QString());
        shown_it->setToolTip(md->how(sp,MapDatum::epoch_of(p),sd));
        QComboBox *sc=qobject_cast<QComboBox *>(table->cellWidget(r,C_shown));
        if(!sc)
        {
            sc=new QComboBox(table);
            sc->setFocusPolicy(Qt::StrongFocus);
            table->setCellWidget(r,C_shown,sc);
            connect(sc,QOverload<int>::of(&QComboBox::activated),this,[this,sc](int)
            {
                points->set_show_datum(points->row_of(sc->property("point").toString()),sc->currentData().toString());
            });
        }
        sc->blockSignals(true);
        sc->clear();
        sc->addItem(QString("default: %1").arg(md->default_name()),QString());
        if(md->automatic())sc->setItemData(0,"Automatic (Settings, Map): "+md->automatic_why(),Qt::ToolTipRole);
        //(the framework's views, those that can't show this point greyed)
        for(const MapDatum::Display x:MapDatum::displays())
        {
            sc->addItem(md->choice_name(x),MapDatum::display_key(x));
            QString why;
            if(!MapDatum::available(x,p.lat,p.lon,&why))
            {
                if(QStandardItemModel *sm=qobject_cast<QStandardItemModel*>(sc->model()))sm->item(sc->count()-1)->setEnabled(false);
                sc->setItemData(sc->count()-1,why,Qt::ToolTipRole);
            }
        }
        sc->setCurrentIndex(qMax(0,sc->findData(p.show_datum)));
        sc->setProperty("point",p.id);
        //(not put in it: as measured, its own datum named, a * as From
        //here's; the list's other choices as they are)
        if(as_measured)sc->setItemText(sc->currentIndex(),"as measured: "+p.datum_epoch_text()+" *");
        sc->setProperty("as_measured",as_measured);
        sc->setToolTip(md->how(sp,MapDatum::epoch_of(p),sd));
        sc->view()->setMinimumWidth(sc->view()->sizeHintForColumn(0)+24);
        sc->blockSignals(false);
        cell(C_sigma,p.design()?QString("exact"):(std::isfinite(p.sigma_h)?QString("%1, %2 up").arg(p.sigma_h,0,'f',mdp).arg(metres(p.sigma_v,mdp)):QString("-")),false,right);
        cell(C_n,positions_text(p),false,right);
        cell(C_here,QString(),false,right);
        cell(C_when,p.shown_time());
        //(the datum it was measured in and its date, as kept)
        cell(C_datum,p.datum_epoch_text());
        cell(C_note,p.note,true);
    }
    //(the height column says its system: NZVD2016 with the geoid loaded; as
    //wide as that says)
    table->horizontalHeaderItem(C_hmsl)->setText(QString("Height (%1)").arg(heights::name(heights::shown_system())));
    {
        const int need=table->horizontalHeader()->fontMetrics().horizontalAdvance(table->horizontalHeaderItem(C_hmsl)->text())+24;
        if(table->columnWidth(C_hmsl)<need)table->setColumnWidth(C_hmsl,need);
    }
    if(grow)table->resizeColumnsToContents();
    //(the name's grown: the reference's flag, a longer name)
    else
    {
        QFont bold=table->font();
        bold.setBold(true);
        const QFontMetrics fm(bold);
        //(the icon's size: the view's if it's set, else the style's small icons')
        const int icon=table->iconSize().isValid()?table->iconSize().width():table->style()->pixelMetric(QStyle::PM_SmallIconSize);
        int need=0;
        for(int r=0;r<table->rowCount();r++)if(const QTableWidgetItem *it=table->item(r,C_name))
            need=qMax(need,fm.horizontalAdvance(it->text())+(it->icon().isNull()?0:icon+8)+20);
        if(need>table->columnWidth(C_name))table->setColumnWidth(C_name,need);
    }
    //(the Shown in column as wide as the widest choice shown in it: the lists
    //in it aren't its cells' text, which the columns are sized by)
    {
        int need=0;
        for(int r=0;r<table->rowCount();r++)if(const QComboBox *c=qobject_cast<const QComboBox *>(table->cellWidget(r,C_shown)))
        {
            QStyleOptionComboBox o;
            o.initFrom(c);
            const QSize text(c->fontMetrics().horizontalAdvance(c->currentText()),c->fontMetrics().height());
            need=qMax(need,c->style()->sizeFromContents(QStyle::CT_ComboBox,&o,text,c).width()+8);
        }
        if(need>table->columnWidth(C_shown))table->setColumnWidth(C_shown,need);
    }
    //(the chosen ones stay chosen; a new point is chosen and shown)
    table->clearSelection();
    if(grow&&!v.isEmpty())
    {
        table->selectRow(v.size()-1);
        table->scrollToBottom();
    }
    else
    {
        //(several chosen: each added to the selection, not in place of it)
        QItemSelection s;
        for(int r=0;r<v.size();r++)if(sel.contains(v[r].id))s.select(table->model()->index(r,0),table->model()->index(r,C_count-1));
        table->selectionModel()->select(s,QItemSelectionModel::Select);
    }
    head->setText(points->not_opened()?QString("<b>The points' file couldn't be opened</b> (its permissions?): %1 is left as it is, and nothing's saved to it this run.").arg(points->file().toHtmlEscaped()):
                  v.isEmpty()?QString("<b>No points yet.</b> Take the antenna to a place and Mark point (on the toolbar, or Ctrl+M): it's kept here, and on the map."):
                              QString("<b>%1 point%2</b>, kept in %3. %4").arg(v.size()).arg((v.size()==1)?"":"s").arg(points->file().toHtmlEscaped(),heights::about().toHtmlEscaped())+
                              assumed_note(v));
    const bool any=!selected_rows().isEmpty();
    show_b->setEnabled(any);
    refresh_ref_b();
    go_b->setEnabled(selected_rows().size()==1);
    delete_b->setEnabled(any);
    export_b->setEnabled(!v.isEmpty());
    filling=false;
    track_picks();
    refresh_from_here();
    refresh_between();
}

void PointsTab::track_picks()
{
    //(those no longer chosen out, those newly chosen on the end, in the
    //table's order if several came at once: a Shift and click's range)
    if(filling)return;
    const QVector<SurveyPoint> &v=points->list();
    QStringList now;
    for(int r:selected_rows())if(r<v.size())now.push_back(v[r].id);
    QStringList kept;
    for(const QString &id:picked)if(now.contains(id))kept.push_back(id);
    for(const QString &id:now)if(!kept.contains(id))kept.push_back(id);
    picked=kept;
}

void PointsTab::refresh_between()
{
    //(in the order they were chosen)
    QList<int> r;
    for(const QString &id:picked)if(points->row_of(id)>=0)r.push_back(points->row_of(id));
    const QVector<SurveyPoint> &v=points->list();
    if(r.size()<2)
    {
        look::set_text(between,"<small>Choose two or more points (Ctrl and click them one by one) for the distance between them.</small>");
        return;
    }
    //(each in the map's datum, from its own and its date: so in one. Up
    //above the ellipsoid there, as heights above sea level can be different
    //geoids' (the receiver's EGM96, a PPP point's NZVD2016); else above sea
    //level. One that couldn't be put in it beside one that was: said)
    const MapDatum *md=MapDatum::shared();
    QVector<MapDatum::Placed> pl;
    for(int i:r)pl.push_back(md->place(v[i]));
    bool all_fixed=true;
    QString why;
    for(int k=0;k<r.size();k++)
    {
        all_fixed&=(point_m_dp(v[r[k]])>=3);
        for(int j=0;(j<k)&&why.isEmpty();j++)why=MapDatum::apart_why(pl[j],pl[k]);
    }
    auto up_of=[&](int ka,int kb)
    {
        const double e=pl[kb].h-pl[ka].h;
        if(std::isfinite(e))return e;
        const double ua=pl[ka].moved?pl[ka].du:0.0,ub=pl[kb].moved?pl[kb].du:0.0;
        return (v[r[kb]].h_msl+ub)-(v[r[ka]].h_msl+ua);
    };
    const int dp=all_fixed?3:2;
    auto len=[](double m,int d){return (m>=1000)?QString("%1 km").arg(m/1000,0,'f',qMax(3,d)):QString("%1 m").arg(m,0,'f',d);};
    double total=0,slope=0,rise=0;
    bool heights=true;
    QStringList names;
    for(int k=0;k<r.size();k++)
    {
        names<<v[r[k]].name.toHtmlEscaped();
        if(k==0)continue;
        double s,az;
        distance_to(pl[k-1].lat,pl[k-1].lon,pl[k].lat,pl[k].lon,s,az);
        total+=s;
        const double dh=up_of(k-1,k);
        if(std::isfinite(dh))
        {
            slope+=std::hypot(s,dh);
            rise+=dh;
        }
        else heights=false;
    }
    double s,az;
    distance_to(pl.front().lat,pl.front().lon,pl.back().lat,pl.back().lon,s,az);
    QString t="<b>"+names.join(" &rarr; ")+"</b>: ";
    if(r.size()==2)t+=QString("<b>%1</b> towards %2&deg; (%3)").arg(len(s,dp)).arg(az,0,'f',0).arg(compass_point(az));
    else t+=QString("<b>%1</b> in all, in the order they were chosen; from the first to the last %2 towards %3&deg; (%4)").arg(len(total,dp),len(s,dp)).arg(az,0,'f',0).arg(compass_point(az));
    //(split east and north too, the user 9 Dec: "add the east/north/up split")
    auto sgn=[dp](double m){return QString("%1%2 m").arg((m<0)?"-":"+").arg(std::fabs(m),0,'f',dp);};
    const double azr=az*M_PI/180;
    t+=QString(": east %1, north %2").arg(sgn(s*std::sin(azr)),sgn(s*std::cos(azr)));
    if(heights)t+=QString("; up %1, %2 along the slope").arg(sgn(rise),len(slope,dp));
    //(in which datum; or, one couldn't be put in it, why)
    if(why.isEmpty())t+=QString(" <small>(in %1, each from its own datum)</small>").arg(md->display_name(md->comparison()));
    else t+=QString(" <span style='color:#c62828'>(not all in %1: %2; about a metre out)</span>").arg(md->display_name(md->comparison()),why.toHtmlEscaped());
    look::set_text(between,t);
}

void PointsTab::refresh_from_here()
{
    const Position now=points->now();
    const QVector<SurveyPoint> &v=points->list();
    //(both in the map's datum, each from its own and its date: the antenna
    //now (its fix WGS84 now, RTK's its base's) and each point)
    const MapDatum *md=MapDatum::shared();
    const MapDatum::Placed here=now.ok?md->place(now):MapDatum::Placed();
    filling=true;
    for(int r=0;(r<v.size())&&(r<table->rowCount());r++)
    {
        QTableWidgetItem *it=table->item(r,C_here);
        if(!it)continue;
        QString t="-",tip;
        if(now.ok)
        {
            const MapDatum::Placed p=md->place(v[r]);
            double d,b;
            distance_to(here.lat,here.lon,p.lat,p.lon,d,b);
            //(one of them not put in the map's datum (no model, its datum not
            //known): about a metre out between LINZ's NZGD2000 and WGS84;
            //not for one dropped on the map, which is no better than that)
            const QString why=MapDatum::apart_why(here,p);
            t=((d<10)?QString::number(d,'f',(now.mode==4)&&(point_m_dp(v[r])>=3)?3:2)+" m":((d<10000)?QString::number(d,'f',1)+" m":QString::number(d/1000,'f',2)+" km"));
            if(d>=0.05)t+=" "+compass_point(b);
            if(!why.isEmpty())t+=" *";
            tip=why.isEmpty()?QString("from where the antenna is now, both in %1").arg(md->display_name(md->comparison()))
                             :QString("* not both in %1 (%2): about a metre out").arg(md->display_name(md->comparison()),why);
        }
        if(it->text()!=t)it->setText(t);
        if(!tip.isEmpty()&&(it->toolTip()!=tip))it->setToolTip(tip);
    }
    filling=false;
    //(wider when it needs to be: it was sized before there was a position)
    int need=0;
    for(int r=0;r<table->rowCount();r++)if(QTableWidgetItem *it=table->item(r,C_here))need=qMax(need,table->fontMetrics().horizontalAdvance(it->text())+16);
    if(need>table->columnWidth(C_here))table->setColumnWidth(C_here,need);
}

void PointsTab::update_from(const Snapshot &)
{
    refresh_from_here();
}

QMenu *PointsTab::row_menu(int r)
{
    QMenu *m=new QMenu(this);
    if((r<0)||(r>=points->list().size()))return m;
    const SurveyPoint p=points->list().at(r);
    const QString id=p.id;
    m->addSection(p.name+" ("+point_kind(p)+")");
    m->addAction(look::icon("go-jump"),"Show on the map",this,[this,id]{emit show_on_map(points->row_of(id));});
    m->addAction(look::icon("go-next"),"Go to it (the Navigate tab)",this,[this,id]{emit go_to(points->row_of(id));});
    if(id==points->reference_id())m->addAction(look::icon("flag-red"),"Don't compare with it",this,[this]{points->set_reference(QString());});
    else m->addAction(look::icon("flag-red"),"Compare with this (where the antenna is known to be)",this,[this,id]{points->set_reference(id);});
    m->addSeparator();
    //(a height typed before 8 December: re-interpreted in one click)
    add_height_actions(m,points,r);
    //(one put there by hand: typed again, its height in a system said; one
    //measured: the antenna's height above the mark it was on)
    if(p.by_hand())m->addAction(look::icon("flag-blue"),"Type its position and height...",this,[this,id]
    {
        TypePointDialog d(points,points->row_of(id),this);
        d.exec();
    });
    else m->addAction(QString("Antenna height above the mark (%1 m)...").arg(p.antenna_height,0,'f',3),this,[this,id]
    {
        const int row=points->row_of(id);
        if(row<0)return;
        const SurveyPoint q=points->list().at(row);
        bool ok=false;
        const double a=QInputDialog::getDouble(this,q.name+": antenna height",
                                               "The antenna's reference point (ARP) above the mark it was on, m.\nIts heights are the antenna's less this:",
                                               q.antenna_height,0,SurveySettings::antenna_max,3,&ok);
        if(ok)points->set_antenna_height(points->row_of(id),a);
    });
    add_datum_actions(m,points,r,this);
    m->addSeparator();
    m->addAction(look::icon("edit-delete"),"Delete...",this,[this,id,p]
    {
        if(QMessageBox::question(this,"Delete a point",QString("Delete %1?\n\nIt can be undone (Edit, Undo: Ctrl+Z), and the points file's earlier versions are kept (Backups...).").arg(p.name))==QMessageBox::Yes)
            points->remove({points->row_of(id)});
    });
    return m;
}

void PointsTab::show_menu_for(const QString &name)
{
    for(int r=0;r<points->list().size();r++)if(points->list().at(r).name==name)
    {
        table->selectRow(r);
        const QRect rc=table->visualRect(table->model()->index(r,C_name));
        QMenu *m=row_menu(r);
        m->setAttribute(Qt::WA_DeleteOnClose);
        m->popup(table->viewport()->mapToGlobal(rc.center()));
        //(its Show in beside it, as the mouse over it would)
        for(QAction *a:m->actions())if(a->menu()&&(a->text()=="Show in"))
        {
            m->setActiveAction(a);
            //(made the active one, the menu opens it as the mouse would; else
            //opened beside it)
            if(!a->menu()->isVisible())a->menu()->popup(m->mapToGlobal(m->actionGeometry(a).topRight()));
        }
        return;
    }
}

void PointsTab::delete_points()
{
    const QList<int> r=selected_rows();
    if(r.isEmpty())return;
    QStringList names;
    for(int i:r)names<<points->list().at(i).name;
    if(QMessageBox::question(this,"Delete points",QString("Delete %1?\n\nIt can be undone (Edit, Undo: Ctrl+Z), and the points file's earlier versions are kept (Backups...).").arg(names.join(", ")))!=QMessageBox::Yes)return;
    points->remove(r);
}

void PointsTab::export_points()
{
    if(points->list().isEmpty())return;
    //(the ones chosen, if any are: the dialog offers all of them too)
    ExportDialog d(points,selected_rows(),this);
    d.exec();
}

void PointsTab::backups_dialog()
{
    QDialog d(this);
    d.setWindowTitle("The survey points' earlier versions");
    QVBoxLayout *l=new QVBoxLayout(&d);
    QLabel *t=new QLabel(QString("Before each change the points file is kept as it was, in %1 (the newest %2: Settings, Survey). "
                                 "Putting one back can be undone too.").arg(QDir::toNativeSeparators(points->backup_dir())).arg(SurveySettings::load().backups),&d);
    t->setWordWrap(true);
    l->addWidget(t);
    QListWidget *list=new QListWidget(&d);
    for(const QString &f:points->backups())
    {
        int np=0,nr=0;
        const bool ok=SurveyPoints::count_in(f,np,nr);
        //(its time, from its name: points-YYYYMMDD-HHMMSS-zzz.json, UTC)
        const QString base=QFileInfo(f).completeBaseName();
        //(its date and time apart, as UTC: not through local time, where one
        //in the hour daylight saving skips was moved or lost)
        const QDate wd=QDate::fromString(base.mid(7,8),"yyyyMMdd");
        const QTime wt=QTime::fromString(base.mid(16,6),"HHmmss");
        const QDateTime when=(wd.isValid()&&wt.isValid()&&(base.mid(15,1)=="-"))?QDateTime(wd,wt,QTimeZone::utc()):QDateTime();
        QListWidgetItem *it=new QListWidgetItem(QString("%1: %2").arg(when.isValid()?TimeShown::date_time(when):base,
                                                                      ok?QString("%1 point%2, %3 route%4").arg(np).arg((np==1)?"":"s").arg(nr).arg((nr==1)?"":"s")
                                                                        :QString("not readable")),list);
        it->setData(Qt::UserRole,f);
    }
    if(list->count()==0)list->addItem("(none yet: one is kept before the next change)");
    l->addWidget(list,1);
    QDialogButtonBox *bb=new QDialogButtonBox(QDialogButtonBox::Close,&d);
    QPushButton *put=bb->addButton("Put this one back",QDialogButtonBox::ActionRole);
    put->setEnabled(false);
    connect(list,&QListWidget::currentRowChanged,&d,[list,put]{put->setEnabled(list->currentItem()&&!list->currentItem()->data(Qt::UserRole).toString().isEmpty());});
    connect(bb,&QDialogButtonBox::rejected,&d,&QDialog::reject);
    connect(put,&QPushButton::clicked,&d,[this,&d,list]
    {
        if(!list->currentItem())return;
        const QString f=list->currentItem()->data(Qt::UserRole).toString();
        if(QMessageBox::question(&d,"Put back the points","Put this version back in place of the points and routes there are now?\n\n"
                                 "What's there now is kept as a version too, and Undo takes it back.")!=QMessageBox::Yes)return;
        QString err;
        if(!points->restore(f,err))QMessageBox::warning(&d,"Put back the points",err);
        else d.accept();
    });
    l->addWidget(bb);
    d.resize(560,420);
    d.exec();
}

//------------------------------------------------------------- markstate

namespace markstate {

QString word(const Position &p,const RtkInfo &r)
{
    if(!p.ok||(p.mode!=4))return QString();
    const QString w=r.hold_word();
    if(w.isEmpty())return QString();
    QString t=w.toUpper();
    if((w=="held")&&r.says_held)t+=QString(" %1 DDs").arg(r.held_dd);
    if((w=="held")&&r.known_unchecked)t+=QString::fromUtf8(" · UNCHECKED");
    if(std::isfinite(r.carried_s()))t+=QString::fromUtf8(" · CARRIED");
    return t;
}

bool good(const Position &p,const RtkInfo &r)
{
    return p.ok&&(p.mode==4)&&(r.hold_word()=="held")&&!r.known_unchecked&&!std::isfinite(r.carried_s());
}

QString advice(const Position &p,const RtkInfo &r)
{
    if(!p.ok)return QString();
    if(p.mode==5)return "RTK float: a point now would be float's, tenths of a metre out. Wait for FIXED, and HELD, to mark it to about 10 to 20 mm.";
    if(p.mode==2)return "RTK code only: a point now would be a metre or so out. Wait for FIXED, and HELD.";
    if(p.mode==4)
    {
        const double c=r.carried_s();
        if(std::isfinite(c))return QString("Carried on: no epoch solved for %1 s. Wait for a fresh fix before marking.").arg(c,0,'f',0);
        const QString w=r.hold_word();
        if(w=="re-checking")return "Re-checking: a held fix failed its check and was dropped. Wait until it's held again before marking.";
        if(w=="not held")return "Fixed, not held yet: a fix that isn't held can still be found wrong and dropped. "
                                "Wait for HELD if you can (the RTK tab says why it isn't).";
        if((w=="held")&&r.known_unchecked)return "Held at the known place, not yet checked by a fix of its own: it was put there, not found. "
                                                 "A point now repeats the known place.";
        if(w.isEmpty())return "This receiver doesn't say whether its fix is held (a receiver from before 2 December): "
                              "check the RTK tab before marking.";
        return QString();
    }
    //(the receiver's own fix while RTK's asked for: RTK has no position)
    if(((p.mode==1)||(p.mode==3))&&r.have)return "No RTK position: a point now would be the receiver's own fix, a metre or two out. "
                                                   "Wait for RTK FIXED, and HELD.";
    return QString();
}

}

//------------------------------------------------------------- MarkDialog

MarkDialog::MarkDialog(SurveyPoints *p,QWidget *parent):QDialog(parent),points(p)
{
    setWindowTitle("Mark point");
    setWindowIcon(look::icon("flag-green"));
    setAttribute(Qt::WA_DeleteOnClose);
    QVBoxLayout *l=new QVBoxLayout(this);
    now_label=new QLabel(this);
    now_label->setTextFormat(Qt::RichText);
    now_label->setObjectName("mark now");
    l->addWidget(now_label);
    //(what to wait for before marking, in orange; hidden when nothing)
    advice_label=new QLabel(this);
    advice_label->setObjectName("mark advice");
    advice_label->setWordWrap(true);
    advice_label->setStyleSheet("color:#e65100");
    advice_label->hide();
    l->addWidget(advice_label);
    QFormLayout *f=new QFormLayout();
    name=new QLineEdit(points->next_name(),this);
    name->selectAll();
    note=new QLineEdit(this);
    note->setPlaceholderText("what it is (optional)");
    seconds=new QSpinBox(this);
    seconds->setRange(0,3600);
    seconds->setSuffix(" s");
    seconds->setValue(QSettings().value("points/average_s",10).toInt());
    seconds->setToolTip("Average the positions over this long; 0 takes the latest. Hold the antenna still: a few seconds "
        "with RTK fixed, minutes without RTK.");
    antenna=new QDoubleSpinBox(this);
    antenna->setRange(0,SurveySettings::antenna_max);
    antenna->setDecimals(3);
    antenna->setSingleStep(0.1);
    antenna->setSuffix(" m");
    antenna->setValue(SurveySettings::load().antenna_height);
    antenna->setToolTip("The height of the antenna's reference point (the bottom of its mount) above the mark: the pole's "
        "length. 0: the antenna itself.");
    f->addRow("Name:",name);
    f->addRow("Note:",note);
    f->addRow("Average over:",seconds);
    f->addRow("Antenna height above the mark:",antenna);
    l->addLayout(f);
    status=new QLabel(this);
    status->setWordWrap(true);
    l->addWidget(status);
    bar=new look::SteadyBar(this);
    bar->setRange(0,1000);
    bar->setTextVisible(false);
    l->addWidget(bar);
    QHBoxLayout *bl=new QHBoxLayout();
    mark_b=new QPushButton(look::icon("flag-green"),"Mark",this);
    mark_b->setDefault(true);
    finish_b=new QPushButton("Finish now",this);
    finish_b->setToolTip("keep the positions so far");
    cancel_b=new QPushButton("Cancel",this);
    bl->addStretch();
    bl->addWidget(mark_b);
    bl->addWidget(finish_b);
    bl->addWidget(cancel_b);
    l->addLayout(bl);
    connect(mark_b,&QPushButton::clicked,this,[this]
    {
        QSettings().setValue("points/average_s",seconds->value());
        points->start_mark(name->text(),note->text(),seconds->value(),antenna->value());
        refresh();
    });
    connect(finish_b,&QPushButton::clicked,points,&SurveyPoints::finish_now);
    connect(cancel_b,&QPushButton::clicked,this,&QDialog::reject);
    connect(this,&QDialog::rejected,points,&SurveyPoints::cancel_mark);
    connect(points,&SurveyPoints::marking_changed,this,&MarkDialog::refresh);
    connect(points,&SurveyPoints::marked,this,&QDialog::accept);
    //(where it is now, as it changes)
    QTimer *t=new QTimer(this);
    connect(t,&QTimer::timeout,this,&MarkDialog::refresh);
    t->start(1000);
    refresh();
}

void MarkDialog::refresh()
{
    const Position p=points->now();
    const RtkInfo r=points->rtk_now();
    QString n="<b>Now:</b> ";
    if(!p.ok)n+="<i>no position</i>";
    else
    {
        n+=QString("<span style='color:%1;font-size:large'>&#9679;</span> %2").arg(look::mode_colour(p.mode).name(),"<b>"+Position::kind(p.mode)+"</b>");
        //(RTK fixed: held or not, as the RTK tab says it)
        const QString w=markstate::word(p,r);
        if(!w.isEmpty())n+=QString(" &middot; <b style='color:%1'>%2</b>").arg(markstate::good(p,r)?"#2e7d32":"#e65100",w.toHtmlEscaped());
        if(std::isfinite(p.sigma_h))n+=QString(", &plusmn;%1 m").arg(p.sigma_h,0,'f',(p.mode==4)?3:2);
        if(!p.base.isEmpty())n+=" (base "+p.base.toHtmlEscaped()+")";
    }
    look::set_text(now_label,n);
    //(what to wait for: before marking, and while it marks)
    const QString a=markstate::advice(p,r);
    look::set_text(advice_label,a);
    advice_label->setVisible(!a.isEmpty());
    const bool on=points->marking();
    name->setEnabled(!on);
    note->setEnabled(!on);
    seconds->setEnabled(!on);
    antenna->setEnabled(!on);
    mark_b->setVisible(!on);
    finish_b->setVisible(on);
    status->setVisible(on);
    bar->setVisible(on);
    if(on)
    {
        status->setText(points->progress());
        bar->setValue((int)std::lround(1000*points->progress_fraction()));
    }
}
