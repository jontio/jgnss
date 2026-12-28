#include "marks.h"
#include "look.h"
#include "mapdatum.h"
#include "points.h"
#include "pppjob.h"
#include "timeshown.h"

#include <QtMath>

#include "../../src/gnss/sources.h"

#include <QCoreApplication>
#include <QDialogButtonBox>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QLineEdit>
#include <QLocale>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QPushButton>
#include <QRegularExpression>
#include <QSaveFile>
#include <QSet>
#include <QSettings>
#include <QUrl>
#include <QUuid>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

//------------------------------------------------------------ GeodeticMark

int GeodeticMark::order_rank() const
{
    bool ok=false;
    const int r=order.trimmed().toInt(&ok);
    return (ok&&(r>=0))?r:99;
}

//(LINZ's conditions: the LDS layer's names, or the geodetic database's
//codes, as LINZ's own geodetic database page names them)
static QString condition_of_code(const QString &c)
{
    static const QHash<QString,QString> names={
        {"CONV","Not Specified"},{"DEST","Destroyed"},{"DMGD","Damaged"},{"DNGR","Unstable"},{"EMPL","Not Specified"},
        {"MKFD","Not Specified"},{"MOVE","Disturbed"},{"NACC","Not Accessible"},{"NFND","Not Found"},{"NSPE","Not Specified"},
        {"RELB","Reliably Placed"},{"REMV","Removed"},{"SUBM","Submerged"},{"TEMP","Temporary"},{"THRT","Threatened"},
        {"UNST","Unstable"}};
    return names.value(c.trimmed().toUpper(),c.trimmed());
}

static QString type_of_code(const QString &c)
{
    static const QHash<QString,QString> names={
        {"BP","Plaque"},{"DCDB","Unknown"},{"DISK","Disk"},{"IS","Spike"},{"IT","Tube"},{"LP","Lead Plug"},{"NAIL","Nail"},
        {"OTHR","Other"},{"PEG","Peg"},{"PIN","Pin"},{"POST","Post"},{"UNKN","Unknown"},{"UNMK","Not Monumented"}};
    return names.value(c.trimmed().toUpper(),c.trimmed());
}

static QString beacon_of_code(const QString &c)
{
    static const QHash<QString,QString> names={{"NB","Not Beaconed"},{"PL","Pillar"},{"UNKN","Unknown"}};
    return names.value(c.trimmed().toUpper(),c.trimmed());
}

GeodeticMark::Health GeodeticMark::health() const
{
    const QString c=condition.trimmed().toLower();
    if(c.isEmpty()||c.contains("not specified")||(c=="unknown"))return Unrecorded;
    for(const char *w:{"destroy","damage","not found","disturb","remov","submerg","unstable"})if(c.contains(w))return Bad;
    for(const char *w:{"threat","not accessible","temporary"})if(c.contains(w))return Warn;
    return Good;
}

QString GeodeticMark::condition_note() const
{
    switch(health())
    {
    case Bad:return condition.trimmed().toLower()+": it may not be there, or may have moved";
    case Warn:return condition.trimmed().toLower();
    default:return QString();
    }
}

bool GeodeticMark::beaconed() const
{
    const QString b=beacon.trimmed().toLower();
    return !b.isEmpty()&&(b!="not beaconed")&&(b!="unknown");
}

namespace marks {

//------------------------------------------------------------------- CSV

//(one row's fields: where each is in the data, and whether it was quoted)
struct Span
{
    int a=0,b=0;
    bool quoted=false;
};

//(the next row from at: its fields; false at the end)
static bool csv_row(const QByteArray &d,int &at,QVector<Span> &f)
{
    f.clear();
    const int n=d.size();
    if(at>=n)return false;
    const char *p=d.constData();
    for(;;)
    {
        Span s;
        if((at<n)&&(p[at]=='"'))
        {
            s.quoted=true;
            s.a=++at;
            while(at<n)
            {
                if(p[at]=='"')
                {
                    if((at+1<n)&&(p[at+1]=='"'))
                    {
                        at+=2;
                        continue;
                    }
                    break;
                }
                at++;
            }
            s.b=at;
            if(at<n)at++;   //(the closing quote)
            //(anything up to the comma or the line's end after it: left)
            while((at<n)&&(p[at]!=',')&&(p[at]!='\n')&&(p[at]!='\r'))at++;
        }
        else
        {
            s.a=at;
            while((at<n)&&(p[at]!=',')&&(p[at]!='\n')&&(p[at]!='\r'))at++;
            s.b=at;
        }
        f.push_back(s);
        if((at<n)&&(p[at]==','))
        {
            at++;
            continue;
        }
        //(the line's end: CR LF, LF or CR)
        if((at<n)&&(p[at]=='\r'))at++;
        if((at<n)&&(p[at]=='\n'))at++;
        return true;
    }
}

static QString field(const QByteArray &d,const Span &s)
{
    if(s.b<=s.a)return QString();
    QString t=QString::fromUtf8(d.constData()+s.a,s.b-s.a);
    if(s.quoted)t.replace("\"\"","\"");
    return t;
}

static double number(const QByteArray &d,const Span &s)
{
    if(s.b<=s.a)return qQNaN();
    bool ok=false;
    const double v=QByteArray::fromRawData(d.constData()+s.a,s.b-s.a).trimmed().toDouble(&ok);
    return ok?v:qQNaN();
}

//(the header's columns by name, lower case, with any byte-order mark gone)
static QHash<QString,int> header(const QByteArray &d,int &at)
{
    QHash<QString,int> h;
    at=d.startsWith("\xEF\xBB\xBF")?3:0;
    QVector<Span> f;
    if(!csv_row(d,at,f))return h;
    for(int i=0;i<f.size();i++)h.insert(field(d,f[i]).trimmed().toLower(),i);
    return h;
}

//(what came back instead of a CSV: a WFS error's XML, a web page; its
//first words, for the message)
static QString not_csv(const QByteArray &d)
{
    QString t=QString::fromUtf8(d.left(400)).simplified();
    t.remove(QRegularExpression("<[^>]*>"));
    t=t.simplified();
    if(t.size()>160)t=t.left(160)+"...";
    return t.isEmpty()?QString("nothing"):"\""+t+"\"";
}

//(a WKT point's numbers, latitude and longitude told apart by New
//Zealand's: latitudes are south, longitudes past 90)
static bool wkt_point(const QString &w,double &lat,double &lon)
{
    static const QRegularExpression re("POINT\\s*Z?\\s*\\(\\s*([-+0-9.eE]+)\\s+([-+0-9.eE]+)");
    const QRegularExpressionMatch m=re.match(w.toUpper());
    if(!m.hasMatch())return false;
    const double a=m.captured(1).toDouble(),b=m.captured(2).toDouble();
    if((std::fabs(a)<=90)&&(std::fabs(b)>90)){lat=a;lon=b;}
    else{lon=a;lat=b;}
    return std::isfinite(lat)&&std::isfinite(lon);
}

static double east_lon(double lon)
{
    //(the Chathams and the like as LINZ's layers have them, east of 180:
    //the map's longitudes are -180 to 180)
    return (lon>180)?lon-360:lon;
}

bool parse_csv(const QByteArray &data,QVector<GeodeticMark> &out,QString &error,int *skipped)
{
    out.clear();
    error.clear();
    if(skipped)*skipped=0;
    int at=0;
    const QHash<QString,int> h=header(data,at);
    if(!h.contains("geodetic_code"))
    {
        error="not LINZ's geodetic marks (no geodetic_code column): "+not_csv(data);
        return false;
    }
    auto col=[&](const char *name){return h.value(name,-1);};
    const int c_code=col("geodetic_code"),c_name=col("current_mark_name"),c_desc=col("description");
    const int c_type=col("mark_type"),c_beacon=col("beacon_type"),c_cond=col("mark_condition"),c_order=col("order");
    const int c_land=col("land_district"),c_lat=col("latitude"),c_lon=col("longitude"),c_h=col("ellipsoidal_height");
    int c_wkt=-1;
    for(const char *g:{"wkt","shape","geometry","the_geom"})if(c_wkt<0)c_wkt=col(g);
    if(((c_lat<0)||(c_lon<0))&&(c_wkt<0))
    {
        error="LINZ's geodetic marks without their positions (no latitude and longitude columns)";
        return false;
    }
    QVector<Span> f;
    out.reserve(data.size()/140);
    int bad=0;
    while(csv_row(data,at,f))
    {
        if((f.size()==1)&&(f[0].b<=f[0].a))continue;   //(an empty line)
        auto get=[&](int c){return ((c>=0)&&(c<f.size()))?field(data,f[c]):QString();};
        auto num=[&](int c){return ((c>=0)&&(c<f.size()))?number(data,f[c]):qQNaN();};
        GeodeticMark m;
        m.code=get(c_code).trimmed().toUpper();
        m.lat=num(c_lat);
        m.lon=num(c_lon);
        if((!std::isfinite(m.lat)||!std::isfinite(m.lon))&&(c_wkt>=0))wkt_point(get(c_wkt),m.lat,m.lon);
        if(m.code.isEmpty()||!std::isfinite(m.lat)||!std::isfinite(m.lon)||(std::fabs(m.lat)>90))
        {
            bad++;
            continue;
        }
        m.lon=east_lon(m.lon);
        m.name=get(c_name).trimmed();
        m.description=get(c_desc).trimmed();
        m.type=get(c_type).trimmed();
        m.beacon=get(c_beacon).trimmed();
        m.condition=get(c_cond).trimmed();
        m.order=get(c_order).trimmed();
        m.land_district=get(c_land).trimmed();
        m.h=num(c_h);
        out.push_back(m);
    }
    if(skipped)*skipped=bad;
    if(out.isEmpty())
    {
        error="LINZ's geodetic marks file has no marks in it";
        return false;
    }
    return true;
}

bool parse_vertical_csv(const QByteArray &data,QHash<QString,Height> &out,QString &error,int *rows)
{
    out.clear();
    error.clear();
    if(rows)*rows=0;
    int at=0;
    const QHash<QString,int> h=header(data,at);
    const int c_code=h.value("geodetic_code",-1),c_h=h.value("normal_orthometric_height",-1);
    const int c_sys=h.value("coordinate_system",-1),c_order=h.value("order",-1);
    if((c_code<0)||(c_h<0))
    {
        error="not LINZ's geodetic vertical marks (no geodetic_code and normal_orthometric_height columns): "+not_csv(data);
        return false;
    }
    QVector<Span> f;
    int n=0;
    while(csv_row(data,at,f))
    {
        if((f.size()==1)&&(f[0].b<=f[0].a))continue;
        n++;
        if((c_code>=f.size())||(c_h>=f.size()))continue;
        //(NZVD2016's alone: "New Zealand Vertical Datum 2016"; the local
        //datums' (Wellington 1953, Moturiki 1953, ...) are other heights)
        if(c_sys>=0)
        {
            const QString sys=(c_sys<f.size())?field(data,f[c_sys]).toUpper():QString();
            if(!(sys.contains("NZVD2016")||(sys.contains("VERTICAL DATUM")&&sys.contains("2016"))))continue;
        }
        const QString code=field(data,f[c_code]).trimmed().toUpper();
        const double v=number(data,f[c_h]);
        if(code.isEmpty()||!std::isfinite(v))continue;
        Height x;
        x.h=v;
        x.order=(c_order>=0)&&(c_order<f.size())?field(data,f[c_order]).trimmed():QString();
        out.insert(code,x);
    }
    if(rows)*rows=n;
    return true;
}

int join_heights(QVector<GeodeticMark> &m,const QHash<QString,Height> &h)
{
    int n=0;
    for(GeodeticMark &x:m)
    {
        const auto it=h.constFind(x.code);
        if(it==h.constEnd())continue;
        x.nzvd2016=it->h;
        x.nzvd_order=it->order;
        n++;
    }
    return n;
}

//----------------------------------------------------------- the database

static double jnum(const QJsonValue &v)
{
    if(v.isDouble())return v.toDouble();
    if(v.isString())
    {
        bool ok=false;
        const double x=v.toString().toDouble(&ok);
        return ok?x:qQNaN();
    }
    return qQNaN();
}

static QString jtext(const QJsonValue &v)
{
    if(v.isString())return v.toString().trimmed();
    if(v.isDouble())return QString::number(v.toDouble(),'g',12);
    return QString();
}

bool parse_record(const QByteArray &json,GeodeticMark &m,QString &error)
{
    m=GeodeticMark();
    error.clear();
    QJsonParseError pe;
    const QJsonDocument d=QJsonDocument::fromJson(json,&pe);
    if(!d.isObject())
    {
        error="LINZ's geodetic database didn't send a mark's record: "+not_csv(json);
        return false;
    }
    const QJsonObject o=d.object();
    m.code=jtext(o.value("geodetic_code")).toUpper();
    m.name=jtext(o.value("name"));
    const QJsonObject md=o.value("mark_data").toObject();
    m.description=jtext(md.value("description"));
    m.type=type_of_code(jtext(md.value("mark_type")));
    m.beacon=beacon_of_code(jtext(md.value("beacon_type")));
    m.land_district=jtext(md.value("land_district"));
    //(the authorised NZGD2000 coordinate)
    const QJsonObject c=o.value("coordinate").toObject();
    if(!c.isEmpty()&&(jtext(c.value("coordsys")).toUpper()!="NZGD2000"))
    {
        error=QString("the record's coordinate is %1's, not NZGD2000's").arg(jtext(c.value("coordsys")));
        return false;
    }
    m.lat=jnum(c.value("latitude"));
    m.lon=east_lon(jnum(c.value("longitude")));
    m.h=jnum(c.value("height"));
    m.order=jtext(c.value("crd_order"));
    m.auth_date=jtext(c.value("auth_date"));
    m.calc_ref=jtext(c.value("calc_ref"));
    //(its NZVD2016 height: the authorised one)
    for(const QJsonValue &v:o.value("vdatum").toArray())
    {
        const QJsonObject vd=v.toObject();
        if(jtext(vd.value("coordsys")).toUpper()!="NZVD2016")continue;
        for(const QJsonValue &hv:vd.value("height").toArray())
        {
            const QJsonObject x=hv.toObject();
            if(jtext(x.value("status")).toUpper()!="AUTH")continue;
            m.nzvd2016=jnum(x.value("height"));
            m.nzvd_order=jtext(x.value("hgt_order"));
        }
    }
    //(its condition now: the mark's current state)
    const QJsonArray states=o.value("mark_state").toObject().value("MARK").toArray();
    for(const QJsonValue &v:states)
    {
        const QJsonObject s=v.toObject();
        if(jtext(s.value("status")).toUpper()=="CURR")
        {
            m.condition=condition_of_code(jtext(s.value("condition")));
            break;
        }
    }
    if(m.code.isEmpty()||!std::isfinite(m.lat)||!std::isfinite(m.lon))
    {
        error="the record has no code or NZGD2000 position";
        return false;
    }
    return true;
}

bool parse_layer_info(const QByteArray &json,QString &published,int &count)
{
    published.clear();
    count=-1;
    const QJsonDocument d=QJsonDocument::fromJson(json);
    if(!d.isObject())return false;
    const QJsonObject o=d.object();
    const QJsonObject data=o.value("data").toObject();
    if(data.contains("feature_count"))count=data.value("feature_count").toInt(-1);
    //(the data's own date: its version's, else the layer's)
    published=o.value("version").toObject().value("data_published_at").toString();
    if(published.isEmpty())published=o.value("published_at").toString();
    return !published.isEmpty()||(count>=0);
}

//----------------------------------------------------------------- helpers

bool wfs(const QString &tmpl)
{
    return tmpl.contains("://")&&tmpl.contains("request=GetFeature",Qt::CaseInsensitive)&&
           !tmpl.contains("count=",Qt::CaseInsensitive)&&!tmpl.contains("maxfeatures=",Qt::CaseInsensitive);
}

QString normal_code(const QString &typed)
{
    const QString t=typed.trimmed().toUpper();
    static const QRegularExpression re("^[A-Z0-9]{4}$");
    return re.match(t).hasMatch()?t:QString();
}

QStringList codes_in(const QString &typed)
{
    QStringList out;
    for(const QString &w:typed.split(QRegularExpression("[,;\\s]+"),Qt::SkipEmptyParts))
    {
        const QString c=normal_code(w);
        if(!c.isEmpty()&&!out.contains(c))out<<c;
    }
    return out;
}

QString fill(const QString &tmpl,const QString &key,const QString &code)
{
    QString u=tmpl;
    u.replace("{key}",QString::fromLatin1(QUrl::toPercentEncoding(key)));
    u.replace("{code}",QString::fromLatin1(QUrl::toPercentEncoding(code)));
    return u;
}

QString scrub(const QString &text,const QString &key)
{
    QString t=text;
    if(!key.isEmpty())
    {
        t.replace(key,"{key}");
        t.replace(QString::fromLatin1(QUrl::toPercentEncoding(key)),"{key}");
    }
    //(any key=... in a URL, whatever it was)
    static const QRegularExpression re("key=[^/&;\\s\"']+");
    t.replace(re,"key={key}");
    return t;
}

QStringList templates(const QString &cache,const QString &kind,const QString &set)
{
    std::vector<std::string> u;
    if(!cache.isEmpty())
    {
        const QString sf=pppjob::sources_file(cache);
        gnss::Sources src;
        std::string err;
        if(QFileInfo::exists(sf)&&src.read(QFile::encodeName(sf).toStdString(),err))
            u=src.urls(kind.toStdString(),set.toStdString(),"",0,0,0,0);
    }
    //(a sources file from before the kind: the built-in rules)
    if(u.empty())u=gnss::Sources::defaults().urls(kind.toStdString(),set.toStdString(),"",0,0,0,0);
    QStringList out;
    for(const std::string &s:u)out<<QString::fromStdString(s);
    return out;
}

QString credit()
{
    return QString::fromUtf8("Sourced from Land Information New Zealand (LINZ), licensed for re-use "
                             "under the Creative Commons Attribution 4.0 International licence (CC BY 4.0)");
}

QColor order_colour(int rank)
{
    //(magenta, which nothing else on the map is (PPP results are teal,
    //design points indigo): darker, better)
    if(rank<=2)return QColor(136,14,79);
    if(rank<=4)return QColor(173,20,87);
    if(rank==5)return QColor(216,27,96);
    if(rank<=12)return QColor(240,98,146);
    return QColor(144,164,174);
}

static QString metres(double v,int dp)
{
    return QString::number(v,'f',dp);
}

QString mark_html(const GeodeticMark &m,bool with_description)
{
    QString h=QString("<b>LINZ %1</b>").arg(m.code.toHtmlEscaped());
    if(!m.name.isEmpty())h+=" &mdash; "+m.name.toHtmlEscaped();
    QStringList what;
    what<<(m.order.isEmpty()?QString("no coordinate order"):QString("order %1").arg(m.order.toHtmlEscaped()));
    //(LINZ's names in lower case; a code not known (FCTR) as it is)
    if(!m.type.isEmpty())what<<((m.type==m.type.toUpper())?m.type:m.type.toLower()).toHtmlEscaped();
    if(m.beaconed())what<<m.beacon.toLower().toHtmlEscaped();
    if(!m.land_district.isEmpty())what<<m.land_district.toHtmlEscaped();
    h+=QString("<br><span style='color:%1'>&#9650;</span> a LINZ geodetic mark, %2").arg(order_colour(m.order_rank()).name(),what.join(", "));
    if(m.bad())h+=QString("<br><span style='color:#c62828'><b>LINZ: %1</b></span>").arg(m.condition_note().toHtmlEscaped());
    else if(m.health()==GeodeticMark::Warn)h+=QString("<br><span style='color:#ef6c00'>LINZ: %1</span>").arg(m.condition_note().toHtmlEscaped());
    else if(m.health()==GeodeticMark::Good)h+="<br>condition: "+m.condition.toLower().toHtmlEscaped();
    //(LINZ's own, as published: the map's popup adds the default's after it)
    h+=QString("<br>LINZ's NZGD2000: %1, %2").arg(m.lat,0,'f',9).arg(m.lon,0,'f',9);
    if(std::isfinite(m.h))h+=QString(", %1 m above the ellipsoid").arg(metres(m.h,4));
    if(std::isfinite(m.nzvd2016))
        h+=QString("<br>NZVD2016: %1 m%2").arg(metres(m.nzvd2016,4),m.nzvd_order.isEmpty()?QString():QString(" (order %1)").arg(m.nzvd_order.toHtmlEscaped()));
    if(!m.auth_date.isEmpty())h+=QString("<br>authorised %1").arg(m.auth_date.left(10).toHtmlEscaped())+
                                (m.calc_ref.isEmpty()?QString():" ("+m.calc_ref.toHtmlEscaped()+")");
    if(with_description&&!m.description.isEmpty()&&(m.description!="N/A"))
    {
        QString d=m.description;
        if(d.size()>300)d=d.left(300)+"...";
        h+="<br><i>"+d.toHtmlEscaped()+"</i>";
    }
    if(!m.source.isEmpty())h+="<br><small>"+m.source.toHtmlEscaped()+"</small>";
    h+="<br><small>"+credit().toHtmlEscaped()+"</small>";
    return h;
}

SurveyPoint to_point(const GeodeticMark &m)
{
    SurveyPoint p;
    p.id=QUuid::createUuid().toString(QUuid::WithoutBraces);
    p.name="LINZ "+m.code;
    p.note=m.name;
    p.utc=QDateTime::currentDateTimeUtc().toString(Qt::ISODate);
    p.lat=m.lat;
    p.lon=m.lon;
    p.h=m.h;
    //(above sea level: LINZ's NZVD2016 height as published, labelled so;
    //none when LINZ has none)
    p.h_msl=m.nzvd2016;
    p.height_from=std::isfinite(m.nzvd2016)?QString("NZVD2016"):QString();
    p.height_system="nzvd2016";
    p.mode=9;
    p.n=0;
    p.seconds=qQNaN();
    p.datum="NZGD2000";
    QJsonObject l;
    l["code"]=m.code;
    l["name"]=m.name;
    l["order"]=m.order;
    if(!m.type.isEmpty())l["type"]=m.type;
    if(!m.beacon.isEmpty())l["beacon"]=m.beacon;
    if(!m.condition.isEmpty())l["condition"]=m.condition;
    if(!m.description.isEmpty())l["description"]=m.description;
    if(!m.land_district.isEmpty())l["land_district"]=m.land_district;
    if(std::isfinite(m.h))l["ellipsoidal_height"]=m.h;
    if(std::isfinite(m.nzvd2016))
    {
        l["nzvd2016"]=m.nzvd2016;
        l["nzvd2016_order"]=m.nzvd_order;
    }
    if(!m.auth_date.isEmpty())l["auth_date"]=m.auth_date;
    if(!m.calc_ref.isEmpty())l["calc_ref"]=m.calc_ref;
    l["source"]=m.source;
    l["copied"]=p.utc;
    l["credit"]=credit();
    p.linz=l;
    return p;
}

}

//---------------------------------------------------------- GeodeticMarks

GeodeticMarks *GeodeticMarks::shared()
{
    static GeodeticMarks *one=nullptr;
    if(!one)
    {
        one=new GeodeticMarks(QCoreApplication::instance());
        QObject::connect(one,&QObject::destroyed,[]{one=nullptr;});
    }
    return one;
}

GeodeticMarks::GeodeticMarks(QObject *parent):QObject(parent)
{
}

GeodeticMarks::~GeodeticMarks()
{
    cancel();
}

void GeodeticMarks::set_folder(const QString &folder,const QString &sources_cache)
{
    folder_=folder;
    sources_cache_=sources_cache;
    pinned_=true;
    looked_=false;
}

QString GeodeticMarks::folder() const
{
    if(pinned_)return folder_;
    QSettings st;
    const QString cache=pppjob::absolute_dir(pppjob::load_settings(st).cache_dir);
    return cache.isEmpty()?QString():QDir(cache).filePath("marks");
}

static QString products_cache()
{
    QSettings st;
    return pppjob::absolute_dir(pppjob::load_settings(st).cache_dir);
}

QString GeodeticMarks::sources_cache() const
{
    return pinned_?sources_cache_:products_cache();
}

bool GeodeticMarks::ensure_loaded()
{
    const QString dir=folder();
    const QFileInfo fi(dir.isEmpty()?QString():QDir(dir).filePath(marks_file_name()));
    const qint64 sz=fi.exists()?fi.size():-1;
    const QDateTime t=fi.exists()?fi.lastModified():QDateTime();
    if(looked_&&(sz==size_)&&(t==time_))return loaded_;
    looked_=true;
    size_=sz;
    time_=t;
    load();
    emit changed();
    return loaded_;
}

//(Web Mercator's world pixels at zoom 0, as the track's (track.cpp): the
//map draws everything in them)
static QPointF world_of(double lat,double lon)
{
    const double s=std::sin(qDegreesToRadians(qBound(-85.05,lat,85.05)));
    return QPointF((lon+180.0)/360.0*256.0,(0.5-std::log((1+s)/(1-s))/(4*M_PI))*256.0);
}

void GeodeticMarks::index(int i,bool to_grid)
{
    const GeodeticMark &m=marks_[i];
    if(world_.size()<=i)world_.resize(i+1);
    if(looks_.size()<=i)looks_.resize(i+1);
    world_[i]=world_of(m.lat,m.lon);
    Look &l=looks_[i];
    l.health=(quint8)m.health();
    l.beacon=m.beaconed();
    l.rank=(quint16)(((l.health==GeodeticMark::Bad)?1000:0)+2*m.order_rank()+(l.beacon?0:1));
    by_code_.insert(m.code,i);
    if(!to_grid)return;
    const qint64 k=((qint64)std::floor(m.lat*10)+1000)*100000+((qint64)std::floor(m.lon*10)+5000);
    grid_[k].push_back(i);
}

int GeodeticMarks::put(const GeodeticMark &m)
{
    bool kept=false;
    for(GeodeticMark &x:fetched_)if(x.code==m.code){x=m;kept=true;}
    if(!kept)fetched_.push_back(m);
    const int i=find(m.code);
    if(i>=0)
    {
        //(the record's details over the file's: the same mark; where it is
        //only if it's moved, which a newer record can say)
        const bool moved=(marks_[i].lat!=m.lat)||(marks_[i].lon!=m.lon);
        marks_[i]=m;
        if(moved)for(auto it=grid_.begin();it!=grid_.end();++it)it->removeAll(i);
        //(its place and look again; in the grid again only if it moved)
        index(i,moved);
    }
    else
    {
        marks_.push_back(m);
        index(marks_.size()-1);
    }
    loaded_=true;
    emit changed();
    return find(m.code);
}

bool GeodeticMarks::load()
{
    marks_.clear();
    world_.clear();
    looks_.clear();
    by_code_.clear();
    grid_.clear();
    info_=QJsonObject();
    loaded_=false;
    from_file_=false;
    load_error_.clear();
    //(the marks fetched by code this session: kept, over the file's)
    auto with_fetched=[this]
    {
        for(const GeodeticMark &m:fetched_)
        {
            const int i=find(m.code);
            if(i>=0)
            {
                marks_[i]=m;
                index(i,false);
            }
            else
            {
                marks_.push_back(m);
                index(marks_.size()-1);
            }
        }
        loaded_=!marks_.isEmpty();
    };
    const QDir dir(folder());
    if(folder().isEmpty())
    {
        load_error_="no products' cache (Settings, PPP), where they're kept";
        with_fetched();
        return false;
    }
    QFile f(dir.filePath(marks_file_name()));
    if(!f.exists())
    {
        load_error_="not downloaded yet";
        with_fetched();
        return false;
    }
    if(!f.open(QIODevice::ReadOnly))
    {
        load_error_="can't read "+QDir::toNativeSeparators(f.fileName())+": "+f.errorString();
        with_fetched();
        return false;
    }
    const QByteArray data=f.readAll();
    f.close();
    QString err;
    if(!marks::parse_csv(data,marks_,err))
    {
        load_error_=QDir::toNativeSeparators(f.fileName())+": "+err;
        marks_.clear();
        with_fetched();
        return false;
    }
    //(each mark once: a page sent twice, or a row LINZ has twice, kept the first time)
    {
        QSet<QString> seen;
        seen.reserve(marks_.size());
        int to=0;
        for(int i=0;i<marks_.size();i++)
        {
            if(seen.contains(marks_[i].code))continue;
            seen.insert(marks_[i].code);
            if(to!=i)marks_[to]=std::move(marks_[i]);
            to++;
        }
        marks_.resize(to);
    }
    QFile hf(dir.filePath(heights_file_name()));
    if(hf.open(QIODevice::ReadOnly))
    {
        QHash<QString,marks::Height> hs;
        if(marks::parse_vertical_csv(hf.readAll(),hs,err))marks::join_heights(marks_,hs);
    }
    QFile inf(dir.filePath(info_file_name()));
    if(inf.open(QIODevice::ReadOnly))info_=QJsonDocument::fromJson(inf.readAll()).object();
    //(where each came from, for its tooltip: the layer and its date)
    const QString pub=info_.value("geodetic").toObject().value("published").toString();
    const QDateTime pd=QDateTime::fromString(pub,Qt::ISODate);
    //(kept with a copied mark's point: its UTC day, labelled, whatever's
    //shown; until 9 Dec 2026 the local date alone)
    const QString src=QString("LINZ Data Service, NZ Geodetic Marks")+
                      (pd.isValid()?QString(" of %1").arg(TimeShown::utc_text(pd,"d MMM yyyy")):QString());
    world_.reserve(marks_.size());
    looks_.reserve(marks_.size());
    by_code_.reserve(marks_.size());
    for(int i=0;i<marks_.size();i++)
    {
        marks_[i].source=src;
        index(i);
    }
    from_file_=true;
    with_fetched();
    return true;
}

int GeodeticMarks::find(const QString &code) const
{
    return by_code_.value(code.trimmed().toUpper(),-1);
}

void GeodeticMarks::in_box(double lat0,double lon0,double lat1,double lon1,QVector<int> &out) const
{
    out.clear();
    if(!loaded_)return;
    const qint64 a0=(qint64)std::floor(qMin(lat0,lat1)*10),a1=(qint64)std::floor(qMax(lat0,lat1)*10);
    const qint64 o0=(qint64)std::floor(qMin(lon0,lon1)*10),o1=(qint64)std::floor(qMax(lon0,lon1)*10);
    //(a box of more cells than there are filled ones: every mark, tried)
    if((a1-a0+1)*(o1-o0+1)>(qint64)grid_.size())
    {
        out.reserve(marks_.size());
        for(int i=0;i<marks_.size();i++)
        {
            const GeodeticMark &m=marks_[i];
            if((m.lat>=qMin(lat0,lat1))&&(m.lat<=qMax(lat0,lat1))&&(m.lon>=qMin(lon0,lon1))&&(m.lon<=qMax(lon0,lon1)))out.push_back(i);
        }
        return;
    }
    for(qint64 a=a0;a<=a1;a++)
        for(qint64 o=o0;o<=o1;o++)
        {
            const auto it=grid_.constFind((a+1000)*100000+(o+5000));
            if(it!=grid_.constEnd())out+=*it;
        }
}

QString GeodeticMarks::info_text() const
{
    const QLocale l;
    if(!from_file_)
    {
        QString t=load_error_.isEmpty()?QString("not downloaded yet"):load_error_;
        if(!fetched_.isEmpty())t+=QString(" (%1 fetched by code this session)").arg(fetched_.size());
        return t;
    }
    const QJsonObject g=info_.value("geodetic").toObject();
    int nh=0;
    for(const GeodeticMark &m:marks_)nh+=std::isfinite(m.nzvd2016);
    QString t=QString("%1 marks (%2 with an NZVD2016 height)").arg(l.toString(marks_.size()),l.toString(nh));
    const QDateTime pd=QDateTime::fromString(g.value("published").toString(),Qt::ISODate);
    if(pd.isValid())t+=", LINZ's of "+TimeShown::text(pd,"d MMM yyyy");
    const QDateTime dd=QDateTime::fromString(info_.value("downloaded").toString(),Qt::ISODate);
    if(dd.isValid())t+=", downloaded "+TimeShown::date_time(dd,false);
    qint64 bytes=0;
    for(const QString &n:{marks_file_name(),heights_file_name()})
    {
        const QFileInfo fi(QDir(folder()).filePath(n));
        if(fi.exists())bytes+=fi.size();
    }
    t+=(bytes>=1000000)?QString("; %1 MB").arg(bytes/1e6,0,'f',1):QString("; %1 kB").arg(bytes/1e3,0,'f',0);
    return t;
}

QString GeodeticMarks::page_url(const QString &code) const
{
    const QStringList t=marks::templates(sources_cache(),"MARK","page");
    return t.isEmpty()?QString():marks::fill(t.first(),QString(),code);
}

//------------------------------------------------------------ downloading

static QNetworkRequest request_for(const QString &url,int timeout_ms)
{
    //(a local path: a file; else the URL as it is)
    const QUrl u=url.contains("://")?QUrl(url):QUrl::fromLocalFile(url);
    QNetworkRequest rq(u);
    rq.setHeader(QNetworkRequest::UserAgentHeader,QString("jgnss/1.0 (GNSS receiver display; Qt %1)").arg(qVersion()));
    //(no copy kept by Qt: the URL may hold the key)
    rq.setAttribute(QNetworkRequest::CacheLoadControlAttribute,QNetworkRequest::AlwaysNetwork);
    rq.setAttribute(QNetworkRequest::CacheSaveControlAttribute,false);
    //(given up after this long with nothing coming: a whole layer may take
    //the LDS a while before its first byte)
    rq.setTransferTimeout(timeout_ms);
    return rq;
}

void GeodeticMarks::download(const QString &key)
{
    if(busy())return;
    const QString dir=folder();
    if(dir.isEmpty())
    {
        emit done(false,"There's no products' cache to keep them in: choose one on Settings, PPP.");
        return;
    }
    if(!QDir().mkpath(dir))
    {
        emit done(false,"Can't make the folder "+QDir::toNativeSeparators(dir)+".");
        return;
    }
    const QString cache=sources_cache();
    steps_.clear();
    auto add=[&](const QString &set,const QString &file,bool needed)
    {
        Step s;
        s.set=set;
        s.file=file;
        s.urls=marks::templates(cache,"MARKS",set);
        s.needed=needed;
        steps_.push_back(s);
    };
    add("geodetic-info",QString(),false);
    add("geodetic",marks_file_name(),true);
    add("vertical-info",QString(),false);
    add("vertical",heights_file_name(),false);
    if(steps_[1].urls.isEmpty())
    {
        emit done(false,"No MARKS geodetic source (Settings, PPP: Sources).");
        return;
    }
    bool need_key=false;
    for(const Step &s:steps_)for(const QString &u:s.urls)need_key=need_key||u.contains("{key}");
    if(need_key&&key.trimmed().isEmpty())
    {
        emit done(false,"LINZ's Data Service needs an API key: a free one from data.linz.govt.nz (your account, API keys), "
                        "typed into Settings, Map.");
        return;
    }
    if(!net_)net_=new QNetworkAccessManager(this);
    key_=key.trimmed();
    step_=0;
    url_=0;
    new_info_=QJsonObject();
    new_info_["downloaded"]=QDateTime::currentDateTimeUtc().toString(Qt::ISODate);
    notes_.clear();
    next();
}

void GeodeticMarks::cancel()
{
    if(reply_)
    {
        QNetworkReply *r=reply_;
        reply_=nullptr;
        r->disconnect(this);
        r->abort();
        r->deleteLater();
    }
    if(part_)
    {
        part_->close();
        part_->remove();
        delete part_;
        part_=nullptr;
    }
    steps_.clear();
}

void GeodeticMarks::fail(const QString &text)
{
    const QString t=marks::scrub(text,key_);
    cancel();
    key_.clear();
    emit done(false,t);
}

void GeodeticMarks::next()
{
    //(the next step that has a source left to try)
    while((step_<steps_.size())&&(url_>=steps_[step_].urls.size()))
    {
        if(steps_[step_].needed)
        {
            fail("LINZ's geodetic marks couldn't be downloaded: "+(notes_.isEmpty()?QString("no source"):notes_.join("; ")));
            return;
        }
        step_++;
        url_=0;
    }
    if(step_>=steps_.size())
    {
        //(all done: the files in place, then read)
        QSaveFile inf(QDir(folder()).filePath(info_file_name()));
        if(inf.open(QIODevice::WriteOnly))
        {
            inf.write(QJsonDocument(new_info_).toJson());
            inf.commit();
        }
        const QStringList kept=notes_;
        key_.clear();
        steps_.clear();
        looked_=false;
        ensure_loaded();
        QString t=loaded_?"Downloaded: "+info_text()+".":"Downloaded, but they don't load: "+load_error_+".";
        if(!kept.isEmpty())t+=" ("+marks::scrub(kept.join("; "),QString())+")";
        emit done(loaded_,t);
        return;
    }
    const Step &s=steps_[step_];
    got_.clear();
    page_=0;
    pages_=1;
    got_before_=0;
    if(!s.file.isEmpty())
    {
        part_=new QFile(QDir(folder()).filePath(s.file+".part"));
        if(!part_->open(QIODevice::WriteOnly|QIODevice::Truncate))
        {
            const QString e=part_->errorString();
            delete part_;
            part_=nullptr;
            fail("can't write "+QDir::toNativeSeparators(QDir(folder()).filePath(s.file+".part"))+": "+e);
            return;
        }
        //(a layer of more than a page's features, by the LDS's WFS: in
        //pages, as LINZ's guide to its web services has it (STARTINDEX and
        //COUNT; no more than 250,000 a request, and a request the server
        //takes over 300 s for fails), each page's header line left out)
        const int want=new_info_.value(s.set).toObject().value("features").toInt(-1);
        if(marks::wfs(s.urls[url_])&&(want>page_features_))
            pages_=(want+page_features_-1)/page_features_;
    }
    request_page();
}

void GeodeticMarks::request_page()
{
    const Step &s=steps_[step_];
    const QString tmpl=s.urls[url_];
    QString url=marks::fill(tmpl,key_);
    if(pages_>1)url+=QString("&STARTINDEX=%1&COUNT=%2").arg((qint64)page_*page_features_).arg(page_features_);
    skip_header_=(page_>0);
    QNetworkReply *r=net_->get(request_for(url,300000));
    reply_=r;
    const QString what=(s.set=="geodetic")?QString("the marks"):((s.set=="vertical")?QString("their heights"):QString("the layer's date"));
    const QString part=(pages_>1)?QString(" (part %1 of %2)").arg(page_+1).arg(pages_):QString();
    emit progress("Asking LINZ for "+what+part+"...");
    connect(r,&QNetworkReply::readyRead,this,[this,r]
    {
        if(r!=reply_)return;
        QByteArray b=r->readAll();
        //(a later page's header: the first page's is the file's)
        if(skip_header_)
        {
            const int nl=b.indexOf('\n');
            if(nl<0)return;
            b=b.mid(nl+1);
            skip_header_=false;
        }
        if(part_)part_->write(b);
        else got_+=b;
    });
    connect(r,&QNetworkReply::downloadProgress,this,[this,r,what](qint64 got,qint64)
    {
        if((r!=reply_)||(got_before_+got<200000))return;
        emit progress(QString("Downloading %1: %2 MB").arg(what).arg((got_before_+got)/1e6,0,'f',1));
    });
    connect(r,&QNetworkReply::downloadProgress,this,[this,r](qint64 got,qint64){if(r==reply_)page_got_=got;});
    connect(r,&QNetworkReply::finished,this,[this,r]{if(r==reply_)step_done();});
}

void GeodeticMarks::step_done()
{
    QNetworkReply *r=reply_;
    reply_=nullptr;
    r->deleteLater();
    const Step s=steps_[step_];
    QByteArray rest=r->readAll();
    if(skip_header_)
    {
        const int nl=rest.indexOf('\n');
        rest=(nl<0)?QByteArray():rest.mid(nl+1);
        skip_header_=false;
    }
    if(part_)part_->write(rest);
    else got_+=rest;
    const int http=r->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
    const bool ok=(r->error()==QNetworkReply::NoError)&&((http==0)||((http>=200)&&(http<300)));
    const QString tmpl=s.urls[url_];
    //(a page of several: the next one, into the same file)
    if(ok&&part_&&(page_+1<pages_))
    {
        got_before_+=page_got_;
        page_got_=0;
        page_++;
        request_page();
        return;
    }
    auto next_source=[&](const QString &why)
    {
        notes_<<marks::scrub(QString("%1: %2").arg(tmpl,why),key_);
        if(part_)
        {
            part_->close();
            part_->remove();
            delete part_;
            part_=nullptr;
        }
        url_++;
        next();
    };
    if(!ok)
    {
        QString why=(http==401)||(http==403)?QString("the LINZ Data Service refused the key (HTTP %1): check it in Settings, Map").arg(http):
                    (http?QString("HTTP %1").arg(http):r->errorString());
        next_source(marks::scrub(why,key_));
        return;
    }
    QJsonObject part;
    if(s.file.isEmpty())
    {
        //(a layer's description: its date and feature count)
        QString pub;
        int count=-1;
        if(!marks::parse_layer_info(got_,pub,count))
        {
            next_source("not a layer's description");
            return;
        }
        part["published"]=pub;
        part["features"]=count;
        new_info_[s.set.left(s.set.indexOf('-'))]=part;
        step_++;
        url_=0;
        next();
        return;
    }
    //(the file: read whole before it replaces the cached one)
    part_->close();
    const QString part_name=part_->fileName();
    QFile in(part_name);
    QByteArray data;
    if(in.open(QIODevice::ReadOnly))data=in.readAll();
    in.close();
    QString err;
    int rows=0;
    QJsonObject info=new_info_.value(s.set).toObject();
    if(s.set=="geodetic")
    {
        QVector<GeodeticMark> v;
        int skipped=0;
        if(!marks::parse_csv(data,v,err,&skipped))
        {
            next_source(err);
            return;
        }
        rows=v.size()+skipped;
        //(fewer than the layer has: it stopped short)
        const int want=info.value("features").toInt(-1);
        if((want>0)&&(rows<want*0.99))
        {
            next_source(QString("only %1 of the layer's %2 marks came").arg(rows).arg(want));
            return;
        }
        info["marks"]=v.size();
    }
    else
    {
        QHash<QString,marks::Height> h;
        if(!marks::parse_vertical_csv(data,h,err,&rows))
        {
            next_source(err);
            return;
        }
        const int want=info.value("features").toInt(-1);
        if((want>0)&&(rows<want*0.99))
        {
            next_source(QString("only %1 of the layer's %2 heights came").arg(rows).arg(want));
            return;
        }
        info["nzvd2016"]=h.size();
    }
    info["rows"]=rows;
    info["bytes"]=(double)data.size();
    info["source"]=marks::scrub(tmpl,key_);
    new_info_[s.set]=info;
    //(in place of the cached one)
    const QString final_name=QDir(folder()).filePath(s.file);
    QFile::remove(final_name);
    if(!QFile::rename(part_name,final_name))
    {
        delete part_;
        part_=nullptr;
        fail("can't put "+QDir::toNativeSeparators(final_name)+" in place");
        return;
    }
    delete part_;
    part_=nullptr;
    step_++;
    url_=0;
    next();
}

//------------------------------------------------------- one mark by code

void GeodeticMarks::fetch_record(const QString &code)
{
    const QString c=marks::normal_code(code);
    if(c.isEmpty())
    {
        emit record(code,GeodeticMark(),"a mark's code is four letters or digits, like B8YA");
        return;
    }
    const QStringList t=marks::templates(sources_cache(),"MARK","record");
    if(t.isEmpty())
    {
        emit record(c,GeodeticMark(),"no MARK record source (Settings, PPP: Sources)");
        return;
    }
    if(!net_)net_=new QNetworkAccessManager(this);
    //(only the code goes: the URL is the source's with the code in it)
    QNetworkReply *r=net_->get(request_for(marks::fill(t.first(),QString(),c),30000));
    records_.insert(r,c);
    connect(r,&QNetworkReply::finished,this,[this,r]
    {
        r->deleteLater();
        const QString c=records_.take(r);
        const int http=r->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
        const QByteArray body=r->readAll();
        GeodeticMark m;
        QString err;
        if((r->error()!=QNetworkReply::NoError)||((http!=0)&&(http!=200)))
            err=((http==404)||(http==400))?QString("LINZ's geodetic database has no mark %1").arg(c):
                (http?QString("LINZ's geodetic database answered HTTP %1").arg(http):r->errorString());
        else if(marks::parse_record(body,m,err))
            //(kept with a copied mark's point: UTC alone, whatever's shown)
            m.source=QString("LINZ's geodetic database, its record fetched %1").arg(TimeShown::utc_text(QDateTime::currentDateTimeUtc(),"d MMM yyyy HH:mm"));
        emit record(c,m,err);
    });
}

//--------------------------------------------------------- MarkCodeDialog

MarkCodeDialog::MarkCodeDialog(QWidget *parent):QDialog(parent)
{
    setWindowTitle("Find a LINZ mark by its code");
    setWindowIcon(look::icon("go-jump"));
    QVBoxLayout *l=new QVBoxLayout(this);
    QHBoxLayout *row=new QHBoxLayout();
    row->addWidget(new QLabel("Code:"));
    codes=new QLineEdit();
    codes->setPlaceholderText("four letters or digits, commas between: WGTN, B8YA");
    codes->setClearButtonEnabled(true);
    row->addWidget(codes,1);
    QPushButton *find_b=new QPushButton(look::icon("go-jump"),"Find");
    find_b->setToolTip("in the marks downloaded (Settings, Map): nothing is sent");
    row->addWidget(find_b);
    l->addLayout(row);
    result=new QLabel();
    result->setTextFormat(Qt::RichText);
    result->setWordWrap(true);
    result->setTextInteractionFlags(Qt::TextSelectableByMouse);
    result->setMinimumWidth(460);
    result->setAlignment(Qt::AlignTop|Qt::AlignLeft);
    l->addWidget(result,1);
    QLabel *privacy=new QLabel("Find looks in the whole country's marks downloaded (Settings, Map): nothing is sent. "
                               "Ask LINZ sends the code alone to LINZ's geodetic database, for the mark's record: its "
                               "NZVD2016 height, orders and dates.");
    privacy->setWordWrap(true);
    QFont f=privacy->font();
    f.setPointSizeF(f.pointSizeF()*0.92);
    privacy->setFont(f);
    privacy->setForegroundRole(QPalette::PlaceholderText);
    l->addWidget(privacy);
    QHBoxLayout *bl=new QHBoxLayout();
    ask_b=new QPushButton(look::icon("internet-web-browser"),"Ask LINZ's geodetic database");
    ask_b->setToolTip("its record, by its code alone");
    show_b=new QPushButton(look::icon("applications-internet"),"Show on the map");
    add_b=new QPushButton(look::icon("flag-green"),"Add to my points");
    add_b->setToolTip("a copy in your survey points, named LINZ and its code: LINZ's coordinates and heights as published, locked");
    QPushButton *close_b=new QPushButton("Close");
    for(QPushButton *b:{ask_b,show_b,add_b})bl->addWidget(b);
    bl->addStretch();
    bl->addWidget(close_b);
    l->addLayout(bl);
    connect(find_b,&QPushButton::clicked,this,[this]{look_up(codes->text(),false);});
    connect(codes,&QLineEdit::returnPressed,this,[this]{look_up(codes->text(),false);});
    connect(ask_b,&QPushButton::clicked,this,[this]{look_up(codes->text(),true);});
    connect(show_b,&QPushButton::clicked,this,[this]{if(!found.isEmpty())emit show_on_map(found.first());});
    connect(add_b,&QPushButton::clicked,this,[this]
    {
        for(const GeodeticMark &m:found)if(std::isfinite(m.lat)&&std::isfinite(m.lon))emit add_to_points(m);
    });
    connect(close_b,&QPushButton::clicked,this,&QDialog::close);
    connect(GeodeticMarks::shared(),&GeodeticMarks::record,this,[this](const QString &code,const GeodeticMark &m,const QString &err)
    {
        if(!asked.contains(code))return;
        asked.removeAll(code);
        bool put=false;
        for(GeodeticMark &x:found)if(x.code==code)
        {
            if(err.isEmpty())x=m;
            else x.source+=" (LINZ's database: "+err+")";
            put=true;
        }
        if(!put)
        {
            GeodeticMark e=m;
            if(!err.isEmpty())
            {
                e.code=code;
                e.source="not found: "+err;
            }
            found.push_back(e);
        }
        refresh();
    });
    look_up(QString());
    resize(560,420);
}

void MarkCodeDialog::look_up(const QString &typed,bool ask)
{
    if(codes->text()!=typed)codes->setText(typed);
    found.clear();
    const QStringList cs=marks::codes_in(typed);
    GeodeticMarks *gm=GeodeticMarks::shared();
    gm->ensure_loaded();
    for(const QString &c:cs)
    {
        const int i=gm->find(c);
        if(i>=0)found.push_back(gm->list().at(i));
        else if(!ask)
        {
            GeodeticMark m;
            m.code=c;
            m.source=gm->loaded()?QString("not in the marks downloaded: Ask LINZ's geodetic database for it"):
                                  QString("the whole country's marks aren't downloaded (Settings, Map): Ask LINZ's geodetic database for it");
            found.push_back(m);
        }
    }
    if(ask)for(const QString &c:cs)
    {
        if(!asked.contains(c))asked<<c;
        gm->fetch_record(c);
    }
    refresh();
}

void MarkCodeDialog::refresh()
{
    QStringList parts;
    bool any=false;
    for(const GeodeticMark &m:found)
    {
        const bool have=std::isfinite(m.lat)&&std::isfinite(m.lon);
        any=any||have;
        if(have)parts<<marks::mark_html(m);
        else parts<<QString("<b>%1</b>: %2").arg(m.code.toHtmlEscaped(),m.source.toHtmlEscaped());
    }
    for(const QString &c:asked)parts<<QString("<b>%1</b>: asking LINZ's geodetic database...").arg(c.toHtmlEscaped());
    if(parts.isEmpty())parts<<"Type a mark's code (on its plaque, or LINZ's map), then Find.";
    result->setText(parts.join("<hr>"));
    show_b->setEnabled(any);
    add_b->setEnabled(any);
    ask_b->setEnabled(!marks::codes_in(codes->text()).isEmpty());
}
