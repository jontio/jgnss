#include "pointsexport.h"
#include "heights.h"
#include "look.h"

#include <QDateTime>
#include <QHash>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <QSet>
#include <QSettings>
#include <QTextStream>
#include <QTimeZone>

#include <algorithm>
#include <cmath>

namespace pointsexport {

Options Options::defaults()
{
    Options o;
    o.datum=exportable(MapDatum::shared()->display());
    o.heights=HNzvd2016;
    return o;
}

Options Options::defaults(Format f)
{
    Options o=defaults();
    o.format=f;
    o.datum=default_datum(f);
    return o;
}

bool wgs84_format(Format f)
{
    return (f==Gpx)||(f==Kml);
}

MapDatum::Display default_datum(Format f)
{
    return wgs84_format(f)?MapDatum::ShowWgs84Today:exportable(MapDatum::shared()->display());
}

MapDatum::Display exportable(MapDatum::Display d)
{
    return (MapDatum::grid_display(d)&&(d!=MapDatum::ShowNztm2000))?MapDatum::ShowWgs84Today:d;
}

QList<Format> formats()
{
    return {CsvAll,CsvSurvey,GeoJson,Kml,Gpx,Dxf,LandXml};
}

QString format_name(Format f)
{
    switch(f)
    {
    case CsvSurvey:return "CSV for surveyors (code, N, E, RL, description)";
    case GeoJson:return "GeoJSON";
    case Kml:return "KML (Google Earth)";
    case Gpx:return "GPX 1.1 (waypoints, and the routes)";
    case Dxf:return "DXF R12 (CAD: points and their names)";
    case LandXml:return "LandXML 1.2 (CgPoints)";
    case CsvAll:break;
    }
    return "CSV, every field";
}

QString suffix(Format f)
{
    switch(f)
    {
    case CsvSurvey:return "csv";
    case GeoJson:return "geojson";
    case Kml:return "kml";
    case Gpx:return "gpx";
    case Dxf:return "dxf";
    case LandXml:return "xml";
    case CsvAll:break;
    }
    return "csv";
}

QString filter(Format f)
{
    switch(f)
    {
    case CsvSurvey:return "CSV (*.csv *.txt)";
    case GeoJson:return "GeoJSON (*.geojson *.json)";
    case Kml:return "KML (*.kml)";
    case Gpx:return "GPX (*.gpx)";
    case Dxf:return "DXF (*.dxf)";
    case LandXml:return "LandXML (*.xml *.landxml)";
    case CsvAll:break;
    }
    return "CSV (*.csv)";
}

Format format_of(const QString &file)
{
    const QString f=file.toLower();
    if(f.endsWith(".geojson")||f.endsWith(".json"))return GeoJson;
    if(f.endsWith(".kml"))return Kml;
    if(f.endsWith(".gpx"))return Gpx;
    if(f.endsWith(".dxf"))return Dxf;
    if(f.endsWith(".xml")||f.endsWith(".landxml"))return LandXml;
    return CsvAll;
}

bool grid_only(Format f)
{
    return (f==CsvSurvey)||(f==Dxf)||(f==LandXml);
}

MapDatum::Display datum_for(const Options &o)
{
    return grid_only(o.format)?MapDatum::ShowNztm2000:o.datum;
}

QList<Heights> height_choices()
{
    return {HNzvd2016,HEllipsoidal,HEgm96,HNone};
}

QString heights_name(Heights h)
{
    switch(h)
    {
    case HEllipsoidal:return "ellipsoidal (in the datum)";
    case HEgm96:return "EGM96 (approximate)";
    case HNone:return "none";
    case HNzvd2016:break;
    }
    return "NZVD2016 (NZGeoid2016)";
}

QVector<Row> rows(const QVector<SurveyPoint> &pts,const Options &o)
{
    QVector<Row> v;
    const MapDatum::Display d=datum_for(o);
    for(const SurveyPoint &p:pts)
    {
        Row r;
        r.p=p;
        r.pl=MapDatum::shared()->place(p,d);
        r.epoch=MapDatum::epoch_of(p);
        if(!r.pl.in_datum||!std::isfinite(r.pl.lat)||!std::isfinite(r.pl.lon))
        {
            r.why=r.pl.note.isEmpty()?QString("it can't be put in that datum"):r.pl.note;
            v.push_back(r);
            continue;
        }
        r.ok=true;
        r.lat=r.pl.lat;
        r.lon=r.pl.lon;
        r.ell=r.pl.h;
        if(d==MapDatum::ShowNztm2000)MapDatum::nztm_from_latlon(r.lat,r.lon,r.east,r.north);
        switch(o.heights)
        {
        case HNzvd2016:r.height=heights::nzvd2016(p);break;
        case HEllipsoidal:r.height=r.ell;break;
        case HEgm96:r.height=heights::egm96(p);break;
        case HNone:break;
        }
        v.push_back(r);
    }
    return v;
}

QString datum_text(const Options &o)
{
    const MapDatum *md=MapDatum::shared();
    const MapDatum::Display d=datum_for(o);
    switch(d)
    {
    case MapDatum::ShowNztm2000:return "NZGD2000 / NZTM2000 (EPSG:2193), northing and easting, m";
    case MapDatum::ShowNzgd2000:return "NZGD2000 (EPSG:4167; 3D EPSG:4959), latitude and longitude, degrees";
    case MapDatum::ShowItrf2020Own:return "ITRF2020 (EPSG:9990) at each point's own epoch (its epoch column), latitude and longitude on WGS84's ellipsoid, degrees";
    case MapDatum::ShowWgs84Today:return "WGS84 (taken as ITRF2020) at "+MapDatum::mjd_text(md->today(),false)+", latitude and longitude, degrees";
    default:break;
    }
    //(the ITRFs by their EPSG codes, as GeoJSON's crs names them; a plate's
    //frame has none)
    const int code=epsg_code(d);
    return md->display_name(d)+(code?QString(" (EPSG:%1)").arg(code):QString(" (no EPSG code)"))+", latitude and longitude, degrees";
}

int epsg_code(MapDatum::Display d)
{
    //(the geographic 2D CRSs, by the views' keys: PROJ's data,
    //data/sql/geodetic_crs.sql, EPSG v13.108 of 30 Nov 2026: ITRF2020's
    //9990 (3D 9989, geocentric 9988), ITRF2014's 9000 (7912), ITRF2008's
    //8999 (7911), ITRF2005's 8998 (7910), ITRF2000's 8997 (7909), as
    //NZGD2000's is 4167 (4959) and WGS 84's 4326 (4979))
    static const QHash<QString,int> codes=
    {
        {"nzgd2000",4167},{"nztm2000",2193},{"itrf2020-own",9990},{"itrf2020-today",9990},{"wgs84",4326},
        {"itrf2014-today",9000},{"itrf2008-today",8999},{"itrf2005-today",8998},{"itrf2000-today",8997},
    };
    return codes.value(MapDatum::display_key(d),0);
}

QString geojson_warning(const QVector<SurveyPoint> &pts,const Options &o)
{
    const MapDatum::Display d=datum_for(o);
    if((o.format!=GeoJson)||(d==MapDatum::ShowWgs84Today)||(epsg_code(d)>0))return QString();
    //(how far off a program reading them as WGS84 puts them: each point in
    //the datum against its WGS84 now)
    const MapDatum *md=MapDatum::shared();
    double most=0;
    bool any=false;
    for(const Row &r:rows(pts,o))
    {
        if(!r.ok)continue;
        const MapDatum::Placed w=md->place(r.p,MapDatum::ShowWgs84Today);
        if(!w.in_datum)continue;
        double s=0,az=0;
        distance_to(r.lat,r.lon,w.lat,w.lon,s,az);
        most=std::max(most,s);
        any=true;
    }
    return QString("%1 has no EPSG code, so the GeoJSON can't name it: QGIS, GDAL and the rest will read these coordinates as WGS84%2. "
                   "Export in a datum that has one: ITRF2020 as at today (EPSG:9990), the local datum where there is one "
                   "(NZGD2000, EPSG:4167), or WGS84 now, which GeoJSON is by its standard.")
           .arg(md->display_name(d),any?QString(", up to %1 m off").arg(most,0,'f',(most<1)?2:1):QString());
}

QString heights_text(const Options &o)
{
    switch(o.heights)
    {
    case HNzvd2016:return "NZVD2016 (EPSG:7839), by LINZ's NZGeoid2016"+(MapDatum::shared()->have_geoid()?QString(" (")+MapDatum::shared()->geoid_name()+")":QString(": not loaded, so none"));
    case HEllipsoidal:return "above the ellipsoid (GRS80) in the datum";
    case HEgm96:return "EGM96 (approximate: 0.03 to 0.7 m from NZVD2016 in New Zealand's towns)";
    case HNone:break;
    }
    return "none";
}

//(a number, or nothing)
static QString n(double x,int dp)
{
    return std::isfinite(x)?QString::number(x,'f',dp):QString();
}

static QString csv(const QString &s)
{
    if(!s.contains(',')&&!s.contains('"')&&!s.contains('\n')&&!s.contains('\r'))return s;
    QString q=s;
    q.replace("\"","\"\"");
    return "\""+q+"\"";
}

static QString xml(const QString &s)
{
    QString t=s.toHtmlEscaped();
    //(no control characters in XML 1.0 but tab and newlines)
    for(QChar &c:t)if((c.unicode()<0x20)&&(c!='\t')&&(c!='\n')&&(c!='\r'))c=' ';
    return t;
}

static QString kind_key(const SurveyPoint &p)
{
    switch(p.mode)
    {
    case 4:return "rtk-fixed";
    case 5:return "rtk-float";
    case 2:return "rtk-code";
    case 3:return "sbas";
    case 6:return "map";
    case 7:return "ppp";
    case 8:return "design";
    case 9:return "linz";
    case 10:return "rtk-base";
    default:return "standalone";
    }
}

static QString iso(double mjd)
{
    if(!std::isfinite(mjd))return QString();
    return QDateTime::fromMSecsSinceEpoch((qint64)std::llround((mjd-40587.0)*86400000.0),QTimeZone::utc()).toString(Qt::ISODate);
}

//(the lines saying where the numbers come from: the datum, the heights,
//the model and geoid, LINZ's attribution, as CC BY 4.0 asks)
static QStringList about_lines(const Options &o,const QVector<Row> &rs)
{
    const MapDatum *md=MapDatum::shared();
    QStringList l;
    l<<"JGNSS survey points, exported "+QDateTime::currentDateTimeUtc().toString(Qt::ISODate);
    l<<"coordinates: "+datum_text(o);
    l<<"heights: "+heights_text(o);
    bool moved=false;
    for(const Row &r:rs)moved|=r.ok&&r.pl.moved;
    const bool geoid=(o.heights==HNzvd2016)&&md->have_geoid();
    if(moved||geoid)
    {
        QStringList u;
        if(moved)u<<"LINZ's NZGD2000 deformation model "+md->model_version();
        if(geoid)u<<"NZGeoid2016";
        l<<"converted by JGNSS with "+u.join(" and ")+": sourced from Land Information New Zealand (LINZ), licensed for reuse under CC BY 4.0";
    }
    l<<"each point converted from the datum and epoch it was measured in; heights of the mark (the antenna's height above it taken off)";
    //(copies of LINZ's geodetic marks: their values LINZ's, credited as
    //CC BY 4.0 asks)
    QStringList linz;
    for(const Row &r:rs)if(r.ok&&r.p.linz_mark())linz<<r.p.linz_code();
    if(!linz.isEmpty())
        l<<"LINZ geodetic marks "+linz.join(", ")+" as published (NZGD2000, NZVD2016 heights LINZ's own): sourced from "
           "Land Information New Zealand (LINZ), licensed for reuse under CC BY 4.0";
    return l;
}

//(names unique, as LandXML's CgPoints needs: a second P1 is P1_2)
static QStringList unique_names(const QVector<Row> &rs)
{
    QStringList out;
    QSet<QString> seen;
    for(const Row &r:rs)
    {
        QString nm=r.p.name.trimmed().isEmpty()?QString("point"):r.p.name.trimmed();
        if(seen.contains(nm))
        {
            int k=2;
            while(seen.contains(nm+"_"+QString::number(k)))k++;
            nm+="_"+QString::number(k);
        }
        seen.insert(nm);
        out<<nm;
    }
    return out;
}

static QString describe(const SurveyPoint &p)
{
    QString d=point_kind(p);
    if(std::isfinite(p.sigma_h))d+=QString(" +/-%1 m (%2 m up)").arg(p.sigma_h,0,'f',3).arg(std::isfinite(p.sigma_v)?QString::number(p.sigma_v,'f',3):QString("-"));
    if(!p.note.isEmpty())d=p.note+" ("+d+")";
    return d;
}

QString text(const QVector<SurveyPoint> &pts,const QVector<SurveyRoute> &routes,const QVector<SurveyPoint> &all,
             const Options &o,QStringList *skipped)
{
    const QVector<Row> rs=rows(pts,o);
    QVector<Row> ok;
    for(const Row &r:rs)
    {
        if(r.ok)ok.push_back(r);
        else if(skipped)*skipped<<r.p.name+": "+r.why;
    }
    const MapDatum::Display d=datum_for(o);
    const bool grid=(d==MapDatum::ShowNztm2000);
    const bool own=(d==MapDatum::ShowItrf2020Own);
    const QStringList about=about_lines(o,rs);
    const QString hsys=(o.heights==HNzvd2016)?"NZVD2016":((o.heights==HEllipsoidal)?"ellipsoidal":((o.heights==HEgm96)?"EGM96":""));
    QString t;
    QTextStream s(&t);
    switch(o.format)
    {
    case CsvAll:
    {
        if(o.header)for(const QString &a:about)s<<"# "<<a<<"\n";
        s<<"name,kind,"<<(grid?"north_m,east_m":"lat_deg,lon_deg")<<",height_m,height_system,ellipsoidal_m,"
         <<(own?"epoch,":"")<<"sigma_h_m,sigma_v_m,antenna_height_m,measured_datum,measured_epoch,base,positions,utc,note\n";
        for(const Row &r:ok)
        {
            const SurveyPoint &p=r.p;
            s<<csv(p.name)<<","<<kind_key(p)<<",";
            if(grid)s<<n(r.north,4)<<","<<n(r.east,4);
            else s<<n(r.lat,10)<<","<<n(r.lon,10);
            s<<","<<n(r.height,4)<<","<<(std::isfinite(r.height)?hsys:QString())<<","<<n(r.ell,4)<<",";
            if(own)s<<iso(r.epoch)<<",";
            s<<n(p.sigma_h,4)<<","<<n(p.sigma_v,4)<<","<<n(p.antenna_height,3)<<","<<csv(p.datum_text())<<","
             <<csv(p.epoch)<<","<<csv(p.base)<<","<<csv(positions_text(p))<<","<<csv(p.utc)<<","<<csv(p.note)<<"\n";
        }
        break;
    }
    case CsvSurvey:
    {
        //(code, northing, easting, reduced level, description: no "#" lines,
        //which surveyors' programs would read as points)
        if(o.header)s<<"code,N,E,RL,description\n";
        for(const Row &r:ok)
            s<<csv(r.p.name)<<","<<n(r.north,3)<<","<<n(r.east,3)<<","<<n(r.height,3)<<","<<csv(r.p.note.isEmpty()?point_kind(r.p):r.p.note)<<"\n";
        break;
    }
    case GeoJson:
    {
        //(RFC 7946 is WGS84, its third coordinate above the ellipsoid; in
        //another datum the "crs" member of GeoJSON 2008, which QGIS and GDAL
        //read)
        QJsonObject fc;
        fc["type"]="FeatureCollection";
        fc["name"]="JGNSS survey points";
        const bool wgs=(d==MapDatum::ShowWgs84Today);
        //(any other datum by its EPSG code: until 9 Dec NZGD2000 and NZTM2000
        //alone, an ITRF's coordinates then read as WGS84's. One with none (a
        //plate's frame): none, the dialog warning, the description saying so)
        const int code=epsg_code(d);
        if(!wgs&&(code>0))
        {
            QJsonObject crs,props;
            props["name"]=QString("urn:ogc:def:crs:EPSG::%1").arg(code);
            crs["type"]="name";
            crs["properties"]=props;
            fc["crs"]=crs;
        }
        if(o.header)
        {
            QJsonArray a;
            for(const QString &x:about)a.push_back(x);
            if(!wgs&&(code==0))a.push_back("no crs: this datum has no EPSG code, so programs that read GeoJSON take these coordinates as WGS84");
            fc["description"]=a;
        }
        QJsonArray feats;
        for(const Row &r:ok)
        {
            const SurveyPoint &p=r.p;
            QJsonObject f,g,pr;
            f["type"]="Feature";
            g["type"]="Point";
            QJsonArray c;
            c.push_back(grid?r.east:r.lon);
            c.push_back(grid?r.north:r.lat);
            const double z=wgs?r.ell:r.height;
            if(std::isfinite(z))c.push_back(z);
            g["coordinates"]=c;
            f["geometry"]=g;
            pr["name"]=p.name;
            pr["kind"]=kind_key(p);
            if(std::isfinite(r.height))
            {
                pr["height"]=r.height;
                pr["height_system"]=hsys;
            }
            if(std::isfinite(r.ell))pr["ellipsoidal_height"]=r.ell;
            if(own&&std::isfinite(r.epoch))pr["epoch"]=iso(r.epoch);
            if(std::isfinite(p.sigma_h))pr["sigma_h"]=p.sigma_h;
            if(std::isfinite(p.sigma_v))pr["sigma_v"]=p.sigma_v;
            if(p.antenna_height!=0)pr["antenna_height"]=p.antenna_height;
            pr["measured_datum"]=p.datum_text();
            if(!p.utc.isEmpty())pr["utc"]=p.utc;
            if(!p.note.isEmpty())pr["note"]=p.note;
            f["properties"]=pr;
            feats.push_back(f);
        }
        fc["features"]=feats;
        s<<QString::fromUtf8(QJsonDocument(fc).toJson(QJsonDocument::Indented));
        break;
    }
    case Kml:
    {
        s<<"<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<kml xmlns=\"http://www.opengis.net/kml/2.2\">\n<Document>\n<name>JGNSS survey points</name>\n";
        if(o.header)s<<"<description>"<<xml(about.join("\n"))<<"</description>\n";
        //(a folder a kind, its pins in its colour)
        QStringList kinds;
        for(const Row &r:ok)if(!kinds.contains(kind_key(r.p)))kinds<<kind_key(r.p);
        for(const QString &k:kinds)
        {
            QColor c;
            for(const Row &r:ok)if(kind_key(r.p)==k)c=look::mode_colour(r.p.mode);
            s<<"<Style id=\"k-"<<k<<"\"><IconStyle><color>ff"<<QString("%1%2%3").arg(c.blue(),2,16,QChar('0')).arg(c.green(),2,16,QChar('0')).arg(c.red(),2,16,QChar('0'))
             <<"</color></IconStyle></Style>\n";
        }
        for(const QString &k:kinds)
        {
            s<<"<Folder><name>"<<xml(k)<<"</name>\n";
            for(const Row &r:ok)if(kind_key(r.p)==k)
            {
                const SurveyPoint &p=r.p;
                s<<"<Placemark><name>"<<xml(p.name)<<"</name><description>"<<xml(describe(p))<<"</description>";
                if(!p.utc.isEmpty())s<<"<TimeStamp><when>"<<xml(p.utc)<<"</when></TimeStamp>";
                s<<"<styleUrl>#k-"<<k<<"</styleUrl>";
                s<<"<ExtendedData><Data name=\"kind\"><value>"<<k<<"</value></Data>";
                if(std::isfinite(r.height))s<<"<Data name=\"height_"<<hsys<<"\"><value>"<<n(r.height,3)<<"</value></Data>";
                if(std::isfinite(p.sigma_h))s<<"<Data name=\"sigma_h\"><value>"<<n(p.sigma_h,4)<<"</value></Data>";
                s<<"<Data name=\"measured_datum\"><value>"<<xml(p.datum_text())<<"</value></Data></ExtendedData>";
                //(no height: on the ground, not at sea level)
                if(std::isfinite(r.height))s<<"<Point><altitudeMode>absolute</altitudeMode><coordinates>"<<n(r.lon,9)<<","<<n(r.lat,9)<<","<<n(r.height,3)<<"</coordinates></Point>";
                else s<<"<Point><altitudeMode>clampToGround</altitudeMode><coordinates>"<<n(r.lon,9)<<","<<n(r.lat,9)<<"</coordinates></Point>";
                s<<"</Placemark>\n";
            }
            s<<"</Folder>\n";
        }
        s<<"</Document>\n</kml>\n";
        break;
    }
    case Gpx:
    {
        s<<"<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"JGNSS\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n";
        s<<"<metadata><name>JGNSS survey points</name>";
        if(o.header)s<<"<desc>"<<xml(about.join("; "))<<"</desc>";
        s<<"<time>"<<QDateTime::currentDateTimeUtc().toString(Qt::ISODate)<<"</time></metadata>\n";
        auto wpt=[&](const char *tag,const Row &r,bool full)
        {
            const SurveyPoint &p=r.p;
            s<<"<"<<tag<<" lat=\""<<n(r.lat,9)<<"\" lon=\""<<n(r.lon,9)<<"\">";
            if(std::isfinite(r.height))s<<"<ele>"<<n(r.height,3)<<"</ele>";
            if(full&&!p.utc.isEmpty()&&std::isfinite(MapDatum::mjd_of(p.utc)))s<<"<time>"<<iso(MapDatum::mjd_of(p.utc)).left(19)<<"Z</time>";
            s<<"<name>"<<xml(p.name)<<"</name>";
            if(full)s<<"<desc>"<<xml(describe(p))<<"</desc><type>"<<kind_key(p)<<"</type>";
            s<<"</"<<tag<<">\n";
        };
        for(const Row &r:ok)wpt("wpt",r,true);
        //(the routes, through their points)
        if(!routes.isEmpty())
        {
            QHash<QString,int> at;
            const QVector<Row> ar=rows(all,o);
            for(int k=0;k<ar.size();k++)at.insert(ar[k].p.id,k);
            for(const SurveyRoute &rt:routes)
            {
                s<<"<rte><name>"<<xml(rt.name)<<"</name>\n";
                for(const QString &id:rt.points)
                {
                    const int k=at.value(id,-1);
                    if((k>=0)&&ar[k].ok)wpt("rtept",ar[k],false);
                }
                s<<"</rte>\n";
            }
        }
        s<<"</gpx>\n";
        break;
    }
    case Dxf:
    {
        //(AutoCAD R12's ASCII DXF: a group code then its value, a line each)
        auto g=[&s](int code,const QString &v){s<<code<<"\n"<<v<<"\n";};
        double x0=qInf(),y0=qInf(),x1=-qInf(),y1=-qInf();
        for(const Row &r:ok)
        {
            x0=qMin(x0,r.east);
            x1=qMax(x1,r.east);
            y0=qMin(y0,r.north);
            y1=qMax(y1,r.north);
        }
        if(ok.isEmpty())x0=y0=x1=y1=0;
        auto layer=[](const SurveyPoint &p){return kind_key(p).toUpper().replace('-','_');};
        QStringList layers;
        for(const Row &r:ok)if(!layers.contains(layer(r.p)))layers<<layer(r.p);
        //(what the numbers are, as TEXT on a layer of its own under the
        //points: 999 comments ahead of the first section stop LibreOffice
        //and others taking it for a DXF at all)
        if(o.header)layers<<"GNSS_GUI_NOTES";
        g(0,"SECTION");
        g(2,"HEADER");
        g(9,"$ACADVER");
        g(1,"AC1009");
        g(9,"$EXTMIN");
        g(10,n(x0,4));
        g(20,n(y0,4));
        g(9,"$EXTMAX");
        g(10,n(x1,4));
        g(20,n(y1,4));
        g(0,"ENDSEC");
        g(0,"SECTION");
        g(2,"TABLES");
        g(0,"TABLE");
        g(2,"LTYPE");
        g(70,"1");
        g(0,"LTYPE");
        g(2,"CONTINUOUS");
        g(70,"0");
        g(3,"Solid line");
        g(72,"65");
        g(73,"0");
        g(40,"0.0");
        g(0,"ENDTAB");
        g(0,"TABLE");
        g(2,"LAYER");
        g(70,QString::number(layers.size()+1));
        //(AutoCAD's colours: fixed green 3, float 30 orange, ...; design 5 blue)
        auto aci=[](const QString &l){return (l=="RTK_FIXED")?3:((l=="RTK_FLOAT")?30:((l=="DESIGN")?5:((l=="PPP")?4:(((l=="MAP")||(l=="GNSS_GUI_NOTES"))?8:1))));};
        g(0,"LAYER");
        g(2,"0");
        g(70,"0");
        g(62,"7");
        g(6,"CONTINUOUS");
        for(const QString &l:layers)
        {
            g(0,"LAYER");
            g(2,l);
            g(70,"0");
            g(62,QString::number(aci(l)));
            g(6,"CONTINUOUS");
        }
        g(0,"ENDTAB");
        g(0,"ENDSEC");
        g(0,"SECTION");
        g(2,"ENTITIES");
        for(const Row &r:ok)
        {
            const QString z=std::isfinite(r.height)?n(r.height,4):QString("0.0");
            g(0,"POINT");
            g(8,layer(r.p));
            g(10,n(r.east,4));
            g(20,n(r.north,4));
            g(30,z);
            //(its name beside it, 0.25 m high)
            g(0,"TEXT");
            g(8,layer(r.p));
            g(10,n(r.east+0.15,4));
            g(20,n(r.north+0.15,4));
            g(30,z);
            g(40,"0.25");
            QString name=r.p.name;
            name.replace('\n',' ');
            g(1,name);
        }
        if(o.header)for(int k=0;k<about.size();k++)
        {
            g(0,"TEXT");
            g(8,"GNSS_GUI_NOTES");
            g(10,n(x0,4));
            g(20,n(y0-1.0-0.5*k,4));
            g(30,"0.0");
            g(40,"0.3");
            g(1,about[k]);
        }
        g(0,"ENDSEC");
        g(0,"EOF");
        break;
    }
    case LandXml:
    {
        //(when it was written, UTC as the other exports' times are, the time's
        //zone said as XML Schema's time has it, "01:30:05Z"; until 9 Dec 2026
        //local time without a zone)
        const QDateTime now=QDateTime::currentDateTimeUtc();
        s<<"<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
        s<<"<LandXML xmlns=\"http://www.landxml.org/schema/LandXML-1.2\" xmlns:xsi=\"http://www.w3.org/2001/XMLSchema-instance\" "
           "xsi:schemaLocation=\"http://www.landxml.org/schema/LandXML-1.2 http://www.landxml.org/schema/LandXML-1.2/LandXML-1.2.xsd\" "
           "version=\"1.2\" date=\""<<now.toString("yyyy-MM-dd")<<"\" time=\""<<now.toString("HH:mm:ss")<<"Z\" language=\"English\" readOnly=\"false\">\n";
        s<<"  <Units><Metric areaUnit=\"squareMeter\" linearUnit=\"meter\" volumeUnit=\"cubicMeter\" temperatureUnit=\"celsius\" "
           "pressureUnit=\"HPA\" angularUnit=\"decimal degrees\" directionUnit=\"decimal degrees\"/></Units>\n";
        const bool vd=(o.heights==HNzvd2016);
        s<<"  <CoordinateSystem name=\"NZGD2000 / New Zealand Transverse Mercator 2000\" epsgCode=\"2193\" horizontalDatum=\"NZGD2000\""
         <<(vd?" verticalDatum=\"NZVD2016\" verticalCoordinateSystemName=\"NZVD2016 height (EPSG:7839)\"":"")
         <<" ellipsoidName=\"GRS80\" projectedCoordinateSystemName=\"NZTM2000\""
         <<(o.header?" desc=\""+xml(about.mid(1).join("; "))+"\"":QString())<<"/>\n";
        s<<"  <Application name=\"JGNSS\" manufacturer=\"gnss_receiver\" desc=\"survey points\" timeStamp=\""
         <<now.toString("yyyy-MM-ddTHH:mm:ss")<<"Z\"/>\n";
        s<<"  <CgPoints name=\"JGNSS survey points\">\n";
        const QStringList names=unique_names(ok);
        for(int k=0;k<ok.size();k++)
        {
            const Row &r=ok[k];
            const SurveyPoint &p=r.p;
            s<<"    <CgPoint name=\""<<xml(names[k])<<"\" code=\""<<kind_key(p)<<"\"";
            if(!p.note.isEmpty()||(names[k]!=p.name))s<<" desc=\""<<xml(p.note.isEmpty()?p.name:p.note)<<"\"";
            s<<" state=\""<<(p.design()?"proposed":"existing")<<"\"";
            if(!p.by_hand())s<<" pntSurv=\""<<((p.is_ppp()||p.rtk_base())?"control":"sideshot")<<"\"";
            if(std::isfinite(r.ell))s<<" ellipsoidHeight=\""<<n(r.ell,4)<<"\"";
            if(std::isfinite(p.sigma_h))
            {
                const double sh=p.sigma_h/std::sqrt(2.0);
                s<<" northingStdError=\""<<n(sh,4)<<"\" eastingStdError=\""<<n(sh,4)<<"\"";
            }
            if(std::isfinite(p.sigma_v))s<<" elevationStdError=\""<<n(p.sigma_v,4)<<"\"";
            s<<">"<<n(r.north,4)<<" "<<n(r.east,4);
            if(std::isfinite(r.height))s<<" "<<n(r.height,4);
            s<<"</CgPoint>\n";
        }
        s<<"  </CgPoints>\n</LandXML>\n";
        break;
    }
    }
    s.flush();
    return t;
}

bool write(const QString &file,const QVector<SurveyPoint> &pts,const QVector<SurveyRoute> &routes,const QVector<SurveyPoint> &all,
           const Options &o,QString &error,QStringList *skipped)
{
    const QString t=text(pts,routes,all,o,skipped);
    QSaveFile f(file);
    if(!f.open(QIODevice::WriteOnly))
    {
        error="Can't write "+file+": "+f.errorString();
        return false;
    }
    //(DXF R12 and surveyors' CSV: Windows line ends, as their programs expect;
    //the rest as they are)
    QByteArray b=t.toUtf8();
    if((o.format==Dxf)||(o.format==CsvSurvey))b.replace("\n","\r\n");
    if((f.write(b)<0)||!f.commit())
    {
        error="Couldn't write all of "+file+": "+f.errorString();
        return false;
    }
    return true;
}

}
