#ifndef GNSS_GUI_POINTSEXPORT_H
#define GNSS_GUI_POINTSEXPORT_H

//Survey points written out in ONE datum and one height system (until 8
//December each was written in its own: RTK's NZGD2000 beside SBAS's WGS84,
//about 1.1 m apart in 2026, the datum only in a description). Each point is
//converted from its own datum and date as the map converts it (mapdatum.h);
//one that can't be (no deformation model, its datum not known) is left out
//and named, never written in another datum. Heights are NZVD2016
//(heights.h), ellipsoidal (in the datum), EGM96's or none.
//
//Formats, all plain text:
//  - CSV, every field: "#" lines saying the datum, heights, epoch, model,
//    geoid and LINZ's attribution, then a row a point;
//  - CSV for surveyors: code, N, E, RL, description (NZTM2000), as 12d
//    Model, Civil 3D, TBC and total stations read (PNEZD with a header);
//  - GeoJSON (RFC 7946): WGS84 by the standard ("WGS84 now"); another datum
//    with the old "crs" member QGIS reads, by its EPSG code (epsg_code:
//    NZGD2000 4167, NZTM2000 2193, the ITRFs'); a plate's frame has none, so
//    none is written and the dialog warns (geojson_warning);
//  - KML 2.2 and GPX 1.1 (WGS84 by their standards: the datum's said);
//  - DXF R12 (AC1009, ASCII): a POINT and a TEXT label a point, layers by
//    kind, X east, Y north, Z the height (NZTM2000);
//  - LandXML 1.2: CgPoints ("N E Z") with the CoordinateSystem (EPSG 2193,
//    NZVD2016), as 12d Model, Civil 3D and TBC read; not a Landonline
//    cadastral survey dataset.

#include "mapdatum.h"
#include "points.h"

#include <QString>
#include <QStringList>
#include <QVector>

namespace pointsexport {

enum Format {CsvAll=0,CsvSurvey=1,GeoJson=2,Kml=3,Gpx=4,Dxf=5,LandXml=6};
enum Heights {HNzvd2016=0,HEllipsoidal=1,HEgm96=2,HNone=3};

struct Options
{
    Format format=CsvAll;
    MapDatum::Display datum=MapDatum::ShowNzgd2000;
    Heights heights=HNzvd2016;
    //(the "#" lines, the column names; a file's metadata where it has any)
    bool header=true;
    //(the map's datum, NZVD2016: the dialog's defaults; for a format, its
    //own default datum, default_datum's)
    static Options defaults();
    static Options defaults(Format f);
};

//(each format: its name in the list, its file ending, its file dialog filter)
QList<Format> formats();
QString format_name(Format f);
QString suffix(Format f);
QString filter(Format f);
//(by a file name's ending: .csv, .geojson or .json, .kml, .gpx, .dxf, .xml)
Format format_of(const QString &file);
//(a grid's: written in NZTM2000 whatever's chosen)
bool grid_only(Format f);
//(defined in WGS84, as Google Earth and GPS units read them: GPX and KML.
//Their default datum is WGS84 now (ITRF2020 at the export date); the map's
//NZGD2000 there lands everything about 1.1 m off in other programs)
bool wgs84_format(Format f);
//(a format's default datum: WGS84 now for GPX and KML, else the map's as
//the export offers it (exportable))
MapDatum::Display default_datum(Format f);
//(a datum as the export offers it: the framework's views and NZTM2000; a
//grid with zones (UTM) as its datum's latitude and longitude, WGS84 now, as
//every point would need its own zone's northing and easting. Until 8 Dec
//the map showing UTM made the dialog's datum NZGD2000, the list's first)
MapDatum::Display exportable(MapDatum::Display d);
//(the datum it's written in: the one chosen, NZTM2000 for a grid's)
MapDatum::Display datum_for(const Options &o);
QList<Heights> height_choices();
QString heights_name(Heights h);

//a point as it's written
struct Row
{
    SurveyPoint p;
    bool ok=false;
    QString why;               //(not ok: why it can't be put in the datum)
    double lat=qQNaN(),lon=qQNaN();   //(in the datum)
    double east=qQNaN(),north=qQNaN();//(NZTM2000's, written in it)
    double ell=qQNaN();        //(above the ellipsoid, in the datum)
    double height=qQNaN();     //(in the height system chosen; NaN none)
    double epoch=qQNaN();      //(its coordinates' epoch: ITRF2020 at its own)
    MapDatum::Placed pl;
};
QVector<Row> rows(const QVector<SurveyPoint> &pts,const Options &o);

//("NZTM2000 (EPSG:2193)", "WGS84 now (ITRF2020 at 7 Dec 2026)", ...)
QString datum_text(const Options &o);
//(a datum's EPSG code as the export names it, GeoJSON's crs: its geographic
//2D CRS, as NZGD2000's 4167, the heights being the system chosen: NZGD2000
//4167, NZTM2000 2193, ITRF2020 9990 (as at today, or each point at its own
//epoch, which its "epoch" says), ITRF2014 9000, ITRF2008 8999, ITRF2005
//8998, ITRF2000 8997 (PROJ's data: EPSG v13.108, 30 Nov 2026), WGS84 4326;
//0 for one that has none: ITRF2020 fixed to a plate (ITRF2020-PMM's frames
//aren't in EPSG's registry), UTM's zones as one)
int epsg_code(MapDatum::Display d);
//(GeoJSON in a datum with no EPSG code: no crs can name it, so GIS programs
//read the coordinates as WGS84. The warning, how far off that puts them
//(the most, over PTS), and the datums to export in instead; empty for any
//other format or datum)
QString geojson_warning(const QVector<SurveyPoint> &pts,const Options &o);
//("NZVD2016 (EPSG:7839, NZGeoid2016)", ...)
QString heights_text(const Options &o);
//(the file's text; SKIPPED the points left out, with why)
QString text(const QVector<SurveyPoint> &pts,const QVector<SurveyRoute> &routes,const QVector<SurveyPoint> &all,
             const Options &o,QStringList *skipped=nullptr);
//(written whole and then put in place)
bool write(const QString &file,const QVector<SurveyPoint> &pts,const QVector<SurveyRoute> &routes,const QVector<SurveyPoint> &all,
           const Options &o,QString &error,QStringList *skipped=nullptr);

}

#endif
