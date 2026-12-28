#ifndef GNSS_DATUM_H
#define GNSS_DATUM_H

//New Zealand's datums: ITRF2020 at an epoch to and from NZGD2000, and
//NZVD2016 heights, by LINZ's own method and LINZ's own files.
//
//ITRF2020 to NZGD2000 [LINZ, "Transforming between ITRF and NZGD2000",
//9 May 2017, and LINZ's python-linz-geodetic ITRF.py]:
//  1. ITRF2020 to ITRF96 at the epoch with LINZ's 14-parameter table, which
//     adopts the IGS's ITRF96-ITRF97 link (Soler and Snay 2004): NOT the
//     IERS's ITRF2020-ITRF96 row, which differs by centimetres by 2026.
//     X96 = X + T + [[D,-Rz,Ry],[Rz,D,-Rx],[-Ry,Rx,D]] X (IERS signs),
//     each parameter p + rate (t - 2000.0), t LINZ's decimal year.
//  2. To longitude, latitude and height on GRS80.
//  3. The deformation model's east, north and up at that longitude and
//     latitude and the date, east and north turned to degrees with the
//     metres per degree on the ellipsoid (height 0), SUBTRACTED.
//The way back adds the model at the NZGD2000 longitude and latitude, then
//ITRF96 to ITRF2020 (the parameters negated). Neither way iterates, as in
//LINZ's tools. IGS20 (and IGb20, IGc20) is ITRF2020.
//
//The deformation model is LINZ's CSV format [LINZ, "NZGD2000 Deformation
//Model Format" v1.0, 2013; the rules below are those of LINZ's reference
//code in the model's zip, tools/LINZ/DeformationModel]:
//  - every submodel in model.csv; each component.csv row applies to a
//    version V when version_added <= V and (version_revoked is 0 or > V);
//    V is the newest in version.csv unless set_version says otherwise
//  - rows with component 0 are single grids; rows with the same non-zero
//    component in one component.csv are one nested grid, tried in
//    descending priority: the first that contains the point gives its
//    value; one that doesn't is skipped if spatial_complete is Y and makes
//    the whole model undefined there if it is N
//  - grids are bilinear, nodes from min/max lon/lat and npoints1 (columns)
//    by npoints2 (rows), rows south to north; a longitude below a grid's
//    west edge has 360 added; a blank node among the four makes it undefined
//  - time functions, a year being 365.2425 days and dates UTC: velocity
//    (t-t0)/year; step f0 before t0, f1 from t0; ramp f0 to t0, linear to
//    f1 at t1; decay f0 + (f1-f0)(1-e^(-k(t-t0)))/(1-e^(-k(t1-t0))). Outside
//    min_date..max_date a function is 0 if time_complete is Y, else the
//    whole model is undefined. Reverse patches are rows with f0 -1, f1 0
//  - the components' east, north and up are summed
//
//NZVD2016 heights are NZGD2000 ellipsoidal heights less NZGeoid2016, LINZ's
//quasigeoid in its Sideris text format (a 1' grid, 25-60 S, 160-190 E),
//interpolated bilinearly.
//
//Sources and licences: both files are Land Information New
//Zealand's (LINZ), licensed for reuse under CC BY 4.0 ("(c) LINZ,
//CC BY 4.0"). They are fetched through the sources list
//(src/gnss/sources.h: kinds DEFMODEL and GEOID) into CACHE/datum, once.
//set_version and load aren't safe against displacement on another thread;
//displacement itself is (the grids it reads lazily are behind a lock).
//
//datum.cpp has the conversions, the model and the geoid: the standard
//library and zip_archive.cpp alone, no network, so the GUI links them too
//(gui/CMakeLists.txt: the map's datum). The cache, the fetching and the
//newer-version check ("files" and "the cached files" below) are
//datum_files.cpp's, which need the products' sources and curl.

#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "zip_archive.h"

namespace gnss {

// ---------------------------------------------------------------- instants

//(an instant is a UTC modified Julian date in days: 2000-01-01 00:00 is
//51544.0)
double datum_mjd(int year,int month,int day,int hour=0,int minute=0,double second=0);
void datum_calendar(double mjd,int &year,int &month,int &day,int &hour,int &minute,double &second);
//(LINZ's decimal year: the year plus the fraction of that calendar year,
//366 days in a leap year; and back)
double datum_decimal_year(double mjd);
double datum_mjd_of_decimal_year(double year);
//("2023-07-01", "2023-07-01T12:00", "2023-07-01 12:00:00", "20230701", or
//a decimal year such as 2023.5; false if it is none of these)
bool datum_parse_epoch(const std::string &text,double &mjd);
//("2023-07-01 12:00:00")
std::string datum_epoch_text(double mjd);

// ------------------------------------------------------------------- GRS80

//(NZGD2000's and ITRF's ellipsoid: a 6378137, 1/f 298.257222101. Degrees
//and metres; xyz is earth-centred, earth-fixed)
void grs80_to_ecef(double lat,double lon,double h,double xyz[3]);
void grs80_from_ecef(const double xyz[3],double &lat,double &lon,double &h);
//(metres per degree of longitude and of latitude on the ellipsoid itself,
//height 0, which is how LINZ turns the model's metres to degrees)
void grs80_metres_per_degree(double lat,double &east,double &north);

// ------------------------------------------------- LINZ's ITRF to ITRF96

enum class Itrf {Itrf2020,Itrf2014,Itrf2008,Itrf2005,Itrf2000,Itrf97,Itrf96};
const char *itrf_name(Itrf frame);
//(ITRF2020, itrf2020, IGS20, IGb20, IGc20, 2014, ...; false if unknown)
bool itrf_from_name(const std::string &name,Itrf &frame);
//(a realisation's coordinates to ITRF96 at a decimal year, and back: LINZ's
//table, the way back with every parameter negated as LINZ does)
void itrf_to_itrf96(Itrf from,const double xyz[3],double year,double out[3]);
void itrf96_to_itrf(Itrf to,const double xyz[3],double year,double out[3]);

// ------------------------------------------------------- deformation model

struct DatumExtent
{
    double min_lon=0,max_lon=0,min_lat=0,max_lat=0;
};

//(one submodel's share of a displacement: ndm, patch_ka_20161114, ...)
struct DeformationPart
{
    std::string submodel;
    double enu[3]={0,0,0};
};

class DeformationModel
{
public:
    DeformationModel();
    ~DeformationModel();
    DeformationModel(const DeformationModel &)=delete;
    DeformationModel &operator=(const DeformationModel &)=delete;
    //(LINZ's zip (nzgd2000_deformation_YYYYMMDD_full.zip), or a folder
    //holding model.csv or model/model.csv. The grids are read when a
    //displacement first needs them)
    bool load(const std::string &path,std::string &err);
    bool loaded() const {return loaded_;}
    //(the version in use: the newest unless set_version chose another)
    const std::string &version() const {return version_;}
    const std::string &latest_version() const {return latest_;}
    std::vector<std::string> versions() const;
    bool set_version(const std::string &version,std::string &err);
    //(a version's release date (YYYY-MM-DD) and LINZ's reason for it, from
    //version.csv; empty when it doesn't say)
    std::string release_date(const std::string &version) const;
    std::string version_reason(const std::string &version) const;
    //(metadata.csv's items: model_name, datum_code, ...; empty if absent)
    std::string metadata(const std::string &item) const;
    //(where the model is defined: the box of the grids that are undefined
    //outside themselves, 158-194 E and 58-25 S for LINZ's)
    DatumExtent extent() const;
    //(the model's displacement east, north and up (metres) at a longitude
    //and latitude (degrees) at an instant (MJD); false where it is
    //undefined, why saying so. parts, when not null, gets each submodel's
    //share)
    bool displacement(double lon,double lat,double mjd,double enu[3],std::string *why=nullptr,
                      std::vector<DeformationPart> *parts=nullptr) const;
private:
    struct Grid;
    struct Component;
    bool read_text(const std::string &name,std::string &text,std::string &err) const;
    bool load_grid(Grid &g,std::string &err) const;
    bool grid_value(Grid &g,double lon,double lat,double v[5],bool &inside,std::string &err) const;
    bool loaded_=false;
    std::string root_;                  //(the folder, or the zip's prefix)
    bool from_zip_=false;
    ZipArchive zip_;
    std::string version_,latest_;
    std::vector<std::string> versions_;
    std::map<std::string,std::pair<std::string,std::string>> version_notes_; //(release date, reason)
    std::map<std::string,std::string> metadata_;
    std::vector<std::unique_ptr<Grid>> grids_;
    std::vector<Component> components_;
    mutable std::mutex mutex_;
};

// ------------------------------------------------------------------- geoid

//(a geoid's (or quasigeoid's) height above the ellipsoid from a file: the
//datum framework's heights (datums.h) take any of these)
class GeoidSurface
{
public:
    virtual ~GeoidSurface()=default;
    virtual bool load(const std::string &path,std::string &err)=0;
    virtual bool loaded() const=0;
    //(the file's name, for the output)
    virtual const std::string &name() const=0;
    virtual DatumExtent extent() const=0;
    //(the height of the geoid above the ellipsoid (m) at a latitude and
    //longitude (degrees); false outside its grid)
    virtual bool undulation(double lat,double lon,double &n) const=0;
};

//(a geoid (or quasigeoid) grid in LINZ's Sideris text format: a header
//"nrows ncols lat_north lon_west dlat dlon" (the steps in minutes of arc),
//then the heights row by row from the north, each row west to east)
class GeoidGrid:public GeoidSurface
{
public:
    //(a .sid file, or a zip holding one: the largest .sid whose name says
    //geoid, NZGeoid2016's New_Zealand_Quasigeoid_2016.sid in LINZ's zip)
    bool load(const std::string &path,std::string &err) override;
    bool load_text(const std::string &text,const std::string &name,std::string &err);
    bool loaded() const override {return !n_.empty();}
    //(the file's name, for the output)
    const std::string &name() const override {return name_;}
    DatumExtent extent() const override;
    //(the height of the geoid above the ellipsoid (m) at a latitude and
    //longitude (degrees), bilinear; false outside the grid)
    bool undulation(double lat,double lon,double &n) const override;
private:
    std::vector<float> n_;
    int rows_=0,cols_=0;
    double lat0_=0,lon0_=0,dlat_=0,dlon_=0;
    std::string name_;
};

// ------------------------------------------------------------- conversions

//(ITRF2020 xyz at an instant to NZGD2000 latitude, longitude and height
//(degrees, metres; llh[0] the latitude). enu, when not null, gets the
//model's displacement that was subtracted. false where the model is
//undefined, err saying why)
bool itrf2020_to_nzgd2000(const DeformationModel &model,const double xyz[3],double mjd,
                          double llh[3],std::string *err=nullptr,double enu[3]=nullptr,
                          std::vector<DeformationPart> *parts=nullptr);
//(NZGD2000 latitude, longitude and height to ITRF2020 xyz at an instant)
bool nzgd2000_to_itrf2020(const DeformationModel &model,const double llh[3],double mjd,
                          double xyz[3],std::string *err=nullptr,double enu[3]=nullptr);
//(an ITRF2020 position at one instant moved to another inside New Zealand:
//to NZGD2000 at the first, back to ITRF2020 at the second, so the
//deformation model's motion (velocities and earthquakes) carries it)
bool itrf2020_move(const DeformationModel &model,const double xyz[3],double mjd_from,
                   double mjd_to,double out[3],std::string *err=nullptr);
//(the NZVD2016 height of an NZGD2000 position: its ellipsoidal height less
//NZGeoid2016 there; false outside the geoid's grid)
bool nzvd2016_height(const GeoidGrid &geoid,double lat,double lon,double h,double &height);

// ------------------------------------------------------------------- files

//(the name a kind's file is cached under: the last part of its first
//source's URL or path, e.g. nzgd2000_deformation_20180701_full.zip, so a
//source changed to another version fetches that; empty if there's no rule
//of that kind)
std::string datum_file_name(const char *kind);
//(the same from a kind's expanded sources, Sources::urls's: the last part
//of the first that has one, its query left off. datum.cpp's, so the GUI
//finds the cached copy as gnss_datum names it)
std::string datum_url_file_name(const std::vector<std::string> &urls);
//(fetch the DEFMODEL or GEOID file into CACHE/datum through the programme's
//sources (product_set_sources), once: a file already there is used as it
//is. path is where it is)
bool datum_fetch(const char *kind,const std::string &cache,std::string &path,std::string &err,
                 const std::function<void(const std::string&)> &log);

//(LINZ's model's region, 158 to 194 E and 25 to 58 S: the box of its grids
//that are undefined outside themselves. Whether a position can have NZGD2000
//coordinates before the files are had, so a result elsewhere doesn't fetch
//them; once loaded, the model itself decides)
bool nzgd2000_region(double lat,double lon);

//(the deformation model and the geoid from CACHE/datum: fetched once
//through the programme's sources (datum_fetch) and loaded. A file just
//downloaded that doesn't load is removed, so the next run fetches it again.
//false with err saying why: not in the cache with downloads off, no source
//had it, or it doesn't load)
bool datum_load_model(const std::string &cache,DeformationModel &model,std::string &path,std::string &err,
                      const std::function<void(const std::string&)> &log);
bool datum_load_geoid(const std::string &cache,GeoidGrid &geoid,std::string &path,std::string &err,
                      const std::function<void(const std::string&)> &log);

// ------------------------------------------------------- a position's datums

//(an ITRF2020 position's New Zealand datums at an instant: NZGD2000 by the
//deformation model, and the NZVD2016 height when a geoid is given that
//covers it. note says, in a sentence, what's left out and why: empty when
//both are there)
struct NzDatums
{
    bool nzgd2000=false;
    double llh[3]={0,0,0};      //(NZGD2000 latitude, longitude (degrees), ellipsoidal height (m))
    double enu[3]={0,0,0};      //(the model's displacement at the instant, subtracted)
    bool nzvd2016=false;
    double height=0;            //(the NZVD2016 height, m)
    double undulation=0;        //(NZGeoid2016's height above the ellipsoid there, m)
    std::string note;
};
void nz_datums(const DeformationModel &model,const GeoidGrid *geoid,const double xyz[3],double mjd,
               NzDatums &out);

// ------------------------------------------- the cached files, and newer ones

//(a kind's cached copy and what its source has, for "check for a newer
//version": the server is asked with a one-byte ranged GET through curl (-L:
//LINZ answers 307 to a signed copy, which answers a GET but not a HEAD),
//which gives the file's size, date and tag without downloading it. A local
//source is its file's size and time. The copy is Newer at the server when
//the sizes differ, or the server's date is after the cached copy was written
//(its download))
enum class DatumFreshness {NotCached,Current,Newer,Unknown};
struct DatumFileState
{
    std::string kind;               //(DEFMODEL or GEOID)
    std::string name,path,source;   //(the cache's name for it, where it is, its first source)
    bool cached=false;
    long long bytes=-1;
    double fetched=std::numeric_limits<double>::quiet_NaN();     //(when the copy was written, UTC MJD)
    bool asked=false,answered=false;
    std::string url;                //(the source that answered)
    long long server_bytes=-1;
    double server_date=std::numeric_limits<double>::quiet_NaN(); //(its Last-Modified, UTC MJD)
    std::string server_etag;
    std::string error;              //(why the server didn't answer)
    DatumFreshness freshness=DatumFreshness::Unknown;
    std::string verdict;            //(in a sentence)
};
//(the cached copy alone, no network: NotCached or Unknown)
DatumFileState datum_file_state(const char *kind,const std::string &cache);
//(and its sources asked in turn until one answers)
DatumFileState datum_check(const char *kind,const std::string &cache);
//(the kind fetched again into CACHE/datum: the copy there is replaced only
//once the new one is whole and loads)
bool datum_refetch(const char *kind,const std::string &cache,std::string &path,std::string &err,
                   const std::function<void(const std::string&)> &log);
//(an HTTP date, "Sun, 12 Jan 2020 19:06:33 GMT", as a UTC MJD; false if it
//isn't one)
bool datum_http_date(const std::string &text,double &mjd);
//(a freshness as a word: not-cached, current, newer, unknown)
const char *datum_freshness_name(DatumFreshness f);

}

#endif
