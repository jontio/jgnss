#ifndef GNSS_DATUMS_H
#define GNSS_DATUMS_H

//The datum framework: datums, heights and grids anywhere, as a catalogue.
//Each datum is a chain
//of steps from ITRF2020 at an epoch, each step one of:
//  - a 14-parameter Helmert transformation from a named, cited parameter
//    set (helmert_sets: IERS's ITRF2020 to the past ITRFs, LINZ's ITRF
//    table), or its inverse (every parameter negated, as IERS and LINZ do);
//  - a deformation model, subtracted (LINZ's NZGD2000 model: datum.h);
//  - a plate's rigid rotation to a fixed epoch (ITRF2020-PMM);
//and is offered with its heights (a geoid grid each) and its map grids
//(transverse Mercator, UTM's zones). Every step's data files come through
//the sources list (src/gnss/sources.h: DEFMODEL, GEOID, and GRID for the
//official grids the PROJ CDN redistributes, read by geotiff.h), never a
//hard-coded URL, and only when a result needs them.
//
//New Zealand's datums are the catalogue's first: NZGD2000 is ITRF2020 to
//ITRF96 by LINZ's table, then LINZ's deformation model subtracted, exactly
//datum.h's (whose functions are now this framework's wrappers, their
//answers unchanged to the last bit); NZTM2000 its grid; NZVD2016 its
//heights. The generic layer works anywhere:
//  - ITRF2014, ITRF2008, ITRF2005 and ITRF2000 from ITRF2020 by IERS's table
//    [IERS/IGN, "Transformation parameters from ITRF2020 to past ITRFs",
//    Transfo-ITRF2020_TRFs.txt, itrf.ign.fr; reproduced in EUREF Technical
//    Note 1, Altamimi and Collilieux, 4 March 2024, Appendix A]. ITRF2014
//    is reached through ITRF96 by LINZ's two rows, which compose to IERS's
//    row to 2 nm (the tests), so New Zealand's ITRF2014 is as it was;
//  - ITRF2020 fixed to a tectonic plate at an epoch, by the ITRF2020 plate
//    motion model [Altamimi, Metivier, Rebischung, Collilieux, Chanard and
//    Barneoud, "ITRF2020 Plate Motion Model", Geophys. Res. Lett. 50(24),
//    e2023GL106373, 2023, Tables 1 and 2]: X(t0) = X(t) - v (t - t0), v the
//    plate's rotation w x X plus the origin rate bias, its vertical part
//    left out as the paper advises. Rigid plate assumed: about 0.25 mm/yr
//    on a plate's stable interior, meaningless where the ground deforms
//    (New Zealand, the western US, Japan), which the labels say;
//  - UTM's zones (Norway's and Svalbard's exceptions included) and any
//    transverse Mercator, by Krueger's series to the sixth order (Karney,
//    J. Geodesy 85, 2011: nanometres within a zone);
//  - EGM2008 heights anywhere: NGA's model, the PROJ CDN's 2.5' grid
//    us_nga_egm08_25.tif (public domain), bilinear.
//
//Names follow ISO 19111 and EPSG: a dynamic datum's coordinates carry an
//epoch (ITRF2020, ITRF2014, ...); a static one's don't (NZGD2000, a
//plate-fixed frame at its epoch); WGS84 is taken as ITRF2020, which its
//realisations follow within a few cm. Nothing falls back silently: a step
//that can't run says why, and positions then stay as measured.
//
//The standard library, zlib and datum.cpp alone: no network, so the GUI
//links it too (gui/CMakeLists.txt). The files' fetching is datum_files.cpp's.

#include "datum.h"
#include "geotiff.h"

#include <memory>
#include <string>
#include <vector>

namespace gnss {

// -------------------------------------------------------------- ellipsoids

struct Ellipsoid
{
    const char *name;
    double a,f;
};
//(GRS80: NZGD2000's, ITRF's; WGS84: the receiver's, its heights' and UTM's
//as WGS84 uses them. They differ by 0.1 mm in the minor axis)
const Ellipsoid &grs80_ellipsoid();
const Ellipsoid &wgs84_ellipsoid();
const Ellipsoid *ellipsoid_named(const std::string &name);
//(degrees and metres, earth-centred xyz; LINZ's formulas, as datum.h's GRS80
//ones, for any ellipsoid)
void ellipsoid_to_ecef(const Ellipsoid &e,double lat,double lon,double h,double xyz[3]);
void ellipsoid_from_ecef(const Ellipsoid &e,const double xyz[3],double &lat,double &lon,double &h);

// ---------------------------------------------------------- Helmert sets

//(a transformation's 14 parameters: Tx Ty Tz (mm), D (ppb), Rx Ry Rz (mas)
//at a reference epoch (decimal year), and their rates a year, in IERS's
//position-vector convention: X' = X + T + [[D,-Rz,Ry],[Rz,D,-Rx],[-Ry,Rx,D]] X,
//each parameter p + rate (t - epoch))
struct HelmertSet
{
    const char *key;            //("iers:itrf2020>itrf2014", "linz:itrf2020>itrf96")
    const char *from,*to;       //(frame keys)
    double p[7],r[7];
    double epoch;
    const char *source;         //(where the numbers are from)
};
const std::vector<HelmertSet> &helmert_sets();
const HelmertSet *helmert_set(const std::string &key);
//(SIGN 1: from to to; -1: back, every parameter negated. YEAR: LINZ's
//decimal year, datum_decimal_year)
void helmert_apply(const HelmertSet &s,double sign,const double xyz[3],double year,double out[3]);

// ------------------------------------------------- the plate motion model

//(ITRF2020-PMM's Table 1: a plate's absolute rotation pole, mas/yr, its
//1-sigma, the sites it's from and the fit's WRMS east and north, mm/yr)
struct PlatePole
{
    const char *code;           //("AUST")
    const char *name;           //("Australian")
    int sites;
    double w[3],sigma[3];
    double wrms_e,wrms_n;
};
const std::vector<PlatePole> &pmm_plates();
const PlatePole *pmm_plate(const std::string &code);
//(Table 2: the origin rate bias, mm/yr, and its 1-sigma)
const double *pmm_orb();
const double *pmm_orb_sigma();
//(a plate's horizontal velocity at XYZ, m/yr: w x X plus the ORB, the
//vertical (along the GRS80 normal) left out, as the paper advises)
void pmm_velocity(const PlatePole &p,const double xyz[3],double v[3]);
//(ITRF2020 at YEAR to the plate-fixed frame at YEAR0: X - v (YEAR - YEAR0);
//and back)
void pmm_fix(const PlatePole &p,const double xyz[3],double year,double year0,double out[3]);
void pmm_unfix(const PlatePole &p,const double xyz[3],double year,double year0,double out[3]);

// --------------------------------------------- transverse Mercator, UTM

struct TmParams
{
    double a,f;                 //(the ellipsoid)
    double lon0,k0,fe,fn;       //(central meridian (degrees), scale, false easting and northing (m))
};
//(Krueger's series to the sixth order: Karney 2011. Degrees and metres)
void tm_forward(const TmParams &p,double lat,double lon,double &east,double &north);
void tm_inverse(const TmParams &p,double east,double north,double &lat,double &lon);
//(UTM's zone of a place, 1 to 60, Norway's (32V) and Svalbard's (31X 33X
//35X 37X) exceptions included; 0 outside 80 S to 84 N, which is UPS's)
int utm_zone(double lat,double lon);
TmParams utm_params(const Ellipsoid &e,int zone,bool south);
//(a place's UTM coordinates in its zone; false outside UTM's latitudes)
bool utm_forward(const Ellipsoid &e,double lat,double lon,int &zone,bool &south,double &east,double &north,
                 std::string *why=nullptr);
void utm_inverse(const Ellipsoid &e,int zone,bool south,double east,double north,double &lat,double &lon);

// ------------------------------------------------------------- regions

//(a box: latitudes south to north, longitudes west to east going east;
//east may be past 180, as New Zealand's 158 to 194)
struct DatumBox
{
    double south,north,west,east;
};
//(a place in any of the boxes; none: everywhere)
bool datum_boxes_cover(const std::vector<DatumBox> &boxes,double lat,double lon);

// ------------------------------------------------------------ catalogue

enum class DatumKind {Dynamic,Static,PlateFixed};
enum class DatumStepKind {Helmert,HelmertInverse,Deformation,Plate};
struct DatumStep
{
    DatumStepKind kind;
    std::string arg;            //(a Helmert set's key, a model's file id, a plate's code)
};

//(a data file a step, a height or a grid needs: fetched through the
//sources (kind DEFMODEL, GEOID, or GRID by its name, {file} in a GRID
//template) into CACHE/datum once, when first needed)
struct DatumFileDef
{
    std::string id;             //("nzgd2000-model", "nzgeoid2016", "egm2008")
    std::string kind;           //(the sources' kind)
    std::string name;           //(GRID: the file's name; else empty: the kind's first source names it)
    std::string format;         //("linz-defmodel", "sideris", "geotiff")
    std::string what;           //("LINZ's NZGD2000 deformation model")
    std::string licence;        //("CC BY 4.0")
    std::string attribution;    //("(c) Land Information New Zealand (LINZ)")
    long long bytes=0;          //(about, for saying so before it's fetched)
};

struct DatumDef
{
    std::string key;            //("nzgd2000": the settings and points keep it)
    std::string name;           //("NZGD2000")
    std::vector<std::string> aliases;
    std::string agency,method,licence,attribution;
    DatumKind kind=DatumKind::Dynamic;
    double epoch=0;             //(static: its reference epoch; plate-fixed: t0; decimal year)
    std::string ellipsoid;      //("GRS80", "WGS84")
    std::vector<DatumBox> region;   //(empty: everywhere)
    std::string region_text;    //("New Zealand (LINZ's deformation model: 158 to 194 E, 25 to 58 S)")
    std::vector<DatumStep> chain;
    std::vector<std::string> files;
    std::string note;           //("rigid plate assumed: ...")
    std::string plate;          //(plate-fixed: its plate's code)
};

//(a height system: ellipsoidal heights in DATUM less a geoid's height there)
struct HeightDef
{
    std::string key;            //("nzvd2016", "egm2008")
    std::string name;           //("NZVD2016")
    std::string datum;          //(whose ellipsoidal heights it takes)
    std::string file;           //(the geoid's file id)
    std::string interpolation;  //("bilinear")
    std::vector<DatumBox> region;
    std::string region_text;
    std::string licence,attribution;
};

//(a map grid: a datum's latitudes and longitudes as easting and northing)
struct GridDef
{
    std::string key;            //("nztm2000", "utm")
    std::string name;           //("NZTM2000")
    std::string datum;
    bool zones=false;           //(UTM: the zone by longitude; else one TM)
    TmParams tm{};
    std::vector<DatumBox> region;
    std::string region_text;
};

//(a way of showing positions that the lists offer: a datum, at which
//epoch, and a grid. Dynamic datums' positions as at today, or each at its
//own; static and plate-fixed ones at their own epoch)
struct DatumView
{
    std::string key;            //("nzgd2000", "itrf2020-today", "plate-aust", "utm")
    std::string datum;
    std::string epoch;          //("own", "today", "fixed")
    std::string grid;           //("" or a grid's key)
    std::string group;          //("" or "plates": shown together, e.g. in a submenu)
    std::string name;           //(as a list says it, without its date)
};

const std::vector<DatumDef> &datum_catalog();
//(by key or alias, any case: "nzgd2000", "IGS20", "plate:AUST"; null if none)
const DatumDef *datum_find(const std::string &key);
//(the datums whose region covers a place, the most specific first: the
//smallest region, those for everywhere last)
std::vector<const DatumDef*> datums_at(double lat,double lon);
bool datum_covers(const DatumDef &d,double lat,double lon);

const std::vector<HeightDef> &height_catalog();
const HeightDef *height_find(const std::string &key);
const std::vector<GridDef> &grid_catalog();
const GridDef *grid_find(const std::string &key);
const std::vector<DatumFileDef> &datum_file_catalog();
const DatumFileDef *datum_file_find(const std::string &id);
const std::vector<DatumView> &datum_views();
const DatumView *datum_view_find(const std::string &key);
//(whether a view can show a place: its datum's and its grid's regions;
//false with why: "NZGD2000 is New Zealand's: ...")
bool datum_view_covers(const DatumView &v,double lat,double lon,std::string *why=nullptr);

// ------------------------------------------------------------- geoids

//(a geoid from one of the PROJ CDN's GeoTIFF grids: in each grid the
//sample described as a height offset (geoid_undulation, vertical_offset,
//hydroid_height, ellipsoidal_height_offset), else the first, as PROJ's
//vertical grids choose; a grid with described samples, none of those, is
//passed over, or refused if it's the first, as PROJ does)
class GeoTiffGeoid:public GeoidSurface
{
public:
    bool load(const std::string &path,std::string &err) override;
    bool loaded() const override {return tiff_.loaded()&&!samples_.empty();}
    const std::string &name() const override {return tiff_.name();}
    DatumExtent extent() const override;
    bool undulation(double lat,double lon,double &n) const override;
    const GeoTiff &tiff() const {return tiff_;}
    //(the first grid's sample)
    int sample() const;
private:
    GeoTiff tiff_;
    std::vector<int> samples_;      //(each grid's sample)
    std::vector<char> use_;         //(each grid: 1 if it answers)
};

//(a geoid file loaded by its format: "sideris" a GeoidGrid, "geotiff" a
//GeoTiffGeoid)
std::unique_ptr<GeoidSurface> geoid_for_format(const std::string &format);

// ---------------------------------------------------------------- files

//(the catalogue's files in CACHE/datum, datum_files.cpp's: the products'
//sources and curl, so not in the GUI, which reads gnss_datum's answers.
//DEFMODEL and GEOID as datum.h's; a GRID file by its rules: those whose
//SET is its id (an agency's copy, a file downloaded by hand), then those
//for any set, "GRID any https://cdn.proj.org/{file}" by default. Each
//cached under its name, fetched once; one just downloaded that doesn't
//load is removed)
std::string datum_file_cache_name(const DatumFileDef &f);
bool datum_fetch_file(const DatumFileDef &f,const std::string &cache,std::string &path,std::string &err,
                      const std::function<void(const std::string&)> &log);
bool datum_load_geoid_file(const DatumFileDef &f,const std::string &cache,std::unique_ptr<GeoidSurface> &geoid,
                           std::string &path,std::string &err,const std::function<void(const std::string&)> &log);
DatumFileState datum_file_state(const DatumFileDef &f,const std::string &cache);
DatumFileState datum_check(const DatumFileDef &f,const std::string &cache);
bool datum_refetch(const DatumFileDef &f,const std::string &cache,std::string &path,std::string &err,
                   const std::function<void(const std::string&)> &log);

// -------------------------------------------------------------- the engine

//(a position in a datum: static datums' latitude, longitude and height on
//their ellipsoid (geodetic, with the model's displacement that was taken
//off); dynamic and plate-fixed ones' earth-centred xyz)
struct DatumCoords
{
    double xyz[3]={0,0,0};
    double llh[3]={0,0,0};
    bool geodetic=false;        //(llh is the datum's own coordinates; else xyz is)
    double enu[3]={0,0,0};
    std::vector<DeformationPart> parts;
};

//(the steps run, with the files they need: the caller loads them (gnss_ppp,
//gnss_datum through datum_files.cpp; the GUI from its cache) and gives them
//here by file id. Reentrant: the files' own locks keep their reads safe)
class DatumEngine
{
public:
    void set_model(const std::string &file_id,const DeformationModel *m);
    void set_geoid(const std::string &file_id,const GeoidSurface *g);
    const DeformationModel *model(const std::string &file_id) const;
    const GeoidSurface *geoid(const std::string &file_id) const;
    //(ITRF2020 xyz at an instant (UTC MJD) into datum D: false where a step
    //can't run, why saying so)
    bool to_datum(const DatumDef &d,const double xyz[3],double mjd,DatumCoords &out,std::string *why=nullptr,
                  bool want_parts=false) const;
    //(and back: D's coordinates (in.llh for a static datum, in.xyz else)
    //to ITRF2020 xyz at MJD; enu, when given, the model's displacement added)
    bool from_datum(const DatumDef &d,const DatumCoords &in,double mjd,double xyz[3],std::string *why=nullptr,
                    double enu[3]=nullptr) const;
    //(an ITRF2020 position at one instant moved to another through a
    //static or plate-fixed datum D: there and back, so its model's motion
    //carries it)
    bool move(const DatumDef &d,const double xyz[3],double mjd_from,double mjd_to,double out[3],
              std::string *why=nullptr) const;
    //(a height system's geoid height at a place (its datum's latitude and
    //longitude), and a height above it: H = h - N)
    bool undulation(const HeightDef &h,double lat,double lon,double &n,std::string *why=nullptr) const;
    bool height(const HeightDef &h,double lat,double lon,double ell_h,double &height,double &n,
                std::string *why=nullptr) const;
private:
    std::vector<std::pair<std::string,const DeformationModel*>> models_;
    std::vector<std::pair<std::string,const GeoidSurface*>> geoids_;
};

}

#endif
