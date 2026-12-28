#ifndef GNSS_GUI_MAPDATUM_H
#define GNSS_GUI_MAPDATUM_H

//The map's datum (P3 stage 3). New Zealand's aerial photos (LINZ's, which
//Esri's imagery shows there) and its map data line up with NZGD2000, which
//is fixed to the ground. The receiver's own fixes are WGS84 at their own
//time (ITRF2020 then, within a few cm), which moves with the plate about
//5 cm a year: by 2026 about a metre from NZGD2000. So inside LINZ's
//deformation model the map draws everything in NZGD2000 (the default),
//each position converted from its own datum at its own date by LINZ's
//method (src/gnss/datum.h's, linked in: datum.cpp and zip_archive.cpp):
//  - the receiver's fixes (standalone, SBAS): WGS84 at the fix's time;
//  - RTK's: its base's datum (LINZ's casters' NZGD2000, as it is; one the
//    receiver doesn't know is drawn as measured, and said);
//  - PPP results: ITRF2020 at their epoch;
//  - survey points: their own datum and epoch (else when they were marked).
//    One dropped or typed on the map is kept in the default datum and its
//    epoch at the moment it's made (kept()), like any other: a later change
//    of the default never moves it.
//Or everything in ITRF2020 as at today (Settings, Map): NZGD2000 positions
//moved to today's date by the model, ITRF2020 and WGS84 ones from theirs.
//Outside the model, or without it, a position is drawn as measured, and
//the notes say so. Comparisons (from here, the reference, the tape) are
//between positions placed the same way, so in one datum.
//
//The model is LINZ's file in the products' cache (Settings, PPP: its
//datum folder, the file named by its DEFMODEL source, as gnss_datum names
//it), fetched there by gnss_ppp or the Datums page; loaded once, and again
//when the file changes (looked at every minute). A conversion costs a few
//microseconds: the map converts each fix once, as it comes, never in a
//paint.
//
//Every conversion runs through the datum framework (src/gnss/datums.h):
//NZGD2000, NZTM2000, ITRF2014, WGS84 now and NZVD2016 are its New Zealand
//datums, grid and heights, their answers as they always were. The lists
//(Settings, Map; a point's Show in) are its views (datum_views), each
//region-tested: New Zealand's alone are greyed elsewhere, with the reason.
//Its generic layer adds ITRF2008, ITRF2005 and ITRF2000 as at today
//(IERS's table from ITRF2020 as at today), WGS84 now in UTM (the zone by
//longitude), and ITRF2020 fixed to each of ITRF2020-PMM's 13 plates at
//2020.0 (rigid plate assumed: inside LINZ's model a position goes to
//ITRF2020 as at today first, so NZGD2000's and today's fixes agree;
//elsewhere a fix goes from its own epoch).

#include "snapshot.h"

#include <QDateTime>
#include <QList>
#include <QObject>
#include <QString>

#include <memory>

struct SurveyPoint;
class QTimer;
namespace gnss {class DeformationModel;class GeoidGrid;class DatumEngine;struct DatumView;}

class MapDatum:public QObject
{
    Q_OBJECT
public:
    //a position's own datum (the track keeps it as its number)
    enum Frame {AsMeasured=0,Wgs84=1,Itrf2020=2,Nzgd2000=3};
    //("WGS84"; "ITRF2020", or IGS20, IGb20, IGc20; "NZGD2000". Anything
    //else, empty too, is AsMeasured: not known)
    static Frame frame_of(const QString &datum);
    //("WGS84", "ITRF2020", "NZGD2000", "its own datum")
    static QString frame_name(Frame f);
    //what positions are shown in: the default (Settings, Map: the map draws
    //in it and comparisons are made in it), or a survey point's own choice.
    //MapSettings' keys: "nzgd2000"; "nztm2000" (NZGD2000's transverse
    //Mercator grid, easting and northing: drawn as NZGD2000);
    //"itrf2020-own" (ITRF2020 at each position's own epoch: as measured for
    //WGS84 and ITRF2020, NZGD2000 put at its date); "itrf2020-today";
    //"wgs84" (WGS84 now, taken as ITRF2020 as at today); "itrf2014-today"
    //(ITRF2020 as at today by LINZ's ITRF2020 to ITRF2014 transformation).
    //The framework's further views (datum_views: "itrf2008-today",
    //"itrf2005-today", "itrf2000-today", "utm", "plate-aust", ...) are
    //numbered from 6 in its order, which only ever grows at its end (the
    //export dialog keeps a number)
    enum Display:int {ShowNzgd2000=0,ShowItrf2020Today=1,ShowNztm2000=2,ShowItrf2020Own=3,ShowWgs84Today=4,ShowItrf2014Today=5};
    static Display display_of(const QString &key);
    static QString display_key(Display d);
    //(each, in the order the menus have them: the framework's views)
    static QList<Display> displays();
    //(the framework's view a display is; null for none)
    static const gnss::DatumView *view_of(Display d);
    //(shown in a group of their own, a submenu: "plates"; else empty)
    static QString group_of(Display d);
    //(easting and northing: NZTM2000, UTM)
    static bool grid_display(Display d);
    //(whether D can show a place: its datum's and grid's regions (New
    //Zealand's alone, UTM's latitudes); false with why, for the lists'
    //greyed entries)
    static bool available(Display d,double lat,double lon,QString *why=nullptr);
    //(where the lists are region-tested: the receiver's latest position
    //this session, else the map's view; false when neither is known.
    //RECEIVER: whether it's the receiver's)
    bool here(double &lat,double &lon,bool *receiver=nullptr) const;
    //"Automatic" (Settings, Map: the default datum's own default since 9
    //Dec): the local datum where the receiver is (here()). Only datums that
    //need no account, approval or sign-up are chosen (the user's rule: so
    //never Japan's, whose parameters need GSI's approval under its Survey
    //Act, nor Canada's NAD83(CSRS) v8, whose velocity grid needs an NRCan
    //account). Inside New Zealand (LINZ's deformation model's region)
    //NZGD2000, as always. Elsewhere, no other country's datum being built
    //in yet: ITRF2020 fixed to the plate whose stable interior the place is
    //on (ITRF2020-PMM, rigid plate assumed: it fits a plate's interior to
    //under half a mm a year), which holds still with the ground there as a
    //national datum does; the interiors are boxes typed by hand
    //(plate_interior). Else WGS84 now: near a plate's edge, or where the
    //ground deforms by cm a year against any rigid plate (Japan, the
    //western Americas, the Mediterranean, the Middle East, the Himalaya,
    //China, south-east Asia, the island arcs, Iceland). Where's not known
    //yet (no fix this session, no map view): NZGD2000. WHY: which, and why
    static Display automatic_at(double lat,double lon,QString *why=nullptr);
    //(the plate whose stable interior a place is on, ITRF2020-PMM's code
    //("AUST"), and WHERE in words ("Australia"); empty: none)
    static QString plate_interior(double lat,double lon,QString *where=nullptr);
    //(Automatic is the default: the default is what it chose, and why:
    //"the receiver is in New Zealand: NZGD2000, ...")
    bool automatic() const {return auto_;}
    QString automatic_why() const {return auto_why_;}
    //(the default named as the default (the Points tab's "default: ...",
    //Type a point's "The map's, in ...", the map's badge, the PPP tab's
    //steps): its name, and " (automatic)" when Automatic chose it)
    QString default_name() const;
    //(tests: Automatic on, the receiver at LAT, LON; NaN: not known)
    void set_automatic(double lat,double lon,double today_mjd=qQNaN());

    //a position where the map draws it
    struct Placed
    {
        double lat=qQNaN(),lon=qQNaN(),h=qQNaN();
        Frame frame=AsMeasured;   //(its own datum)
        QString base;             //(an RTK one's base, for one whose datum isn't known)
        bool in_datum=false;      //(in the map's datum: converted, or already in it)
        bool moved=false;         //(the model moved it to get there)
        double de=0,dn=0,du=0;    //(how far, m: east, north and up)
        QString note;             //(not in the map's datum: why, a few words)
    };

    explicit MapDatum(QObject *parent=nullptr);
    ~MapDatum() override;
    //the GUI's one: the Map settings' datum and the products cache's model
    static MapDatum *shared();
    //the settings again: the datum chosen, the products' cache and its
    //DEFMODEL source; the model loaded again only when its file is another
    //or has changed. changed() when anything did
    void reload();
    //(tests and the benchmark: a model's file (empty: none) and the datum,
    //not the settings')
    bool use_model(const QString &path,QString &error);
    void set_display(Display d,double today_mjd=qQNaN());

    Display display() const {return disp;}
    //(ITRF2020's date "as at today": today's noon, UTC, as an MJD)
    double today() const {return today_mjd;}
    bool have_model() const {return (bool)model;}
    QString model_version() const;
    QString model_path() const {return path_;}
    //(why there's no model, a sentence: empty with one. While LINZ's files
    //are being fetched by themselves (datumfetch.h), that is said instead;
    //after a fetch that failed, why it failed is added)
    QString model_note() const;

    //NZGeoid2016, for heights above sea level in NZVD2016 (heights.h): LINZ's
    //file in the products' cache's datum folder, named by its GEOID source
    //(the Datums page fetches it). Read on a thread of its own (a second or
    //so: 38 MB of text), so changed() comes again once it's loaded; again
    //when the file changes. The geoid's height above the ellipsoid there, m:
    //false with none loaded, or outside its grid (25 to 60 S, 160 to 190 E)
    bool have_geoid() const {return (bool)geoid_;}
    bool geoid_n(double lat,double lon,double &n) const;
    //("New_Zealand_Quasigeoid_2016.sid"; empty with none)
    QString geoid_name() const;
    //(why there's none, a sentence: empty with one; LINZ's files being
    //fetched, or the fetch failed, as model_note says)
    QString geoid_note() const;
    //(the products' cache's copy of NZGeoid2016, named by its GEOID source:
    //empty with no source)
    QString geoid_path() const {return geoid_path_;}
    //LINZ's files fetched by themselves when the default datum needs them
    //(datumfetch.h): what's said where the model or the geoid is missing
    //while they come, "downloading LINZ's deformation model, 8 MB…"; or,
    //FAILED, why they couldn't be had. Empty: none being fetched, none
    //failed. fetch_changed() when it changes
    QString fetch_note() const {return fetch_note_;}
    bool fetch_failed() const {return fetch_failed_;}
    void set_fetch_note(const QString &note,bool failed);
    //(Retry, the map's link after a failed fetch: fetch_requested())
    void request_fetch() {emit fetch_requested();}
    //(tests: a geoid's file (empty: none), read now, not the settings')
    bool use_geoid(const QString &path,QString &error);
    //("NZGD2000", "NZTM2000", "ITRF2020 at its own epoch", "ITRF2020 at 7
    //Dec 2026 UTC", "WGS84 now (as ITRF2020 at 7 Dec 2026 UTC)", "ITRF2014
    //at 7 Dec 2026 UTC": today is UTC's day, said); without one, the default's
    QString display_name(Display d) const;
    QString display_name() const {return display_name(disp);}
    //(as the lists and menus offer it: "NZGD2000", "NZTM2000 (northing,
    //easting)", "ITRF2020 at its own epoch", "ITRF2020 as at today (7 Dec
    //2026 UTC)", "WGS84 now (ITRF2020 as at today)", "ITRF2014 as at today (7
    //Dec 2026 UTC)")
    QString choice_name(Display d) const;
    //(what comparisons are made in: the default's datum; for ITRF2020 at
    //each position's own epoch, whose epochs differ, ITRF2020 as at today)
    Display comparison() const;
    //(a survey point's choice: its own, else the default)
    Display shown(const SurveyPoint &p) const;

    //a position in FRAME at its epoch (UTC MJD; NaN: not known), placed in
    //D (the default's when not given)
    Placed place(Frame f,double lat,double lon,double h,double mjd,Display d) const;
    Placed place(Frame f,double lat,double lon,double h,double mjd) const {return place(f,lat,lon,h,mjd,disp);}
    //a survey point: its own datum and epoch, else when it was marked; in D,
    //where it's compared (comparison()), or where it's shown (its own
    //choice, else the default)
    Placed place(const SurveyPoint &p,Display d) const;
    Placed place(const SurveyPoint &p) const {return place(p,comparison());}
    Placed place_shown(const SurveyPoint &p) const {return place(p,shown(p));}
    //the receiver's position: its fix WGS84 at its time, RTK's in its
    //base's datum; in D, or where it's compared
    Placed place(const Position &p,Display d) const;
    Placed place(const Position &p) const {return place(p,comparison());}
    //a place as the map shows it in D, read off it (dropped, dragged) or
    //typed as it shows them: its latitude and longitude there, and its
    //height above the ellipsoid there (NaN: none). Kept as a survey point
    //keeps a datum, as the PPP tab keeps its results (pppseries.h's
    //kept_in): NZGD2000 for NZGD2000 and NZTM2000 (epoch-free); ITRF2020 at
    //this moment for ITRF2020 at its own epoch; ITRF2020 or WGS84 at
    //today's noon (the map's "today") for those as at today and for UTM,
    //WGS84 now's grid; any other (ITRF2014 and older as at today, a plate's
    //frame) converted to ITRF2020 as at today, which the map shows in it
    //again (points don't keep those). Where D can't show the place (New
    //Zealand's datums elsewhere), the map draws positions as measured: WGS84
    //now there. So a later change of the default never moves it. ok false
    //(why) only if the numbers aren't a place
    struct Kept
    {
        bool ok=false;
        QString datum;            //("NZGD2000", "ITRF2020", "WGS84")
        QString epoch;            //(ISO 8601 UTC; empty: epoch-free)
        double lat=qQNaN(),lon=qQNaN(),h=qQNaN();
        QString why;
    };
    Kept kept(Display d,double lat,double lon,double h=qQNaN()) const;
    //(its epoch: its UTC, else now)
    static double epoch_of(const Position &p);
    //(a survey point's coordinates' epoch: its own, a PPP result's, else
    //when it was marked)
    static double epoch_of(const SurveyPoint &p);
    //coordinates in D, labelled: "-36.848500000, 174.762200000, 50.000 m
    //(NZGD2000)"; "N 5920345.678, E 1757123.456 m (NZTM2000)";
    //"... (ITRF2020 at 6 Dec 2026 12:00 UTC)". NZGD2000's own are
    //epoch-free; one converted from a dated position says so: "(NZGD2000,
    //from ITRF2020 at 6 Dec 2026 12:00 UTC)". DP the degrees' decimals
    QString coordinates_text(const Placed &p,Display d,double mjd,int dp=9) const;
    //(the datum such coordinates are in, as coordinates_text labels them)
    QString datum_label(const Placed &p,Display d,double mjd) const;

    //NZTM2000: NZGD2000's transverse Mercator grid (GRS80, central
    //meridian 173 E, scale 0.9996, false easting 1,600,000 m and northing
    //10,000,000 m), by Krueger's series to the sixth order (Karney 2011:
    //a few nanometres over New Zealand). Degrees and metres
    static void nztm_from_latlon(double lat,double lon,double &east,double &north);
    static void nztm_to_latlon(double east,double north,double &lat,double &lon);
    //(a grid view's northing and easting for a position placed in it:
    //NZTM2000's, or UTM's in the zone its longitude says, ZONE then "56S";
    //false for a view that isn't a grid's, or a place UTM doesn't cover)
    static bool grid_xy(Display d,double lat,double lon,double &east,double &north,QString *zone=nullptr);
    //(two placed positions are in one datum: both in the map's, or both as
    //measured in the same (an RTK one's base the same))
    static bool same_datum(const Placed &a,const Placed &b);
    //(why two positions aren't: the one not in the map's datum's note)
    static QString apart_why(const Placed &a,const Placed &b);
    //(a placed position's story for a tooltip: "shown in NZGD2000: moved
    //0.50 m W, 0.90 m S from its ITRF2020 at 6 Dec 2026 12:00 UTC by LINZ's
    //deformation model 20180701"; or "drawn as measured: ..."; placed in D,
    //the default's when not given)
    QString how(const Placed &p,double mjd,Display d) const;
    QString how(const Placed &p,double mjd=qQNaN()) const {return how(p,mjd,disp);}
    //(what a datum as at today adds after LINZ's model, for the map's
    //legend: ", then to ITRF2014 by IERS's transformation", a plate's way
    //back to its epoch, UTM's grid; empty for the others)
    QString then_text(Display d) const;

    //(UTC as a modified Julian date; NaN if it isn't a time)
    static double mjd_of(const QDateTime &utc);
    static double mjd_of(const QString &iso);
    static double now_mjd();
    //("6 Dec 2026 12:00 UTC", with local time in brackets after it if it's
    //chosen (timeshown.h), "6 Dec 2026 12:00 UTC (7 Dec 01:00 NZDT)"; UTC_ONLY,
    //never local (a note that's kept); without WITH_TIME its UTC date, "6 Dec
    //2026 UTC", a datum's day (the frame's epoch to the day), UTC said)
    static QString mjd_text(double mjd,bool with_time=true,bool utc_only=false);
signals:
    //(the datum or the model changed: what's placed is placed again)
    void changed();
    //(fetch_note's changed: the notes that say it again)
    void fetch_changed();
    //(the fetch asked for again: Retry)
    void fetch_requested();
private:
    //(the framework's engine, with the model and the geoid given it)
    std::unique_ptr<gnss::DatumEngine> engine;
    mutable double here_lat=qQNaN(),here_lon=qQNaN();
    //(Automatic: on, why, whether it chose from the receiver's position (not
    //the map's view), and a choice again asked for by a fix gone elsewhere)
    bool auto_=false;
    QString auto_why_;
    bool auto_rx=false;
    mutable bool auto_queued=false;
    //(Automatic's choice where here() says: true if the default or why changed)
    bool choose_automatic();
    //(the framework's further views: ITRF20xx as at today, UTM, the plates)
    Placed place_view(Frame f,double lat,double lon,double h,double mjd,Display d) const;
    std::shared_ptr<const gnss::DeformationModel> model;
    QString path_,note_;
    qint64 size_=-1;
    QDateTime time_;
    Display disp=ShowNzgd2000;
    double today_mjd=qQNaN();
    bool looked=false;         //(the settings' model looked for once)
    bool pinned=false;         //(use_model's: the settings' not looked for)
    QTimer *timer=nullptr;
    //(the file at PATH loaded as the model, or none: NOTE why)
    bool load(const QString &path);
    //the geoid: the file it's from, and while one's being read on its
    //thread, which (it tells this through life, which says whether this is
    //still here)
    std::shared_ptr<const gnss::GeoidGrid> geoid_;
    QString geoid_path_,geoid_note_,geoid_loading_;
    QString fetch_note_;
    bool fetch_failed_=false;
    qint64 geoid_size_=-1;
    QDateTime geoid_time_;
    bool geoid_pinned=false;
    struct Life;
    std::shared_ptr<Life> life;
    void load_geoid(const QString &path);
    void geoid_read(const QString &path,std::shared_ptr<const gnss::GeoidGrid> g,const QString &error);
};

#endif
