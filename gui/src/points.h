#ifndef GNSS_GUI_POINTS_H
#define GNSS_GUI_POINTS_H

//Survey points: where the antenna was, marked like dropping a pin (Mark
//point, Ctrl+M, on the toolbar, the Map, RTK and Points tabs). Each is the
//average of the positions over a few seconds: RTK's fixed ones if it had any
//then, else its float ones, and so on, so positions in different datums
//(RTK's are in the base's, the fix's in WGS84) are never averaged together.
//They're kept in points.json in the GUI's data folder
//(~/.local/share/gnss_receiver/gnss_gui), drawn on the map and listed,
//edited and exported (exportdialog.h) on the Points tab.
//
//Kinds (mode): measured (RTK fixed, float, code only, SBAS, standalone);
//PPP results (the PPP tab's Save as survey point); design points, typed in
//(exact: a target to stake out); points dropped on the map (as good as
//the map); copies of LINZ's marks; and the RTK base, saved from the map.
//A point marked with the antenna on a pole is the mark's: its heights are
//the antenna's less the pole (antenna_height), which it keeps.
//
//points.json is shared safely by more than one jgnss: each change is
//saved by reading the file again under a lock (points.json.lock) and
//merging by id with what this one last read or wrote, so nothing another
//has added or changed is lost (an edit made in both: the later one, this,
//stands, said in the log; an edit beats a delete). It's watched, so another's
//changes show here within a second. Before each change the file as it was is
//kept in points-backups/ beside it (the newest Settings, Survey says), and
//Undo (Edit, Ctrl+Z) takes back deletes and edits. Files from older builds
//read as they were: new fields are added beside the old ones, which keep
//their meaning for those builds (a PPP point is still "standalone" to them).

#include "snapshot.h"

#include <QDateTime>
#include <QDialog>
#include <QHash>
#include <QJsonObject>
#include <QObject>
#include <QStringList>
#include <QVector>
#include <QWidget>

class Terrain;
class QLabel;
class QLineEdit;
namespace look {class SteadyBar;}
class QDoubleSpinBox;
class QFileSystemWatcher;
class QPushButton;
class QSpinBox;
class QTableWidget;
class QTimer;

struct SurveyPoint
{
    QString id;                //(its own for good: the route's and the Navigate tab's, through renames)
    QString name,note;
    QString utc;               //when it was marked: its last position's (ISO 8601, UTC)
    double lat=qQNaN(),lon=qQNaN();
    double h=qQNaN();          //above the ellipsoid (of the mark: the antenna height taken off)
    //above sea level as it was had, in height_system (shown: heights.h's, in
    //one system, from h): the receiver's EGM96 for a marked point, a PPP
    //result's NZVD2016, a typed one's as typed
    double h_msl=qQNaN();
    //the positions averaged: 4 RTK fixed, 5 float, 2 code only, 3 SBAS, 1
    //the fix; 7 a PPP result; 8 a design point (typed: exact); 6 dropped on
    //the map. (points.json keeps 7 as "standalone" and 8 as "map" for older
    //builds, with "kind": "ppp" or "design")
    int mode=1;
    //(the antenna's reference point's height above the mark, m: taken off
    //its heights when it was marked. 0: the antenna itself)
    double antenna_height=0;
    //(h_msl's system: "egm96", "nzvd2016"; a point from an older build, EGM96,
    //but a PPP one's NZVD2016)
    QString height_system;
    //(a typed height: the system it was typed in, "nzvd2016", "egm96" or
    //"ellipsoidal"; empty when it wasn't typed, or before 8 December)
    QString height_typed;
    //(a PPP result's: its day, set, tier, hours, ambiguities, frame)
    QJsonObject ppp;
    //(as it was read: what this build doesn't know is written back as it was)
    QJsonObject raw;
    int n=0;                   //positions averaged
    int seen=0;                //positions while it was marked (n and those of a worse mode, left out)
    double seconds=0;          //from the first position averaged to the last
    double sd_e=qQNaN(),sd_n=qQNaN(),sd_u=qQNaN();//their scatter about the average (1 sigma), m
    double sigma_h=qQNaN(),sigma_v=qQNaN();       //the solutions' own 1 sigma (their median), m
    QString datum;             //WGS84 for the fix's, RTK's base's (NZGD2000 for LINZ's; empty: not known)
    //the epoch the coordinates are at (ISO 8601, UTC), for a datum that moves
    //with the plate (ITRF2020, WGS84): a PPP result's day's mean epoch; one
    //made on the map's, the default's then (MapDatum::kept: today's noon,
    //or the moment for ITRF2020 at its own epoch). Empty in points from
    //before it was kept, and for the receiver's own, whose epoch is when
    //they were marked (utc)
    QString epoch;
    //(the datum it's shown in, MapSettings' keys; empty: the default's. Its
    //coordinates, datum and epoch above stay as they were measured)
    QString show_datum;
    QString base;              //RTK's base station
    //(a point dropped on the map, mode 6: its height above sea level the
    //ground's there, from the terrain tiles: "ground"; or "typed". A design
    //point's typed one: "typed")
    QString height_from;
    bool dropped() const {return mode==6;}
    bool design() const {return mode==8;}
    bool is_ppp() const {return mode==7;}
    //a copy of one of LINZ's geodetic marks (marks.h), mode 9: its
    //coordinates and heights LINZ's as published (NZGD2000; its height
    //above sea level LINZ's NZVD2016, height_system "nzvd2016"), locked
    //(never moved, retyped or given another measured datum). Its "linz"
    //record keeps LINZ's details: code, name, order, type, beacon,
    //condition, description, the NZVD2016 height and its order, the source
    //and date, and LINZ's CC BY 4.0 credit
    QJsonObject linz;
    bool linz_mark() const {return mode==9;}
    QString linz_code() const {return linz.value("code").toString();}
    //the RTK base's position, saved from the map (its right click, Save as
    //a survey point), mode 10 "RTK base": its antenna reference point as
    //the base sends it (RTCM 1005/1006), in the base's datum (LINZ's
    //NZGD2000, epoch-free; ITRF2020 or WGS84 at the day it was saved;
    //empty, not known, as RTK's positions of the base then), its name in
    //base; its "rtk_base" record keeps the base's name, station ID, antenna
    //and datum as it gave them
    bool rtk_base() const {return mode==10;}
    //(put there by hand, not measured: dropped on the map, or typed)
    bool by_hand() const {return (mode==6)||(mode==8);}
    //(the antenna's own heights, as measured: the mark's and its height)
    double antenna_h() const {return h+(std::isfinite(antenna_height)?antenna_height:0.0);}
    //(a height typed before 8 December, its system not said: builds then
    //read it as EGM96's, and it's still read so until it's re-interpreted:
    //never changed silently)
    bool height_assumed() const {return by_hand()&&(height_from=="typed")&&height_typed.isEmpty()&&std::isfinite(h_msl);}
    QJsonObject to_json() const;
    static SurveyPoint from_json(const QJsonObject &o);
    //(its datum as shown: "the base's" when RTK's isn't known)
    QString datum_text() const;
    //(and for a datum that moves with the plate, the date its coordinates
    //are at: its own (a PPP result's), else when it was marked: "ITRF2020 at
    //6 Dec 2026 12:00 UTC", "WGS84 at 5 Dec 2026 09:12 UTC")
    //(UTC_ONLY: never local time in brackets, for a note that's kept)
    QString datum_epoch_text(bool utc_only=false) const;
    //(when it was marked, as the times are shown: UTC, local time in
    //brackets after it if chosen (timeshown.h), "7 Dec 2026 21:30:05 UTC (8
    //Dec 10:30:05 NZDT)"; until 9 Dec 2026 midday local_time(), local time
    //by default)
    QString shown_time(const QString &format="d MMM yyyy HH:mm:ss") const;
};

//a route: survey points to go to one after another (their ids), its name,
//and which is next (at; past the last: done)
struct SurveyRoute
{
    QString id,name;
    QStringList points;
    int at=0;
    QStringList made;  //(the points dropped on the map for it, as it was made there)
};

//a point's details, for a tooltip: as it was measured, its datum and epoch
//said; and where it's shown, when that's another datum
QString point_html(const SurveyPoint &p);
//(its kind, as shown: "RTK fixed", ..., "PPP", "Design", "On the map")
QString point_kind(const SurveyPoint &p);
//(the decimals its coordinates and heights are worth: RTK fixed, PPP and
//design points mm, ...)
int point_deg_dp(const SurveyPoint &p);
int point_m_dp(const SurveyPoint &p);
//(how it was had, for the Positions column: "30 over 29 s", "PPP 10.4 h,
//final, AR fixed", "typed")
QString positions_text(const SurveyPoint &p);
//(a survey point's datum actions for its menus, on the map and the Points
//tab: Show in (the default, or another datum), Copy coordinates in, and
//Set the datum it was measured in...)
class QMenu;
void add_datum_actions(QMenu *m,class SurveyPoints *points,int row,QWidget *parent);
//(a height typed before 8 December, read as EGM96's: its menus' one-click
//re-interpret it as NZVD2016 or ellipsoidal, or keep it EGM96's; nothing
//for any other point)
void add_height_actions(QMenu *m,class SurveyPoints *points,int row);
//m and compass direction from one place to another (on the ellipsoid)
void distance_to(double lat0,double lon0,double lat1,double lon1,double &dist,double &bearing);
QString compass_point(double deg);

class SurveyPoints:public QObject
{
    Q_OBJECT
public:
    //(FILE: points.json's path; empty, the GUI's data folder's. Tests give
    //two the same, as two GUIs share one)
    explicit SurveyPoints(QObject *parent=nullptr,const QString &file=QString());
    const QVector<SurveyPoint> &list() const {return pts;}
    QString file() const;
    //(its row, as add_typed's)
    int add(const SurveyPoint &p);
    void remove(QList<int> rows);
    void set_name(int i,const QString &s);
    void set_note(int i,const QString &s);
    //a point typed in (Type a point...): a design point (exact) or one on
    //the map, its height (NaN: none; the ground's for one on the map) typed
    //in SYSTEM, turned into an ellipsoidal height with that system's geoid
    //at the point (NZVD2016's once NZGeoid2016 is loaded). Its datum and
    //epoch as P has them: NZGD2000's, or the default's when it was typed
    //(MapDatum::kept). Its row
    int add_typed(SurveyPoint p,double height,int system);
    //(one put there by hand, typed again: its place (in DATUM at EPOCH:
    //NZGD2000, or the default's then, as MapDatum::kept keeps it), and its
    //height as add_typed's; its name (empty: as it is) and note. One step
    //to undo)
    void set_typed(int i,double lat,double lon,const QString &datum,const QString &epoch,double height,int system,
                   bool design,const QString &name=QString(),const QString &note=QString());
    //(the antenna's height above the mark it was marked on, set again: its
    //heights the antenna's less this)
    void set_antenna_height(int i,double a);
    //(a height typed before 8 December (height_assumed), read as EGM96's:
    //the same number taken in SYSTEM now, its ellipsoidal height worked out
    //again; EGM96 keeps it so, said. Undoable; only ever asked for)
    void reinterpret_height(int i,int system);
    //(a height kept from before 8 December, its system not said, as one
    //typed then: your pin of before 2 December's)
    void set_legacy_height(int i,double h_msl);

    //Undo (Edit, Ctrl+Z): deletes and edits taken back, the newest first.
    //What it would take back ("delete P3"; empty: nothing)
    bool can_undo() const {return !undos.isEmpty();}
    QString undo_text() const {return undos.isEmpty()?QString():undos.last().text;}
    void undo();
    //points.json's earlier versions (points-backups/, newest first), and
    //one put back (an undoable change like any other)
    QString backup_dir() const;
    QStringList backups() const;
    bool restore(const QString &backup,QString &error);
    //(a backup's points and routes, for the list: how many; false if it
    //isn't readable)
    static bool count_in(const QString &file,int &points,int &routes);
    //(the file read again now, as a change from another jgnss is: tests)
    void sync_now();
    //(shown in another datum: MapSettings' key; empty, the default's. Its
    //coordinates, datum and epoch stay as they were measured)
    void set_show_datum(int i,const QString &key);
    //(the datum it was measured in set again, for one saved with the wrong
    //one: its coordinates kept, read in DATUM now (NZGD2000, ITRF2020,
    //WGS84 or "" not known), at EPOCH (ISO 8601 UTC; empty: when it
    //was marked) for ITRF2020 and WGS84. Unlike a conversion, what they mean
    //changes: its note says what it was, and when it was set)
    void set_measured_datum(int i,const QString &datum,const QString &epoch);
    //P1, P2, ...: one more than the highest
    QString next_name() const;
    //(its row, -1 if it's gone)
    int row_of(const QString &id) const;

    //the routes, kept with the points (made on the map, or from points
    //chosen on the Points tab)
    const QVector<SurveyRoute> &routes() const {return rts;}
    //(its place in routes(), -1 if it's gone)
    int route_index(const QString &id) const;
    //a new one ("Route 1", "Route 2", ...): its id. made: those of its
    //points dropped on the map for it
    QString add_route(const QString &name,const QList<int> &rows,const QList<int> &made={});
    QString next_route_name() const;
    void rename_route(const QString &id,const QString &name);
    //(with_made: the points dropped for it go too, those still on it and on
    //no other route)
    void delete_route(const QString &id,bool with_made=false);
    //(those points: their rows; and how many of them another route has, kept)
    QList<int> made_for(const QString &id,int *kept=nullptr) const;
    //its points (their ids) in a new order, some taken out or added
    void set_route_points(const QString &id,const QStringList &point_ids);
    void set_route_at(const QString &id,int i);
    void reverse_route(const QString &id);
    //(its points' rows, -1 for any gone; and its length, from one to the next)
    QList<int> route_rows(const QString &id) const;
    double route_length(const QString &id) const;
    //the reference: the point the fixes are compared with (where the antenna
    //is known to be: the Map's statistics, the RTK and Plots tabs, Settings'
    //positions; ringed on the map). Its id ("": none); set it ("": none)
    QString reference_id() const {return reference;}
    int reference_row() const {return row_of(reference);}
    void set_reference(const QString &id);
    bool reference_point(SurveyPoint &p) const;
    //CSV, GPX or KML by the name's ending (all of them if rows is empty)
    bool export_to(const QString &file,QString &error,const QList<int> &rows={}) const;

    //a point dropped on the map (named as Mark point's are), its height the
    //ground's there (the terrain tiles: it comes a moment later). LAT and
    //LON where the map draws it, in the default datum: kept in it and its
    //epoch then (MapDatum::kept), so a later default never moves it. Its
    //row (-1: not a place)
    int add_dropped(double lat,double lon);
    //one dropped on the map moved: LAT and LON where it's shown (its own
    //choice of datum, else the default), kept in that datum and its epoch
    //now, as one dropped there; one shown as measured, in its own. A height
    //typed stays, the ground's is looked up again there
    void move_dropped(int i,double lat,double lon);
    //its height above sea level typed (NaN: the ground's there again)
    void set_dropped_height(int i,double h_msl);
    //a copy of a LINZ mark (marks::to_point's): added, or the row of the
    //one already there with its code (never two of one mark)
    int add_linz(const SurveyPoint &p);
    int row_of_linz(const QString &code) const;
    //the RTK base saved as a survey point (the map's base menu): added, or
    //the row of the one already there (the same base, at the same place:
    //never two of one)
    int add_base(const SurveyPoint &p);
    int row_of_base(const SurveyPoint &p) const;

    //marking a point: the positions over the next seconds (0 or 1: the next
    //one, or the latest if it's from the last 3 s), the antenna ANTENNA m
    //above the mark (NaN: Settings, Survey's)
    void start_mark(const QString &name,const QString &note,int seconds,double antenna=qQNaN());
    void finish_now();
    void cancel_mark();
    bool marking() const {return mk.on;}
    //how it's going (the mode, positions so far, how long to go)
    QString progress() const;
    double progress_fraction() const;
    //each snapshot: positions for the point being marked
    void update_from(const Snapshot &s);
    //where the antenna is now (ok false: no position for 3 s)
    Position now() const;
    //RTK's state with it (have false: none for 3 s), for Mark point's word
    //on the fix (held, not held, re-checking)
    RtkInfo rtk_now() const;
    //(the last point marked: how its RTK fixed positions were held, a few
    //words for the log, "held throughout", "held for 4 of 7 positions",
    //"not held"; empty: not RTK fixed, or the receiver doesn't say)
    QString last_mark_hold() const {return last_hold;}
signals:
    void changed();
    void marking_changed();
    void marked(int row);
    void routes_changed();
    void reference_changed();
    //(saving or reading the file went wrong, or another jgnss's changes
    //merged: for the log)
    void note(const QString &text);
    //(what Undo would take back changed)
    void undo_changed();
public:
    //(the one route of the evening of 1 December's builds, as a route now:
    //its id, for the Navigate tab's "#route" of then)
    QString old_route_id;
    //(the file's there and couldn't be opened: nothing saved to it this run)
    bool not_opened() const {return no_save;}
private:
    QString path;
    QVector<SurveyPoint> pts;
    QVector<SurveyRoute> rts;
    QString reference;
    //(points.json's other top level keys, as read: kept)
    QJsonObject top;
    //(the file there and not opened: never written over this run)
    bool no_save=false;
    struct Marking
    {
        bool on=false;
        QString name,note;
        int seconds=0;
        double antenna=0;
        QVector<Position> got;
        qint64 started_ms=0;
        //(its RTK fixed positions: how many, held, not held, re-checking,
        //held at the known place unchecked; said: the receiver said any)
        int fixed=0,held=0,not_held=0,rechecking=0,unchecked=0;
        bool said=false;
    } mk;
    Position last;
    RtkInfo last_rtk;
    qint64 last_ms=0,last_rtk_ms=0;
    QString last_hold;
    //(a few words on the holds of a mark's RTK fixed positions)
    static QString hold_summary(const Marking &m);
    Terrain *terrain;
    void ground_height(int i);
    void load();
    void save();
    void finish();
    //(heights typed in NZVD2016 before NZGeoid2016 was loaded: their
    //ellipsoidal heights now it is)
    void resolve_heights();

    //the file as this last read or wrote it (each point and route as
    //to_json writes it, by id), what a merge compares both sides with
    struct Doc
    {
        QVector<QJsonObject> pts,rts;
        QString reference;
        QJsonObject top;
    };
    QHash<QString,QJsonObject> base_pts,base_rts;
    QString base_ref;
    bool have_base=false;
    QFileSystemWatcher *watcher=nullptr;
    QTimer *sync_timer=nullptr;
    //(the file as last read or written here: its time and size)
    QDateTime seen_time;
    qint64 seen_size=-1;
    void watch();
    //(the file read: false with WHY when it isn't there or isn't JSON;
    //BYTES its bytes)
    bool read_doc(Doc &d,QByteArray *bytes,QString &why) const;
    void remember(const Doc &d);
    Doc doc() const;
    //(THEIRS merged into what's here, by id against the base: true if
    //anything here changed; what for the log)
    bool merge(const Doc &theirs,QString &what);
    //(the file read again: another's changes merged in, nothing written;
    //only if it's changed since this one last read or wrote it)
    void sync();
    void sync_if_changed();
    //(the file kept as it is before it's written over)
    void back_up(const QByteArray &bytes);

    //Undo: each step what it changed as it was before (each point and
    //route by id, its JSON; empty, it wasn't there), and the reference
    struct UndoStep
    {
        QString text;
        QVector<QPair<QString,QJsonObject>> pts;
        QVector<int> rows;
        QVector<QPair<QString,QJsonObject>> rts;
        bool ref=false;
        QString ref_id;
    };
    QVector<UndoStep> undos;
    void begin_undo(const QString &text,const QStringList &point_ids,const QStringList &route_ids=QStringList(),bool ref=false);
    void drop_undo();
};

//the Points tab: the points as a table (name and note can be edited there;
//a dropped one's position and height too), how far each is from where the
//antenna is now, and Show on the map, Go to, Compare with this (the
//reference), Delete, Export
class PointsTab:public QWidget
{
    Q_OBJECT
public:
    PointsTab(SurveyPoints *points,QWidget *parent=nullptr);
    void update_from(const Snapshot &s);
    //Export...: the dialog (exportdialog.h), the ones chosen or all of them
    void export_points();
    //(for --ui: a point's right click menu, open on its row, its Show in
    //open beside it)
    void show_menu_for(const QString &name);
    //Backups...: points.json's earlier versions, one put back
    void backups_dialog();
signals:
    void show_on_map(int row);
    void go_to(int row);
private:
    SurveyPoints *points;
    QTableWidget *table;
    QLabel *head,*foot,*between;
    QPushButton *show_b,*go_b,*ref_b,*delete_b,*export_b,*undo_b,*backups_b;
    void refresh_ref_b();
    //(the points chosen, in the order they were: Ctrl and click them one by one)
    QStringList picked;
    void track_picks();
    bool filling=false;
    void refill();
    void refresh_from_here();
    void refresh_between();
    void delete_points();
    QList<int> selected_rows() const;
    //(a point's right click menu: show it on the map, go to it, compare with
    //it, its datum actions, delete it)
    QMenu *row_menu(int r);
};

//Mark point: its name, a note and how long to average; then how it's going,
//until the point's marked. Not modal: the map can be looked at meanwhile
//Mark point's word on the fix it would mark: never a wrong fix silently made a survey point
namespace markstate {
//beside the kind, for an RTK fixed position: "HELD 14 DDs" (an LC29H's:
//"HELD"), "HELD 14 DDs · UNCHECKED", "NOT HELD", "RE-CHECKING", with
//" · CARRIED" when it is; empty: not fixed, or a receiver that doesn't say
QString word(const Position &p,const RtkInfo &r);
//(the word's colour: green held and checked, orange the rest)
bool good(const Position &p,const RtkInfo &r);
//what to wait for before marking, a sentence or two (empty: nothing): RTK
//float or code only, fixed but not held, re-checking, held at the known
//place unchecked, carried on, a receiver that doesn't say; the receiver's
//own fix while RTK has no position
QString advice(const Position &p,const RtkInfo &r);
}

class MarkDialog:public QDialog
{
    Q_OBJECT
public:
    MarkDialog(SurveyPoints *points,QWidget *parent=nullptr);
private:
    SurveyPoints *points;
    QLineEdit *name,*note;
    QSpinBox *seconds;
    QDoubleSpinBox *antenna;   //(the antenna's height above the mark: Settings, Survey's by default)
    QLabel *now_label,*status;
    QLabel *advice_label;      //(markstate::advice: what to wait for)
    look::SteadyBar *bar;      //(still: the native Windows bar's glow swept over it)
    QPushButton *mark_b,*finish_b,*cancel_b;
    void refresh();
};

#endif
