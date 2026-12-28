#ifndef GNSS_GUI_MAPTAB_H
#define GNSS_GUI_MAPTAB_H

//The Map tab: the fixes and the track on OpenStreetMap (or Esri's satellite
//imagery, or LINZ Basemaps' aerial photos or topographic maps: tilesources.h,
//where each comes from the sources'), the median of the fixes with its 95% circle, and the survey
//points (the reference, where you know the antenna is, ringed in red). The
//tiles are fetched over the network and kept in a
//disk cache, so places already seen work offline. The track keeps the
//latest fixes the Map settings say (a day's at first: track.h), and draws
//the newest of them up to a budget of points (trackdraw.h).
//Everything is drawn in the map's datum (mapdatum.h: NZGD2000 in New
//Zealand, where the photos and map data are; or ITRF2020 as at today),
//each position converted from its own datum and date once, when it comes
//or when the datum changes, never in a paint. Labels and tooltips keep
//each point's own datum and date.

#include "mapdatum.h"
#include "marks.h"
#include "points.h"
#include "snapshot.h"
#include "tilesources.h"
#include "track.h"
#include "trackdraw.h"

#include <QCache>
#include <QHash>
#include <QImage>
#include <QLabel>
#include <QPixmap>
#include <QSet>
#include <QWidget>

class QNetworkAccessManager;
class QNetworkReply;
class QCheckBox;
class QComboBox;
class QToolButton;
class QMessageBox;

//the track's statistics (the Map tab's side panel, and the RTK tab's): of
//RTK's fixed positions if there are any (the rest are metres out), else of
//the receiver's own; in the map's datum, the reference put in it too
struct TrackStats
{
    int n=0;                   //positions in them (0: none yet)
    int total=0;               //in the track
    bool fixed_only=false;
    double minutes=0;          //the track's
    double lat=qQNaN(),lon=qQNaN(),h_msl=qQNaN();//their median
    double rms_e=qQNaN(),rms_n=qQNaN(),rms_u=qQNaN(),r95=qQNaN();//the spread about it
    int r95_of=0;              //the positions r95 is of: n, or past 100,000 an evenly spaced 100,000 of them
    double speed=qQNaN(),heading=qQNaN();
    //the reference (the survey point the fixes are compared with): its own
    //coordinates and datum (with its epoch: ref_datum "ITRF2020 at ...")
    bool have_ref=false;
    QString ref_name,ref_datum;
    double ref_lat=qQNaN(),ref_lon=qQNaN(),ref_h=qQNaN();
    //(and where it's shown, as the panel shows it: in its own choice of
    //datum, else the default, labelled: "-41.288800000, 174.777000000
    //(NZGD2000)")
    QString ref_shown;
    //(the median's and the reference's heights above sea level in the one
    //system, heights.h's: "16.250 m NZVD2016")
    QString h_sea,ref_h_sea;
    //(the median's latitude and longitude as shown, HTML: degrees, or with
    //NZTM2000 or UTM the default, northing and easting with UTM's zone, as
    //its label (track_datum) names the grid)
    QString med_shown;
    //(the pole taken off the fixes for ref_u: Settings, Survey's antenna height)
    double pole=0;
    double ref_e=qQNaN(),ref_n=qQNaN(),ref_u=qQNaN();//the median from it
    double latest_from_ref=qQNaN();
    //(the datum they're compared in, the map's: "NZGD2000"; and when the
    //fixes and the reference couldn't both be put in it, why)
    QString cmp_datum,cmp_note;
    //(the datum the median and the fixes are in: cmp_datum's name, or the
    //fixes' own "WGS84 at each fix's time, as measured")
    QString track_datum;
};

class MapView:public QWidget
{
    Q_OBJECT
public:
    //(tiles::layers()'s order: map/source keeps the number)
    enum Source {Streets,Satellite,LinzAerial,LinzTopo};
    //(28: half a mm a pixel here, for RTK's fixed positions; past 22 until 2 December)
    static constexpr int min_zoom=1,max_zoom=28;
    explicit MapView(QWidget *parent=nullptr);
    void set_source(Source s);
    Source current_source() const {return source;}
    //(closer in than the layer's tiles go they're magnified: 19, LINZ's
    //aerial 22)
    int tile_max_zoom() const {return tiles::layer(source).max_zoom;}
    //the background's sources again (Settings, PPP's TILES rules, in the
    //products' cache's sources.conf; the built-in ones without), and its
    //attribution's page
    void reload_sources();
    //LINZ Basemaps' API key (Settings, Map): sent in LINZ's header alone,
    //never shown or logged. A new one is tried at once
    void set_basemaps_key(const QString &key);
    //what the map says over the tiles when the background can't be shown:
    //the key it needs (and how to get one), LINZ's refusal, too many asked
    //for; empty when there's nothing to say
    QString tile_note() const;
    //(for tests: the request a tile is asked with, its templates, the
    //attribution drawn, where it is and the page a click on it opens)
    QNetworkRequest tile_request_for(int z,int x,int y,int t=0) const;
    const QStringList &tile_templates() const {return tmpls;}
    QString attribution() const;
    QRectF attribution_rect() const {return attr_rect;}
    QString credit_page() const {return credit;}
    //(the tiles, track and overlays: repainted when they change, not on every
    //fix; the latest position alone is painted over them at the fix rate)
    void refresh() {base_dirty=true;update();}
    void set_track(const Track *track) {pts=track;refresh();}
    //the most points of the track drawn, the newest first (the Map
    //settings'): what drawing the track costs, whatever its length and the
    //zoom (trackdraw.h)
    void set_draw_budget(int points) {draw_budget=qMax(1,points);refresh();}
    int draw_budget_points() const {return draw_budget;}
    //(what the last paint drew of the track)
    const TrackDrawn &track_drawn() const {return drawn;}
    void set_current(bool have,double lat,double lon,double drms,int mode=1,double h_msl=qQNaN());
    //(the latest position's datum, as it was placed: for the tape measure's
    //"here" and its height above the ellipsoid in the map's datum)
    void set_current_placed(const MapDatum::Placed &p) {cur_pl=p;}
    //the RTK base station: its marker (a mast on a triangle, in its kind's
    //brown) and its name, where its antenna is in the map's datum (from the
    //base's own datum at its day: LINZ's NZGD2000, our caster's or
    //--base-datum's; one not known drawn as measured, and said). A click on
    //it, or the mouse resting there, says what it is: its name, where it is
    //in the map's datum and as the base gives it, how far it is from the
    //latest fix, its antenna. The tape measure snaps to it; a right click on
    //it for its menu (context_on_base)
    struct Base
    {
        bool have=false;
        QString name;              //(the mount point, or our own caster's station)
        int id=-1;                 //(its station ID; -1: not known)
        QString antenna;           //(its antenna, 1033's; empty: none named)
        QString datum;             //(as the base gives it: "NZGD2000"; empty: not known)
        double lat=qQNaN(),lon=qQNaN(),h=qQNaN();//(as the base gives them: its antenna reference point)
        double mjd=qQNaN();        //(the date it's placed at: its day's noon, UTC)
        MapDatum::Placed pl;       //(in the map's datum, where it's compared (comparison()): drawn there)
        MapDatum::Placed shown;    //(in the default's datum (display()): its coordinates as shown)
    };
    void set_base(const Base &b);
    const Base &base() const {return base_;}
    //(what it is, for its popup: HTML)
    QString base_html() const;
    //(its point on the screen, where it's drawn; -1,-1 with none)
    QPointF base_screen() const;
    //(for --map-do: a left click on it, as the mouse would)
    void click_base();
    //the input module's own position (an LC29H's own RTK): a diamond in its
    //mode's colour (GGA quality)
    void set_ext(bool have,double lat,double lon,int mode,const QString &name);
    //(each mode's colour: the track's)
    static QColor mode_colour(int mode);
    void set_median(bool show,double lat,double lon,double r95);
    //the PPP tab's solution: a marker and its 1-sigma ellipse (east and
    //north axes; the result has no correlation). A right click on the marker
    //clears it, as does the next run
    //(h: its height above the ellipsoid there, and pl how it got into the
    //map's datum: the tape measure snaps to it as to a survey point)
    void set_ppp(bool have,double lat,double lon,double sigma_e,double sigma_n,const QString &label,
                 double h=qQNaN(),const MapDatum::Placed *pl=nullptr);
    void clear_ppp();
    bool showing_ppp() const {return have_ppp;}
    //(for tests: the tape's points, where they are on the map (in its
    //datum), and what each snapped to: a survey point's name, "here", the
    //PPP result's label, "base NAME" (the RTK base); empty, a place clicked)
    int tape_size() const {return tape.size();}
    QPointF tape_ll(int i) const {return QPointF(tape.at(i).lat,tape.at(i).lon);}
    QString tape_name(int i) const {return tape.at(i).name;}
    //the reference survey point (its id; "": none): ringed in red
    void set_reference(const QString &id);
    void set_follow(bool f);
    void set_show_track(bool s) {show_track=s;refresh();}
    //the route, and the line to the Navigate tab's waypoint, drawn or not
    void set_show_route(bool s) {show_route=s;refresh();}
    void centre_on(double lat,double lon,int zoom=-1);
    //the map on these places, all of them on the screen (as close in as that
    //lets it be, to max_zoom_fit)
    void fit(const QVector<QPointF> &lat_lon,int max_zoom_fit=19);
    void zoom_by(int dz);
    int zoom_level() const {return zoom;}
    //(the map's centre: latitude, longitude)
    QPointF centre() const;
    //the view (its centre and zoom) kept in the settings (map/cx, map/cy,
    //map/zoom): at each change, and at exit. The map opens there again
    void save_view() const;
    //a point dropped on the map: the next click is where it goes
    void start_drop_mode();
    //the survey points (drawn as pins in their mode's colour, their names
    //beside them; one clicked says what it is), and the one to ring
    void set_points(const QVector<SurveyPoint> *p) {survey=p;place_points();}
    //(the points put in the map's datum again: they or the datum changed)
    void place_points();
    //(a point where the map draws it: its latitude and longitude in the
    //datum it's shown in (the default's, or its own choice), and how it got
    //there; and where it's compared (the tape measure, the way to it): in
    //the default's datum, the same place unless it's shown in another)
    QPointF point_ll(int i) const;
    const MapDatum::Placed &point_placed(int i) const;
    QPointF cmp_ll(int i) const;
    const MapDatum::Placed &cmp_placed(int i) const;
    //(its point on the screen, where it's drawn)
    QPointF screen_of(int i) const {return to_screen(point_ll(i).x(),point_ll(i).y());}
    //LINZ's geodetic marks (marks.h): drawn or not, over the track and
    //under the survey points, in the map's datum. Thinned out (the lowest
    //order in each few pixels) until zoomed in, never more drawn than the
    //track's budget; those in bad condition greyed. A click on one says
    //what it is; the tape measure snaps to them
    void set_marks(GeodeticMarks *m) {gm=m;place_marks();}
    void set_show_marks(bool s) {show_marks=s;refresh();}
    bool showing_marks() const {return show_marks;}
    //(their places in the map's datum again: it changed; or the marks did)
    void place_marks() {mark_conv.clear();mark_cmp.clear();refresh();}
    //(a mark where the map draws it, and where it's compared (the default's
    //datum): its latitude and longitude, and how it got there)
    MapDatum::Placed mark_placed(int k,bool for_comparison) const;
    //(its point on the screen: -1,-1 when it isn't drawn)
    QPointF mark_screen(int k) const;
    //(what the last paint drew of them: how many, of how many there)
    int marks_drawn() const {return drawn_marks.size();}
    int marks_there() const {return marks_in_view;}
    //the tape measure, started at a mark
    void tape_from_mark(int k);
    //(a mark ringed: one found by its code, shown; -1: none)
    void set_chosen_mark(int k) {chosen_mark=k;refresh();}
    //(for --map-do: a left click on a mark, as the mouse would)
    void click_mark(const QString &code);
    //(the map's datum, in its corner by the scale: "NZGD2000", or what's
    //drawn as measured and why)
    void set_datum_badge(const QString &t) {if(t!=badge){badge=t;refresh();}}
    QString datum_badge() const {return badge;}
    void set_chosen_point(int i) {chosen=i;refresh();}
    //the Navigate tab's waypoint (-1: none): a dashed line to it from the latest position
    void set_target(int i) {target=i;update();}
    //the route made: its points' rows, and the next one's place in it (those
    //before it done)
    void set_route(const QList<int> &rows,int at) {route_rows=rows;route_at=at;refresh();}
    //the tape measure: clicks on the map make a line, snapping to the survey
    //points, LINZ's marks, the RTK base and the latest position; each
    //part's length is on it,
    //and the total. A double click ends the line there (the part that follows
    //the mouse goes; a click then starts another). Right click (or
    //Backspace) takes the last point off and goes on; Esc ends the tape
    //measure (and clears it)
    void set_measuring(bool on);
    bool measuring() const {return measure_mode;}
    //making a route on the map, like the tape: clicks on survey points add
    //them in turn, one elsewhere drops a new point there and adds it; right
    //click takes the last off (a point dropped for it too), double click (or
    //Enter, or the button) makes it, Esc doesn't (the points dropped for it
    //go). Off: made if it has two points or more
    void set_routing(bool on);
    bool routing() const {return route_mode;}
    //(a point dropped for the route: it's added)
    void route_add(int row,bool dropped_for_it);
    //for --tape: the tape measure, clicked through these places as the
    //mouse would (a survey point's name: its pin's head; here; ppp: the PPP
    //result's marker; base: the RTK base's; mark:CODE a LINZ mark; LAT,LON;
    //undo: a right click; end: a double click where the last click was; ~
    //before one: the mouse moved there)
    void click_through(const QStringList &places);
    //(for --map-do: a left click at a place, as the mouse would; a survey
    //point dragged by its pin's head so its point ends at a place)
    void click_at(double lat,double lon);
    void drag_to(const QString &name,double lat,double lon);
    //(for --map-do's route: a survey point's name (its pin's head), LAT,LON,
    //undo (a right click), end (a double click where the last click was), esc)
    void route_click(const QString &what);
    QSize sizeHint() const override {return QSize(800,600);}
signals:
    void follow_changed(bool f);
    void measuring_changed(bool on);
    //a point dropped where it was clicked (start_drop_mode, or the menu)
    void point_dropped(double lat,double lon);
    //one dropped on the map dragged somewhere else (those measured can't be)
    void point_moved(int i,double lat,double lon);
    //the route being made: a click on the map away from the points (a point
    //to be dropped there and added: route_add), its last point taken off
    //that had been dropped for it (to be deleted), made (its points' rows),
    //or not (the points dropped for it, to be deleted)
    void routing_changed(bool on);
    void route_drop(double lat,double lon);
    //(a LINZ mark clicked while making a route: its copy in the points to
    //be added, route_add)
    void route_mark(int k);
    void route_undrop(const QString &id);
    void route_finished(const QStringList &ids,const QStringList &dropped);
    void route_cancelled(const QStringList &dropped);
    //a right click on a survey point, or on the map somewhere else
    void context_on_point(int i,QPoint global);
    void context_on_map(double lat,double lon,QPoint global);
    //(on a LINZ mark: its index in the marks)
    void context_on_mark(int k,QPoint global);
    //(on the RTK base)
    void context_on_base(QPoint global);
    //(the marks drawn: after a paint that changed how many)
    void marks_painted();
protected:
    void paintEvent(QPaintEvent *) override;
    void mousePressEvent(QMouseEvent *e) override;
    void mouseMoveEvent(QMouseEvent *e) override;
    void mouseReleaseEvent(QMouseEvent *e) override;
    void mouseDoubleClickEvent(QMouseEvent *e) override;
    void wheelEvent(QWheelEvent *e) override;
    void keyPressEvent(QKeyEvent *e) override;
    void leaveEvent(QEvent *e) override;
    void contextMenuEvent(QContextMenuEvent *e) override;
    //(the mouse resting on the RTK base: what it is)
    bool event(QEvent *e) override;
private:
    struct TapePoint
    {
        double lat=0,lon=0;  //(in the map's datum)
        double h_msl=qQNaN();//(snapped to something with a height)
        double h=qQNaN();    //(and above the ellipsoid, in the map's datum)
        QString name;        //what it's snapped to (empty: a place clicked)
        MapDatum::Placed pl; //(how a survey point or the latest position got into the map's datum; a place clicked is in it)
        int mode=0;          //a survey point's or the latest position's mode (4: RTK fixed)
        //(a place clicked, snapped to nothing: no better than the map, so no
        //datum of its own to differ from another's)
        bool clicked=true;
        TapePoint() {pl.in_datum=true;}
    };
    bool measure_mode=false;
    bool tape_done=false;  //(double clicked: the line's finished)
    bool drop_mode=false;
    bool route_mode=false;
    //(the route being made: its points' ids, and those dropped for it: ids,
    //not rows, which move when a point's deleted meanwhile, on another tab or
    //by taking off one that's on it twice; until 2 December Esc could then
    //delete another point than the one dropped)
    QStringList route_new;
    QStringList route_drops;
    int row_of(const QString &id) const;
    void draw_route_making(QPainter &p);
    void cancel_route();
    bool skip_context=false;//(the right click that ended a mode isn't a menu too)
    int drag_point=-1;     //(a dropped point being dragged: where it is now)
    double drag_lat=0,drag_lon=0;
    QPointF drag_grab;     //(the mouse from its point, on the screen)
    QVector<TapePoint> tape;
    bool have_hover=false;
    QPointF hover;
    //(what's under the mouse to snap to: a survey point, the latest
    //position, the PPP result, the RTK base, a LINZ mark drawn)
    bool snap(QPointF at,TapePoint &t) const;
    //(a LINZ mark as the tape's point: where it's compared, its heights)
    TapePoint mark_tape_point(int k) const;
    void draw_tape(QPainter &p);
    struct Want
    {
        int z=0,x=0,y=0;
        QString k;
        double d=0;//from the middle of the screen, in tiles (the nearest asked for first)
    };
    struct Asked
    {
        Want w;
        bool cache_only=false;
        int t=0;   //(the template asked: the next is tried if it fails)
        int src=0; //(the background it's for)
    };
    QNetworkAccessManager *net;
    QString user_agent;
    Source source=Streets;
    //the centre in world pixels at zoom 0 (256 x 256 for the world), and the zoom
    double cx=128,cy=128;
    int zoom=3;
    const Track *pts=nullptr;
    int draw_budget=20000;
    TrackPainter track_painter;
    TrackDrawn drawn;
    const QVector<SurveyPoint> *survey=nullptr;
    //(each survey point placed where it's drawn and where it's compared, the
    //same rows: made when the points or the datum change, not in a paint)
    QVector<MapDatum::Placed> placed,cmp;
    QVector<bool> own_datum;   //(shown in a datum of its own choice)
    MapDatum::Placed cur_pl;
    QString badge;
    int chosen=-1;
    int target=-1;
    QList<int> route_rows;
    int route_at=0;
    int point_at(QPointF at) const;
    bool have_cur=false,show_median=false,follow=true,show_track=true,show_route=true;
    double cur_lat=0,cur_lon=0,cur_drms=0,med_lat=0,med_lon=0,med_r95=0;
    double cur_h=qQNaN();
    QString ref_id;
    int cur_mode=1;
    Base base_;
    bool base_chosen=false;    //(clicked: ringed, as a point is)
    //(a place on the screen on the base's marker: within R pixels of its point)
    bool on_base(QPointF at,double r=11) const;
    void draw_base(QPainter &p);
    bool have_ext=false;
    double ext_lat=0,ext_lon=0;
    int ext_mode=0;
    QString ext_name;
    //(the PPP solution, when the PPP tab has put one here: in the map's datum)
    bool have_ppp=false;
    double ppp_lat=0,ppp_lon=0,ppp_se=0,ppp_sn=0;
    double ppp_h=qQNaN();
    MapDatum::Placed ppp_pl;
    QString ppp_label;
    QPoint drag_from,press_at;
    bool dragging=false,dragged=false;
    int wheel_acc=0;
    QCache<QString,QPixmap> tiles;
    //(the tiles, track and overlays, painted only when they change; the latest
    //position, the line to the waypoint and the tape are painted over it at
    //the fix rate, --fix-rate. An image, not a pixmap: the track is drawn
    //into its pixels, between the tiles and the overlays)
    QImage base_cache;
    bool base_dirty=true;
    void paint_tiles(QPainter &p);
    void paint_overlays(QPainter &p);
    void paint_live(QPainter &p);
    QVector<Want> wanted;              //the tiles the last paint needed and hadn't got
    QSet<QString> in_flight;
    QHash<QNetworkReply *,Asked> asked;
    QHash<QString,qint64> failed;      //when (tried again after 30 s)
    //(the background's templates and credit page (the sources'), the
    //tiles' disk cache, LINZ's key; refused by LINZ (nothing asked of it
    //again until the key or the sources change: the copies on disk are
    //shown), or asked to wait (429) until then; what LINZ said)
    QStringList tmpls;
    QString credit;
    tiles::DiskCache *disk=nullptr;
    QString bm_key;
    bool key_refused=false;
    qint64 hold_until=0;
    QString refusal;
    //(the attribution's box, as last drawn: a click there opens the credit page)
    QRectF attr_rect;
    //(the layer needs LINZ's key, and can ask for tiles: has one, not refused)
    bool needs_key() const;
    bool can_ask() const;
    //(LINZ's marks: those drawn by the last paint, with where; their
    //places in the map's datum, made as they're first drawn or compared)
    GeodeticMarks *gm=nullptr;
    bool show_marks=false;
    struct DrawnMark
    {
        int k=0;
        QPointF at;
    };
    QVector<DrawnMark> drawn_marks;
    int marks_in_view=0;
    int chosen_mark=-1;
    bool marks_cut=false;
    mutable QHash<int,MapDatum::Placed> mark_conv,mark_cmp;
    void draw_marks(QPainter &p);
    int mark_at(QPointF at) const;
    QString key(int z,int x,int y) const;
    QPixmap tile(int z,int x,int y,double d);//empty if not here yet (then it's wanted)
    void request(const Want &w,bool cache_only,int t=0);
    void pump();
    void got(QNetworkReply *r);
    void zoom_about(QPointF at,int dz);
    QPointF to_screen(double lat,double lon) const;
    void from_screen(QPointF p,double &lat,double &lon) const;
    double metres_per_pixel() const;
};

class MapTab:public QWidget
{
    Q_OBJECT
public:
    explicit MapTab(QWidget *parent=nullptr);
    void update_from(const Snapshot &s);
    //(the position alone: the latest, and the track a point a second at most;
    //the faster fix messages, --fix-rate)
    void update_position(const Snapshot &s);
    void clear_track();
    //Clear track, asked first (the toolbar's and the panel's): "Clear the
    //track (12,345 fixes over 3.4 h) and its median?", with Export first...
    //(export_requested; then asked again), Clear and Cancel (the default).
    //No question with no track. Its words, and the box unshown (for a picture)
    void ask_clear_track();
    QString clear_question() const;
    QMessageBox *clear_box(QWidget *parent);
    //(every fix the track keeps)
    bool export_track(const QString &file,QString &error) const;
    int points() const {return track.size();}
    const Track &track_points() const {return track;}
    //the Map settings again (after the Settings window): the fixes kept,
    //the points drawn
    void reload_settings();
    const TrackStats &track_stats() const {return st;}
    void set_points(SurveyPoints *p);
    //a survey point: the map there, it ringed
    void show_point(int row);
    //(the PPP tab's result on the map: its marker and 1-sigma ellipse, the
    //map centred there; follow is turned off so it stays in view. Its
    //latitude, longitude and height above the ellipsoid are ITRF2020's at
    //EPOCH (UTC): put in the map's datum. The tape measure snaps to it)
    void show_ppp(double lat,double lon,double sigma_e,double sigma_n,const QString &label,
                  const QDateTime &epoch=QDateTime(),double h=qQNaN());
    void clear_ppp();
    //the Navigate tab's waypoint: the line to it
    void set_target(int row) {view->set_target(row);}
    //the route drawn (empty: none): the one followed, or one to be shown
    //(go: Show the route ticked, the map on all of it, its first point ringed)
    void show_route(const QString &route_id,bool go=false);
    //the route the Navigate tab follows (empty: none): drawn, unless one's
    //shown from the Routes tab, until what's followed changes
    void set_followed_route(const QString &route_id);
    //New on the map (the Routes tab): its route tool
    void start_route() {view->set_routing(true);}
    //for --map-do: "drop LAT,LON" (the drop button, then a click there),
    //"drag NAME LAT,LON", "ref NAME" (the reference: a survey point; "ref -":
    //none), "route
    //NAME LAT,LON ... end" (the route button, then those clicked), "ppp
    //LAT,LON EPOCH [LABEL]" (a PPP result there, ITRF2020 at EPOCH, as the
    //PPP tab's Show on the map), "zoom Z" (the map at that zoom, on the
    //latest position), "at LAT,LON Z" (the map there at that zoom, not
    //following), "marks on|off" (LINZ's marks shown or not), "markclick
    //CODE" (a left click on a mark), "markmenu CODE [copy]" (its right click
    //menu, open), "findcode CODES [ask]" (Find a mark by its code, with
    //those; ask: LINZ's database asked), "addmark CODE" (its copy in the
    //points), "baseclick" (a left click on the RTK base: its popup),
    //"basemenu [copy]" (its right click menu, open; copy: Copy coordinates
    //in open too)
    void act(const QStringList &actions);
    MapView *map_view() const {return view;}
signals:
    void stats_changed();
    void mark_requested();
    //(for the log)
    void note(const QString &text);
    //a point's menu: Go to it (on the Navigate tab)
    void go_to(int row);
    //a route made on the map (the Navigate tab to follow it)
    void route_made(const QString &route_id);
    //(Clear track's Export first...: the track's export, File's)
    void export_requested();
    //(the key's Settings, Datums, after LINZ's files couldn't be fetched)
    void datums_requested();
private:
    MapView *view;
    QComboBox *source;
    QCheckBox *follow,*median,*show_track,*show_route_b;
    QToolButton *tape_button,*route_button;
    void point_menu(int i,QPoint global);
    QMenu *make_point_menu(int i);
    //the RTK base's menu: save it as a survey point (kind RTK base, its
    //datum and date kept), go to it (the Navigate tab: saved first), copy
    //its coordinates (as the base gives them, and in each datum)
    void base_menu(QPoint global);
    QMenu *make_base_menu();
    //(the base as a survey point, as Save as a survey point keeps it; and
    //its row in the points: the one there already, else added)
    SurveyPoint base_as_point() const;
    int base_point();
    //LINZ's geodetic marks: shown or not, what's drawn of them, a mark's
    //menu (measure from it, compare the fixes with it, go to it, copy its
    //coordinates in a datum, add it to the points, LINZ's record and page),
    //and Find a mark by its code
    QCheckBox *marks_b=nullptr;
    QLabel *marks_note=nullptr;
    void set_marks_shown(bool on);
    void refresh_marks_note();
    void mark_menu(int k,QPoint global);
    QMenu *make_mark_menu(int k);
    //(the mark's copy in the points: the one there, else added; its row)
    int linz_point(const GeodeticMark &m);
    //(a mark on the map: centred, ringed; the overlay turned on)
    void show_mark(const GeodeticMark &m);
    void find_mark(const QString &codes=QString(),bool ask=false);
    QPointer<MarkCodeDialog> finder;
    void map_menu(double lat,double lon,QPoint global);
    void type_dropped(int i);
    QLabel *stats=nullptr,*rtk_box=nullptr,*key=nullptr;
    bool rtk_seen=false;
    SurveyPoints *survey=nullptr;
    QString shown_route,followed_route;
    void redraw_route();
    TrackStats st;
    Track track;
    bool centred=false;
    bool r95_sampled=false;     //(the key's 95% circle: of a sample of the fixes)
    double speed=qQNaN(),heading=qQNaN();
    void refresh_stats();
    void refresh_key();
    //the map's datum (MapDatum::shared()): each position placed in it as it
    //comes, and everything again when it changes
    MapDatum *datum=nullptr;
    //(the latest position as measured, and placed; the last one the track
    //took, as measured: the receiver sends a fix again for up to 2 s, and
    //placed at the next second's time it would differ by nanometres)
    Position last_pos;
    MapDatum::Placed last_placed;
    bool have_last_added=false;
    double last_added[3]={0,0,0};
    //(the base's and the module's positions, and the PPP result, as
    //measured, to place again)
    struct Measured
    {
        bool have=false;
        double lat=qQNaN(),lon=qQNaN(),h=qQNaN();
        QString datum,name,utc;
        int mode=0;
        QString antenna;   //(the base's: its 1033's; empty: none named)
        int id=-1;         //(the base's station ID)
    };
    Measured base_m,ext_m;
    struct PppShown
    {
        bool have=false;
        double lat=0,lon=0,h=qQNaN(),se=0,sn=0;
        QDateTime epoch;
        QString label;
    } ppp_m;
    void place_base_ext();
    void place_ppp(bool centre);
    //(all of it placed again: the datum or the model changed)
    void reconvert();
    void refresh_badge();
    //Type a point...: one dropped at a place typed (and its height)
    void type_point();
};

#endif
