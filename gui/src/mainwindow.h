#ifndef GNSS_GUI_MAINWINDOW_H
#define GNSS_GUI_MAINWINDOW_H

#include "receiverlink.h"
#include "settingsdialog.h"
#include "receiverprocess.h"

#include <QImage>
#include <functional>
#include <QMainWindow>
#include <QPointer>

class QAction;
class QProgressDialog;
class QTabWidget;
class AntexFetch;
class DatumFetch;
class StatusPanel;
class SatelliteTable;
class LogView;
class SkyTab;
class MapTab;
class PlotsTab;
class StateTab;
class RtkTab;
class PppTab;
class PointsTab;
class SurveyPoints;
class MarkDialog;
class NavTab;
class RoutesPanel;
class SkyCards;
namespace diag {struct Inputs;}

class MainWindow:public QMainWindow
{
    Q_OBJECT
public:
    MainWindow(const QString &host,quint16 port,QWidget *parent=nullptr);
    ~MainWindow() override;
    //for --tab: show the tab with this name ("sky", "satellites", ...)
    bool show_tab(const QString &name);
    QStringList tab_names() const;
    //(for --shots: the size a tab's page has, the window less its menu bar,
    //toolbar, tabs and status bar)
    QSize page_size() const;
    void select_sat(const QString &id);
    //for --export: save the map's track (GPX, KML or CSV by the name)
    bool save_track(const QString &file,QString &error) const;
    //for --start: start the receiver with the settings
    void start_receiver();
    //for --screenshot and --shots: nothing's asked on closing, a
    //receiver started from here is stopped, and LINZ's datum files aren't
    //downloaded by themselves
    void set_unattended(bool u);
    //for --shots: a picture of each page of the Settings window, and of About
    void shoot_settings(const QString &dir);
    //for --settings-shot: a picture of a page of the Settings window (by its
    //name, --settings-page: input ... ppp, map, datums; the PPP page if it's
    //none), WAIT_S seconds after it's shown (a page that fills itself in),
    //after ACTIONS' "click TEXT" (--ui's) on its buttons
    void shoot_settings_page(const QString &file,const QSize &size,const QString &page=QString(),double wait_s=0,
                             const QStringList &actions=QStringList());
    //(the survey points, for Settings' positions)
    QVector<SettingsDialog::Place> places() const;
    //(the Base station's survey point by its id: ReceiverSettings::point_lookup)
    bool base_point(const QString &id,ReceiverSettings::BasePoint &out) const;
    void take_old_pin();
    void shoot_about(const QString &dir);
    void shoot_mark(const QString &dir);
    //(the reference to the Plots tab again: its place and the pole)
    std::function<void()> reference_to_plots;
    //(--dialog-shot: a dialog's picture, "type-point", "type-point-map", "export",
    //"diagnostic" (its Report page; "diagnostic@NAME" with that file shown)
    //or "diagnostic-selftest", at SIZE)
    void shoot_dialog(const QString &which,const QString &file,const QSize &size=QSize());
    //(Help, Save a diagnostic report...: the report and the self-test)
    void diagnostic_report();
    //(--diagnostic FILE: the report saved as its window's Save... saves it,
    //its self-test without the caster, the positions rounded unless EXACT;
    //what's in it said on stderr)
    bool save_diagnostic(const QString &file,bool exact,QString &error);
    //for --mark: mark a survey point now (averaged over the seconds last
    //asked for), as Mark point does
    void mark_point_now(const QString &name);
    //for --tape: the Map tab's tape measure through these places
    void tape_through(const QStringList &places);
    //for --map-do: MapTab::act
    void map_do(const QStringList &actions);
    //for --ui: on the tab shown, "tab NAME", "select N:TEXT" (the Nth list's
    //first item starting so), "dblclick N:TEXT", "click TEXT" (a button;
    //"click A>B": then B in the window it opens), "pick NAME" (a table's
    //row), "menu NAME" (the Points tab's right click menu on a point, its
    //Show in open), "menubar NAME" (a menu of the menu bar open: "menubar
    //View"); what each list holds then is printed
    void ui_do(const QStringList &actions);
    //for --export-points: save the survey points (CSV, GPX or KML by the name)
    bool save_points(const QString &file,QString &error) const;
    //(a picture of W with the menus and lists open over it, as the screen
    //shows them: grab() is the window alone. Menus before their submenus)
    static QImage grab_with_popups(QWidget *w);

protected:
    void closeEvent(QCloseEvent *e) override;
    //(a click on the status bar: the Sky tab's Getting a fix, for a while)
    bool eventFilter(QObject *o,QEvent *e) override;

private:
    //the cards over the Sky tab's plot (cards.h): Get started while no
    //receiver runs, Getting a fix while one gets there
    SkyCards *sky_cards=nullptr;
    ReceiverLink link;
    Snapshot last_snapshot;  //(the last whole one, for the fix messages in between)
    bool have_snapshot=false;
    qint64 last_heard_ms=0;  //(when a snapshot or fix last came: set_quiet)
    ReceiverProcess proc;
    QTabWidget *tabs;
    StatusPanel *status;
    SatelliteTable *table;
    LogView *log;
    SkyTab *sky;
    MapTab *map;
    PlotsTab *plots;
    StateTab *state_tab;
    RtkTab *rtk_tab;
    PppTab *ppp_tab;
    NavTab *nav;
    RoutesPanel *routes_tab;
    PointsTab *points_tab;
    SurveyPoints *points;
    QPointer<MarkDialog> mark_dlg;
    qint64 live_state_ms=0;//(when the receiver last sent its state; else it's read from the folder)
    void show_folder_state();
    QAction *start_act=nullptr,*stop_act=nullptr,*restart_act=nullptr;
    bool unattended=false;
    bool stopping=false,restart_after_stop=false,seen_since_start=false;
    QVector<qint64> auto_restarts;//(when the receiver was started again after stopping by itself)
    QString running_build,running_git;//(the connected receiver's, from its hello; empty if it doesn't say)
    QString running_args;//(its command line, from its hello)
    //(the serial ports this GUI's receiver uses: Find devices leaves them alone)
    QStringList ports_in_use() const;
    //RTK's base antenna calibration (antexfetch.h): the IGS antenna file
    //fetched before a receiver with RTK starts, when it isn't in the cache
    //(the start waits for it, a short while at most); the receiver
    //connected runs RTK without it (its hello's arguments have no --antex):
    //said in the RTK tab, the tooltips and once in the log
    QPointer<AntexFetch> antex_fetch;
    //(LINZ's datum files fetched by themselves when the default datum needs
    //them: datumfetch.h)
    DatumFetch *datum_fetch=nullptr;
    QPointer<QProgressDialog> antex_dialog;
    bool antex_skip=false,antex_missing=false,antex_warned=false;
    void fetch_antex_then_start(const QString &cache);
    QString where() const;
    void make_actions();
    void update_actions();
    void choose_receiver();
    void stop_receiver();
    void stop_now();
    void restart_receiver();
    //(page: the Settings window's page to show, -1 the last one; daily_files:
    //the PPP page with its daily files ticked, the PPP tab's Turn them on)
    void open_settings(int page=-1,bool daily_files=false);
    void mark_point();
    void export_points();
    void about();
    QString about_html();
    void export_track();
    //(what the diagnostic report takes from the window: the Log tab's lines,
    //the receiver's hello and last snapshots, the survey points' places)
    diag::Inputs diagnostic_inputs() const;
};

#endif
