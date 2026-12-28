#ifndef GNSS_GUI_PPPTAB_H
#define GNSS_GUI_PPPTAB_H

//The PPP tab: the pictures on the left, what is chosen and read on the
//right, as the Sky and Map tabs (the user, 29 Dec 2026). Left
//(pppseriesview.h): every processed day's east, north and up against the
//date, and under it the chosen day's own plot (its 1-sigma error ellipse
//against the reference survey point) and a table of the days. Right: the
//Days list (the daily RINEX files, their results on disk) with Process and
//Stop, above a panel that scrolls: the run (a line: the step it is at;
//Details opens the steps gnss_ppp reports with --progress and its console),
//shown only while one goes and after it while its day is the one chosen
//(10 Dec 2026, the user: "only needed when actually running"; a failed
//run's comes back on its day), the day's Result with Show on map and Save
//as survey point, and the Combined position of all the days. The settings
//themselves are the Settings window's PPP page. The process is detached
//like the receiver's: it goes on if the GUI is closed.

#include "pppdelete.h"
#include "pppjob.h"
#include "pppseries.h"
#include "points.h"
#include "receiverprocess.h"

#include <QDate>
#include <QHash>
#include <QPair>
#include <QPoint>
#include <QSet>
#include <QStringList>
#include <QVector>
#include <QWidget>

class QAction;
class QGridLayout;
class QGroupBox;
class QLabel;
class QLineEdit;
class QListWidget;
class QMenu;
class QPlainTextEdit;
class QProcess;
class QPushButton;
class QScrollArea;
class QTimer;
class QToolButton;
class QVBoxLayout;
class QShowEvent;
class QSplitter;
class PppPlot;
class PppSeriesView;
class SideBySide;
class StepRow;
class DailyFilesNote;
namespace look {class SteadyBar;}

class PppTab:public QWidget
{
    Q_OBJECT
public:
    //(points: the reference survey point, and Save as survey point)
    explicit PppTab(SurveyPoints *points,QWidget *parent=nullptr);
    //(the background check and a reference's move stopped first, their
    //signals gone: see the .cpp)
    ~PppTab() override;
    //(the Settings window saved: the summary, the station's days and the
    //cache are read again)
    void reload_settings();
    //(NAME is this tab's: "Days" or "Time series", the two pages it had
    //until 29 Dec 2026, for --tab)
    bool show_page(const QString &name);
    //(tests: the left side)
    PppSeriesView *series_view() const {return series;}
signals:
    //(the result's place (H above the ellipsoid) and its east/north
    //1-sigmas, for the Map tab: its ITRF2020 at EPOCH (UTC), which the map
    //puts in its own datum)
    void show_on_map(double lat,double lon,double h,double sigma_e,double sigma_n,const QString &label,const QDateTime &epoch);
    //(a run has started: the map's old PPP marker goes)
    void run_started();
    //(the daily files' note's Turn them on...: the PPP page, the box ticked)
    void daily_files_requested();
    //(a result the map's PPP marker came from deleted: the marker goes)
    void map_result_deleted();
protected:
    void showEvent(QShowEvent *e) override;
    //(the Days list's Delete key: Delete day...; the Result list's: Delete
    //result...)
    bool eventFilter(QObject *o,QEvent *e) override;
private:
    struct DayInfo
    {
        QString name;
        QDate day;
        int interval=-1;
        int epochs=-1;
        double hours=-1;
        bool today=false;
        pppjob::DayState state=pppjob::DayState::NotYet;
        pppjob::Result result;
        pppjob::Tier tier=pppjob::Tier::None; //(the best result's product tier)
        //(the data's last epoch: the result's, else the file's own, else the
        //day's end; and whether the result's near-real-time run observes it)
        QDateTime data_end;
        bool fully_observed=true;
        //(the file's own last epoch, when it can be read: a plain .rnx)
        QDateTime file_end;
        //(a better tier the background check found, the fully observed
        //near-real-time run out, as the Days list marks them)
        pppjob::Tier found=pppjob::Tier::None;
        bool full_out=false;
        //(what the best result was made without, pppseries::missing_parts)
        QStringList missing;
        QString error;
        QDateTime when;
        //(all of the day's results, ranked the best first by the panel's
        //rule (pppjob::day_results): the Result panel's list, and the best
        //one the Days list's; and too little data to process, under
        //pppjob::min_ppp_hours: said in the Days list, never processed by
        //itself, and Process says why)
        QVector<pppjob::DayResult> results;
        bool too_little=false;
        //(the products of results the user deleted from the Result list,
        //those not on disk again (pppdelete::still_deleted): the automatic
        //processing runs the day only with newer ones)
        QVector<pppdelete::DeletedRun> deleted;
    };
    SurveyPoints *points;
    ReceiverProcess proc;
    //(the left side and the panel on the right, a divider between; the
    //right's days above what scrolls: the run, the result, the combined
    //position. Both dividers where the user left them (ppp_tab/split, side))
    PppSeriesView *series=nullptr;
    QSplitter *split=nullptr,*side=nullptr;
    QScrollArea *panel_scroll=nullptr;
    //(the run's box: shown while a run goes, then while its day is the one
    //chosen (run_box_on, until another day is chosen: a failed run's stays
    //on, so it's shown again on its day); its day by name, and how the run
    //ended, when, and why a failed one did)
    QGroupBox *run_box=nullptr;
    bool run_box_on=false;
    QString run_box_name;
    bool run_automatic=false;      //the app started it, not the user
    enum class RunEnd {Going,Wrote,Kept,Failed,Stopped};
    RunEnd run_end=RunEnd::Going;
    QString run_end_why;
    QDateTime run_end_at;
    //(the Days list being filled again: its passing changes of the current
    //row aren't choices)
    bool days_rebuilding=false;
    //(shown or hidden as the rule says, its title the run's day)
    void update_run_box();
    //(a run of DAY the user asked for that couldn't start: said in the run's
    //box, as a failed run)
    void run_could_not_start(const QString &day_name,const QString &why);
    QLineEdit *station;
    QListWidget *day_list;
    QLabel *days_hint;
    QPushButton *process_b;
    QLabel *settings_summary;
    QLabel *run_state;
    //(Stop: the run and its downloads ended; stop_asked until it's seen to
    //end, and the automatic re-processing held until auto_hold_ms after)
    QPushButton *stop_b=nullptr;
    bool stop_asked=false;
    qint64 auto_hold_ms=0;
    QVector<StepRow*> step_rows;
    QToolButton *details_b;
    look::SteadyBar *run_bar=nullptr;
    //(the step under way, for the run's line)
    QString step_now() const;
    QPlainTextEdit *log_edit;
    //(res_solution: why there's no result, when there's none; with one, what
    //the position is of (res_frame, the table's corner))
    QLabel *res_solution,*res_frame,*res_lat,*res_lon,*res_height,*res_sigma;
    QLabel *res_sigma_name;    //(its name; both say in a tooltip what the 1 sigma is)
    //(the products' row, its tooltip the run and the files used: hidden while
    //the heading names the best's run; res_sats the satellites per system
    //and the inter-system biases, one line)
    QLabel *res_data,*res_products,*res_products_name,*res_ref,*res_sats,*res_status;
    QLabel *res_ambiguities;   //(fixed or float, with the counts, when the run fixed ambiguities)
    //(side by side when it's wide enough, else one above the other: the
    //heading and the best's line, the buttons and the file)
    SideBySide *head_pair=nullptr,*foot_pair=nullptr;
    //(the position side by side: ITRF2020 at the day's epoch, its own
    //frame, and the default datum (Settings, Map), with the height above
    //sea level; what's left out and why. Until 8 Dec 2026 the second was
    //always NZGD2000, the Datums page's switches choosing the columns)
    QLabel *res_itrf_head,*res_def_head,*res_def_lat,*res_def_lon,*res_def_height;
    QLabel *res_lat_name,*res_lon_name;
    QLabel *res_msl_name,*res_msl,*res_datum_note;
    QLabel *res_earlier;
    //(the day's results, all of them, the best marked: "Results for Tue 8
    //Dec 2026 (day 342)", the list, and a note for a day still being
    //written, too little data, or a best that is all on predicted products)
    //(its heading, a fold like Details: unfolded (results_open), all of the
    //day's results; folded, the best alone, and the count beside it)
    QToolButton *earlier_title;
    //(beside the heading: folded, the best's line ("★ Best of 2: Wuhan
    //near-real-time, the 8 Dec 00:00 UTC run (...)", all of its list row in
    //the tooltip), the list not shown: the panel is the best; unfolded, how
    //many there are. A click shows the rest, or only the best)
    QLabel *results_count=nullptr;
    bool results_open=false;
    //(the best's words for the folded heading: "★ Best" or "★ Best so far",
    //its products and run, and its tooltip)
    QString best_head,best_products,best_tip;
    //(folded with results: the heading names the best's run, so the
    //Products row doesn't)
    bool heading_names_best=false;
    void set_results_open(bool open);
    //(the rows shown, the list's height, the count and what can be chosen,
    //as the fold says)
    void apply_results_fold();
    //(the Products row: hidden while the heading names the run shown)
    void update_products_row();
    //(the list as tall as its rows shown, as they wrap at its width; again
    //when its width changes)
    void fit_results_list();
    int fitted_list_w=-1;
    QListWidget *earlier_list;
    QLabel *res_day_note;
    //(the results deleted here, one line: how many, and that the automatic
    //processing won't make them again; the runs and the rule in its tooltip,
    //and in a note under it that its arrow or "details" folds, as the
    //heading folds the list (10 Dec 2026: "details" showed the tooltip,
    //which Windows doesn't keep); kept open or folded (deleted_open))
    QWidget *deleted_row=nullptr,*deleted_box=nullptr;
    QToolButton *deleted_fold=nullptr;
    QLabel *res_deleted=nullptr,*res_deleted_more=nullptr;
    bool deleted_open=false;
    QString deleted_base,deleted_more;
    void set_deleted_open(bool open);
    void apply_deleted_fold();
    PppPlot *plot;
    QPushButton *map_b,*point_b;
    //(the Result box's table: its columns as wide as their widest line when
    //there's room for all three (10 Dec 2026, the user: a heading "seems to
    //split on new line"), else free to wrap)
    QGroupBox *result_box=nullptr;
    QWidget *res_table=nullptr;
    QGridLayout *res_grid=nullptr;
    struct TableWidths {int col[3]={0,0,0};int all=0;};
    TableWidths table_widths() const;
    void set_table_columns(bool wide,const TableWidths &w);
    bool fit_pending=false;
    void fit_table();
    void schedule_fit_table();

    pppjob::Settings ppp;
    //(an ITRF2020 or WGS84 reference moved to the result's epoch by
    //gnss_datum, one at a time, each answer kept by the reference, epochs
    //and cache)
    QProcess *move_proc=nullptr;
    QTimer *move_kill=nullptr;
    QString move_key;
    QHash<QString,pppjob::MovedReference> moved_refs;
    QVector<DayInfo> infos;
    QHash<QString,QPair<qint64,int>> epoch_cache;
    //(each plain daily file's epochs kept on disk too, by its size and time,
    //so a start doesn't read every day's file again: epochs_of)
    struct EpochEntry
    {
        qint64 size=0,mtime=0;
        int epochs=-1;
    };
    QHash<QString,EpochEntry> epoch_index;
    bool epoch_index_loaded=false,epoch_index_dirty=false;
    void save_epoch_index();
    //(the log: bytes read, and a line waiting for its end)
    qint64 shown=0;
    QByteArray log_pending;
    int step_seq=0;
    //(the last "trying again in N s" of the human log, for a busy @step that
    //doesn't carry its own retry: the product tier's)
    int last_retry=-1;
    //(a download's last seen bytes and its known finished size, by part file)
    QHash<QString,qint64> last_parts,known_part_sizes;
    QString last_out;
    QDate last_day;
    //(a day's last run that failed and wrote nothing, and why, shown where
    //its result would be until a run writes one)
    QHash<QDate,QString> run_failures;
    //(the last run's day (its file's name) and what gnss_ppp said of its
    //inputs (9 Dec 2026): kept (nothing had changed since the result made at
    //kept_when: not read or solved again, which the run state says until the
    //next run, with "Process again anyway"), or why it computed (run_why,
    //said while it runs))
    QString run_name;
    bool run_kept=false;
    QDateTime kept_when;
    QString kept_path,run_why;
    int last_interval=-1;
    bool have_result=false;
    pppjob::Result last_result;
    QString last_file;
    //(an archived result being shown, its label; empty for the best one)
    QString shown_earlier_label;
    //(a better tier the background check found, by the day's file name)
    QHash<QString,pppjob::Tier> upgrade_marks;
    //(a better tier it found partly out (its marker, not all of its set
    //yet), by the day's file name)
    QHash<QString,pppjob::PartlyOut> partly_marks;
    //(the near-real-time run observing all of a day's data, out while the
    //day's result is on an earlier run: its marker file, by the day's name)
    QHash<QString,QString> full_marks;
    //(a plain file's last epoch, by its size, as epoch_cache)
    QHash<QString,QPair<qint64,QDateTime>> last_epoch_cache;
    //(each day's last answer from the background check, by its file's name:
    //the products a run of it would use now, for the deleted results' rule)
    QHash<QString,pppjob::CheckAnswer> check_answers;
    //(the background product checks: one process at a time, a day's answer
    //each; over the network at most hourly (the last look's time is kept in
    //the settings, so a restart doesn't look again), else from the markers
    //an earlier look fetched)
    QProcess *check_proc=nullptr;
    QTimer *check_kill=nullptr;
    QTimer *check_timer=nullptr;
    QVector<QPair<QString,QDate>> check_queue;
    QString check_name;
    bool check_active=false;
    bool check_expired=false;
    bool check_network=false;
    //(a look that was due while a run went (0 none, 1 from the cache, 2 over
    //the network): it starts when the run ends)
    int check_pending=0;
    //(the automatic re-processing: the day being processed again, the tier
    //it is for, and the runs that didn't reach it this session, by day and
    //tier: a day is tried at most auto_tries times a tier, then left to the
    //user's Process)
    QString auto_day;
    pppjob::Tier auto_tier=pppjob::Tier::None;
    bool auto_full=false;           //(the automatic run is for the fully observed run)
    QHash<QString,int> auto_failures;
    //(a day processed again for what it was made without (pppseries::
    //pick_rerun's repairs): the reason, and the tries this session by day
    //and when the last was)
    pppseries::Why auto_why=pppseries::Why::None;
    QHash<QString,int> repair_tries;
    QHash<QString,qint64> repair_last_ms;
    //(a day processed again for its own 1 sigma (one from before 8 Dec
    //2026): the tries this session by day, and when the last such run of any
    //day started: one an hour)
    QHash<QString,int> sigma_tries;
    qint64 sigma_last_ms=0;
    //(the code biases' sets: CACHE/sources.conf's BIA rules, else the
    //built-in list's)
    QSet<QString> bia_sets() const;
    //(Settings, PPP's opt-in: each day processed by itself once its GPS day
    //is over (pppauto.h). The day being so processed, the tries this
    //session by day, and the look every minute)
    QString auto_new_day;
    QHash<QString,int> auto_new_tries;
    QTimer *auto_new_timer=nullptr;
    void start_auto_process();
    //(the receiver's daily files off: said, with Turn them on...)
    DailyFilesNote *daily_note=nullptr;

    const DayInfo *selected_info() const;
    QString selected_name() const;
    QString cache_dir() const;
    void refresh_days();
    void day_selected();
    //(the day of the daily file NAME chosen in the list; false: not in it)
    bool choose_day(const QString &name);
    void update_buttons();
    void update_run_state();
    void save_settings();
    int epochs_of(const QString &file,qint64 size);
    QToolButton *browse(QLineEdit *edit,const QString &title);
    QLabel *value_row(QGridLayout *g,const QString &name,int row);
    //(the log's new bytes, at the end of the console; all: from its start)
    void show_new_output(bool all=false);
    void handle_line(const QString &line);
    void apply_step(const pppjob::Step &s);
    void reset_steps();
    StepRow *step_for(const QString &kind);
    void note(const QString &text);
    void process();
    //(the run state's "Process again anyway": the day a run kept, computed
    //with --force)
    void process_again();
    void stop_run();
    //(FORCE: gnss_ppp --force, computed even when a result of the day has
    //the same inputs)
    bool start_run(const DayInfo &d,bool automatic=false,bool force=false);
    void process_finished();
    void tick();
    void poll_parts();
    void first_product_check();
    bool network_check_due() const;
    void schedule_network_check();
    void start_product_check(bool network);
    void stop_product_check();
    void run_next_check();
    void check_finished();
    void check_timeout();
    void start_auto_upgrade();
    void show_selected_result();
    void show_archived_result();
    void fill_results(const DayInfo *d);
    //(the note above a day's results: being written, too little data, an
    //all-predicted best)
    QString day_note(const DayInfo &d) const;
    //(the line on the results deleted here, empty when none; TIP: the runs
    //and the rule on a line; MORE: the same for the note under it, a run a
    //line)
    QString deleted_line(const DayInfo &d,QString *tip,QString *more=nullptr) const;
    //(the status line's text, beside the buttons when it fits)
    void set_status(const QString &text,const QString &tip=QString());
    void clear_result(const QString &why);
    void render(const pppjob::Result &r,const QString &file);
    void render_reference(const pppjob::Result &r);
    //(gnss_datum started on a reference's move; empty, else why it can't be)
    QString start_reference_move(const pppjob::Reference &ref,const pppjob::Comparison &c,const QString &key);
    void reference_move_finished();
    void show_systems(const pppjob::Result &r);
    void map_point();
    void save_point();
    //(Delete day...: the days chosen in the Days list, their observations,
    //results and products (pppdelete.h), to the Recycle Bin once confirmed;
    //never the day a run is processing)
    void delete_days();
    //(the Result list's deletes (9 Dec 2026): the results chosen, every one
    //but the best, or those on too little data; confirmed, to the Recycle
    //Bin, the day's best chosen again (pppdelete::remove_results) and the
    //deleted ones' products remembered for the day)
    enum class ResultsWhich {Chosen,AllButBest,TooShort};
    void delete_results(ResultsWhich which);
    //(the day gnss_ppp is processing now, this window's or another's;
    //invalid when none is)
    QDate processing_day() const;
    //(why D's results can't be deleted now (the day being processed); empty
    //when they can)
    QString results_block(const DayInfo &d) const;
    //(the Result list's actions' words and whether each can be done for the
    //day chosen now)
    void update_result_actions();
    //(an automatic run of D would use products no newer than a result the
    //user deleted: the check's answer for the day, else its newest products
    //among those left; held then, for every automatic reason)
    bool deleted_hold(const DayInfo &d) const;
    //(the days the automatic processing passed over for that, said once a
    //session in the log)
    QSet<QString> hold_noted;
    void note_hold(const DayInfo &d,const QString &what);
    //(what the map's PPP marker is of: a day's result (map_day, its file
    //map_file), or the Time series' combined position (map_all: every
    //day's))
    QDate map_day;
    QString map_file;
    bool map_all=false;
public:
    //(tests: the Days list's Delete day... action; the Result list's three)
    QAction *delete_action() const {return delete_act;}
    QAction *delete_results_action() const {return del_results_act;}
    QAction *keep_best_action() const {return keep_best_act;}
    QAction *delete_short_action() const {return del_short_act;}
    //(tests: the Run panel's state line, with its "Process again anyway"
    //link after a kept run; the console)
    QLabel *run_state_label() const {return run_state;}
    QPlainTextEdit *console() const {return log_edit;}
    //(tests: the run's box and Stop)
    QGroupBox *run_panel() const {return run_box;}
    QPushButton *stop_button() const {return stop_b;}
    QWidget *plot_widget() const;
    //(the Result list's right click menu, open at AT (global; the list's
    //middle when null) without waiting: for its picture. It goes when closed)
    QMenu *show_results_menu(const QPoint &at=QPoint());
private:
    QAction *delete_act=nullptr;
    QAction *del_results_act=nullptr,*keep_best_act=nullptr,*del_short_act=nullptr;
    //(a line at the menu's top, disabled, saying why nothing can go now)
    QAction *results_block_act=nullptr;
};

#endif
