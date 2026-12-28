#ifndef GNSS_GUI_PPPJOB_H
#define GNSS_GUI_PPPJOB_H

//A PPP job's rules, without a display: the daily RINEX files in a folder,
//the day in a file's name, the day's cache and its result file, the command
//line gnss_ppp is given, the "@step" progress lines it prints, and the
//CACHE/sources.conf its products come from. The PPP tab does the rest (the
//processes and the screen); this can be tested on its own.
//
//The CLI is the one of the branch finishing it (design "PPP in ITRF" 5.3):
//  gnss_ppp run --obs FILE --cache DIR --set SET [--l5 --bds] --out DIR
//               [--progress] [--sources FILE] [--cache-only]
//               [--keep-superseded]
//  gnss_ppp check --obs FILE --cache DIR --set SET [--sources FILE]
//                 [--cache-only]
//SET is auto, wum-fin, igs-fin, cod-fin, wum-rap, wum-nrt or the IGS/ESA
//tags. --progress adds the machine lines "@step kind=... state=..." among
//the human output; the tab builds its checklist from them and hides them
//from the console. --keep-superseded keeps the products a better set
//superseded (the default removes them). check prints one machine line,
//"@check set=... run=..." (a tier is available) or "@check state=none",
//and exits 0 or 1: the tab's background look for better products (over the
//network at most hourly; --cache-only answers from the markers an earlier
//look fetched and its notes of sets not yet whole). A better tier partly
//out adds "partial=... missing=... checked=..." (parse_check).

#include <QByteArray>
#include <QDate>
#include <QDateTime>
#include <QMap>
#include <QString>
#include <QStringList>
#include <QVector>

#include "../../src/gnss/ppp_limits.h"

class QSettings;

namespace pppjob {

//(the default folders in Documents: the receiver's daily files, and a cache
//of products and results of our own)
QString default_station_dir();
QString default_cache_dir();
//(the results: RESULT_YYYYDDD.json, in the cache's "results" folder)
QString results_dir(const QString &cache);
//(where gnss_ppp looks for the antenna file and the GPT3 grid in the
//products' cache, a run without --antex or --gpt3 (the tab's runs):
//CACHE/antex/igs20.atx and CACHE/gpt3/gpt3_1.grd; empty without a cache)
QString cache_antex(const QString &cache);
QString cache_gpt3(const QString &cache);

//(where the receiver started from the GUI puts a file or folder named
//NAME: as given when it's absolute, else in the home folder, which
//ReceiverProcess starts it in. There's no shell, so "~" isn't the home
//folder but a folder of that name. Cleaned, in the system's separators
//(C:\Users\...); empty for an empty name)
QString receiver_path(const QString &name);
//(the folder the receiver saves its daily RINEX files into: OBS_DAILY,
//the Settings' run/obs_daily as typed, else default_station_dir(); where
//receiver_path puts it)
QString receiver_daily_dir(const QString &obs_daily);
//(two folders the same: absolute_dir's paths, cleaned (a trailing
//separator, "." and ".." aside); on Windows the case and the separators
//aside too. An empty one is never the same)
bool same_dir(const QString &a,const QString &b);

struct DayFile
{
    QString name;
    qint64 bytes=0;
    QDateTime modified;
};
//the .rnx and .rnx.gz files in a folder, newest first (nothing else)
QVector<DayFile> day_files(const QString &folder);

//the day a daily RINEX file is of: from an IGS long name
//(SSSSMRCCC_R_YYYYDDD0000_...) or a short one (ssssDDD0.YYo); false if the
//name doesn't say
bool day_of(const QString &file_name,QDate &day);
//the observations' interval (s) from an IGS long name's _30S_ (or _05M_);
//-1 if it doesn't say
int interval_seconds(const QString &file_name);
//how many hours of observations n epochs at that interval are (-1 if the
//interval isn't known)
double hours_used(qint64 epochs,int interval_s);
//the epochs in a plain RINEX 3 observation file (lines starting '>'), or -1
//when it can't be read or is gzipped (the GUI doesn't unzip it)
int count_epochs(const QString &file);

//(SET: auto, wum-fin, igs-fin, ...; the fetch downloads the day's products
//into CACHE/YYYY/DDD)
QStringList fetch_args(const QDate &day,const QString &cache,const QString &set);
//(run one day: OBS, the products in CACHE, RESULT_YYYYDDD.json in OUT.
//L5 and BDS are separate (--l5, --bds: the day's own signals decide);
//SOURCES and CACHE_ONLY are passed when given; ANTENNA ("TYPE RADOME") and
//ARP_HEIGHT (m) when set; MASK (degrees) when not the default 10;
//KEEP_SUPERSEDED keeps the products a better tier superseded; AR fixes the
//ambiguities when the products allow it (--ar; false says --ar off, since
//gnss_ppp's own default is on); PREDICTED_HOURS, the hours of a
//near-real-time run's predicted part used past its observed end
//(--predicted-hours, when not gnss_ppp's own default); FORCE computes even
//when a result of the day has the same inputs (--force: "Process again
//anyway"; without it gnss_ppp keeps such a result, 9 Dec 2026))
QStringList run_args(const QString &obs,const QString &cache,const QString &out,
                     const QString &set,bool l5,bool bds,
                     const QString &sources=QString(),bool cache_only=false,
                     const QString &antenna=QString(),double arp_height=qQNaN(),
                     double mask=10.0,bool keep_superseded=false,bool ar=true,
                     double predicted_hours=gnss::ppp_nrt_predicted_hours_default,
                     bool force=false);

//(one day's product check: the same cache, set and sources as its run;
//CACHE_ONLY asks only the markers an earlier check fetched (no network))
QStringList check_args(const QString &obs,const QString &cache,const QString &set,
                       const QString &sources=QString(),bool cache_only=false);

//(the PPP tab's and the Settings window's settings, in the GUI's [ppp]
//group: the daily RINEX folder, the products' set and cache, the signals,
//the antenna and the mask; the tab's run reads what the Settings window
//saved)
struct Settings
{
    QString station_dir;           //(the daily RINEX files' folder PPP processes: the receiver's when station_same)
    bool station_same=true;        //(process the folder the receiver saves its daily files into; off: station_dir, a folder of its own)
    QString cache_dir;
    QString set="auto";
    bool cache_only=false;
    QString signals_mode="auto";        //auto (the file's header), lc29h (L5 and BeiDou) or gps
    QString antenna;               //TYPE RADOME; empty: the RINEX header's
    double arp_height=qQNaN();     //m; NaN: the RINEX header's delta H
    double mask=10.0;              //degrees
    bool keep_superseded=false;    //--keep-superseded: keep the products a better tier replaced
    bool auto_upgrade=true;        //process a day again by itself when a better tier is out
    QString ar="auto";             //ambiguity resolution: auto (when the products allow it, the default) or off (--ar off)
    bool auto_process=false;       //process each day by itself once its GPS day has ended (opt-in: pppauto.h)
    //(a near-real-time run's predicted part used for up to this many hours
    //past its observed end (--predicted-hours, 0 to 24; 0: only the observed
    //part). Stored (ppp/predicted_hours) only when it isn't the default, so
    //a later default reaches those who never chose)
    double predicted_hours=gnss::ppp_nrt_predicted_hours_default;
};
//(ST's [ppp] group. station_dir defaults to the receiver's saved daily
//RINEX folder (run/obs_daily), else Documents' gnss_rinex. Before the
//signals choice, the LC29H switch (l5_bds) is honoured: off is GPS only.)
//(The station: with station_same (ppp/station_same, on by default) the
//receiver's daily folder, receiver_daily_dir of run/obs_daily, followed
//as it changes; off, ppp/station_dir. Settings from before the tick have
//it on when their ppp/station_dir is empty or names the receiver's
//folder, else off with that folder: the folder processed is the same as
//before. A stored ppp/station_dir that names the receiver's folder is
//kept as it was written.)
Settings load_settings(QSettings &st);
void save_settings(QSettings &st,const Settings &s);
//(the PPP tab's own choice of the folder, FOLDER as typed or chosen
//there: the receiver's daily folder, or nothing, follows it, as the
//Settings' tick does; any other is a folder of its own. Written to ST;
//S's station_dir and station_same as load_settings now gives them)
void choose_station(QSettings &st,Settings &s,const QString &folder);
//(one line for the tab: "Products: Auto (best available) · cache ... ·
//signals: from the file")
QString settings_summary(const Settings &s);
//("Products kept in FOLDER": the cache, for a tooltip)
QString cache_line(const Settings &s);

//(the signals for a day's file: automatic reads the RINEX 3 header's OBS
//TYPES (--l5 when L5/E5a codes are there, --bds when BeiDou's C2I/C5P
//are); a file whose header can't be read falls back to both, as the tab
//used to. lc29h is both, gps is neither.)
struct SignalFlags
{
    bool l5=true,bds=true;
};
SignalFlags signals_for(const QString &obs_file,const QString &mode);

//where gnss_ppp (or another of src's programs: gnss_datum) is: beside
//jgnss, on the PATH, or in the repository's src/build next to gui/build;
//empty if it isn't found
QString find_program(const QString &name=QStringLiteral("gnss_ppp"));

//(a folder as typed: "~/" and relative paths made absolute)
QString absolute_dir(const QString &path);

//the run's RESULT_YYYYDDD.json (the validation kit's: solution.xyz and
//sigma_enu, and what it can of the rest)
struct Result
{
    double xyz[3]={0,0,0};          //(m, ECEF)
    double sigma_enu[3]={0,0,0};    //(m, at the solution)
    //(what sigma_enu is, solution.sigma_kind: "blocks" (the day's residuals'
    //own effect on the position, in blocks of sigma_block_minutes: gnss_ppp's
    //default from 8 Dec 2026), "larger" (a session of fewer blocks than that
    //needs: the larger of it and the formal sigma times sqrt(k), east, north
    //and up each), "residual k" (the formal sigma times sqrt(k)), "formal";
    //empty for a result from before it was written, whose sigma_scale above
    //1 says "residual k")
    QString sigma_kind;
    double sigma_block_minutes=qQNaN();
    //(the blocks the session had, and the fewest the block sigma is used
    //with alone (gnss_ppp's ppp_min_sigma_blocks, 8): fewer, and the kind is
    //"larger". -1: not said (a result from before 8 Dec 2026 evening, which
    //wrote the count only for the blocks kind))
    int sigma_blocks=-1,sigma_blocks_needed=-1;
    //(the formal sigma times sqrt(k), beside sigma_enu whatever its kind;
    //NaN when the run didn't write it)
    double sigma_k_enu[3]={qQNaN(),qQNaN(),qQNaN()};
    QDate date;
    QString station;
    qint64 n_epochs=0,n_arcs=0,n_arcs_used=0,n_rejected=0;
    QString set;                    //(the products' set: wum-fin, ...)
    QString frame;                  //(arp or apc: the antenna's reference point or phase centre)
    QMap<QString,int> systems;      //(each system's satellites, from extra.system)
    QMap<QString,qint64> system_observations; //(each system's observations, when the run counts them)
    bool have_systems=false;
    QStringList systems_present;    //(extra.systems as names, when it has no counts)
    double sigma0=qQNaN();
    int iterations=0;
    double isb_galileo=qQNaN(),isb_beidou=qQNaN();//(m, the engine's clock less GPS's)
    QString sp3,clk,erp,antex,gpt3; //(the product files used)
    //(the code biases' file when its OSBs were applied, else empty; and
    //whether the run said so at all: results from before extra.bia hadn't)
    QString bia;
    bool bia_said=false,erp_said=false;
    //(what the run was made without, as extra.degraded says it: "no antenna
    //file", "no GPT3 grid"; such a result never replaces a whole one)
    QStringList degraded;
    //(the data's first and last epochs, when the run says them: GPS time, as
    //gnss_ppp writes them (the RINEX file's), kept so for the rules beside
    //the runs' times; shown as UTC through data_utc())
    QDateTime first_epoch,last_epoch;
    //(a near-real-time run's account, extra.nrt: the run is observed until
    //nrt_observed_until (its start + 24 h, predicted after), and the epochs
    //after it were left out by default: nrt_hours_left_out of them (more
    //than half when nrt_more_than_half); or, with --allow-predicted, run on
    //its predicted part for nrt_hours_predicted. data_last_epoch is the
    //file's own last epoch before the cut, the tab's test of a run observing
    //all of the data (invalid when the run didn't say it: last_epoch then).
    //From 8 Dec 2026 the run uses its predicted part for up to
    //nrt_window_hours past its observed end (--predicted-hours; NaN: not
    //said, older runs; < 0: no limit, --allow-predicted), nrt_hours_predicted
    //of it, the last kept epoch nrt_past_end_hours past the end)
    QDateTime nrt_observed_until,data_last_epoch;
    double nrt_hours_left_out=0,nrt_hours_predicted=0;
    double nrt_window_hours=qQNaN(),nrt_past_end_hours=qQNaN();
    bool nrt_less_sure=false;      //(more than a third of the session on predicted clocks, the run says)
    bool nrt_more_than_half=false;
    //(extra.provisional: why the run itself says its result will change, each
    //a phrase, e.g. "NRT products observed until 14:00 UTC; 4.7 h left out")
    QStringList provisional_notes;
    //(the sigmas' scale: the day's residual autocorrelation factor (1: the
    //formal covariance), and the formal sigmas, when the run says them)
    double sigma_scale=qQNaN();
    double sigma_formal_enu[3]={qQNaN(),qQNaN(),qQNaN()};
    //(ambiguity resolution, from the "ar" block when the run had --ar:
    //"fixed" or "float" (empty: not asked), why a float stands, the wide
    //and narrow lanes fixed of the arcs and single differences, the
    //search's ratio and success rate)
    QString ar_state,ar_why;
    int ar_wide_lanes=0,ar_eligible=0,ar_narrow_lanes=0,ar_single_differences=0;
    double ar_ratio=qQNaN(),ar_success=qQNaN();
    //(the RESULT's "datums": the day's mean epoch, UTC, which ITRF2020 is at
    //(invalid for a result from before it was written: its day then); in
    //New Zealand the NZGD2000 position at that epoch by LINZ's deformation
    //model, and the NZVD2016 height. datum_note says what's left out and
    //why)
    QDateTime epoch;
    double epoch_year=qQNaN();
    bool have_datums=false;         //(the result has a "datums" object at all)
    bool have_nzgd2000=false;
    double nz_lat=qQNaN(),nz_lon=qQNaN(),nz_h=qQNaN();
    double nzvd2016=qQNaN(),geoid_height=qQNaN();
    QString model_version,model_name,model_release,geoid_name,geoid_grid;
    QString datum_note;
};
//(one line for the Result column: "fixed: 61 of 64 narrow lanes, 70 of 72
//wide lanes (ratio 12.3)", "float: why", or empty when AR wasn't asked)
QString ambiguities_text(const Result &r);
//(what the result's 1 sigma is, for its tooltip and the plot's: the day's
//own estimate from its residuals in hour blocks, which leaves out the
//products' day-to-day errors; or, for an older result, the formal sigma
//(times sqrt(k)) and that it is optimistic)
QString sigma_tooltip(const Result &r);
//(what it is, in a few words for beside the numbers: "24 hour blocks",
//"3 hour blocks, too few alone: the larger of it and the formal one times
//√k", "the formal one times √k, from before 8 Dec 2026", "formal")
QString sigma_note(const Result &r);
//(the 1 sigma a day is weighed by beside other days: its own, never less
//than its formal one times sqrt(k) where the run wrote that (the block one
//of a session with few blocks can be far smaller than the truth: nought for
//one), in m, east, north, up)
void weight_sigma(const Result &r,double out[3]);
//(the result's 1 sigma is of a kind from before the day's own estimate
//(gnss_ppp's default from 8 Dec 2026): a result that doesn't say its
//sigma's kind, whose sigma_enu is the formal one, times sqrt(k) when its
//scale says so. Its weight beside the days' own is too great (on two GeoNet
//stations 30 days the real scatter over the k one was 1.18 to 3.00, over the
//blocks one 0.53 to 1.11); processed again, the day has its own. And a
//block sigma from fewer blocks than it needs (sigma_from_too_few). A kind
//the run was asked for (--k-sigma, --formal-sigma) isn't outdated)
bool sigma_outdated(const Result &r);
//(a block sigma from fewer blocks than the estimate needs: the builds of 8
//Dec 2026 morning gave it for any number, nought for a session inside one
//clock hour; gnss_ppp now gives the larger of it and the formal one times
//sqrt(k) then, the kind "larger")
bool sigma_from_too_few(const Result &r);
//(the epoch ITRF2020 is at: the result's own, else its day at noon UTC
//(a result from before epochs were written); invalid with neither)
QDateTime result_epoch(const Result &r);
//("2026.930": a UTC instant as a decimal year, the calendar year's own
//length, as LINZ writes epochs)
double decimal_year(const QDateTime &utc);
//(the solution is needed; the rest is there when the run says it)
bool parse_result(const QByteArray &json,Result &r,QString &error);

//(the result file's name: RESULT_YYYYDDD.json)
QString result_file(const QString &results_dir,const QDate &day);
//(a day's other results, kept beside the best one by gnss_ppp:
//RESULT_YYYYDDD_<set-tag>_<run-stamp>.json (the run-stamp YYYYDDDhhmm),
//newest run first, then RESULT_YYYYDDD_older_N.json (a file that didn't say
//its products). The best one itself is not among them.)
QStringList archived_results(const QString &results_dir,const QDate &day);
//(an archived result's set from its name; empty if the name doesn't say)
QString archived_result_set(const QString &file);
//(its label: the set and run, "Wuhan near-real-time, the 5 Dec 14:00 UTC
//run"; "an earlier result (its products not recorded)" for an _older_N; the
//file name for any other name)
QString archived_result_label(const QString &file);
//(a day's state from the output folder: no file is NotYet; a file that
//parses is Processed (with its result and when it was written); one that
//doesn't is Failed, with the reason)
enum class DayState {NotYet,Processed,Failed};
struct DayStatus
{
    DayState state=DayState::NotYet;
    QString path;
    QDateTime when;
    QString error;
    Result result;
};
DayStatus day_status(const QString &results_dir,const QDate &day);

//(one "@step kind=... state=... [key=value ...]" line of gnss_ppp's
//--progress output; false if it isn't one. Kinds: atx, gpt3, tier, SP3,
//CLK, ERP, BIA, inputs, read, solve, datum, write; states: begin, busy,
//cached, ok, missing; keys: retry, set, run, upgraded, epochs, sigma0,
//iterations, path, note, and the inputs step's unchanged, when, hash.
//inputs (9 Dec 2026): unchanged=1, a result of the day (path, computed at
//when, UTC ISO) has the same inputs and is kept, the day not read or solved
//again; unchanged=0, the run computes, and its note says why ("the
//observations have grown since ...")
struct Step
{
    QString kind,state;
    int retry=-1;
    QString set;
    QString run;                    //(the product file the tier chose, for its run's time)
    QString upgraded;               //(the tier this run replaced, when it is a re-process)
    QString notout;                 //(the better tier not out yet, or not complete yet)
    QString due;                    //(its usual day, YYYY-MM-DD; empty when not complete yet)
    QString unreachable;            //(a better set whose servers couldn't be reached)
    bool incomplete=false;          //(notout's marker is out but not all of the rest of its set)
    QStringList missing;            //(then its kinds not out yet: "SP3", "CLK", "BIA")
    qint64 epochs=-1;
    double sigma0=qQNaN();
    int iterations=-1;
    QString path;
    QString note;                   //(the datum step's: what it gave, or why not)
    int unchanged=-1;               //(the inputs step's: 1 kept, 0 computed; -1 not said)
    QDateTime when;                 //(the kept result's time, UTC)
    QString hash;                   //(the inputs' fingerprint)
};
bool parse_step(const QString &line,Step &step);

//(the one machine line "gnss_ppp check" prints: "@check set=<tag>
//run=<marker file>" (a tier is available) or "@check state=none"; either
//with " partial=<tag> missing=CLK,BIA checked=<UTC ISO>" when a better tier
//is partly out (its marker, not yet all of its orbits, clocks and biases:
//not out, as the run judges it). parse answers false for any other line; an
//empty SET with AVAILABLE false is "nothing for this day"
struct CheckAnswer
{
    bool available=false;
    QString set;
    QString run;
    QString partial;                //(the better tier partly out, its tag; empty if none)
    QStringList missing;            //(its kinds not out yet: "SP3", "CLK", "BIA")
    QDateTime checked;              //(when that was found, UTC; invalid when not said)
    QString unreachable;            //(a better tier whose servers couldn't be reached; empty if none)
};
bool parse_check(const QString &line,CheckAnswer &answer);

//(the set tags in plain words with their centre, e.g. wum-nrt "Wuhan
//preliminary"; an unknown tag is itself, and an empty one "(not said)")
QString set_plain_name(const QString &tag);
//(what kind they are alone, "Preliminary", "Rapid" or "Final": the days'
//lists say this, the Result's details the centre too (the user, 29 Dec
//2026: "the gfz wuhan stuff seems confusing"))
QString set_tier_name(const QString &set_tag);
//(CAS's signal delays for DAY are in the cache, or an earlier day's of the
//three weeks before, which a run takes as well)
bool cached_dcb(const QString &cache,const QDate &day);
//(the automatic choice's first final: CODE's)
constexpr const char *first_final="cod-fin";
//(of two sets of one tier the one the automatic choice takes first: lower)
int centre_order(const QString &set_tag);
//(the run a product file names: its YYYYDDDhhmm as "the 5 Dec 14:00 UTC
//run"; empty when the name doesn't say. A final's 0000 run (a daily file,
//not a run-based set's) is left out of the label.)
QString product_run_phrase(const QString &product_file);
QString product_label(const QString &set,const QString &product_file);
//(what a run-based set's run covers: "observed until 6 Dec 14:00 UTC", its
//start + nrt_observed_hours (predicted after); empty for a daily set's file
//or a name without a run. On its GPS hour, as the products name their runs,
//said as UTC; product_time_note() in the tooltips says so)
QString product_run_cover(const QString &set,const QString &product_file);
//(product_label with the cover after it: "Wuhan near-real-time, the 5 Dec
//14:00 UTC run (observed until 6 Dec 14:00 UTC)"; a daily set's as
//product_label)
QString product_label_cover(const QString &set,const QString &product_file);
//(why a run of one UTC day is a result for the next, for a tooltip: a run is
//named by its start, observed for 24 h, so the 5 Dec 14:00 UTC run covers
//DAY up to 14:00 UTC. Empty for a set that isn't run-based)
QString product_run_tip(const QString &set,const QString &product_file,const QDate &day=QDate());

//(a day as the PPP tab names it (9 Dec 2026, the user: "UTC is the
//standard"): the daily files and the products are GPS days, which are UTC's
//within 18 s, numbered by their day of the year as the files are named.
//day_name: "Sun 6 Dec 2026 UTC (GPS day 340)"; day_short: "6 Dec 2026 UTC",
//without the YEAR "6 Dec UTC", with the WEEKDAY "Sun 6 Dec UTC")
QString day_name(const QDate &day);
QString day_short(const QDate &day,bool year=true,bool weekday=false);
//(what such a day is, for tooltips)
QString day_tip();

//GPS time less UTC since 2017 (pppauto.h's too)
constexpr int gps_leap_seconds=18;
//a time the data gives (the epochs gnss_ppp writes, GPS time) as true UTC,
//to show labelled UTC: GPS less the leap seconds, "00:00:00" GPS 23:59:42 UTC
//(the coordinator, 9 Dec 2026: measured times converted, the products' run
//names kept on their GPS hour and said so in the run's tooltip)
QDateTime data_utc(const QDateTime &gps_time);
//(the data's span to the second, for a tooltip: "The data's span is UTC,
//its epochs' GPS time less 18 leap seconds: its first epoch 5 Dec 2026
//23:59:42 UTC, its last 6 Dec 2026 23:59:12 UTC. ..."; empty without both)
QString data_span_tip(const QDateTime &first_gps,const QDateTime &last_gps);
//(the tooltips' words on the products' times, "Product times are GPS time,
//18 s ahead of UTC: ...")
QString product_time_note();

//(a product set's tier, best first: a final, a rapid set, near-real-time
//(IGS ultra-rapid is near-real-time too). An unknown tag is None.)
enum class Tier {None,Nrt,Rapid,Final};
Tier set_tier(const QString &set_tag);
//(the tier in the Days list's words: "final", "rapid", "near-real-time")
QString tier_word(Tier tier);
//(A is better than B: a final beats a rapid, a rapid beats near-real-time)
bool tier_is_better(Tier a,Tier b);
//(the upgrades a processed day's set still has due, for the Days list:
//"near-real-time; rapid due about 9 Dec UTC; final due about 20 Dec UTC" for
//6 Dec (Wuhan's rapid about 3 days on, IGS's ultra-rapid's rapid 1, a final
//14), "rapid; final due about 20 Dec UTC"; empty for a final. FOUND, a
//better tier the background check found, says so in its place:
//"near-real-time; rapid now out; final due about 20 Dec UTC", "rapid; final
//now out". FULL_OUT, the near-real-time run that observes all of the day's
//data is out (and the day's result isn't on it): "near-real-time; fully
//observed run now out; rapid due about 9 Dec UTC; final due about 20 Dec
//UTC". PARTLY, a better tier the check found partly published (its marker
//out, not yet all of the rest), says so in its place: "near-real-time;
//rapid partly out (its clocks not yet; checked 07:05 UTC); final due about
//22 Dec UTC")
struct PartlyOut
{
    Tier tier=Tier::None;
    QStringList missing;            //(its kinds not out yet: "SP3", "CLK", "BIA")
    QDateTime checked;              //(when the check found it so, UTC; invalid if not said)
    bool unreachable=false;         //(not known: its servers couldn't be reached)
    bool operator==(const PartlyOut &o) const
    {
        return (tier==o.tier)&&(missing==o.missing)&&(checked==o.checked)&&(unreachable==o.unreachable);
    }
    bool operator!=(const PartlyOut &o) const {return !(*this==o);}
};
//(today, UTC: a tier more than a day past its usual one is "final late (usually out by 23
//Dec UTC)"; not given: always "due about")
QString day_outlook(const QString &set,const QDate &day,Tier found=Tier::None,bool full_out=false,
                    const PartlyOut &partly=PartlyOut(),const QDate &today=QDate());
//(kinds not out yet in words: "clocks", "orbits and clocks", "orbits,
//clocks and code biases"; with CODES "clocks (CLK)", "orbits (SP3) and
//clocks (CLK)", as the Run's steps name them)
QString missing_words(const QStringList &kinds,bool codes=false);
//(a better tier the background check found for a day means this in its row:
//"rapid now out" or "final now out"; empty when it isn't better, and
//near-real-time is never announced)
QString upgrade_mark(Tier current,Tier found);
//(the tier @step's line: the product in plain words, e.g. "Wuhan
//near-real-time, the 5 Dec 19:00 UTC run"; when the run replaced what the
//cache held (the step's upgraded=TAG), what was upgraded: "rapid now out:
//downloaded (replaces near-real-time)", or for the same set a newer run, "a
//newer near-real-time run (5 Dec 19:00 UTC) downloaded". NOTOUT, the better
//tier the run passed over, follows: "; rapid not out yet (due about 9 Dec
//UTC)"
//(DUE its usual day, YYYY-MM-DD), or with INCOMPLETE "; rapid not complete
//yet", and with the kinds MISSING "; rapid not complete yet: its clocks
//(CLK) aren't out yet; it's used once they are")
QString tier_step_text(const QString &set,const QString &product_file,const QString &upgraded,
                       const QString &notout=QString(),const QString &due=QString(),
                       bool incomplete=false,const QStringList &missing=QStringList(),
                       const QString &unreachable=QString());

//(a near-real-time run's first 24 hours are observed (the rest predicted),
//from its start, the YYYYDDDhhmm of its files' names)
constexpr int nrt_observed_hours=24;
//(a product file's run start (UTC) from its name; invalid when it has none)
QDateTime run_start(const QString &product_file);
//(the run observes data up to DATA_END: its observed hours reach it)
bool run_observes(const QString &product_file,const QDateTime &data_end);
//(the hours of a result's data on PREDICTED products: a near-real-time run's
//own account (extra.nrt: the hours it ran on its predicted clocks, nought
//when it cut them); for one from before that guard (no extra.nrt), worked
//out as gnss_ppp's guard does: the run is observed to its start + 24 h, an
//epoch after that is predicted. A final or rapid: nought. -1 when it can't
//be told (no run in the orbit file's name, or no first and last epochs).
//ALL: every epoch was after the observed end AND the last more than
//WINDOW_H hours past it (Settings, PPP: a run's predicted part used for up
//to that; inside it a result all on predicted products is counted as one
//with some, and said as "x h on predicted products (up to y h past the
//run's observed end)"); WORKED_OUT: from the run's start, not the run's own
//account; PAST_END: how far past the observed end its last epoch is (h; 0
//when none is past it))
double predicted_hours(const Result &r,int interval_s,bool *all=nullptr,bool *worked_out=nullptr,
                       double window_h=gnss::ppp_nrt_predicted_hours_default,double *past_end=nullptr);
//(one of a day's results, for the Result panel's list (8 Dec 2026): the
//day's RESULT_YYYYDDD.json and those gnss_ppp kept beside it)
struct DayResult
{
    QString path;
    Result result;
    QDateTime written;              //(the file's time)
    bool disk_best=false;           //(gnss_ppp's RESULT_YYYYDDD.json: the newest run of the best tier)
    Tier tier=Tier::None;
    double hours=-1;                //(hours of data used; -1 unknown)
    double predicted=0;             //(hours on predicted products; -1 can't be told)
    bool all_predicted=false,worked_out=false; //(all: every epoch past the observed end, beyond the window)
    double past_end=0;              //(hours past the run's observed end of its last epoch on predicted products)
    double window_h=gnss::ppp_nrt_predicted_hours_default; //(the window it was judged by: the Settings')
    //(more than gnss::ppp_predicted_share_less_sure of its hours on predicted
    //products: the run's own word, or worked out for older results)
    bool less_sure=false;
};
//(below this many hours of data a day isn't processed: a PPP solution needs
//its ambiguities to converge, and day 341's 0.1 h failed with no usable
//dual-band observations)
constexpr double min_ppp_hours=gnss::ppp_min_hours;
//(a day's results ranked, the best first, by the panel's rule
//(best_rule_text): under min_ppp_hours of data last; then the tier, final,
//rapid, near-real-time; then the most hours of data used; then the fewest on
//predicted products; then the smaller 1 sigma; then gnss_ppp's own pick and
//the newer file. Results that can't be read are left out)
//(WINDOW_H: the Settings' hours of a run's predicted part used, for
//predicted_hours)
QVector<DayResult> day_results(const QString &results_dir,const QDate &day,int interval_s,
                               double window_h=gnss::ppp_nrt_predicted_hours_default);
bool result_ranks_above(const DayResult &a,const DayResult &b);
//(on under min_ppp_hours of data: too little for PPP to settle)
bool result_too_short(const DayResult &d);
QString best_rule_text();
//(its products, "Wuhan near-real-time, the 7 Dec 04:00 UTC run (observed
//until 8 Dec 04:00 UTC)"; and its data, the hours and their span in UTC:
//"0.2 h used, 03:50–04:02 UTC (2.6 h left out: past the run's observed
//04:00 UTC) · none on predicted products", "1.1 h used, 05:00–06:06 UTC ·
//1.1 h on predicted products (...)"; and "float, σ E 2.3 N 1.2 U 4.4 m")
QString day_result_products(const DayResult &d);
QString day_result_data(const DayResult &d);
QString day_result_solution(const DayResult &d);

//(a plain RINEX 3 observation file's last epoch (its last '>' line, read
//from the file's end); invalid when it can't be read or is gzipped)
QDateTime rinex_last_epoch(const QString &file);

//(a value in metres with its sign and a fixed number of decimals, e.g.
//"+9.83 m"; empty when it isn't a number)
QString signed_metres(double m,int decimals);
//(the result's offsets from the reference in one unit, signs on all:
//"E -0.500 m, N +0.900 m, U +0.000 m"; without an up when there is none)
QString reference_offsets_text(double east,double north,double up);
//(the inter-system biases as the result's receiver clock offsets:
//"Receiver clock offsets from GPS (inter-system biases): Galileo +9.83 m,
//BeiDou -14.70 m"; empty when there are none)
QString inter_system_biases_text(double galileo,double beidou);

//(gnss_ppp's sources file: CACHE/sources.conf, one "KIND SET TEMPLATE" a
//line, '#' comments. The defaults, for the editor's Restore defaults and a
//cache without the file, are the gnss_ppp the tab runs's own (gnss_ppp
//sources --defaults), so the two can't drift apart; if it can't be asked,
//src/gnss/sources.cpp's list compiled into the GUI)
struct SourceRule
{
    QString kind,set,tmpl;
};
QVector<SourceRule> default_sources();
//(the list compiled in: the fallback)
QVector<SourceRule> builtin_sources();
//(PROGRAM's own list, from gnss_ppp sources --defaults; false with ERROR
//when it can't be run, or answers nothing usable within a few seconds)
bool sources_from_program(const QString &program,QVector<SourceRule> &rules,QString &error);
//(the rules are exactly gnss_ppp's retired built-in list (Wuhan first, no
//IGN), never edited: gnss_ppp replaces such a file with today's defaults)
bool retired_sources(const QVector<SourceRule> &rules);
QVector<SourceRule> parse_sources(const QByteArray &text,QString &error);
QByteArray sources_text(const QVector<SourceRule> &rules);
QString sources_file(const QString &cache);
//(the rules in CACHE/sources.conf, or the defaults when it isn't there
//(ERROR says why when it couldn't be read) or is the retired built-in list;
//and writing it, making the folder first)
QVector<SourceRule> load_sources_file(const QString &cache,QString &error);
bool save_sources_file(const QString &cache,const QVector<SourceRule> &rules,QString &error);

// ---------------------------------------------------------------- datums

//(until 8 Dec 2026 the Datums page chose the PPP tab's datums, ITRF2020 and
//NZGD2000, in the GUI's [datums] group: the tab shows ITRF2020 and the
//default datum (Settings, Map) now, and those keys are left unread)

//(the reference survey point as the comparison needs it: its datum as the
//points have it (NZGD2000, ITRF2020, WGS84, "map", or empty: an RTK base's
//not known), and the epoch its coordinates are at (UTC): its own, else when
//it was marked; invalid when neither is known)
struct Reference
{
    QString name,datum,datum_text;
    double lat=qQNaN(),lon=qQNaN(),h=qQNaN();
    QDateTime epoch;
};
//(the reference moved to the result's epoch by gnss_datum: its ITRF2020
//position then, or why it couldn't be)
struct MovedReference
{
    bool ok=false;
    double xyz[3]={0,0,0};
    QString error;
};
//(how the result compares with the reference, in the reference's own
//datum: NZGD2000 with the result's NZGD2000; ITRF2020 or WGS84 (taken as
//ITRF2020, which it follows within a few cm) with the result's ITRF2020 at
//the same epoch, the reference moved to the result's epoch by LINZ's
//deformation model when they're more than a day apart (MOVED, from
//gnss_datum: need_move says one is wanted). Where it can't be done in the
//same datum the offsets are the plain difference and the note says what's
//in them. east, north and up are the result less the reference, at the
//reference, in metres; up is NaN without the reference's height)
struct Comparison
{
    bool ok=false;                  //(offsets are there)
    bool same_datum=false;          //(compared in one datum: only the real error is left)
    bool need_move=false;           //(the reference wants moving to the result's epoch)
    bool waiting=false;             //(and the move isn't here yet)
    QString datum;                  //(the datum they're compared in: NZGD2000 or ITRF2020)
    double east=qQNaN(),north=qQNaN(),up=qQNaN();
    QDateTime move_from,move_to;    //(the move's epochs, UTC)
    QString note;                   //(how, or what's in the offsets, in a sentence)
};
Comparison compare(const Result &r,const Reference &ref,const MovedReference *moved=nullptr);
//(gnss_datum's command line for the move: the reference's ITRF2020 XYZ
//(from its latitude, longitude and height) at FROM to TO, from what the
//cache holds (no downloads), JSON out)
QStringList datum_move_args(const QString &cache,const Reference &ref,const QDateTime &from,
                            const QDateTime &to);
//(gnss_datum --json's answer to it: the moved XYZ, or its error)
MovedReference parse_datum_move(const QByteArray &json);

//(one of the cached datum files, as gnss_datum --info/--check --json says:
//its file and source, the model's version and its release date and reason
//or the geoid's grid, and with --check its source's answer: state is
//not-cached, current, newer or unknown)
struct DatumFile
{
    QString kind,file,path,source;
    bool cached=false,loaded=false;
    qint64 bytes=-1;
    QDateTime downloaded;
    QString name,version,release_date,reason,grid,error;
    QStringList versions;
    bool asked=false,answered=false;
    qint64 server_bytes=-1;
    QDateTime server_date;
    QString state,verdict,action;
};
//(gnss_datum --cache DIR --info|--check|--update --json's object: the
//model's and the geoid's; false with ERROR when it isn't that)
bool parse_datum_files(const QByteArray &json,DatumFile &model,DatumFile &geoid,QString &error);
//(the Datums page's lines for one: "version 20180701 (released 1 Jul 2018),
//8.0 MB, downloaded 7 Dec 2026"; the geoid's grid instead of a version)
QString datum_file_text(const DatumFile &f);

//(the PPP tab's NZGD2000 column, beside "ITRF2020, 6 Dec 2026 13:28 UTC":
//its heading, and the line under the position saying why it has no date
//(the user, 07n, asked): NZGD2000's coordinates don't move with time (its
//reference epoch is 2000.0), and these were converted from the position at
//the result's epoch, EPOCH_TEXT as the ITRF2020 heading has it ("6 Dec 2026
//13:28 UTC", or the day alone; empty: the day's))
QString nzgd2000_heading();
QString nzgd2000_note(const QString &epoch_text);

}

#endif
