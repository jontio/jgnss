#ifndef GNSS_GUI_PPPSERIES_H
#define GNSS_GUI_PPPSERIES_H

//The PPP time series (design "PPP in ITRF" 4.3, the roadmap's item 11): the
//PPP tab's processed days together, as a table and a plot, and the position
//they give between them. Its rules, without a display (the view is
//pppseriesview.h):
//  - the days: one row a day, the newest first (two files of one day share
//    its RESULT: the first the Days list has is kept), each with its
//    products' set and tier, fixed or float, hours, satellites and sigmas;
//  - provisional days, whose result will change when they're processed
//    again: lesser products (near-real-time or rapid, or a set the result
//    doesn't record), something the run should have had and went without
//    (the RESULT's extra.degraded: the antenna file, the GPT3 grid; an empty
//    extra.erp; an empty extra.bia for a set whose sources have code
//    biases), a 1 sigma of the kind from before the day's own (8 Dec 2026:
//    it weighs the day too much beside the others), or data added to the
//    file since (or still being written);
//  - each day in the default datum (Settings, Map), from its ITRF2020 at its
//    epoch as the map puts it (MapDatum::place), and in its own frame;
//  - the combined position: the days compared in NZGD2000 (epoch-free, the
//    plate's motion taken out by LINZ's model), else in ITRF2020 at each
//    day's own epoch; a day far from the rest dropped, said with how far
//    and against what; the weighted mean of the rest, its sigma from their
//    scatter (never less than the formal one) and the day-to-day scatter
//    (WRMS); in the default datum with its epoch, for Save as survey point;
//  - the automatic re-processing's next day: a better tier out (finals
//    after near-real-time or rapid), the near-real-time run observing all
//    of a day's data, what a day was made without now to be had, or a day's
//    own 1 sigma for one of the older kind (one an hour); held by the
//    settings, a run or check going, and Stop.

#include "mapdatum.h"
#include "pppjob.h"

#include <QDate>
#include <QDateTime>
#include <QSet>
#include <QString>
#include <QStringList>
#include <QVector>

struct SurveyPoint;

namespace pppseries {

//the outlier rule: a day is dropped when, in east, north or up, it's more
//than drop_k times the larger of its own sigma and the days' scatter from
//their centre (the median and the robust scatter first, then the weighted
//mean and scatter of the days kept, until nothing changes). With fewer than
//min_days_to_judge days none is dropped: too few to tell an outlier from the
//scatter. (Simulated, 20,000 series a case, on Gaussian days whose own
//sigmas are half the true scatter: 3.5 drops 3.7% of good days at 5 days,
//1.5% at 10, 0.6% at 20 and 0.3% at 40, and catches a day 8 times the
//scatter off 81% of the time at 5 days, 97% at 10 and always at 30; 4 would
//drop 2.0, 0.7, 0.2 and 0.07% and catch 73, 94 and 100%. With own sigmas
//nearer the truth, as the realistic sigma is (1.1 to 3 times too small),
//fewer good days go: 0.1-0.4% at 1.1)
constexpr double drop_k=3.5;
constexpr int min_days_to_judge=5;

//what the PPP tab knows of a processed day
struct Input
{
    QString name;                   //(the daily file)
    QDate day;
    pppjob::Result result;
    int interval=-1;                //(s, from the file's name)
    bool today=false;               //(its GPS day still being written)
    QDateTime file_end;             //(the file's own last epoch now; invalid: not known (gzipped))
    pppjob::Tier found=pppjob::Tier::None; //(a better tier the hourly look found)
    bool full_out=false;            //(the near-real-time run observing all of its data is out)
    QDate utc_date;                 //(today's, UTC: a tier past its usual day is said to be late; not given, never)
    bool has_bia=true;              //(its set's sources have code biases: CACHE/sources.conf)
};

//what a result was made without, in words: extra.degraded's ("the antenna
//file", "the troposphere grid (GPT3)", or as the run says it), the ERP and
//the code biases (BIA, only where HAS_BIA: the set's sources have them) a
//run said it went without. Empty: nothing, or a result from before the run
//said so
QStringList missing_parts(const pppjob::Result &r,bool has_bia);
//(all of MISSING is in the products' cache CACHE now, where the run looked:
//extra.antex and extra.gpt3, or, as a run that went without one writes it
//empty, CACHE/antex/igs20.atx and CACHE/gpt3/gpt3_1.grd, where gnss_ppp
//looks without --antex and --gpt3 (the tab's runs): the day can be
//processed again from the cache. Until 8 Dec the empty path was taken as
//nowhere, and a day made without the antenna file was never mended from
//the cache. An ERP or code biases are the day's own products: a run must
//fetch them)
bool missing_in_cache(const pppjob::Result &r,const QStringList &missing,const QString &cache);

//a day of the series
struct Row
{
    Input in;
    pppjob::Tier tier=pppjob::Tier::None;
    double hours=-1;                //(of data used; -1 not known)
    int satellites=-1;              //(all systems; -1 not counted)
    QStringList missing;            //(missing_parts)
    bool provisional=false;
    QStringList provisional_why;    //(each reason, a phrase)
    //(its ITRF2020 at its epoch, as the run gave it, and the epoch)
    double lat=qQNaN(),lon=qQNaN(),h=qQNaN();
    QDateTime epoch;
    double mjd=qQNaN();
    //(in the default datum; shown_from_result: the run's own NZGD2000, the
    //map having no model to convert with)
    MapDatum::Placed shown;
    bool shown_from_result=false;
    //(its NZGD2000, where the days are compared when all have one)
    bool have_nz=false;
    double nz_lat=qQNaN(),nz_lon=qQNaN(),nz_h=qQNaN();
    double sigma[3]={qQNaN(),qQNaN(),qQNaN()}; //(its own, the result's, m: east, north, up)
    //(what it's weighed by and judged against in the combination: its own,
    //never less than its formal one times sqrt(k) (pppjob::weight_sigma). A
    //session inside one clock hour once had a block sigma of 0 mm, and,
    //clamped to 0.1 mm, outweighed a whole day 900 times)
    double weight_sigma[3]={qQNaN(),qQNaN(),qQNaN()};
    //(east, north and up from the combined position, m; NaN when it isn't
    //placed with the others)
    double d[3]={qQNaN(),qQNaN(),qQNaN()};
    enum class Use {Used,Dropped,LeftOut,NotPlaced};
    Use use=Use::Used;
    QString use_why;                //(dropped: how far and against what; left out: why)
};

//the statistics alone: each day's offsets from a common origin and its
//sigmas (m, east, north, up)
struct Sample
{
    double x[3]={0,0,0};
    double s[3]={0,0,0};
};
struct Fit
{
    QVector<bool> used;             //(a sample each)
    QVector<QString> why;           //(a dropped one's reason: how far, which way, against what)
    int n=0;                        //(used)
    bool judged=false;              //(enough to look for outliers)
    double mean[3]={qQNaN(),qQNaN(),qQNaN()};
    //(the mean's sigma: the formal one scaled by the scatter's variance
    //factor, never below the formal; the formal; the days' weighted scatter
    //about the mean (WRMS), NaN with one day)
    double sigma[3]={qQNaN(),qQNaN(),qQNaN()};
    double sigma_formal[3]={qQNaN(),qQNaN(),qQNaN()};
    double scatter[3]={qQNaN(),qQNaN(),qQNaN()};
};
//the weighted mean (weights 1/sigma^2) with the outlier rule above
Fit combine(const QVector<Sample> &s,double k=drop_k,int min_days=min_days_to_judge);
//(Croux and Rousseeuw's small-sample factor for the median absolute
//deviation, which runs low with few values: 1.495 for 3 ... n/(n-0.8) from 10)
double mad_factor(int n);

//the position the days give together
struct Combined
{
    bool ok=false;
    int days=0;                     //(used)
    int dropped=0,left_out=0,not_placed=0;
    int provisional=0;              //(of those used)
    bool judged=false;              //(enough days to look for outliers)
    //(where they're compared: NZGD2000, epoch-free, when every day has its
    //NZGD2000; else ITRF2020 at each day's own epoch)
    bool epoch_free=false;
    QString frame;                  //("NZGD2000", "ITRF2020")
    double lat=qQNaN(),lon=qQNaN(),h=qQNaN(); //(in the frame: ITRF2020's at mean_epoch)
    QDateTime mean_epoch;           //(the days' mean epoch, each weighted as its horizontal position, UTC)
    QDate first,last;               //(the days used)
    double hours=0;                 //(their data, all together)
    double sigma[3]={qQNaN(),qQNaN(),qQNaN()};
    double sigma_formal[3]={qQNaN(),qQNaN(),qQNaN()};
    double scatter[3]={qQNaN(),qQNaN(),qQNaN()};
    double geoid_n=qQNaN();         //(NZGeoid2016's N there, from the results; NaN none)
    //(in the default datum, from the frame at mean_epoch)
    MapDatum::Placed shown;
    QString note;                   //(the frame, in a sentence)
};

//what's left out by choice: the provisional days (Leave out provisional
//days), days the user left out
struct Options
{
    bool finals_only=false;
    QSet<QDate> excluded;
    double k=drop_k;
    int min_days=min_days_to_judge;
};

struct Series
{
    QVector<Row> rows;              //(the newest first)
    Combined combined;
    MapDatum::Display display=MapDatum::ShowNzgd2000;
};
//the series from the Days' processed days: the rows, newest first, each in
//MD's default datum, and the combination. AUTO_RERUN: the re-processing
//takes provisional days to better products by itself (Settings, PPP), for
//the reasons' words
Series build(const QVector<Input> &in,const MapDatum &md,const Options &o=Options(),bool auto_rerun=true);

//(what a default datum's coordinates are at, its view's own epoch in the
//datum framework (src/gnss/datums.h): none (NZGD2000, NZTM2000, a plate's
//frame: fixed), each position's own (ITRF2020 at its own epoch), or as at
//today (ITRF2020, WGS84 now and its UTM, ITRF2014 and the older ITRFs))
enum class EpochKind {Fixed,Own,Today};
EpochKind epoch_kind(MapDatum::Display d);

//the survey point Save as survey point keeps: the combined position in the
//default datum, as survey points keep datums: NZGD2000 (NZTM2000's too: its
//grid), ITRF2020 at the days' mean epoch, ITRF2020 or WGS84 (UTM's too: WGS84
//now's grid) as at today; any other of the framework's (ITRF2014 and older
//as at today, a plate's frame) kept as ITRF2020 as at today, which the map
//shows in it again, said in its note. With its epoch (NZGD2000's and ITRF2020
//at its own epoch's: the days' mean epoch; as at today's: today's noon), its
//NZVD2016 height in NZGD2000, the sigmas (the scatter's) and the scatter,
//and in "ppp" the days it came from. False (with WHY) when there's no
//combination
bool combined_point(const Series &s,const MapDatum &md,SurveyPoint &p,QString &why);

//a position as survey points keep it in the default datum D (combined_point's
//rule, and the PPP tab's Save as survey point's): FROM (Nzgd2000 or Itrf2020,
//named FROM_NAME) at EPOCH, and SHOWN its place in D. The datum, the
//coordinates there and their epoch; NOTE why it's another datum when it is
struct Kept
{
    QString datum;
    double lat=qQNaN(),lon=qQNaN(),h=qQNaN();
    QDateTime epoch;
    QString note;
};
Kept kept_in(const MapDatum &md,MapDatum::Display d,MapDatum::Frame from,const QString &from_name,
             double lat,double lon,double h,const QDateTime &epoch,const MapDatum::Placed &shown);

// ------------------------------------------------- one day's result alone

//a day's result as the PPP tab's result panel shows it, a row of the series
//alone: its ITRF2020 at its epoch, and its place in MD's default datum
//converted from there as the map converts it (the run's own NZGD2000 when
//the map has no model and the default is NZGD2000 or NZTM2000)
Row day_row(const pppjob::Result &r,const MapDatum &md);
//(the panel's default column in words: its heading, the coordinates (a
//grid's northing and easting), the ellipsoidal height and its ellipsoid,
//the height above sea level in the GUI's one system (heights.h: NZVD2016
//where NZGeoid2016 covers, else EGM96; the run's NZVD2016 when the GUI's
//geoid isn't loaded), labelled; NOTE what isn't in the datum and why)
struct DayText
{
    QString heading,heading_tip;
    bool grid=false;
    QString lat,lon,height,height_tip,msl,msl_tip,note;
    double msl_value=qQNaN();
    QString msl_system;             //("NZVD2016", "EGM96"; empty none)
};
DayText day_text(const Row &row,const MapDatum &md);

//the reference survey point compared with a result where the map compares
//(MD's comparison(): the default's datum, or ITRF2020 as at today for
//ITRF2020 at each one's own epoch): both put there from their own datums and
//epochs. OK false when either can't be (no model, outside it): the caller
//compares another way
struct RefOffset
{
    bool ok=false;
    double east=qQNaN(),north=qQNaN(),up=qQNaN();
    QString datum;                  //(where: "NZGD2000", "WGS84 now (ITRF2020 at 8 Dec 2026)")
    QString tip;                    //(how each was put there)
};
RefOffset compare_reference(const Row &row,const SurveyPoint &ref,const MapDatum &md);

// ------------------------------------------------- re-processing by itself

//a processed day, as the automatic re-processing sees it
struct RerunDay
{
    QString name;
    QDate day;
    bool processed=false,today=false;
    pppjob::Tier tier=pppjob::Tier::None;   //(its best result's)
    pppjob::Tier found=pppjob::Tier::None;  //(a better tier the hourly look found)
    bool full_mark=false;           //(its fully observed near-real-time run is out)
    bool fully_observed=true;
    QStringList missing;            //(what it was made without)
    bool missing_in_cache=false;    //(all of that is in the products' cache now: no download needed)
    int upgrade_failures=0;         //(runs this session that didn't reach the found tier)
    int full_failures=0;
    int repair_tries=0;             //(re-runs this session for what it was made without)
    qint64 last_repair_ms=0;        //(the last of those; 0 none)
    bool old_sigma=false;           //(its 1 sigma is from before the day's own: pppjob::sigma_outdated)
    int sigma_tries=0;              //(re-runs this session for it)
    //(results the user deleted from the Result list, and the products a run
    //would use now not newer than theirs (pppdelete::beyond_deleted): never
    //processed again by itself, for any reason, so a deleted result isn't
    //made again quietly; Process still runs it)
    bool deleted_hold=false;
};
struct RerunRules
{
    bool auto_upgrade=true;         //(Settings, PPP: Process again automatically)
    bool auto_set=true;             //(the product set is Auto: only it climbs tiers)
    bool cache_only=false;          //(no downloads)
    bool busy=false;                //(a run or a product check going)
    qint64 now_ms=0;
    qint64 hold_until_ms=0;         //(Stop's hold: no run by itself before)
    int max_tries=3;                //(a day a reason a session)
    qint64 repair_every_ms=3600LL*1000; //(a repair that needs downloads: at most hourly)
    //(a run for a day's own sigma, of any day: the last one's start (0
    //none), and one every sigma_every_ms at most, so the days from before
    //8 Dec 2026 go by one an hour, not back to back on the user's PC)
    qint64 last_sigma_ms=0;
    qint64 sigma_every_ms=3600LL*1000;
};
enum class Why {None,Upgrade,FullyObserved,RepairFromCache,Repair,NewSigma};
struct Rerun
{
    int index=-1;
    Why why=Why::None;
    pppjob::Tier tier=pppjob::Tier::None;   //(an upgrade's)
};
//(why no run may start by itself now, in words; empty: one may)
QString held(const RerunRules &r);
//the day to process again now, and why. A day that's final is never one
//(the user, 29 Dec 2026: with hundreds of days, only those that aren't),
//unless it was made without a file it needed. A better tier out first (the best,
//then the newest day), then a near-real-time day's fully observed run, then
//a day whose missing part is in the cache now, then one whose missing part
//needs downloads (a final day: lesser ones are processed again with their
//better tier anyway; downloads allowed, hourly at most), then a day whose 1
//sigma is from before its own (one an hour, of all of them; with the cache
//only too: its products are its own, cached); the newest first, never a
//day being written, each reason tried max_tries times a session; never a
//day held for results the user deleted (deleted_hold)
Rerun pick_rerun(const QVector<RerunDay> &days,const RerunRules &r);
//(a reason in words: "final now out", "the fully observed run is out",
//"the antenna file is in the cache now", ...)
QString why_text(Why w,pppjob::Tier tier);

}

#endif
