#ifndef GNSS_GUI_PPPDELETE_H
#define GNSS_GUI_PPPDELETE_H

//The PPP tab's Delete day...: a day's data, three kinds, each its own tick
//box. Observations: the day's RINEX file in the daily folder and the
//.partN files the receiver kept beside it after a restart it couldn't
//append to. Results: RESULT_YYYYDDD.json and the earlier ones kept beside
//it (pppjob::archived_results). Products: the day's folder of the products'
//cache, CACHE/YYYY/DDD (downloaded again when needed); never the cache's
//antex, gpt3, datum or marks folders. What can't go now is listed as kept,
//with why: the observation file of the GPS day still being written, or one
//written to in the last few minutes; the products a running gnss_ppp may
//be reading. Everything goes to the Recycle Bin (QFile::moveToTrash); what
//can't is deleted for good only when the user says so.
//
//And (9 Dec 2026) one day's results, from the Result panel's list: those
//chosen, every one but the day's best, or those on too little data. A
//result is one file in the cache's results folder: RESULT_YYYYDDD.json
//(gnss_ppp's pick, which the Days list, the Time series and gnss_ppp's next
//run read) or one gnss_ppp kept beside it, RESULT_YYYYDDD_<set>_<run>.json
//or RESULT_YYYYDDD_older_N.json; gnss_ppp writes nothing else of a run
//there. When RESULT_YYYYDDD.json goes and others are left, the best of
//those by the panel's rule (pppjob::result_ranks_above) takes its name.
//The deleted results' products (set and run) are remembered for the day
//(the GUI's settings, ppp_deleted/YYYYDDD), and the automatic processing
//(Settings, PPP) runs the day again only with products newer than all of
//them: a better tier, or the same tier's later run (beyond_deleted).

#include "pppjob.h"

#include <QDate>
#include <QDateTime>
#include <QDialog>
#include <QString>
#include <QStringList>
#include <QVector>

#include <functional>

class QCheckBox;
class QLabel;
class QPushButton;

namespace pppdelete {

enum class Kind {Observations,Results,Products};

struct Item
{
    Kind kind=Kind::Observations;
    QString path;       //(absolute)
    bool dir=false;
    qint64 bytes=0;     //(a folder's: everything in it)
    QString keep;       //(not empty: it can't go now, and why)
};

struct Day
{
    QString name;       //(the Days list's row: its file's name)
    QDate day;
    QVector<Item> items;
};

//(a file written to more recently than this is taken to be still being
//written: the receiver adds an epoch every few seconds)
constexpr int recent_s=600;

//what deleting a day would take: the row's file NAME in STATION_DIR (and
//its .partN files), the results of DAY in CACHE's results folder, and the
//products' folder CACHE/YYYY/DDD; the observations of GPS_TODAY, or written
//to within RECENT seconds of NOW, kept
Day plan(const QString &station_dir,const QString &name,const QDate &day,const QString &cache_dir,
         const QDate &gps_today,const QDateTime &now,int recent=recent_s);
//(the products' folder of a day: CACHE/YYYY/DDD; empty without a cache)
QString products_dir(const QString &cache_dir,const QDate &day);
//(the bytes of a file, or of everything in a folder)
qint64 bytes_of(const QString &path);
//("12.3 MB", "870 kB", "512 bytes")
QString size_text(qint64 bytes);
//("observations", "results", "products")
QString kind_name(Kind k);

struct Outcome
{
    int trashed=0,deleted=0,failed=0,skipped=0;
    qint64 bytes=0;         //(trashed or deleted)
    QStringList lines;      //(one a file or folder, for the tab's log)
};
//the items of the kinds wanted (none kept) moved to the trash; those that
//can't be are listed to ASK once (the paths and the reasons): true deletes
//them for good, false leaves them
Outcome remove(const QVector<Day> &days,const QVector<Kind> &kinds,
               const std::function<bool(const QStringList &failed)> &ask);
//("the trash", or on Windows "the Recycle Bin")
QString trash_name();

// ------------------------------------------------------ one day's results

//what deleting some of a day's results would do
struct ResultsPlan
{
    QDate day;
    QString results_dir;
    QVector<pppjob::DayResult> going;   //(the list's order: the best first)
    QVector<qint64> going_bytes;        //(each one's file)
    QVector<pppjob::DayResult> left;    //(ranked: the first the day's best after)
    bool best_going=false;              //(the day's best (★) is one of those going)
    bool disk_best_going=false;         //(RESULT_YYYYDDD.json is: the best left takes its name)
};
//(RANKED: the day's results as the list has them, pppjob::day_results;
//PATHS: those to go. Paths that aren't the day's results are left out)
ResultsPlan plan_results(const QString &results_dir,const QDate &day,const QVector<pppjob::DayResult> &ranked,
                         const QStringList &paths);
//(the paths of every one but the best (the first); of those on under
//pppjob::min_ppp_hours of data)
QStringList all_but_best(const QVector<pppjob::DayResult> &ranked);
QStringList too_short(const QVector<pppjob::DayResult> &ranked);

struct ResultsOutcome
{
    Outcome removed;
    QVector<pppjob::DayResult> gone;    //(those no longer on disk: moved to the trash or deleted)
    //(the result that took RESULT_YYYYDDD.json's name: its old path; empty
    //when none did. PROMOTE_ERROR: why it couldn't)
    QString promoted,promote_error;
};
//the plan's results moved to the trash as remove() moves a day's (ASK
//before any is deleted for good); then, when RESULT_YYYYDDD.json went and
//results are left, the best of those on disk now, by the panel's rule
//(day_results with INTERVAL_S and WINDOW_H, as the list was made), renamed
//to it. Nothing else is touched
ResultsOutcome remove_results(const ResultsPlan &plan,int interval_s,double window_h,
                              const std::function<bool(const QStringList &failed)> &ask);

//(a deleted result's products: its set, and its orbit file's name, whose
//YYYYDDDhhmm is the run)
struct DeletedRun
{
    QString set;
    QString sp3;
};
//(the GUI's settings' ppp_deleted/YYYYDDD: "SET SP3-NAME" a result)
QVector<DeletedRun> deleted_runs(const QDate &day);
//(GONE's products added to the day's; one that doesn't say its set (an
//older build's) isn't kept: gnss_ppp always says it now)
void remember_deleted(const QDate &day,const QVector<pppjob::DayResult> &gone);
//(Delete day...: the day starts afresh)
void forget_deleted(const QDate &day);
//(RUNS less those on disk again, ON_DISK having a result of the same set
//and run: Process made it again, or it came back from the trash)
QVector<DeletedRun> still_deleted(const QVector<DeletedRun> &runs,const QVector<pppjob::DayResult> &on_disk);
//(SET's products of the run PRODUCT_FILE names are newer than every one of
//RUNS: a better tier, or the same tier and a later run. A run that can't
//be told isn't newer)
bool beyond_deleted(const QVector<DeletedRun> &runs,const QString &set,const QString &product_file);
//("Wuhan near-real-time, the 7 Dec 04:00 UTC run")
QString deleted_label(const DeletedRun &r);
//(the rule, in a sentence, for the dialog and the Result panel)
QString recreate_rule_text();

}

//the confirmation: what will go, each kind's tick box (all ticked; one
//with nothing that can go disabled, its tooltip saying why), the sizes, a
//note on what comes back by itself, and the days left out (SKIPPED: a day
//being processed now)
class DeleteDaysDialog:public QDialog
{
    Q_OBJECT
public:
    DeleteDaysDialog(const QVector<pppdelete::Day> &days,const QStringList &skipped,QWidget *parent=nullptr);
    QVector<pppdelete::Kind> kinds() const;
    QCheckBox *box(pppdelete::Kind k) const;
    //(the list of what will go, as shown)
    QString listing() const;
private:
    QVector<pppdelete::Day> days;
    QCheckBox *boxes[3]={nullptr,nullptr,nullptr};
    QLabel *list_label=nullptr;
    QLabel *total_label=nullptr;
    QPushButton *ok=nullptr;
    void update_list();
};

//the Result list's confirmation: WHAT is done ("Delete 2 results", "Keep
//only the best"), each result going (its products, hours, 1 sigma) with
//its file and size, what's left and the day's best then, and the rule that
//keeps the automatic processing from making them again
class DeleteResultsDialog:public QDialog
{
    Q_OBJECT
public:
    //(LEAD, when not empty, heads the question: "Keep only the best (★):
    //move 2 of the 3 results ... to the trash?")
    DeleteResultsDialog(const QString &what,const pppdelete::ResultsPlan &plan,const QString &lead=QString(),
                        QWidget *parent=nullptr);
    //(the list as shown, and the lines under it: what's left)
    QString listing() const;
    QString after() const;
private:
    QLabel *list_label=nullptr;
    QLabel *after_label=nullptr;
};

#endif
