#ifndef GNSS_GUI_PPPAUTO_H
#define GNSS_GUI_PPPAUTO_H

//The PPP day without clicks: each day processed by itself once its GPS day
//is over (Settings, PPP: an opt-in, off by default), and the Days column
//saying so when the receiver isn't saving the daily files, with a button
//that turns them on (the Settings window's PPP page, the box ticked).
//
//A day is its GPS day (the files are named by it, and a new one starts at
//midnight GPS time, 18 s before UTC's: 13:00 in a New Zealand summer). It's
//over once that's passed, and a few minutes more (the receiver writes its
//last epochs and moves on to the next file). The rules (no display:
//gnss_gui_ux_tests): a day with no result (nor a failed one) whose GPS day
//is over, ended within the last week (older ones are an archive: left to
//Process), tried fewer than three times this session; the newest first.
//Never the day still being written, nor one whose results the user deleted
//(the Result list's Delete) until products newer than theirs are out.

#include "pppjob.h"

#include <QDate>
#include <QDateTime>
#include <QFrame>
#include <QString>
#include <QVector>

class QLabel;
class QPushButton;

namespace pppauto {

//(GPS time less UTC since 2017: pppjob.h's, which shows the data's times)
constexpr int leap_seconds=pppjob::gps_leap_seconds;
//when a GPS day ends, in UTC: the next day's midnight, GPS time
QDateTime gps_day_end_utc(const QDate &gps_day,int leap=leap_seconds);
//the GPS day now (UTC's date until 18 s before its midnight)
QDate gps_day_now(const QDateTime &now_utc,int leap=leap_seconds);
//over: its GPS day ended at least GRACE_S ago
bool day_over(const QDate &gps_day,const QDateTime &now_utc,int grace_s=300,int leap=leap_seconds);

struct Day
{
    QString name;
    QDate day;                  //(its GPS day; invalid: no day in its name)
    bool processed=false,failed=false;
    //(too little data to process (under pppjob::min_ppp_hours): left alone)
    bool too_little=false;
    //(results the user deleted from the Result list, and no products newer
    //than theirs found yet (pppdelete::beyond_deleted): left to Process, so
    //it isn't made again by itself from the products it was deleted from)
    bool deleted=false;
    int tries=0;               //(processed by itself this session already)
};
//the day to process by itself now (an index into DAYS), -1 none
int pick(const QVector<Day> &days,const QDateTime &now_utc,int max_tries=3,int max_age_days=7,int grace_s=300);

}

//the Days column's note while the receiver saves no daily files: what that
//means, and Turn them on... (the Settings window's PPP page, the box ticked)
class DailyFilesNote:public QFrame
{
    Q_OBJECT
public:
    explicit DailyFilesNote(QWidget *parent=nullptr);
    //(the receiver's settings read again; EMPTY: the list has no days)
    void refresh(bool empty);
signals:
    void turn_on_requested();
private:
    QLabel *text;
    QPushButton *button;
};

#endif
