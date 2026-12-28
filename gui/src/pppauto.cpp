#include "pppauto.h"
#include "look.h"
#include "receiversettings.h"

#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QTimeZone>
#include <QVBoxLayout>

namespace pppauto {

QDateTime gps_day_end_utc(const QDate &gps_day,int leap)
{
    return QDateTime(gps_day.addDays(1),QTime(0,0),QTimeZone::utc()).addSecs(-leap);
}

QDate gps_day_now(const QDateTime &now_utc,int leap)
{
    return now_utc.toUTC().addSecs(leap).date();
}

bool day_over(const QDate &gps_day,const QDateTime &now_utc,int grace_s,int leap)
{
    if(!gps_day.isValid())return false;
    return gps_day_end_utc(gps_day,leap).secsTo(now_utc.toUTC())>=grace_s;
}

int pick(const QVector<Day> &days,const QDateTime &now_utc,int max_tries,int max_age_days,int grace_s)
{
    int best=-1;
    for(int i=0;i<days.size();i++)
    {
        const Day &d=days[i];
        if(!d.day.isValid()||d.processed||d.failed||d.too_little||d.deleted||(d.tries>=max_tries))continue;
        if(!day_over(d.day,now_utc,grace_s))continue;
        //(a week after it ended: an archive's day, left to Process)
        if(gps_day_end_utc(d.day).secsTo(now_utc.toUTC())>(qint64)max_age_days*86400)continue;
        if((best<0)||(d.day>days[best].day))best=i;
    }
    return best;
}

}

DailyFilesNote::DailyFilesNote(QWidget *parent):QFrame(parent)
{
    setFrameShape(QFrame::StyledPanel);
    QHBoxLayout *l=new QHBoxLayout(this);
    l->setContentsMargins(6,4,4,4);
    text=new QLabel(this);
    text->setWordWrap(true);
    text->setTextFormat(Qt::RichText);
    l->addWidget(text,1);
    button=new QPushButton(look::icon("document-save"),"Turn them on...",this);
    button->setToolTip("Opens Settings, PPP with the receiver's daily RINEX files ticked.");
    connect(button,&QPushButton::clicked,this,&DailyFilesNote::turn_on_requested);
    l->addWidget(button);
    refresh(false);
}

void DailyFilesNote::refresh(bool empty)
{
    ReceiverSettings s;
    s.load();
    setVisible(!s.obs_daily_on);
    if(s.obs_daily_on)return;
    text->setText(QString(empty?"<b>No days yet.</b> ":"")+"The receiver's daily files are <b>off</b>: no new days come here.");
}
