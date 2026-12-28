#include "statetab.h"
#include "look.h"
#include "mapdatum.h"
#include "timeshown.h"

#include <cmath>
#include <QDateTime>
#include <QHeaderView>
#include <QLabel>
#include <QTableWidget>
#include <QTimeZone>
#include <QVBoxLayout>

#include <cmath>

//(GPS week and seconds to UTC: GPS time is 18 s ahead of UTC)
static QDateTime utc_of_gps(int week,double tow)
{
    const QDateTime e(QDate(1980,1,6),QTime(0,0),QTimeZone::utc());
    return e.addMSecs((qint64)std::llround((week*604800.0+tow-18)*1000));
}

//(as the times are shown, UTC, local time in brackets if chosen
//(timeshown.h): "today 08:30 UTC", "7 Dec 2026 08:30 UTC (7 Dec 21:30 NZDT)";
//today is UTC's)
static QString when(int week,double tow)
{
    if((week<=0)||!std::isfinite(tow))return "not known";
    const QDateTime d=utc_of_gps(week,tow);
    if(d.date()==QDateTime::currentDateTimeUtc().date())return "today "+TimeShown::time(d,false);
    return TimeShown::date_time(d,false);
}

//(an age, s: old, or ahead for an almanac's reference time still to come)
static QString age(double s)
{
    if(!std::isfinite(s))return QString();
    const bool ahead=s<0;
    s=std::abs(s);
    QString t;
    if(s<3600)t=QString("%1 min").arg(std::round(s/60));
    else if(s<2*86400)t=QString("%1 h").arg(s/3600,0,'f',1);
    else t=QString("%1 days").arg(s/86400,0,'f',1);
    return t+(ahead?" ahead":" old");
}

StateTab::StateTab(QWidget *parent):QWidget(parent)
{
    QVBoxLayout *l=new QVBoxLayout(this);
    head=new QLabel(this);
    head->setWordWrap(true);
    head->setTextInteractionFlags(Qt::TextSelectableByMouse);
    l->addWidget(head);
    QLabel *t1=new QLabel("<b>What it has learnt about this receiver</b> (worked out again each run; the state's until then)",this);
    l->addWidget(t1);
    learned=new QTableWidget(0,5,this);
    learned->setHorizontalHeaderLabels({"","Value","From","Measured","From how many"});
    learned->verticalHeader()->hide();
    learned->setEditTriggers(QAbstractItemView::NoEditTriggers);
    learned->setSelectionMode(QAbstractItemView::NoSelection);
    learned->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    learned->horizontalHeader()->setStretchLastSection(true);
    //(each table as tall as its rows, the space left below them)
    learned->setSizeAdjustPolicy(QAbstractScrollArea::AdjustToContents);
    learned->setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Maximum);
    l->addWidget(learned);
    QLabel *t2=new QLabel("<b>The satellites' data it holds</b> (for a warm start)",this);
    l->addWidget(t2);
    held=new QTableWidget(0,5,this);
    held->setHorizontalHeaderLabels({"System","Ephemerides","Newest","Almanacs","Newest reference time"});
    held->verticalHeader()->hide();
    held->setEditTriggers(QAbstractItemView::NoEditTriggers);
    held->setSelectionMode(QAbstractItemView::NoSelection);
    held->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    held->horizontalHeader()->setStretchLastSection(true);
    held->setSizeAdjustPolicy(QAbstractScrollArea::AdjustToContents);
    held->setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Maximum);
    l->addWidget(held);
    foot=new QLabel(this);
    foot->setWordWrap(true);
    foot->setTextInteractionFlags(Qt::TextSelectableByMouse);
    l->addWidget(foot);
    l->addStretch(1);
}

void StateTab::show_state(const StateInfo &st,const QString &what)
{
    QString h=QString("<b>State:</b> %1 (%2)").arg(st.dir.isEmpty()?QString("none: it isn't loaded or saved"):st.dir.toHtmlEscaped(),what);
    if(st.from_receiver)h+=" &mdash; from the receiver, as it would save it now";
    else if(st.saved_ms>0)h+=" &mdash; read from the folder, written "+TimeShown::date_time(QDateTime::fromMSecsSinceEpoch(st.saved_ms,QTimeZone::utc()),false);
    else if(!st.have)h+=" &mdash; nothing there yet";
    look::set_text(head,h);
    struct Name
    {
        const char *key,*what,*fmt,*unit,*how;
    };
    static const Name names[]={
        {"oscillator_offset_hz","Its oscillator's offset","%.0f","Hz","satellites"},
        {"galileo_minus_gps_m","Galileo delayed against GPS (on top of GST-GPS)","%.2f","m","fixes"},
        {"beidou_minus_gps_m","BeiDou B1C delayed against GPS (on top of BDT-GPS)","%.2f","m","fixes"},
        {"qzss_minus_gps_m","QZSS's clock against GPS's in its ranges","%.2f","m","fixes"},
        {"l1c_minus_ca_m","L1C delayed against C/A","%.2f","m","satellites"},
        {"lo_minus_sample_clock_hz","The SDR's LO against its sample clock","%.1f","Hz",""}};
    learned->setRowCount(0);
    for(const Name &n:names)
    {
        const StateInfo::Learned *x=nullptr;
        for(const StateInfo::Learned &l:st.learned)if(l.key==n.key)x=&l;
        const int r=learned->rowCount();
        learned->insertRow(r);
        learned->setItem(r,0,new QTableWidgetItem(n.what));
        if(!x)
        {
            learned->setItem(r,1,new QTableWidgetItem(QString::fromUtf8("—")));
            learned->setItem(r,2,new QTableWidgetItem("not learnt yet"));
            continue;
        }
        //(a delay not learnt this run yet: the filters work it out from the
        //first fix, and it's learnt from 5 minutes after, once they've
        //settled. Their value now beside the state's, or alone)
        const bool known=std::isfinite(x->value),settling=std::isfinite(x->now);
        const QString now_txt=settling?QString::asprintf(n.fmt,x->now)+" "+n.unit:QString();
        learned->setItem(r,1,new QTableWidgetItem(known?QString::asprintf(n.fmt,x->value)+" "+n.unit:now_txt));
        QString from=x->this_run?QString("this run"):(known?QString("the state"):QString("the filters now, settling"));
        if(known&&settling)from+=QString(" (the filters now ")+now_txt+", settling)";
        QTableWidgetItem *fi=new QTableWidgetItem(from);
        if(settling)fi->setToolTip("the position filters work this out from the first fix; it's learnt (and kept in the state)\n"
                                   "from their fixes 5 minutes or more after the first, once they've settled");
        learned->setItem(r,2,fi);
        const bool lo=QString(n.key)=="lo_minus_sample_clock_hz";
        learned->setItem(r,3,new QTableWidgetItem((!known||(lo&&x->this_run))?QString("now"):when(x->week,x->tow)));
        learned->setItem(r,4,new QTableWidgetItem((x->n>0)?QString("%1 %2").arg(x->n).arg(n.how):QString()));
    }
    static const char sys[]="GECJ";
    static const char *sys_name[]={"GPS","Galileo","BeiDou","QZSS"};
    held->setRowCount(0);
    for(int i=0;i<4;i++)
    {
        const StateInfo::Held *x=nullptr;
        for(const StateInfo::Held &h:st.held)if(h.sys==QChar(sys[i]))x=&h;
        const int r=held->rowCount();
        held->insertRow(r);
        QTableWidgetItem *it=new QTableWidgetItem(sys_name[i]);
        it->setForeground(look::system_colour(QChar(sys[i])));
        held->setItem(r,0,it);
        if(!x)continue;
        held->setItem(r,1,new QTableWidgetItem(QString::number(x->eph)));
        held->setItem(r,2,new QTableWidgetItem(x->eph?age(x->eph_age):QString()));
        //(QZSS's almanacs aren't kept: its satellites are found by the searches or from its ephemerides)
        held->setItem(r,3,new QTableWidgetItem((sys[i]=='J')?QString("not kept"):QString::number(x->alm)));
        held->setItem(r,4,new QTableWidgetItem(x->alm?age(x->alm_age):QString()));
    }
    QString f;
    if(!st.from_receiver&&(st.fix_week>0))
    {
        f="<b>Last fix:</b> "+when(st.fix_week,st.fix_tow);
        //(the receiver's own, WGS84 at its time: shown in the default datum
        //(Settings, Map) as the map shows fixes, labelled)
        if(std::isfinite(st.lat))
        {
            const MapDatum *md=MapDatum::shared();
            const double mjd=MapDatum::mjd_of(utc_of_gps(st.fix_week,st.fix_tow));
            const MapDatum::Placed pl=md->place(MapDatum::Wgs84,st.lat,st.lon,st.height,mjd,md->display());
            //(its height said to be above the ellipsoid: everywhere else a
            //bare height is above sea level, NZVD2016's or EGM96's)
            MapDatum::Placed q=pl;
            q.h=qQNaN();
            f+=" at "+md->coordinates_text(q,md->display(),mjd,6).toHtmlEscaped()+
               (std::isfinite(pl.h)?QString(", %1 m above the ellipsoid").arg(pl.h,0,'f',1):QString());
        }
    }
    if(!st.from_receiver&&st.base)f+=QString(f.isEmpty()?"":"; ")+"the base station's surveyed position is kept too";
    look::set_text(foot,f);
}
