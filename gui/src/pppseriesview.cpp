#include "pppseriesview.h"
#include "heights.h"
#include "look.h"
#include "points.h"
#include "pppseriesplot.h"
#include "timeshown.h"

#include <QCheckBox>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QMenu>
#include <QPainter>
#include <QPushButton>
#include <QSettings>
#include <QSplitter>
#include <QTableWidget>
#include <QTimeZone>
#include <QVBoxLayout>

#include <cmath>

namespace {

enum Col {ColDay,ColProducts,ColAr,ColHours,ColSats,ColShown,ColOwn,ColEpoch,ColSigma,ColFrom,ColStatus,ColCount};

//(the table's marks, painted so they're the same on every system: a green
//tick for a day used, an amber clock for a provisional one used, a red cross
//for one dropped, a grey dash for one left out)
QPixmap mark(int kind)
{
    QPixmap pm(16,16);
    pm.fill(Qt::transparent);
    QPainter p(&pm);
    p.setRenderHint(QPainter::Antialiasing);
    switch(kind)
    {
    case 0:
        p.setPen(QPen(QColor(46,125,50),2.2,Qt::SolidLine,Qt::RoundCap,Qt::RoundJoin));
        p.drawLine(QPointF(3.5,8.5),QPointF(6.8,12.2));
        p.drawLine(QPointF(6.8,12.2),QPointF(13,3.8));
        break;
    case 1:
        p.setPen(QPen(QColor(230,145,0),1.6));
        p.setBrush(QColor(255,236,179));
        p.drawEllipse(QRectF(2,2,12,12));
        p.setPen(QPen(QColor(150,90,0),1.4,Qt::SolidLine,Qt::RoundCap));
        p.drawLine(QPointF(8,8),QPointF(8,4.5));
        p.drawLine(QPointF(8,8),QPointF(10.8,9.6));
        break;
    case 2:
        p.setPen(QPen(QColor(211,47,47),2.2,Qt::SolidLine,Qt::RoundCap));
        p.drawLine(QPointF(4,4),QPointF(12,12));
        p.drawLine(QPointF(12,4),QPointF(4,12));
        break;
    default:
        p.setPen(QPen(QColor(158,158,158),2.2,Qt::SolidLine,Qt::RoundCap));
        p.drawLine(QPointF(4,8),QPointF(12,8));
        break;
    }
    return pm;
}

//(a position as the table and the panel give it: latitude and longitude to
//9 decimals (0.1 mm) and the ellipsoidal height to 0.1 mm; placed in a grid
//view (GRID: NZTM2000, UTM), its northing and easting (MapDatum::grid_xy),
//UTM's with its zone)
QString position_text(double lat,double lon,double h,MapDatum::Display d,bool grid)
{
    if(!std::isfinite(lat)||!std::isfinite(lon))return "-";
    const QString hh=std::isfinite(h)?QString(", %1").arg(h,0,'f',4):QString();
    double e=0,n=0;
    QString zone;
    if(grid&&MapDatum::grid_xy(d,lat,lon,e,n,&zone))
        return QString("N %1, E %2%3%4").arg(n,0,'f',4).arg(e,0,'f',4).arg(hh,zone.isEmpty()?QString():" ("+zone+")");
    return QString("%1, %2%3").arg(lat,0,'f',9).arg(lon,0,'f',9).arg(hh);
}

//("1.9, 1.5, 5.1" mm; signed: "+1.2, -0.4, +3.0")
QString three_mm(const double v[3],bool sign)
{
    QStringList t;
    for(int c=0;c<3;c++)
    {
        if(!std::isfinite(v[c])){t<<"-";continue;}
        const double mm=v[c]*1e3;
        const int dp=(std::fabs(mm)<100)?1:0;
        t<<((sign&&(mm>=0))?"+":"")+QString::number(mm,'f',dp);
    }
    return t.join(", ");
}

QString enu_mm(const double v[3])
{
    if(!std::isfinite(v[0]))return "-";
    return QString("E %1, N %2, U %3 mm").arg(v[0]*1e3,0,'f',1).arg(v[1]*1e3,0,'f',1).arg(v[2]*1e3,0,'f',1);
}

//(as the times are shown, UTC, local time in brackets after it if chosen:
//timeshown.h)
QString utc_text(const QDateTime &t,const QString &format="d MMM yyyy HH:mm")
{
    return TimeShown::text(t,format);
}

QLabel *small_label(QWidget *parent)
{
    QLabel *l=new QLabel(parent);
    l->setWordWrap(true);
    l->setTextInteractionFlags(Qt::TextSelectableByMouse);
    QFont f=l->font();
    f.setPointSizeF(std::max(7.0,f.pointSizeF()-1.0));
    l->setFont(f);
    return l;
}

}

PppSeriesView::PppSeriesView(SurveyPoints *pts,QWidget *parent):QWidget(parent),points(pts)
{
    {
        QSettings st;
        for(const QString &d:st.value("ppp_series/excluded").toStringList())
        {
            const QDate day=QDate::fromString(d,Qt::ISODate);
            if(day.isValid())excluded.insert(day);
        }
    }
    QVBoxLayout *v=new QVBoxLayout(this);
    v->setContentsMargins(0,0,0,0);
    summary=new QLabel(this);
    summary->setObjectName("ppp_series_summary");
    summary->setWordWrap(true);
    summary->setTextInteractionFlags(Qt::TextSelectableByMouse);
    v->addWidget(summary);
    //(the days' plot on top, under it the chosen day's own plot (the tab's:
    //set_day_plot) and the table)
    vsplit=new QSplitter(Qt::Vertical,this);
    vsplit->setObjectName("ppp_series_split");
    vsplit->setChildrenCollapsible(false);
    plot=new PppSeriesPlot(vsplit);
    plot->setObjectName("ppp_series_plot");
    low=new QSplitter(Qt::Horizontal,vsplit);
    low->setObjectName("ppp_series_low");
    low->setChildrenCollapsible(false);
    table=new QTableWidget(0,ColCount,low);
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    table->setSelectionMode(QAbstractItemView::SingleSelection);
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->verticalHeader()->setVisible(false);
    table->setAlternatingRowColors(true);
    table->setWordWrap(false);
    table->setContextMenuPolicy(Qt::CustomContextMenu);
    table->horizontalHeader()->setStretchLastSection(true);
    table->horizontalHeader()->setHighlightSections(false);
    table->setMinimumHeight(110);
    {
        const struct {const char *head,*tip;} cols[ColCount]=
        {
            {"Day (UTC)","the UTC day and its GPS day's number (the newest first): GPS days, as the files and products "
                         "are, are UTC's within 18 s. The mark: used (a tick), not final yet (a clock), dropped as "
                         "far off (a cross), left out (a dash)"},
            {"Products","the products the day was made with: Preliminary within hours, Rapid the next day, Final in one to two weeks"},
            {"AR","ambiguity resolution: fixed or float (off: not asked for)"},
            {"Hours","hours of data used"},
            {"Sats","satellites used, every system"},
            {"Default datum",""},
            {"ITRF2020 (its own)","the run's own position: the products' frame (IGS20, which is ITRF2020) at the day's "
                                  "mean epoch: latitude, longitude (degrees) and height above the ellipsoid (m)"},
            {"Epoch (UTC)","the time its ITRF2020 position is at: the middle of the day's data (its mean epoch), in UTC. A "
                           "position in ITRF2020 has an epoch because ITRF2020's coordinates move with the plate"},
            {"σ E, N, U (mm)","each day's 1 sigma, as its run gave it, which weighs it in the combined position: the day's own "
                              "estimate from its residuals in hour blocks (from 8 December 2026); a day processed before has "
                              "the formal one times the square root of its residual k, smaller, and is processed again for its "
                              "own. A day's tooltip says which it has"},
            {"From combined (mm)","east, north and up from the combined position, in the datum the days are compared in"},
            {"Status","used, not final yet (and why), dropped as far off (and why), or left out"}
        };
        for(int c=0;c<ColCount;c++)
        {
            QTableWidgetItem *h=new QTableWidgetItem(cols[c].head);
            h->setToolTip(cols[c].tip);
            table->setHorizontalHeaderItem(c,h);
        }
    }

    plot->setToolTip("Each day from the combined position (dashed), with its 1 sigma; the band is the days' scatter.\n"
                     "Filled: used. Hollow: not final yet. Red cross: dropped. Grey: left out. Click a day to choose it.");
    //(the tab puts it in its panel on the right)
    QGroupBox *g=new QGroupBox("Combined position",this);
    g->setObjectName("ppp_combined");
    combined=g;
    QVBoxLayout *gv=new QVBoxLayout(g);
    c_head=new QLabel(g);
    {
        QFont f=c_head->font();
        f.setBold(true);
        c_head->setFont(f);
    }
    c_head->setWordWrap(true);
    c_head->setTextInteractionFlags(Qt::TextSelectableByMouse);
    gv->addWidget(c_head);
    QGridLayout *gg=new QGridLayout;
    gg->setColumnStretch(1,1);
    gg->setVerticalSpacing(3);
    auto name=[&](const QString &t,int row)
    {
        QLabel *k=new QLabel(t,g);
        QFont f=k->font();
        f.setBold(true);
        k->setFont(f);
        gg->addWidget(k,row,0,Qt::AlignRight|Qt::AlignTop);
        return k;
    };
    auto value=[&](int row)
    {
        QLabel *l=new QLabel(g);
        l->setWordWrap(true);
        l->setTextInteractionFlags(Qt::TextSelectableByMouse);
        gg->addWidget(l,row,1);
        return l;
    };
    c_datum=name("Default datum",0);
    c_position=value(0);
    c_msl_name=name("Above sea level",1);
    c_msl=value(1);
    name("Epoch",2);
    c_epoch=value(2);
    name("1 sigma",3);
    c_sigma=value(3);
    name("Scatter",4);
    c_scatter=value(4);
    gv->addLayout(gg);
    finals_only=new QCheckBox("Final days only",g);
    finals_only->setObjectName("ppp_finals_only");
    finals_only->setToolTip("Combine only the days whose results won't change. The others stay in the table and the plot, greyed.");
    finals_only->setChecked(QSettings().value("ppp_series/finals_only",false).toBool());
    gv->addWidget(finals_only);
    c_provisional=small_label(g);
    gv->addWidget(c_provisional);
    c_dropped=small_label(g);
    c_dropped->setTextFormat(Qt::RichText);
    gv->addWidget(c_dropped);
    QHBoxLayout *bl=new QHBoxLayout;
    map_b=new QPushButton(look::icon("applications-internet"),"Show on map",g);
    map_b->setToolTip("put the combined position and its 1-sigma ellipse on the Map tab (a right click on it there clears it)");
    point_b=new QPushButton(look::icon("flag-green"),"Save as survey point",g);
    point_b->setToolTip("add the combined position to the survey points in the default datum (Settings, Map), with its "
                        "epoch, the days it's from, its sigma and the days' scatter");
    bl->addWidget(map_b);
    bl->addWidget(point_b);
    bl->addStretch(1);
    gv->addLayout(bl);
    c_status=small_label(g);
    gv->addWidget(c_status);
    c_note=small_label(g);
    gv->addWidget(c_note);
    low->addWidget(table);
    vsplit->addWidget(plot);
    vsplit->addWidget(low);
    vsplit->setStretchFactor(0,3);
    vsplit->setStretchFactor(1,2);
    vsplit->setSizes({560,440});
    //(where the user drags the divider, kept. Until 29 Dec 2026 the table
    //was above the plot: ppp_series/split)
    vsplit->restoreState(QSettings().value("ppp_series/plots").toByteArray());
    connect(vsplit,&QSplitter::splitterMoved,this,[this]{QSettings().setValue("ppp_series/plots",vsplit->saveState());});
    connect(low,&QSplitter::splitterMoved,this,[this]{QSettings().setValue("ppp_series/low",low->saveState());});
    v->addWidget(vsplit,1);

    connect(finals_only,&QCheckBox::toggled,this,[this]{save_choices();recompute();});
    connect(table,&QTableWidget::customContextMenuRequested,this,&PppSeriesView::row_menu);
    connect(table,&QTableWidget::currentCellChanged,this,[this](int row,int,int,int)
    {
        if(filling)return;
        const QTableWidgetItem *d=(row>=0)?table->item(row,ColDay):nullptr;
        plot->set_selected(d?d->data(Qt::UserRole).toDate():QDate());
        if(d)emit day_chosen(d->data(Qt::UserRole+1).toString(),d->data(Qt::UserRole).toDate());
    });
    connect(plot,&PppSeriesPlot::day_clicked,this,[this](const QDate &day)
    {
        const int r=row_of(day);
        if(r<0)return;
        table->setCurrentCell(r,ColDay);
        table->scrollToItem(table->item(r,ColDay));
    });
    connect(map_b,&QPushButton::clicked,this,&PppSeriesView::map_combined);
    connect(point_b,&QPushButton::clicked,this,[this]{save_point();});
    //(the default datum or LINZ's model changed: every day put there again)
    connect(MapDatum::shared(),&MapDatum::changed,this,&PppSeriesView::recompute);
    //(the times shown, local time in brackets or not: Settings, Map)
    connect(TimeShown::shared(),&TimeShown::changed,this,&PppSeriesView::recompute);
    recompute();
}

void PppSeriesView::set_days(const QVector<pppseries::Input> &days,bool auto_rerun)
{
    inputs=days;
    rerun=auto_rerun;
    recompute();
}

int PppSeriesView::row_of(const QDate &day) const
{
    if(!day.isValid())return -1;
    for(int r=0;r<table->rowCount();r++)
    {
        const QTableWidgetItem *d=table->item(r,ColDay);
        if(d&&(d->data(Qt::UserRole).toDate()==day))return r;
    }
    return -1;
}

void PppSeriesView::select_day(const QDate &day)
{
    const int r=row_of(day);
    if(r!=table->currentRow())
    {
        //(filling: what the table says of its own rows isn't a choice made
        //here)
        const bool was=filling;
        filling=true;
        if(r>=0)
        {
            table->setCurrentCell(r,ColDay);
            table->scrollToItem(table->item(r,ColDay));
        }
        else
        {
            table->setCurrentCell(-1,-1);
            table->clearSelection();
        }
        filling=was;
    }
    plot->set_selected((r>=0)?day:QDate());
}

void PppSeriesView::set_day_plot(QWidget *w)
{
    low->insertWidget(0,w);
    low->setStretchFactor(0,0);
    low->setStretchFactor(1,1);
    low->setSizes({300,700});
    low->restoreState(QSettings().value("ppp_series/low").toByteArray());
}

void PppSeriesView::set_run(bool running)
{
    run_going=running;
}

void PppSeriesView::set_product_set(const QString &tag)
{
    product_set=tag;
}

void PppSeriesView::set_excluded(const QDate &day,bool out)
{
    if(out)excluded.insert(day);
    else excluded.remove(day);
    save_choices();
    recompute();
}

void PppSeriesView::set_finals_only(bool on)
{
    finals_only->setChecked(on);
}

void PppSeriesView::save_choices()
{
    QSettings st;
    st.setValue("ppp_series/finals_only",finals_only->isChecked());
    QStringList d;
    for(const QDate &x:excluded)d<<x.toString(Qt::ISODate);
    std::sort(d.begin(),d.end());
    if(d.isEmpty())st.remove("ppp_series/excluded");
    else st.setValue("ppp_series/excluded",d);
}

void PppSeriesView::recompute()
{
    pppseries::Options o;
    o.finals_only=finals_only->isChecked();
    o.excluded=excluded;
    ser=pppseries::build(inputs,*MapDatum::shared(),o,rerun);
    //(the summary: how many days, how many provisional, the datum)
    const MapDatum *md=MapDatum::shared();
    if(ser.rows.isEmpty())
        summary->setText("No processed days yet: choose a day on the right and press Process.");
    else
    {
        int prov=0;
        for(const pppseries::Row &r:ser.rows)if(r.provisional)prov++;
        const QDate a=ser.rows.last().in.day,b=ser.rows.first().in.day;
        QString t=QString("%1 day%2, %3: %4 final%5. Positions in %6.")
            .arg(ser.rows.size()).arg(ser.rows.size()==1?"":"s")
            .arg((a==b)?pppjob::day_short(a):QString("%1 to %2 UTC").arg(a.toString("d MMM yyyy"),b.toString("d MMM yyyy")))
            .arg(ser.rows.size()-prov).arg(prov?QString(", %1 not final yet").arg(prov):QString(),md->display_name(ser.display));
        summary->setText(t);
        summary->setToolTip("Final: final products, nothing missing, all of the day's data. The datum is chosen in Settings, Map.");
    }
    fill_table();
    fill_plot();
    fill_combined();
}

void PppSeriesView::fill_table()
{
    filling=true;
    const QDate keep=(table->currentRow()>=0&&table->item(table->currentRow(),ColDay))
        ?table->item(table->currentRow(),ColDay)->data(Qt::UserRole).toDate():QDate();
    const MapDatum *md=MapDatum::shared();
    const bool grid=MapDatum::grid_display(ser.display);
    {
        QTableWidgetItem *h=table->horizontalHeaderItem(ColShown);
        h->setText(md->display_name(ser.display)+(grid?QString(" (N, E, h)"):QString()));
        h->setToolTip(QString("the day's position in the default datum, %1 (Settings, Map), from its ITRF2020 at its "
                              "epoch, as the map puts it: %2 and height above the ellipsoid (m)")
            .arg(md->display_name(ser.display),grid?QString("northing and easting (m)"):QString("latitude and longitude (degrees)")));
    }
    table->setRowCount(ser.rows.size());
    const QPalette pal=table->palette();
    int select=-1;
    for(int i=0;i<ser.rows.size();i++)
    {
        const pppseries::Row &r=ser.rows[i];
        const pppjob::Result &res=r.in.result;
        auto put=[&](int c,const QString &text,const QString &tip=QString())
        {
            QTableWidgetItem *it=new QTableWidgetItem(text);
            if(!tip.isEmpty())it->setToolTip(tip);
            if((c==ColHours)||(c==ColSats))it->setTextAlignment(Qt::AlignRight|Qt::AlignVCenter);
            table->setItem(i,c,it);
            return it;
        };
        const bool used=(r.use==pppseries::Row::Use::Used);
        const int kind=used?(r.provisional?1:0):((r.use==pppseries::Row::Use::Dropped)?2:3);
        //("Sun 6 Dec 2026 UTC (GPS day 340)", as the Days list and the Result
        //panel name it)
        QTableWidgetItem *day=put(ColDay,pppjob::day_name(r.in.day),
            QString("%1\n%2\n%3").arg(r.in.name,res.station.isEmpty()?QString():"station "+res.station,pppjob::day_tip()));
        day->setIcon(QIcon(mark(kind)));
        day->setData(Qt::UserRole,r.in.day);
        day->setData(Qt::UserRole+1,r.in.name);
        if(r.in.day==keep)select=i;
        {
            QStringList files;
            for(const QString &f:{res.sp3,res.clk,res.erp,res.bia})if(!f.isEmpty())files<<f;
            const QString run_tip=pppjob::product_run_tip(res.set,res.sp3,r.in.day);
            put(ColProducts,pppjob::set_tier_name(res.set),
                pppjob::product_label_cover(res.set,res.sp3)+"\n"+files.join("\n")+
                (run_tip.isEmpty()?QString():"\n\n"+run_tip));
        }
        {
            const QString am=pppjob::ambiguities_text(res);
            put(ColAr,res.ar_state.isEmpty()?QString("off"):res.ar_state,
                am.isEmpty()?QString("ambiguity resolution wasn't asked for"):am);
        }
        put(ColHours,(r.hours>=0)?QString::number(r.hours,'f',1):QString("-"),
            (res.n_epochs>0)?QString("%1 epochs").arg(res.n_epochs):QString());
        {
            QStringList per;
            for(auto it=res.systems.constBegin();it!=res.systems.constEnd();++it)
                per<<QString("%1 %2").arg((it.key().size()==1)?look::system_name(it.key().at(0).toUpper()):it.key()).arg(it.value());
            put(ColSats,(r.satellites>=0)?QString::number(r.satellites):QString("-"),per.join(", "));
        }
        {
            const MapDatum::Placed &p=r.shown;
            QString text=position_text(p.lat,p.lon,p.h,ser.display,grid&&p.in_datum);
            if(!p.in_datum)text+="  (as measured)";
            QString tip=md->how(p,r.mjd,ser.display);
            if(r.shown_from_result)
                tip=QString("shown in NZGD2000 as gnss_ppp converted it (LINZ's deformation model%1): the map has no "
                            "model loaded to convert it with").arg(res.model_version.isEmpty()?QString():" "+res.model_version);
            if(std::isfinite(res.nzvd2016))tip+=QString("\nNZVD2016 height (the run's): %1 m").arg(res.nzvd2016,0,'f',4);
            QTableWidgetItem *it=put(ColShown,text,tip);
            if(!p.in_datum)it->setForeground(pal.color(QPalette::Disabled,QPalette::Text));
        }
        put(ColOwn,position_text(r.lat,r.lon,r.h,ser.display,false),
            QString("ITRF2020 (the products' IGS20) at %1 (the middle of the data), %2").arg(utc_text(r.epoch),
                (res.frame=="apc")?QString("the antenna phase centre"):QString("the antenna reference point")));
        put(ColEpoch,r.epoch.isValid()?TimeShown::text(r.epoch,"d MMM HH:mm"):QString("-"),
            res.epoch.isValid()?QString("the time the ITRF2020 position is at: the middle of the data (its mean epoch), %1")
                                    .arg(utc_text(r.epoch))
                               :QString("the day at noon UTC: the result doesn't give its mean epoch"));
        {
            //(and what it's weighed by when that's more: its formal one
            //times sqrt(k))
            QString tip=pppjob::sigma_tooltip(res);
            bool floored=false;
            for(int c=0;c<3;c++)if(r.weight_sigma[c]!=r.sigma[c])floored=true;
            if(floored)
                tip+=QString("\nIn the combined position it's weighed by its formal sigma times √k, larger: %1 mm.")
                     .arg(three_mm(r.weight_sigma,false));
            put(ColSigma,three_mm(r.sigma,false),tip);
        }
        put(ColFrom,three_mm(r.d,true),std::isfinite(r.d[0])
            ?QString("from the combined position, in %1").arg(ser.combined.frame)
            :QString("not compared with the others"));
        {
            QString st;
            if(used)st=r.provisional?"not final yet: "+r.provisional_why.join("; "):QString("used");
            else
            {
                st=r.use_why;
                if(r.provisional)st+=" (not final yet: "+r.provisional_why.join("; ")+")";
            }
            QString tip=st;
            if(r.provisional)
                tip+=rerun?QString("\nThe automatic re-processing (Settings, PPP: Process again automatically) processes it again by itself "
                                   "as that changes; the table follows.")
                          :QString("\nProcess it again as that changes (a right click here, or Process): the automatic "
                                   "re-processing is off, or the product set isn't Auto.");
            QTableWidgetItem *it=put(ColStatus,st,tip);
            if(r.use==pppseries::Row::Use::Dropped)it->setForeground(QColor(198,40,40));
            //(and on its date, whose mark says it: the status is the last
            //column, off the edge of a narrow window)
            day->setToolTip(day->toolTip().trimmed()+"\n\n"+tip);
        }
        //(one not used greyed. A provisional day is told by its amber clock
        //and its status, not italics: until 10 Dec 2026 its row was in
        //italics, which the user found hard to read)
        for(int c=0;c<ColCount;c++)
        {
            QTableWidgetItem *it=table->item(i,c);
            if(!it)continue;
            if(!used&&(c!=ColStatus))it->setForeground(pal.color(QPalette::Disabled,QPalette::Text));
        }
    }
    table->resizeColumnsToContents();
    //(the rest as wide as they need; a near-real-time run's long name and a
    //long status elided, whole in their tooltips; the status stretches to
    //the table's edge)
    if(table->columnWidth(ColProducts)>210)table->setColumnWidth(ColProducts,210);
    if(table->columnWidth(ColStatus)>240)table->setColumnWidth(ColStatus,240);
    if(select>=0)table->setCurrentCell(select,ColDay);
    else table->clearSelection();
    filling=false;
}

void PppSeriesView::fill_plot()
{
    QVector<PppSeriesPlot::Point> pts;
    for(const pppseries::Row &r:ser.rows)
    {
        if(!std::isfinite(r.d[0]))continue;
        PppSeriesPlot::Point p;
        p.day=r.in.day;
        for(int c=0;c<3;c++)
        {
            p.d[c]=r.d[c];
            p.s[c]=r.sigma[c];
        }
        switch(r.use)
        {
        case pppseries::Row::Use::Used:p.kind=r.provisional?PppSeriesPlot::Point::UsedProvisional:PppSeriesPlot::Point::Used;break;
        case pppseries::Row::Use::Dropped:p.kind=PppSeriesPlot::Point::Dropped;break;
        default:p.kind=PppSeriesPlot::Point::LeftOut;break;
        }
        p.note=(r.use==pppseries::Row::Use::Used)
            ?(r.provisional?"used, not final yet: "+r.provisional_why.join("; "):QString("used"))
            :r.use_why;
        pts<<p;
    }
    if(pts.isEmpty())
    {
        plot->clear(ser.rows.isEmpty()?QString("No processed days yet.")
                                       :(ser.combined.note.isEmpty()?QString("Nothing to plot."):ser.combined.note));
        return;
    }
    plot->set_data(pts,ser.combined.scatter,ser.combined.sigma,ser.combined.frame);
    const int row=table->currentRow();
    const QTableWidgetItem *d=(row>=0)?table->item(row,ColDay):nullptr;
    plot->set_selected(d?d->data(Qt::UserRole).toDate():QDate());
}

void PppSeriesView::fill_combined()
{
    const pppseries::Combined &c=ser.combined;
    const MapDatum *md=MapDatum::shared();
    c_status->clear();
    if(!c.ok)
    {
        c_head->setText(c.note.isEmpty()?QString("No days to combine."):c.note);
        for(QLabel *l:{c_position,c_msl,c_epoch,c_sigma,c_scatter,c_provisional,c_dropped,c_note})l->clear();
        c_msl_name->setVisible(false);
        c_msl->setVisible(false);
        c_provisional->setVisible(false);
        c_dropped->setVisible(false);
        map_b->setEnabled(false);
        point_b->setEnabled(false);
        return;
    }
    const int total=c.days+c.dropped+c.left_out+c.not_placed;
    const QString span=(c.first==c.last)?pppjob::day_short(c.first)
        :QString("%1 to %2 UTC").arg(c.first.toString("d MMM yyyy"),c.last.toString("d MMM yyyy"));
    c_head->setText(QString("%1 of %2 day%3 used, %4").arg(c.days).arg(total).arg(total==1?"":"s").arg(span));
    c_head->setToolTip(QString("the weighted mean of the days used (each weighted by its own sigmas), %1 hours of data")
        .arg(c.hours,0,'f',1));
    //(in the default datum, a grid's as northing and easting; as measured,
    //said, where it can't be)
    const double mjd=MapDatum::mjd_of(c.mean_epoch);
    c_datum->setText(c.shown.in_datum?md->display_name(ser.display):c.frame);
    if(c.shown.in_datum)
    {
        c_position->setText(position_text(c.shown.lat,c.shown.lon,c.shown.h,ser.display,true));
        c_position->setToolTip(md->how(c.shown,mjd,ser.display));
    }
    else
    {
        c_position->setText(position_text(c.lat,c.lon,c.h,ser.display,false)+"\n(as compared: "+c.shown.note+")");
        c_position->setToolTip(QString());
    }
    //(above sea level in the GUI's one system, whatever the default datum:
    //NZVD2016 from NZGD2000, as the runs had the geoid there; elsewhere
    //EGM96's, from the ITRF2020 height, labelled)
    const bool nzvd=c.epoch_free&&std::isfinite(c.geoid_n);
    const bool msl=c.ok&&(nzvd||std::isfinite(c.h));
    c_msl_name->setVisible(msl);
    c_msl->setVisible(msl);
    if(nzvd)
    {
        c_msl->setText(QString("%1 m (NZVD2016)").arg(c.h-c.geoid_n,0,'f',4));
        c_msl->setToolTip(QString("its NZGD2000 height less NZGeoid2016's %1 m there").arg(c.geoid_n,0,'f',4));
    }
    else if(msl)
    {
        const double n=heights::egm96_n(c.lat,c.lon);
        c_msl->setText(QString("%1 m (EGM96)").arg(c.h-n,0,'f',3));
        c_msl->setToolTip(QString("its ITRF2020 height (WGS84's within a few tens of mm) less EGM96's geoid, %1 m there: no "
                                  "NZGD2000 and NZGeoid2016 for these days").arg(n,0,'f',3));
    }
    //(its epoch, as the default datum's view has it: a fixed frame's none
    //(NZGD2000, a plate's: converted from the days' at their epochs);
    //ITRF2020 at its own: the days' mean; as at today: today)
    const pppseries::EpochKind ek=pppseries::epoch_kind(ser.display);
    if(!c.shown.in_datum||(ek==pppseries::EpochKind::Own))
        c_epoch->setText(utc_text(c.mean_epoch)+" (the middle of the days' data: their mean epoch)");
    else if(ek==pppseries::EpochKind::Fixed)
        c_epoch->setText(QString("none: %1 doesn't move with time. From the days' ITRF2020 at their epochs, mean %2")
            .arg(md->display_name(ser.display),utc_text(c.mean_epoch)));
    else
        c_epoch->setText(QString("%1 (as at today); the days' mean %2").arg(MapDatum::mjd_text(md->today(),false),
                                                                           utc_text(c.mean_epoch)));
    c_sigma->setText(enu_mm(c.sigma));
    c_sigma->setToolTip(QString("How well the days agree (never less than the mean's formal %1). Errors that repeat every day, such as multipath, "
        "aren't in it.")
        .arg(enu_mm(c.sigma_formal)));
    c_scatter->setText(std::isfinite(c.scatter[0])?enu_mm(c.scatter)+" day to day":QString("- (one day)"));
    c_scatter->setToolTip("the days' weighted scatter about the combined position (WRMS): their repeatability");
    if(c.provisional>0)
    {
        c_provisional->setText(QString("%1 of the days used %2 not final yet: the position may move when %3 processed again "
                                       "(Final days only combines the others).")
            .arg(c.provisional).arg(c.provisional==1?"is":"are").arg(c.provisional==1?"it's":"they're"));
        c_provisional->setVisible(true);
    }
    else c_provisional->setVisible(false);
    {
        QStringList lines;
        int shown=0;
        for(const pppseries::Row &r:ser.rows)
        {
            if(r.use!=pppseries::Row::Use::Dropped)continue;
            if(shown++<6)lines<<QString("<b>%1</b> %2").arg(pppjob::day_short(r.in.day,false),r.use_why.toHtmlEscaped());
        }
        if(shown>6)lines<<QString("and %1 more: see the table").arg(shown-6);
        QString t;
        if(!lines.isEmpty())t="Dropped as far off:<br>"+lines.join("<br>");
        else if(!c.judged&&(c.days>1))
            t=QString("Too few days (%1) to look for days far off: %2 or more are needed.").arg(c.days).arg(pppseries::min_days_to_judge);
        else if(c.judged)
            t=QString("None dropped: every day is within %1 times the larger of its own sigma and the days' scatter.")
                .arg(pppseries::drop_k,0,'f',1);
        c_dropped->setText(t);
        c_dropped->setVisible(!t.isEmpty());
    }
    c_note->setText(c.note);
    map_b->setEnabled(true);
    point_b->setEnabled(points!=nullptr);
}

void PppSeriesView::row_menu(const QPoint &at)
{
    QMenu *m=day_menu(table->rowAt(at.y()));
    if(!m)return;
    m->exec(table->viewport()->mapToGlobal(at));
    m->deleteLater();
}

QMenu *PppSeriesView::day_menu(int row)
{
    const QTableWidgetItem *d=(row>=0)?table->item(row,ColDay):nullptr;
    if(!d)return nullptr;
    const QDate day=d->data(Qt::UserRole).toDate();
    const QString name=d->data(Qt::UserRole+1).toString();
    QMenu *menu=new QMenu(this);
    QMenu &m=*menu;
    //(processed again with the product set in Settings, as the Days page's
    //Process: a better tier the hourly look found is named)
    {
        QString t=QString("Process %1 again").arg(pppjob::day_short(day,false));
        const pppseries::Row *r=(row<ser.rows.size())?&ser.rows[row]:nullptr;
        if(run_going)t+=" (a run is going: wait for it to end)";
        else if(product_set!="auto")t+=QString(" with %1 products").arg(pppjob::set_plain_name(product_set));
        else if(r&&pppjob::tier_is_better(r->in.found,r->tier))t+=QString(": its %1 is out").arg(pppjob::tier_word(r->in.found));
        else t+=" with the best products out now";
        QAction *a=m.addAction(t,this,[this,name]{emit process_requested(name);});
        a->setObjectName("ppp_series_process");
        a->setEnabled(!run_going);
        m.addSeparator();
    }
    if(excluded.contains(day))
        m.addAction(QString("Use %1 in the combined position again").arg(pppjob::day_short(day,false)),this,[this,day]{set_excluded(day,false);});
    else
        m.addAction(QString("Leave %1 out of the combined position").arg(pppjob::day_short(day,false)),this,[this,day]{set_excluded(day,true);});
    //(the antenna moved, say: every day before this one out at once)
    QList<QDate> before;
    for(const pppseries::Row &r:ser.rows)if((r.in.day<day)&&!excluded.contains(r.in.day))before<<r.in.day;
    if(!before.isEmpty())
        m.addAction(QString("Leave out the %1 day%2 before %3 (the antenna moved, say)").arg(before.size())
                        .arg(before.size()==1?"":"s").arg(pppjob::day_short(day,false)),this,[this,before]
        {
            for(const QDate &d:before)excluded.insert(d);
            save_choices();
            recompute();
        });
    if(!excluded.isEmpty())
        m.addAction(QString("Use every day again (%1 left out)").arg(excluded.size()),this,[this]
        {
            excluded.clear();
            save_choices();
            recompute();
        });
    return menu;
}

void PppSeriesView::map_combined()
{
    const pppseries::Combined &c=ser.combined;
    if(!c.ok)return;
    //(the Map tab takes ITRF2020 at an epoch: the combined position's at the
    //days' mean epoch, from NZGD2000 by LINZ's model when that's where it is)
    double lat=c.lat,lon=c.lon,h=c.h;
    if(c.epoch_free)
    {
        const MapDatum::Placed it=MapDatum::shared()->place(MapDatum::Nzgd2000,c.lat,c.lon,c.h,
                                                            MapDatum::mjd_of(c.mean_epoch),MapDatum::ShowItrf2020Own);
        if(!it.in_datum)
        {
            c_status->setText("Can't be shown on the map: "+it.note);
            return;
        }
        lat=it.lat;
        lon=it.lon;
        h=it.h;
    }
    emit show_on_map(lat,lon,h,c.sigma[0],c.sigma[1],QString("PPP %1 days").arg(c.days),c.mean_epoch);
    c_status->setText("Shown on the Map tab (a right click on the marker clears it).");
}

bool PppSeriesView::save_point(QString *message)
{
    SurveyPoint sp;
    QString why;
    if(!points)why="no survey points here";
    else if(!pppseries::combined_point(ser,*MapDatum::shared(),sp,why))why=why.isEmpty()?QString("nothing to save"):why;
    else
    {
        points->add(sp);
        const QString t=QString("Saved as the survey point \"%1\" (Points tab), in %2%3.")
            .arg(sp.name,sp.datum,sp.epoch.isEmpty()?QString():
                 ((sp.datum=="NZGD2000")?" (converted from the days' mean epoch, "+
                                          TimeShown::date_time(QDateTime::fromString(sp.epoch,Qt::ISODate),false)+")"
                                        :" at "+TimeShown::date_time(QDateTime::fromString(sp.epoch,Qt::ISODate),false)));
        c_status->setText(t);
        if(message)*message=t;
        return true;
    }
    c_status->setText("Not saved: "+why);
    if(message)*message=why;
    return false;
}
