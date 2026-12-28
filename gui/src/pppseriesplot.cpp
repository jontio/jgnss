#include "pppseriesplot.h"
#include "pppjob.h"
#include "pppplotgeom.h"

#include <QFontMetricsF>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QToolTip>

#include <algorithm>
#include <cmath>

namespace {

//(the plot's own light colours, as the PPP tab's plan plot has them: it
//reads the same in a dark theme, a figure on the page)
const QColor kBack(250,251,252),kFrame(207,216,220),kGrid(232,236,239),kText(55,71,79);
const QColor kUsed(21,101,192),kBand(207,226,243),kZero(96,125,139),kDropped(211,47,47),kLeft(158,158,158);
const QColor kSelected(255,224,178);

const double kLeftMargin=58,kRightMargin=12,kTop=4,kAxis=22,kGap=10;

const char *kNames[3]={"East","North","Up"};

//("+1.2 mm", "-42 mm"; a metre and over in m)
QString signed_mm(double m)
{
    if(!std::isfinite(m))return "-";
    const double a=std::fabs(m);
    const QString sign=(m>=0)?"+":"-";
    if(a<0.01)return sign+QString("%1 mm").arg(a*1e3,0,'f',1);
    if(a<1.0)return sign+QString("%1 mm").arg(a*1e3,0,'f',0);
    return sign+QString("%1 m").arg(a,0,'f',2);
}

QString plain_mm(double m)
{
    if(!std::isfinite(m))return "-";
    return QString("%1").arg(m*1e3,0,'f',(std::fabs(m)<0.01)?1:0);
}

}

PppSeriesPlot::PppSeriesPlot(QWidget *parent):QWidget(parent)
{
    setMouseTracking(true);
    setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Expanding);
    empty_note="No processed days yet.";
}

void PppSeriesPlot::set_data(const QVector<Point> &points,const double scatter[3],const double sigma[3],const QString &f)
{
    pts=points;
    for(int c=0;c<3;c++)
    {
        scat[c]=scatter[c];
        sig[c]=sigma[c];
    }
    frame=f;
    first=last=QDate();
    for(const Point &p:pts)
    {
        if(!p.day.isValid())continue;
        if(!first.isValid()||(p.day<first))first=p.day;
        if(!last.isValid()||(p.day>last))last=p.day;
    }
    rescale();
    update();
}

void PppSeriesPlot::clear(const QString &why)
{
    pts.clear();
    first=last=QDate();
    empty_note=why;
    update();
}

void PppSeriesPlot::set_selected(const QDate &d)
{
    if(selected==d)return;
    selected=d;
    update();
}

void PppSeriesPlot::rescale()
{
    //(each panel's half height: the used days' values and sigmas and twice
    //the scatter, with room; at least a mm; on a 1-2-5 grid. Days not used
    //don't count: one bad day would squash the rest)
    for(int c=0;c<3;c++)
    {
        double m=0;
        bool any=false;
        for(const Point &p:pts)
        {
            if((p.kind!=Point::Used)&&(p.kind!=Point::UsedProvisional))continue;
            if(!std::isfinite(p.d[c]))continue;
            any=true;
            m=std::max(m,std::fabs(p.d[c])+(std::isfinite(p.s[c])?p.s[c]:0.0));
        }
        //(nothing used: whatever there is)
        if(!any)
            for(const Point &p:pts)
                if(std::isfinite(p.d[c]))m=std::max(m,std::fabs(p.d[c])+(std::isfinite(p.s[c])?p.s[c]:0.0));
        if(std::isfinite(scat[c]))m=std::max(m,2.0*scat[c]);
        m=std::max(m*1.12,0.001);
        const double step=pppplotgeom::nice_step(m/2.0);
        half[c]=std::ceil(m/step-1e-9)*step;
    }
}

QRectF PppSeriesPlot::panel(int c) const
{
    const double w=std::max(10.0,width()-kLeftMargin-kRightMargin);
    const double ph=std::max(20.0,(height()-kTop-kAxis-2*kGap)/3.0);
    return QRectF(kLeftMargin,kTop+c*(ph+kGap),w,ph);
}

double PppSeriesPlot::x_of(const QDate &d) const
{
    const QRectF r=panel(0);
    if(!first.isValid()||!d.isValid())return r.center().x();
    //(a day's middle; at least three days across, so one day isn't a wall)
    double a=-0.5,b=first.daysTo(last)+0.5;
    if(b-a<3.0)
    {
        const double mid=(a+b)/2;
        a=mid-1.5;
        b=mid+1.5;
    }
    return r.left()+(first.daysTo(d)-a)/(b-a)*r.width();
}

QDate PppSeriesPlot::day_at(const QPointF &p) const
{
    if(pts.isEmpty()||(p.x()<kLeftMargin-4))return QDate();
    QDate best;
    double bd=9.0;
    for(const Point &q:pts)
    {
        const double d=std::fabs(x_of(q.day)-p.x());
        if(d<bd)
        {
            bd=d;
            best=q.day;
        }
    }
    return best;
}

void PppSeriesPlot::mousePressEvent(QMouseEvent *e)
{
    const QDate d=day_at(e->position());
    if(d.isValid())
    {
        set_selected(d);
        emit day_clicked(d);
    }
    QWidget::mousePressEvent(e);
}

void PppSeriesPlot::mouseMoveEvent(QMouseEvent *e)
{
    const QDate d=day_at(e->position());
    if(!d.isValid())
    {
        QToolTip::hideText();
        return;
    }
    for(const Point &p:pts)
    {
        if(p.day!=d)continue;
        QString t=pppjob::day_name(d)+"\n";
        for(int c=0;c<3;c++)
            t+=QString("%1 %2 ± %3 mm\n").arg(QString::fromLatin1(kNames[c]),signed_mm(p.d[c]),plain_mm(p.s[c]));
        t+=p.note;
        QToolTip::showText(e->globalPosition().toPoint(),t,this);
        break;
    }
}

void PppSeriesPlot::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(),kBack);
    p.setPen(QPen(kFrame,1));
    p.drawRect(QRectF(rect()).adjusted(0.5,0.5,-0.5,-0.5));
    const QFont base_font=p.font();
    QFont tiny=base_font;
    tiny.setPointSizeF(std::max(7.0,base_font.pointSizeF()-1.0));
    if(pts.isEmpty())
    {
        p.setPen(kText);
        p.drawText(rect().adjusted(12,12,-12,-12),Qt::AlignCenter|Qt::TextWordWrap,empty_note);
        return;
    }
    const QFontMetricsF fm(tiny);
    //(the selected day: a light column through every panel)
    if(selected.isValid())
    {
        const double x=x_of(selected);
        const QRectF top=panel(0),bottom=panel(2);
        p.fillRect(QRectF(x-4,top.top(),8,bottom.bottom()-top.top()),kSelected);
    }
    for(int c=0;c<3;c++)
    {
        const QRectF r=panel(c);
        const double hr=half[c];
        auto y_of=[&](double v){return r.center().y()-v/hr*(r.height()/2.0);};
        //(the grid: a 1-2-5 step, about two lines each side)
        const double step=pppplotgeom::nice_step(hr/2.0);
        p.setFont(tiny);
        for(double v=-std::floor(hr/step+1e-9)*step;v<=hr+1e-12;v+=step)
        {
            const double y=y_of(v);
            p.setPen(QPen(kGrid,1));
            p.drawLine(QPointF(r.left(),y),QPointF(r.right(),y));
            p.setPen(kText);
            const QString lab=QString::number(std::fabs(v)<step*1e-6?0.0:v*1e3,'f',(step<0.001)?1:0);
            //(kept within its panel: the top and bottom lines' labels met
            //the next panel's)
            const double ty=std::clamp(y-fm.height()/2,r.top(),std::max(r.top(),r.bottom()-fm.height()));
            p.drawText(QRectF(2,ty,kLeftMargin-8,fm.height()),Qt::AlignRight|Qt::AlignVCenter,lab);
        }
        //(the day-to-day scatter about the combined position)
        if(std::isfinite(scat[c]))
        {
            const double s=std::min(scat[c],hr);
            p.fillRect(QRectF(r.left(),y_of(s),r.width(),y_of(-s)-y_of(s)),kBand);
        }
        //(the combined position)
        p.setPen(QPen(kZero,1.2,Qt::DashLine));
        p.drawLine(QPointF(r.left(),y_of(0)),QPointF(r.right(),y_of(0)));
        p.setPen(QPen(kFrame,1));
        p.setBrush(Qt::NoBrush);
        p.drawRect(r);
        //(each day: its sigma bar and its mark; one beyond the scale at the
        //edge, an arrow with its value)
        for(const Point &q:pts)
        {
            if(!std::isfinite(q.d[c]))continue;
            const double x=x_of(q.day);
            const bool used=(q.kind==Point::Used)||(q.kind==Point::UsedProvisional);
            const QColor col=used?kUsed:((q.kind==Point::Dropped)?kDropped:kLeft);
            const double v=q.d[c];
            const bool off=std::fabs(v)>hr;
            if(std::isfinite(q.s[c])&&!off)
            {
                const double a=std::max(-hr,v-q.s[c]),b=std::min(hr,v+q.s[c]);
                p.setPen(QPen(col,1.1));
                p.drawLine(QPointF(x,y_of(a)),QPointF(x,y_of(b)));
                if(v-q.s[c]>-hr)p.drawLine(QPointF(x-2.5,y_of(a)),QPointF(x+2.5,y_of(a)));
                if(v+q.s[c]<hr)p.drawLine(QPointF(x-2.5,y_of(b)),QPointF(x+2.5,y_of(b)));
            }
            if(off)
            {
                //(an arrow at the edge it's beyond, its value beside it)
                const double ye=(v>0)?r.top()+2:r.bottom()-2;
                const double dir=(v>0)?1.0:-1.0;
                QPainterPath tri;
                tri.moveTo(x,ye);
                tri.lineTo(x-4.5,ye+dir*8);
                tri.lineTo(x+4.5,ye+dir*8);
                tri.closeSubpath();
                p.setPen(Qt::NoPen);
                p.setBrush(col);
                p.drawPath(tri);
                p.setPen(col);
                p.setFont(tiny);
                p.drawText(QPointF(x+6,ye+dir*8+((v>0)?fm.ascent()/2:0)),signed_mm(v));
                continue;
            }
            const QPointF at(x,y_of(v));
            if(q.kind==Point::Dropped)
            {
                p.setPen(QPen(col,2.0,Qt::SolidLine,Qt::RoundCap));
                p.drawLine(at+QPointF(-4,-4),at+QPointF(4,4));
                p.drawLine(at+QPointF(-4,4),at+QPointF(4,-4));
            }
            else if(q.kind==Point::LeftOut)
            {
                p.setPen(QPen(col,1.4));
                p.setBrush(kBack);
                p.drawRect(QRectF(at.x()-3.5,at.y()-3.5,7,7));
            }
            else
            {
                p.setPen(QPen(col,1.6));
                p.setBrush((q.kind==Point::UsedProvisional)?kBack:col);
                p.drawEllipse(at,3.6,3.6);
            }
        }
        //(its name, the scatter and the mean's sigma)
        QString title=QString("%1 (mm)").arg(QString::fromLatin1(kNames[c]));
        if(std::isfinite(scat[c]))title+=QString(" · day-to-day scatter %1").arg(scat[c]*1e3,0,'f',1);
        if(std::isfinite(sig[c]))title+=QString(" · combined σ %1").arg(sig[c]*1e3,0,'f',1);
        p.setFont(tiny);
        const QRectF tr(r.left()+6,r.top()+2,fm.horizontalAdvance(title)+8,fm.height()+2);
        p.fillRect(tr,QColor(250,251,252,215));
        p.setPen(kText);
        p.drawText(tr.adjusted(4,0,0,0),Qt::AlignLeft|Qt::AlignVCenter,title);
    }
    //(the date axis under the last panel: days, weeks, months or years as
    //they fit, about 70 px apart)
    const QRectF r=panel(2);
    p.setFont(tiny);
    p.setPen(kText);
    const int span=first.daysTo(last)+1;
    const double px_day=r.width()/std::max(3.0,(double)span);
    const double want=fm.horizontalAdvance("30 Dec 2026")+14;
    QVector<QDate> ticks;
    QString format="d MMM";
    const double days_per_label=want/std::max(1e-6,px_day);
    if(days_per_label<=1.0)for(QDate d=first;d<=last;d=d.addDays(1))ticks<<d;
    else if(days_per_label<=2.0){for(QDate d=first;d<=last;d=d.addDays(1))if(d.toJulianDay()%2==0)ticks<<d;}
    else if(days_per_label<=7.0){for(QDate d=first;d<=last;d=d.addDays(1))if(d.dayOfWeek()==1)ticks<<d;}
    else if(days_per_label<=14.0){for(QDate d=first;d<=last;d=d.addDays(1))if((d.dayOfWeek()==1)&&((d.toJulianDay()/7)%2==0))ticks<<d;}
    else
    {
        //(the first of a month, every 1, 3 or 12 months)
        const int every=(days_per_label<=31)?1:((days_per_label<=92)?3:12);
        format=(every==12)?"yyyy":"MMM yyyy";
        for(QDate d(first.year(),first.month(),1);d<=last;d=d.addMonths(1))
            if((d>=first)&&(((d.month()-1)%every)==0))ticks<<d;
    }
    //(the days' time system, "UTC", at the axis's start, always, as the Plots
    //tab's time axis has it; the days' labels kept clear of it. Until 9 Dec
    //2026 afternoon "UTC days" only at the right, left out whenever the last
    //day's label reached there: with a few days, every day labelled, it was
    //never drawn)
    const QString utc_word("UTC");
    const double utc_x=r.left()-kLeftMargin+4;
    p.setPen(kZero);
    p.drawText(QPointF(utc_x,r.bottom()+6+fm.ascent()),utc_word);
    for(const QDate &d:ticks)
    {
        const double x=x_of(d);
        p.setPen(QPen(kFrame,1));
        p.drawLine(QPointF(x,r.bottom()),QPointF(x,r.bottom()+4));
        p.setPen(kText);
        const QString t=d.toString(format);
        const double tw=fm.horizontalAdvance(t);
        const double lo=utc_x+fm.horizontalAdvance(utc_word)+8,hi=std::max(lo,r.right()-tw);
        const double tx=std::clamp(x-tw/2,lo,hi);
        p.drawText(QPointF(tx,r.bottom()+6+fm.ascent()),t);
    }
    //(what they're compared in, at the right, when there's room)
    if(!frame.isEmpty())
    {
        const QString t="in "+frame+", from the combined position";
        const double tw=fm.horizontalAdvance(t);
        if(ticks.isEmpty()||(x_of(ticks.last())+fm.horizontalAdvance(ticks.last().toString(format))/2+12<r.right()-tw))
        {
            p.setPen(kZero);
            p.drawText(QPointF(r.right()-tw,r.bottom()+6+fm.ascent()),t);
        }
    }
}
