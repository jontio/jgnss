#include "skytab.h"
#include "look.h"

#include <QHBoxLayout>
#include <QMouseEvent>
#include <QPainter>
#include <QScrollArea>
#include <QSettings>
#include <QSplitter>
#include <QVBoxLayout>
#include <QtMath>
#include <algorithm>
#include <cmath>

static const QColor SKY_BACK(14,22,72);
static const QColor SKY_RING(120,135,190);
static const QColor SKY_TEXT(225,230,245);

static bool known(double v){return std::isfinite(v);}

//------------------------------------------------------------------ SkyPlot

SkyPlot::SkyPlot(QWidget *parent):QWidget(parent)
{
    setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Expanding);
    setMouseTracking(false);
}

QRectF SkyPlot::disk() const
{
    const double m=fontMetrics().height()*2.0;
    const double d=qMin(width(),height())-2*m;
    return QRectF((width()-d)/2,(height()-d)/2,d,d);
}

QPointF SkyPlot::where(double az,double el) const
{
    //north up, east to the right: the zenith in the middle, the horizon the edge
    const QRectF r=disk();
    const double rr=r.width()/2*(90-qBound(0.0,el,90.0))/90;
    const double a=qDegreesToRadians(az);
    return r.center()+QPointF(rr*std::sin(a),-rr*std::cos(a));
}

void SkyPlot::update_from(const Snapshot &s)
{
    //(the receiver started again: the tracks start again)
    if(s.t<t_now-1)
    {
        tracks.clear();
        track_t.clear();
        seen_t.clear();
    }
    sats=s.sats;
    t_now=s.t;
    //(a point of each track every 30 s; none for QZSS's and SBAS's, which
    //hardly move across the sky)
    for(const SatInfo &x:s.sats)
    {
        if(!known(x.el)||!known(x.az)||(x.el<0)||(x.state<2)||(x.sys==QChar('J'))||(x.sys==QChar('S')))continue;
        seen_t[x.id]=s.t;
        auto it=track_t.find(x.id);
        if((it==track_t.end())||(s.t-it.value()>=30))
        {
            QVector<QPointF> &tr=tracks[x.id];
            tr.push_back(QPointF(x.az,x.el));
            if(tr.size()>120)tr.remove(0,tr.size()-120);
            track_t[x.id]=s.t;
        }
    }
    //(a satellite not tracked for a minute, set or lost: its track goes)
    for(auto it=seen_t.begin();it!=seen_t.end();)
    {
        if(s.t-it.value()>60)
        {
            tracks.remove(it.key());
            track_t.remove(it.key());
            it=seen_t.erase(it);
        }
        else ++it;
    }
    update();
}

void SkyPlot::set_selected(const QString &id)
{
    selected=id;
    update();
}

void SkyPlot::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF r=disk();
    const QPointF c=r.center();
    const double R=r.width()/2;
    //the sky
    QRadialGradient g(c,R);
    g.setColorAt(0,SKY_BACK.lighter(130));
    g.setColorAt(1,SKY_BACK);
    p.setPen(QPen(SKY_RING,1.5));
    p.setBrush(g);
    p.drawEllipse(r);
    //rings at 30 and 60 degrees, and the azimuth lines every 30
    QPen dash(SKY_RING,1,Qt::DashLine);
    p.setPen(dash);
    p.setBrush(Qt::NoBrush);
    for(double el:{30.0,60.0})
    {
        const double rr=R*(90-el)/90;
        p.drawEllipse(c,rr,rr);
    }
    for(int az=0;az<360;az+=30)p.drawLine(c,where(az,0));
    //labels: the compass and the azimuths outside, the elevations on the rings
    QFont f=font();
    p.setFont(f);
    p.setPen(palette().color(QPalette::WindowText));
    const double off=fontMetrics().height()*0.9;
    for(int az=0;az<360;az+=30)
    {
        const double a=qDegreesToRadians((double)az);
        const QPointF q=c+QPointF((R+off)*std::sin(a),-(R+off)*std::cos(a));
        QString t;
        switch(az)
        {
        case 0:t="N";break;
        case 90:t="E";break;
        case 180:t="S";break;
        case 270:t="W";break;
        default:t=QString::number(az);
        }
        QFont ff=f;
        ff.setBold(az%90==0);
        p.setFont(ff);
        p.drawText(QRectF(q.x()-30,q.y()-off,60,2*off),Qt::AlignCenter,t);
    }
    p.setFont(f);
    p.setPen(SKY_RING.lighter(130));
    for(double el:{30.0,60.0})
    {
        const QPointF q=where(45,el);
        p.drawText(q+QPointF(3,-3),QString("%1°").arg(el));
    }
    //the tracks (faint, in the C/N0's colour now)
    for(const SatInfo &x:sats)
    {
        const QVector<QPointF> &tr=tracks.value(x.id);
        if(tr.size()<2)continue;
        QColor col=look::cn0_colour(x.cn0);
        col.setAlpha(90);
        p.setPen(QPen(col,2,Qt::SolidLine,Qt::RoundCap));
        QPainterPath path(where(tr[0].x(),tr[0].y()));
        for(int i=1;i<tr.size();i++)path.lineTo(where(tr[i].x(),tr[i].y()));
        p.drawPath(path);
    }
    //the satellites: weakest first, so the strong ones are on top
    QVector<SatInfo> order=sats;
    std::sort(order.begin(),order.end(),[](const SatInfo &a,const SatInfo &b){return (known(a.cn0)?a.cn0:0)<(known(b.cn0)?b.cn0:0);});
    const double mr=qMax(7.0,R/28);
    QFont lf=f;
    lf.setPointSizeF(f.pointSizeF()*0.85);
    lf.setBold(true);
    for(const SatInfo &x:order)
    {
        if(!known(x.el)||!known(x.az)||(x.el<0))continue;
        const QPointF q=where(x.az,x.el);
        p.save();
        p.translate(q);
        const QPainterPath m=look::system_marker(x.sys,mr);
        const QColor col=look::cn0_colour(x.cn0);
        if(x.id==selected)
        {
            //(the one chosen: a ring round it)
            p.setPen(QPen(QColor(255,255,255),2));
            p.setBrush(Qt::NoBrush);
            p.drawEllipse(QPointF(0,0),mr*1.9,mr*1.9);
        }
        if(x.state<2)
        {
            //(still finding it: dashed, empty)
            p.setPen(QPen(QColor(200,200,200),1.5,Qt::DashLine));
            p.setBrush(Qt::NoBrush);
        }
        else if(x.used)
        {
            p.setPen(QPen(col.darker(170),1.2));
            QRadialGradient gg(QPointF(-mr*0.3,-mr*0.3),mr*1.3);
            gg.setColorAt(0,col.lighter(150));
            gg.setColorAt(1,col);
            p.setBrush(gg);
        }
        else
        {
            //(tracked, not in the fix: its outline)
            p.setPen(QPen(col,2));
            p.setBrush(QColor(col.red(),col.green(),col.blue(),60));
        }
        p.drawPath(m);
        if(x.excluded)
        {
            p.setPen(QPen(QColor(240,40,40),2.5));
            p.setBrush(Qt::NoBrush);
            p.drawEllipse(QPointF(0,0),mr*1.5,mr*1.5);
        }
        //its name in a little white box, below right
        p.setFont(lf);
        const QFontMetricsF fm(lf);
        const QString name=x.id;
        const QRectF tb(mr*0.6,mr*0.7,fm.horizontalAdvance(name)+8,fm.height()+2);
        p.setPen(QPen(QColor(40,40,40),1));
        p.setBrush(QColor(255,255,255,(x.state==3)?235:150));
        p.drawRoundedRect(tb,4,4);
        p.setPen(look::system_colour(x.sys).darker(130));
        p.drawText(tb,Qt::AlignCenter,name);
        p.restore();
    }
    //what's what, bottom left: the shapes
    p.setFont(f);
    const QFontMetricsF fm(f);
    double y=height()-fm.height()*6.6;
    for(QChar s:{QChar('G'),QChar('E'),QChar('C'),QChar('J'),QChar('S')})
    {
        p.save();
        p.translate(10+6,y+fm.height()/2);
        p.setPen(QPen(look::system_colour(s).darker(150),1));
        p.setBrush(look::system_colour(s));
        p.drawPath(look::system_marker(s,5));
        p.restore();
        p.setPen(palette().color(QPalette::WindowText));
        p.drawText(QPointF(10+16,y+fm.ascent()),look::system_name(s));
        y+=fm.height()*1.1;
    }
    //and bottom right the colours
    const double x0=width()-150;
    double yy=height()-fm.height()*1.6;
    const double cs[]={15,22,27,35,45};
    const char *lab[]={"<20","20","25","30","40+"};
    for(int i=0;i<5;i++)
    {
        p.setPen(Qt::NoPen);
        p.setBrush(look::cn0_colour(cs[i]));
        p.drawRect(QRectF(x0+i*26,yy,24,8));
        p.setPen(palette().color(QPalette::WindowText));
        p.drawText(QRectF(x0+i*26-4,yy-fm.height(),32,fm.height()),Qt::AlignCenter,lab[i]);
    }
    p.drawText(QRectF(x0,yy+8,130,fm.height()),Qt::AlignCenter,"C/N0 dB-Hz");
}

void SkyPlot::mousePressEvent(QMouseEvent *e)
{
    //the nearest satellite within a marker or two
    const QRectF r=disk();
    const double mr=qMax(7.0,r.width()/2/28);
    QString best;
    double bd=mr*3;
    for(const SatInfo &x:sats)
    {
        if(!known(x.el)||!known(x.az)||(x.el<0))continue;
        const QPointF q=where(x.az,x.el);
        const double d=std::hypot(q.x()-e->position().x(),q.y()-e->position().y());
        if(d<bd)
        {
            bd=d;
            best=x.id;
        }
    }
    if(!best.isEmpty())emit sat_chosen(best);
}

//------------------------------------------------------------------ Cn0Bars

Cn0Bars::Cn0Bars(QWidget *parent):QWidget(parent)
{
    setSizePolicy(QSizePolicy::Preferred,QSizePolicy::Minimum);
}

int Cn0Bars::row_h() const
{
    return fontMetrics().height()+6;
}

QSize Cn0Bars::sizeHint() const
{
    return QSize(260,qMax(1,(int)sats.size())*row_h()+row_h()+8);
}

void Cn0Bars::update_from(const Snapshot &s)
{
    //(in order of their names, BeiDou, Galileo, GPS, QZSS, SBAS, each by
    //number: a satellite stays in its place as its C/N0 changes. None below
    //the horizon)
    sats.clear();
    for(const SatInfo &x:s.sats)if(!known(x.el)||(x.el>=0))sats.push_back(x);
    std::sort(sats.begin(),sats.end(),[](const SatInfo &a,const SatInfo &b){return a.id<b.id;});
    updateGeometry();
    update();
}

void Cn0Bars::set_selected(const QString &id)
{
    selected=id;
    update();
}

void Cn0Bars::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const int h=row_h();
    const QFontMetrics fm(font());
    const int name_w=fm.horizontalAdvance("G00 ")+16;
    const int val_w=fm.horizontalAdvance("00.0 ");
    const double x0=name_w,w=width()-name_w-val_w-6;
    //the scale: 15 to 55 dB-Hz, lines every 10
    p.setPen(QPen(palette().color(QPalette::Mid),1,Qt::DotLine));
    for(int v=20;v<=50;v+=10)
    {
        const double x=x0+w*(v-15)/40.0;
        p.drawLine(QPointF(x,4),QPointF(x,height()-h));
        p.setPen(palette().color(QPalette::PlaceholderText));
        p.drawText(QRectF(x-20,height()-h,40,h),Qt::AlignCenter,QString::number(v));
        p.setPen(QPen(palette().color(QPalette::Mid),1,Qt::DotLine));
    }
    int y=4;
    for(const SatInfo &x:sats)
    {
        if(x.id==selected)
        {
            p.setPen(Qt::NoPen);
            p.setBrush(palette().color(QPalette::Highlight).lighter(170));
            p.drawRect(QRectF(0,y,width(),h));
        }
        //its marker and name
        p.save();
        p.translate(8,y+h/2.0);
        p.setPen(Qt::NoPen);
        p.setBrush(look::system_colour(x.sys));
        p.drawPath(look::system_marker(x.sys,4.5));
        p.restore();
        QFont bf=font();
        bf.setBold(true);
        p.setFont(bf);
        p.setPen(look::system_colour(x.sys));
        p.drawText(QRectF(16,y,name_w-16,h),Qt::AlignVCenter|Qt::AlignLeft,x.id);
        p.setFont(font());
        if(known(x.cn0))
        {
            const double f=qBound(0.0,(x.cn0-15)/40.0,1.0);
            QColor col=look::cn0_colour(x.cn0);
            if(!x.used)col.setAlpha(110);
            QLinearGradient g(QPointF(0,y+2),QPointF(0,y+h-2));
            g.setColorAt(0,col.lighter(140));
            g.setColorAt(1,col);
            p.setPen(x.used?QPen(col.darker(150),1):QPen(col,1,Qt::DashLine));
            p.setBrush(g);
            p.drawRoundedRect(QRectF(x0,y+3,w*f,h-6),3,3);
            p.setPen(palette().color(QPalette::WindowText));
            p.drawText(QRectF(x0+w+4,y,val_w,h),Qt::AlignVCenter|Qt::AlignLeft,QString::number(x.cn0,'f',1));
        }
        else
        {
            p.setPen(palette().color(QPalette::PlaceholderText));
            p.drawText(QRectF(x0,y,w,h),Qt::AlignVCenter|Qt::AlignLeft,(x.state==0)?"searching":"pulling in");
        }
        y+=h;
    }
}

void Cn0Bars::mousePressEvent(QMouseEvent *e)
{
    const int i=(int)((e->position().y()-4)/row_h());
    if((i>=0)&&(i<sats.size()))emit sat_chosen(sats[i].id);
}

//------------------------------------------------------------------ SatPanel

SatPanel::SatPanel(QWidget *parent):QWidget(parent)
{
    QVBoxLayout *l=new QVBoxLayout(this);
    l->setContentsMargins(8,8,8,8);
    title=new QLabel(this);
    QFont tf=title->font();
    tf.setPointSizeF(tf.pointSizeF()*1.3);
    tf.setBold(true);
    title->setFont(tf);
    body=new QLabel(this);
    body->setTextFormat(Qt::RichText);
    body->setAlignment(Qt::AlignTop|Qt::AlignLeft);
    body->setTextInteractionFlags(Qt::TextSelectableByMouse);
    l->addWidget(title);
    l->addWidget(body);
    l->addStretch(1);
    //(room for the graph at the bottom)
    l->addSpacing(110);
    show_sat(nullptr,{},{},0);
}

QRect SatPanel::graph_rect() const
{
    return QRect(10,height()-110,width()-20,100);
}

static QString row(const QString &k,const QString &v)
{
    return QString("<tr><td style='color:#666;padding-right:10px'>%1</td><td>%2</td></tr>").arg(k,v);
}

void SatPanel::show_sat(const SatInfo *s,const QVector<QPointF> &cn0,const QVector<QPointF> &res,double t)
{
    cn0_hist=cn0;
    res_hist=res;
    t_now=t;
    const bool other=(s?s->id:QString())!=shown;
    shown=s?s->id:QString();
    if(!s)
    {
        title->setText("Click a satellite");
        look::set_text(body,"<span style='color:#666'>on the sky or its bar, to see what's known about it.</span>",true);
        update();
        return;
    }
    title->setText(QString("<span style='color:%1'>%2</span> <span style='font-weight:normal;font-size:small'>%3 %4</span>")
                   .arg(look::system_colour(s->sys).name(),s->id,look::system_name(s->sys)).arg(s->prn));
    static const char *state[4]={"searching","pulling in","tracking, no time yet","tracking"};
    QString h="<table>";
    const bool sbas=s->sys=='S';
    //(unhealthy: the receiver's call where it sends one, which knows CNAV-2's
    //L1C health and that QZSS's bit 0 is its L6 signal's)
    const bool unhealthy=!sbas&&!s->eph.isEmpty()&&(s->has_healthy?!s->healthy:(s->health!=0));
    h+=row("State",QString(state[qBound(0,s->state,3)])+(s->used?(sbas?" <b style='color:#2e7d32'>its corrections in the fix</b>":" <b style='color:#2e7d32'>in the fix</b>"):
                                                        (s->excluded?" <b style='color:#c62828'>left out (outlier)</b>":(s->masked?" (below a mask)":(unhealthy?" (unhealthy: not used)":"")))));
    if(known(s->cn0))h+=row("C/N0",QString("<b style='color:%1'>%2 dB-Hz</b>").arg(look::cn0_colour(s->cn0).darker(130).name()).arg(s->cn0,0,'f',1));
    if(known(s->el))h+=row("Elevation, azimuth",QString("%1°, %2°").arg(s->el,0,'f',1).arg(s->az,0,'f',1));
    if(known(s->locked_s))h+=row("Locked",QString("%1 s").arg(s->locked_s,0,'f',0));
    if(!s->loop.isEmpty())h+=row("Carrier loop",s->loop+(s->aided?" (aided by the fix)":""));
    if(known(s->doppler))h+=row("Doppler",QString("%1 Hz").arg(s->doppler,0,'f',1));
    if(known(s->res))h+=row("Residual",QString("%1 m").arg(s->res,0,'f',2));
    if(known(s->mp))h+=row("Multipath",QString("%1 m rms").arg(s->mp,0,'f',2));
    if(known(s->iono))h+=row("Ionosphere, troposphere",QString("%1 m, %2 m").arg(s->iono,0,'f',2).arg(s->tropo,0,'f',2));
    if(known(s->pr))h+=row("Pseudorange",QString("%1 m").arg(s->pr,0,'f',3));
    const QString navw=(s->sys=='E')?"I/NAV pages":((s->sys=='C')?"B-CNAV1 frames":(sbas?"messages":"subframes"));
    h+=row("Nav data",QString("%1 %2").arg(s->nav).arg(navw));
    if(sbas)h+=row("Position",(s->eph=="MT9")?QString("where it says it is (MT9)"):((s->eph=="state")?QString("where it was last run (its MT9 not come yet)"):
                                                                                   QString("<span style='color:#c62828'>not known yet (its MT9)</span>")));
    else if(!s->eph.isEmpty())
        h+=row("Ephemeris",QString("%1, IOD %2, %3 min old%4").arg(s->eph).arg(s->iod).arg(known(s->eph_age)?s->eph_age/60:0,0,'f',0).arg(unhealthy?QString(", <b style='color:#c62828'>unhealthy (%1)</b>").arg(s->health):QString()));
    else h+=row("Ephemeris","<span style='color:#c62828'>none yet</span>");
    if(s->time_from_rx)h+=row("Its time","from the receiver's fix");
    h+="</table>";
    look::set_text(body,h,other);
    update();
}

void SatPanel::paintEvent(QPaintEvent *)
{
    if(cn0_hist.size()<2)return;
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QRect r=graph_rect();
    p.setPen(QPen(palette().color(QPalette::Mid),1));
    p.setBrush(palette().color(QPalette::Base));
    p.drawRect(r);
    //the last 10 minutes: C/N0 (15 to 55) and the residual (+-5 m)
    const double t0=t_now-600;
    auto X=[&](double t){return r.left()+r.width()*(t-t0)/600.0;};
    p.setPen(QPen(palette().color(QPalette::Mid),1,Qt::DotLine));
    p.drawLine(QPointF(r.left(),r.center().y()),QPointF(r.right(),r.center().y()));
    QPainterPath a,b;
    bool fa=true,fb=true;
    for(const QPointF &q:cn0_hist)
    {
        if(q.x()<t0)continue;
        const QPointF pt(X(q.x()),r.bottom()-r.height()*qBound(0.0,(q.y()-15)/40.0,1.0));
        if(fa){a.moveTo(pt);fa=false;}else a.lineTo(pt);
    }
    for(const QPointF &q:res_hist)
    {
        if(q.x()<t0)continue;
        const QPointF pt(X(q.x()),r.center().y()-r.height()/2*qBound(-1.0,q.y()/5.0,1.0));
        if(fb){b.moveTo(pt);fb=false;}else b.lineTo(pt);
    }
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(QColor(67,160,71),2));
    p.drawPath(a);
    p.setPen(QPen(QColor(30,136,229),1.5));
    p.drawPath(b);
    p.setPen(palette().color(QPalette::WindowText));
    QFont f=font();
    f.setPointSizeF(f.pointSizeF()*0.85);
    p.setFont(f);
    p.drawText(r.adjusted(4,2,-4,-2),Qt::AlignTop|Qt::AlignLeft,"C/N0 15-55 dB-Hz");
    p.setPen(QColor(30,136,229));
    p.drawText(r.adjusted(4,2,-4,-2),Qt::AlignBottom|Qt::AlignLeft,"residual ±5 m");
    p.setPen(palette().color(QPalette::PlaceholderText));
    p.drawText(r.adjusted(4,2,-4,-2),Qt::AlignBottom|Qt::AlignRight,"last 10 minutes");
}

//------------------------------------------------------------------ SkyTab

SkyTab::SkyTab(QWidget *parent):QWidget(parent)
{
    QHBoxLayout *l=new QHBoxLayout(this);
    QSplitter *sp=new QSplitter(Qt::Horizontal,this);
    plot=new SkyPlot(sp);
    QWidget *right=new QWidget(sp);
    QVBoxLayout *rl=new QVBoxLayout(right);
    rl->setContentsMargins(0,0,0,0);
    QScrollArea *sa=new QScrollArea(right);
    bars=new Cn0Bars();
    sa->setWidget(bars);
    sa->setWidgetResizable(true);
    sa->setFrameShape(QFrame::NoFrame);
    //(the satellite's details scroll if the window's too short for them,
    //rather than making the window taller)
    QScrollArea *panel_scroll=new QScrollArea(right);
    panel_scroll->setWidgetResizable(true);
    panel_scroll->setFrameShape(QFrame::NoFrame);
    panel=new SatPanel();
    panel_scroll->setWidget(panel);
    rl->addWidget(sa,1);
    QFrame *line=new QFrame(right);
    line->setFrameShape(QFrame::HLine);
    line->setFrameShadow(QFrame::Sunken);
    rl->addWidget(line);
    rl->addWidget(panel_scroll);
    sp->addWidget(plot);
    sp->addWidget(right);
    sp->setStretchFactor(0,3);
    sp->setStretchFactor(1,2);
    //(the divider where the user left it, kept as it's moved (sky/split):
    //the user, 10 Dec. In a window of another size the two keep their
    //proportions)
    sp->setObjectName("sky_split");
    sp->restoreState(QSettings().value("sky/split").toByteArray());
    connect(sp,&QSplitter::splitterMoved,this,[sp]{QSettings().setValue("sky/split",sp->saveState());});
    l->addWidget(sp);
    connect(plot,&SkyPlot::sat_chosen,this,&SkyTab::choose);
    connect(bars,&Cn0Bars::sat_chosen,this,&SkyTab::choose);
}

void SkyTab::update_from(const Snapshot &s)
{
    //(the receiver started again: so do the histories)
    if(s.t<last.t-1)
    {
        cn0_hist.clear();
        res_hist.clear();
    }
    last=s;
    //(a satellite with nothing in the last 10 minutes: its history goes)
    for(QHash<QString,QVector<QPointF>> *hh:{&cn0_hist,&res_hist})
        for(auto it=hh->begin();it!=hh->end();)
        {
            if(it.value().isEmpty()||(it.value().last().x()<s.t-600))it=hh->erase(it);
            else ++it;
        }
    for(const SatInfo &x:s.sats)
    {
        if(known(x.cn0))
        {
            QVector<QPointF> &h=cn0_hist[x.id];
            h.push_back(QPointF(s.t,x.cn0));
            while(!h.isEmpty()&&(h.first().x()<s.t-600))h.removeFirst();
        }
        if(known(x.res))
        {
            QVector<QPointF> &h=res_hist[x.id];
            h.push_back(QPointF(s.t,x.res));
            while(!h.isEmpty()&&(h.first().x()<s.t-600))h.removeFirst();
        }
    }
    plot->update_from(s);
    bars->update_from(s);
    refresh_panel();
}

void SkyTab::choose(const QString &id)
{
    selected=id;
    plot->set_selected(id);
    bars->set_selected(id);
    refresh_panel();
}

void SkyTab::refresh_panel()
{
    const SatInfo *s=nullptr;
    for(const SatInfo &x:last.sats)if(x.id==selected)s=&x;
    panel->show_sat(s,cn0_hist.value(selected),res_hist.value(selected),last.t);
}
