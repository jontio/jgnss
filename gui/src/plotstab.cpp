#include "plotstab.h"
#include "heights.h"
#include "look.h"
#include "mapdatum.h"
#include "timeshown.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QHBoxLayout>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QScrollArea>
#include <QSettings>
#include <QStandardItemModel>
#include <QTimeZone>
#include <QVBoxLayout>
#include <QtMath>
#include <algorithm>
#include <cmath>

//------------------------------------------------------------------ Trace

//(the buckets' widths: 10 s, a minute. A plot uses the widest that is no
//wider than half its pixel, its points where a pixel is shorter than 20 s)
static const double level_width[Trace::levels]={10,60};

Trace::Trace()
{
    for(int i=0;i<levels;i++)lv[i].width=level_width[i];
}

static void put(Trace::Bucket &b,double off,double y)
{
    if(std::isfinite(y))
    {
        if(!b.any())
        {
            b.xf=(float)off;
            b.lo=b.hi=y;
        }
        else
        {
            b.lo=qMin(b.lo,y);
            b.hi=qMax(b.hi,y);
        }
        b.xl=(float)off;
        b.nan_last=false;
    }
    else if(!b.any())b.nan_first=true;
    else b.nan_last=true;
}

void Trace::aggregate(double x,double y)
{
    for(Level &L:lv)
    {
        const qint64 k=(qint64)std::floor(x/L.width);
        //(after more than a day without: the old ones are about to go, and
        //the buckets between them aren't kept)
        if(!L.b.isEmpty()&&(k-(L.base+L.b.size())>(qint64)(86400/L.width)+2))L.b.clear();
        if(L.b.isEmpty())L.base=k;
        while(L.base+L.b.size()<=k)L.b.push_back(Bucket());
        put(L.b.last(),x-k*L.width,y);
    }
}

void Trace::add(double x,double y)
{
    const bool fin=std::isfinite(y);
    //(a break before anything to break isn't kept: the RTK fixed positions
    //of a run without RTK)
    if(!fin&&(finite_n==0))return;
    pts.push_back(QPointF(x,y));
    if(fin)finite_n++;
    aggregate(x,y);
}

void Trace::drop_before(double x)
{
    if(pts.isEmpty()||!(pts.front().x()<x))return;
    const auto e=std::lower_bound(pts.begin(),pts.end(),x,[](const QPointF &q,double v){return q.x()<v;});
    const qsizetype n=e-pts.begin();
    for(qsizetype i=0;i<n;i++)if(std::isfinite(pts[i].y()))finite_n--;
    pts.remove(0,n);
    for(Level &L:lv)
    {
        if(L.b.isEmpty())continue;
        const qint64 k=(qint64)std::floor(x/L.width);
        const qint64 gone=qBound<qint64>(0,k-L.base,L.b.size());
        if(gone>0)
        {
            L.b.remove(0,(qsizetype)gone);
            L.base+=gone;
        }
        //(the bucket X is in: from what's left of it)
        if(!L.b.isEmpty()&&(L.base==k))
        {
            Bucket b;
            const double end=(k+1)*L.width;
            for(const QPointF &q:pts)
            {
                if(q.x()>=end)break;
                put(b,q.x()-k*L.width,q.y());
            }
            L.b[0]=b;
        }
    }
}

void Trace::rebuild()
{
    for(Level &L:lv)
    {
        L.b.clear();
        L.base=0;
    }
    for(const QPointF &q:pts)aggregate(q.x(),q.y());
}

void Trace::shift_x(double dx)
{
    for(QPointF &q:pts)q.rx()+=dx;
    rebuild();
}

void Trace::clear()
{
    pts.clear();
    finite_n=0;
    for(Level &L:lv)
    {
        L.b.clear();
        L.base=0;
    }
}

namespace {

//one thing a series' line goes through: a point, or a bucket of them (its
//first and last x, its lowest and highest y)
struct Item
{
    double xf,xl,lo,hi;
    bool finite,nan_first,nan_last;
};

//(TRACE's points (LEVEL -1) or buckets with x in [a, b], in order: a bucket
//when any of it is)
template<class F> void visit(const Trace &t,int level,double a,double b,F f)
{
    if(level<0)
    {
        const QVector<QPointF> &p=t.points();
        auto it=std::lower_bound(p.begin(),p.end(),a,[](const QPointF &q,double x){return q.x()<x;});
        for(;(it!=p.end())&&(it->x()<=b);++it)
        {
            const double y=it->y();
            if(std::isfinite(y))f(Item{it->x(),it->x(),y,y,true,false,false});
            else f(Item{it->x(),it->x(),y,y,false,true,true});
        }
        return;
    }
    const Trace::Level &L=t.level(level);
    if(L.b.isEmpty())return;
    const qint64 k0=qMax<qint64>(0,(qint64)std::floor(a/L.width)-L.base);
    const qint64 k1=qMin<qint64>(L.b.size()-1,(qint64)std::floor(b/L.width)-L.base);
    for(qint64 k=k0;k<=k1;k++)
    {
        const Trace::Bucket &bk=L.b[(qsizetype)k];
        const double s=(L.base+k)*L.width;
        if(bk.any())f(Item{s+bk.xf,s+bk.xl,bk.lo,bk.hi,true,bk.nan_first,bk.nan_last});
        else if(bk.nan_first)f(Item{s,s,qQNaN(),qQNaN(),false,true,true});
    }
}

}

double Trace::max_in(double a,double b) const
{
    double m=-qInf();
    visit(*this,levels-1,a,b,[&](const Item &it){if(it.finite)m=qMax(m,it.hi);});
    return (m>-qInf())?m:qQNaN();
}

//--------------------------------------------------------------- TimePlot

TimePlot::TimePlot(const QString &t,const QString &u,int d,QWidget *parent):QWidget(parent),title(t),unit(u),decimals(d)
{
    setMouseTracking(true);
    setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Preferred);
    setMinimumHeight(150);
    //(the time axis drawn again in the zone chosen: Settings, Map)
    connect(TimeShown::shared(),&TimeShown::changed,this,[this]{base=QPixmap();update();});
}

void TimePlot::set_series(const QVector<Series> &s)
{
    series=s;
    base=QPixmap();
    update();
}

void TimePlot::set_x_range(double a,double b)
{
    x0=a;
    x1=(b>a)?b:a+1;
    base=QPixmap();
    update();
}

void TimePlot::set_cursor(double x)
{
    cursor=x;
    update();
}

QRectF TimePlot::plot_rect() const
{
    const QFontMetrics fm(font());
    const double left=fm.horizontalAdvance("-0000.00")+14;
    return QRectF(left,fm.height()+10,width()-left-12,height()-fm.height()*2-22);
}

//a round step for about n ticks over span
static double nice_step(double span,int n)
{
    const double raw=span/qMax(1,n);
    const double p=std::pow(10.0,std::floor(std::log10(raw)));
    const double m=raw/p;
    return ((m<1.5)?1:((m<3)?2:((m<7)?5:10)))*p;
}

static const double time_steps[]={1,2,5,10,15,30,60,120,300,600,900,1800,3600,7200,10800,21600,43200,86400};

//(the robust scale's points from a series at most: every Nth of a long one)
static constexpr qsizetype robust_points=20000;

//(a series that can be drawn: its points, and a reference that's known)
static bool drawable(const TimePlot::Series &s)
{
    return s.trace&&std::isfinite(s.off)&&std::isfinite(s.scale)&&(s.scale!=0);
}

void TimePlot::draw_base(QPainter &p)
{
    p.setRenderHint(QPainter::Antialiasing);
    p.setFont(font());//(a pixmap's painter doesn't have the widget's)
    const QRectF r=plot_rect();
    const QFontMetrics fm(font());
    //the title, and the legend after it
    QFont bold=font();
    bold.setBold(true);
    p.setFont(bold);
    p.setPen(palette().text().color());
    const QString tt=unit.isEmpty()?title:QString("%1 (%2)").arg(title,unit);
    p.drawText(QPointF(r.left(),fm.ascent()+3),tt);
    double lx=r.left()+QFontMetrics(bold).horizontalAdvance(tt)+18;
    p.setFont(font());
    for(const Series &s:series)
    {
        if(s.thin)continue;
        p.setPen(QPen(s.colour,3));
        p.drawLine(QPointF(lx,fm.ascent()/2.0+4),QPointF(lx+16,fm.ascent()/2.0+4));
        p.setPen(palette().text().color());
        p.drawText(QPointF(lx+20,fm.ascent()+3),s.name);
        lx+=fm.horizontalAdvance(s.name)+34;
    }
    if(!note.isEmpty())
    {
        p.setPen(palette().placeholderText().color());
        p.drawText(QRectF(lx,2,width()-lx-12,fm.height()+4),Qt::AlignRight|Qt::AlignVCenter,note);
    }
    //(what a pixel's column holds: the points, where it's under 20 s; else
    //the widest buckets no wider than half of it, so a bucket that's partly
    //in the next column moves little)
    const double cw=(x1-x0)/qMax(1.0,r.width());
    int level=-1;
    for(int i=Trace::levels-1;i>=0;i--)if(2*level_width[i]<=cw)
    {
        level=i;
        break;
    }
    //the y range: of the points in view (most of them, if robust)
    QVector<double> ys;
    double lo=0,hi=1;
    {
        double mn=qInf(),mx=-qInf();
        for(const Series &s:series)
        {
            if(!drawable(s))continue;
            if(robust_scale)
            {
                //(of the points themselves; every Nth of a long span's)
                const QVector<QPointF> &pts=s.trace->points();
                const qsizetype a=std::lower_bound(pts.begin(),pts.end(),x0,[](const QPointF &q,double x){return q.x()<x;})-pts.begin();
                const qsizetype b=std::upper_bound(pts.begin(),pts.end(),x1,[](double x,const QPointF &q){return x<q.x();})-pts.begin();
                const qsizetype step=qMax<qsizetype>(1,(b-a)/robust_points);
                for(qsizetype i=a;i<b;i+=step)if(std::isfinite(pts[i].y()))ys.push_back((pts[i].y()-s.off)*s.scale);
            }
            else visit(*s.trace,level,x0,x1,[&](const Item &it)
            {
                if(!it.finite)return;
                double a=(it.lo-s.off)*s.scale,b=(it.hi-s.off)*s.scale;
                if(a>b)std::swap(a,b);
                mn=qMin(mn,a);
                mx=qMax(mx,b);
            });
        }
        if(!robust_scale&&(mn<=mx))ys={mn,mx};
    }
    if(!ys.isEmpty())
    {
        const int n=ys.size();
        const int a=robust_scale?(int)(0.01*n):0,b=robust_scale?qMin(n-1,(int)(0.99*n)):n-1;
        std::nth_element(ys.begin(),ys.begin()+a,ys.end());
        lo=ys[a];
        std::nth_element(ys.begin(),ys.begin()+b,ys.end());
        hi=ys[b];
        if(zero)lo=qMin(0.0,lo);
        const double pad=qMax(1e-6,(hi-lo)*0.08);
        if(hi-lo<1e-9)
        {
            lo-=qMax(0.5,std::fabs(lo)*0.1);
            hi+=qMax(0.5,std::fabs(hi)*0.1);
        }
        else
        {
            hi+=pad;
            if(!(zero&&(lo==0)))lo-=pad;
        }
    }
    auto X=[&](double x){return r.left()+(x-x0)/(x1-x0)*r.width();};
    auto Y=[&](double y){return r.bottom()-(y-lo)/(hi-lo)*r.height();};
    //the grid and its labels
    p.setPen(QPen(palette().mid().color(),1));
    p.setBrush(Qt::NoBrush);
    p.drawRect(r);
    const double ys_step=nice_step(hi-lo,4);
    QColor gc=palette().mid().color();
    gc.setAlpha(90);
    for(double y=std::ceil(lo/ys_step)*ys_step;y<=hi;y+=ys_step)
    {
        p.setPen(QPen(gc,1,Qt::DotLine));
        p.drawLine(QPointF(r.left(),Y(y)),QPointF(r.right(),Y(y)));
        p.setPen(palette().text().color());
        //(as many decimals as the step needs: a tiny drift needs more than the readout's)
        const int dp=qBound(0,(int)std::ceil(-std::log10(ys_step)+1e-9),8);
        const QString lab=QString::number(std::fabs(y)<ys_step*1e-6?0.0:y,'f',dp);
        p.drawText(QRectF(0,Y(y)-fm.height()/2.0,r.left()-6,fm.height()),Qt::AlignRight|Qt::AlignVCenter,lab);
    }
    //time: a round step, about one per 110 pixels
    double ts=time_steps[sizeof(time_steps)/sizeof(time_steps[0])-1];
    for(double s:time_steps)if((s/(x1-x0))*r.width()>=110)
    {
        ts=s;
        break;
    }
    //(the time axis is UTC (timeshown.h: UTC is the standard), its ticks at
    //round UTC times, "UTC" at the axis's start. Until 9 Dec 2026 midday in
    //the zone chosen, local time by default)
    if(x_utc)
    {
        p.setPen(palette().text().color());
        p.drawText(QRectF(0,r.bottom()+3,r.left()-6,fm.height()),Qt::AlignRight|Qt::AlignTop,QString("UTC"));
    }
    for(double x=std::ceil(x0/ts)*ts;x<=x1;x+=ts)
    {
        p.setPen(QPen(gc,1,Qt::DotLine));
        p.drawLine(QPointF(X(x),r.top()),QPointF(X(x),r.bottom()));
        p.setPen(palette().text().color());
        QString lab;
        if(x_utc)lab=QDateTime::fromMSecsSinceEpoch((qint64)std::llround(x*1000),QTimeZone::utc()).toString((ts>=60)?"HH:mm":"HH:mm:ss");
        else lab=QString("%1 s").arg(x,0,'f',0);
        p.drawText(QRectF(X(x)-60,r.bottom()+3,120,fm.height()),Qt::AlignHCenter|Qt::AlignTop,lab);
    }
    //the series (where there are more points than pixels, each pixel's
    //lowest and highest: of its points, or of its buckets at long spans).
    //Where a pixel holds two seconds or more, the line up and down each pixel
    //is drawn as what it covers there: a bar a pixel wide (as wide as the
    //pen) from its lowest to its highest, the line from the pixel before
    //shared between the two. That line stroked cost seconds at a day (a
    //zigzag of thousands of round joins, crossing itself), its outline filled
    //more; the bars take milliseconds and look the same
    const bool dense=(cw>=2.0);
    QVector<QRectF> bars;
    p.save();
    p.setClipRect(r.adjusted(-1,-1,1,1));
    for(int pass=0;pass<2;pass++)for(const Series &s:series)
    {
        if(s.thin!=(pass==0))continue;
        if(!drawable(s))continue;
        QColor c=s.colour;
        if(s.thin)c.setAlpha(110);
        const double pw=s.thin?1.0:1.8,hw=pw/2;
        if(dense)
        {
            p.setPen(Qt::NoPen);
            p.setBrush(c);
        }
        else
        {
            p.setPen(QPen(c,pw,Qt::SolidLine,Qt::RoundCap,Qt::RoundJoin));
            p.setBrush(Qt::NoBrush);
        }
        QPainterPath path;
        bool open=false;
        double last_x=qQNaN();
        int col=-1;
        double cmin=0,cmax=0;
        //(dense: the pixel drawn last and where its line ended, at its
        //highest, as the path's: -1 after a break)
        int last_col=-1;
        double prev_end=0;
        bars.clear();
        //(a pixel's bar, from A to B on the screen: the pixel itself, and as
        //wide as the pen)
        auto bar=[&](int x,double a,double b)
        {
            if(a>b)std::swap(a,b);
            bars.push_back(QRectF(x+0.5-hw,a-hw,pw,b-a+pw));
        };
        auto flush=[&]
        {
            if(col<0)return;
            if(dense)
            {
                //(the pixel's lowest to highest; the line from the last
                //pixel's end to this one's start, at its lowest, half in
                //each, and through any between)
                const double start=Y(cmin);
                double ya=Y(cmax),yb=start;
                if(ya>yb)std::swap(ya,yb);
                if((last_col>=0)&&(col>last_col)&&!bars.isEmpty())
                {
                    const int k=col-last_col;
                    auto at=[&](double t){return prev_end+(start-prev_end)*t/k;};
                    QRectF &lb=bars.last();
                    const double y0=at(0.5);
                    lb.setTop(qMin(lb.top(),y0-hw));
                    lb.setBottom(qMax(lb.bottom(),y0+hw));
                    for(int j=1;j<k;j++)bar(last_col+j,at(j-0.5),at(j+0.5));
                    ya=qMin(ya,at(k-0.5));
                    yb=qMax(yb,at(k-0.5));
                }
                bar(col,ya,yb);
                last_col=col;
                prev_end=Y(cmax);
                return;
            }
            if(!open)
            {
                path.moveTo(col,Y(cmin));
                open=true;
            }
            else path.lineTo(col,Y(cmin));
            if(cmax!=cmin)path.lineTo(col,Y(cmax));
        };
        auto brk=[&]
        {
            flush();
            col=-1;
            open=false;
            last_col=-1;
        };
        const double off=s.off,scale=s.scale;
        visit(*s.trace,level,x0-5,x1+5,[&](const Item &it)
        {
            if(!it.finite)
            {
                brk();
                return;
            }
            //(a gap, or a NaN before it: the line stops)
            if(it.nan_first||(std::isfinite(last_x)&&(it.xf-last_x>5.5)))brk();
            last_x=it.xl;
            double a=(it.lo-off)*scale,b=(it.hi-off)*scale;
            if(a>b)std::swap(a,b);
            const int c2=(int)std::floor(X(it.xf));
            if(c2!=col)
            {
                flush();
                col=c2;
                cmin=a;
                cmax=b;
            }
            else
            {
                cmin=qMin(cmin,a);
                cmax=qMax(cmax,b);
            }
            if(it.nan_last)brk();
        });
        flush();
        if(dense)p.drawRects(bars.constData(),(int)bars.size());
        else p.drawPath(path);
    }
    p.restore();
    if(ys.isEmpty())
    {
        p.setPen(palette().placeholderText().color());
        p.drawText(r,Qt::AlignCenter,"nothing yet");
    }
}

void TimePlot::paintEvent(QPaintEvent *)
{
    const qreal dpr=devicePixelRatioF();
    if(base.isNull()||(base.size()!=size()*dpr))
    {
        base=QPixmap(size()*dpr);
        base.setDevicePixelRatio(dpr);
        base.fill(palette().base().color());
        QPainter bp(&base);
        draw_base(bp);
    }
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.drawPixmap(0,0,base);
    const QRectF r=plot_rect();
    const QFontMetrics fm(font());
    auto X=[&](double x){return r.left()+(x-x0)/(x1-x0)*r.width();};
    //the cursor, and what each series is there
    if(std::isfinite(cursor)&&(cursor>=x0)&&(cursor<=x1))
    {
        const double cx=X(cursor);
        p.setPen(QPen(QColor(120,120,120),1,Qt::DashLine));
        p.drawLine(QPointF(cx,r.top()),QPointF(cx,r.bottom()));
        QStringList lines;
        QVector<QColor> colours;
        for(const Series &s:series)
        {
            if(s.thin||!drawable(s)||s.trace->isEmpty())continue;
            const QVector<QPointF> &pts=s.trace->points();
            auto it=std::lower_bound(pts.begin(),pts.end(),cursor,[](const QPointF &q,double x){return q.x()<x;});
            if(it==pts.end())--it;
            if((it!=pts.begin())&&(std::fabs((it-1)->x()-cursor)<std::fabs(it->x()-cursor)))--it;
            if((std::fabs(it->x()-cursor)>3)||!std::isfinite(it->y()))continue;
            lines<<QString("%1 %2").arg(s.name).arg((it->y()-s.off)*s.scale,0,'f',decimals);
            colours<<s.colour;
        }
        if(!lines.isEmpty())
        {
            int w=0;
            for(const QString &l:lines)w=qMax(w,fm.horizontalAdvance(l));
            const double bh=lines.size()*fm.height()+8,bw=w+16;
            double bx=cx+10;
            if(bx+bw>r.right())bx=cx-10-bw;
            const QRectF br(bx,r.top()+6,bw,bh);
            QColor bg=palette().base().color();
            bg.setAlpha(225);
            p.setPen(QPen(palette().mid().color(),1));
            p.setBrush(bg);
            p.drawRoundedRect(br,4,4);
            for(int i=0;i<lines.size();i++)
            {
                p.setPen(colours[i].darker(115));
                p.drawText(QRectF(br.left()+8,br.top()+4+i*fm.height(),w,fm.height()),Qt::AlignLeft|Qt::AlignVCenter,lines[i]);
            }
        }
    }
}

void TimePlot::mouseMoveEvent(QMouseEvent *e)
{
    const QRectF r=plot_rect();
    if(!r.contains(e->position()))
    {
        emit hovered(qQNaN());
        return;
    }
    emit hovered(x0+(e->position().x()-r.left())/r.width()*(x1-x0));
}

void TimePlot::leaveEvent(QEvent *)
{
    emit hovered(qQNaN());
}

//--------------------------------------------------------------- PlotsTab

static const QChar systems[4]={'G','E','C','J'};

PlotsTab::PlotsTab(QWidget *parent):QWidget(parent)
{
    for(PosTraces *p:{&pos_fixed,&pos_other})
    {
        p->lat=std::make_shared<Trace>();
        p->lon=std::make_shared<Trace>();
        p->h=std::make_shared<Trace>();
        p->h_ell=std::make_shared<Trace>();
    }
    for(TraceP *t:{&hdop_t,&vdop_t,&drift_t,&total_t,&ratio_t,&age_t})*t=std::make_shared<Trace>();
    for(int k=0;k<4;k++)
    {
        used_t[k]=std::make_shared<Trace>();
        mean_t[k]=std::make_shared<Trace>();
    }
    //(the plots on the left, what they show on the right, as wide as the
    //Map tab's panel)
    QHBoxLayout *l=new QHBoxLayout(this);
    QWidget *side=new QWidget(this);
    side->setObjectName("plots_side");
    side->setFixedWidth(264);
    QVBoxLayout *sl=new QVBoxLayout(side);
    sl->setContentsMargins(0,0,0,0);
    sl->addWidget(new QLabel("Show the last:",side));
    span=new QComboBox(side);
    for(const auto &s:QVector<QPair<QString,int>>{{"5 minutes",300},{"15 minutes",900},{"hour",3600},{"3 hours",10800},{"12 hours",43200},{"day",86400}})span->addItem(s.first,s.second);
    span->setCurrentIndex(qBound(0,QSettings().value("plots/span",1).toInt(),span->count()-1));
    connect(span,&QComboBox::currentIndexChanged,this,[this](int i){QSettings().setValue("plots/span",i);redraw();});
    sl->addWidget(span);
    sl->addSpacing(6);
    sl->addWidget(new QLabel("Positions against:",side));
    against=new QComboBox(side);
    against->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    against->addItem("the median of the fixes","median");
    against->addItem(look::icon("flag-red"),"the reference (none yet)","pin");
    against->setObjectName("plots_against");
    //(the user's choice kept (plots/against): the user, 10 Dec. The reference
    //chosen comes back when there's one, the median while there's none)
    want_pin=QSettings().value("plots/against","median").toString()=="pin";
    connect(against,&QComboBox::currentIndexChanged,this,[this]{redraw();});
    connect(against,&QComboBox::activated,this,[this](int i)
    {
        want_pin=(against->itemData(i).toString()=="pin");
        QSettings().setValue("plots/against",want_pin?"pin":"median");
    });
    sl->addWidget(against);
    ref_label=new QLabel(side);
    ref_label->setForegroundRole(QPalette::PlaceholderText);
    ref_label->setWordWrap(true);
    ref_label->setTextInteractionFlags(Qt::TextSelectableByMouse);
    sl->addWidget(ref_label);
    sl->addSpacing(6);
    pause=new QCheckBox("Pause",side);
    pause->setToolTip("Hold the plots still. What comes in is still kept.");
    connect(pause,&QCheckBox::toggled,this,[this](bool b){if(!b)redraw();});
    sl->addWidget(pause);
    QPushButton *clr=new QPushButton(look::icon("edit-clear-history"),"Clear",side);
    connect(clr,&QPushButton::clicked,this,&PlotsTab::clear);
    sl->addWidget(clr,0,Qt::AlignLeft);
    sl->addStretch(1);
    QWidget *inner=new QWidget(this);
    QVBoxLayout *il=new QVBoxLayout(inner);
    il->setContentsMargins(0,0,0,0);
    il->setSpacing(4);
    pos=new TimePlot("Position","m",2,inner);
    pos->set_scaling(false,true);
    sats=new TimePlot("Satellites used","",0,inner);
    sats->set_scaling(true,false);
    dop=new TimePlot("DOP","",2,inner);
    dop->set_scaling(true,true);
    sig=new TimePlot("C/N0","dB-Hz",1,inner);
    sig->set_scaling(false,false);
    clock=new TimePlot("Receiver clock drift","ppm",3,inner);
    clock->set_scaling(false,true);
    rtk_ratio=new TimePlot("RTK: the integer fix's ratio test (fixed from 3; held fixes' drawn at 100)","",1,inner);
    rtk_ratio->set_scaling(true,true);
    rtk_age=new TimePlot("RTK: the corrections' age","s",1,inner);
    rtk_age->set_scaling(true,true);
    for(TimePlot *t:{pos,rtk_ratio,rtk_age,sats,dop,sig,clock})
    {
        il->addWidget(t,1);
        //(the cursor on one is the cursor on all)
        connect(t,&TimePlot::hovered,this,[this](double x){for(TimePlot *u:{pos,rtk_ratio,rtk_age,sats,dop,sig,clock})u->set_cursor(x);});
    }
    for(TimePlot *t:{sats,dop,clock,rtk_ratio,rtk_age})t->setMinimumHeight(125);
    rtk_ratio->setVisible(false);
    rtk_age->setVisible(false);
    pos->setMinimumHeight(170);
    sig->setMinimumHeight(170);
    QScrollArea *sa=new QScrollArea(this);
    sa->setWidgetResizable(true);
    sa->setFrameShape(QFrame::NoFrame);
    sa->setWidget(inner);
    l->addWidget(sa,1);
    l->addWidget(side);
    //(the map's datum changed, or its model came: the positions put in it again)
    connect(MapDatum::shared(),&MapDatum::changed,this,&PlotsTab::reconvert);
    redraw();
}

void PlotsTab::set_reference(bool have,double lat,double lon,double h_msl,const QString &name,double h_ell,double pole)
{
    have_pin=have;
    pin_pole=std::isfinite(pole)?pole:0.0;
    pin_lat=lat;
    pin_lon=lon;
    pin_h=h_msl;
    pin_h_ell=h_ell;
    pin_name=name;
    against->setItemText(1,have?QString("the reference, %1").arg(name):QString("the reference (none: Compare with this, on the Points tab)"));
    if(have&&want_pin&&(against->currentIndex()!=1))
    {
        //(enabled first: redraw has it off while there's no reference)
        if(auto *m=qobject_cast<QStandardItemModel *>(against->model()))m->item(1)->setEnabled(true);
        against->setCurrentIndex(1);
    }
    redraw();
}

QVector<PlotsTab::TraceP> PlotsTab::all_traces() const
{
    QVector<TraceP> v;
    for(const PosTraces *p:{&pos_fixed,&pos_other})v<<p->lat<<p->lon<<p->h<<p->h_ell;
    v<<hdop_t<<vdop_t<<drift_t<<total_t<<ratio_t<<age_t;
    for(int k=0;k<4;k++)v<<used_t[k]<<mean_t[k];
    for(const TraceP &t:cn0)v<<t;
    return v;
}

void PlotsTab::clear_data()
{
    samples.clear();
    for(const TraceP &t:all_traces())t->clear();
    cn0.clear();
    n_fixed=0;
    drawn=false;
}

void PlotsTab::clear()
{
    clear_data();
    redraw();
}

//(a sample's position: in the RTK fixed traces or the others', NaN in both
//when there's none)
void PlotsTab::add_position(const Sample &a)
{
    const double nan=qQNaN();
    const bool none=!a.fix&&(a.mode==1);
    const bool fixed=!none&&(a.mode==4);
    auto put=[&](const PosTraces &p,bool on)
    {
        p.lat->add(a.x,on?a.lat:nan);
        p.lon->add(a.x,on?a.lon:nan);
        p.h->add(a.x,on?a.h:nan);
        p.h_ell->add(a.x,on?a.h_ell:nan);
    };
    put(pos_fixed,fixed);
    put(pos_other,!none&&!fixed);
}

//(a sample's points, but for the C/N0s)
void PlotsTab::add_traces(const Sample &a)
{
    add_position(a);
    ratio_t->add(a.x,std::isfinite(a.ratio)?qMin(a.ratio,100.0):a.ratio);
    age_t->add(a.x,a.age);
    if(!a.fix&&(a.mode==1))
    {
        //(no fix: the lines stop)
        const double nan=qQNaN();
        for(const TraceP &t:{hdop_t,vdop_t,drift_t,total_t})t->add(a.x,nan);
        for(int k=0;k<4;k++)used_t[k]->add(a.x,nan);
        return;
    }
    if(!a.fix)return;
    hdop_t->add(a.x,a.hdop);
    vdop_t->add(a.x,a.vdop);
    drift_t->add(a.x,a.drift_ppm);
    int t=0;
    for(int k=0;k<4;k++)
    {
        used_t[k]->add(a.x,a.used[k]);
        t+=a.used[k];
    }
    total_t->add(a.x,t);
}

void PlotsTab::reconvert()
{
    //(each position from its own datum at its time again, into the map's)
    const MapDatum *md=MapDatum::shared();
    for(Sample &a:samples)
    {
        if(!a.fix&&(a.mode==1))continue;
        const double lat=a.lat-a.s_lat,lon=a.lon-a.s_lon,h=a.h-a.s_h,he=a.h_ell-a.s_h;
        const MapDatum::Placed pl=md->place((MapDatum::Frame)a.frame,lat,lon,he,a.mjd);
        a.s_lat=pl.lat-lat;
        a.s_lon=pl.lon-lon;
        a.s_h=pl.moved?pl.du:0.0;
        a.lat=pl.lat;
        a.lon=pl.lon;
        a.h=h+a.s_h;
        a.h_ell=he+a.s_h;
        a.in_datum=pl.in_datum;
    }
    //(the positions' traces again, from the samples)
    for(const PosTraces *p:{&pos_fixed,&pos_other})for(const TraceP &t:{p->lat,p->lon,p->h,p->h_ell})t->clear();
    for(const Sample &a:samples)add_position(a);
    redraw();
}

//UTC from the snapshot's ISO 8601 time (to 0.1 s), seconds since 1970
static double utc_seconds(const QString &s)
{
    if(s.size()<19)return qQNaN();
    //(read as UTC: as local time, one in the hour daylight saving skips would move)
    const QDateTime u=QDateTime::fromString(s.left(19)+"Z",Qt::ISODate);
    if(!u.isValid())return qQNaN();
    double frac=0;
    if((s.size()>20)&&(s[19]=='.'))
    {
        int i=20;
        double scale=0.1;
        while((i<s.size())&&s[i].isDigit())
        {
            frac+=(s[i].unicode()-'0')*scale;
            scale/=10;
            i++;
        }
    }
    return u.toMSecsSinceEpoch()/1000.0+frac;
}

void PlotsTab::update_from(const Snapshot &s)
{
    Sample a;
    const double u=utc_seconds(s.utc);
    const bool utc=std::isfinite(u);
    a.x=utc?u:s.t;
    //(UTC known now, from the first fix, when it wasn't before: what came
    //before moves onto it, seconds of signal to UTC)
    if(!samples.isEmpty()&&utc&&!x_utc)
    {
        const double shift=u-s.t;
        for(Sample &b:samples)b.x+=shift;
        for(const TraceP &t:all_traces())t->shift_x(shift);
    }
    //(time going back, or UTC lost: a new run)
    else if(!samples.isEmpty()&&((utc!=x_utc)||(a.x<samples.back().x-1)))clear_data();
    x_utc=utc;
    if(!samples.isEmpty()&&(a.x<=samples.back().x))return;
    a.fix=s.fix.ok&&std::isfinite(s.fix.lat);
    //(RTK's position while it's solving, its height above sea level with
    //the fix's geoid height)
    const RtkInfo &r=s.rtk;
    if(r.have&&!rtk_seen)
    {
        rtk_seen=true;
        rtk_ratio->setVisible(true);
        rtk_age->setVisible(true);
    }
    if(r.have)
    {
        a.ratio=r.ratio;
        a.age=r.age;
    }
    if(r.recent()&&std::isfinite(r.lat))
    {
        a.mode=(r.mode=="fixed")?4:((r.mode=="float")?5:2);
        const double geoid=(s.fix.ok&&std::isfinite(s.fix.height_msl))?s.fix.height-s.fix.height_msl:0;
        a.lat=r.lat;
        a.lon=r.lon;
        a.h=r.height-geoid;
        a.h_ell=r.height;
        a.frame=MapDatum::frame_of(r.datum);
    }
    if(a.fix)
    {
        if(a.mode==1)
        {
            a.lat=s.fix.lat;
            a.lon=s.fix.lon;
            a.h=std::isfinite(s.fix.height_msl)?s.fix.height_msl:s.fix.height;
            a.h_ell=s.fix.height;
            a.frame=MapDatum::Wgs84;
        }
        a.hdop=s.fix.hdop;
        a.vdop=s.fix.vdop;
        a.used[0]=s.fix.used_g;
        a.used[1]=s.fix.used_e;
        a.used[2]=s.fix.used_c;
        a.used[3]=s.fix.used_j;
        a.drift_ppm=s.fix.clock_drift/299792458.0*1e6;
    }
    //(the position in the map's datum, from its own at its time: once, as
    //it comes; compared with the reference put there too)
    if(a.fix||(a.mode!=1))
    {
        a.mjd=MapDatum::mjd_of(s.utc);
        if(!std::isfinite(a.mjd))a.mjd=MapDatum::now_mjd();
        const MapDatum::Placed pl=MapDatum::shared()->place((MapDatum::Frame)a.frame,a.lat,a.lon,a.h_ell,a.mjd);
        a.s_lat=pl.lat-a.lat;
        a.s_lon=pl.lon-a.lon;
        a.s_h=pl.moved?pl.du:0.0;
        a.lat=pl.lat;
        a.lon=pl.lon;
        a.h+=a.s_h;
        a.h_ell+=a.s_h;
        a.in_datum=pl.in_datum;
    }
    samples.push_back(a);
    if(a.mode==4)n_fixed++;
    add_traces(a);
    //C/N0: each satellite's, and each system's mean of them (once, as they come)
    double sum[4]={0,0,0,0};
    int n[4]={0,0,0,0};
    for(const SatInfo &k:s.sats)if((k.state>=2)&&std::isfinite(k.cn0))
    {
        TraceP &t=cn0[k.id];
        if(!t)t=std::make_shared<Trace>();
        t->add(a.x,k.cn0);
        const QChar sys=k.id.isEmpty()?QChar('G'):k.id[0];
        for(int j=0;j<4;j++)if(systems[j]==sys)
        {
            sum[j]+=k.cn0;
            n[j]++;
        }
    }
    for(int j=0;j<4;j++)if(n[j]>0)mean_t[j]->add(a.x,sum[j]/n[j]);
    //(a day of them)
    const double keep=a.x-86400-60;
    if(samples.front().x<keep)
    {
        int i=0;
        while((i<samples.size())&&(samples[i].x<keep))
        {
            if(samples[i].mode==4)n_fixed--;
            i++;
        }
        samples.remove(0,i);
        for(const TraceP &t:all_traces())t->drop_before(keep);
        for(auto it=cn0.begin();it!=cn0.end();)
        {
            if(it.value()->isEmpty())it=cn0.erase(it);
            else ++it;
        }
    }
    //(drawn again while it's being looked at, when the plots have moved by a
    //pixel: each second at 15 minutes, each minute or so at a day; hidden,
    //when it's shown again)
    since_draw++;
    if(shown()&&!pause->isChecked())
    {
        double x0,x1;
        window(x0,x1);
        const double px=(drawn_x1-drawn_x0)/qMax(1.0,pos->plot_width());
        if(!drawn||(x1<drawn_x1)||(x1-drawn_x1>=px)||(std::fabs(x0-drawn_x0)>=px))redraw();
    }
}

void PlotsTab::also_on(TimePlot *p,TimePlot *ratio)
{
    pos2=p;
    ratio2=ratio;
    pos2->set_scaling(false,true);
    ratio2->set_scaling(true,true);
    for(TimePlot *t:{pos2,ratio2})
        connect(t,&TimePlot::hovered,this,[this](double x){for(TimePlot *u:{pos2,ratio2})u->set_cursor(x);});
    redraw();
}

bool PlotsTab::shown() const
{
    return isVisible()||(pos2&&pos2->isVisible());
}

void PlotsTab::catch_up()
{
    if(since_draw>0)redraw();
}

void PlotsTab::showEvent(QShowEvent *e)
{
    QWidget::showEvent(e);
    if(since_draw>0)redraw();
}

void PlotsTab::window(double &x0,double &x1) const
{
    const double width=span->currentData().toDouble();
    x1=samples.isEmpty()?width:samples.back().x;
    x0=x1-width;
    if(!samples.isEmpty()&&(samples.front().x>x0))x0=qMin(samples.front().x,x1-60);
}

void PlotsTab::redraw()
{
    since_draw=0;
    if(pause->isChecked()&&!samples.isEmpty())return;
    if(auto *m=qobject_cast<QStandardItemModel *>(against->model()))m->item(1)->setEnabled(have_pin);//(the reference: only if there is one)
    if(!have_pin&&(against->currentIndex()==1))against->setCurrentIndex(0);
    //(the last so long; or, while there's less than that, all of it, at least a minute)
    double x0,x1;
    window(x0,x1);
    for(TimePlot *t:{pos,rtk_ratio,rtk_age,sats,dop,sig,clock,pos2,ratio2})if(t)
    {
        t->set_utc(x_utc);
        t->set_x_range(x0,x1);
    }
    drawn=true;
    drawn_x0=x0;
    drawn_x1=x1;
    //the reference: the median of the fixes kept, or the reference survey point
    double rlat=0,rlon=0,rh=qQNaN();
    bool have_ref=false;
    const bool use_pin=(against->currentData().toString()=="pin")&&have_pin;
    if(use_pin)
    {
        //(both in the map's datum, each from its own; up above the
        //ellipsoid there when both have it, as heights above sea level can
        //be different geoids')
        rlat=pin_lat;
        rlon=pin_lon;
        rh=pin_h;
        have_ref=true;
        ref_label->setText((std::isfinite(pin_h)||std::isfinite(pin_h_ell))?QString("In %1, each from its own datum%2.").arg(MapDatum::shared()->display_name(MapDatum::shared()->comparison()))
                                                                            .arg((pin_pole!=0)?QString("; up from the ground under the pole, its %1 m taken off").arg(pin_pole,0,'f',3):QString()):
                                                                           QString("The reference has no height: up is against the median's."));
    }
    //(with RTK fixed positions, the median of those alone: the rest are
    //metres out)
    const bool any_fixed=(n_fixed>0);
    QVector<double> la,lo,hh,he;
    la.reserve(samples.size());
    lo.reserve(samples.size());
    hh.reserve(samples.size());
    const Sample *newest=nullptr;
    for(const Sample &a:samples)if(a.fix&&(!any_fixed||(a.mode==4)))
    {
        la.push_back(a.lat);
        lo.push_back(a.lon);
        hh.push_back(a.h);
        if(std::isfinite(a.h_ell))he.push_back(a.h_ell);
        newest=&a;
    }
    auto med=[](QVector<double> &v){std::nth_element(v.begin(),v.begin()+v.size()/2,v.end());return v[v.size()/2];};
    if(!la.isEmpty())
    {
        const double mh=med(hh);
        if(!use_pin)
        {
            rlat=med(la);
            rlon=med(lo);
            have_ref=true;
            //(the positions' datum: each put in the comparisons' as it came;
            //the newest not put in it (no model, outside it): as measured,
            //said, as the map's panel says it)
            const MapDatum *md=MapDatum::shared();
            const bool dated=newest&&((newest->frame==MapDatum::Wgs84)||(newest->frame==MapDatum::Itrf2020));
            const QString in=(!newest||newest->in_datum)?md->display_name(md->comparison()):
                             MapDatum::frame_name((MapDatum::Frame)newest->frame)+(dated?QString(" at each fix's time"):QString())+", as measured";
            //(their height above sea level in the one system, as the map's
            //panel has it: NZVD2016 from the median's above the ellipsoid
            //where NZGeoid2016 covers, else EGM96's, named)
            const int dp=any_fixed?9:7,hp=any_fixed?3:1;
            const heights::Height hs=he.isEmpty()?heights::Height():heights::sea_level_at(rlat,rlon,med(he));
            const QString ht=hs.ok()?hs.text(hp):QString("%1 m EGM96").arg(med(hh),0,'f',hp);
            //(the datum straight after the coordinates it's for, northing and
            //easting when it's a grid's (NZTM2000, UTM), then the height in
            //its own system: until 8 Dec degrees "in NZTM2000", the height
            //between them)
            double ge=0,gn=0;
            QString gz;
            const bool grid=(!newest||newest->in_datum)&&MapDatum::grid_xy(md->comparison(),rlat,rlon,ge,gn,&gz);
            const QString z=gz.isEmpty()?QString():gz+" ";
            const QString where=grid?QString("%1N %2 m, %1E %3 m").arg(z).arg(gn,0,'f',hp).arg(ge,0,'f',hp)
                                    :QString("%1, %2").arg(rlat,0,'f',dp).arg(rlon,0,'f',dp);
            ref_label->setText(QString(any_fixed?"The RTK fixed positions': %1 in %2; height %3":"%1 in %2; height %3")
                               .arg(where,in,ht));
        }
        if(!std::isfinite(rh))rh=mh;
    }
    else if(!use_pin)ref_label->clear();
    auto series=[](const QString &name,const QColor &c,const TraceP &t,bool thin=false,double off=0,double scale=1)
    {
        TimePlot::Series s;
        s.name=name;
        s.colour=c;
        s.trace=t;
        s.thin=thin;
        s.off=off;
        s.scale=scale;
        return s;
    };
    const QColor ce(229,57,53),cn(67,160,71),cu(30,136,229);
    //(east, north and up from the reference, metres: each a position trace
    //drawn as (y-off)*scale. With RTK, its fixed positions bold, the rest
    //faintly)
    QVector<TimePlot::Series> ps;
    const double mN=111320.0,mE=111320.0*std::cos(qDegreesToRadians(rlat));
    const bool up_ell=use_pin&&std::isfinite(pin_h_ell);
    //(against the reference's mark: the pole taken off the antenna's
    //heights, so up's offset is the mark's height and the pole; against the
    //median of the fixes, which are the antenna's too, not)
    const double pole=(use_pin&&(std::isfinite(pin_h_ell)||std::isfinite(pin_h)))?pin_pole:0.0;
    auto three=[&](const PosTraces &p,bool thin)
    {
        const TraceP none;
        ps.push_back(series(thin?QString():QString("east"),ce,have_ref?p.lon:none,thin,rlon,mE));
        ps.push_back(series(thin?QString():QString("north"),cn,have_ref?p.lat:none,thin,rlat,mN));
        ps.push_back(series(thin?QString():QString("up"),cu,have_ref?(up_ell?p.h_ell:p.h):none,thin,(up_ell?pin_h_ell:rh)+pole,1));
    };
    if(any_fixed)
    {
        three(pos_other,true);
        three(pos_fixed,false);
    }
    else three(pos_other,false);
    const QString note=(use_pin?QString("against %1, the reference").arg(pin_name):QString(any_fixed?"against the median of the RTK fixed positions":"against the median of the fixes"))+
                  (any_fixed?" (bold: RTK fixed; faint: float or the fixes)":"");
    for(TimePlot *t:{pos,pos2})if(t)
    {
        t->set_series(ps);
        t->set_note(note);
    }
    for(TimePlot *t:{rtk_ratio,ratio2})if(t)t->set_series({series("ratio",QColor(46,125,50),ratio_t)});
    rtk_age->set_series({series("age",QColor(55,71,79),age_t)});
    //(only the systems that have been used)
    QVector<TimePlot::Series> sv;
    for(int k=0;k<4;k++)
    {
        const double m=used_t[k]->max_in(x0-10,x1+5);
        if(std::isfinite(m)&&(m>0))sv.push_back(series(look::system_name(systems[k]),look::system_colour(systems[k]),used_t[k]));
    }
    sv.push_back(series("all",QColor(60,60,60),total_t));
    sats->set_series(sv);
    dop->set_series({series("HDOP",QColor(142,36,170),hdop_t),series("VDOP",QColor(255,143,0),vdop_t)});
    clock->set_series({series("drift",QColor(0,137,123),drift_t)});
    //C/N0: every satellite faintly in its system's colour, and each system's mean
    //(the satellites by number, the systems mixed: drawn one over another,
    //the last drawn colours the plot, and one system's last would)
    QVector<TimePlot::Series> cs;
    QStringList ids;
    for(auto it=cn0.constBegin();it!=cn0.constEnd();++it)
        if(!it.value()->isEmpty()&&(it.value()->points().back().x()>=x0-10))ids<<it.key();
    std::stable_sort(ids.begin(),ids.end(),[](const QString &a,const QString &b){return a.mid(1).toInt()<b.mid(1).toInt();});
    for(const QString &id:ids)
    {
        const QChar sys=id.isEmpty()?QChar('G'):id[0];
        cs.push_back(series(id,look::system_colour(sys),cn0.value(id),true));
    }
    for(int k=0;k<4;k++)
    {
        if(mean_t[k]->isEmpty()||(mean_t[k]->points().back().x()<x0-10))continue;
        cs.push_back(series(look::system_name(systems[k])+" mean",look::system_colour(systems[k]),mean_t[k]));
    }
    sig->set_series(cs);
}
