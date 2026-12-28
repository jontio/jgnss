#include "navtab.h"
#include "heights.h"
#include "look.h"
#include "mapdatum.h"
#include "receiversettings.h"
#include "stakeout.h"

#include <QComboBox>
#include <QDateTime>
#include <QDoubleSpinBox>
#include <QFontDatabase>
#include <QFrame>
#include <QGridLayout>
#include <QFontMetrics>
#include <QHBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QPainterPath>
#include <QScrollArea>
#include <QSettings>
#include <QToolButton>
#include <QVBoxLayout>
#include <QtMath>

#include <algorithm>
#include <cmath>

//(moving: the direction of travel is to be had from the velocity, a few cm/s
//good, from 0.3 m/s)
static const double moving_speed=0.3;

//a direction as 047 (whole degrees, 0 to 359)
static QString degrees(double d)
{
    return QString("%1").arg((int)std::fmod(std::round(d)+360.0,360.0),3,10,QChar('0'));
}

//(from the antenna now to a point: both in the map's datum (mapdatum.h),
//each from its own and its date, the distance and the direction; up above
//the ellipsoid there when both have a height, else above sea level; and
//why they aren't in one datum, when they aren't)
static void way_to(const Position &p,const SurveyPoint &t,double &d,double &b,double *up=nullptr,QString *why=nullptr)
{
    const MapDatum *md=MapDatum::shared();
    const MapDatum::Placed a=md->place(p),c=md->place(t);
    distance_to(a.lat,a.lon,c.lat,c.lon,d,b);
    if(up)
    {
        *up=c.h-a.h;
        if(!std::isfinite(*up))*up=(t.h_msl+(c.moved?c.du:0.0))-(p.h_msl+(a.moved?a.du:0.0));
    }
    if(why)*why=MapDatum::apart_why(a,c);
}

//(between two points, as way_to)
static double between(const SurveyPoint &a,const SurveyPoint &b)
{
    const MapDatum *md=MapDatum::shared();
    const MapDatum::Placed pa=md->place(a),pb=md->place(b);
    double d=0,az=0;
    distance_to(pa.lat,pa.lon,pb.lat,pb.lon,d,az);
    return d;
}

CompassView::CompassView(QWidget *parent):QWidget(parent)
{
    setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Expanding);
}

void CompassView::set(bool m,double h,double b,const QString &t)
{
    if((m==moving)&&(h==heading)&&((b==bearing)||(std::isnan(b)&&std::isnan(bearing)))&&(t==target))return;
    moving=m;
    heading=h;
    bearing=b;
    target=t;
    update();
}

void CompassView::set_closeup(bool on,double de,double dn,double radius)
{
    if((on==closeup)&&(!on||((de==c_de)&&(dn==c_dn)&&(radius==c_radius))))return;
    closeup=on;
    c_de=de;
    c_dn=dn;
    c_radius=radius;
    update();
}

void CompassView::paint_closeup(QPainter &p,QPointF c,double r)
{
    //(the scale: 1, 2 or 5 times a power of ten, the point and you and the
    //distance that's arriving all on it)
    const double d=std::hypot(c_de,c_dn);
    const double need=std::max({d*1.25,c_radius*1.5,0.01});
    double S=std::pow(10.0,std::floor(std::log10(need)));
    if(S<need)S*=2;
    if(S<need)S*=2.5;
    if(S<need)S*=2;
    const double k=(r-14)/S;
    p.setPen(QPen(QColor(120,120,120),1.5));
    p.setBrush(QColor(250,250,250));
    p.drawEllipse(c,r,r);
    //rings at half and all of it, and the lines through the point
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(QColor(170,170,170),1,Qt::DashLine));
    p.drawEllipse(c,S*k/2,S*k/2);
    p.drawEllipse(c,S*k,S*k);
    p.setPen(QPen(QColor(200,200,200),1));
    p.drawLine(c+QPointF(-r,0),c+QPointF(r,0));
    p.drawLine(c+QPointF(0,-r),c+QPointF(0,r));
    QFont sf=font();
    sf.setPointSizeF(sf.pointSizeF()*0.85);
    p.setFont(sf);
    p.setPen(QColor(110,110,110));
    //(mm under a metre, no cm (the user, 10 Dec 2026))
    auto len=[](double m){return (m<1)?QString("%1 mm").arg(m*1000,0,'f',(m<0.01)?1:0):QString("%1 m").arg(m,0,'f',(m<10)?1:0);};
    p.drawText(QRectF(c.x()+S*k/2+3,c.y()-18,80,16),Qt::AlignLeft|Qt::AlignVCenter,len(S/2));
    p.drawText(QRectF(c.x()+S*k+3,c.y()-18,80,16),Qt::AlignLeft|Qt::AlignVCenter,len(S));
    QFont bf=font();
    bf.setBold(true);
    bf.setPointSizeF(bf.pointSizeF()*1.3);
    p.setFont(bf);
    p.setPen(QColor(198,40,40));
    p.drawText(QRectF(c.x()-15,c.y()-r+4,30,22),Qt::AlignCenter,"N");
    //where it's arriving, and the point
    if(c_radius*k<r)
    {
        p.setPen(QPen(QColor(46,125,50),1.5));
        p.setBrush(QColor(46,125,50,45));
        p.drawEllipse(c,c_radius*k,c_radius*k);
    }
    p.setPen(QPen(QColor(46,125,50),2.5));
    p.drawLine(c+QPointF(-12,0),c+QPointF(12,0));
    p.drawLine(c+QPointF(0,-12),c+QPointF(0,12));
    p.setFont(font());
    p.drawText(QRectF(c.x()+6,c.y()+4,100,18),Qt::AlignLeft|Qt::AlignVCenter,target);
    //you: the point is de east and dn north of you (on the edge if you're past it)
    QPointF you(-c_de*k,c_dn*k);
    const double yl=std::hypot(you.x(),you.y());
    if(yl>r-8)you*=(r-8)/yl;
    p.setPen(QPen(QColor(30,136,229),1.5,Qt::DashLine));
    p.drawLine(c+you,c);
    p.setPen(QPen(Qt::white,2));
    p.setBrush(QColor(30,136,229));
    p.drawEllipse(c+you,9,9);
}

void CompassView::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    //(the dial above its caption)
    const double cap=20;
    const double r=qMin((double)width(),height()-cap)/2.0-8;
    const QPointF c(width()/2.0,(height()-cap)/2.0);
    if(closeup)
    {
        paint_closeup(p,c,r);
        QFont sf=font();
        sf.setPointSizeF(sf.pointSizeF()*0.85);
        p.setFont(sf);
        p.setPen(QColor(110,110,110));
        p.drawText(QRectF(0,c.y()+r+2,width(),cap),Qt::AlignCenter,"close up: north is up, the point in the middle, you blue");
        return;
    }
    //(the dial turned so the direction of travel is up while moving)
    const double rot=moving?-heading:0;
    auto at=[&](double deg,double rr){const double a=qDegreesToRadians(deg+rot);return c+QPointF(rr*std::sin(a),-rr*std::cos(a));};
    p.setPen(QPen(QColor(120,120,120),1.5));
    p.setBrush(QColor(250,250,250));
    p.drawEllipse(c,r,r);
    //ticks every 10 degrees, longer every 30, and the four points
    for(int d=0;d<360;d+=10)
    {
        const bool big=(d%30)==0;
        p.setPen(QPen(QColor(90,90,90),big?2:1));
        p.drawLine(at(d,r),at(d,r-(big?12:6)));
    }
    QFont f=font();
    f.setBold(true);
    f.setPointSizeF(f.pointSizeF()*1.3);
    p.setFont(f);
    const char *const names[]={"N","E","S","W"};
    for(int k=0;k<4;k++)
    {
        const QPointF q=at(k*90,r-26);
        p.setPen((k==0)?QColor(198,40,40):QColor(50,50,50));
        p.drawText(QRectF(q.x()-15,q.y()-12,30,24),Qt::AlignCenter,names[k]);
    }
    QFont sf=font();
    sf.setPointSizeF(sf.pointSizeF()*0.85);
    p.setFont(sf);
    p.setPen(QColor(110,110,110));
    for(int d=30;d<360;d+=30)if(d%90)
    {
        const QPointF q=at(d,r-24);
        p.drawText(QRectF(q.x()-15,q.y()-9,30,18),Qt::AlignCenter,QString::number(d));
    }
    //the waypoint: a green arrow from the middle to it
    if(std::isfinite(bearing))
    {
        const double a=qDegreesToRadians(bearing+rot);
        const QPointF dir(std::sin(a),-std::cos(a)),side(std::cos(a),std::sin(a));
        const QPointF tip=c+dir*(r-40),base=c+dir*(r*0.15);
        p.setPen(QPen(QColor(255,255,255,220),9,Qt::SolidLine,Qt::RoundCap));
        p.drawLine(base,tip-dir*14);
        p.setPen(QPen(QColor(46,125,50),5,Qt::SolidLine,Qt::RoundCap));
        p.drawLine(base,tip-dir*14);
        QPolygonF head;
        head<<tip<<tip-dir*22+side*11<<tip-dir*22-side*11;
        p.setPen(QPen(Qt::white,1.5));
        p.setBrush(QColor(46,125,50));
        p.drawPolygon(head);
        //(its name by the tip)
        QFont tf=font();
        tf.setBold(true);
        p.setFont(tf);
        const QPointF lq=c+dir*(r-62)+side*22;
        p.setPen(QColor(46,125,50));
        p.drawText(QRectF(lq.x()-50,lq.y()-10,100,20),Qt::AlignCenter,target);
    }
    //you: while moving, an arrow up (the way you're going); stopped, a dot
    p.setPen(QPen(Qt::white,2));
    p.setBrush(QColor(30,136,229));
    if(moving)
    {
        QPolygonF me;
        me<<c+QPointF(0,-26)<<c+QPointF(15,16)<<c+QPointF(0,8)<<c+QPointF(-15,16);
        p.drawPolygon(me);
    }
    else p.drawEllipse(c,9,9);
    //what's up
    p.setFont(sf);
    p.setPen(QColor(110,110,110));
    p.drawText(QRectF(0,c.y()+r+2,width(),cap),Qt::AlignCenter,moving?QString("the way you're going is up"):QString("north is up (not moving)"));
}

//----------------------------------------------------------------- NavTab

//(a route followed: this and its id; no point's id starts so)
static const QString route_key="#route:";

NavTab::NavTab(SurveyPoints *pts,QWidget *parent):QWidget(parent),points(pts)
{
    QVBoxLayout *outer=new QVBoxLayout(this);
    outer->setContentsMargins(0,0,0,0);
    QScrollArea *sc=new QScrollArea(this);
    sc->setWidgetResizable(true);
    sc->setFrameShape(QFrame::NoFrame);
    outer->addWidget(sc);
    QWidget *page=new QWidget(sc);
    //(the dial on the left; the solution, the numbers and the waypoint on
    //the right)
    QHBoxLayout *whole=new QHBoxLayout(page);
    QWidget *side=new QWidget(page);
    side->setObjectName("nav_side");
    QVBoxLayout *pl=new QVBoxLayout(side);
    pl->setContentsMargins(0,0,0,0);
    auto label=[&](double scale,bool bold,bool mono=false)
    {
        QLabel *l=new QLabel(page);
        l->setTextFormat(Qt::RichText);
        l->setTextInteractionFlags(Qt::TextSelectableByMouse);
        QFont f=mono?QFontDatabase::systemFont(QFontDatabase::FixedFont):l->font();
        f.setPointSizeF(QFont().pointSizeF()*scale);
        f.setBold(bold);
        l->setFont(f);
        return l;
    };
    auto caption=[&](const QString &t)
    {
        QLabel *l=new QLabel("<span style='color:#666'>"+t+"</span>",page);
        QFont f=l->font();
        f.setBold(true);
        l->setFont(f);
        return l;
    };
    //what kind of solution, and how good
    kind=label(1.8,true);
    kind_note=label(1.1,false);
    for(QLabel *l:{kind,kind_note})l->setWordWrap(true);
    pl->addWidget(kind);
    pl->addWidget(kind_note);
    pl->addSpacing(4);
    //the numbers, and the waypoint beside them (a small screen in a car has
    //it all without scrolling)
    QHBoxLayout *mid=new QHBoxLayout();
    QGridLayout *g=new QGridLayout();
    g->setVerticalSpacing(2);
    int row=0;
    g->addWidget(caption("SPEED"),row++,0);
    speed=label(2.6,true);
    g->addWidget(speed,row++,0);
    speed_ms=label(1.1,false);
    g->addWidget(speed_ms,row++,0);
    g->setRowMinimumHeight(row++,10);
    g->addWidget(caption("HEADING (the way you're going)"),row++,0);
    heading=label(2.6,true);
    g->addWidget(heading,row++,0);
    heading_note=label(1.1,false);
    g->addWidget(heading_note,row++,0);
    g->setRowMinimumHeight(row++,10);
    g->addWidget(caption("WHERE THE ANTENNA IS"),row++,0);
    lat=label(1.4,false,true);
    lon=label(1.4,false,true);
    height=label(1.4,false,true);
    climb=label(1.1,false);
    //(in the default datum, from its own: labelled)
    where_datum=label(1.0,false);
    where_datum->setWordWrap(true);
    //(the datum straight under latitude and longitude, which it's for; then
    //the height above sea level, its own system named on it. Until 8 Dec the
    //datum line sat under the height, so "16.25 m NZVD2016" then "WGS84 at
    //.." read as the height's datum)
    g->addWidget(lat,row++,0);
    g->addWidget(lon,row++,0);
    g->addWidget(where_datum,row++,0);
    g->addWidget(height,row++,0);
    g->addWidget(climb,row++,0);
    g->setRowStretch(row,1);
    //(the numbers' column a width of its own, for the widest they'll be:
    //sized by what's in it, it went back and forth as they changed (a speed
    //a digit longer, NE to NNE), and the dial and the waypoint's column with it)
    QWidget *left=new QWidget(page);
    left->setLayout(g);
    g->setContentsMargins(0,0,0,0);
    {
        int w=0;
        for(QLabel *l:left->findChildren<QLabel*>())if(l->text().size()>0)w=qMax(w,l->sizeHint().width());
        w=qMax(w,QFontMetrics(speed->font()).horizontalAdvance("888 km/h"));
        w=qMax(w,QFontMetrics(heading->font()).horizontalAdvance(QString::fromUtf8("888° NNW")));
        w=qMax(w,QFontMetrics(lat->font()).horizontalAdvance(QString::fromUtf8("-188.888888888°")));
        w=qMax(w,QFontMetrics(height->font()).horizontalAdvance("-8888.888 m above sea level"));
        w=qMax(w,QFontMetrics(climb->font()).horizontalAdvance("climbing -88.88 m/s"));
        left->setFixedWidth(w+8);
    }
    mid->addWidget(left);
    compass=new CompassView(page);
    whole->addWidget(compass,1);
    whole->addSpacing(6);
    whole->addWidget(side);
    //(the waypoint, a column of its own)
    QVBoxLayout *wl=new QVBoxLayout();
    wl->addWidget(caption("GO TO"));
    QHBoxLayout *gl=new QHBoxLayout();
    target=new QComboBox(page);
    target->setMinimumContentsLength(14);
    target->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    target->setToolTip("a survey point to go to (one marked, or dropped on the map), or a route through several (made on the map with its route button, or on the Points tab)");
    gl->addWidget(target);
    prev_b=new QToolButton(page);
    prev_b->setIcon(look::icon("go-previous"));
    next_b=new QToolButton(page);
    next_b->setIcon(look::icon("go-next"));
    gl->addWidget(prev_b);
    gl->addWidget(next_b);
    wl->addLayout(gl);
    QHBoxLayout *rl=new QHBoxLayout();
    route_info=label(1.0,false);
    rl->addWidget(route_info);
    again_b=new QToolButton(page);
    again_b->setIcon(look::icon("view-refresh"));
    again_b->setAutoRaise(true);
    again_b->setToolTip("start the route again, from its first point");
    rl->addWidget(again_b);
    rl->addStretch();
    wl->addLayout(rl);
    wl->addSpacing(6);
    dist=label(2.6,true);
    turn=label(1.6,true);
    dist_note=label(1.1,false);
    arrive=label(1.4,true);
    wl->addWidget(dist);
    wl->addWidget(turn);
    wl->addWidget(dist_note);
    wl->addWidget(arrive);
    wl->addStretch(1);
    QHBoxLayout *al=new QHBoxLayout();
    al->addWidget(new QLabel("arrive within",page));
    arrive_at=new QDoubleSpinBox(page);
    arrive_at->setRange(0,1000);
    arrive_at->setDecimals(2);
    arrive_at->setSingleStep(0.5);
    arrive_at->setSuffix(" m");
    arrive_at->setSpecialValueText("auto");
    arrive_at->setValue(QSettings().value("nav/arrive_m",0.0).toDouble());
    arrive_at->setToolTip("How close counts as arrived. Auto: the stake-out tolerance with RTK fixed, else twice your "
        "position's accuracy, and more at speed.");
    al->addWidget(arrive_at);
    al->addStretch();
    wl->addLayout(al);
    arrive_why=label(0.9,false);
    wl->addWidget(arrive_why);
    mid->addSpacing(14);
    //(the waypoint's column a width of its own too: "east" to "west", a
    //distance a digit longer, moved everything on the tab back and forth.
    //What's longer than it wraps)
    QWidget *right=new QWidget(page);
    right->setLayout(wl);
    wl->setContentsMargins(0,0,0,0);
    for(QLabel *l:{route_info,turn,dist_note,arrive,arrive_why})l->setWordWrap(true);
    {
        int w=qMax(gl->sizeHint().width(),al->sizeHint().width());
        w=qMax(w,QFontMetrics(dist->font()).horizontalAdvance("8888.888 m"));
        w=qMax(w,QFontMetrics(turn->font()).horizontalAdvance("go 888.888 m north,"));
        right->setFixedWidth(w+8);
    }
    mid->addWidget(right);
    pl->addLayout(mid,1);
    side->setFixedWidth(left->width()+14+right->width()+2*qMax(0,mid->spacing()));
    sc->setWidget(page);
    connect(target,QOverload<int>::of(&QComboBox::currentIndexChanged),this,[this](int)
    {
        if(filling)return;
        choose(target->currentData().toString());
    });
    //(◀ ▶: along the route while following it, else through the points)
    connect(prev_b,&QToolButton::clicked,this,[this]
    {
        if(following_route())points->set_route_at(route_id(),route_at()-1);
        else if(target->currentIndex()>target->findData(points->list().isEmpty()?QString():points->list().first().id))target->setCurrentIndex(target->currentIndex()-1);
    });
    connect(next_b,&QToolButton::clicked,this,[this]
    {
        if(following_route())points->set_route_at(route_id(),route_at()+1);
        else
        {
            //(the next point: from "(none)" the first, never a route, which
            //would start following it, and a done one from its start again)
            int k=target->currentIndex()+1;
            while((k<target->count())&&(target->itemData(k).toString().isEmpty()||target->itemData(k).toString().startsWith(route_key)))k++;
            if(k<target->count())target->setCurrentIndex(k);
        }
    });
    connect(again_b,&QToolButton::clicked,this,[this]{if(following_route())points->set_route_at(route_id(),0);});
    connect(arrive_at,QOverload<double>::of(&QDoubleSpinBox::valueChanged),this,[this](double v){QSettings().setValue("nav/arrive_m",v);refresh();});
    connect(points,&SurveyPoints::changed,this,&NavTab::refill);
    connect(points,&SurveyPoints::routes_changed,this,&NavTab::refill);
    target_id=QSettings().value("nav/target").toString();
    //(the one route of the evening of 1 December's builds, a route of its own now)
    if(target_id=="#route")
    {
        target_id=points->old_route_id.isEmpty()?QString():route_key+points->old_route_id;
        QSettings().setValue("nav/target",target_id);
    }
    refill();
}

bool NavTab::following_route() const
{
    return target_id.startsWith(route_key)&&(points->route_index(route_id())>=0);
}

QString NavTab::route_id() const
{
    return target_id.startsWith(route_key)?target_id.mid(route_key.size()):QString();
}

QList<int> NavTab::route_rows() const
{
    return points->route_rows(route_id());
}

int NavTab::route_at() const
{
    const int i=points->route_index(route_id());
    return (i>=0)?points->routes().at(i).at:0;
}

int NavTab::target_row() const
{
    if(following_route())
    {
        const QList<int> r=route_rows();
        const int at=route_at();
        return (at<r.size())?r[at]:-1;
    }
    return points->row_of(target_id);
}

void NavTab::refill()
{
    //(the route, if there is one, then the points; the one chosen kept if
    //it's still there)
    filling=true;
    target->clear();
    target->addItem("(none)",QString());
    for(const SurveyRoute &rt:points->routes())target->addItem(look::icon("draw-path"),QString("%1 (%2 points)").arg(rt.name).arg(rt.points.size()),route_key+rt.id);
    for(const SurveyPoint &p:points->list())target->addItem(QString("%1  (%2)").arg(p.name,Position::kind(p.mode)),p.id);
    int i=target->findData(target_id);
    if(i<0)
    {
        i=0;
        target_id.clear();
    }
    target->setCurrentIndex(i);
    filling=false;
    prev_b->setToolTip(following_route()?"the waypoint before this one on the route":"the point before this one");
    next_b->setToolTip(following_route()?"on to the next waypoint on the route (I'm there, or skip it)":"the next point");
    again_b->setVisible(following_route());
    emit target_changed(target_row());
    //(the map's route only when the one followed changes: one shown from
    //the Routes tab stays shown through the points' and routes' changes)
    const QString f=following_route()?route_id():QString();
    if(f!=followed_said)
    {
        followed_said=f;
        emit route_followed(f);
    }
    refresh();
}

void NavTab::choose(const QString &id)
{
    target_id=id;
    QSettings().setValue("nav/target",id);
    //(a route that's done: again from the start)
    if(following_route()&&(route_at()>=route_rows().size()))points->set_route_at(route_id(),0);
    refill();
}

void NavTab::go_to(int row)
{
    const QVector<SurveyPoint> &v=points->list();
    if((row<0)||(row>=v.size()))choose(QString());
    else choose(v[row].id);
}

void NavTab::follow_route(const QString &route_id)
{
    //(said to the map even if it's the one followed already: Go on it again
    //after another was shown from the Routes tab draws it again)
    followed_said="\x01";
    choose(route_key+route_id);
}

void NavTab::update_from(const Snapshot &s)
{
    last=s;
    //(arriving: a step a second by the position's time, however fast they
    //come (--fix-rate): "held for 3 s" is 3 of them, and passing one
    //counts its distance growing 3 times)
    const Position p=s.position();
    if(!p.ok||!std::isfinite(p.t)||!std::isfinite(stepped_t)||(p.t-stepped_t>=0.9)||(p.t<stepped_t))
    {
        stepped_t=p.ok?p.t:qQNaN();
        step_arrival();
    }
    refresh();
}

double NavTab::arrive_radius(const Position &p,const SurveyPoint &t,QString &why) const
{
    //(stakeout.h: with RTK fixed the stake-out tolerance (Settings, Survey),
    //else twice the position's sigma; the point's own accuracy (a design
    //point's none); 2 s at the speed when moving; or as set)
    const Snapshot &s=last;
    const bool have_v=s.fix.ok&&std::isfinite(s.fix.vel[0])&&std::isfinite(s.fix.vel[1]);
    const double vv=have_v?std::hypot(s.fix.vel[0],s.fix.vel[1]):0.0;
    const stakeout::Radius r=stakeout::arrive_radius(p,t,vv,SurveySettings::load().tolerance_mm/1000.0,arrive_at->value());
    why=r.why;
    return r.r;
}

void NavTab::step_arrival()
{
    const Snapshot &s=last;
    const Position p=s.position();
    const int r=target_row();
    const QString id=(r>=0)?points->list().at(r).id:QString();
    //(a new waypoint: counting from the start. On a route, each visit's its
    //own: one there twice in a row (the Routes tab can do that) was never
    //reached the second time until it was gone away from and come back to)
    const QString key=following_route()?QString("%1@%2:%3").arg(id,route_id()).arg(route_at()):id;
    if(key!=counted_id)
    {
        counted_id=key;
        min_d=last_d=start_d=qQNaN();
        growing=held=0;
        reached=false;
    }
    if((r<0)||!p.ok)
    {
        held=0;
        return;
    }
    const SurveyPoint t=points->list().at(r);
    double d,b;
    way_to(p,t,d,b);
    QString why;
    const double radius=arrive_radius(p,t,why);
    const bool have_v=s.fix.ok&&std::isfinite(s.fix.vel[0])&&std::isfinite(s.fix.vel[1]);
    const double v=have_v?std::hypot(s.fix.vel[0],s.fix.vel[1]):0.0;
    const bool within=d<radius;
    held=within?held+1:0;
    growing=(std::isfinite(last_d)&&(d>last_d+0.05))?growing+1:0;
    min_d=std::isfinite(min_d)?std::min(min_d,d):d;
    if(!std::isfinite(start_d))start_d=d;
    last_d=d;
    if(reached)
    {
        //(gone well away again: it can be arrived at again, coming back to
        //it: passing it counts again only from there, not driving on away,
        //which until 2 December said "passed" every other second)
        if(d>std::max(2*radius,radius+1))
        {
            reached=false;
            min_d=start_d=d;
            growing=0;
        }
        return;
    }
    //within it (slow: held for 3 s), or (driving) passed it: closer than
    //where it was chosen from (one chosen behind isn't passed driving on)
    if(within&&((v>=1.0)||(held>=3)))arrived(t,d,b,QString("%1 from it").arg((d<1)?QString("%1 m").arg(d,0,'f',3):QString("%1 m").arg(d,0,'f',1)),false);
    else if((v>=2.0)&&(growing>=3)&&(min_d<std::max(3*radius,30.0))&&(min_d<start_d-std::max(1.0,radius/2)))
        arrived(t,min_d,b,QString("%1 m from it at the closest").arg(min_d,0,'f',1),true);
}

void NavTab::arrived(const SurveyPoint &t,double d,double b,const QString &how,bool passed)
{
    reached=true;
    const Position p=last.position();
    QString n=QString("%1 %2: %3").arg(passed?"passed":"reached",t.name,how);
    if(!passed&&(d<10))
    {
        //(how far off, which way: for staking out)
        const double e=d*std::sin(qDegreesToRadians(b)),no=d*std::cos(qDegreesToRadians(b));
        n+=QString(" (it %1 m %2, %3 m %4 of the antenna)").arg(std::fabs(no),0,'f',3).arg((no>=0)?"north":"south").arg(std::fabs(e),0,'f',3).arg((e>=0)?"east":"west");
    }
    n+=", the antenna "+Position::kind(p.mode);
    emit note(n);
    flash=QString("&#10004; %1 %2").arg(t.name.toHtmlEscaped(),passed?"passed":"reached");
    flash_until=QDateTime::currentMSecsSinceEpoch()+6000;
    //(the route: on to the next)
    if(following_route())
    {
        const int at=route_at();
        const QString name=points->routes().at(points->route_index(route_id())).name;
        if(at+1>=route_rows().size())
        {
            flash=QString("&#10004; %1's done").arg(name.toHtmlEscaped());
            emit note(name+"'s done");
        }
        points->set_route_at(route_id(),at+1);
    }
}

void NavTab::refresh()
{
    const Snapshot &s=last;
    const Position p=s.position();
    //the solution
    if(!p.ok)
    {
        look::set_text(kind,"<span style='color:#757575'>&#9679; NO POSITION</span>");
        look::set_text(kind_note,"waiting for a fix");
    }
    else
    {
        QString k=Position::kind(p.mode).toUpper();
        if(Position::is_rtk(p.mode)&&s.rtk.says_kinematic)k+=s.rtk.kinematic?QString(" &middot; kinematic"):QString(" &middot; static");
        if(Position::is_rtk(p.mode)&&!s.rtk.state_short().isEmpty())k+=" &middot; "+s.rtk.state_short().toHtmlEscaped();
        look::set_text(kind,QString("<span style='color:%1'>&#9679; %2</span>").arg(look::mode_colour(p.mode).name(),k));
        QString n;
        const int dp=(p.mode==4)?3:2;
        if(std::isfinite(p.sigma_h))n=QString("&plusmn;<b>%1 m</b> across, &plusmn;<b>%2 m</b> up").arg(p.sigma_h,0,'f',dp).arg(std::isfinite(p.sigma_v)?QString::number(p.sigma_v,'f',dp):QString("-"));
        if(Position::is_rtk(p.mode))n+=QString("%1base %2, %3 km away").arg(n.isEmpty()?"":" &middot; ").arg(s.rtk.base_name.toHtmlEscaped()).arg(s.rtk.baseline/1000,0,'f',1);
        //(kinematic: keep still to fix, or move)
        if(!s.rtk.kinematic_advice().isEmpty()&&s.rtk.recent())n+="<br><b>"+s.rtk.kinematic_advice().toHtmlEscaped()+"</b>";
        else if(p.mode==3)n+=QString("%1SBAS S%2's corrections").arg(n.isEmpty()?"":" &middot; ").arg(s.fix.sbas);
        else if(!Position::is_rtk(p.mode))n+=QString("%1no corrections").arg(n.isEmpty()?"":" &middot; ");
        n+=QString(" &middot; %1 satellites").arg(s.fix.used());
        look::set_text(kind_note,n);
    }
    //speed, heading, climb (the fix's velocity: RTK's has none)
    const bool have_v=s.fix.ok&&std::isfinite(s.fix.vel[0])&&std::isfinite(s.fix.vel[1]);
    const double v=have_v?std::hypot(s.fix.vel[0],s.fix.vel[1]):qQNaN();
    const bool moving=have_v&&(v>=moving_speed);
    const double hd=moving?std::fmod(qRadiansToDegrees(std::atan2(s.fix.vel[0],s.fix.vel[1]))+360.0,360.0):qQNaN();
    look::set_text(speed,have_v?QString("%1 km/h").arg(v*3.6,0,'f',(v*3.6<10)?1:0):QString("-"));
    look::set_text(speed_ms,have_v?QString("%1 m/s").arg(v,0,'f',2):QString());
    look::set_text(heading,moving?QString("%1&deg; %2").arg(degrees(hd),compass_point(hd)):QString("-"));
    look::set_text(heading_note,moving?QString("from north, clockwise"):(have_v?QString("not moving (under %1 m/s)").arg(moving_speed):QString()));
    look::set_text(climb,(have_v&&std::isfinite(s.fix.vel[2]))?QString("climbing %1 m/s").arg(s.fix.vel[2],0,'f',2):QString());
    const int dp=(p.mode==4)?9:((p.mode==5)?8:7),hp=(p.mode==4)?3:2;
    //(where the antenna is, in the default datum (Settings, Map) from its
    //own: the fix's WGS84 at its time, RTK's its base's. NZTM2000 and UTM:
    //northing and easting. Its height above sea level moved as its
    //ellipsoidal height is)
    const MapDatum *md=MapDatum::shared();
    const MapDatum::Display dd=md->display();
    const MapDatum::Placed pp=p.ok?md->place(p,dd):MapDatum::Placed();
    double ge=0,gn=0;
    QString zone;
    if(p.ok&&pp.in_datum&&MapDatum::grid_xy(dd,pp.lat,pp.lon,ge,gn,&zone))
    {
        //(UTM's with its zone: "60S N 5428654.32 m")
        const QString z=zone.isEmpty()?QString():zone+" ";
        look::set_text(lat,QString("%1N %2 m").arg(z).arg(gn,0,'f',hp));
        look::set_text(lon,QString("%1E %2 m").arg(z).arg(ge,0,'f',hp));
    }
    else
    {
        look::set_text(lat,p.ok?QString::number(pp.lat,'f',dp)+"&deg;":QString("-"));
        look::set_text(lon,p.ok?QString::number(pp.lon,'f',dp)+"&deg;":QString("-"));
    }
    //(above sea level: NZVD2016 where NZGeoid2016 covers, else EGM96, named)
    const heights::Height hs=p.ok?heights::sea_level(p):heights::Height();
    look::set_text(height,hs.ok()?QString("%1 m %2").arg(hs.value,0,'f',hp).arg(heights::name(hs.system)):QString("-"));
    height->setToolTip(hs.ok()?hs.note+".\n"+heights::about()+" That holds whatever the default datum (Settings, Map), which sets "
                                                               "the latitude and longitude only.":QString());
    const QString dl=p.ok?md->datum_label(pp,dd,MapDatum::epoch_of(p)):QString();
    look::set_text(where_datum,p.ok?QString("<span style='color:#666'>%1</span>").arg(dl.toHtmlEscaped()):QString());
    where_datum->setToolTip(p.ok?md->how(pp,MapDatum::epoch_of(p),dd):QString());
    //the route
    const int r=target_row();
    const QList<int> rr=route_rows();
    const QString rname=following_route()?points->routes().at(points->route_index(route_id())).name.toHtmlEscaped():QString();
    if(following_route())
    {
        const int at=route_at();
        if(at>=rr.size())look::set_text(route_info,QString("%1: done (%2 points)").arg(rname).arg(rr.size()));
        else
        {
            //(what's left: to the next, then from one to the next to the end)
            double left=0;
            bool known=p.ok&&(r>=0);
            if(known)
            {
                double dd,bb;
                way_to(p,points->list().at(r),dd,bb);
                left=dd;
                for(int k=at+1;k<rr.size();k++)if((rr[k-1]>=0)&&(rr[k]>=0))
                    left+=between(points->list().at(rr[k-1]),points->list().at(rr[k]));
            }
            look::set_text(route_info,QString("%1: <b>%2 of %3</b>%4").arg(rname).arg(at+1).arg(rr.size())
                           .arg(known?QString(", %1 to go").arg((left>=1000)?QString("%1 km").arg(left/1000,0,'f',2):QString("%1 m").arg(left,0,'f',0)):QString()));
        }
    }
    else look::set_text(route_info,points->routes().isEmpty()?QString():QString("%1 route%2 to choose from above").arg(points->routes().size()).arg((points->routes().size()==1)?"":"s"));
    prev_b->setEnabled(following_route()?(route_at()>0):(target->currentIndex()>target->findData(points->list().isEmpty()?QString():points->list().first().id)));
    next_b->setEnabled(following_route()?(route_at()<rr.size()):(target->currentIndex()+1<target->count()));
    //the waypoint
    const QString fl=(QDateTime::currentMSecsSinceEpoch()<flash_until)?flash:QString();
    double d=qQNaN(),b=qQNaN();
    bool close=false;
    if((r>=0)&&p.ok)
    {
        const SurveyPoint &t=points->list().at(r);
        double up=qQNaN();
        QString apart;
        way_to(p,t,d,b,&up,&apart);
        QString why;
        const double radius=arrive_radius(p,t,why);
        //(mm whenever RTK is fixed, or the radius is under half a metre)
        const bool mm=(p.mode==4)||(radius<0.5);
        const int ddp=(mm&&(d<100))?3:((d<100)?2:1);
        look::set_text(dist,(d>=1000)?QString("%1 km").arg(d/1000,0,'f',(d<10000)?2:1):QString("%1 m").arg(d,0,'f',ddp));
        QString n=QString("%1 towards %2&deg; %3").arg(t.name.toHtmlEscaped(),degrees(b),compass_point(b));
        //(from the ground under the pole, Settings, Survey's, as cut and
        //fill is: the point's height is its mark's)
        const double pole_now=SurveySettings::load().antenna_height;
        if(std::isfinite(up))up+=pole_now;
        if(std::isfinite(up))n+=QString("<br>%1 %2 m%3").arg((up>=0)?"up":"down").arg(std::fabs(up),0,'f',(t.dropped()?1:hp))
                                  .arg((pole_now!=0)?QString(" <small>(from the ground under the pole)</small>"):QString());
        //(at this speed: the part of it towards the waypoint)
        if(moving)
        {
            const double vmg=v*std::cos(qDegreesToRadians(b-hd));
            if(vmg>moving_speed)
            {
                const double eta=d/vmg;
                n+="<br>at this speed "+((eta<60)?QString("%1 s").arg(eta,0,'f',0):((eta<3600)?QString("%1 min %2 s").arg((int)(eta/60)).arg((int)std::fmod(eta,60)):
                                                                                                         QString("%1 h %2 min").arg((int)(eta/3600)).arg((int)std::fmod(eta/60,60))));
            }
            else n+="<br>not getting closer";
        }
        //(both in the map's datum, each from its own; one that couldn't be
        //put in it (no model, its datum not known): about a metre out)
        if(!apart.isEmpty())n+=QString("<br><span style='color:#c62828'>not both in %1 (%2): about a metre out</span>")
                                  .arg(MapDatum::shared()->display_name(MapDatum::shared()->comparison()),apart.toHtmlEscaped());
        look::set_text(dist_note,n);
        //close and slow: the close up, and which way to step
        close=(!have_v||(v<1.0))&&(d<std::max(10.0,3*radius));
        if(close)
        {
            const double e=d*std::sin(qDegreesToRadians(b)),no=d*std::cos(qDegreesToRadians(b));
            const int sdp=mm?3:2;
            QString go=QString("go %1 m %2, %3 m %4").arg(std::fabs(no),0,'f',sdp).arg((no>=0)?"north":"south").arg(std::fabs(e),0,'f',sdp).arg((e>=0)?"east":"west");
            //(cut and fill: the point's height less the ground's under the
            //pole, Settings, Survey's antenna height taken off the antenna's)
            const double pole=SurveySettings::load().antenna_height;
            const stakeout::CutFill cf=stakeout::cut_fill(p,t,pole);
            if(cf.ok)go+=QString("<br>%1 <span style='font-size:small;font-weight:normal'>(%2; the pole's %3 m taken off)</span>")
                         .arg(stakeout::cut_fill_text(cf.fill),(cf.fill>=0)?QString("raise"):QString("lower")).arg(pole,0,'f',3);
            else if(!cf.why.isEmpty())go+=QString("<br><span style='font-size:small;font-weight:normal'>no cut or fill: %1</span>").arg(cf.why.toHtmlEscaped());
            look::set_text(turn,go);
            compass->set_closeup(true,e,no,radius);
        }
        else if(moving)
        {
            const double rel=std::remainder(b-hd,360.0);
            QString tt;
            if(std::fabs(rel)<10)tt="&#8593; ahead";
            else if(std::fabs(rel)>160)tt="&#8595; behind you";
            else tt=(rel>0)?QString("&#8631; turn right %1&deg;").arg(rel,0,'f',0):QString("&#8630; turn left %1&deg;").arg(-rel,0,'f',0);
            look::set_text(turn,tt);
        }
        else look::set_text(turn,"");
        const QString rad=(radius<1)?QString("%1 mm").arg(radius*1000,0,'f',0):QString("%1 m").arg(radius,0,'f',(radius<10)?1:0);
        look::set_text(arrive_why,QString("<span style='color:#666'>now %1: %2</span>").arg(rad,why));
        //(there, or holding still to be. Staking out with RTK fixed: in
        //tolerance only while the fix is held; a receiver that doesn't say
        //(an LC29H's RTK) says so)
        QString a=fl;
        if(a.isEmpty()&&(d<radius))
        {
            a=(reached||(have_v&&(v>=1.0)))?QString("&#10004; you're there"):QString("hold still&hellip; %1 s").arg(std::max(1,3-held));
            if((p.mode==4)&&(why=="the stake-out tolerance"))
            {
                const QString hw=s.rtk.hold_word();
                if(hw=="held")a=QString("&#10004; IN TOLERANCE (%1, held)").arg(rad)+(reached?QString():QString(" &middot; hold still&hellip; %1 s").arg(std::max(1,3-held)));
                else if(hw.isEmpty())a+=QString("<br><span style='font-size:small'>within %1, RTK fixed: this receiver doesn't say if the fix is held</span>").arg(rad);
                else a=QString("<span style='color:#e65100'>within %1, but the fix is %2: wait for it to be held</span>").arg(rad,hw);
            }
        }
        look::set_text(arrive,a.isEmpty()?QString():"<span style='color:#2e7d32'>"+a+"</span>");
    }
    else
    {
        const bool done=following_route()&&(route_at()>=rr.size());
        look::set_text(dist,(r>=0)?QString("-"):(done?QString("<span style='color:#2e7d32'>done</span>"):QString("<span style='color:#9e9e9e'>no waypoint</span>")));
        look::set_text(dist_note,(r>=0)?QString("waiting for a position"):(done?QString("every waypoint on the route reached<br>(&#8635; to start it again, &#9664; to go back to one)"):
                                                                                QString("choose a survey point above, or make a route on the map")));
        look::set_text(turn,"");
        look::set_text(arrive,fl.isEmpty()?QString():"<span style='color:#2e7d32'>"+fl+"</span>");
        look::set_text(arrive_why,"");
    }
    if(!close)compass->set_closeup(false);
    compass->set(moving,moving?hd:0,b,(r>=0)?points->list().at(r).name:QString());
}
