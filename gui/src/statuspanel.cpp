#include "statuspanel.h"
#include "heights.h"
#include "look.h"
#include "mapdatum.h"
#include "timeshown.h"

#include <QDateTime>
#include <QFrame>
#include <QHBoxLayout>
#include <QResizeEvent>
#include <QPainter>
#include <QRadialGradient>
#include <QTimeZone>
#include <cmath>

//(the lights' tooltips: what they say, after their state's words)
static const char *samples_legend="the SDR's samples coming in: green none lost, yellow some lost earlier in this run, "
                                  "red some lost in the last second (USB, or a computer that can't keep up); grey "
                                  "for an input that isn't an SDR";
static const char *rtk_legend="RTK, a base station's corrections and the solution with them: green fixed, yellow float "
                              "or code only, red the caster not connected or nothing solved for 10 s, grey off";
static const char *rtk_off_tip="off: no corrections (Settings, Corrections).\nRTK, a base station's corrections and the "
                               "solution with them: green fixed, yellow float or code only, red the caster not connected "
                               "or nothing solved for 10 s";

//(the position label's tooltip with no position)
static const char *position_about="latitude and longitude in the default datum (Settings, Map), named after them, as the Map, Points, "
                                  "Navigate and RTK tabs show positions; each put in it from its own (the receiver's fix WGS84 at its time, "
                                  "RTK's its base's: LINZ's NZGD2000) by LINZ's deformation model. Then the height above sea level: NZVD2016 "
                                  "where NZGeoid2016 covers, else EGM96's, whatever the default datum. Then the filter's 1-sigma, "
                                  "horizontally and up";

Led::Led(const QString &name,QWidget *parent):QWidget(parent),name(name)
{
    setToolTip(name);
    setSizePolicy(QSizePolicy::Fixed,QSizePolicy::Fixed);
}

void Led::set_state(State s,const QString &tip)
{
    state=s;
    setToolTip(name+": "+tip);
    update();
}

void Led::set_text(const QString &t)
{
    if(t==text)return;
    text=t;
    updateGeometry();
    update();
}

void Led::set_compact(bool c)
{
    if(c==compact)return;
    compact=c;
    updateGeometry();
    update();
}

int Led::width_for(bool c) const
{
    const int h=fontMetrics().height();
    return c?h+2:h+6+fontMetrics().horizontalAdvance(shown());
}

QSize Led::sizeHint() const
{
    return QSize(width_for(compact),fontMetrics().height()+4);
}

void Led::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const int h=fontMetrics().height();
    const QRectF r(1,(height()-h)/2.0,h,h);
    QColor c;
    switch(state)
    {
    case Green:c=QColor(60,200,60);break;
    case Yellow:c=QColor(250,200,30);break;
    case Red:c=QColor(230,50,40);break;
    default:c=QColor(160,160,160);break;
    }
    //(a glossy light: bright at the top left, darker at the edge)
    QRadialGradient g(r.center()-QPointF(h*0.18,h*0.18),h*0.7);
    g.setColorAt(0,c.lighter(170));
    g.setColorAt(0.6,c);
    g.setColorAt(1,c.darker(160));
    p.setBrush(g);
    p.setPen(QPen(c.darker(220),1));
    p.drawEllipse(r);
    p.setPen(palette().color(QPalette::WindowText));
    if(!compact)p.drawText(QRectF(r.right()+4,0,width()-r.right()-4,height()),Qt::AlignVCenter|Qt::AlignLeft,shown());
}

static QFrame *separator(QWidget *parent)
{
    QFrame *f=new QFrame(parent);
    f->setFrameShape(QFrame::VLine);
    f->setFrameShadow(QFrame::Sunken);
    return f;
}

StatusPanel::StatusPanel(QWidget *parent):QWidget(parent)
{
    QHBoxLayout *l=new QHBoxLayout(this);
    l->setContentsMargins(6,2,6,2);
    l->setSpacing(10);
    receiver=new Led("Receiver",this);
    //(the SDR's samples coming in, and RTK's corrections and solution: until
    //9 Dec called "RF" and "NTRIP", the user's names now)
    rf=new Led("Samples",this);
    rf->setObjectName("samples_light");
    fix=new Led("Fix",this);
    ntrip=new Led("RTK",this);
    ntrip->setObjectName("rtk_light");
    apps=new Led("NMEA",this);
    for(Led *x:{receiver,rf,fix,ntrip,apps})l->addWidget(x);
    ntrip->set_state(Led::Off,rtk_off_tip);
    apps->hide();
    sep_sats=separator(this);
    l->addWidget(sep_sats);
    sats=new QLabel(this);
    dop=new QLabel(this);
    position=new QLabel(this);
    utc=new QLabel(this);
    utc->setObjectName("status_time");
    ttff=new QLabel(this);
    sats->setToolTip("satellites in the fix / tracked, by system");
    dop->setToolTip("horizontal and vertical dilution of precision");
    position->setToolTip(position_about);
    position->setObjectName("status_position");
    position->setTextInteractionFlags(Qt::TextSelectableByMouse);
    //(a long position cut short rather than widening the window)
    position->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
    position->setMinimumWidth(160);
    ttff->setToolTip("seconds of signal to the first fix");
    l->addWidget(sats);
    sep_dop=separator(this);
    l->addWidget(sep_dop);
    l->addWidget(dop);
    l->addWidget(separator(this));
    l->addWidget(position,1);
    sep_utc=separator(this);
    l->addWidget(sep_utc);
    l->addWidget(utc);
    l->addWidget(ttff);
    set_connected(false,"");
}

void StatusPanel::resizeEvent(QResizeEvent *e)
{
    QWidget::resizeEvent(e);
    arrange();
}

void StatusPanel::arrange()
{
    //(what each needs, shown or not; the position at least its 160 px and
    //what's left. Left out in turn: the time to the first fix, the DOPs,
    //the satellites, the lights' names. Until 2 December a window under
    //about 1000 px drew the position over the time)
    QHBoxLayout *l=static_cast<QHBoxLayout*>(layout());
    const int sp=l->spacing(),sepw=sep_utc->sizeHint().width()+sp;
    const QMargins m=l->contentsMargins();
    auto w=[&](QWidget *x){return x->sizeHint().width()+sp;};
    auto leds=[&](bool compact)
    {
        int t=0;
        for(Led *x:{receiver,rf,fix,ntrip,apps})if(!x->isHidden())t+=x->width_for(compact)+sp;
        return t;
    };
    const int base=m.left()+m.right()+position->minimumWidth()+sp+sepw+w(utc)+sepw;
    const int avail=width();
    int need=base+leds(false)+w(sats)+sepw+w(dop)+sepw+(ttff->text().isEmpty()?0:w(ttff));
    bool show_ttff=true,show_dop=true,show_sats=true,compact=false;
    if(need>avail){show_ttff=false;need-=ttff->text().isEmpty()?0:w(ttff);}
    if(need>avail){show_dop=false;need-=w(dop)+sepw;}
    if(need>avail){show_sats=false;need-=w(sats)+sepw;}
    if(need>avail)compact=true;
    for(Led *x:{receiver,rf,fix,ntrip,apps})x->set_compact(compact);
    ttff->setVisible(show_ttff);
    dop->setVisible(show_dop);
    sep_dop->setVisible(show_dop);
    sats->setVisible(show_sats);
    sep_sats->setVisible(show_sats||show_dop);
}

void StatusPanel::set_antex_warning(const QString &text)
{
    antex_warning=text;
}

void StatusPanel::set_quiet(double seconds,const QString &where)
{
    if(seconds<=0)
    {
        if(quiet)receiver->set_state(Led::Green,"connected to "+where);
        quiet=false;
        return;
    }
    quiet=true;
    receiver->set_state(Led::Yellow,QString("connected to %1, but nothing from it for %2 s (its input stalled? the SDR unplugged?)").arg(where).arg(seconds,0,'f',0));
    QString p=position->text();
    const int k=p.indexOf(" [");
    if(k>=0)p=p.left(k);
    if(p!="no fix")look::set_text(position,p+QString(" [%1 s old]").arg(seconds,0,'f',0));
}

void StatusPanel::set_connected(bool connected,const QString &where)
{
    quiet=false;
    receiver->set_state(connected?Led::Green:Led::Red,connected?"connected to "+where:"not connected"+(where.isEmpty()?QString():" (trying "+where+")"));
    if(!connected)
    {
        rf->set_state(Led::Off,QString("no receiver.\n")+samples_legend);
        fix->set_state(Led::Off,"no receiver");
        ntrip->set_state(Led::Off,QString("no receiver.\n")+rtk_legend);
        apps->hide();
        sats->setText("-");
        dop->setText("-");
        position->setText("no fix");
        position->setToolTip(position_about);
        utc->setText("-");
        ttff->clear();
    }
    arrange();
}

//"fixed (11 of 11 double differences, ratio 8.4), the corrections 1.2 s old"
static QString rtk_words(const RtkInfo &r)
{
    QString t=r.mode;
    if(r.mode=="fixed")t+=QString(" (%1 of %2 double differences, ratio %3)").arg(r.fixed_dd).arg(r.dd).arg(r.ratio_text());
    //(too far: float only, the distance guard's, and never BIE then)
    else if(r.mode=="float")t+=(r.says_limit&&r.too_far)?QString(" (%1 double differences, %2)").arg(r.dd).arg(r.far_words())
                                                        :QString(" (%1 double differences, not fixed yet%2)").arg(r.dd).arg(r.is_bie()?QString("; the position their whole-cycle candidates weighed, BIE"):QString());
    else if(r.mode=="dgnss")t+=" (code only)";
    if(!r.state_text().isEmpty())t+=", "+r.state_text();
    if(std::isfinite(r.age))t+=QString(", the corrections %1 s old").arg(r.age,0,'f',1);
    return t;
}

void StatusPanel::update_from(const Snapshot &s)
{
    //Samples: what the SDR lost (zeros) since the last second
    if(s.lost<0)rf->set_state(Led::Off,s.input+" (not an SDR, nothing to lose).\n"+samples_legend);
    else
    {
        const qint64 lost=s.lost+qMax<qint64>(0,s.behind);
        const bool now=(last_lost>=0)&&(lost>last_lost);
        rf->set_state(now?Led::Red:(lost>0?Led::Yellow:Led::Green),
                      s.input+QString(": %1 samples lost so far").arg(lost)+(now?" (some in the last second)":"")+".\n"+samples_legend);
        last_lost=lost;
    }
    if(!s.fix.ok)fix->set_state(Led::Red,"no fix");
    else
    {
        QString t=QString("3D fix from %1 satellites (%2, ionosphere %3)").arg(s.fix.used()).arg(s.fix.solver,s.fix.iono);
        if(s.fix.sbas)t+=QString(", SBAS S%1's corrections").arg(s.fix.sbas);
        if(s.rtk.recent())t+="; RTK "+rtk_words(s.rtk);
        fix->set_state(Led::Green,t);
    }
    //RTK: the corrections (off: none asked for; red: the caster isn't
    //connected or nothing's been solved for 10 s; yellow: code only or
    //float; green: fixed)
    if(!s.rtk.have)ntrip->set_state(Led::Off,rtk_off_tip);
    else
    {
        const RtkInfo &r=s.rtk;
        QString t=QString("base %1").arg(r.base_name.isEmpty()?QString("(not known yet)"):r.base_name);
        if(r.base_id>=0)t+=QString(" (station %1)").arg(r.base_id);
        if(std::isfinite(r.baseline))t+=QString(", %1 km away").arg(r.baseline/1000,0,'f',1);
        t+=QString("; caster %1, %2 kB").arg(r.caster_state.isEmpty()?QString(r.connected?"connected":"not connected"):r.caster_state).arg(r.bytes/1000.0,0,'f',0);
        if(r.recent())t+="; "+rtk_words(r);
        else t+="; nothing solved"+(std::isfinite(r.age)?QString(" for %1 s").arg(r.age,0,'f',0):QString(" yet"));
        t+=QString("; this run %1 of %2 epochs fixed").arg(r.fixed).arg(r.epochs);
        t+=QString(".\n")+rtk_legend;
        if(!antex_warning.isEmpty())t+="\nWARNING: "+antex_warning;
        Led::State st=Led::Red;
        if(r.recent()&&(r.connected||(r.caster_state=="recorded")))st=(r.mode=="fixed")?Led::Green:Led::Yellow;
        ntrip->set_state(st,t);
    }
    //NMEA over TCP (a phone's QField): shown while the receiver serves it,
    //green with apps connected, and how many
    apps->setVisible(s.nmea_tcp.have);
    if(s.nmea_tcp.have)
    {
        const NmeaTcpInfo &n=s.nmea_tcp;
        const QString where=((n.listen=="*")?QString("every address"):n.listen)+QString(" port %1").arg(n.port)+
                            ((n.listen=="127.0.0.1")?QString(" (this computer only)"):QString());
        QString t=(n.clients>0)?QString("%1 app%2 connected").arg(n.clients).arg((n.clients==1)?"":"s"):QString("no app connected");
        t+=" (QField and others: Settings, Output), on "+where+QString("; this run %1 served").arg(n.served);
        if(n.dropped)t+=QString(", %1 dropped for falling behind").arg(n.dropped);
        apps->set_text((n.clients>0)?QString("NMEA: %1").arg(n.clients):QString());
        apps->set_state((n.clients>0)?Led::Green:Led::Off,t);
    }
    //used/tracked by system
    int tracked[4]={0,0,0,0};
    for(const SatInfo &x:s.sats)if(x.state==3)
    {
        const int k=(x.sys=='G')?0:((x.sys=='E')?1:((x.sys=='C')?2:3));
        tracked[k]++;
    }
    const int used[4]={s.fix.used_g,s.fix.used_e,s.fix.used_c,s.fix.used_j};
    const char syss[4]={'G','E','C','J'};
    QString t;
    for(int k=0;k<4;k++)
    {
        if(!tracked[k]&&!used[k])continue;
        t+=QString("<span style='color:%1'><b>%2</b></span> %3/%4&nbsp;&nbsp;").arg(look::system_colour(syss[k]).name()).arg(syss[k]).arg(used[k]).arg(tracked[k]);
    }
    sats->setText(t.isEmpty()?QString("-"):t);
    dop->setText(s.fix.ok?QString("HDOP %1  VDOP %2").arg(s.fix.hdop,0,'f',1).arg(s.fix.vdop,0,'f',1):QString("-"));
    update_position(s);
    ttff->setText(std::isfinite(s.fix.first_fix)?QString("TTFF %1 s").arg(s.fix.first_fix,0,'f',1):QString());
    arrange();
}

//(an MJD as the times are shown, UTC, local time in brackets if chosen
//(timeshown.h): "21:30:05 UTC", with the date "7 Dec 2026 21:30:05 UTC")
static QString utc_text(double mjd,bool with_date)
{
    if(!std::isfinite(mjd))return "an unknown time";
    return TimeShown::text(TimeShown::from_mjd(mjd),with_date?"d MMM yyyy HH:mm:ss":"HH:mm:ss");
}

//(MJD's day isn't today's (MapDatum's today, noon UTC), UTC's days)
static bool not_today(double mjd,double today)
{
    if(!std::isfinite(today))return true;
    return TimeShown::from_mjd(mjd).date()!=TimeShown::from_mjd(today).date();
}

//the datum a position's shown in, short for the status bar: the default's
//name alone ("NZGD2000", "WGS84 now", "ITRF2020 at 7 Dec 2026 UTC", "WGS84 now
//in UTM zone 56S"), whatever datum it came from; that's in the tooltip, with
//how it was put there (until 8 Dec "WGS84 now (from NZGD2000)" here was read
//as NZGD2000 shown). One that couldn't be put in it, as measured, its time
//to the second with its zone (its date only when it isn't today's) and why:
//"WGS84 at 21:30:05 UTC as measured (outside LINZ's deformation model)"
static QString short_label(const MapDatum &md,const MapDatum::Placed &p,MapDatum::Display d,double mjd,const QString &zone)
{
    const bool dated=(p.frame==MapDatum::Wgs84)||(p.frame==MapDatum::Itrf2020);
    const QString at=utc_text(mjd,not_today(mjd,md.today()));
    const QString own=((p.frame==MapDatum::AsMeasured)&&!p.base.isEmpty())?QString("base %1's datum").arg(p.base):
                      MapDatum::frame_name(p.frame)+(dated?" at "+at:QString());
    if(!p.in_datum)return own+" as measured ("+p.note+")";
    //(UTM's: its zone, "WGS84 now in UTM zone 56S")
    if(!zone.isEmpty())return "WGS84 now in UTM zone "+zone;
    switch(d)
    {
    case MapDatum::ShowItrf2020Own:
        //(WGS84 and ITRF2020 as they are; NZGD2000 put at the fix's time)
        return p.moved?"ITRF2020 at "+at:own;
    case MapDatum::ShowWgs84Today:
        return "WGS84 now";
    default:
        return md.display_name(d);
    }
}

QString StatusPanel::position_text(const Snapshot &s,QString *tip)
{
    //(RTK's position while it's solving, else the fix's: as the map has it)
    const Position p=s.position();
    if(!p.ok)
    {
        if(tip)*tip=position_about;
        return "no fix";
    }
    const bool rtk=Position::is_rtk(p.mode);
    //in the default datum, from its own at its time: MapDatum::place, as
    //the map and the Navigate tab put it. NZTM2000 and UTM: northing and easting
    const MapDatum *md=MapDatum::shared();
    const MapDatum::Display d=md->display();
    const double mjd=MapDatum::epoch_of(p);
    const MapDatum::Placed pl=md->place(p,d);
    //(RTK's to the mm and 1e-9 degrees, the fix's to the dm and 1e-7)
    const int dp=rtk?9:7,mp=rtk?3:1;
    QString t,zone;
    double e=0,n=0;
    if(pl.in_datum&&MapDatum::grid_xy(d,pl.lat,pl.lon,e,n,&zone))t=QString("N %1  E %2").arg(n,0,'f',mp).arg(e,0,'f',mp);
    else t=QString("%1  %2").arg(pl.lat,0,'f',dp).arg(pl.lon,0,'f',dp);
    //(the datum they're in straight after them; then the height above sea
    //level in the one system, NZVD2016 where NZGeoid2016 covers (from its
    //NZGD2000 height), else EGM96's, whatever the datum chosen for latitude
    //and longitude: "height 16.250 m NZVD2016", not read as the horizontal
    //datum's)
    t+="  "+short_label(*md,pl,d,mjd,zone);
    const heights::Height hs=heights::sea_level(p);
    if(hs.ok())t+="  height "+hs.text(mp);
    if(rtk)
    {
        //(then RTK's mode and base)
        const RtkInfo &r=s.rtk;
        t+="  "+r.mode.toUpper();
        if(!r.hold_word().isEmpty())t+=" "+r.hold_word().toUpper();
        if((r.hold_word()=="held")&&r.known_unchecked)t+=" UNCHECKED";
        if(std::isfinite(r.carried_s()))t+=" CARRIED";
        if(r.says_limit&&r.too_far)t+=" (TOO FAR TO FIX)";
        if(r.mode=="fixed")t+=" ratio "+r.ratio_text();
        if(!r.base_name.isEmpty()&&std::isfinite(r.baseline))t+=QString(", base %1 %2 km").arg(r.base_name).arg(r.baseline/1000,0,'f',1);
    }
    else
    {
        //(then the filter's sigmas)
        if(std::isfinite(s.fix.sigma[0]))
            t+=QString("  ±%1 m  ±%2 m").arg(std::hypot(s.fix.sigma[0],s.fix.sigma[1]),0,'f',1).arg(s.fix.sigma[2],0,'f',1);
    }
    if(tip)
    {
        //(as measured, how it was put where it's shown, its height, its sigmas)
        const QString own=rtk?QString("RTK's, in %1 datum (%2)").arg(p.base.isEmpty()?QString("its base's"):"its base "+p.base+"'s",
                                                                   p.datum.isEmpty()?QString("not known"):p.datum)
                             :QString("the receiver's own fix%1: WGS84 at %2").arg(s.fix.sbas?QString(" with SBAS S%1's corrections").arg(s.fix.sbas):QString(),
                                                                                    utc_text(mjd,true));
        QString w=QString("As measured: %1, %2").arg(p.lat,0,'f',dp).arg(p.lon,0,'f',dp);
        if(std::isfinite(p.h))w+=QString(", %1 m above the ellipsoid").arg(p.h,0,'f',mp);
        w+=" ("+own+")\n";
        w+=md->how(pl,mjd,d)+"\n";
        if(hs.ok())w+="Above sea level: "+hs.note+"\n"+heights::about()+" That holds whatever the default datum: it sets "
                      "the latitude and longitude only.\n";
        if(std::isfinite(p.sigma_h))
            w+=QString("1-sigma: ±%1 m horizontally, ±%2 m up\n").arg(p.sigma_h,0,'f',mp).arg(std::isfinite(p.sigma_v)?QString::number(p.sigma_v,'f',mp):QString("-"));
        w+="Shown in the default datum (Settings, Map), as the Map, Points, Navigate and RTK tabs show positions";
        if(md->automatic())w+=QString("\nAutomatic chose %1: %2").arg(md->display_name(),md->automatic_why());
        *tip=w;
    }
    return t;
}

void StatusPanel::update_position(const Snapshot &s)
{
    QString tip;
    look::set_text(position,position_text(s,&tip));
    //(RTK's position without the base antenna's calibration: said)
    if(!antex_warning.isEmpty()&&Position::is_rtk(s.position().mode))tip+="\nWARNING: "+antex_warning;
    if(position->toolTip()!=tip)position->setToolTip(tip);
    //(the receiver's time: UTC, local time in brackets after it if
    //Settings, Map says; both in the tooltip, local in brackets)
    const QDateTime t=TimeShown::from_utc_iso(s.utc);
    utc->setText(t.isValid()?TimeShown::time(t):QString("-"));
    const QString tt=t.isValid()?QString("the receiver's time: %1. UTC is shown; local time in brackets after it too "
                                         "with Settings, Map: Also show local time")
                                 .arg(TimeShown::both(t,"d MMM yyyy HH:mm:ss"))
                                :QString("the receiver's time (not known yet)");
    if(utc->toolTip()!=tt)utc->setToolTip(tt);
    arrange();
}
