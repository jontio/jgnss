#include "cards.h"
#include "look.h"
#include "starthelp.h"

#include <QDateTime>
#include <QEvent>
#include <QFileInfo>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QSettings>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

namespace cards {

void style(QFrame *f)
{
    //(the window's colour, a border, round corners: over the sky's dark
    //blue, in a light or a dark theme)
    f->setObjectName("card");
    f->setAutoFillBackground(true);
    //(a click on it isn't a click on the sky under it)
    f->setAttribute(Qt::WA_NoMousePropagation);
    f->setFrameShape(QFrame::StyledPanel);
    f->setStyleSheet("QFrame#card{background:palette(window);border:1px solid palette(mid);border-radius:8px;}");
}

QPixmap state_icon(int state,int size)
{
    QPixmap pm(size,size);
    pm.fill(Qt::transparent);
    QPainter p(&pm);
    p.setRenderHint(QPainter::Antialiasing);
    const double s=size/16.0;
    p.scale(s,s);
    switch(state)
    {
    case 2://(done: a green tick)
        p.setPen(QPen(QColor(46,125,50),2.2,Qt::SolidLine,Qt::RoundCap,Qt::RoundJoin));
        p.drawLine(QPointF(3.5,8.5),QPointF(6.8,12.2));
        p.drawLine(QPointF(6.8,12.2),QPointF(13,3.8));
        break;
    case 1://(under way: a blue ring, half filled)
    {
        p.setPen(QPen(QColor(30,136,229),1.6));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(QRectF(2.5,2.5,11,11));
        QPainterPath half;
        half.moveTo(8,8);
        half.arcTo(QRectF(2.5,2.5,11,11),90,-180);
        half.closeSubpath();
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(30,136,229));
        p.drawPath(half);
        break;
    }
    case 3://(a problem: an orange triangle with a !)
    {
        QPainterPath t;
        t.moveTo(8,1.5);
        t.lineTo(15,14.5);
        t.lineTo(1,14.5);
        t.closeSubpath();
        p.setPen(QPen(QColor(191,90,0),1));
        p.setBrush(QColor(245,124,0));
        p.drawPath(t);
        p.setPen(QPen(Qt::white,1.8,Qt::SolidLine,Qt::RoundCap));
        p.drawLine(QPointF(8,5.5),QPointF(8,10));
        p.drawPoint(QPointF(8,12.6));
        break;
    }
    case 4://(off: a grey dash)
        p.setPen(QPen(QColor(158,158,158),2,Qt::SolidLine,Qt::RoundCap));
        p.drawLine(QPointF(4,8),QPointF(12,8));
        break;
    default://(waiting: a grey dot)
        p.setPen(QPen(QColor(158,158,158),1.2));
        p.setBrush(QColor(224,224,224));
        p.drawEllipse(QRectF(5,5,6,6));
        break;
    }
    return pm;
}

void make_note(QLabel *l)
{
    QFont f=l->font();
    f.setPointSizeF(f.pointSizeF()*0.92);
    l->setFont(f);
    l->setForegroundRole(QPalette::PlaceholderText);
}

void show_start_failure(QWidget *parent,const QStringList &printed,const QString &input,
                        std::function<void(int)> open_page,std::function<void()> show_log)
{
    const starthelp::Advice a=starthelp::advise(printed,input);
    QMessageBox *box=new QMessageBox(QMessageBox::Warning,"The receiver stopped","The receiver stopped before it got going.",
                                     QMessageBox::NoButton,parent);
    box->setAttribute(Qt::WA_DeleteOnClose);
    QString info=a.why.isEmpty()?QString():a.why+"\n\n";
    info+="It printed:\n"+printed.join('\n');
    box->setInformativeText(info);
    QPushButton *fix=(a.page>=0)?box->addButton("Open "+starthelp::page_label(a.page),QMessageBox::AcceptRole):nullptr;
    QPushButton *log=box->addButton("Show the Log",QMessageBox::ActionRole);
    box->addButton(QMessageBox::Close);
    if(fix)box->setDefaultButton(fix);
    const int page=a.page;
    QObject::connect(box,&QMessageBox::buttonClicked,box,[fix,log,page,open_page,show_log](QAbstractButton *b)
    {
        //(the Settings window after this box has gone)
        if(fix&&(b==fix)&&open_page)QTimer::singleShot(0,[open_page,page]{open_page(page);});
        else if((b==log)&&show_log)show_log();
    });
    box->open();
}

}

//------------------------------------------------------------ OverlayPlacer

OverlayPlacer::OverlayPlacer(QWidget *c,QWidget *h,int w):QObject(c),card(c),host(h),max_w(w)
{
    host->installEventFilter(this);
    card->installEventFilter(this);
}

void OverlayPlacer::set_where(Where w)
{
    if(w==where)return;
    where=w;
    place();
}

void OverlayPlacer::place()
{
    if(!card||!host)return;
    const int m=12;
    const int w=qMax(200,qMin(max_w,host->width()-2*m));
    const int h=qMin(card->heightForWidth(w)>0?card->heightForWidth(w):card->sizeHint().height(),qMax(80,host->height()-2*m));
    if(where==Middle)card->setGeometry((host->width()-w)/2,qMax(m,(host->height()-h)/2),w,h);
    else card->setGeometry(m,m,w,h);
    card->raise();
}

void OverlayPlacer::set_host(QWidget *h)
{
    if(!h||(h==host))return;
    if(host)host->removeEventFilter(this);
    host=h;
    host->installEventFilter(this);
    //(setParent hides it: its owner shows it again as it should be)
    if(card)card->setParent(host);
    place();
}

bool OverlayPlacer::eventFilter(QObject *o,QEvent *e)
{
    //(the host resized or shown, or the card's contents changed its size)
    if(((o==host)&&((e->type()==QEvent::Resize)||(e->type()==QEvent::Show)))||
       ((o==card)&&((e->type()==QEvent::LayoutRequest)||(e->type()==QEvent::Show))))
        place();
    return QObject::eventFilter(o,e);
}

//------------------------------------------------------------ getstarted

namespace getstarted {

bool is_linz(const QString &host)
{
    const QString h=host.trimmed();
    return h.isEmpty()||h.contains("linz.govt.nz",Qt::CaseInsensitive);
}

QString input_text(const ReceiverSettings &s,bool *warn)
{
    bool w=false;
    QString t;
    auto power=[&](bool on)
    {
        if(on)return QString(" · antenna power (bias-T) on");
        w=true;
        return QString(" · antenna power (bias-T) off: an active antenna needs it on");
    };
    if(s.input=="sdrplay")
    {
        t="An SDRplay RSP";
        if(!s.serial.trimmed().isEmpty())t+=" (serial "+s.serial.trimmed()+")";
        t+=power(s.bias_t);
    }
    else if(s.input=="rtlsdr")
    {
        t="An RTL-SDR dongle";
        if(!s.rtl_serial.trimmed().isEmpty())t+=" (serial "+s.rtl_serial.trimmed()+")";
        t+=power(s.rtl_bias_t);
    }
    else if(s.input=="lc29h")
    {
        if(s.lc29h_port.trimmed().isEmpty())
        {
            t="A Quectel LC29H module: choose its serial port";
            w=true;
        }
        else t=QString("A Quectel LC29H module on %1 (%2 baud)").arg(s.lc29h_port.trimmed()).arg(s.lc29h_baud);
    }
    else if(s.input=="file")
    {
        if(s.file.trimmed().isEmpty())
        {
            t="A recording: choose the file";
            w=true;
        }
        else t="A recording: "+QFileInfo(s.file).fileName();
    }
    else if(s.input=="raw")
    {
        t=s.raw.trimmed().isEmpty()?QString("A raw IQ file: choose it"):"A raw IQ file: "+QFileInfo(s.raw).fileName();
        w=s.raw.trimmed().isEmpty();
    }
    else if(s.input=="tcp")
    {
        t=s.tcp.trimmed().isEmpty()?QString("A TCP server sending raw IQ: give its host:port"):"A TCP server sending raw IQ: "+s.tcp.trimmed();
        w=!s.tcp.contains(':');
    }
    else if(s.input=="sim")t=QString("The simulator: satellites over Auckland for %1 s (to try things out)").arg(s.sim_seconds,0,'f',0);
    else t=s.input;
    if(warn)*warn=w;
    return t;
}

QString corrections_text(const ReceiverSettings &s,bool *warn)
{
    bool w=false;
    QString t;
    if(!s.rtk)t="Off: with a base station's corrections, RTK is good to about 10 to 20 mm";
    else if(s.rtk_source=="radio")
    {
        t=s.radio_in_port.trimmed().isEmpty()?QString("From our base's radio (compact): choose its serial port"):
                                               "From our base's radio (compact) on "+s.radio_in_port.trimmed().section(' ',0,0);
        w=s.radio_in_port.trimmed().isEmpty();
    }
    else if(s.rtk_source=="file")
    {
        t=s.rtk_file.trimmed().isEmpty()?QString("From a recorded RTCM file: choose it"):"From a recorded RTCM file: "+QFileInfo(s.rtk_file).fileName();
        w=s.rtk_file.trimmed().isEmpty();
    }
    else
    {
        const bool linz=is_linz(s.rtk_host);
        t=linz?QString("LINZ PositioNZ-RT"):QString("%1:%2").arg(s.rtk_host.trimmed()).arg(s.rtk_port);
        if(s.rtk_mount.trimmed().isEmpty())
        {
            t+=" · choose the base station (its mount point)";
            w=true;
        }
        else t+=" · "+s.rtk_mount.trimmed();
        //(the user's name, never the password)
        if(s.rtk_user.trimmed().isEmpty())
        {
            if(linz)
            {
                t+=" · no login yet: LINZ's caster needs one";
                w=true;
            }
        }
        else t+=" · as "+s.rtk_user.trimmed()+(s.rtk_password.isEmpty()?QString(" (no password)"):QString());
    }
    if(warn)*warn=w;
    return t;
}

}

//------------------------------------------------------------ GetStartedCard

GetStartedCard::GetStartedCard(QWidget *parent):QFrame(parent)
{
    cards::style(this);
    QVBoxLayout *l=new QVBoxLayout(this);
    l->setContentsMargins(16,12,16,14);
    l->setSpacing(8);
    QHBoxLayout *top=new QHBoxLayout();
    QLabel *icon=new QLabel(this);
    icon->setPixmap(look::icon("network-wireless").pixmap(32,32));
    top->addWidget(icon);
    QLabel *title=new QLabel("<b>Get started</b>",this);
    QFont tf=title->font();
    tf.setPointSizeF(tf.pointSizeF()*1.35);
    title->setFont(tf);
    top->addWidget(title,1);
    QToolButton *hide=new QToolButton(this);
    hide->setText("Hide");
    hide->setAutoRaise(true);
    hide->setToolTip("put this card away: Help, Get started brings it back (it never shows by itself)");
    connect(hide,&QToolButton::clicked,this,&GetStartedCard::hide_requested);
    top->addWidget(hide,0,Qt::AlignTop);
    l->addLayout(top);
    QLabel *lead=new QLabel("No receiver is running. Choose what it listens to, the corrections if you have a login for them, then Start.",this);
    lead->setWordWrap(true);
    l->addWidget(lead);

    QGridLayout *g=new QGridLayout();
    g->setHorizontalSpacing(10);
    g->setVerticalSpacing(4);
    auto number=[&](int n,int row)
    {
        QLabel *x=new QLabel(QString("<b>%1</b>").arg(n),this);
        QFont f=x->font();
        f.setPointSizeF(f.pointSizeF()*1.5);
        x->setFont(f);
        x->setForegroundRole(QPalette::Link);
        g->addWidget(x,row,0,2,1,Qt::AlignTop|Qt::AlignHCenter);
    };
    //1 the input
    number(1,0);
    g->addWidget(new QLabel("<b>The input</b>",this),0,1);
    input=new QLabel(this);
    input->setWordWrap(true);
    input->setTextFormat(Qt::RichText);
    QPushButton *change=new QPushButton(look::icon("configure"),"Change...",this);
    change->setToolTip("Settings, Input: the SDR, the LC29H module, a recording or the simulator");
    connect(change,&QPushButton::clicked,this,[this]{emit settings_requested(0);});
    QHBoxLayout *ih=new QHBoxLayout();
    ih->addWidget(input,1);
    ih->addWidget(change,0,Qt::AlignTop);
    g->addLayout(ih,1,1);
    //2 the corrections
    number(2,2);
    g->addWidget(new QLabel("<b>Corrections</b> <span style='font-weight:normal'>(optional, for RTK)</span>",this),2,1);
    corrections=new QLabel(this);
    corrections->setWordWrap(true);
    corrections->setTextFormat(Qt::RichText);
    QPushButton *setup=new QPushButton(look::icon("configure"),"Set up...",this);
    setup->setToolTip("Settings, Corrections: LINZ's PositioNZ-RT (its login), the base station, and Test the login");
    connect(setup,&QPushButton::clicked,this,[this]{emit settings_requested(4);});
    QHBoxLayout *chh=new QHBoxLayout();
    chh->addWidget(corrections,1);
    chh->addWidget(setup,0,Qt::AlignTop);
    g->addLayout(chh,3,1);
    //3 start
    number(3,4);
    QHBoxLayout *sh=new QHBoxLayout();
    start=new QPushButton(look::icon("media-playback-start"),"Start the receiver",this);
    start->setDefault(true);
    QFont sf=start->font();
    sf.setBold(true);
    start->setFont(sf);
    start->setToolTip("start gnss_receiver here with these settings");
    connect(start,&QPushButton::clicked,this,&GetStartedCard::start_requested);
    QPushButton *conn=new QPushButton(look::icon("network-connect"),"Connect to one running...",this);
    conn->setToolTip("show a receiver that's already running, here or on another computer (its host and --gui-port)");
    connect(conn,&QPushButton::clicked,this,&GetStartedCard::connect_requested);
    sh->addWidget(start);
    sh->addWidget(conn);
    sh->addStretch(1);
    g->addLayout(sh,4,1,2,1);
    g->setColumnStretch(1,1);
    l->addLayout(g);
    //(what stops a start now, with its page)
    problem=new QLabel(this);
    problem->setWordWrap(true);
    problem->setTextFormat(Qt::RichText);
    problem->setTextInteractionFlags(Qt::LinksAccessibleByMouse);
    connect(problem,&QLabel::linkActivated,this,[this](const QString &link)
    {
        if(link.startsWith("settings:"))emit settings_requested(link.mid(9).toInt());
    });
    l->addWidget(problem);
    QLabel *foot=new QLabel("It shows how the receiver gets its first fix here once it starts. "
                            "Help, Get started brings this card back.",this);
    foot->setWordWrap(true);
    cards::make_note(foot);
    l->addWidget(foot);
    refresh();
}

void GetStartedCard::refresh()
{
    ReceiverSettings s;
    s.load();
    const QString warn_colour=look::mode_colour(5).darker(120).name();
    bool wi=false,wc=false;
    const QString it=getstarted::input_text(s,&wi);
    const QString ct=getstarted::corrections_text(s,&wc);
    //(what needs looking at, in float's orange; the rest as it is)
    auto shown=[&](const QString &t,bool warn)
    {
        const int k=t.indexOf(QString::fromUtf8(" · "));
        if(!warn)return t.toHtmlEscaped();
        //(the part after the last " · " is what's wrong, unless there's
        //only one part)
        const int last=t.lastIndexOf(QString::fromUtf8(" · "));
        if((k<0)||(last<0))return QString("<span style='color:%1'>%2</span>").arg(warn_colour,t.toHtmlEscaped());
        return t.left(last).toHtmlEscaped()+QString(" · <span style='color:%1'>%2</span>").arg(warn_colour,t.mid(last+3).toHtmlEscaped());
    };
    input->setText(shown(it,wi));
    corrections->setText(shown(ct,wc));
    const QString why=s.problem();
    if(why.isEmpty())problem->clear();
    else
    {
        const int page=starthelp::page_of(why);
        problem->setText(QString("<span style='color:#c62828'>%1</span>%2").arg(why.toHtmlEscaped())
                         .arg((page>=0)?QString(" <a href='settings:%1'>%2</a>").arg(page).arg(starthelp::page_label(page).toHtmlEscaped()):QString()));
    }
    problem->setVisible(!why.isEmpty());
}

//------------------------------------------------------------ SkyCards

SkyCards::SkyCards(QWidget *host,QObject *parent):QObject(parent)
{
    start=new GetStartedCard(host);
    start->hide();
    start_place=new OverlayPlacer(start,host,640);
    connect(start,&GetStartedCard::settings_requested,this,&SkyCards::settings_requested);
    connect(start,&GetStartedCard::start_requested,this,&SkyCards::start_requested);
    connect(start,&GetStartedCard::connect_requested,this,&SkyCards::connect_requested);
    connect(start,&GetStartedCard::hide_requested,this,[this]
    {
        start_forced=false;
        emit note("Get started put away: Help, Get started brings it back");
        update();
    });
    fix=new FixProgressPanel(host);
    fix->hide();
    fix_place=new OverlayPlacer(fix,host,580);
    connect(fix,&FixProgressPanel::settings_requested,this,&SkyCards::settings_requested);
    connect(fix,&FixProgressPanel::close_requested,this,[this]
    {
        fix_closed=true;
        fix_forced=false;
        fix_shown_until=0;
        update();
    });
    //(the waits run out by the clock too)
    QTimer *t=new QTimer(this);
    connect(t,&QTimer::timeout,this,&SkyCards::update);
    t->start(1000);
}

void SkyCards::restart_fix()
{
    fix_closed=false;
    fix_done_once=false;
    fix_seen_going=false;
    fix_complete_ms=0;
}

void SkyCards::set_connected(bool c)
{
    connected=c;
    have_snapshot=false;
    //(a receiver connected: its steps from the start, Get started away)
    if(c)
    {
        steps.reset();
        restart_fix();
        start_forced=false;
    }
    update();
}

void SkyCards::set_started_here(bool r)
{
    if(r==started_here)return;
    started_here=r;
    update();
}

void SkyCards::snapshot(const Snapshot &s)
{
    //(a receiver started again: its steps from the start)
    const bool restarted=steps.started()&&(s.t<steps.elapsed()-1);
    steps.update(s);
    if(restarted)restart_fix();
    have_snapshot=true;
    fix->show_stages(steps);
    update();
}

void SkyCards::settings_changed()
{
    start->refresh();
    update();
}

void SkyCards::show_get_started()
{
    start_forced=true;
    update();
}

void SkyCards::set_start_host(QWidget *host)
{
    start_place->set_host(host);
    update();
}

QWidget *SkyCards::start_host() const
{
    return start_place->host_widget();
}

void SkyCards::show_fix()
{
    fix_forced=true;
    fix_closed=false;
    update();
}

void SkyCards::status_clicked()
{
    //(Getting a fix for a while; Get started only from the Help menu)
    if(connected&&have_snapshot)fix_shown_until=QDateTime::currentMSecsSinceEpoch()+on_click_ms;
    update();
}

void SkyCards::update()
{
    const qint64 now=QDateTime::currentMSecsSinceEpoch();
    //Get started: only when asked for (Help, Get started), never by itself,
    //not even at the first start (the user, 9 Dec: until then it came up
    //whenever no receiver ran); put away by Hide or a receiver connecting
    const bool show_start=start_forced;
    if(show_start&&start->isHidden())start->refresh();
    start->setVisible(show_start);
    if(show_start)start_place->place();
    //Getting a fix: only when asked for (View, Getting a fix, until closed;
    //a click on the status bar, for half a minute), never by itself when a
    //receiver starts (the user, 9 Dec: until then it came up at every start)
    bool show_fix=false;
    if(connected&&have_snapshot&&steps.started()&&!show_start)
    {
        if(steps.complete())
        {
            //(all done when first seen, a receiver joined that had got there:
            //nothing to show)
            if(!fix_seen_going)fix_done_once=true;
            else if(!fix_done_once&&(fix_complete_ms==0))fix_complete_ms=now;
            if((fix_complete_ms>0)&&(now-fix_complete_ms>=done_tail_ms))fix_done_once=true;
        }
        else
        {
            if(!fix_done_once)fix_seen_going=true;
            fix_complete_ms=0;
        }
        show_fix=fix_forced||(now<fix_shown_until);
    }
    //(in the middle of the sky while there's no position; then its corner)
    fix_place->set_where(steps.has_position()?OverlayPlacer::TopLeft:OverlayPlacer::Middle);
    fix->setVisible(show_fix);
    if(show_fix)fix_place->place();
}
