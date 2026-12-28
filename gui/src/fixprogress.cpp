#include "fixprogress.h"
#include "cards.h"
#include "look.h"

#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLocale>
#include <QToolButton>
#include <QVBoxLayout>

#include <cmath>

//------------------------------------------------------------ the words

QString FixStages::clock(double s)
{
    if(!std::isfinite(s))return QString();
    s=std::max(0.0,s);
    if(s<60)return QString("%1 s").arg(s,0,'f',0);
    const long long t=std::llround(s);
    //(minutes and seconds in words, "1 min 33 s": until 9 Dec 2026 "1:33",
    //which reads as a clock time, and every clock time shown is UTC's, said)
    if(t<3600)return QString("%1 min %2 s").arg(t/60).arg(t%60,2,10,QChar('0'));
    return QString("%1 h %2 min").arg(t/3600).arg((t%3600)/60,2,10,QChar('0'));
}

QString FixStages::odds(double p)
{
    if(!std::isfinite(p))return QString("-");
    if(p>=0.5)return "1 in 2 or worse";
    if(p<1e-6)return "under 1 in a million";
    //(two figures: 1 in 320, 1 in 1,400)
    double n=1.0/p;
    const double mag=std::pow(10.0,std::floor(std::log10(n))-1);
    n=std::round(n/mag)*mag;
    return "1 in "+QLocale(QLocale::English).toString((qlonglong)std::llround(n));
}

static QString cand_words(const RtkInfo &r)
{
    if(!r.says_cand||(r.cand_na<=0))return QString();
    const QString set=QString("its best set, %1 of %2 phases,").arg(r.cand_na).arg(r.cand_of);
    if(r.cand_why=="share")return set+" is under half of them";
    if(r.cand_why=="coherence")return set+" doesn't sit on whole cycles there";
    if(r.cand_why=="residuals")return set+" has a phase that's out";
    if(r.cand_why=="confirm")return set+" passed: confirming it";
    return QString();
}

QString FixStages::test_words(const RtkInfo &r,bool module,bool short_form)
{
    //(an LC29H's own test, the candidates' weights: the chance its best is
    //wrong, against the most it fixes at)
    if(r.says_post)
    {
        //(held: the ratio test keeps them)
        if(r.holding&&std::isfinite(r.need))
            return QString("ratio %1 (it fixes from %2 while it holds)").arg(r.ratio_text()).arg(r.need,0,'f',0);
        //(too few phases for a set its test takes: the chance said, as what
        //it is, not against the test's limit)
        if((r.post_n>0)&&(r.dd<r.post_n))
            return short_form?QString("needs %1 phases (%2)").arg(r.post_n).arg(r.dd)
                             :QString("its test needs %1 phases in a set, %2 now%3").arg(r.post_n).arg(r.dd)
                              .arg(std::isfinite(r.post_fail)?QString(" (the chance its best whole cycles are wrong: %1)").arg(odds(r.post_fail)):QString());
        if(std::isfinite(r.post_fail))
            return short_form?QString("%1 wrong (needs %2 or better)").arg(odds(r.post_fail),odds(r.post_need))
                             :QString("the chance its best whole cycles are wrong: %1 (a fix needs %2 or better, its phases coherent there, "
                                      "two seconds the same)").arg(odds(r.post_fail),odds(r.post_need));
        return short_form?QString("not tried this second")
                         :QString("its test wasn't tried this second: too few phases in a set yet, or the float still far from whole cycles");
    }
    //(the SDR's: the ratio test, and what it needs)
    if(std::isfinite(r.need))
    {
        QString t=QString("ratio %1 (it fixes from %2)").arg(r.ratio_text()).arg(r.need,0,'f',0);
        const QString c=cand_words(r);
        if(!short_form&&!c.isEmpty())t+="; "+c;
        return t;
    }
    //(a module's receiver from before it said its test)
    if(module)return short_form?QString("by its phases' coherence")
                               :QString("it fixes by its phases' coherence and the candidates' weights, not by the ratio alone (ratio %1)").arg(r.ratio_text());
    return QString("ratio %1").arg(r.ratio_text());
}

//------------------------------------------------------------ FixStages

FixStages::FixStages()
{
    reset();
}

void FixStages::reset()
{
    have=false;
    position_now=false;
    had_position=false;
    far_now=false;
    t_now=0;
    float_since=qQNaN();
    position_lost=qQNaN();
    for(int i=0;i<N;i++)
    {
        first[i]=qQNaN();
        seen_before[i]=false;
    }
    static const char *keys[N]={"search","sats","eph","position","float","fixed"};
    static const char *titles[N]={"Searching the sky","Satellites found","Ephemerides","First position","RTK float","RTK fixed"};
    list.clear();
    for(int i=0;i<N;i++)
    {
        FixStage s;
        s.key=keys[i];
        s.title=titles[i];
        list.push_back(s);
    }
}

int FixStages::current() const
{
    if(!have)return 0;
    for(int i=0;i<N;i++)
        if((list[i].state!=FixStage::Done)&&(list[i].state!=FixStage::Off))return i;
    return -1;
}

QString FixStages::headline() const
{
    if(!have)return "Getting a fix";
    const int c=current();
    if(c<0)
    {
        if(list[Fixed].state==FixStage::Done)
            return std::isfinite(list[Fixed].at)?QString("RTK fixed %1 in").arg(clock(list[Fixed].at)):QString("RTK fixed");
        if(list[Float].state==FixStage::Done)return far_now?"RTK float: the base is too far to fix":"RTK float, by choice";
        return std::isfinite(list[Position].at)?QString("A position %1 in").arg(clock(list[Position].at)):QString("A position");
    }
    static const char *waiting[N]={"searching the sky","finding satellites","waiting for ephemerides","working out a position",
                                   "waiting for RTK's float","waiting for RTK's fix"};
    return QString("Getting a fix: ")+waiting[c];
}

void FixStages::update(const Snapshot &s)
{
    //(the receiver started again: so do the steps)
    if(have&&(s.t<t_now-1))reset();
    const bool first_look=!have;
    have=true;
    t_now=s.t;
    const RtkInfo &r=s.rtk;
    //what the satellites say: tracked (with a channel locked), by system;
    //pulling in; with an ephemeris; ready (their time too). SBAS's aren't
    //ranged from
    int tracked=0,pulling=0,with_eph=0,from_state=0,ready=0;
    int by[4]={0,0,0,0};
    for(const SatInfo &x:s.sats)
    {
        if(x.sys==QChar('S'))continue;
        if(x.state==1)pulling++;
        if(x.state<2)continue;
        tracked++;
        const int k=(x.sys==QChar('G'))?0:((x.sys==QChar('E'))?1:((x.sys==QChar('C'))?2:3));
        by[k]++;
        if(!x.eph.isEmpty())
        {
            with_eph++;
            if(x.eph=="state")from_state++;
            if(x.state==3)ready++;
        }
    }
    position_now=s.fix.ok;
    if(position_now)had_position=true;
    if(position_now)position_lost=qQNaN();
    else if(had_position&&!std::isfinite(position_lost))position_lost=s.t;
    const bool rtk_now=r.have&&r.recent();
    const bool floating=rtk_now&&((r.mode=="float")||(r.mode=="fixed"));
    const bool fixed=rtk_now&&(r.mode=="fixed");
    if(rtk_now&&(r.mode=="float"))
    {
        if(!std::isfinite(float_since))float_since=s.t;
    }
    else float_since=qQNaN();
    const bool float_only=r.says_float_only&&r.float_only;
    //(float only for the base's distance: the distance guard's, until it's
    //back within the limit)
    far_now=rtk_now&&r.says_limit&&r.too_far&&!float_only;
    //(each step done now, and when it first was)
    const bool done[N]={tracked>0||position_now,tracked>=4||position_now,with_eph>=4||position_now,position_now,floating,fixed};
    for(int i=0;i<N;i++)
    {
        if(done[i]&&first_look)seen_before[i]=true;
        if(done[i]&&!std::isfinite(first[i])&&!seen_before[i])first[i]=s.t;
    }
    for(int i=0;i<N;i++)
    {
        list[i].state=done[i]?FixStage::Done:FixStage::Waiting;
        list[i].at=first[i];
        list[i].detail.clear();
        list[i].page=-1;
    }
    //(the first position's and RTK's first fix's times are the receiver's own)
    if(std::isfinite(s.fix.first_fix))list[Position].at=s.fix.first_fix;
    if(r.have&&std::isfinite(r.first_fix))list[Fixed].at=r.first_fix;

    //searching the sky
    {
        FixStage &x=list[Search];
        if(done[Search])x.detail=std::isfinite(x.at)?QString("the first satellite %1 in").arg(clock(x.at)):QString("satellites found");
        else
        {
            QString input;
            if(s.lost>=0)
            {
                const qint64 lost=s.lost+qMax<qint64>(0,s.behind);
                input=QString("%1 MS/s, %2").arg(s.fs/1e6,0,'f',1).arg(lost>0?QString("%1 samples lost").arg(lost):QString("no samples lost"));
            }
            x.state=FixStage::Active;
            x.detail=QString("nothing found yet, %1").arg(clock(s.t))+(input.isEmpty()?QString():" ("+input+")");
            //(a few minutes and nothing: the antenna? Said as a question: a
            //slow computer's first search can take a minute and a half)
            if(s.t>=180)
            {
                x.state=FixStage::Problem;
                x.detail=QString("nothing found in %1: is the antenna connected, and powered if it needs it (bias-T)?").arg(clock(s.t));
                x.page=0;
            }
        }
    }
    //the satellites
    {
        FixStage &x=list[Sats];
        QStringList parts;
        static const char *names[4]={"GPS","Galileo","BeiDou","QZSS"};
        for(int k=0;k<4;k++)if(by[k])parts<<QString("%1 %2").arg(names[k]).arg(by[k]);
        QString t=parts.join(QString::fromUtf8(" · "));
        if(pulling)t+=(t.isEmpty()?QString():QString(", "))+QString("%1 more pulling in").arg(pulling);
        if(done[Sats])x.detail=QString("%1 tracked: ").arg(tracked)+t;
        else if(tracked||pulling)
        {
            x.state=FixStage::Active;
            x.detail=t+QString(": a position needs 4");
        }
    }
    //their ephemerides
    {
        FixStage &x=list[Eph];
        if(done[Eph])
        {
            x.detail=tracked?QString("for %1 of the %2 tracked").arg(with_eph).arg(tracked):QString("decoded");
            if(from_state)x.detail+=QString(" (%1 kept from the last run)").arg(from_state);
        }
        else if(tracked)
        {
            x.state=FixStage::Active;
            x.detail=QString("%1 of the 4 needed: each satellite sends its own, GPS's and Galileo's every 30 s, BeiDou's every 18 s").arg(with_eph);
        }
    }
    //the first position
    {
        FixStage &x=list[Position];
        if(done[Position])
        {
            QStringList p;
            if(std::isfinite(x.at))p<<QString("the first %1 in").arg(clock(x.at));
            p<<QString("%1 satellites in it").arg(s.fix.used());
            if(std::isfinite(s.fix.hdop))p<<QString("HDOP %1").arg(s.fix.hdop,0,'f',1);
            if(s.fix.sbas)p<<"SBAS's corrections";
            x.detail=p.join(", ");
        }
        else if(had_position)
        {
            x.state=FixStage::Active;
            x.detail=QString("lost: none for %1").arg(clock(s.t-position_lost));
        }
        else if(with_eph>=4)
        {
            x.state=FixStage::Active;
            x.detail=QString("working it out: %1 satellites with their ephemeris and time").arg(ready);
        }
    }
    //RTK: off, or the corrections and its float
    if(!r.have)
    {
        list[Float].state=FixStage::Off;
        list[Float].title="RTK";
        list[Float].detail="off: no corrections (Settings, Corrections: a base station's, for positions to about 10 to 20 mm)";
        list[Float].page=4;
        list[Fixed].state=FixStage::Off;
        list[Fixed].detail.clear();
        return;
    }
    list[Float].title="RTK float";
    {
        FixStage &x=list[Float];
        const QString caster=r.caster_state.isEmpty()?QString(r.connected?"connected":"not connected"):r.caster_state;
        QString base=r.base_name;
        if(!base.isEmpty()&&std::isfinite(r.baseline))base+=QString(", %1 km").arg(r.baseline/1000,0,'f',1);
        if(done[Float])
        {
            x.detail=QString("%1 satellites, %2 double differences").arg(r.sats).arg(r.dd);
            if(!base.isEmpty())x.detail+=" against "+base;
        }
        else if(r.caster_state.startsWith("refused"))
        {
            x.state=FixStage::Problem;
            x.detail=QString("the caster refused (%1): the login or the mount point? Test the login on the Corrections page").arg(caster);
            x.page=4;
        }
        else
        {
            x.state=FixStage::Active;
            const bool flowing=(r.connected||(r.caster_state=="recorded"))&&(r.bytes>0);
            if(!flowing&&(r.caster_state!="recorded"))x.detail="the caster: "+caster;
            else if(!flowing)x.detail="the corrections: none yet";
            else if(!s.fix.ok)x.detail=QString("the corrections coming (%1 kB%2): waiting for the first position").arg(r.bytes/1000.0,0,'f',0)
                                     .arg(base.isEmpty()?QString():", "+base);
            else if(rtk_now&&(r.mode=="dgnss"))x.detail="code only so far: the carrier phases next";
            else if(std::isfinite(r.age)&&(r.age>=10)&&(r.epochs>0))x.detail=QString("nothing solved for %1: are the corrections still coming?").arg(clock(r.age));
            else x.detail=QString("working it out (%1 kB of corrections%2)").arg(r.bytes/1000.0,0,'f',0).arg(base.isEmpty()?QString():", "+base);
        }
    }
    //RTK's fix
    {
        FixStage &x=list[Fixed];
        if(float_only)
        {
            x.state=FixStage::Off;
            x.detail="not tried: the float solution only, by choice (Settings, Corrections)";
            x.page=4;
        }
        //(the base too far to fix against: float only until it's nearer; not
        //a fault, but nothing to wait for here)
        else if(far_now)
        {
            x.state=FixStage::Off;
            x.detail="not tried: "+r.far_words()+". A fix that far could be metres out: a nearer base fixes (Settings, Corrections)";
            //(and an LC29H's test's own need, when it isn't met: a base that
            //lacks a band it tracks makes it more phases. Both said)
            if(r.says_post&&(r.post_n>0)&&(r.dd<r.post_n))
                x.detail+=QString(". Its test would also need %1 phases in a set, %2 now").arg(r.post_n).arg(r.dd);
            x.page=4;
        }
        else if(done[Fixed])
        {
            QStringList p;
            if(std::isfinite(x.at))p<<QString("the first %1 in").arg(clock(x.at));
            if(r.says_still)p<<(r.holding?QString("held"):QString("not held yet"));
            p<<QString("%1 of %2 double differences").arg(r.fixed_dd).arg(r.dd);
            x.detail=p.join(", ");
        }
        else if(rtk_now&&(r.mode=="float"))
        {
            x.state=FixStage::Active;
            x.detail=QString("float for %1: ").arg(clock(s.t-float_since))+test_words(r,s.ext.have);
            const QString advice=r.kinematic_advice();
            if(!advice.isEmpty())x.detail+="; "+advice;
        }
    }
}

//------------------------------------------------------------ the panel

FixProgressPanel::FixProgressPanel(QWidget *parent):QFrame(parent)
{
    cards::style(this);
    QVBoxLayout *l=new QVBoxLayout(this);
    l->setContentsMargins(14,10,14,12);
    l->setSpacing(6);
    QHBoxLayout *top=new QHBoxLayout();
    title=new QLabel(this);
    QFont tf=title->font();
    tf.setPointSizeF(tf.pointSizeF()*1.2);
    tf.setBold(true);
    title->setFont(tf);
    top->addWidget(title,1);
    clock=new QLabel(this);
    clock->setToolTip("seconds of signal since the receiver started");
    top->addWidget(clock);
    QToolButton *close=new QToolButton(this);
    close->setText(QString::fromUtf8("×"));
    close->setAutoRaise(true);
    close->setToolTip("put this away until the receiver starts again (a click on the status bar brings it back)");
    connect(close,&QToolButton::clicked,this,&FixProgressPanel::close_requested);
    top->addWidget(close);
    l->addLayout(top);
    grid=new QGridLayout();
    grid->setHorizontalSpacing(8);
    grid->setVerticalSpacing(5);
    for(int i=0;i<FixStages::N;i++)
    {
        Row r;
        r.icon=new QLabel(this);
        r.icon->setFixedSize(16,16);
        r.name=new QLabel(this);
        QFont nf=r.name->font();
        nf.setBold(true);
        r.name->setFont(nf);
        r.detail=new QLabel(this);
        r.detail->setWordWrap(true);
        r.detail->setTextFormat(Qt::RichText);
        r.detail->setTextInteractionFlags(Qt::LinksAccessibleByMouse);
        r.detail->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
        r.detail->setMinimumWidth(0);
        connect(r.detail,&QLabel::linkActivated,this,[this](const QString &link)
        {
            if(link.startsWith("settings:"))emit settings_requested(link.mid(9).toInt());
        });
        r.at=new QLabel(this);
        r.at->setAlignment(Qt::AlignRight|Qt::AlignTop);
        cards::make_note(r.at);
        grid->addWidget(r.icon,i,0,Qt::AlignTop);
        grid->addWidget(r.name,i,1,Qt::AlignTop);
        grid->addWidget(r.detail,i,2);
        grid->addWidget(r.at,i,3,Qt::AlignTop);
        rows.push_back(r);
    }
    grid->setColumnStretch(2,1);
    l->addLayout(grid);
    QLabel *foot=new QLabel("From the receiver's own reports; the Log tab has its words.",this);
    foot->setWordWrap(true);
    cards::make_note(foot);
    l->addWidget(foot);
    show_stages(FixStages());
}

void FixProgressPanel::show_stages(const FixStages &st)
{
    look::set_text(title,st.headline().toHtmlEscaped());
    clock->setText(st.started()?FixStages::clock(st.elapsed()):QString());
    const QVector<FixStage> &v=st.stages();
    for(int i=0;i<rows.size()&&i<v.size();i++)
    {
        const FixStage &x=v[i];
        Row &r=rows[i];
        //(RTK's fix, when RTK's off altogether: one line says it)
        const bool hide=(x.key=="fixed")&&(x.state==FixStage::Off)&&x.detail.isEmpty();
        for(QLabel *w:{r.icon,r.name,r.detail,r.at})w->setVisible(!hide);
        if(hide)continue;
        const int icon=(x.state==FixStage::Done)?2:((x.state==FixStage::Active)?1:((x.state==FixStage::Problem)?3:((x.state==FixStage::Off)?4:0)));
        r.icon->setPixmap(cards::state_icon(icon,16));
        r.name->setText(x.title);
        r.name->setForegroundRole((x.state==FixStage::Waiting)||(x.state==FixStage::Off)?QPalette::PlaceholderText:QPalette::WindowText);
        QString d=x.detail.toHtmlEscaped();
        if(x.state==FixStage::Problem)d=QString("<span style='color:#c25700'>%1</span>").arg(d);
        if(x.page>=0)d+=QString(" <a href='settings:%1'>Settings</a>").arg(x.page);
        if(d.isEmpty()&&(x.state==FixStage::Waiting))d=QString("<span style='color:gray'>waiting</span>");
        look::set_text(r.detail,d);
        r.at->setText((x.state==FixStage::Done)&&std::isfinite(x.at)?FixStages::clock(x.at):QString());
    }
}
