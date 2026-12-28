#include "rtktab.h"
#include "fixprogress.h"
#include "heights.h"
#include "look.h"
#include "mapdatum.h"
#include "plotstab.h"

#include <QFontDatabase>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QSettings>
#include <QShowEvent>
#include <QSplitter>
#include <QVBoxLayout>
#include <QtMath>

#include <cmath>

static QString m(double v,int dp)
{
    return std::isfinite(v)?QString("%1 m").arg(v,0,'f',dp):QString("-");
}

//(a value's row's name in its box: Latitude, or Northing for NZTM2000)
static void row_name(QLabel *field,const QString &name)
{
    QWidget *box=field->parentWidget();
    QFormLayout *f=box?qobject_cast<QFormLayout*>(box->layout()):nullptr;
    QLabel *l=f?qobject_cast<QLabel*>(f->labelForField(field)):nullptr;
    if(l&&(l->text()!=name))l->setText(name);
}

//(a placed position's coordinates as the rows show them: "-41.288800000°,
//174.777000000°", NZTM2000's "N 5428654.321, E 1748735.123 m", UTM's with
//its zone "60S N 5919000.123, E 300000.456 m")
static QString coordinates(const MapDatum::Placed &p,MapDatum::Display d,int dp,int hp)
{
    double e=0,n=0;
    QString zone;
    if(p.in_datum&&MapDatum::grid_xy(d,p.lat,p.lon,e,n,&zone))
        return QString("%1N %2, E %3 m").arg(zone.isEmpty()?QString():zone+" ").arg(n,0,'f',hp).arg(e,0,'f',hp);
    return QString("%1&deg;, %2&deg;").arg(p.lat,0,'f',dp).arg(p.lon,0,'f',dp);
}

//(a Float's best-ratio candidate and why it didn't fix, short for a narrow
//window; empty when the receiver doesn't say or it isn't a Float)
static QString cand_line(const RtkInfo &r)
{
    if(!r.says_cand)return QString();
    const int na=r.cand_na,of=r.cand_of;
    if(na>0)
    {
        if(r.cand_why=="share")return QString("%1 of %2 phases - under half: no fix").arg(na).arg(of);
        if(r.cand_why=="coherence")return QString("%1 of %2 phases - coherence: no fix").arg(na).arg(of);
        if(r.cand_why=="residuals")return QString("%1 of %2 phases - residuals: no fix").arg(na).arg(of);
        if(r.cand_why=="confirm")return QString("%1 of %2 phases - confirming").arg(na).arg(of);
        if(r.cand_why=="ratio")return QString("%1 of %2 phases - ratio below need").arg(na).arg(of);
        if(r.cand_why=="other")return QString("%1 of %2 phases - no fix").arg(na).arg(of);
    }
    return QString("waiting");
}

RtkTab::RtkTab(QWidget *parent):QWidget(parent)
{
    QVBoxLayout *outer_pl=new QVBoxLayout(this);
    QWidget *page=this;
    //(this receiver's own caster, if it has one: its mountpoints' clients,
    //the corrections passed on among them; a base passing them on has RTK
    //off, so it's above both)
    caster_note=new QLabel(page);
    caster_note->setObjectName("rtk_caster_note");
    caster_note->setTextInteractionFlags(Qt::TextSelectableByMouse);
    caster_note->setToolTip("The clients of this receiver's own NTRIP caster (Settings, Base station).");
    caster_note->hide();
    outer_pl->addWidget(caster_note);

    //no corrections: RTK is off, and how to turn it on (nothing else)
    off_box=new QWidget(page);
    QVBoxLayout *ol=new QVBoxLayout(off_box);
    ol->addStretch(1);
    QLabel *oi=new QLabel(off_box);
    oi->setPixmap(look::icon("network-wireless-connected-100").pixmap(48,48));
    oi->setAlignment(Qt::AlignCenter);
    ol->addWidget(oi);
    QLabel *ot=new QLabel("<b>RTK is off</b>",off_box);
    QFont of=ot->font();
    of.setPointSizeF(of.pointSizeF()*1.6);
    ot->setFont(of);
    ot->setAlignment(Qt::AlignCenter);
    ol->addWidget(ot);
    //(its own line breaks: a wrapped label in this scroll area had its
    //lines cut off)
    QLabel *ox=new QLabel("The receiver isn't getting corrections from a base station.<br>"
                          "With them (an NTRIP caster such as LINZ's PositioNZ-RT, or a recorded stream),<br>"
                          "this tab shows RTK's solution: about 10 to 20 mm instead of a metre or two.",off_box);
    ox->setAlignment(Qt::AlignCenter);
    ol->addWidget(ox,0,Qt::AlignHCenter);
    QPushButton *cb=new QPushButton(look::icon("configure"),"Set up corrections...",off_box);
    connect(cb,&QPushButton::clicked,this,&RtkTab::open_corrections);
    ol->addWidget(cb,0,Qt::AlignHCenter);
    ol->addStretch(2);
    outer_pl->addWidget(off_box,1);

    //with corrections: the mode, big, over the position and the ratio test
    //as they go, on the left; the numbers in boxes on the right (the
    //divider kept: rtk/split)
    split=new QSplitter(Qt::Horizontal,page);
    split->setObjectName("rtk_split");
    outer_pl->addWidget(split,1);
    QWidget *on_left=new QWidget(split);
    QVBoxLayout *pl=new QVBoxLayout(on_left);
    pl->setContentsMargins(0,0,0,0);
    scroll=new QScrollArea(split);
    scroll->setObjectName("rtk_side");
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    on_box=new QWidget(scroll);
    QVBoxLayout *bl=new QVBoxLayout(on_box);
    bl->setContentsMargins(0,0,4,0);
    mode=new QLabel(on_left);
    mode->setTextFormat(Qt::RichText);
    QFont mf=mode->font();
    mf.setPointSizeF(mf.pointSizeF()*2.2);
    mf.setBold(true);
    mode->setFont(mf);
    pl->addWidget(mode);
    mode_note=new QLabel(on_left);
    mode_note->setTextFormat(Qt::RichText);
    QFont nf=mode_note->font();
    nf.setPointSizeF(nf.pointSizeF()*1.25);
    mode_note->setFont(nf);
    mode_note->setTextInteractionFlags(Qt::TextSelectableByMouse|Qt::LinksAccessibleByMouse);
    //(a caster that refuses: its link to the Corrections page)
    connect(mode_note,&QLabel::linkActivated,this,&RtkTab::open_corrections);
    pl->addWidget(mode_note);
    //(the base antenna's calibration not applied: heights about 6 cm low
    //(antexfetch.h); its own line breaks, as a wrapped label here was cut)
    antex_note=new QLabel(on_left);
    antex_note->setObjectName("rtk_antex_warning");
    antex_note->setTextFormat(Qt::RichText);
    antex_note->setTextInteractionFlags(Qt::TextSelectableByMouse);
    antex_note->setStyleSheet("color:#c62828");
    antex_note->hide();
    pl->addWidget(antex_note);
    plot_pos=new TimePlot("Position","m",2,on_left);
    plot_ratio=new TimePlot("Ratio test (fixed from 3; held drawn at 100)","",1,on_left);
    pl->addWidget(plot_pos,3);
    pl->addWidget(plot_ratio,2);

    //the numbers in boxes, one under another (two columns when there's room)
    QFont fixed=QFontDatabase::systemFont(QFontDatabase::FixedFont);
    fixed.setPointSizeF(QFont().pointSizeF()*1.3);
    auto box=[&](const QString &title,const QList<QPair<QString,QString>> &rows,bool big=false)
    {
        QGroupBox *g=new QGroupBox(title,on_box);
        QFormLayout *f=new QFormLayout(g);
        f->setLabelAlignment(Qt::AlignRight);
        for(const auto &r:rows)
        {
            QLabel *l=value(r.first);
            l->setParent(g);
            //(the datum's and the source's words are long, not to be lined up)
            if(big&&(r.first!="datum")&&(r.first!="source"))l->setFont(fixed);
            f->addRow(r.second,l);
        }
        return g;
    };
    QGroupBox *g_where=box("Where the antenna is",{{"lat","Latitude"},{"lon","Longitude"},{"hmsl","Height (sea level)"},{"h","Height (ellipsoid)"},
                                                   {"sigma","Accuracy (1σ)"},{"datum","Datum"},{"source","From"}},true);
    g_solution=box("RTK's solution",{{"kin","The antenna"},{"ratio","Ratio test"},{"held","Held"},{"sats","Satellites"},{"dd","Double differences"},{"age","Corrections' age"}});
    g_from_base=box("The antenna from the base",{{"east","East"},{"north","North"},{"up","Up"},{"baseline","Distance"}});
    g_base=box("The base station",{{"bname","Name"},{"bid","Station ID"},{"bant","Antenna"},{"bpos","Position"},{"bh","Height (ellipsoid)"},
                                   {"caster","Caster"},{"bytes","Received"}});
    g_run=box("This run",{{"epochs","Epochs solved"},{"pfixed","Fixed"},{"pfloat","Float"},{"first","First fix"},{"ttf","Time to fix"}});
    g_stats=box("The fixed positions (the map's track)",{{"count","Positions"},{"med","Median"},{"medh","Its height (sea level)"},
                                                         {"spread","Spread (rms)"},{"r95","95% of them within"},{"pin","Compared with"},{"pinh","Its height"},
                                                         {"pinoff","The median from it"},{"pinenu","East, north, up"}});
    //(an LC29H's own RTK, with the same corrections, beside this receiver's
    //on its measurements: shown only with one)
    g_ext=box("The module's own RTK",{{"xmode","Its solution"},{"xpos","Its position"},{"xh","Its height (sea level)"},{"xepe","Its own error estimate"},
                                       {"xdiff","From this receiver's fix"},{"xsats","Satellites"},{"xage","Corrections' age"},{"xrun","This run"},{"xfirst","First fix"},{"xfw","Firmware"}});
    g_ext->hide();
    for(const char *k:{"datum","xpos","bpos"})value(k)->setWordWrap(true);
    grid=new QGridLayout();
    left={g_where,g_solution,g_from_base,g_ext};
    right={g_base,g_run,g_stats};
    grid->setColumnStretch(0,1);
    bl->addLayout(grid);
    QLabel *foot=new QLabel("<small>In the default datum (Settings, Map). Accuracy is the solution's own 1&sigma;.</small>",on_box);
    bl->addWidget(foot);
    bl->addStretch(1);
    scroll->setWidget(on_box);
    split->addWidget(on_left);
    split->addWidget(scroll);
    split->setStretchFactor(0,1);
    split->setStretchFactor(1,0);
    split->setCollapsible(0,false);
    split->setCollapsible(1,false);
    connect(split,&QSplitter::splitterMoved,this,[this]
    {
        QSettings().setValue("rtk/split",split->saveState());
        side_w=-1;
        arrange();
    });
    columns=0;
    update_from(Snapshot());
    set_stats(TrackStats());
}

void RtkTab::fit_side()
{
    //(the divider where the user left it; else the numbers' side as wide as
    //they've needed, never narrower again, so it doesn't move about)
    if(!isVisible()||(side_w<0))return;
    if((side_w==0)&&split->restoreState(QSettings().value("rtk/split").toByteArray()))
    {
        side_w=-1;
        return;
    }
    //(one column of boxes)
    int widest=0;
    for(const QVector<QGroupBox*> &c:{left,right})
        for(QGroupBox *g:c)if(!g->isHidden())widest=qMax(widest,g->minimumSizeHint().width());
    const QMargins m=on_box->layout()->contentsMargins();
    const int need=widest+m.left()+m.right()+scroll->verticalScrollBar()->sizeHint().width()+6;
    const int w=qMin(qMax(need,side_w),width()/2);
    if((w<=side_w)&&(split->sizes().value(1)>=w))return;
    side_w=w;
    split->setSizes({width()-w,w});
}

void RtkTab::arrange()
{
    //(each column as wide as its widest box needs)
    int lw=0,rw=0;
    for(QGroupBox *g:left)if(!g->isHidden())lw=qMax(lw,g->minimumSizeHint().width());
    for(QGroupBox *g:right)if(!g->isHidden())rw=qMax(rw,g->minimumSizeHint().width());
    const QMargins m=on_box->layout()->contentsMargins();
    const int need=lw+rw+qMax(6,grid->horizontalSpacing())+m.left()+m.right()+4;
    const int have=scroll->viewport()->width();
    //(a little more to go back to two, so it doesn't flick between them)
    const int want=(have>=need+((columns==2)?0:16))?2:1;
    if(want==columns)return;
    columns=want;
    for(QGroupBox *g:left)grid->removeWidget(g);
    for(QGroupBox *g:right)grid->removeWidget(g);
    if(columns==2)
    {
        //(the columns needn't be as long as each other)
        for(int i=0;i<qMax(left.size(),right.size());i++)
        {
            if(i<left.size())grid->addWidget(left[i],i,0);
            if(i<right.size())grid->addWidget(right[i],i,1);
        }
        grid->setColumnStretch(1,1);
    }
    else
    {
        int r=0;
        for(QGroupBox *g:left)grid->addWidget(g,r++,0);
        for(QGroupBox *g:right)grid->addWidget(g,r++,0);
        grid->setColumnStretch(1,0);
    }
}

void RtkTab::showEvent(QShowEvent *e)
{
    QWidget::showEvent(e);
    //(what came while it was hidden may need more room)
    fit_side();
    arrange();
    emit shown();
}

void RtkTab::resizeEvent(QResizeEvent *e)
{
    QWidget::resizeEvent(e);
    fit_side();
    arrange();
}

QLabel *RtkTab::value(const QString &key)
{
    QLabel *&l=v[key];
    if(!l)
    {
        //(no wrapping: a wrapped value's second line could be cut off, as
        //the ratio's was on the user's desktop. They're kept short, the
        //explanations in their tooltips)
        l=new QLabel("-",this);
        l->setTextFormat(Qt::RichText);
        l->setTextInteractionFlags(Qt::TextSelectableByMouse);
        l->setWordWrap(false);
    }
    return l;
}

void RtkTab::set(const QString &key,const QString &text,const QString &tip)
{
    QLabel *l=value(key);
    look::set_text(l,text);
    if(l->toolTip()!=tip)l->setToolTip(tip);
}

void RtkTab::update_from(const Snapshot &s)
{
    const RtkInfo &r=s.rtk;
    {
        QStringList t;
        if(s.caster.have)t<<s.caster.words();
        if(s.radio.out)t<<"Sending: "+s.radio.out_words();
        if(s.radio.in)t<<s.radio.in_words();
        caster_note->setVisible(!t.isEmpty());
        caster_note->setText(t.join("\n"));
    }
    //(no corrections: RTK is off, and nothing else)
    off_box->setVisible(!r.have);
    split->setVisible(r.have);
    if(!r.have)return;
    const Position p=s.position();
    //the mode
    QString mt,note,mode_tip;
    QColor mc(117,117,117);
    if(r.have&&r.recent())
    {
        const int md=(r.mode=="fixed")?4:((r.mode=="float")?5:2);
        mc=look::mode_colour(md);
        mt=(md==4)?"FIXED":((md==5)?"FLOAT":"CODE ONLY");
        note=(md==4)?QString("about 10 to 20 mm: ratio %1").arg(r.ratio_text()):
             ((md==5)?QString("tenths of a metre: the ambiguities not fixed yet"):QString("metres: the base's code alone, no phase yet"));
        //(kinematic: keep still to fix, or move)
        if(!r.kinematic_advice().isEmpty())note=((md==4)?QString("about 10 to 20 mm: "):((md==5)?QString("tenths of a metre: "):QString("metres: ")))+r.kinematic_advice();
        //(a Float given out as BIE: still float, its position the candidates
        //weighed, not the float filter's own)
        if(r.is_bie())
        {
            mt+=" &middot; BIE";
            note+="<br>the position: the whole-cycle candidates weighed (BIE)";
            mode_tip="Float, not fixed: the position given out is the best integer equivariant estimate (BIE). Each likely set of whole cycles "
                     "puts the antenna somewhere, and those places are weighed by how likely each set is, so where one stands out the position is "
                     "nearly its place. Where the receiver can't trust the weights (none stands out, or the float has only just started) it gives "
                     "out the float's own, and this says FLOAT alone. Nothing is fixed or held by it: it's a Float's position, tenths of a metre, until "
                     "the fix comes (Settings, Corrections)";
        }
        //(held, not held, re-checking; carried: the last epoch's, nothing new solved)
        //(re-checking and carried in float's colour: the fix isn't being
        //confirmed now)
        const QString warn=look::mode_colour(5).name();
        if(r.hold_word()=="re-checking")mt+=QString(" &middot; <span style='color:%1'>RE-CHECKING</span>").arg(warn);
        else if(!r.hold_word().isEmpty())mt+=" &middot; "+r.hold_word().toUpper();
        //(float only: the base too far to fix against)
        if(r.says_limit&&r.too_far)mt+=QString(" &middot; <span style='color:%1'>TOO FAR TO FIX</span>").arg(warn);
        //(--rtk-known: held at the known place, not checked yet)
        if((r.hold_word()=="held")&&r.known_unchecked)mt+=QString(" <span style='color:%1'>UNCHECKED</span>").arg(warn);
        if(std::isfinite(r.carried_s()))mt+=QString(" &middot; <span style='color:%1'>CARRIED</span>").arg(warn);
        if(!r.state_note().isEmpty())note+="<br>"+r.state_note().toHtmlEscaped().replace('\n',"<br>");
    }
    else
    {
        mt="NO SOLUTION";
        note=std::isfinite(r.age)?QString("nothing solved for %1 s: %2").arg(r.age,0,'f',0).arg((r.caster_state.isEmpty()?QString(r.connected?"connected":"not connected"):r.caster_state).toHtmlEscaped()):
                                  QString("nothing solved yet: the caster %1").arg((r.caster_state.isEmpty()?QString(r.connected?"connected":"not connected"):r.caster_state).toHtmlEscaped());
        //(refused: the login or the mount point, which the Corrections page tests)
        if(r.caster_state.startsWith("refused"))
            note+="<br>the login or the mount point? <a href='corrections'>Settings, Corrections: Test the login</a>";
    }
    look::set_text(mode,QString("<span style='color:%1'>&#9679; %2</span>").arg(mc.name(),mt));
    if(mode->toolTip()!=mode_tip)mode->setToolTip(mode_tip);
    if(p.ok&&std::isfinite(p.sigma_h))
        note+=QString("<br>&plusmn;<b>%1 m</b> horizontally, &plusmn;<b>%2 m</b> up").arg(p.sigma_h,0,'f',(p.mode==4)?3:2).arg(std::isfinite(p.sigma_v)?QString::number(p.sigma_v,'f',(p.mode==4)?3:2):QString("-"));
    look::set_text(mode_note,note);
    //where it is: in the default datum (Settings, Map), put there from its
    //own as the map, the Navigate tab and the status bar put it (the fix's
    //WGS84 at its time, RTK's its base's); NZTM2000 and UTM as northing and easting.
    //As measured in the tooltips
    const int dp=(p.mode==4)?9:((p.mode==5)?8:7),hp=(p.mode==4)?3:2;
    const MapDatum *datum=MapDatum::shared();
    const MapDatum::Display dd=datum->display();
    const double mjd=p.ok?MapDatum::epoch_of(p):qQNaN();
    const MapDatum::Placed pp=p.ok?datum->place(p,dd):MapDatum::Placed();
    double ge=0,gn=0;
    QString zone;
    const bool as_grid=p.ok&&pp.in_datum&&MapDatum::grid_xy(dd,pp.lat,pp.lon,ge,gn,&zone);
    const QString own=!p.ok?QString():(Position::is_rtk(p.mode)?(p.datum.isEmpty()?QString("RTK's, in the base's datum, not known"):"RTK's, in the base's datum, "+p.datum)
                                                                :"the receiver's own fix, WGS84 at "+MapDatum::mjd_text(mjd));
    const QString measured=!p.ok?QString():QString("as measured: %1, %2, %3 above the ellipsoid (%4)").arg(p.lat,0,'f',dp).arg(p.lon,0,'f',dp).arg(m(p.h,hp),own);
    //(UTM's rows with its zone: "Northing (60S)")
    const QString zs=zone.isEmpty()?QString():" ("+zone+")";
    row_name(value("lat"),as_grid?"Northing"+zs:QString("Latitude"));
    row_name(value("lon"),as_grid?"Easting"+zs:QString("Longitude"));
    if(as_grid)
    {
        set("lat",m(gn,hp),measured);
        set("lon",m(ge,hp),measured);
    }
    else
    {
        set("lat",p.ok?QString::number(pp.lat,'f',dp)+"&deg;":QString("-"),measured);
        set("lon",p.ok?QString::number(pp.lon,'f',dp)+"&deg;":QString("-"),measured);
    }
    //(above sea level: NZVD2016 where NZGeoid2016 covers, else EGM96, named)
    const heights::Height hs=p.ok?heights::sea_level(p):heights::Height();
    set("hmsl",hs.ok()?hs.text(hp):QString("-"),hs.note);
    set("h",p.ok?m(pp.h,hp):QString("-"),measured);
    set("sigma",(p.ok&&std::isfinite(p.sigma_h))?QString("&plusmn;%1, &plusmn;%2 up").arg(m(p.sigma_h,hp),m(p.sigma_v,hp)):QString("-"),
        "the solution's own 1 sigma: horizontally (its drms), and up");
    //(the datum they're shown in, and from what; one that couldn't be put
    //in it (outside LINZ's model, no model, a base's datum not known) as
    //measured, said)
    set("datum",!p.ok?QString("-"):datum->datum_label(pp,dd,mjd).toHtmlEscaped(),
        !p.ok?QString("the datum the coordinates are shown in: the default (Settings, Map)")
             :datum->how(pp,mjd,dd)+"; "+measured+". The default datum is Settings, Map's");
    set("source",!p.ok?QString("-"):Position::kind(p.mode),
        (p.ok&&Position::is_rtk(p.mode))?"RTK's position against the base "+p.base:QString("the receiver's own position (nothing solved by RTK for 10 s)"));
    {
        const QString why="the integer fix's ratio test: how much better the best set of whole cycles is than the second best. "
                          "Static (or kinematic and still), a fix needs 5 for the first ones (the same set 3 epochs in a row), then 3 once they agree; kinematic and moving, "
                          "8 until a fix is held, then 5. Held fixes' is huge (over 999). On a Float, the small text after it is the best-ratio set it tried and why it didn't fix "
                          "(under half the phases, their coherence, a phase's residual, or not confirmed yet)";
        set("kin",!r.says_kinematic?QString("-"):(r.kinematic?(r.says_still?(r.still?QString("kinematic, still"):QString("kinematic, moving")):QString("kinematic")):QString("static")),
            !r.says_kinematic?QString("(this receiver doesn't say: built before 1 December)"):
            (r.kinematic?QString("RTK takes the antenna to be moving (Settings, Corrections; or Positions' dynamics). Its position's carried on by its own carrier phase "
                                 "from one second to the next; while that says it's still, it fixes as a still antenna does (a minute or a few); moving, its first fix needs a ratio "
                                 "of 8 (much longer). Once fixed and held, it can move and stay fixed while the satellites stay in view"):
                         QString("RTK takes the antenna to be still: positions over time, fixes held (Settings, Corrections)")));
        QString rt="-";
        //(an LC29H's Float: its own test, not a ratio it doesn't go by: the
        //chance its best whole cycles are wrong against the most it fixes
        //at, from receivers since 7 December; older ones, what it goes by)
        const bool module_test=r.recent()&&(r.mode=="float")&&(r.says_post||s.ext.have)&&!(r.holding&&std::isfinite(r.need));
        QString tip=why;
        if(module_test)
        {
            rt=FixStages::test_words(r,s.ext.have,true).toHtmlEscaped();
            tip=QString("the LC29H's first fixes go by how sure its best set of whole cycles is among the search's candidates: the chance "
                        "it's wrong, as the float's own covariance has it, must be %1 or less, in a set of %3 phases or more with nine "
                        "tenths of them in it, coherent at its place, and two seconds the same (or, where its phases are that clean, a "
                        "ratio of 3; its whole-cycle search). The ratio now, %2, isn't its test: it fixes at ratios well under the SDR's")
                .arg(std::isfinite(r.post_need)?FixStages::odds(r.post_need):QString("1 in 1,000"),r.ratio_text())
                .arg((r.post_n>0)?QString::number(r.post_n):QString("enough"));
        }
        else if(r.recent()&&(r.mode!="dgnss"))
        {
            rt=r.ratio_text();
            if(std::isfinite(r.need))rt+=QString(" (needs %1)").arg(r.need,0,'f',0);
            //(a Float: after it on the same line, short, the best-ratio
            //candidate and why it didn't fix. Fixed: nothing extra)
            if(r.mode=="float")
            {
                const QString cl=cand_line(r);
                if(!cl.isEmpty())rt+=QString(" &nbsp;<small>%1</small>").arg(cl.toHtmlEscaped());
            }
        }
        //(the row says which test it is)
        if(QFormLayout *fl=qobject_cast<QFormLayout *>(g_solution->layout()))
            if(QLabel *lab=qobject_cast<QLabel *>(fl->labelForField(value("ratio"))))
            {
                const QString name=module_test?QString("Fixing test"):QString("Ratio test");
                if(lab->text()!=name)lab->setText(name);
            }
        //(float only, the base too far: no test is tried at all)
        if(r.recent()&&r.says_limit&&r.too_far)
        {
            rt=QString("not tried: the base is too far");
            //(and an LC29H's test's own need, when it isn't met (a base
            //that lacks a band it tracks makes it more): both said)
            if(r.says_post&&(r.post_n>0)&&(r.dd<r.post_n))rt+=QString("; needs %1 phases (%2)").arg(r.post_n).arg(r.dd);
            tip=QString("RTK doesn't try to fix while the base is over the limit for its bands (%1; Settings, Corrections): every epoch is float. "
                        "Against GeoNet stations 20 to 50 km away one band fixed wrong by up to 3.4 m, two bands by up to 3.2 m")
                .arg(std::isfinite(r.limit_km)?QString("%1 km on %2").arg(r.limit_km,0,'g',3).arg((r.bands==2)?QString("two bands"):QString("one band"))
                                              :QString("10 km on one band, 15 on two"));
        }
        set("ratio",rt,tip);
        QString ht="-";
        if(r.recent()&&r.says_still)
        {
            ht=r.holding?(r.says_held?QString("<b>%1 DDs</b>, %2 s").arg(r.held_dd).arg(std::isfinite(r.held_s)?QString::number(r.held_s,'f',0):QString("-")):QString("yes")):
               (r.rechecking?QString("no: re-checking"):
                ((r.says_held&&(r.held_dd>0))?QString("no (%1 DD%2 held, too few)").arg(r.held_dd).arg((r.held_dd==1)?"":"s"):QString("no")));
            if(r.holding&&r.known_unchecked)ht+=", the known place's, unchecked";
            if(r.dropped>0)ht+=QString(" (%1 dropped this run)").arg(r.dropped);
        }
        set("held",ht,"a fix held: its double differences' integers go into the filter as constraints, so a satellite lost and the next fixes "
                      "need less (kinematic and moving, a ratio of 5, not 8). A hold needs 5 double differences held (min_fix); fewer, it says no. "
                      "Stand still until it's held; stop before a blockage you can see coming (a tree, a wall, bending over): standing still "
                      "through a total loss of 1 to 10 s, it fixed again 15 to 19 s after the satellites came back (held a few seconds later), the position "
                      "kept to millimetres, where walking through one of 2 s or more costs a new first fix of minutes. Re-checking: a held fix was found wrong "
                      "(a filter that holds nothing kept fixing elsewhere) and dropped, and nothing's held since. Unchecked (--rtk-known): held at the "
                      "known place, which a filter that holds nothing hasn't fixed at yet");
        set("sats",r.recent()?QString::number(r.sats):QString("-"));
        set("dd",r.recent()?QString("%1 phase%2").arg(r.dd).arg((r.mode=="fixed")?QString(", %1 fixed").arg(r.fixed_dd):QString()):QString("-"));
        set("age",std::isfinite(r.age)?QString("%1 s").arg(r.age,0,'f',1):QString("-"));
        const bool e=r.recent()&&std::isfinite(r.enu[0]);
        set("east",e?m(r.enu[0],3):QString("-"));
        set("north",e?m(r.enu[1],3):QString("-"));
        set("up",e?m(r.enu[2],3):QString("-"));
        //(the distance, and the distance guard's limit it's against: over
        //it, float only)
        {
            QString bt=std::isfinite(r.baseline)?QString("%1 km").arg(r.baseline/1000,0,'f',3):QString("-");
            const QString lim=std::isfinite(r.limit_km)?QString("%1 km").arg(r.limit_km,0,'g',3):QString();
            if(r.says_limit&&r.too_far)bt+=QString(" <span style='color:%1'><small>(over the %2 limit: float only)</small></span>").arg(look::mode_colour(5).name(),lim);
            else if(r.says_limit&&!lim.isEmpty())bt+=QString(" <small>(fixes within %1)</small>").arg(lim);
            set("baseline",bt,!r.says_limit?QString("the antenna's distance from the base"):
                QString("the antenna's distance from the base. RTK fixes only within %1 of it on %2 (Settings, Corrections: 10 km on one band, "
                        "15 on two by default, 30 at most); beyond, float only, and a fix held is let go as the limit is crossed, fixing again "
                        "from %3. Against GeoNet stations 20 to 50 km away one band fixed wrong by up to 3.4 m, two bands by up to 3.2 m")
                    .arg(lim.isEmpty()?QString("the limit"):lim,(r.bands==2)?QString("two bands"):QString("one band"),
                         std::isfinite(r.resume_km)?QString("%1 km").arg(r.resume_km,0,'g',3):QString("1 km inside")));
        }
        set("bname",r.base_name.isEmpty()?QString("not known yet"):"<b>"+r.base_name.toHtmlEscaped()+"</b>");
        set("bid",(r.base_id>=0)?QString::number(r.base_id):QString("-"));
        set("bant",r.base_antenna.isEmpty()?QString("-"):r.base_antenna.toHtmlEscaped());
        //(the base's antenna in the default datum too, from its own (LINZ's
        //NZGD2000: as it is), placed at its day's noon as the map places it)
        double bm=MapDatum::mjd_of(s.utc);
        if(!std::isfinite(bm))bm=MapDatum::now_mjd();
        bm=std::floor(bm)+0.5;
        MapDatum::Placed bp=datum->place(MapDatum::frame_of(r.datum),r.base_lat,r.base_lon,r.base_height,bm,dd);
        if(bp.frame==MapDatum::AsMeasured)bp.base=r.base_name;
        const QString b_measured=QString("as measured: %1, %2, %3 above the ellipsoid (%4)").arg(r.base_lat,0,'f',9).arg(r.base_lon,0,'f',9)
                                 .arg(m(r.base_height,3),r.datum.isEmpty()?QString("its datum not known"):r.datum);
        set("bpos",std::isfinite(r.base_lat)?coordinates(bp,dd,9,3)+QString(" <small>(%1)</small>").arg(datum->datum_label(bp,dd,bm).toHtmlEscaped()):QString("-"),
            std::isfinite(r.base_lat)?"its antenna reference point; "+b_measured:QString());
        set("bh",m(bp.h,3),std::isfinite(r.base_lat)?b_measured:QString());
        set("caster",(r.caster_state.isEmpty()?QString(r.connected?"connected":"not connected"):r.caster_state).toHtmlEscaped());
        set("bytes",QString("%1 kB").arg(r.bytes/1000.0,0,'f',0));
        set("epochs",QString::number(r.epochs));
        set("pfixed",(r.epochs>0)?QString("%1% (%2)").arg(100.0*r.fixed/r.epochs,0,'f',1).arg(r.fixed):QString("-"));
        set("pfloat",(r.epochs>0)?QString("%1% (%2)").arg(100.0*r.floated/r.epochs,0,'f',1).arg(r.floated):QString("-"));
        set("first",std::isfinite(r.first_fix)?QString("%1 s in").arg(r.first_fix,0,'f',0):QString("not yet"));
        //(time to fix: the first, from the receiver's start; after one's lost,
        //from when it was; not fixed, how long so far. Worked out here from
        //the snapshots: a receiver started again starts it again)
        const bool fixed_now=r.recent()&&(r.mode=="fixed");
        if(std::isfinite(ttf_last_t)&&(s.t<ttf_last_t-1))
        {
            ttf_was_fixed=false;
            ttf_since=qQNaN();
            ttf=qQNaN();
        }
        ttf_last_t=s.t;
        if(fixed_now&&!ttf_was_fixed)
        {
            ttf_again=std::isfinite(ttf_since);
            ttf=ttf_again?s.t-ttf_since:r.first_fix;
        }
        if(!fixed_now&&ttf_was_fixed)ttf_since=s.t;
        ttf_was_fixed=fixed_now;
        QString tt;
        if(fixed_now)tt=std::isfinite(ttf)?QString("<b>%1 s</b> (%2)").arg(ttf,0,'f',0).arg(ttf_again?"fixed again":"the first fix"):QString("-");
        else if(r.float_only&&r.says_float_only)tt=QString("not used: floating by choice");
        else if(r.says_limit&&r.too_far)tt=QString("not tried: ")+r.far_words(true).toHtmlEscaped();
        else
        {
            const double from=std::isfinite(ttf_since)?ttf_since:0.0;
            tt=QString("not fixed: %1 s so far").arg(std::max(0.0,s.t-from),0,'f',0)+(std::isfinite(ttf)?QString(" (the last: %1 s)").arg(ttf,0,'f',0):QString());
        }
        set("ttf",tt,"how long it took to fix: the first fix from the receiver's start; after a fix is lost, from when it was. Not fixed, how long so far");
    }
    //the module's own RTK (an LC29H's), beside this receiver's on its measurements
    const ExtInfo &x=s.ext;
    g_ext->setVisible(x.have);
    if(x.have)
    {
        g_ext->setTitle(QString("The %1's own RTK").arg(x.name.isEmpty()?QString("module"):x.name.toHtmlEscaped()));
        const int md=(x.quality==4)?4:((x.quality==5)?5:((x.quality==2)?2:((x.quality==1)?1:0)));
        const QString mn=(md==4)?"FIXED":((md==5)?"FLOAT":((md==2)?"DGNSS":((md==1)?"standalone":"none")));
        set("xmode",md?QString("<span style='color:%1'>&#9679;</span> <b>%2</b>").arg(look::mode_colour(md).name(),mn):QString("none"),
            "its own solution, with the same corrections as this receiver's RTK (GGA's quality)");
        const int dp=(md==4)?9:7,xm=(md==4)?3:2;
        //(its position in the default datum too, from its own as the map
        //puts it: RTK's (and DGNSS's) in the base's datum, else WGS84 at its
        //time)
        Position xp;
        xp.ok=x.ok();
        xp.mode=md;
        xp.utc=s.utc;
        xp.lat=x.lat;
        xp.lon=x.lon;
        xp.h=x.height;
        xp.datum=Position::is_rtk(md)?(r.have?r.datum:QString()):QString("WGS84");
        xp.base=r.base_name;
        const double xmjd=MapDatum::epoch_of(xp);
        const MapDatum::Placed xpl=datum->place(xp,dd);
        const QString x_measured=QString("as measured: %1, %2 (%3)").arg(x.lat,0,'f',dp).arg(x.lon,0,'f',dp)
                                 .arg(Position::is_rtk(md)?(xp.datum.isEmpty()?QString("the base's datum, not known"):xp.datum):"WGS84 at "+MapDatum::mjd_text(xmjd));
        set("xpos",x.ok()?coordinates(xpl,dd,dp,xm)+QString(" <small>(%1)</small>").arg(datum->datum_label(xpl,dd,xmjd).toHtmlEscaped()):QString("-"),
            x.ok()?x_measured+"; "+datum->how(xpl,xmjd,dd):QString());
        //(above sea level in the one system, from its height above the
        //ellipsoid: NZVD2016 where NZGeoid2016 covers, else EGM96's, named;
        //its own geoid's in the tooltip)
        const heights::Height xs=(x.ok()&&std::isfinite(x.height))?heights::sea_level(xp):heights::Height();
        set("xh",xs.ok()?xs.text(xm):(x.ok()?m(x.height_msl,xm)+" (its own geoid's)":QString("-")),
            xs.ok()?xs.note+"; by its own geoid "+m(x.height_msl,xm):QString("above sea level by its own geoid"));
        set("xepe",std::isfinite(x.epe[0])?QString("%1 m across, %2 m up").arg(std::hypot(x.epe[0],x.epe[1]),0,'f',3).arg(x.epe[2],0,'f',3):QString("-"),
            "its PQTMEPE: what it thinks its error is");
        set("xdiff",std::isfinite(x.d_h)?QString("<b>%1 m</b> across, %2 m up").arg(x.d_h,0,'f',3).arg(x.d_v,0,'f',3):QString("-"),
            "the last second both were fixed: its position from this receiver's RTK, horizontally and up");
        set("xsats",(x.sats>0)?QString::number(x.sats):QString("-"));
        set("xage",std::isfinite(x.age)?QString("%1 s").arg(x.age,0,'f',1):QString("-"));
        set("xrun",(x.epochs>0)?QString("%1% fixed, %2% float of %3").arg(100.0*x.fixed/x.epochs,0,'f',1).arg(100.0*x.floated/x.epochs,0,'f',1).arg(x.epochs):QString("-"));
        set("xfirst",std::isfinite(x.first_fix)?QString("%1 s in").arg(x.first_fix,0,'f',0):QString("not yet"));
        set("xfw",x.firmware.isEmpty()?QString("-"):x.firmware.toHtmlEscaped());
    }
    fit_side();
    arrange();
}

void RtkTab::set_antex_warning(const QString &html)
{
    if(antex_note->text()!=html)antex_note->setText(html);
    antex_note->setVisible(!html.isEmpty());
}

void RtkTab::set_stats(const TrackStats &st)
{
    g_stats->setTitle(st.fixed_only?QString("The fixed positions (the map's track)"):QString("The fixes (the map's track)"));
    const int dp=st.fixed_only?9:7,dm=st.fixed_only?3:2;
    set("count",(st.n>0)?(st.fixed_only?QString("%1 RTK fixed of %2, %3 min").arg(st.n).arg(st.total).arg(st.minutes,0,'f',1):
                                        QString("%1, %2 min").arg(st.n).arg(st.minutes,0,'f',1)):QString("none yet"));
    //(as the map's panel shows it: northing and easting with NZTM2000 or
    //UTM the default, which its label names)
    const QString med=st.med_shown.isEmpty()?QString("%1&deg;, %2&deg;").arg(st.lat,0,'f',dp).arg(st.lon,0,'f',dp):st.med_shown;
    set("med",(st.n>0)?QString("%1 <small>(%2)</small>").arg(med,st.track_datum.toHtmlEscaped()):QString("-"));
    set("medh",(st.n>0)?(st.h_sea.isEmpty()?m(st.h_msl,dm)+" EGM96":st.h_sea):QString("-"));
    set("spread",(st.n>0)?QString("E %1, N %2, U %3 m").arg(st.rms_e,0,'f',dm).arg(st.rms_n,0,'f',dm).arg(st.rms_u,0,'f',dm):QString("-"),
        "their rms about the median: east, north and up");
    //(past 100,000 positions, of an evenly spaced 100,000 of them: the map's track keeps them)
    const bool sampled=(st.n>0)&&(st.r95_of>0)&&(st.r95_of<st.n);
    set("r95",(st.n>0)?m(st.r95,dm)+(sampled?QString(" (of %1, evenly spaced)").arg(st.r95_of):QString()):QString("-"),
        sampled?QString("the circle about the median 95% of an evenly spaced %1 of the %2 positions are in").arg(st.r95_of).arg(st.n):QString());
    //(where it's shown, as the map's panel and the Points tab show it: its
    //own choice of datum, else the default; as measured in the tooltip)
    set("pin",st.have_ref?QString("<b>%1</b> %2").arg(st.ref_name.toHtmlEscaped(),st.ref_shown.toHtmlEscaped()):QString("none"),
        "the reference: the survey point where the antenna is known to be (Compare with this, on the Points tab, or a point's menu on the map)"+
        (st.have_ref?QString("; as measured: %1, %2 (%3)").arg(st.ref_lat,0,'f',dp).arg(st.ref_lon,0,'f',dp).arg(st.ref_datum):QString()));
    set("pinh",(st.have_ref&&!st.ref_h_sea.isEmpty())?st.ref_h_sea:QString("-"));
    const bool off=st.have_ref&&(st.n>0)&&std::isfinite(st.ref_e);
    //(in one datum, the map's, each put in it from its own; or, one of them
    //couldn't be, why)
    const QString in=st.cmp_note.isEmpty()?QString(" &nbsp;<small>in %1</small>").arg(st.cmp_datum.toHtmlEscaped())
                                          :QString(" &nbsp;<small style='color:#c62828'>not in one datum</small>");
    const QString in_tip=st.cmp_note.isEmpty()
        ?QString("both in %1: the positions as they came and the reference from its own datum (%2), by LINZ's deformation model").arg(st.cmp_datum,st.ref_datum)
        :QString("not both in %1 (%2): about a metre out between LINZ's NZGD2000 and WGS84").arg(st.cmp_datum,st.cmp_note);
    set("pinoff",off?QString("<b>%1 m</b> %2").arg(std::hypot(st.ref_e,st.ref_n),0,'f',dm).arg(compass_point(qRadiansToDegrees(std::atan2(st.ref_e,st.ref_n))))+in:QString("-"),
        "how far the median is from the reference, and which way: "+in_tip);
    set("pinenu",off?QString("%1, %2, %3 m").arg(st.ref_e,0,'f',dm).arg(st.ref_n,0,'f',dm).arg(std::isfinite(st.ref_u)?QString::number(st.ref_u,'f',dm):QString("-")):QString("-"),
        "east, north and up from the reference: "+in_tip+"; up above the ellipsoid there (heights above sea level can be different geoids')"+
        ((st.pole!=0)?QString("; up from the ground under the pole: its %1 m (Settings, Survey) taken off the fixes").arg(st.pole,0,'f',3):QString()));
    fit_side();
    arrange();
}
