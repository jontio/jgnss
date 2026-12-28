#include "ppptab.h"
#include "geodesy.h"
#include "look.h"
#include "pppauto.h"
#include "pppdelete.h"
#include "phrasewrap.h"
#include "pppplot.h"
#include "pppseriesview.h"
#include "receiversettings.h"
#include "timeshown.h"

#include <QCursor>
#include <QDateTime>
#include <QDir>
#include <QJsonObject>
#include <QDirIterator>
#include <QAction>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QMenu>
#include <QMessageBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFontDatabase>
#include <QFontMetrics>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QJsonDocument>
#include <QJsonObject>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPainter>
#include <QPlainTextEdit>
#include <QProcess>
#include <QPushButton>
#include <QRegularExpression>
#include <QSaveFile>
#include <QScrollArea>
#include <QScrollBar>
#include <QSettings>
#include <QShowEvent>
#include <QSplitter>
#include <QStandardPaths>
#include <QStyle>
#include <QTabWidget>
#include <QTextDocument>
#include <QTime>
#include <QTimer>
#include <QTimeZone>
#include <QToolButton>
#include <QToolTip>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <functional>

#ifdef Q_OS_WIN
#include <windows.h>
#endif

// ------------------------------------------------------------------ helpers
//(the satellites' order, GPS first and then Galileo, BeiDou, QZSS, SBAS)
static int system_rank(const QString &k)
{
    const int i=QString("GECJS").indexOf(k.left(1).toUpper());
    return (i<0)?99:i;
}

//(a difference or a sigma: mm up to a cm, else m)
static QString dist(double m)
{
    if(!std::isfinite(m))return "-";
    if(std::fabs(m)<5e-5)m=0;   //(no "-0.0 mm")
    if(std::fabs(m)<0.1)return QString("%1 mm").arg(m*1e3,0,'f',1);
    return QString("%1 m").arg(m,0,'f',3);
}

static QString size_text(qint64 b)
{
    if(b>=1000000000)return QString("%1 GB").arg(b/1e9,0,'f',2);
    if(b>=1000000)return QString("%1 MB").arg(b/1e6,0,'f',2);
    if(b>=1000)return QString("%1 kB").arg(b/1e3,0,'f',0);
    return QString("%1 B").arg(b);
}

static bool downloads(const QString &kind)
{
    return (kind=="atx")||(kind=="gpt3")||(kind=="SP3")||(kind=="CLK")||
           (kind=="ERP")||(kind=="BIA")||(kind=="datum");
}

//(degrees as the result shows them: 9 decimals, about 0.1 mm)
static QString degrees(double d)
{
    return std::isfinite(d)?QString::fromUtf8("%1°").arg(d,0,'f',9):QString("-");
}

//(the reference survey point as the comparison needs it: its epoch its own,
//else when it was marked (a receiver's fix is at its own time))
static pppjob::Reference reference_of(const SurveyPoint &p)
{
    pppjob::Reference r;
    r.name=p.name;
    r.datum=p.datum;
    r.datum_text=p.datum_text();
    r.lat=p.lat;
    r.lon=p.lon;
    r.h=p.h;
    const QString when=p.epoch.isEmpty()?p.utc:p.epoch;
    QDateTime t=QDateTime::fromString(when,Qt::ISODate);
    //(an ISO time without a zone is UTC here, as the points write it)
    if(t.isValid()&&(t.timeSpec()==Qt::LocalTime))t=QDateTime(t.date(),t.time(),QTimeZone::utc());
    r.epoch=t.isValid()?t.toUTC():QDateTime();
    return r;
}

//(gnss_datum's answer for a move, at most this long)
static constexpr int move_timeout_ms=30000;

//(the background product check: over the network at most hourly (the last
//look's time is kept in the settings, so a restart doesn't look again
//early), the first a few seconds after launch (from the cache's markers
//when the hour isn't up); one check process at a time, a day each, and a
//day's answer let go after a while (the servers can be slow). A day is
//processed again automatically at most auto_tries times a tier a session:
//a run that can't reach the better tier (its orbits not out yet) is then
//left to the user's Process)
static constexpr qint64 check_interval_s=60*60;
static constexpr int first_check_ms=5000;
static constexpr int check_timeout_ms=90000;
static constexpr int auto_tries=3;

// ------------------------------------------------------------ one line
//(a label one line high whatever its words: what fits its width is drawn,
//cut with "…", the whole in its tooltip; text() stays the whole, which the
//run's failure reason is read back from. 9 Dec 2026, the user on a 1280x720
//screen: the steps' words wrapped to two or three lines and the checklist
//didn't fit the Run column)
class OneLineLabel:public QLabel
{
public:
    explicit OneLineLabel(const QString &text=QString(),QWidget *parent=nullptr):QLabel(text,parent)
    {
        setTextFormat(Qt::PlainText);
        setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Fixed);
        setMinimumWidth(0);
    }
    QSize sizeHint() const override
    {
        const QMargins m=contentsMargins();
        return QSize(fontMetrics().horizontalAdvance(text())+m.left()+m.right()+2,fontMetrics().height()+m.top()+m.bottom());
    }
    QSize minimumSizeHint() const override {return QSize(0,sizeHint().height());}
protected:
    void paintEvent(QPaintEvent *) override
    {
        QPainter p(this);
        const QRect r=contentsRect();
        const QString shown=fontMetrics().elidedText(text(),Qt::ElideRight,r.width());
        style()->drawItemText(&p,r,Qt::AlignLeft|Qt::AlignVCenter,palette(),isEnabled(),shown,foregroundRole());
    }
};

// ---------------------------------------------------------------- step rows
//(one line of the run's checklist: an icon, the step's name, what it is
//doing, and a progress bar, a still one (look::SteadyBar: the native
//Windows bar's glow swept over every finished step). Busy downloads show
//the bytes seen; a busy server counts its retry down. 9 Dec 2026, the user
//on a 1280x720 screen: each row a line high, its words cut to fit (the whole
//in the tooltip), the bar narrower)
class StepRow:public QWidget
{
public:
    enum class State {Pending,Busy,Cached,Ok,Missing};
    StepRow(const QString &title,const QString &kind_name,QWidget *parent=nullptr):
        QWidget(parent),kind(kind_name)
    {
        setObjectName("ppp_step_"+kind_name);
        QHBoxLayout *h=new QHBoxLayout(this);
        h->setContentsMargins(0,1,0,1);
        h->setSpacing(6);
        icon=new QLabel(this);
        icon->setFixedSize(16,16);
        icon->setScaledContents(true);
        name=new QLabel(title,this);
        detail=new OneLineLabel(QString(),this);
        detail->setObjectName("detail");
        bar=new look::SteadyBar(this);
        bar->setTextVisible(false);
        bar->setFixedWidth(44);
        bar->setMaximumHeight(7);
        bar->setMinimumHeight(7);
        h->addWidget(icon);
        h->addWidget(name);
        h->addWidget(detail,1);
        h->addWidget(bar);
        set(State::Pending,QString());
    }
    QString kind;
    State state=State::Pending;
    int order=0;
    QLabel *icon,*name,*detail;
    look::SteadyBar *bar;
    void set(State s,const QString &text)
    {
        state=s;
        retry_at=0;
        switch(s)
        {
        case State::Pending:set_icon(pending_icon());bar->setRange(0,100);bar->setValue(0);break;
        case State::Busy:set_icon(look::icon("view-refresh").pixmap(16));bar->setRange(0,0);break;
        //(every "have it" state is one green tick: the words say which)
        case State::Cached:
        case State::Ok:set_icon(tick_icon());bar->setRange(0,100);bar->setValue(100);break;
        case State::Missing:set_icon(cross_icon());bar->setRange(0,100);bar->setValue(100);break;
        }
        detail->setText(text);
        detail->setToolTip(text);
    }
    static QString starting(){return "starting…";}
    void set_busy(const QString &text,int retry)
    {
        set(State::Busy,text);
        if(retry>=0)
        {
            retry_at=QDateTime::currentMSecsSinceEpoch()+1000LL*retry;
            update_countdown(QDateTime::currentMSecsSinceEpoch());
        }
    }
    void update_countdown(qint64 now)
    {
        if((state!=State::Busy)||(retry_at<=0))return;
        const int left=(int)std::ceil((retry_at-now)/1000.0);
        const QString t=(left>0)?QString("no answer, trying again in %1 s").arg(left)
                                :QString("trying again…");
        detail->setText(t);
        detail->setToolTip(t);
    }
    void set_download(qint64 got,qint64 total)
    {
        state=State::Busy;
        retry_at=0;
        set_icon(look::icon("view-refresh").pixmap(16));
        const QString t=(total>0)
            ?QString("%1 of %2 (%3%)").arg(size_text(got),size_text(total)).arg(100.0*got/total,0,'f',0)
            :QString("%1 downloaded").arg(size_text(got));
        detail->setText(t);
        detail->setToolTip(t);
        if(total>0)
        {
            bar->setRange(0,(int)qMin<qint64>(total,2147483647));
            bar->setValue((int)qMin<qint64>(got,2147483647));
        }
        else bar->setRange(0,0);
    }
private:
    qint64 retry_at=0;
    QPixmap pending_icon() const
    {
        QPixmap pm(16,16);
        pm.fill(Qt::transparent);
        QPainter p(&pm);
        p.setRenderHint(QPainter::Antialiasing);
        p.setPen(QPen(QColor(158,158,158),1.2));
        p.setBrush(QColor(224,224,224));
        p.drawEllipse(QRectF(5,5,6,6));
        return pm;
    }
    //(one green tick for every "have it": got it, downloaded, in the cache)
    QPixmap tick_icon() const
    {
        QPixmap pm(16,16);
        pm.fill(Qt::transparent);
        QPainter p(&pm);
        p.setRenderHint(QPainter::Antialiasing);
        p.setPen(QPen(QColor(46,125,50),2.2,Qt::SolidLine,Qt::RoundCap,Qt::RoundJoin));
        p.drawLine(QPointF(3.5,8.5),QPointF(6.8,12.2));
        p.drawLine(QPointF(6.8,12.2),QPointF(13,3.8));
        return pm;
    }
    //(a red cross: missing)
    QPixmap cross_icon() const
    {
        QPixmap pm(16,16);
        pm.fill(Qt::transparent);
        QPainter p(&pm);
        p.setRenderHint(QPainter::Antialiasing);
        p.setPen(QPen(QColor(211,47,47),2.2,Qt::SolidLine,Qt::RoundCap));
        p.drawLine(QPointF(4,4),QPointF(12,12));
        p.drawLine(QPointF(12,4),QPointF(4,12));
        return pm;
    }
    void set_icon(const QPixmap &pm)
    {
        if(pm.isNull())icon->clear();
        else icon->setPixmap(pm);
    }
};

// ------------------------------------------------------------- side by side
//(two widgets beside each other when there's room for both, else one above
//the other: the Result panel's heading and the best's line, its buttons and
//the file. NEED: the width beside takes. The first (a heading, buttons) is
//as wide as itself and at the left, the second takes the rest)
class SideBySide:public QWidget
{
public:
    SideBySide(QWidget *a,QWidget *b,std::function<int()> need_fn,QWidget *parent):
        QWidget(parent),first(a),second(b),need(std::move(need_fn))
    {
        box=new QBoxLayout(QBoxLayout::TopToBottom,this);
        box->setContentsMargins(0,0,0,0);
        box->addWidget(a);
        box->addWidget(b);
        place(true);
    }
    //(what's in them changed: beside or not, again)
    void recheck(){place(false);}
    bool beside() const {return box->direction()==QBoxLayout::LeftToRight;}
protected:
    void resizeEvent(QResizeEvent *e) override
    {
        QWidget::resizeEvent(e);
        place(false);
    }
private:
    QBoxLayout *box;
    QWidget *first,*second;
    std::function<int()> need;
    void place(bool force)
    {
        const bool side=(width()>0)&&(width()>=need());
        const QBoxLayout::Direction d=side?QBoxLayout::LeftToRight:QBoxLayout::TopToBottom;
        if(!force&&(box->direction()==d))return;
        box->setDirection(d);
        //(the first at the left beside too: with the second hidden a
        //vertical alignment alone centred it)
        box->setStretch(0,0);
        box->setStretch(1,side?1:0);
        box->setAlignment(first,side?(Qt::AlignLeft|Qt::AlignVCenter):Qt::AlignLeft);
        box->setAlignment(second,side?Qt::AlignVCenter:Qt::Alignment());
    }
};

//(a label's text on one line, how wide: rich text as shown)
static int one_line_width(const QLabel *l)
{
    if(!l||l->text().isEmpty())return 0;
    int w=0;
    if(Qt::mightBeRichText(l->text()))
    {
        QTextDocument doc;
        doc.setDefaultFont(l->font());
        doc.setDocumentMargin(0);
        doc.setHtml(l->text());
        w=(int)std::ceil(doc.idealWidth());
    }
    else w=l->fontMetrics().horizontalAdvance(l->text());
    return w+2*(l->margin()+l->frameWidth())+4;
}

//(the products' files a result used, for a tooltip: "Used: their names",
//then where each is)
static QString files_used(const pppjob::Result &r)
{
    QStringList names,full;
    for(const QString &p:{r.sp3,r.clk,r.erp})
    {
        if(p.isEmpty())continue;
        names<<QFileInfo(p).fileName();
        full<<p;
    }
    if(names.isEmpty())return QString();
    return "Used: "+names.join(", ")+"\n"+full.join("\n");
}
// --------------------------------------------------------------------- tab
PppTab::PppTab(SurveyPoints *pts,QWidget *parent):
    QWidget(parent),points(pts),proc("gnss_ppp","ppp_run","ppp")
{
    //(the day of the last run, and its folder: its result is shown again
    //after a GUI restart, and a run still going is taken over below)
    QSettings st;
    last_out=st.value("ppp_run/out").toString();
    last_day=QDate::fromString(st.value("ppp_run/day").toString(),Qt::ISODate);
    last_interval=st.value("ppp_run/interval",-1).toInt();
    run_name=st.value("ppp_run/name").toString();
    //(what the Settings window's PPP page saved; this tab edits none of it)
    ppp=pppjob::load_settings(st);

    //(the pictures on the left, what is chosen and read on the right, one
    //divider between, as the Sky and Map tabs have them (the user, 29 Dec
    //2026: "others the layout is images on the left and controls on the
    //right"). On the right the days, with Process, above a panel that
    //scrolls: the run, the day's result and the combined position)
    QHBoxLayout *outer=new QHBoxLayout(this);
    split=new QSplitter(Qt::Horizontal,this);
    split->setObjectName("ppp_split");
    split->setChildrenCollapsible(false);
    outer->addWidget(split);
    series=new PppSeriesView(points,split);
    side=new QSplitter(Qt::Vertical,split);
    side->setObjectName("ppp_side");
    side->setChildrenCollapsible(false);

    // ----------------------------------------------------------- Days
    QGroupBox *g_days=new QGroupBox("Days",side);
    QVBoxLayout *dv=new QVBoxLayout(g_days);
    QHBoxLayout *fr=new QHBoxLayout;
    station=new QLineEdit(ppp.station_dir,g_days);
    station->setPlaceholderText("the daily RINEX folder");
    station->setClearButtonEnabled(true);
    station->setToolTip("The folder of the daily RINEX 3 files (.rnx or .rnx.gz), the receiver's own unless another is chosen.");
    QToolButton *station_browse=browse(station,"Choose the folder of the daily RINEX files");
    QToolButton *station_refresh=new QToolButton(g_days);
    station_refresh->setObjectName("ppp_refresh");
    station_refresh->setIcon(look::icon("view-refresh"));
    station_refresh->setToolTip("Look again for files and results.");
    fr->addWidget(station,1);
    fr->addWidget(station_browse);
    fr->addWidget(station_refresh);
    dv->addLayout(fr);
    day_list=new QListWidget(g_days);
    day_list->setObjectName("ppp_days");
    //(several days can be chosen to delete together (Ctrl or Shift); the
    //rest of the tab follows the current one, the last clicked)
    day_list->setSelectionMode(QAbstractItemView::ExtendedSelection);
    //(Delete day...: on a right click, and the Delete key)
    delete_act=new QAction(look::icon("edit-delete"),"Delete day…",this);
    delete_act->setObjectName("ppp_delete_day");
    delete_act->setShortcut(QKeySequence::Delete);
    delete_act->setShortcutContext(Qt::WidgetShortcut);
    delete_act->setToolTip("Move the chosen days' observations, results and products to the Recycle Bin, after asking.");
    connect(delete_act,&QAction::triggered,this,&PppTab::delete_days);
    day_list->setContextMenuPolicy(Qt::CustomContextMenu);
    connect(day_list,&QWidget::customContextMenuRequested,this,[this](const QPoint &at)
    {
        if(!day_list->itemAt(at))return;
        const int n=day_list->selectedItems().size();
        delete_act->setText(n>1?QString("Delete %1 days…").arg(n):QString("Delete day…"));
        QMenu m(day_list);
        m.addAction(delete_act);
        m.exec(day_list->viewport()->mapToGlobal(at));
    });
    day_list->installEventFilter(this);
    day_list->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    day_list->setWordWrap(true);
    //(wrapped only between whole phrases (phrasewrap.h): the user, 10 Dec
    //2026, "used" and "rapid" on lines of their own)
    day_list->setItemDelegate(new phrasewrap::Delegate(day_list));
    //(every other day shaded, so it's clear which lines are one day's (the
    //user, 10 Dec 2026: "rows have a slight different shade"))
    look::alternate_rows(day_list);
    day_list->setUniformItemSizes(false);
    day_list->setSpacing(1);
    day_list->setMinimumHeight(110);
    dv->addWidget(day_list,1);
    days_hint=new QLabel(g_days);
    days_hint->setWordWrap(true);
    days_hint->setVisible(false);
    QFont hint_f=days_hint->font();
    hint_f.setPointSizeF(qMax(7.0,hint_f.pointSizeF()-1.0));
    days_hint->setFont(hint_f);
    dv->addWidget(days_hint);
    //(the receiver saving no daily files: said, with Turn them on...)
    daily_note=new DailyFilesNote(g_days);
    connect(daily_note,&DailyFilesNote::turn_on_requested,this,&PppTab::daily_files_requested);
    dv->addWidget(daily_note);
    //(the settings Process uses, the Settings window's PPP page: a line)
    settings_summary=new QLabel(pppjob::settings_summary(ppp),g_days);
    settings_summary->setObjectName("ppp_settings_summary");
    settings_summary->setWordWrap(true);
    settings_summary->setTextFormat(Qt::PlainText);
    settings_summary->setFont(hint_f);
    settings_summary->setToolTip(pppjob::settings_summary(ppp)+
                                 "\n"+pppjob::cache_line(ppp)+"\nChange them in Settings, PPP.");
    dv->addWidget(settings_summary);
    QHBoxLayout *process_row=new QHBoxLayout;
    process_b=new QPushButton(look::icon("media-playback-start"),"Process",g_days);
    process_b->setObjectName("ppp_process");
    process_b->setToolTip("Fetch what the day needs and solve it, in the background. A result already made from the same data, "
                          "products and settings is kept.");
    process_row->addWidget(process_b,1);
    //(Stop: the run, and its curl, ended; an automatic re-processing run's
    //too, after which none starts by itself for an hour)
    stop_b=new QPushButton(look::icon("media-playback-stop"),"Stop",g_days);
    stop_b->setObjectName("ppp_stop");
    stop_b->setToolTip("Stop the run and its downloads. Nothing is processed by itself for an hour after.");
    stop_b->setEnabled(false);
    process_row->addWidget(stop_b);
    dv->addLayout(process_row);

    // ----------------------------------------------------------- Run
    //(a line: the step it is at and how long it has run. Details opens the
    //steps, a line each, and gnss_ppp's console. Shown while a run goes, then
    //while its day is chosen (10 Dec 2026, the user: "only needed when
    //actually running"); its title names the day)
    panel_scroll=new QScrollArea(side);
    panel_scroll->setObjectName("ppp_result_scroll");
    panel_scroll->setWidgetResizable(true);
    panel_scroll->setFrameShape(QFrame::NoFrame);
    panel_scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    QWidget *panel=new QWidget(panel_scroll);
    QVBoxLayout *panel_l=new QVBoxLayout(panel);
    panel_l->setContentsMargins(0,0,0,0);
    QGroupBox *g_run=new QGroupBox("Run",panel);
    g_run->setObjectName("ppp_run_box");
    run_box=g_run;
    QVBoxLayout *run_outer=new QVBoxLayout(g_run);
    run_outer->setSpacing(4);
    run_state=new QLabel("Not running.",g_run);
    run_state->setObjectName("ppp_run_state");
    run_state->setWordWrap(true);
    run_state->setTextFormat(Qt::PlainText);
    run_state->setTextInteractionFlags(Qt::TextBrowserInteraction);
    connect(run_state,&QLabel::linkActivated,this,[this]{process_again();});
    details_b=new QToolButton(g_run);
    details_b->setObjectName("ppp_run_details");
    details_b->setText("Details");
    details_b->setToolTip("The run's steps and gnss_ppp's own words.");
    details_b->setCheckable(true);
    details_b->setArrowType(Qt::RightArrow);
    details_b->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    details_b->setAutoRaise(true);
    QHBoxLayout *state_row=new QHBoxLayout;
    state_row->addWidget(run_state,1);
    state_row->addWidget(details_b,0,Qt::AlignTop);
    run_outer->addLayout(state_row);
    //(how many of the steps are done, still)
    run_bar=new look::SteadyBar(g_run);
    run_bar->setObjectName("ppp_run_bar");
    run_bar->setTextVisible(false);
    run_bar->setFixedHeight(7);
    run_outer->addWidget(run_bar);
    QWidget *run_page=new QWidget(g_run);
    run_page->setObjectName("ppp_run_steps");
    QVBoxLayout *rv=new QVBoxLayout(run_page);
    rv->setContentsMargins(0,0,0,0);
    rv->setSpacing(4);

    //(the rows close together, the box's margins narrow)
    QWidget *g_steps=new QWidget(run_page);
    QVBoxLayout *sv=new QVBoxLayout(g_steps);
    sv->setContentsMargins(0,0,0,0);
    sv->setSpacing(0);
    const struct {const char *kind,*title;} rows[]=
    {
        {"atx","Antenna file"},
        {"gpt3","Troposphere grid"},
        {"tier","Products"},
        {"SP3","Orbits (SP3)"},
        {"CLK","Clocks (CLK)"},
        {"ERP","Earth rotation"},
        {"BIA","Code biases (BIA)"},
        {"read","Reading the day"},
        {"solve","Solving"},
        {"ar","Ambiguities"},
        //(what it does, not a datum's name: until 8 Dec "NZGD2000", then
        //"Local datum (LINZ)" with "NZGD2000 and NZVD2016" beside it, both
        //read as the result's datum whatever the default. Its line says the
        //default datum the result is shown in)
        {"datum","Datum and height"},
        {"write","Result written"}
    };
    for(const auto &r:rows)
    {
        StepRow *row=new StepRow(r.title,r.kind,g_steps);
        if(QString(r.kind)=="datum")
            row->setToolTip("LINZ's deformation model and NZGeoid2016, for NZGD2000 and the height above sea level.");
        step_rows.push_back(row);
        sv->addWidget(row);
    }
    //(the names all as wide as the widest, so none clips)
    int name_w=0;
    for(StepRow *row:step_rows)name_w=qMax(name_w,row->name->fontMetrics().horizontalAdvance(row->name->text()));
    for(StepRow *row:step_rows)row->name->setFixedWidth(name_w+6);
    rv->addWidget(g_steps);
    log_edit=new QPlainTextEdit(run_page);
    log_edit->setReadOnly(true);
    log_edit->setLineWrapMode(QPlainTextEdit::WidgetWidth);
    log_edit->setMaximumBlockCount(5000);
    log_edit->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    log_edit->setFixedHeight(130);
    rv->addWidget(log_edit);
    run_page->setVisible(false);
    run_outer->addWidget(run_page);
    connect(details_b,&QToolButton::toggled,this,[this,run_page](bool on)
    {
        details_b->setArrowType(on?Qt::DownArrow:Qt::RightArrow);
        run_page->setVisible(on);
        QSettings().setValue("ppp_tab/run_open",on);
    });
    //(folded at first; kept as it was left)
    details_b->setChecked(QSettings().value("ppp_tab/run_open",false).toBool());

    // ----------------------------------------------------------- Result
    QGroupBox *g_result=new QGroupBox("Result",panel);
    g_result->setObjectName("ppp_result_box");
    result_box=g_result;
    QWidget *rp=g_result;
    QVBoxLayout *pv=new QVBoxLayout(g_result);
    //(the day plainly, then ALL of its results (8 Dec 2026: until then the
    //newest run's was "the best" and the others "Earlier results" at the
    //foot), each with its products, the hours used and on predicted
    //products, float or fixed, the 1 sigma and the distance from the
    //reference; the best marked, by the rule in the tooltip; choosing one
    //shows it below)
    //(9 Dec 2026, the user: the heading folds the list as Details folds the
    //console, the same arrow: folded, the default, only the best (★) is
    //shown, "(1 of 5 results: click to show all)" beside it; unfolded, all
    //of them. Kept in the settings (ppp_tab/results_open), for every day and
    //across restarts)
    results_open=QSettings().value("ppp_tab/results_open",false).toBool();
    earlier_title=new QToolButton(rp);
    earlier_title->setObjectName("ppp_results_title");
    QFont eh=earlier_title->font();
    eh.setBold(true);
    eh.setPointSizeF(eh.pointSizeF()+1.0);
    earlier_title->setFont(eh);
    earlier_title->setCheckable(true);
    earlier_title->setChecked(results_open);
    earlier_title->setArrowType(results_open?Qt::DownArrow:Qt::RightArrow);
    earlier_title->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    earlier_title->setAutoRaise(true);
    earlier_title->setToolTip("click: all of the day's results, or only the best\n\n"+pppjob::best_rule_text());
    connect(earlier_title,&QToolButton::toggled,this,&PppTab::set_results_open);
    //(9 Dec 2026, the user: folded, the list isn't shown; the panel below is
    //the best, and this says which, "★ Best of 2: Wuhan near-real-time, the
    //8 Dec 00:00 UTC run (observed until 9 Dec 00:00 UTC) · click to show
    //all", its list row whole in the tooltip. Its right click and the Delete
    //key are the list row's)
    results_count=new QLabel(rp);
    results_count->setObjectName("ppp_results_count");
    results_count->setWordWrap(true);
    results_count->setTextFormat(Qt::RichText);
    results_count->setTextInteractionFlags(Qt::LinksAccessibleByMouse);
    results_count->setFocusPolicy(Qt::ClickFocus);
    QFont cf=results_count->font();
    cf.setPointSizeF(qMax(7.0,cf.pointSizeF()-1.0));
    results_count->setFont(cf);
    results_count->setVisible(false);
    results_count->setContextMenuPolicy(Qt::CustomContextMenu);
    connect(results_count,&QWidget::customContextMenuRequested,this,[this](const QPoint &at)
    {
        if(heading_names_best)show_results_menu(results_count->mapToGlobal(at));
    });
    results_count->installEventFilter(this);
    //(beside the heading when both fit on a line, else under it)
    head_pair=new SideBySide(earlier_title,results_count,[this]
    {
        return earlier_title->sizeHint().width()+8+one_line_width(results_count);
    },rp);
    pv->addWidget(head_pair);
    //(the results deleted here: one line, the runs and the rule in its
    //tooltip. 10 Dec 2026, the user on Windows: "Clicking details does
    //nothing" (it showed the tooltip at the pointer, which Windows doesn't
    //keep). So the line folds a note under it as the heading folds the
    //list, the same arrow: "details" or the arrow opens it, listing the runs
    //and the rule, and "hide details" or the arrow again closes it. Kept as
    //it was left (ppp_tab/deleted_open))
    deleted_open=QSettings().value("ppp_tab/deleted_open",false).toBool();
    deleted_row=new QWidget(rp);
    deleted_row->setObjectName("ppp_deleted_row");
    QHBoxLayout *dr=new QHBoxLayout(deleted_row);
    dr->setContentsMargins(0,0,0,0);
    dr->setSpacing(2);
    deleted_fold=new QToolButton(deleted_row);
    deleted_fold->setObjectName("ppp_deleted_fold");
    deleted_fold->setCheckable(true);
    deleted_fold->setChecked(deleted_open);
    deleted_fold->setArrowType(deleted_open?Qt::DownArrow:Qt::RightArrow);
    deleted_fold->setToolButtonStyle(Qt::ToolButtonIconOnly);
    deleted_fold->setAutoRaise(true);
    {
        const int a=QFontMetrics(cf).height();
        deleted_fold->setIconSize(QSize(a-4,a-4));
    }
    deleted_fold->setToolTip("click: the results deleted here and the rule, or hide them");
    connect(deleted_fold,&QToolButton::toggled,this,&PppTab::set_deleted_open);
    res_deleted=new QLabel(deleted_row);
    res_deleted->setObjectName("ppp_deleted_note");
    res_deleted->setWordWrap(true);
    //(10 Dec 2026 evening, the user: "can you not show this hide and show
    //thing? the arrow to expand it and hide it are enough": no "(details)"
    //or "(hide details)" link; the arrow, or a click on the words, opens
    //and closes the note)
    res_deleted->setTextFormat(Qt::PlainText);
    res_deleted->setFont(cf);
    res_deleted->setCursor(Qt::PointingHandCursor);
    res_deleted->installEventFilter(this);
    dr->addWidget(deleted_fold,0,Qt::AlignTop);
    dr->addWidget(res_deleted,1);
    deleted_row->setVisible(false);
    pv->addWidget(deleted_row);
    //(the note under the line, in from its arrow, under its words)
    deleted_box=new QWidget(rp);
    QHBoxLayout *db=new QHBoxLayout(deleted_box);
    db->setContentsMargins(deleted_fold->sizeHint().width()+dr->spacing(),0,0,0);
    res_deleted_more=new QLabel(deleted_box);
    res_deleted_more->setObjectName("ppp_deleted_details");
    res_deleted_more->setWordWrap(true);
    res_deleted_more->setTextFormat(Qt::PlainText);
    res_deleted_more->setTextInteractionFlags(Qt::TextSelectableByMouse);
    res_deleted_more->setFrameShape(QFrame::StyledPanel);
    res_deleted_more->setMargin(4);
    res_deleted_more->setFont(cf);
    //(no wider than about 120 characters, at the left: on a wide screen a
    //box across the whole column was mostly empty, its rule one long line)
    res_deleted_more->setMaximumWidth(QFontMetrics(cf).averageCharWidth()*120);
    db->addWidget(res_deleted_more,1);
    db->addStretch(0);
    deleted_box->setVisible(false);
    pv->addWidget(deleted_box);
    res_day_note=new QLabel(rp);
    res_day_note->setObjectName("ppp_day_note");
    res_day_note->setWordWrap(true);
    res_day_note->setTextInteractionFlags(Qt::TextSelectableByMouse);
    res_day_note->setFrameShape(QFrame::StyledPanel);
    res_day_note->setMargin(4);
    //(as the deleted results' note: about 120 characters at most, at the
    //left (10 Dec 2026))
    res_day_note->setMaximumWidth(res_day_note->fontMetrics().averageCharWidth()*120);
    res_day_note->setVisible(false);
    pv->addWidget(res_day_note);
    earlier_list=new QListWidget(rp);
    earlier_list->setObjectName("ppp_results_list");
    earlier_list->setMaximumHeight(170);
    earlier_list->setWordWrap(true);
    earlier_list->setItemDelegate(new phrasewrap::Delegate(earlier_list));
    look::alternate_rows(earlier_list);
    earlier_list->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    earlier_list->setToolTip(pppjob::best_rule_text());
    earlier_list->setVisible(false);
    pv->addWidget(earlier_list);
    connect(earlier_list,&QListWidget::itemSelectionChanged,this,&PppTab::show_archived_result);
    //(deleting results (9 Dec 2026): the ones chosen (Ctrl or Shift choose
    //several; the panel shows the current one, the last clicked), every one
    //but the best, or those on too little data; a right click, or the Delete
    //key for the chosen ones)
    earlier_list->setSelectionMode(QAbstractItemView::ExtendedSelection);
    del_results_act=new QAction(look::icon("edit-delete"),"Delete result…",this);
    del_results_act->setObjectName("ppp_delete_results");
    del_results_act->setShortcut(QKeySequence::Delete);
    del_results_act->setShortcutContext(Qt::WidgetShortcut);
    del_results_act->setToolTip("move the chosen results to the Recycle Bin, after asking; the day's best is chosen again "
                                "from those left");
    connect(del_results_act,&QAction::triggered,this,[this]{delete_results(ResultsWhich::Chosen);});
    keep_best_act=new QAction(look::icon("edit-clear-history"),"Keep only the best…",this);
    keep_best_act->setObjectName("ppp_keep_best");
    keep_best_act->setToolTip("move every one of the day's results but the best (★) to the Recycle Bin, after asking");
    connect(keep_best_act,&QAction::triggered,this,[this]{delete_results(ResultsWhich::AllButBest);});
    del_short_act=new QAction(QString("Delete those with too little data (under %1 h)…").arg(pppjob::min_ppp_hours,0,'f',1),this);
    del_short_act->setObjectName("ppp_delete_short");
    del_short_act->setToolTip(QString("move the day's results on under %1 h of data (too little for PPP to settle: such a "
                                      "result can be metres out) to the Recycle Bin, after asking").arg(pppjob::min_ppp_hours,0,'f',1));
    connect(del_short_act,&QAction::triggered,this,[this]{delete_results(ResultsWhich::TooShort);});
    results_block_act=new QAction(this);
    results_block_act->setEnabled(false);
    earlier_list->setContextMenuPolicy(Qt::CustomContextMenu);
    connect(earlier_list,&QWidget::customContextMenuRequested,this,[this](const QPoint &at)
    {
        if(!earlier_list->itemAt(at))return;
        show_results_menu(earlier_list->viewport()->mapToGlobal(at));
    });
    earlier_list->installEventFilter(this);
    res_solution=new QLabel(rp);
    res_solution->setObjectName("ppp_solution");
    QFont sf=res_solution->font();
    sf.setBold(true);
    res_solution->setFont(sf);
    res_solution->setWordWrap(true);
    res_solution->setTextInteractionFlags(Qt::TextSelectableByMouse);
    pv->addWidget(res_solution);
    //(an archived result being shown instead of the day's best: which one,
    //and a link back to the best)
    res_earlier=new QLabel(rp);
    res_earlier->setWordWrap(true);
    res_earlier->setTextFormat(Qt::RichText);
    res_earlier->setTextInteractionFlags(Qt::TextBrowserInteraction);
    connect(res_earlier,&QLabel::linkActivated,this,[this]{show_selected_result();});
    QFont earlier_f=res_earlier->font();
    earlier_f.setPointSizeF(qMax(7.0,earlier_f.pointSizeF()-1.0));
    res_earlier->setFont(earlier_f);
    res_earlier->setVisible(false);
    pv->addWidget(res_earlier);
    //(the position a column each: ITRF2020 at the day's epoch, its own
    //frame, and the default datum (Settings, Map) with the height above sea
    //level; then the rest across both. The corner says what the position is
    //of: the antenna phase centre, or its reference point)
    QWidget *table_w=new QWidget(rp);
    table_w->setObjectName("ppp_table");
    QGridLayout *grid=new QGridLayout(table_w);
    grid->setContentsMargins(0,0,0,0);
    res_table=table_w;
    res_grid=grid;
    grid->setColumnStretch(1,1);
    grid->setColumnStretch(2,1);
    auto name_cell=[&](const QString &text,int row)
    {
        QLabel *k=new QLabel(text,table_w);
        QFont f=k->font();
        f.setBold(true);
        k->setFont(f);
        grid->addWidget(k,row,0,Qt::AlignRight|Qt::AlignTop);
        return k;
    };
    auto cell=[&](int row,int col,int span=1)
    {
        QLabel *v=new QLabel(table_w);
        v->setTextInteractionFlags(Qt::TextSelectableByMouse);
        v->setWordWrap(true);
        grid->addWidget(v,row,col,1,span);
        return v;
    };
    res_frame=name_cell(QString(),0);
    res_frame->setObjectName("ppp_frame");
    res_frame->setWordWrap(true);
    grid->setAlignment(res_frame,Qt::AlignRight|Qt::AlignBottom);
    res_itrf_head=cell(0,1);
    res_def_head=cell(0,2);
    //(the headings on the line above the values, however many lines each)
    for(QLabel *l:{res_itrf_head,res_def_head})
    {
        QFont hf=l->font();
        hf.setBold(true);
        l->setFont(hf);
        l->setAlignment(Qt::AlignLeft|Qt::AlignBottom);
    }
    res_lat_name=name_cell("Latitude",1);
    res_lon_name=name_cell("Longitude",2);
    name_cell("Height (ellipsoidal)",3);
    res_lat=cell(1,1);
    res_lon=cell(2,1);
    res_height=cell(3,1);
    res_def_lat=cell(1,2);
    res_def_lon=cell(2,2);
    res_def_height=cell(3,2);
    //(the height above sea level: in the default's column)
    res_msl_name=name_cell("Above sea level",4);
    res_msl=cell(4,2);
    //(named for the tests, which read the panel)
    res_itrf_head->setObjectName("ppp_itrf_head");
    res_lat->setObjectName("ppp_itrf_lat");
    res_lon->setObjectName("ppp_itrf_lon");
    res_height->setObjectName("ppp_itrf_height");
    res_def_head->setObjectName("ppp_default_head");
    res_def_lat->setObjectName("ppp_default_lat");
    res_def_lon->setObjectName("ppp_default_lon");
    res_def_height->setObjectName("ppp_default_height");
    res_msl->setObjectName("ppp_default_msl");
    res_lat_name->setObjectName("ppp_lat_name");
    res_lon_name->setObjectName("ppp_lon_name");
    res_sigma_name=name_cell("1 sigma",5);
    res_sigma=cell(5,1,2);
    name_cell("Data",6);
    res_data=cell(6,1,2);
    res_data->setObjectName("ppp_data");
    res_products_name=name_cell("Products",7);
    res_products=cell(7,1,2);
    res_products->setObjectName("ppp_products");
    name_cell("Ambiguities",8);
    res_ambiguities=cell(8,1,2);
    name_cell("Satellites",9);
    res_sats=cell(9,1,2);
    res_sats->setObjectName("ppp_satellites");
    //(what isn't given and why: a result outside New Zealand, or from
    //before NZGD2000 was in them. Why NZGD2000 has no epoch is its
    //heading's tooltip)
    res_datum_note=new QLabel(table_w);
    res_datum_note->setObjectName("ppp_datum_note");
    res_datum_note->setWordWrap(true);
    res_datum_note->setTextInteractionFlags(Qt::TextSelectableByMouse);
    QFont dn_f=res_datum_note->font();
    dn_f.setPointSizeF(qMax(7.0,dn_f.pointSizeF()-1.0));
    res_datum_note->setFont(dn_f);
    res_datum_note->setVisible(false);
    grid->addWidget(res_datum_note,10,0,1,3);
    pv->addWidget(table_w);
    res_ref=new QLabel(rp);
    res_ref->setWordWrap(true);
    res_ref->setTextInteractionFlags(Qt::TextSelectableByMouse);
    QFont small_f=res_ref->font();
    small_f.setPointSizeF(qMax(7.0,small_f.pointSizeF()-1.0));
    res_ref->setFont(small_f);
    pv->addWidget(res_ref);
    QWidget *buttons_w=new QWidget(rp);
    QHBoxLayout *rb=new QHBoxLayout(buttons_w);
    rb->setContentsMargins(0,0,0,0);
    map_b=new QPushButton(look::icon("applications-internet"),"Show on map",buttons_w);
    map_b->setToolTip("Put the result and its 1-sigma ellipse on the Map tab.");
    point_b=new QPushButton(look::icon("flag-green"),"Save as survey point",buttons_w);
    point_b->setToolTip("Add the result to the survey points, in the default datum (Settings, Map) with its epoch.");
    point_b->setObjectName("ppp_save_point");
    res_ref->setObjectName("ppp_reference");
    rb->addWidget(map_b);
    rb->addWidget(point_b);
    //(the result's file, or what the buttons did: beside them when it fits)
    res_status=new QLabel(rp);
    res_status->setObjectName("ppp_status");
    res_status->setWordWrap(true);
    res_status->setTextInteractionFlags(Qt::TextSelectableByMouse);
    res_status->setFont(small_f);
    foot_pair=new SideBySide(buttons_w,res_status,[this,buttons_w]
    {
        return buttons_w->sizeHint().width()+12+one_line_width(res_status);
    },rp);
    pv->addWidget(foot_pair);
    //(the table's columns follow the panel's width)
    g_result->installEventFilter(this);

    // ----------------------------------------- the left side, the dividers
    panel_l->addWidget(g_run);
    panel_l->addWidget(g_result);
    panel_l->addWidget(series->combined_box());
    panel_l->addStretch(1);
    panel_scroll->setWidget(panel);
    side->addWidget(g_days);
    side->addWidget(panel_scroll);
    side->setStretchFactor(0,2);
    side->setStretchFactor(1,3);
    side->setSizes({400,600});
    split->addWidget(series);
    split->addWidget(side);
    split->setStretchFactor(0,1);
    split->setStretchFactor(1,0);
    split->setSizes({900,480});
    //(the chosen day's own plot, beside the days' table)
    plot=new PppPlot(series);
    plot->setObjectName("ppp_plot");
    plot->setMinimumWidth(200);
    series->set_day_plot(plot);
    //(the dividers where the user left them)
    split->restoreState(QSettings().value("ppp_tab/split").toByteArray());
    side->restoreState(QSettings().value("ppp_tab/side").toByteArray());
    connect(split,&QSplitter::splitterMoved,this,[this]{QSettings().setValue("ppp_tab/split",split->saveState());});
    connect(side,&QSplitter::splitterMoved,this,[this]{QSettings().setValue("ppp_tab/side",side->saveState());});
    //(the run's box hidden until a run starts)
    g_run->setVisible(false);

    //(the day chosen in the plot or its table is the one chosen in the list,
    //both ways: day_selected says it back. A day's two files are one row
    //there: either is it)
    connect(series,&PppSeriesView::day_chosen,this,[this](const QString &name,const QDate &day)
    {
        const DayInfo *sel=selected_info();
        if(sel&&(sel->day==day))return;
        choose_day(name);
    });
    //(its menu's Process again: the day chosen and processed as by Process)
    connect(series,&PppSeriesView::process_requested,this,[this](const QString &name)
    {
        if(choose_day(name))process();
    });
    //(the combined position: every day's result in it)
    connect(series,&PppSeriesView::show_on_map,this,[this](double lat,double lon,double h,double se,double sn,
                                                            const QString &label,const QDateTime &epoch)
    {
        map_all=true;
        map_day=QDate();
        map_file.clear();
        emit show_on_map(lat,lon,h,se,sn,label,epoch);
    });

    //(a reference's move that doesn't answer in time: given up, said. Made
    //before the first result is drawn, below)
    move_kill=new QTimer(this);
    move_kill->setSingleShot(true);
    connect(move_kill,&QTimer::timeout,this,[this]
    {
        if(move_proc)
        {
            ReceiverProcess::end_tree(move_proc->processId(),true);
            move_proc->kill();
        }
    });

    // ----------------------------------------------------------- wiring
    connect(station_refresh,&QToolButton::clicked,this,&PppTab::refresh_days);
    connect(station,&QLineEdit::editingFinished,this,[this]
    {
        //(the box left as it was isn't a choice: a folder of its own that
        //is the receiver's too stays its own)
        if(station->text()!=ppp.station_dir)save_settings();
        refresh_days();
    });
    connect(process_b,&QPushButton::clicked,this,&PppTab::process);
    connect(stop_b,&QPushButton::clicked,this,&PppTab::stop_run);
    connect(day_list,&QListWidget::itemSelectionChanged,this,&PppTab::day_selected);
    connect(&proc,&ReceiverProcess::finished,this,&PppTab::process_finished);
    connect(points,&SurveyPoints::reference_changed,this,[this]{if(have_result)render(last_result,last_file);});
    connect(points,&SurveyPoints::changed,this,[this]{if(have_result)render(last_result,last_file);});
    //(the default datum changed in Settings, Map, or its model or geoid
    //loaded: the result shown in it again)
    connect(MapDatum::shared(),&MapDatum::changed,this,[this]{if(have_result)render(last_result,last_file);});
    //(the times shown, local time in brackets or not (Settings, Map): the result and the
    //days' list in it again)
    connect(TimeShown::shared(),&TimeShown::changed,this,[this]
    {
        if(have_result)render(last_result,last_file);
        refresh_days();
    });
    connect(map_b,&QPushButton::clicked,this,&PppTab::map_point);
    connect(point_b,&QPushButton::clicked,this,&PppTab::save_point);

    //(a run started by the old two-stage tab and finished while the GUI was
    //closed leaves its "next": it is never resumed)
    if(!proc.active())QSettings().remove("ppp_run/next");
    //(a Stop's hold on the automatic re-processing, from before a restart)
    auto_hold_ms=QSettings().value("ppp_auto/hold_until",0).toLongLong();
    refresh_days();
    update_buttons();
    if(proc.active())
    {
        //(the run's box shows it, its day the one the run was started for)
        run_box_on=true;
        run_box_name=run_name;
        run_end=RunEnd::Going;
        show_new_output(true);
        note(QString("a gnss_ppp started from here is still running (process %1)").arg(proc.pid()));
        //(the checklist's busy steps, when the run is taken over)
        for(StepRow *r:step_rows)r->update_countdown(QDateTime::currentMSecsSinceEpoch());
    }
    else show_new_output();
    update_run_box();
    //(the log, the checklist's countdowns and the download's bytes, every second)
    QTimer *tick_timer=new QTimer(this);
    connect(tick_timer,&QTimer::timeout,this,&PppTab::tick);
    tick_timer->start(1000);
    //(the look for better products: the first a few seconds after launch,
    //so a day processed with the near-real-time set is seen to; then over
    //the network once an hour)
    check_kill=new QTimer(this);
    check_kill->setSingleShot(true);
    connect(check_kill,&QTimer::timeout,this,&PppTab::check_timeout);
    check_timer=new QTimer(this);
    check_timer->setSingleShot(true);
    connect(check_timer,&QTimer::timeout,this,[this]{start_product_check(true);});
    QTimer::singleShot(first_check_ms,this,&PppTab::first_product_check);
    //(Settings, PPP's opt-in: a day whose GPS day is over, processed by
    //itself; looked for every minute, the first after the product check)
    auto_new_timer=new QTimer(this);
    connect(auto_new_timer,&QTimer::timeout,this,&PppTab::start_auto_process);
    auto_new_timer->start(60000);
    QTimer::singleShot(first_check_ms+10000,this,&PppTab::start_auto_process);
}

PppTab::~PppTab()
{
    //(a product check or a reference's move still running when the tab goes
    //(the GUI quitting): stopped here, its signals first. Left to the
    //children's deletion, the QProcess's destructor killed it and emitted
    //finished(), which ran check_finished() on a tab half taken down, its
    //timer already deleted: a crash at quit whenever an hourly check was
    //under way)
    stop_product_check();
    if(move_proc)
    {
        QProcess *p=move_proc;
        move_proc=nullptr;
        p->disconnect(this);
        ReceiverProcess::end_tree(p->processId(),true);
        p->kill();
        p->waitForFinished(2000);
        delete p;
    }
}

bool PppTab::show_page(const QString &name)
{
    //(one page since 29 Dec 2026: the names of the two it had still find it)
    const QString n=name.trimmed();
    return (n.compare("Days",Qt::CaseInsensitive)==0)||(n.compare("Time series",Qt::CaseInsensitive)==0);
}

QSet<QString> PppTab::bia_sets() const
{
    //(the sets the cache's sources give code biases: a result of one of
    //them made without is missing them; of another, nothing's missing)
    QVector<pppjob::SourceRule> rules;
    const QString f=pppjob::sources_file(cache_dir());
    if(!cache_dir().isEmpty()&&QFileInfo::exists(f))
    {
        QFile file(f);
        if(file.open(QIODevice::ReadOnly))
        {
            QString err;
            rules=pppjob::parse_sources(file.readAll(),err);
        }
    }
    if(rules.isEmpty()||pppjob::retired_sources(rules))rules=pppjob::builtin_sources();
    QSet<QString> s;
    for(const pppjob::SourceRule &r:rules)if(r.kind=="BIA")s.insert(r.set);
    return s;
}

QToolButton *PppTab::browse(QLineEdit *edit,const QString &title)
{
    QToolButton *b=new QToolButton(this);
    b->setIcon(look::icon("document-open"));
    b->setToolTip("choose");
    connect(b,&QToolButton::clicked,this,[this,edit,title]
    {
        const QString f=QFileDialog::getExistingDirectory(this,title,pppjob::absolute_dir(edit->text()));
        if(f.isEmpty())return;
        edit->setText(QDir::toNativeSeparators(f));
        save_settings();
        refresh_days();
        update_buttons();
    });
    return b;
}

QLabel *PppTab::value_row(QGridLayout *g,const QString &name,int row)
{
    QLabel *k=new QLabel(name);
    QFont f=k->font();
    f.setBold(true);
    k->setFont(f);
    g->addWidget(k,row,0,Qt::AlignRight|Qt::AlignTop);
    QLabel *val=new QLabel();
    val->setTextInteractionFlags(Qt::TextSelectableByMouse);
    val->setWordWrap(true);
    g->addWidget(val,row,1);
    return val;
}

QString PppTab::cache_dir() const
{
    return pppjob::absolute_dir(ppp.cache_dir);
}

QString PppTab::selected_name() const
{
    const DayInfo *d=selected_info();
    return d?d->name:QString();
}

bool PppTab::choose_day(const QString &name)
{
    for(int i=0;i<infos.size();i++)
        if(infos[i].name==name)
        {
            if(day_list->currentRow()!=i)day_list->setCurrentRow(i);
            if(QListWidgetItem *it=day_list->item(i))day_list->scrollToItem(it);
            return true;
        }
    return false;
}

const PppTab::DayInfo *PppTab::selected_info() const
{
    const int r=day_list?day_list->currentRow():-1;
    if((r<0)||(r>=infos.size()))return nullptr;
    return &infos[r];
}

void PppTab::save_settings()
{
    //(the tab edits only the station; everything else is the Settings
    //page's. The receiver's daily folder, or nothing, follows that folder
    //(the page's tick); any other is the station's own)
    QSettings st;
    pppjob::choose_station(st,ppp,station->text());
    if(station->text()!=ppp.station_dir)
    {
        station->blockSignals(true);
        station->setText(ppp.station_dir);
        station->blockSignals(false);
    }
}

void PppTab::reload_settings()
{
    QSettings st;
    ppp=pppjob::load_settings(st);
    //(the cache may be another: its moves aren't this one's)
    moved_refs.clear();
    if(station->text()!=ppp.station_dir)
    {
        station->blockSignals(true);
        station->setText(ppp.station_dir);
        station->blockSignals(false);
    }
    settings_summary->setText(pppjob::settings_summary(ppp));
    settings_summary->setToolTip(pppjob::settings_summary(ppp)+
                                 "\n"+pppjob::cache_line(ppp)+"\nChange them in Settings, PPP.");
    refresh_days();
    update_buttons();
    //(a day that's over, processed by itself (just ticked: now); then
    //automatic re-processing just ticked: the days already marked go now,
    //one at a time, not at the next hourly look)
    start_auto_process();
    start_auto_upgrade();
}

//(the daily files' epochs kept between starts, in the GUI's cache folder:
//each plain file's count by its size and time, so a start reads none of
//them again; a file that changed is counted again. Until 7 Dec every file
//was read in full at each start, +24 ms a file: a year's, +9 s)
static QString epoch_index_file()
{
    return QStandardPaths::writableLocation(QStandardPaths::CacheLocation)+"/ppp_epochs.json";
}

int PppTab::epochs_of(const QString &file,qint64 size)
{
    const auto it=epoch_cache.constFind(file);
    if(it!=epoch_cache.constEnd()&&it.value().first==size)return it.value().second;
    if(!epoch_index_loaded)
    {
        epoch_index_loaded=true;
        QFile f(epoch_index_file());
        if(f.open(QIODevice::ReadOnly))
        {
            const QJsonObject o=QJsonDocument::fromJson(f.readAll()).object().value("files").toObject();
            for(auto i=o.constBegin();i!=o.constEnd();++i)
            {
                const QJsonObject e=i.value().toObject();
                EpochEntry x;
                x.size=(qint64)e.value("size").toDouble();
                x.mtime=(qint64)e.value("mtime").toDouble();
                x.epochs=e.value("epochs").toInt(-1);
                epoch_index.insert(i.key(),x);
            }
        }
    }
    const QFileInfo fi(file);
    const QString key=fi.absoluteFilePath();
    const qint64 mtime=fi.lastModified().toMSecsSinceEpoch();
    const auto j=epoch_index.constFind(key);
    int n=-1;
    if((j!=epoch_index.constEnd())&&(j->size==size)&&(j->mtime==mtime))n=j->epochs;
    else
    {
        n=pppjob::count_epochs(file);
        epoch_index.insert(key,EpochEntry{size,mtime,n});
        epoch_index_dirty=true;
    }
    epoch_cache.insert(file,qMakePair(size,n));
    return n;
}

void PppTab::save_epoch_index()
{
    if(!epoch_index_dirty)return;
    epoch_index_dirty=false;
    QJsonObject files;
    for(auto i=epoch_index.constBegin();i!=epoch_index.constEnd();++i)
    {
        //(the files gone aren't kept)
        if(!QFileInfo::exists(i.key()))continue;
        files.insert(i.key(),QJsonObject{{"size",(double)i->size},{"mtime",(double)i->mtime},{"epochs",i->epochs}});
    }
    QDir().mkpath(QFileInfo(epoch_index_file()).absolutePath());
    QSaveFile f(epoch_index_file());
    if(!f.open(QIODevice::WriteOnly))return;
    f.write(QJsonDocument(QJsonObject{{"version",1},{"files",files}}).toJson(QJsonDocument::Compact));
    f.commit();
}

//(today's GPS day: the daily files are GPS days, which in New Zealand begin
//at 12:00 or 13:00 local time; UTC with GPS's 18 leap seconds is near enough)
static QDate gps_today()
{
    return QDateTime::currentDateTimeUtc().addSecs(18).date();
}

void PppTab::refresh_days()
{
    const QString keep=selected_name();
    const QString folder=pppjob::absolute_dir(station->text());
    const QString rdir=pppjob::results_dir(cache_dir());
    const QVector<pppjob::DayFile> fs=pppjob::day_files(folder);
    const QSet<QString> bias=bia_sets();
    QVector<DayInfo> v;
    for(const pppjob::DayFile &f:fs)
    {
        DayInfo d;
        d.name=f.name;
        d.interval=pppjob::interval_seconds(f.name);
        if(pppjob::day_of(f.name,d.day))
        {
            //(being written: by the GPS day, not the local date, which in New
            //Zealand is a day ahead of it for 12 or 13 hours a day)
            d.today=(d.day==gps_today());
            const pppjob::DayStatus s=pppjob::day_status(rdir,d.day);
            d.state=s.state;
            d.error=s.error;
            d.when=s.when;
            d.result=s.result;
            d.tier=(s.state==pppjob::DayState::Processed)?pppjob::set_tier(s.result.set)
                                                          :pppjob::Tier::None;
            //(the file's own epochs when it can be read (a plain .rnx);
            //else the result's, for a gzipped day, when it has been processed)
            const int from_file=epochs_of(QDir(folder).filePath(f.name),f.bytes);
            d.epochs=(from_file>0)?from_file
                :((s.state==pppjob::DayState::Processed&&s.result.n_epochs>0)?(int)s.result.n_epochs:-1);
            d.hours=pppjob::hours_used(d.epochs,d.interval);
            //(the data's last epoch: the file's own last line (a plain .rnx),
            //else the result's (a gzipped day), else the day's end; and
            //whether the result's near-real-time run observes it, its first
            //24 hours reaching it)
            {
                const QString path=QDir(folder).filePath(f.name);
                const auto lc=last_epoch_cache.constFind(path);
                if((lc!=last_epoch_cache.constEnd())&&(lc.value().first==f.bytes))d.data_end=lc.value().second;
                else
                {
                    d.data_end=pppjob::rinex_last_epoch(path);
                    last_epoch_cache.insert(path,qMakePair(f.bytes,d.data_end));
                }
            }
            d.file_end=d.data_end;
            //(a gzipped day's: the file's last epoch as the run read it, before
            //a near-real-time run's cut (the result's last epoch is the cut's,
            //which the run would always observe, and the day would never be
            //processed again))
            if(!d.data_end.isValid())d.data_end=s.result.data_last_epoch;
            if(!d.data_end.isValid())d.data_end=s.result.last_epoch;
            if(!d.data_end.isValid())d.data_end=QDateTime(d.day.addDays(1),QTime(0,0),Qt::UTC);
            d.fully_observed=(d.tier!=pppjob::Tier::Nrt)||pppjob::run_observes(s.result.sp3,d.data_end);
            //(what the best result was made without: the antenna file, the
            //GPT3 grid, the ERP, or code biases its set's sources have)
            if(s.state==pppjob::DayState::Processed)
                d.missing=pppseries::missing_parts(s.result,bias.contains(s.result.set));
            //(all of its results, the best first by quality; and too little
            //data to process: the file's own hours (unknown for a gzipped
            //day: not judged))
            d.results=pppjob::day_results(rdir,d.day,d.interval,ppp.predicted_hours);
            d.too_little=(d.hours>=0)&&(d.hours<pppjob::min_ppp_hours);
            //(the products of results deleted from the Result list, those
            //not on disk again)
            d.deleted=pppdelete::still_deleted(pppdelete::deleted_runs(d.day),d.results);
        }
        v.push_back(d);
    }
    infos=v;
    save_epoch_index();

    //(the list filled again: the current row's passing changes aren't the
    //user's, until the day is chosen again below)
    days_rebuilding=true;
    day_list->clear();
    int widest=0;
    for(int i=0;i<infos.size();i++)
    {
        const DayInfo &d=infos[i];
        //(the UTC day and its GPS day's number: "Sun 6 Dec 2026 UTC (GPS day
        //340)". Until 9 Dec 2026 "Sun 6 Dec 2026, day 340", which the user
        //read as New Zealand's day)
        const QString main=d.day.isValid()?pppjob::day_name(d.day):d.name;
        //(the second line: the data, then its state on disk)
        QString sub;
        if(!d.day.isValid())sub="no day in the name";
        else if(d.hours>=0)sub=QString("%1 h").arg(d.hours,0,'f',1);
        else if(d.epochs>0)sub=QString("%1 epochs").arg(d.epochs);
        else sub="hours unknown";
        if(d.today)sub+=" · being written";
        //(the best result by quality, as the Result panel marks it; a day
        //being written has only a provisional one: near-real-time products
        //lag a few hours)
        const pppjob::DayResult *best=d.results.isEmpty()?nullptr:&d.results[0];
        //(10 Dec 2026, the user: a line a fact, "18.5 h · processed 06:51
        //UTC", then the products and the hours they used, "Preliminary, 18.1 h
        //used", so a narrow column doesn't split one fact over two lines)
        QString used;
        const QString set_name=best?(best->result.set.isEmpty()?QString("products not said"):pppjob::set_tier_name(best->result.set)):QString();
        if(d.too_little)
        {
            sub=QString("too little data%1: %2 h").arg(d.today?QString(" so far"):QString()).arg(d.hours,0,'f',1)+
                (d.today?QString(" · being written"):QString())+
                (best?QString(" · processed"):QString(" · not processed"));
            used=set_name;
        }
        else if(best)
        {
            sub+=QString(" · %1 %2").arg(d.today?QString("processed so far"):QString("processed"),
                                         best->written.isValid()?TimeShown::when(best->written):QString("yes"));
            used=set_name+((best->hours>=0)?QString(", %1 h used").arg(best->hours,0,'f',1):QString());
        }
        else if(d.state==pppjob::DayState::Failed)
            sub+=" · failed (the result file can't be used)";
        else sub+=" · not yet";
        //(a better tier the background check found, until its run lands: "rapid
        //now out" or "final now out" in the day's outlook; a mark the best
        //result has caught up with is gone)
        pppjob::Tier found=pppjob::Tier::None;
        const auto mi=upgrade_marks.constFind(d.name);
        if(mi!=upgrade_marks.constEnd())
        {
            if(pppjob::tier_is_better(mi.value(),d.tier))found=mi.value();
            else upgrade_marks.remove(d.name);
        }
        //(a better tier partly out, while it is better than the result's)
        pppjob::PartlyOut partly;
        const auto pi=partly_marks.constFind(d.name);
        if(pi!=partly_marks.constEnd())
        {
            if(pppjob::tier_is_better(pi.value().tier,d.tier))partly=pi.value();
            else partly_marks.remove(d.name);
        }
        //(the fully observed run's mark lasts while the result's run doesn't
        //observe all of the data)
        bool full_out=false;
        if(full_marks.contains(d.name))
        {
            if((d.tier==pppjob::Tier::Nrt)&&!d.fully_observed)full_out=true;
            else full_marks.remove(d.name);
        }
        const bool mark=(found!=pppjob::Tier::None)||full_out;
        infos[i].found=found;
        infos[i].full_out=full_out;
        //(one line when the list is wide enough, else broken between its
        //phrases (phrasewrap.h): the data, its state, the products)
        QString text=main+"\n"+sub;
        if(!used.isEmpty())text+=" · "+used;
        //(the upgrades still due for the day's products, under its status:
        //"rapid due about 9 Dec UTC", then "final due about 20 Dec UTC" on a
        //line of its own (10 Dec 2026))
        const QString outlook=(d.state==pppjob::DayState::Processed)
            ?pppjob::day_outlook(d.result.set,d.day,found,full_out,partly,QDateTime::currentDateTimeUtc().date())
            :QString();
        if(!outlook.isEmpty())
        {
            //(split at "; " outside brackets only: "rapid partly out (its
            //clocks not yet; checked 08:52 UTC)" is one fact)
            QStringList op;
            {
                int depth=0,from=0;
                for(int k=0;k<outlook.size();k++)
                {
                    const QChar c=outlook[k];
                    if(c=='(')depth++;
                    else if((c==')')&&(depth>0))depth--;
                    else if((depth==0)&&(c==';')&&(k+1<outlook.size())&&(outlook[k+1]==' '))
                    {
                        op<<outlook.mid(from,k-from);
                        from=k+2;
                        k++;
                    }
                }
                op<<outlook.mid(from);
            }
            text+="\n"+QStringList(op.mid(0,2)).join("; ");
            for(int k=2;k<op.size();k++)text+="\n"+op[k];
        }
        //(and what it was made without: processed again by itself for it
        //(Settings, PPP: Process again automatically), else Process)
        if(!d.missing.isEmpty())text+="\nmade without "+d.missing.join(", ");
        QListWidgetItem *it=new QListWidgetItem(
            (d.state==pppjob::DayState::Processed?QString("✓ "):
             (d.state==pppjob::DayState::Failed?QString("✗ "):QString()))+
            text,day_list);
        it->setData(Qt::UserRole,i);
        widest=qMax(widest,phrasewrap::widest_phrase(it->text(),QFontMetrics(day_list->font())));
        //(results deleted from the Result list: the automatic processing
        //runs the day only with newer products than theirs)
        const bool held=deleted_hold(infos[i]);
        it->setToolTip(d.name+
            (d.day.isValid()?"\n"+pppjob::day_tip():QString())+
            (d.state==pppjob::DayState::Failed?QString("\n"+d.error):QString())+
            (mark?QString((ppp.auto_upgrade&&!held)
                          ?"\nbetter products are out: the day is processed again by itself (Settings > PPP)"
                          :(held?"\nbetter products are out, but none newer than a result you deleted: press Process "
                                 "to use them"
                                :"\nbetter products are out: press Process to use them"))
                 :QString())+
            (d.deleted.isEmpty()?QString()
                :QString("\n%1 deleted %2 remembered: not processed by itself with %3 products%4")
                    .arg(d.deleted.size()).arg(d.deleted.size()==1?QString("result"):QString("results"))
                    .arg(d.deleted.size()==1?QString("its"):QString("their"))
                    .arg(held?QString(" (none newer out yet)"):QString(", only newer ones"))));
        //(the theme's link colour: it reads on light and dark lists)
        if(mark)it->setForeground(day_list->palette().color(QPalette::Link));
    }
    //(at least as wide as its widest phrase, so dragging the divider never
    //cuts one short: the lines only wrap between phrases (phrasewrap.h))
    {
        const QStyle *st=day_list->style();
        const int around=2*day_list->frameWidth()+st->pixelMetric(QStyle::PM_ScrollBarExtent,nullptr,day_list)+
                         2*(st->pixelMetric(QStyle::PM_FocusFrameHMargin,nullptr,day_list)+1)+2*day_list->spacing()+8;
        day_list->setMinimumWidth(qMax(120,widest+around));
    }
    int select_row=-1;
    for(int i=0;i<infos.size();i++)
    {
        if(!keep.isEmpty()&&infos[i].name==keep){select_row=i;break;}
        if(select_row<0&&last_day.isValid()&&infos[i].day==last_day)select_row=i;
    }
    if(select_row<0&&!infos.isEmpty())select_row=0;
    days_rebuilding=false;
    if(select_row>=0)day_list->setCurrentRow(select_row);
    else day_selected();
    if(fs.isEmpty())
    {
        days_hint->setText(folder.isEmpty()?QString("Choose the folder of the daily RINEX files.")
            :QString("No .rnx or .rnx.gz files in %1.").arg(folder));
        days_hint->setVisible(true);
    }
    else days_hint->setVisible(false);
    //(the receiver's daily files off: said, with Turn them on...)
    if(daily_note)daily_note->refresh(fs.isEmpty());
    //(the time series: the processed days as the list has them)
    if(series)
    {
        QVector<pppseries::Input> in;
        for(const DayInfo &d:infos)
        {
            if((d.state!=pppjob::DayState::Processed)||!d.day.isValid())continue;
            pppseries::Input x;
            x.name=d.name;
            x.day=d.day;
            x.result=d.result;
            x.interval=d.interval;
            x.today=d.today;
            x.file_end=d.file_end;
            x.found=d.found;
            x.full_out=d.full_out;
            x.utc_date=QDateTime::currentDateTimeUtc().date();
            x.has_bia=bias.contains(d.result.set);
            in.push_back(x);
        }
        series->set_product_set(ppp.set);
        series->set_days(in,ppp.auto_upgrade&&(ppp.set=="auto"));
        const DayInfo *sel=selected_info();
        series->select_day(sel?sel->day:QDate());
    }
}

void PppTab::day_selected()
{
    if(days_rebuilding)return;
    const DayInfo *d=selected_info();
    process_b->setText((d&&d->day.isValid())?QString("Process "+pppjob::day_short(d->day,false,true))
                                            :QString("Process"));
    //(another day chosen after a run ended: its box has said its piece and
    //goes; a failed run's comes back when its day is chosen
    //again, so why it failed isn't lost)
    if(!proc.active()&&run_box_on&&(!d||(d->name!=run_box_name))&&(run_end!=RunEnd::Failed))run_box_on=false;
    if(series)series->select_day(d?d->day:QDate());
    show_selected_result();
    update_buttons();
    update_run_box();
}

void PppTab::update_run_box()
{
    if(!run_box)return;
    const DayInfo *d=selected_info();
    const bool show=proc.active()||(run_box_on&&d&&(d->name==run_box_name));
    //(its title the day the run is for: "Run: Wed 9 Dec 2026 UTC (GPS day
    //343)"; one the app started says so, "Automatic run: ...": the user, 29
    //Dec, took one for what choosing a day in the table had started)
    const QString run_word=run_automatic?QString("Automatic run"):QString("Run");
    QDate day;
    const QString title=(!run_box_name.isEmpty()&&pppjob::day_of(run_box_name,day)&&day.isValid())
        ?run_word+": "+pppjob::day_name(day):(run_box_name.isEmpty()?run_word:run_word+": "+run_box_name);
    if(run_box->title()!=title)run_box->setTitle(title);
    if(run_box->isHidden()==!show)return;
    run_box->setVisible(show);
    //(it's at the panel's top: in view as it appears)
    if(show&&panel_scroll)panel_scroll->verticalScrollBar()->setValue(0);
}

void PppTab::run_could_not_start(const QString &day_name,const QString &why)
{
    run_box_on=true;
    run_box_name=day_name;
    run_automatic=false;
    run_end=RunEnd::Failed;
    run_end_why=why;
    run_end_at=QDateTime::currentDateTimeUtc();
    run_kept=false;
    reset_steps();
    note(why);
    update_run_state();
}

void PppTab::update_buttons()
{
    const bool running=proc.active();
    process_b->setEnabled(!running&&(selected_info()!=nullptr));
    if(stop_b)stop_b->setEnabled(running&&!stop_asked);
    map_b->setEnabled(have_result);
    point_b->setEnabled(have_result);
}

void PppTab::update_run_state()
{
    if(proc.active())
    {
        //(the step it is at and how long it has run; then why it runs by
        //itself, or why it computes, as gnss_ppp says: "the observations have
        //grown since the result of ...", "a newer run: ...")
        QString t=stop_asked?QString("Stopping"):step_now();
        t+=QString(" · %1 s").arg(proc.age(),0,'f',0);
        if(!stop_asked)
        {
            if(!auto_day.isEmpty())
                t+="\nStarted by the app: "+(auto_full?QString("the fully observed run is out")
                                             :pppseries::why_text(auto_why,auto_tier))+".";
            else if(!auto_new_day.isEmpty())t+="\nStarted by the app: its GPS day is over.";
            else if(!run_why.isEmpty())t+="\nComputing: "+run_why+".";
        }
        run_state->setTextFormat(Qt::PlainText);
        run_state->setText(t);
        run_state->setToolTip(QString("gnss_ppp, process %1").arg(proc.pid()));
        int done=0;
        for(const StepRow *x:step_rows)done+=((x->state!=StepRow::State::Pending)&&(x->state!=StepRow::State::Busy));
        run_bar->setRange(0,step_rows.size());
        run_bar->setValue(done);
    }
    else if(run_kept)
    {
        //(the last run kept its day's result: said until the next run, with
        //the way to compute it anyway)
        QDate day;
        pppjob::day_of(run_name,day);
        const QString of=day.isValid()?pppjob::day_short(day):run_name;
        const QString since=kept_when.isValid()?"since its result of "+TimeShown::date_time(kept_when,false)
                                               :QString("since its result was made");
        run_state->setTextFormat(Qt::RichText);
        run_state->setText(QString("Nothing has changed for %1 %2: kept, not computed again. "
                                   "<a href=\"again\">Process again anyway</a>")
            .arg(of.toHtmlEscaped(),since.toHtmlEscaped()));
        run_state->setToolTip(QString("The same data, products and settings as the result %1.")
                              .arg(QDir::toNativeSeparators(kept_path)));
    }
    else if(run_box_on&&(run_end!=RunEnd::Going))
    {
        //(what the run did, said on its day after it ended)
        const QString at=run_end_at.isValid()?TimeShown::when(run_end_at):QString();
        QString t;
        if(run_end==RunEnd::Wrote)t=QString("Finished at %1: result written.").arg(at);
        else if(run_end==RunEnd::Stopped)t=QString("Stopped at %1 (Stop): no result was written.").arg(at);
        else t=QString("Failed at %1: %2. No result was written; Details says more.")
                 .arg(at,run_end_why.isEmpty()?QString("gnss_ppp ended without writing a result"):run_end_why);
        run_state->setTextFormat(Qt::PlainText);
        run_state->setText(t);
        run_state->setToolTip(QString());
    }
    else
    {
        run_state->setTextFormat(Qt::PlainText);
        run_state->setText("Not running.");
        run_state->setToolTip(QString());
    }
    run_bar->setVisible(proc.active());
    if(series)series->set_run(proc.active());
    update_run_box();
}

QString PppTab::step_now() const
{
    //(the newest step under way, with its download's bytes or its retry;
    //between two, the last one done)
    const StepRow *busy=nullptr,*last=nullptr;
    for(const StepRow *x:step_rows)
    {
        if((x->state==StepRow::State::Busy)&&(!busy||(x->order>busy->order)))busy=x;
        if((x->order>0)&&(!last||(x->order>last->order)))last=x;
    }
    const StepRow *x=busy?busy:last;
    if(!x)return "Starting";
    const QString d=x->detail->text();
    return (busy&&!d.isEmpty()&&(d!=StepRow::starting()))?x->name->text()+": "+d:x->name->text();
}

void PppTab::showEvent(QShowEvent *e)
{
    QWidget::showEvent(e);
    //(the folder and the results may have changed since it was last looked at)
    refresh_days();
    update_run_state();
}

void PppTab::show_new_output(bool all)
{
    QFile f(proc.log_file());
    if(!f.open(QIODevice::ReadOnly))return;
    if(all)
    {
        shown=0;
        log_pending.clear();
        log_edit->clear();
    }
    //(it's a new log, or the old one was moved away)
    if(shown>f.size()){shown=0;log_pending.clear();log_edit->clear();}
    const qint64 keep=512*1024;
    bool cut=false;
    if((shown==0)&&(f.size()>keep)){shown=f.size()-keep;cut=true;}
    if(shown>=f.size())return;
    if(!f.seek(shown))return;
    QByteArray b=f.read(keep);
    shown+=b.size();
    //(starting in the middle of a line: to its end)
    if(cut)
    {
        const int nl=b.indexOf('\n');
        if(nl>=0)b=b.mid(nl+1);
        else b.clear();
    }
    log_pending.append(b);
    int nl=0;
    while((nl=log_pending.indexOf('\n'))>=0)
    {
        QByteArray raw=log_pending.left(nl);
        log_pending.remove(0,nl+1);
        if(raw.endsWith('\r'))raw.chop(1);
        handle_line(QString::fromUtf8(raw));
    }
}

void PppTab::note(const QString &text)
{
    log_edit->appendPlainText(text);
}

void PppTab::handle_line(const QString &line)
{
    if(line.startsWith("@step "))
    {
        pppjob::Step s;
        if(pppjob::parse_step(line,s))
        {
            apply_step(s);
            return;
        }
    }
    //(a busy server's human line says how long it waits; the tier's @step
    //doesn't carry it, so it is remembered for the next busy step)
    static const QRegularExpression retry_re("trying again in (\\d+)");
    const QRegularExpressionMatch rm=retry_re.match(line);
    if(rm.hasMatch())last_retry=rm.captured(1).toInt();
    log_edit->appendPlainText(line);
}

StepRow *PppTab::step_for(const QString &kind)
{
    for(StepRow *r:step_rows)if(r->kind==kind)return r;
    return nullptr;
}

void PppTab::reset_steps()
{
    step_seq=0;
    last_retry=-1;
    for(StepRow *r:step_rows)r->set(StepRow::State::Pending,QString());
}

void PppTab::apply_step(const pppjob::Step &s)
{
    //(what gnss_ppp found of the day's inputs, fetched and hashed: the same
    //as a result's, which it keeps (the steps after say so: the day isn't
    //read or solved), or why it computes)
    if(s.kind=="inputs")
    {
        if(s.unchanged==1)
        {
            run_kept=true;
            kept_path=s.path;
            kept_when=s.when;
            run_why.clear();
            for(StepRow *r:step_rows)
            {
                if((r->kind=="read")||(r->kind=="solve")||(r->kind=="ar")||(r->kind=="datum"))
                    r->set(StepRow::State::Cached,"not needed: nothing has changed");
                else if(r->kind=="write")
                {
                    r->set(StepRow::State::Ok,"kept: "+QFileInfo(s.path).fileName()+", not computed again");
                    r->detail->setToolTip(QDir::toNativeSeparators(s.path));
                }
            }
        }
        else if(s.unchanged==0)run_why=s.note;
        update_run_state();
        return;
    }
    StepRow *row=step_for(s.kind);
    if(!row)return;
    row->order=++step_seq;
    if(s.state=="begin")
    {
        row->set_busy(StepRow::starting(),-1);
        return;
    }
    if(s.state=="busy")
    {
        const int retry=(s.retry>=0)?s.retry:last_retry;
        row->set_busy("no answer yet",retry);
        last_retry=-1;
        return;
    }
    if(s.state=="cached")
    {
        row->set(StepRow::State::Cached,"in the cache");
        return;
    }
    if(s.state=="ok")
    {
        QString t="done";
        if(s.kind=="tier")t=pppjob::tier_step_text(s.set,s.run,s.upgraded,s.notout,s.due,s.incomplete,s.missing,s.unreachable);
        else if(s.kind=="read")
        {
            t=(s.epochs>0)?QString("%1 epochs").arg(s.epochs):"read";
            //(a near-real-time run's predicted part left out, said)
            if(!s.note.isEmpty())t+="; "+s.note;
        }
        else if(s.kind=="solve")
        {
            t="solved";
            if(std::isfinite(s.sigma0))t+=QString(", sigma0 %1").arg(s.sigma0,0,'f',3);
            if(s.iterations>=0)t+=QString(", %1 it.").arg(s.iterations);
        }
        else if(s.kind=="write")t=s.path.isEmpty()?QString("written"):QFileInfo(s.path).fileName();
        else if(s.kind=="atx"||s.kind=="gpt3")t="got it";
        else if(s.kind=="datum")
        {
            //(the default datum the result is shown in, and the height; gnss_ppp's
            //"NZGD2000 (why no NZVD2016)" says why there's no height)
            const QString why=(s.note.startsWith("NZGD2000 (")&&s.note.endsWith(")"))?s.note.mid(10,s.note.size()-11):QString();
            t="shown in "+MapDatum::shared()->default_name()+"; "+(why.isEmpty()?QString("height above sea level NZVD2016"):why);
        }
        //(fixed with the counts, or float and why, in gnss_ppp's words)
        else if(s.kind=="ar")t=s.note.isEmpty()?QString("done"):s.note;
        else if(downloads(s.kind))t="downloaded";
        row->set(StepRow::State::Ok,t);
        //(the file's full path, when there is one)
        if(s.kind=="write"&&!s.path.isEmpty())row->detail->setToolTip(s.path);
        //(the products in plain words and the marker file, beside an upgrade's
        //sentence)
        if(s.kind=="tier")
            row->detail->setToolTip(pppjob::product_label(s.set,s.run)+(s.run.isEmpty()?QString():"\n"+s.run));
        return;
    }
    //(missing)
    QString t="not available";
    if(s.kind=="tier")t="none out for this day";
    else if(s.kind=="SP3"||s.kind=="CLK")t="not available (the run stops)";
    else if(s.kind=="ERP"||s.kind=="BIA")t="not available (continuing without it)";
    else if(s.kind=="atx"||s.kind=="gpt3")t="not available (left out)";
    else if(s.kind=="read")t=s.note.isEmpty()?QString("nothing usable in the file"):s.note;
    else if(s.kind=="solve")t="the adjustment failed"+(s.note.isEmpty()?QString():": "+s.note);
    else if(s.kind=="datum")
    {
        //(outside New Zealand, or LINZ's files not to be had: missing only
        //when the default is New Zealand's own datum)
        const MapDatum *md=MapDatum::shared();
        const MapDatum::Display disp=md->display();
        t="shown in "+md->default_name()+(s.note.isEmpty()?QString():"; "+s.note);
        if((disp!=MapDatum::ShowNzgd2000)&&(disp!=MapDatum::ShowNztm2000))
        {
            row->set(StepRow::State::Ok,t);
            return;
        }
    }
    row->set(StepRow::State::Missing,t);
}

void PppTab::process()
{
    if(proc.active())
    {
        note(QString("gnss_ppp is already running (process %1)").arg(proc.pid()));
        return;
    }
    const DayInfo *d=selected_info();
    if(!d)
    {
        note("choose a day first");
        return;
    }
    //(too little data: said here, rather than gnss_ppp failing with "no
    //usable dual-band observations" in Details)
    if(d->too_little)
    {
        const QString why=QString("%1 has too little data to process: %2 h%3. PPP needs at least %4 h of dual-band "
                                  "data to converge%5.")
            .arg(d->day.isValid()?pppjob::day_name(d->day):d->name).arg(d->hours,0,'f',1)
            .arg(d->today?QString(" so far"):QString()).arg(pppjob::min_ppp_hours,0,'f',1)
            .arg(d->today?QString("; the day is still being written: try again when it has more"):QString());
        note(why);
        res_day_note->setText(why);
        res_day_note->setVisible(true);
        run_state->setText("Not run: too little data.");
        return;
    }
    //(the user's own run after a Stop: the automatic re-processing is let go
    //again when it ends)
    auto_hold_ms=0;
    QSettings().remove("ppp_auto/hold_until");
    start_run(*d);
}

void PppTab::process_again()
{
    if(proc.active())
    {
        note(QString("gnss_ppp is already running (process %1)").arg(proc.pid()));
        return;
    }
    //(the day the run kept, chosen or not)
    for(const DayInfo &d:infos)
        if(d.name==run_name)
        {
            auto_hold_ms=0;
            QSettings().remove("ppp_auto/hold_until");
            start_run(d,false,true);
            return;
        }
    note(QString("%1 isn't in the folder any more: nothing to process again").arg(run_name));
}

//(Stop: gnss_ppp and everything it started (its curl, which ending gnss_ppp
//alone leaves downloading) ended; not gone in 5 s, killed. A run taken over
//after a restart too. The automatic re-processing starts no run for an
//hour, then at a look for products, so a run stopped, automatic or not,
//isn't followed by one at once)
void PppTab::stop_run()
{
    if(!proc.running())return;
    const qint64 pid=proc.pid();
    stop_asked=true;
    //(kept in the settings too: a restart of the GUI doesn't start it again)
    auto_hold_ms=QDateTime::currentMSecsSinceEpoch()+check_interval_s*1000;
    QSettings().setValue("ppp_auto/hold_until",auto_hold_ms);
    note(QString("stopping gnss_ppp (process %1) and its downloads").arg(pid));
    proc.terminate_tree();
    QTimer::singleShot(5000,this,[this,pid]
    {
        if(proc.running()&&(proc.pid()==pid))
        {
            note(QString("gnss_ppp (process %1) hasn't stopped: killed").arg(pid));
            proc.kill_tree();
        }
    });
    update_run_state();
    update_buttons();
}

//(the run for a day, the normal one or a background upgrade's (AUTOMATIC);
//false when one couldn't start)
bool PppTab::start_run(const DayInfo &day,bool automatic,bool force)
{
    //(a look for better products going now would share the cache with the
    //run: it stops, and looks again when the run ends)
    if(check_active||check_proc)
    {
        check_pending=qMax(check_pending,check_network?2:1);
        stop_product_check();
    }
    if(!automatic)
    {
        auto_day.clear();
        auto_full=false;
        auto_why=pppseries::Why::None;
        auto_new_day.clear();
    }
    const QString program=pppjob::find_program();
    if(program.isEmpty())
    {
        const QString why="gnss_ppp wasn't found: put it beside jgnss, on the PATH, or in src/build";
        if(automatic)note(why);
        else run_could_not_start(day.name,why);
        return false;
    }
    const QString cache_abs=cache_dir();
    if(cache_abs.isEmpty())
    {
        const QString why="choose the products' cache folder in Settings > PPP first";
        if(automatic)note(why);
        else run_could_not_start(day.name,why);
        return false;
    }
    const QString obs=QDir(pppjob::absolute_dir(station->text())).filePath(day.name);
    const QString out=pppjob::results_dir(cache_abs);
    const QString sources=pppjob::sources_file(cache_abs);
    const bool have_sources=QFileInfo::exists(sources);
    //(automatic signals read the day's own RINEX header)
    const pppjob::SignalFlags sig=pppjob::signals_for(obs,ppp.signals_mode);
    const QStringList args=pppjob::run_args(obs,cache_abs,out,ppp.set,sig.l5,sig.bds,
                                            have_sources?sources:QString(),ppp.cache_only,
                                            ppp.antenna,ppp.arp_height,ppp.mask,
                                            ppp.keep_superseded,ppp.ar=="auto",ppp.predicted_hours,force);
    //(what gnss_ppp says of the inputs comes with its steps)
    run_name=day.name;
    run_kept=false;
    kept_when=QDateTime();
    kept_path.clear();
    run_why.clear();
    last_out=out;
    last_day=day.day;
    last_interval=day.interval;
    {
        QSettings s;
        s.setValue("ppp_run/out",last_out);
        s.setValue("ppp_run/day",last_day.isValid()?last_day.toString(Qt::ISODate):QString());
        s.setValue("ppp_run/interval",last_interval);
        s.setValue("ppp_run/name",run_name);
        s.remove("ppp_run/next");
    }
    reset_steps();
    //(the result shown is the run's day's only when that day is the one
    //chosen: an automatic run of another day leaves the user's view alone)
    const DayInfo *sel=selected_info();
    if(sel&&(sel->name==day.name))
    {
        have_result=false;
        clear_result(QString("A run is going: the result of %1 will appear here when it ends.")
            .arg(day.day.isValid()?pppjob::day_short(day.day):day.name));
    }
    log_edit->clear();
    shown=0;
    log_pending.clear();
    QString err;
    if(!proc.start(program,args,QProcessEnvironment::systemEnvironment(),err,true))
    {
        if(automatic)note("can't start gnss_ppp: "+err);
        else run_could_not_start(day.name,"can't start gnss_ppp: "+err);
        update_buttons();
        return false;
    }
    //(its box shows it, whoever started it, titled with its day)
    run_box_on=true;
    run_box_name=day.name;
    run_automatic=automatic;
    run_end=RunEnd::Going;
    run_end_why.clear();
    run_end_at=QDateTime();
    if(automatic&&!auto_new_day.isEmpty())
        note(QString("processing %1 by itself: its GPS day is over (Settings > PPP: Process each day by itself)")
            .arg(day.day.isValid()?pppjob::day_name(day.day):day.name));
    else if(automatic)
    {
        //(why: a better tier, the fully observed run, or what it was made
        //without, named)
        QString why=pppseries::why_text(auto_why,auto_tier);
        if(((auto_why==pppseries::Why::Repair)||(auto_why==pppseries::Why::RepairFromCache))&&!day.missing.isEmpty())
            why+=" ("+day.missing.join(", ")+")";
        note(QString("processing %1 again by itself: %2 (Settings > PPP: Process again automatically)")
            .arg(day.day.isValid()?pppjob::day_name(day.day):day.name,why));
    }
    else if(force)
        note(QString("processing %1 again anyway: computed even if nothing has changed (gnss_ppp --force)")
            .arg(day.day.isValid()?pppjob::day_name(day.day):day.name));
    note(QString("started (process %1): %2").arg(proc.pid()).arg(ReceiverSettings::quoted(program,args)));
    //(the Map's PPP marker is the user's: only their own run clears it)
    if(!automatic)emit run_started();
    update_run_state();
    update_buttons();
    return true;
}

void PppTab::process_finished()
{
    show_new_output();
    const bool stopped=stop_asked;
    stop_asked=false;
    bool wrote=false;
    for(StepRow *r:step_rows)if((r->kind=="write")&&(r->state==StepRow::State::Ok))wrote=true;
    //(why a run that wrote nothing failed, in the log too: a step it
    //stopped at with its reason (no GPS, a diverged solution, a run that
    //covers none of the data))
    if(wrote&&last_day.isValid())run_failures.remove(last_day);
    if(!wrote&&!stopped)
        for(StepRow *r:step_rows)
            if((r->state==StepRow::State::Missing)&&((r->kind=="read")||(r->kind=="solve")))
            {
                const QString why=r->detail->text();
                note("gnss_ppp failed: "+why+". No result was written.");
                if(last_day.isValid())run_failures.insert(last_day,why);
            }
    if(!wrote)
        for(StepRow *r:step_rows)if(r->state==StepRow::State::Busy)
            r->set(StepRow::State::Missing,stopped?QString("stopped (Stop)"):QString("gnss_ppp stopped before this finished"));
    if(stopped)
        note(QString("gnss_ppp stopped. Nothing is processed by itself before %1 (days that are over, days to process again), "
                     "then at a look for products; Process starts a run now")
            .arg(TimeShown::when(QDateTime::fromMSecsSinceEpoch(auto_hold_ms,QTimeZone::utc()))));
    //(a run that kept the day's result: said plainly, with the way to
    //compute it anyway)
    if(stopped)run_kept=false;
    const bool kept=run_kept;
    run_why.clear();
    //(how it ended, for its box while its day is chosen: a failure's
    //reason is the step it stopped at, kept for the day's Result too)
    run_end_at=QDateTime::currentDateTimeUtc();
    run_end_why.clear();
    if(stopped)run_end=RunEnd::Stopped;
    else if(kept)run_end=RunEnd::Kept;
    else if(wrote)run_end=RunEnd::Wrote;
    else
    {
        run_end=RunEnd::Failed;
        StepRow *at=nullptr;
        for(StepRow *r:step_rows)
            if((r->state==StepRow::State::Missing)&&(!at||(r->order>at->order))&&
               ((r->kind=="tier")||(r->kind=="SP3")||(r->kind=="CLK")||(r->kind=="read")||(r->kind=="solve")||
                (r->kind=="write")))at=r;
        if(at)run_end_why=at->name->text()+": "+at->detail->text();
        else run_end_why="gnss_ppp ended without writing a result";
        //(the day's Result says it too when it has none: a reading or
        //solving step's words alone, as before)
        if(last_day.isValid()&&!(at&&((at->kind=="read")||(at->kind=="solve"))))run_failures.insert(last_day,run_end_why);
    }
    //(a run that didn't fail, ended while another day is chosen: nothing
    //to show it for)
    {
        const DayInfo *sel=selected_info();
        if((run_end!=RunEnd::Failed)&&(!sel||(sel->name!=run_box_name)))run_box_on=false;
    }
    if(kept)
    {
        QDate day;
        pppjob::day_of(run_name,day);
        note(QString("%1: nothing has changed %2 (the same observations, products and options), so that result is kept "
                     "and the day wasn't read or solved again. Process again anyway computes it all the same")
            .arg(day.isValid()?pppjob::day_short(day):run_name,
                 kept_when.isValid()?"since its result of "+TimeShown::date_time(kept_when,false)
                                    :QString("since its result was made")));
    }
    //(the day's status on disk changed, or the run failed. A mark the new
    //result has caught up with goes in refresh_days; a run that failed
    //keeps its day's mark)
    refresh_days();
    show_selected_result();
    //(the new result in the default datum, in the console too: its own lines
    //are ITRF2020 and NZGD2000 whatever the default. A kept one isn't new)
    if(wrote&&have_result&&!kept)
    {
        const MapDatum *md=MapDatum::shared();
        const pppseries::DayText dt=pppseries::day_text(pppseries::day_row(last_result,*md),*md);
        if(!dt.lat.isEmpty()&&(dt.lat!="-"))
            note(QString("in the default datum (Settings, Map), %1: %2 %3, height %4%5").arg(dt.heading,dt.lat,dt.lon,dt.height,
                 dt.msl.isEmpty()?QString():"; above sea level "+dt.msl));
    }
    //(an automatic run that didn't reach its tier (or, for the fully
    //observed run, a result observing all of the data) counts against the
    //day)
    if(!auto_day.isEmpty())
    {
        //(a repair's try was counted as it started)
        const bool counted=(auto_why==pppseries::Why::Upgrade)||(auto_why==pppseries::Why::FullyObserved);
        for(const DayInfo &d:infos)
        {
            if(!counted||(d.name!=auto_day))continue;
            if(auto_full)
            {
                if(!((d.tier==pppjob::Tier::Nrt)&&d.fully_observed)&&!pppjob::tier_is_better(d.tier,pppjob::Tier::Nrt))
                    auto_failures[auto_day+"|full"]++;
            }
            else if(!(d.tier==auto_tier||pppjob::tier_is_better(d.tier,auto_tier)))
                auto_failures[auto_day+"|"+pppjob::tier_word(auto_tier)]++;
        }
        auto_day.clear();
        auto_tier=pppjob::Tier::None;
        auto_full=false;
        auto_why=pppseries::Why::None;
    }
    //(a day processed by itself as its GPS day was over: done, whatever came
    //of it; its tries are counted as it starts)
    auto_new_day.clear();
    update_run_state();
    update_buttons();
    //(a look for better products that was due while the run went; else the
    //next day that's over, then the next day marked for processing again,
    //one at a time)
    if(check_pending)
    {
        const bool network=(check_pending==2);
        check_pending=0;
        start_product_check(network);
    }
    else
    {
        start_auto_process();
        start_auto_upgrade();
    }
    //(the run over, the day's results can be deleted again: the Delete key's
    //action follows at once, not at the next change of selection)
    update_result_actions();
}

//(the background product check: each processed day whose best result is
//on a near-real-time or rapid set is asked "a better tier out for this
//day?" one at a time, by gnss_ppp check with the run's own cache, set and
//sources. A better tier marks the day ("rapid now out", "final now out"),
//and with auto_upgrade on the marked days are processed again, one at a
//time, never during a run. Only the automatic set climbs tiers: with an
//explicit set the products are the user's choice and nothing is asked.
//Errors and slow servers leave the day as it was)
void PppTab::first_product_check()
{
    //(the network once an hour at most, across restarts: a look within the
    //hour is answered from the markers it fetched, so the marks are back
    //at once)
    if(network_check_due())start_product_check(true);
    else
    {
        start_product_check(false);
        schedule_network_check();
    }
}

bool PppTab::network_check_due() const
{
    const QDateTime last=QSettings().value("ppp_check/last").toDateTime();
    return !last.isValid()||(last.secsTo(QDateTime::currentDateTimeUtc())>=check_interval_s);
}

void PppTab::schedule_network_check()
{
    const QDateTime last=QSettings().value("ppp_check/last").toDateTime();
    qint64 wait_s=check_interval_s;
    if(last.isValid())
        wait_s=qBound<qint64>(60,check_interval_s-last.secsTo(QDateTime::currentDateTimeUtc()),check_interval_s);
    check_timer->start((int)(wait_s*1000));
}

void PppTab::start_product_check(bool network)
{
    //(the next network look is an hour on, whatever this one does)
    if(network)check_timer->start((int)(check_interval_s*1000));
    if(check_active||check_proc)return;
    //(only the automatic set has better tiers to look for; with the cache
    //only there are no downloads to look with, but what a day was made
    //without may be in the cache by now)
    if(ppp.set!="auto")return;
    if(network&&ppp.cache_only)
    {
        start_auto_upgrade();
        return;
    }
    if(cache_dir().isEmpty()||pppjob::find_program().isEmpty())return;
    //(a run fetches its own products: the look waits for it to end)
    if(proc.active())
    {
        check_pending=qMax(check_pending,network?2:1);
        return;
    }
    check_queue.clear();
    for(const DayInfo &d:infos)
    {
        if(!d.day.isValid())continue;
        //(a day whose results were all deleted from the Result list: asked
        //too, for the products a run of it would use now (deleted_hold))
        if(d.results.isEmpty()&&!d.deleted.isEmpty())
        {
            check_queue.push_back({d.name,d.day});
            continue;
        }
        if(d.state!=pppjob::DayState::Processed)continue;
        //(a final is as good as the products get; a set the tiers don't know
        //can't be compared, but a result that doesn't record its products at
        //all (an older build's) is asked about as a lesser one: any tier out
        //is better)
        const bool unrecorded=(d.tier==pppjob::Tier::None)&&d.result.set.trimmed().isEmpty();
        if((d.tier!=pppjob::Tier::Nrt)&&(d.tier!=pppjob::Tier::Rapid)&&!unrecorded)continue;
        check_queue.push_back({d.name,d.day});
    }
    if(check_queue.isEmpty())
    {
        //(nothing to ask about: the look's turn goes to the days processed by
        //themselves, then those to process again (what one was made without
        //now to be had: pppseries::pick_rerun's repairs))
        start_auto_process();
        start_auto_upgrade();
        return;
    }
    if(network)
    {
        QSettings st;
        st.setValue("ppp_check/last",QDateTime::currentDateTimeUtc());
    }
    check_network=network;
    check_active=true;
    run_next_check();
}

void PppTab::stop_product_check()
{
    check_queue.clear();
    check_active=false;
    if(check_kill)check_kill->stop();
    if(check_proc)
    {
        //(its answer isn't wanted: disconnected first, so killing it doesn't
        //come back as a finished check)
        QProcess *p=check_proc;
        check_proc=nullptr;
        p->disconnect(this);
        //(its curl too: killing gnss_ppp alone leaves it downloading)
        ReceiverProcess::end_tree(p->processId(),true);
        p->kill();
        p->waitForFinished(2000);
        p->deleteLater();
    }
}

void PppTab::run_next_check()
{
    if(check_queue.isEmpty())
    {
        check_active=false;
        start_auto_process();
        start_auto_upgrade();
        return;
    }
    const QPair<QString,QDate> next=check_queue.takeFirst();
    //(the day may have gone from the list since the check was queued)
    const DayInfo *d=nullptr;
    for(const DayInfo &x:infos)if(x.name==next.first){d=&x;break;}
    if(!d){run_next_check();return;}
    const QString program=pppjob::find_program();
    const QString cache_abs=cache_dir();
    if(program.isEmpty()||cache_abs.isEmpty())
    {
        check_queue.clear();
        check_active=false;
        return;
    }
    //(the same cache, set and sources as the day's run)
    const QString obs=QDir(pppjob::absolute_dir(station->text())).filePath(d->name);
    const QString sources=pppjob::sources_file(cache_abs);
    const QStringList args=pppjob::check_args(obs,cache_abs,ppp.set,
        QFileInfo::exists(sources)?sources:QString(),!check_network);
    check_name=d->name;
    check_expired=false;
    check_proc=new QProcess(this);
    check_proc->setProgram(program);
    check_proc->setArguments(args);
    check_proc->setWorkingDirectory(QDir::homePath());
    check_proc->setProcessChannelMode(QProcess::MergedChannels);
    check_proc->setStandardInputFile(QProcess::nullDevice());
#ifdef Q_OS_WIN
    //(no console window of its own, as for the receiver: a console program
    //started from this window program would show one)
    check_proc->setCreateProcessArgumentsModifier([](QProcess::CreateProcessArguments *a)
    {
        a->flags|=CREATE_NO_WINDOW;
        if(a->startupInfo&&(a->startupInfo->dwFlags&STARTF_USESTDHANDLES))a->startupInfo->hStdError=a->startupInfo->hStdOutput;
    });
#endif
    connect(check_proc,QOverload<int,QProcess::ExitStatus>::of(&QProcess::finished),
            this,[this]{check_finished();});
    connect(check_proc,&QProcess::errorOccurred,this,[this](QProcess::ProcessError e)
    {
        //(a process that never started doesn't finish)
        if(e==QProcess::FailedToStart)check_finished();
    });
    check_kill->start(check_timeout_ms);
    check_proc->start();
}

void PppTab::check_timeout()
{
    //(no answer in time: the day is left as it was, and the next is asked)
    check_expired=true;
    if(check_proc)
    {
        ReceiverProcess::end_tree(check_proc->processId(),true);
        check_proc->kill();
    }
}

void PppTab::check_finished()
{
    if(!check_proc)return;
    QProcess *p=check_proc;
    check_proc=nullptr;
    check_kill->stop();
    const QByteArray out=p->readAll();
    const bool expired=check_expired;
    p->deleteLater();
    if(!expired)
    {
        //(the one machine line; anything else is ignored)
        pppjob::CheckAnswer answer;
        bool valid=false;
        const QStringList lines=QString::fromUtf8(out).split('\n',Qt::SkipEmptyParts);
        for(const QString &line:lines)
            if(pppjob::parse_check(line,answer)){valid=true;break;}
        //(the products a run of the day would use now, kept for the deleted
        //results' rule; a day it holds or lets go now shown so)
        bool hold_changed=false;
        if(valid)
        {
            const DayInfo *d=nullptr;
            for(const DayInfo &x:infos)if(x.name==check_name){d=&x;break;}
            const bool before=d&&deleted_hold(*d);
            if(answer.available)check_answers.insert(check_name,answer);
            else check_answers.remove(check_name);
            hold_changed=d&&(deleted_hold(*d)!=before);
        }
        //(a better tier partly out (its marker, not all of its set): the
        //check judges it as the run does, not out)
        const bool dead=valid&&answer.partial.isEmpty()&&!answer.unreachable.isEmpty();
        const pppjob::Tier partly=valid?pppjob::set_tier(dead?answer.unreachable:answer.partial):pppjob::Tier::None;
        if(valid&&(answer.available||(partly!=pppjob::Tier::None)))
        {
            const pppjob::Tier found=answer.available?pppjob::set_tier(answer.set):pppjob::Tier::None;
            //(the day's best result now: it may have changed while the check ran)
            const DayInfo *d=nullptr;
            for(const DayInfo &x:infos)if(x.name==check_name){d=&x;break;}
            //(a day with no result (all of them deleted) gets no marks: only
            //Process each day by itself runs such a day)
            if(d&&((found!=pppjob::Tier::None)||(partly!=pppjob::Tier::None))&&
               (d->state==pppjob::DayState::Processed))
            {
                const pppjob::Tier current=(d->state==pppjob::DayState::Processed)
                    ?pppjob::set_tier(d->result.set):pppjob::Tier::None;
                const QString mark=pppjob::upgrade_mark(current,found);
                const pppjob::Tier old=upgrade_marks.value(check_name,pppjob::Tier::None);
                bool changed=false;
                //(the mark is the tier this look found out whole: one an
                //earlier look found that this one doesn't goes (a set taken
                //for out from its marker alone, or caught up with))
                if(!mark.isEmpty())
                {
                    if(found!=old)
                    {
                        upgrade_marks.insert(check_name,found);
                        changed=true;
                    }
                }
                else if(old!=pppjob::Tier::None)
                {
                    upgrade_marks.remove(check_name);
                    changed=true;
                }
                if(pppjob::tier_is_better(partly,current)&&pppjob::tier_is_better(partly,found))
                {
                    const pppjob::PartlyOut p{partly,answer.missing,
                                              dead?QDateTime::currentDateTimeUtc():answer.checked,dead};
                    if(partly_marks.value(check_name)!=p)
                    {
                        partly_marks.insert(check_name,p);
                        changed=true;
                    }
                }
                else if(partly_marks.remove(check_name))changed=true;
                //(the near-real-time set still: the day is processed again
                //once, when the run observing all of its data is out (its
                //first 24 hours reach the data's last epoch) and the day's
                //result is on an earlier run. Not for every hourly run: a
                //result already on such a run is never marked. Not for a
                //day still being written)
                if((found==pppjob::Tier::Nrt)&&(current==pppjob::Tier::Nrt)&&!d->today&&
                   !d->fully_observed&&pppjob::run_observes(answer.run,d->data_end)&&
                   (pppjob::run_start(answer.run)>pppjob::run_start(d->result.sp3))&&
                   (full_marks.value(check_name)!=answer.run))
                {
                    full_marks.insert(check_name,answer.run);
                    changed=true;
                }
                if(changed)
                {
                    refresh_days();
                    hold_changed=false;
                }
            }
        }
        if(hold_changed)refresh_days();
    }
    run_next_check();
}

void PppTab::start_auto_upgrade()
{
    //(the rules (pppseries::pick_rerun): Process again automatically on and
    //the Auto set, never during a run or a look, held for an hour after a
    //Stop (or until the user's Process); then the marked days, the best tier
    //found first and the newest day; a day whose fully observed near-real-
    //time run is out; a day made without something now in the cache; a
    //final day made without something, to fetch it again (hourly at most).
    //A day is tried auto_tries times a reason a session, then left to the
    //user)
    pppseries::RerunRules rules;
    rules.auto_upgrade=ppp.auto_upgrade;
    rules.auto_set=(ppp.set=="auto");
    rules.cache_only=ppp.cache_only;
    //(another jgnss window's run counts: they share the cache and results)
    rules.busy=proc.active()||proc.other_running()||check_active||(check_proc!=nullptr);
    rules.now_ms=QDateTime::currentMSecsSinceEpoch();
    rules.hold_until_ms=auto_hold_ms;
    rules.max_tries=auto_tries;
    rules.repair_every_ms=check_interval_s*1000;
    if(!pppseries::held(rules).isEmpty())return;
    QVector<pppseries::RerunDay> days;
    const QString cache=cache_dir();
    for(const DayInfo &d:infos)
    {
        pppseries::RerunDay x;
        x.name=d.name;
        x.day=d.day;
        //(too little data: never processed again by itself either)
        x.processed=(d.state==pppjob::DayState::Processed)&&!d.too_little;
        x.today=d.today;
        x.tier=d.tier;
        const auto it=upgrade_marks.constFind(d.name);
        x.found=(it!=upgrade_marks.constEnd())?it.value():pppjob::Tier::None;
        x.full_mark=full_marks.contains(d.name);
        x.fully_observed=d.fully_observed;
        x.missing=d.missing;
        x.missing_in_cache=pppseries::missing_in_cache(d.result,d.missing,cache);
        x.upgrade_failures=(x.found!=pppjob::Tier::None)?auto_failures.value(d.name+"|"+pppjob::tier_word(x.found),0):0;
        x.full_failures=auto_failures.value(d.name+"|full",0);
        x.repair_tries=repair_tries.value(d.name,0);
        x.last_repair_ms=repair_last_ms.value(d.name,0);
        x.old_sigma=pppjob::sigma_outdated(d.result);
        x.sigma_tries=sigma_tries.value(d.name,0);
        //(results the user deleted, and nothing newer than theirs to run it
        //with: left to Process)
        x.deleted_hold=deleted_hold(d);
        days.push_back(x);
    }
    rules.last_sigma_ms=sigma_last_ms;
    rules.sigma_every_ms=check_interval_s*1000;
    const pppseries::Rerun pick=pppseries::pick_rerun(days,rules);
    //(a day held so that would have gone now: said in the log, once a
    //session)
    {
        QVector<pppseries::RerunDay> free=days;
        bool any=false;
        for(pppseries::RerunDay &x:free)if(x.deleted_hold){x.deleted_hold=false;any=true;}
        const pppseries::Rerun would=any?pppseries::pick_rerun(free,rules):pppseries::Rerun();
        if((would.index>=0)&&days[would.index].deleted_hold&&((pick.index<0)||(pick.index!=would.index)))
            note_hold(infos[would.index],"processing "+QString(infos[would.index].day.isValid()
                ?pppjob::day_name(infos[would.index].day):infos[would.index].name)+" again ("+
                pppseries::why_text(would.why,would.tier)+")");
    }
    if(pick.index<0)return;
    //(the normal run, on the day it is for; the user's chosen day stays
    //chosen)
    const DayInfo d=infos[pick.index];
    auto_day=d.name;
    auto_why=pick.why;
    auto_full=(pick.why==pppseries::Why::FullyObserved);
    auto_tier=(pick.why==pppseries::Why::Upgrade)?pick.tier
             :(auto_full?pppjob::Tier::Nrt:pppjob::Tier::None);
    const bool repair=(pick.why==pppseries::Why::Repair)||(pick.why==pppseries::Why::RepairFromCache);
    //(a repair counts as it starts: a run that leaves the day as it was
    //can't be told from one that mended it until the day's read again)
    if(repair)
    {
        repair_tries[d.name]++;
        repair_last_ms[d.name]=rules.now_ms;
    }
    //(and a run for the day's own sigma: one an hour, whatever it does)
    const bool for_sigma=(pick.why==pppseries::Why::NewSigma);
    if(for_sigma)
    {
        sigma_tries[d.name]++;
        sigma_last_ms=rules.now_ms;
    }
    if(!start_run(d,true))
    {
        if(!repair&&!for_sigma)auto_failures[auto_day+(auto_full?QString("|full"):"|"+pppjob::tier_word(auto_tier))]++;
        auto_day.clear();
        auto_tier=pppjob::Tier::None;
        auto_full=false;
        auto_why=pppseries::Why::None;
    }
}

//(Settings, PPP's opt-in: a day with no result whose GPS day is over (a few
//minutes past midnight GPS time), processed by itself as Process would, the
//newest first, one at a time, never during a run or a product check;
//pppauto.h has the rules)
void PppTab::start_auto_process()
{
    if(!ppp.auto_process||proc.active()||proc.other_running()||check_active||check_proc)return;
    //(held for an hour after a Stop, or until the user's Process, as the
    //re-processing is: until 8 December a day that was over and Stopped
    //started again by itself within the minute, three times a session)
    if(QDateTime::currentMSecsSinceEpoch()<auto_hold_ms)return;
    //(HOLDS: a day whose results the user deleted, with nothing newer than
    //theirs to run it with, is left to Process)
    auto days=[this](bool holds=true)
    {
        QVector<pppauto::Day> v;
        for(const DayInfo &d:infos)
        {
            pppauto::Day x;
            x.name=d.name;
            x.day=d.day;
            x.processed=(d.state==pppjob::DayState::Processed);
            x.failed=(d.state==pppjob::DayState::Failed);
            x.too_little=d.too_little;
            x.deleted=holds&&deleted_hold(d);
            x.tries=auto_new_tries.value(d.name,0);
            v.push_back(x);
        }
        return v;
    };
    const QDateTime now=QDateTime::currentDateTimeUtc();
    if(pppauto::pick(days(),now)<0)
    {
        //(one held so that would have gone now: said in the log, once a session)
        const int j=pppauto::pick(days(false),now);
        if(j>=0)note_hold(infos[j],"processing "+(infos[j].day.isValid()?pppjob::day_name(infos[j].day):infos[j].name));
        return;
    }
    //(the folder and the results as they are now: a day may have been
    //processed meanwhile, or its file gone)
    refresh_days();
    const int i=pppauto::pick(days(),now);
    if(i<0)return;
    const DayInfo d=infos[i];
    auto_new_tries[d.name]++;
    auto_day.clear();
    auto_full=false;
    auto_why=pppseries::Why::None;
    auto_new_day=d.name;
    if(!start_run(d,true))auto_new_day.clear();
}

void PppTab::tick()
{
    show_new_output();
    update_run_state();
    update_buttons();
    //(the deletes follow a run's start and end, this window's or another's)
    update_result_actions();
    const qint64 now=QDateTime::currentMSecsSinceEpoch();
    for(StepRow *r:step_rows)r->update_countdown(now);
    poll_parts();
}

void PppTab::poll_parts()
{
    if(!proc.active())
    {
        last_parts.clear();
        return;
    }
    const QString root=cache_dir();
    if(root.isEmpty())return;
    QHash<QString,qint64> now;
    qint64 bytes=0;
    QDirIterator it(root,{"*.part","*.part.gz"},QDir::Files,QDirIterator::Subdirectories);
    while(it.hasNext())
    {
        it.next();
        const qint64 s=it.fileInfo().size();
        bytes+=s;
        now.insert(it.filePath(),s);
    }
    //(a part that has gone, its file in place: its size is the next
    //download's known total)
    for(auto p=last_parts.constBegin();p!=last_parts.constEnd();++p)
    {
        if(now.contains(p.key()))continue;
        QString target=p.key();
        target.chop(5);   // ".part" (of ".part.gz" leaves the .gz)
        const QFileInfo fi(target);
        if(fi.exists()&&(fi.size()>100))known_part_sizes.insert(QFileInfo(p.key()).fileName(),fi.size());
    }
    last_parts=now;
    if(now.isEmpty())return;
    //(the step being downloaded: the most recently begun one that downloads)
    StepRow *active=nullptr;
    for(StepRow *r:step_rows)
        if((r->state==StepRow::State::Busy)&&downloads(r->kind)&&(!active||(r->order>active->order)))active=r;
    if(!active)return;
    qint64 total=0;
    bool all=true;
    for(auto p=now.constBegin();p!=now.constEnd();++p)
    {
        const qint64 k=known_part_sizes.value(QFileInfo(p.key()).fileName(),-1);
        if(k<=0)all=false;
        else total+=k;
    }
    if(all&&(total<bytes))all=false;
    active->set_download(bytes,all?total:-1);
}

QWidget *PppTab::plot_widget() const
{
    return plot;
}

// ------------------------------------------------------- the table's columns
void PppTab::schedule_fit_table()
{
    if(fit_pending)return;
    fit_pending=true;
    QTimer::singleShot(0,this,[this]
    {
        fit_pending=false;
        fit_table();
    });
}

void PppTab::fit_table()
{
    if(!result_box||!result_box->layout())return;
    //(the columns as wide as their widest line when there's room for all
    //three, so no coordinate wraps; else they share what there is)
    const int w=result_box->layout()->contentsRect().width();
    const TableWidths t=table_widths();
    set_table_columns(w>=t.all,t);
}

PppTab::TableWidths PppTab::table_widths() const
{
    TableWidths w;
    if(!res_grid)return w;
    for(int i=0;i<res_grid->count();i++)
    {
        const QLabel *l=qobject_cast<QLabel*>(res_grid->itemAt(i)->widget());
        if(!l||l->isHidden())continue;
        int row=0,col=0,rows=0,cols=0;
        res_grid->getItemPosition(i,&row,&col,&rows,&cols);
        if((cols==1)&&(col>=0)&&(col<3))w.col[col]=qMax(w.col[col],one_line_width(l));
    }
    w.all=w.col[0]+w.col[1]+w.col[2]+2*qMax(0,res_grid->horizontalSpacing());
    return w;
}

void PppTab::set_table_columns(bool wide,const TableWidths &w)
{
    if(!res_grid)return;
    for(int c=0;c<3;c++)
    {
        const int m=wide?w.col[c]:0;
        if(res_grid->columnMinimumWidth(c)!=m)res_grid->setColumnMinimumWidth(c,m);
    }
}

// ------------------------------------------------------------------ result
void PppTab::show_selected_result()
{
    const DayInfo *d=selected_info();
    //(the best result comes back when a day is chosen again)
    shown_earlier_label.clear();
    fill_results(d);
    if(!d)
    {
        clear_result("Choose a day in the list.");
        return;
    }
    //(a run going for this day: its result replaces the old one when it ends)
    if(proc.active()&&last_day.isValid()&&(d->day==last_day))
    {
        clear_result(QString("A run is going for %1: its result will appear here when it ends.")
            .arg(pppjob::day_short(d->day)));
        return;
    }
    //(the best by quality, the list's first)
    if(!d->results.isEmpty())
    {
        earlier_list->blockSignals(true);
        earlier_list->setCurrentRow(0);
        earlier_list->blockSignals(false);
        //(the Result list's actions follow the choice, made without its signal)
        update_result_actions();
        render(d->results[0].result,d->results[0].path);
        return;
    }
    if(d->state==pppjob::DayState::Failed)
    {
        clear_result(QString("%1's result can't be used: %2").arg(d->day.isValid()?pppjob::day_short(d->day):d->name,d->error));
        return;
    }
    if(d->too_little)
    {
        clear_result(QString("Not processed: too little data (%1 h).").arg(d->hours,0,'f',1));
        return;
    }
    const auto fi=run_failures.constFind(d->day);
    if(d->day.isValid()&&(fi!=run_failures.constEnd()))
    {
        clear_result(QString("The last run for %1 failed: %2. No result was written.")
            .arg(pppjob::day_short(d->day),fi.value()));
        return;
    }
    clear_result(QString("%1 is not processed yet: press Process %2.")
        .arg(d->day.isValid()?pppjob::day_name(d->day):d->name,
             d->day.isValid()?pppjob::day_short(d->day,false,true):QString()));
}

QString PppTab::day_note(const DayInfo &d) const
{
    QStringList parts;
    const pppjob::DayResult *best=d.results.isEmpty()?nullptr:&d.results[0];
    if(d.too_little)
        parts<<QString("Too little data%1: %2 h. PPP needs at least %3 h of dual-band data to converge, so the day "
                       "isn't processed by itself%4.")
            .arg(d.today?QString(" so far"):QString()).arg(d.hours,0,'f',1).arg(pppjob::min_ppp_hours,0,'f',1)
            .arg(d.today?QString(" until it has more"):QString());
    if(d.today)
    {
        //(near-real-time products lag: a same-day result covers only the
        //hours the newest run observes; it's provisional, not the answer.
        //Its times UTC, as the day and the runs are)
        QString t=QString("%1 is still being written (it's today, in UTC%2). Preliminary products lag "
                          "a few hours, so a result made today covers only the data up to the time the newest run is "
                          "observed until")
            .arg(pppjob::day_name(d.day))
            .arg((d.hours>=0)?QString(": %1 h of data so far").arg(d.hours,0,'f',1):QString());
        if(best&&best->result.nrt_observed_until.isValid())
            t+=QString(" (here %1: %2 h used)").arg(TimeShown::time(best->result.nrt_observed_until,false))
                   .arg(best->hours,0,'f',1);
        else if(best&&(best->tier==pppjob::Tier::Nrt))
        {
            const QDateTime rs=pppjob::run_start(best->result.sp3);
            if(rs.isValid())t+=QString(" (here %1)").arg(TimeShown::time(rs.addSecs((qint64)pppjob::nrt_observed_hours*3600),false));
        }
        t+=". These results aren't the day's answer yet. ";
        if(ppp.auto_upgrade&&(ppp.set=="auto"))
            t+="The day is processed again automatically as newer runs and products come out (Settings, PPP: Process again automatically).";
        else if(ppp.auto_process)
            t+="It will be processed again automatically once its GPS day is over.";
        else
            t+="Process it again once the day is over, or turn on Settings, PPP: Process again automatically.";
        parts<<t;
    }
    if(best&&pppjob::result_too_short(*best))
        parts<<QString("Its best result is on only %1 h of data: too little for PPP to settle (at least %2 h), so it "
                       "can be metres out, however small its sigma.").arg(best->hours,0,'f',1).arg(pppjob::min_ppp_hours,0,'f',1);
    else if(best&&best->all_predicted)
        parts<<QString("Its best result is all on a preliminary run's predicted part (past the 24 hours the run is "
                       "observed for), so it is less sure than one on observed products: process the day again when a "
                       "newer run is out.");
    return parts.join("\n\n");
}

QString PppTab::deleted_line(const DayInfo &d,QString *tip,QString *more) const
{
    if(tip)tip->clear();
    if(more)more->clear();
    if(d.deleted.isEmpty())return QString();
    //(results deleted from the list: their products and the rule, in the
    //tooltip (until 9 Dec 2026 evening a paragraph of their own above the
    //results, four lines for six), and in the note "details" opens, a run a
    //line (10 Dec 2026))
    const bool hold=deleted_hold(d);
    QStringList l;
    for(const pppdelete::DeletedRun &r:d.deleted)l<<pppdelete::deleted_label(r);
    const QString rule=pppdelete::recreate_rule_text()+(hold?QString(" None newer is out yet."):QString());
    if(tip)*tip=QString("Deleted here: %1. %2").arg(l.join("; "),rule);
    if(more)*more=QString("Deleted here:\n· %1\n\n%2").arg(l.join("\n· "),rule);
    const int n=d.deleted.size();
    return QString("%1 deleted here; automatic runs won't remake %2%3")
        .arg((n==1)?QString("1 result"):QString("%1 results").arg(n),(n==1)?QString("it"):QString("them"),
             hold?QString(", and none newer is out yet"):QString());
}

void PppTab::set_deleted_open(bool open)
{
    deleted_open=open;
    QSettings().setValue("ppp_tab/deleted_open",open);
    apply_deleted_fold();
}

void PppTab::apply_deleted_fold()
{
    if(!deleted_row||!res_deleted||!res_deleted_more||!deleted_box||!deleted_fold)return;
    if(deleted_fold->isChecked()!=deleted_open)
    {
        deleted_fold->blockSignals(true);
        deleted_fold->setChecked(deleted_open);
        deleted_fold->blockSignals(false);
    }
    deleted_fold->setArrowType(deleted_open?Qt::DownArrow:Qt::RightArrow);
    const bool any=!deleted_base.isEmpty();
    //("3 results deleted here; automatic runs won't remake them"; open, the
    //note under it. No "(details)" link since 10 Dec 2026 evening: the
    //arrow says it)
    res_deleted->setText(any?deleted_base:QString());
    deleted_row->setVisible(any);
    res_deleted_more->setText(deleted_more);
    deleted_box->setVisible(any&&deleted_open&&!deleted_more.isEmpty());
}

void PppTab::fill_results(const DayInfo *d)
{
    if(!earlier_list)return;
    earlier_list->blockSignals(true);
    earlier_list->clear();
    best_head.clear();
    best_products.clear();
    best_tip.clear();
    if(!d||!d->day.isValid())
    {
        earlier_title->setText(d?QString("Results for %1").arg(d->name):QString("Results"));
        earlier_list->blockSignals(false);
        apply_results_fold();
        res_day_note->setVisible(false);
        deleted_base.clear();
        deleted_more.clear();
        apply_deleted_fold();
        return;
    }
    //(the UTC day and its GPS day's number, "Results for Sun 6 Dec 2026 UTC
    //(GPS day 340)": until 9 Dec 2026 "(day 340)", which the user read as New
    //Zealand's day beside a product run named in UTC)
    earlier_title->setText("Results for "+pppjob::day_name(d->day));
    earlier_title->setToolTip("click: all of the day's results, or only the best\n\n"+pppjob::day_tip()+"\n\n"+
                              pppjob::best_rule_text());
    //(each one's distance from the reference survey point, where the map
    //compares)
    SurveyPoint ref;
    const bool have_ref=points&&points->reference_point(ref);
    const MapDatum *md=MapDatum::shared();
    for(int i=0;i<d->results.size();i++)
    {
        const pppjob::DayResult &x=d->results[i];
        QString head;
        if(i==0)
        {
            if(d->today)head="★ Best so far (the day is still being written)";
            else head="★ Best";
        }
        //(its products with what the run covers, "Wuhan near-real-time, the 5
        //Dec 14:00 UTC run (observed until 6 Dec 14:00 UTC)", so a 5 Dec run
        //for 6 Dec reads plainly; the data's hours and their span, UTC)
        QString line=(head.isEmpty()?QString():head+": ")+pppjob::day_result_products(x)+"\n"+
                     pppjob::day_result_data(x)+"\n"+pppjob::day_result_solution(x);
        //(too little data to trust, said on its line: 8 Dec's 0.2 h was 3.6 m out)
        if(pppjob::result_too_short(x))line+=QString(" · too little data for PPP to settle (under %1 h)").arg(pppjob::min_ppp_hours,0,'f',1);
        if(have_ref)
        {
            const pppseries::RefOffset o=pppseries::compare_reference(pppseries::day_row(x.result,*md),ref,*md);
            //(split east, north and up, the user 9 Dec; the distance across kept)
            if(o.ok)line+=QString(" · %1 from %2 (%3 across)")
                              .arg(pppjob::reference_offsets_text(o.east,o.north,o.up),
                                   ref.name.isEmpty()?QString("the reference"):ref.name,dist(std::hypot(o.east,o.north)));
        }
        QListWidgetItem *it=new QListWidgetItem(line,earlier_list);
        it->setData(Qt::UserRole,i);
        const QString run_tip=x.result.set.isEmpty()?QString():pppjob::product_run_tip(x.result.set,x.result.sp3,d->day);
        const QString span_tip=pppjob::data_span_tip(x.result.first_epoch,x.result.last_epoch);
        it->setToolTip(x.path+"\n\n"+(span_tip.isEmpty()?QString():span_tip+"\n\n")+
                       (run_tip.isEmpty()?QString():run_tip+"\n\n")+pppjob::best_rule_text());
        if(i==0)
        {
            QFont f=it->font();
            f.setBold(true);
            it->setFont(f);
            //(folded, the heading's line: its products and run; its row
            //whole and its files in the tooltip)
            best_head=d->today?QString("★ Best so far"):QString("★ Best");
            best_products=pppjob::day_result_products(x);
            const QString files=files_used(x.result);
            best_tip=line+"\n\n"+(files.isEmpty()?QString():files+"\n\n")+it->toolTip();
        }
    }
    earlier_list->setCurrentRow(-1);
    earlier_list->blockSignals(false);
    //(folded or not, as tall as what's shown; the best's line or the count
    //beside the heading)
    apply_results_fold();
    const QString note=day_note(*d);
    res_day_note->setText(note);
    res_day_note->setVisible(!note.isEmpty());
    {
        QString tip;
        deleted_base=deleted_line(*d,&tip,&deleted_more);
        res_deleted->setToolTip(tip);
        apply_deleted_fold();
    }
    //(today's note says where the newest run is observed until: a product
    //time, on its GPS hour, said so)
    {
        QString pt=pppjob::product_time_note();
        pt[0]=pt[0].toUpper();
        res_day_note->setToolTip(d->today?pt:QString());
    }
    update_result_actions();
}

void PppTab::set_results_open(bool open)
{
    results_open=open;
    QSettings().setValue("ppp_tab/results_open",open);
    apply_results_fold();
}

void PppTab::apply_results_fold()
{
    if(!earlier_list||!earlier_title)return;
    if(earlier_title->isChecked()!=results_open)
    {
        earlier_title->blockSignals(true);
        earlier_title->setChecked(results_open);
        earlier_title->blockSignals(false);
    }
    earlier_title->setArrowType(results_open?Qt::DownArrow:Qt::RightArrow);
    //(folded: the best alone, the first row, and only it can be chosen; so
    //the Delete key and Delete result... act on it, what's shown)
    const int n=earlier_list->count();
    earlier_list->setSelectionMode(results_open?QAbstractItemView::ExtendedSelection:QAbstractItemView::SingleSelection);
    for(int i=0;i<n;i++)earlier_list->setRowHidden(i,!results_open&&(i>0));
    if(!results_open&&(n>0)&&(earlier_list->currentRow()>0))
        earlier_list->setCurrentRow(0);
    else if(!results_open&&(n>0)&&(earlier_list->selectedItems().size()>1))
    {
        earlier_list->blockSignals(true);
        earlier_list->clearSelection();
        earlier_list->setCurrentRow(0);
        earlier_list->blockSignals(false);
    }
    fit_results_list();
    //(folded, the list isn't shown (9 Dec 2026, the user): the panel below
    //is the best)
    earlier_list->setVisible(results_open&&(n>0));
    //(beside the heading: folded, which the best is, "★ Best of 2: Wuhan
    //near-real-time, the 8 Dec 00:00 UTC run (observed until 9 Dec 00:00
    //UTC)", and a click for the rest; unfolded, how many there are)
    heading_names_best=!results_open&&(n>0)&&!best_products.isEmpty();
    if(heading_names_best)
    {
        //(no "· click to show all" link since 10 Dec 2026 evening (the
        //user: "the arrow to expand it and hide it are enough"): the
        //heading's arrow does it)
        results_count->setText((best_head+((n>1)?QString(" of %1").arg(n):QString())+": "+best_products).toHtmlEscaped());
        results_count->setToolTip(best_tip);
        results_count->setVisible(true);
    }
    else if(n>1)
    {
        results_count->setText(QString("(all %1 results)").arg(n));
        results_count->setToolTip(QString());
        results_count->setVisible(true);
    }
    else
    {
        results_count->clear();
        results_count->setToolTip(QString());
        results_count->setVisible(false);
    }
    if(head_pair)head_pair->recheck();
    update_products_row();
    update_result_actions();
}

void PppTab::fit_results_list()
{
    //(as tall as the rows shown, up to six results' worth: no blank under
    //two. Each row as it wraps at the list's width: the view's own row
    //height is its lines unwrapped, so a row that wrapped to a fourth line
    //was cut off until 9 Dec 2026 evening)
    const int n=earlier_list->count();
    const int text_w=earlier_list->viewport()->width()-
                     2*(earlier_list->style()->pixelMetric(QStyle::PM_FocusFrameHMargin,nullptr,earlier_list)+1)-4;
    int h=2*earlier_list->frameWidth()+4,shown=0;
    for(int i=0;(i<n)&&(shown<6);i++)
        if(!earlier_list->isRowHidden(i))
        {
            const QListWidgetItem *it=earlier_list->item(i);
            const QFontMetrics fm(it->font());
            const int lines=it->text().count('\n')+1;
            int row=qMax(earlier_list->sizeHintForRow(i),lines*fm.lineSpacing()+4);
            if(text_w>50)
            {
                const int wrapped=fm.boundingRect(QRect(0,0,text_w,1<<20),Qt::TextWordWrap,
                                                  phrasewrap::glue(it->text())).height();
                row+=qMax(0,wrapped-lines*fm.lineSpacing());
            }
            h+=row;
            shown++;
        }
    earlier_list->setFixedHeight(h);
    fitted_list_w=earlier_list->width();
}

void PppTab::update_products_row()
{
    //(the heading names the best's run while folded: the row would say it
    //again. One that isn't the best, or none listed: the row says it)
    const bool named=heading_names_best&&shown_earlier_label.isEmpty();
    res_products_name->setVisible(!named);
    res_products->setVisible(!named);
    schedule_fit_table();
}

void PppTab::show_archived_result()
{
    update_result_actions();
    const QListWidgetItem *it=earlier_list?earlier_list->currentItem():nullptr;
    const DayInfo *d=selected_info();
    if(!it||!d)return;
    const int i=it->data(Qt::UserRole).toInt();
    if((i<0)||(i>=d->results.size()))return;
    //(the same panel; one that isn't the best says so, with its products)
    shown_earlier_label=(i==0)?QString():pppjob::day_result_products(d->results[i]);
    render(d->results[i].result,d->results[i].path);
}

void PppTab::clear_result(const QString &why)
{
    have_result=false;
    shown_earlier_label.clear();
    res_solution->setText(why);
    res_solution->setVisible(true);
    res_earlier->clear();
    res_earlier->setVisible(false);
    for(QLabel *l:{res_frame,res_lat,res_lon,res_height,res_sigma,res_data,res_products,res_ambiguities,
                   res_ref,res_sats,res_itrf_head,res_def_head,
                   res_def_lat,res_def_lon,res_def_height,res_msl,res_datum_note})l->clear();
    set_status(QString());
    res_datum_note->setVisible(false);
    for(QLabel *l:{res_frame,res_sigma,res_data,res_products,res_sats,res_sigma_name,res_def_head,res_itrf_head})
        l->setToolTip(QString());
    res_def_head->unsetCursor();
    res_itrf_head->unsetCursor();
    //(no rows of names with nothing beside them)
    res_table->setVisible(false);
    if(plot)plot->clear();
    update_products_row();
    map_b->setEnabled(false);
    point_b->setEnabled(false);
    schedule_fit_table();
}

void PppTab::set_status(const QString &text,const QString &tip)
{
    res_status->setText(text);
    res_status->setToolTip(tip);
    res_status->setVisible(!text.isEmpty());
    if(foot_pair)foot_pair->recheck();
    schedule_fit_table();
}

void PppTab::render(const pppjob::Result &r,const QString &file)
{
    double lat=0,lon=0,h=0;
    geodesy::ecef_to_lla(r.xyz[0],r.xyz[1],r.xyz[2],lat,lon,h);
    const DayInfo *d=selected_info();
    const QDate day=r.date.isValid()?r.date:((d&&d->day.isValid())?d->day:last_day);
    const int interval=(d&&d->interval>0)?d->interval:last_interval;

    //(what the position is of, in the table's corner: until 9 Dec 2026
    //evening a line of its own above it, "8 Dec 2026 UTC, the antenna phase
    //centre, GNSS", the day the heading's; the day, the station and the file
    //in its tooltip)
    QString sol;
    if(day.isValid())sol=pppjob::day_short(day)+", ";
    sol+=(r.frame=="apc")?"the antenna phase centre":"the antenna reference point";
    if(!r.station.isEmpty())sol+=", station "+r.station;
    res_solution->clear();
    res_solution->setVisible(false);
    res_table->setVisible(true);
    res_frame->setText((r.frame=="apc")?QString("Antenna phase centre"):QString("Antenna reference point"));
    res_frame->setToolTip(sol+"\n"+file);
    //(an archived one says so, with the tier and run it came from)
    if(shown_earlier_label.isEmpty())res_earlier->setVisible(false);
    else
    {
        res_earlier->setText("Showing a result that isn't the day's best: "+shown_earlier_label.toHtmlEscaped()+
                             ". <a href=\"best\">Show the day's best result</a>");
        res_earlier->setVisible(true);
    }

    //(the position a column each: ITRF2020 at the day's mean epoch, its own
    //frame, always; and the default datum (Settings, Map), converted from
    //that by the datum framework as the map converts a point, with the
    //height above sea level in the GUI's one system)
    const QDateTime ep=pppjob::result_epoch(r);
    const MapDatum *md=MapDatum::shared();
    const pppseries::Row row=pppseries::day_row(r,*md);
    const pppseries::DayText dt=pppseries::day_text(row,*md);
    //(the epoch the position is at: "ITRF2020 at 6 Dec 2026 13:28 UTC".
    //Until 9 Dec 2026 "ITRF2020, 6 Dec 2026 13:28 UTC", which read as a
    //third, unexplained time; then "... UTC (the middle of the data)", which
    //wrapped mid-phrase in the user's table (10 Dec 2026): what the time is,
    //the middle of the data, in its tooltip, a "?" pointer over it. An older
    //result's noon still says so)
    QString ep_text;
    if(r.epoch.isValid())ep_text=TimeShown::date_time(r.epoch,false);
    else if(ep.isValid())ep_text=TimeShown::date_time(ep,false);
    //(the time whole on its line)
    res_itrf_head->setText(ep_text.isEmpty()?QString("ITRF2020")
                                            :QString("ITRF2020 at\n%1%2").arg(QString(ep_text).replace(' ',QChar(0xa0)),r.epoch.isValid()?QString()
                                                                                    :QString("\n(the day's noon)")));
    {
        const QString at=ep.isValid()?QString(" (%1, %2)").arg(TimeShown::utc_text(ep,"d MMM yyyy HH:mm:ss"))
                                          .arg(pppjob::decimal_year(ep),0,'f',3):QString();
        const QString what=r.epoch.isValid()
            ?QString("The time this position is at: the middle of the data, the mean time of the epochs used%1.").arg(at)
            :QString("The time this position is at: the day's noon%1, as this result doesn't say its epoch (process the "
                     "day again for the middle of the data).").arg(at);
        res_itrf_head->setToolTip(what+" A position in ITRF2020 has an epoch, the time it is at, because ITRF2020's "
                                  "coordinates move with the plate (about 50 mm a year in New Zealand). ITRF2020 is the "
                                  "products' frame, IGS20; NZGD2000's coordinates, which don't move, are converted from it.");
        if(ep_text.isEmpty())res_itrf_head->unsetCursor();
        else res_itrf_head->setCursor(Qt::WhatsThisCursor);
    }
    res_lat->setText(degrees(lat));
    res_lon->setText(degrees(lon));
    res_height->setText(QString("%1 m").arg(h,0,'f',4));
    //(the default datum's: NZGD2000's with no epoch, its heading's tooltip
    //says why; a grid's northing and easting in the rows)
    const MapDatum::Display disp=md->display();
    const bool nz_default=(disp==MapDatum::ShowNzgd2000)||(disp==MapDatum::ShowNztm2000);
    res_def_head->setText((disp==MapDatum::ShowNzgd2000)&&row.shown.in_datum?pppjob::nzgd2000_heading():dt.heading);
    res_def_lat->setText(dt.lat);
    res_def_lon->setText(dt.lon);
    res_def_height->setText(dt.height);
    res_def_height->setToolTip(dt.height_tip);
    res_lat_name->setText(dt.grid?QString("Latitude / northing"):QString("Latitude"));
    res_lon_name->setText(dt.grid?QString("Longitude / easting"):QString("Longitude"));
    res_msl->setText(dt.msl);
    res_msl->setToolTip(dt.msl_tip);
    //(what's left out and why, under the table: not in the default datum
    //(outside its region, no model), LINZ's files not to be had in New
    //Zealand)
    QString dn=dt.note;
    //(and how the column was made, in its heading's tooltip (9 Dec 2026, the
    //user: until then two lines under the table): why NZGD2000 has no date
    //where ITRF2020 has one, and the time it was converted from; another
    //default's conversion)
    QString how;
    if(nz_default)
    {
        QString more;
        if(!row.shown.in_datum&&!r.have_datums)
            more="This result is from before results had NZGD2000: process the day again for it.";
        else if(!row.shown.in_datum&&!r.datum_note.isEmpty())
            more=r.datum_note.left(1).toUpper()+r.datum_note.mid(1)+(r.datum_note.endsWith('.')?"":".");
        if(!more.isEmpty())dn+=(dn.isEmpty()?QString():" ")+more;
        if(row.shown.in_datum)how=pppjob::nzgd2000_note(ep_text);
    }
    else if(row.shown.in_datum)
        how="The default datum (Settings, Map): "+md->how(row.shown,row.mjd,disp)+".";
    res_datum_note->setText(dn);
    res_datum_note->setVisible(!dn.isEmpty());
    res_def_head->setToolTip(how.isEmpty()?dt.heading_tip:how+(dt.heading_tip.isEmpty()?QString():"\n\n"+dt.heading_tip));
    //(a "?" pointer over it: there's a why to read)
    if(how.isEmpty())res_def_head->unsetCursor();
    else res_def_head->setCursor(Qt::WhatsThisCursor);
    //(and what it is in a few words: the blocks it's from, or why not)
    res_sigma->setText(phrasewrap::glue(QString("E %1, N %2, U %3")
        .arg(dist(r.sigma_enu[0])).arg(dist(r.sigma_enu[1])).arg(dist(r.sigma_enu[2])))+" ("+pppjob::sigma_note(r)+")");
    //(what it is: the day's own estimate, without the products' day-to-day
    //errors; or an older result's formal one)
    res_sigma->setToolTip(pppjob::sigma_tooltip(r));
    res_sigma_name->setToolTip(pppjob::sigma_tooltip(r));

    //(the hours used and when, UTC: "10.4 h used, 08:17–18:41 UTC (3744
    //epochs at 10 s)": true UTC, the epochs' GPS time less the leap seconds
    //(until 9 Dec 2026 afternoon GPS time said as UTC); the NRT run's
    //observed end after it is a product time, on its GPS hour, the tooltip
    //says)
    QString data;
    const QString span=(r.first_epoch.isValid()&&r.last_epoch.isValid())
        ?TimeShown::range(pppjob::data_utc(r.first_epoch),pppjob::data_utc(r.last_epoch)):QString();
    if(r.n_epochs>0)
    {
        const double hours=pppjob::hours_used(r.n_epochs,interval);
        data=(hours>=0)?QString("%1 h used%2\n%3 epochs at %4 s").arg(hours,0,'f',1)
                            .arg(span.isEmpty()?QString():", "+span).arg(r.n_epochs).arg(interval)
                       :QString("%1 epochs%2").arg(r.n_epochs).arg(span.isEmpty()?QString():", "+span);
    }
    else if(!span.isEmpty())data="used "+span;
    if(r.n_arcs>0)data+=(data.isEmpty()?QString():QString(", "))+QString("%1 of %2 satellite arcs").arg(r.n_arcs_used).arg(r.n_arcs);
    //(each of its two lines a whole one)
    data=phrasewrap::glue(data);
    //(a near-real-time run's predicted part: how much was used (up to the
    //run's window past its observed end) and left out)
    if(r.nrt_observed_until.isValid()&&((r.nrt_hours_left_out>0)||(r.nrt_hours_predicted>0)))
    {
        QString n=QString("Its preliminary products are observed until %1").arg(TimeShown::text(r.nrt_observed_until,"d MMM HH:mm"));
        if(r.nrt_hours_predicted>0)
        {
            n+=QString("; %1 h past that used").arg(r.nrt_hours_predicted,0,'f',1);
            if(r.nrt_less_sure)n+=" (less sure: over a third of the data)";
        }
        if(r.nrt_hours_left_out>0)
            n+=QString("; %1 h left out%2").arg(r.nrt_hours_left_out,0,'f',1)
                   .arg(r.nrt_more_than_half?QString(", more than half of the data"):QString());
        data+=(data.isEmpty()?QString():QString("\n"))+n+". Processed again when later ones are out.";
    }
    res_data->setText(data.isEmpty()?"-":data);
    {
        //(the span to the second: "... its first epoch 5 Dec 2026 23:59:42
        //UTC, its last 6 Dec 2026 23:59:12 UTC")
        QString tip=pppjob::data_span_tip(r.first_epoch,r.last_epoch);
        if(r.nrt_observed_until.isValid()&&((r.nrt_hours_left_out>0)||(r.nrt_hours_predicted>0)))
        {
            QString pt=pppjob::product_time_note();
            pt[0]=pt[0].toUpper();
            tip+=(tip.isEmpty()?QString():QString(" "))+pt;
        }
        res_data->setToolTip(tip);
    }

    //(with what a near-real-time run covers, its tooltip saying why a run of
    //the day before is a result for this day, and the products' files used
    //(extra.sp3/clk/erp: until 9 Dec 2026 evening a "Used:" line of their
    //own). Hidden while the heading names the run)
    res_products->setText(pppjob::product_label_cover(r.set,r.sp3));
    {
        const QString run_tip=pppjob::product_run_tip(r.set,r.sp3,day);
        const QString files=files_used(r);
        res_products->setToolTip(run_tip+((run_tip.isEmpty()||files.isEmpty())?QString():QString("\n\n"))+files);
    }
    update_products_row();
    {
        //(fixed or float with the counts; "-" when the run didn't try)
        const QString am=pppjob::ambiguities_text(r);
        res_ambiguities->setText(am.isEmpty()?QString("not fixed: off in Settings, PPP")
                                             :((r.ar_state=="fixed")?phrasewrap::glue(am):am));
    }

    //(the satellites per system, and the inter-system biases: one line)
    show_systems(r);

    //(the ellipse, and the reference survey point)
    plot->set_result(r,interval);
    render_reference(r);
    set_status(QString());
    have_result=true;
    last_result=r;
    last_file=file;
    map_b->setEnabled(true);
    point_b->setEnabled(true);
    //(the table's columns and the plot to the new lines' widths)
    schedule_fit_table();
}

void PppTab::render_reference(const pppjob::Result &r)
{
    SurveyPoint ref;
    const bool have=points&&points->reference_point(ref);
    //(the plot's solution is named by the datum comparisons are made in)
    const MapDatum *md=MapDatum::shared();
    const QString shown=md->display_name(md->comparison());
    res_ref->setToolTip(QString());
    if(!have)
    {
        plot->set_comparison(false,QString(),0,0,shown);
        res_ref->setText("No reference point to compare with (Points tab: Compare with this).");
        return;
    }
    const QString name=ref.name.isEmpty()?ref.datum_text():ref.name;
    //(where the map compares (the default datum; ITRF2020 as at today for
    //ITRF2020 at each one's own epoch): the result from its ITRF2020 at its
    //epoch, the reference from its own datum and epoch, by the framework)
    {
        const pppseries::RefOffset o=pppseries::compare_reference(pppseries::day_row(r,*md),ref,*md);
        if(o.ok)
        {
            plot->set_comparison(true,name,o.east,o.north,o.datum);
            //(the reference's own datum only in the tooltip: until 8 Dec
            //"ours (NZGD2000): ... in WGS84 now" read as two datums shown.
            //With the distance across, as the list's row has it, the row not
            //shown while folded; "both put there: one frame at one epoch" in
            //the tooltip since 9 Dec 2026 evening)
            res_ref->setText(QString("%1: the result is %2 from it (%3 across), in %4.")
                .arg(name,pppjob::reference_offsets_text(o.east,o.north,o.up),dist(std::hypot(o.east,o.north)),o.datum));
            res_ref->setToolTip(QString("%1 is stored in %2; it and the result were both put in %3 to compare them: one "
                                        "frame at one epoch.\n").arg(name,ref.datum_epoch_text(),o.datum)+o.tip);
            return;
        }
    }
    //(else, when either can't be put there (no model, outside it), in the
    //reference's own datum: NZGD2000 with the result's NZGD2000, ITRF2020 or
    //WGS84 with its ITRF2020 at the same epoch, the reference moved there by
    //gnss_datum when its epoch is another day's)
    const pppjob::Reference rf=reference_of(ref);
    pppjob::Comparison c=pppjob::compare(r,rf);
    if(c.need_move)
    {
        const QString key=QString("%1|%2|%3|%4|%5|%6").arg(rf.lat,0,'f',10).arg(rf.lon,0,'f',10)
            .arg(std::isfinite(rf.h)?rf.h:0.0,0,'f',4).arg(c.move_from.toMSecsSinceEpoch())
            .arg(c.move_to.toMSecsSinceEpoch()).arg(cache_dir());
        const auto it=moved_refs.constFind(key);
        if(it!=moved_refs.constEnd())c=pppjob::compare(r,rf,&it.value());
        else
        {
            const QString why=start_reference_move(rf,c,key);
            if(!why.isEmpty())
            {
                pppjob::MovedReference m;
                m.error=why;
                moved_refs.insert(key,m);
                c=pppjob::compare(r,rf,&m);
            }
        }
    }
    plot->set_comparison(c.ok,name,c.east,c.north,c.ok?c.datum:shown);
    QString t;
    if(c.ok)
        t=QString("%1 (stored in %2): the result is %3 from it (%4 across), in %5, not the default datum. %6")
            .arg(name,ref.datum_text(),pppjob::reference_offsets_text(c.east,c.north,c.up),dist(std::hypot(c.east,c.north)),
                 c.datum,c.note);
    else t=QString("%1 (stored in %2): %3").arg(name,ref.datum_text(),c.note);
    res_ref->setText(t);
    res_ref->setToolTip(QString("Not compared in %1 (Settings, Map): the map can't put both there (%2), so compared "
                                "in the reference's own datum instead")
                            .arg(md->display_name(md->comparison()),md->have_model()?QString("outside its region"):md->model_note()));
}

QString PppTab::start_reference_move(const pppjob::Reference &ref,const pppjob::Comparison &c,const QString &key)
{
    //(one at a time: when it ends the comparison is drawn again, and asks
    //for the next if it's another)
    if(move_proc)return QString();
    const QString program=pppjob::find_program("gnss_datum");
    if(program.isEmpty())return "gnss_datum wasn't found beside jgnss";
    const QString cache=cache_dir();
    if(cache.isEmpty())return "no products' cache (Settings, PPP), where LINZ's model is kept";
    move_key=key;
    move_proc=new QProcess(this);
    move_proc->setProgram(program);
    move_proc->setArguments(pppjob::datum_move_args(cache,ref,c.move_from,c.move_to));
    move_proc->setWorkingDirectory(QDir::homePath());
    move_proc->setProcessChannelMode(QProcess::SeparateChannels);
    move_proc->setStandardInputFile(QProcess::nullDevice());
#ifdef Q_OS_WIN
    move_proc->setCreateProcessArgumentsModifier([](QProcess::CreateProcessArguments *a){a->flags|=CREATE_NO_WINDOW;});
#endif
    connect(move_proc,QOverload<int,QProcess::ExitStatus>::of(&QProcess::finished),
            this,[this]{reference_move_finished();});
    connect(move_proc,&QProcess::errorOccurred,this,[this](QProcess::ProcessError e)
    {
        if(e==QProcess::FailedToStart)reference_move_finished();
    });
    move_kill->start(move_timeout_ms);
    move_proc->start();
    return QString();
}

void PppTab::reference_move_finished()
{
    if(!move_proc)return;
    QProcess *p=move_proc;
    move_proc=nullptr;
    move_kill->stop();
    pppjob::MovedReference m=pppjob::parse_datum_move(p->readAllStandardOutput());
    if(!m.ok&&(p->error()==QProcess::FailedToStart))m.error="gnss_datum couldn't be started";
    else if(!m.ok&&(p->exitStatus()!=QProcess::NormalExit))m.error="gnss_datum didn't answer in time";
    p->deleteLater();
    moved_refs.insert(move_key,m);
    if(have_result)render_reference(last_result);
    schedule_fit_table();
}

void PppTab::show_systems(const pppjob::Result &r)
{
    //(one line (9 Dec 2026, the user: until then a bar a system under a
    //heading of its own, and the biases a line more): "Satellites: GPS 10 ·
    //Galileo 25 · BeiDou 21. Inter-system biases: Galileo +9.83 m, BeiDou
    //-14.70 m"; each system's observations, and what the biases are, in its
    //tooltip)
    QString t;
    QStringList tip;
    if(r.systems.isEmpty())
    {
        t="not counted per system";
        if(!r.systems_present.isEmpty())
        {
            QStringList names;
            for(const QString &s:r.systems_present)
                names<<(s.size()==1?look::system_name(s.at(0).toUpper()):s);
            t+=" (in the data: "+names.join(", ")+")";
        }
    }
    else
    {
        QStringList keys=r.systems.keys();
        std::sort(keys.begin(),keys.end(),[](const QString &a,const QString &b)
        {
            const int ia=system_rank(a),ib=system_rank(b);
            if(ia!=ib)return ia<ib;
            return a<b;
        });
        QStringList parts;
        for(const QString &k:keys)
        {
            const QChar c=k.isEmpty()?QChar():k.at(0).toUpper();
            const int n=r.systems.value(k);
            const QString sys_name=(k.size()==1)?look::system_name(c):k;
            parts<<QString("%1 %2").arg(sys_name).arg(n);
            QString line=QString("%1: %2 satellites").arg(sys_name).arg(n);
            const auto obs=r.system_observations.constFind(k);
            if(obs!=r.system_observations.constEnd())
                line+=QString(", %1 observations").arg(obs.value());
            tip<<line;
        }
        t=parts.join(" · ");
    }
    //(the receiver clock's offsets from GPS's for the other systems)
    QStringList isb;
    if(std::isfinite(r.isb_galileo))isb<<"Galileo "+pppjob::signed_metres(r.isb_galileo,2);
    if(std::isfinite(r.isb_beidou))isb<<"BeiDou "+pppjob::signed_metres(r.isb_beidou,2);
    if(!isb.isEmpty())
        tip<<QString()<<pppjob::inter_system_biases_text(r.isb_galileo,r.isb_beidou)+
                         ": how far the receiver's clock is from GPS's for each system's signals, estimated by the run.";
    res_sats->setText(phrasewrap::glue(t));
    res_sats->setToolTip(tip.join("\n").trimmed());
}

void PppTab::map_point()
{
    if(!have_result)return;
    double lat=0,lon=0,h=0;
    geodesy::ecef_to_lla(last_result.xyz[0],last_result.xyz[1],last_result.xyz[2],lat,lon,h);
    const QDate day=last_result.date.isValid()?last_result.date:last_day;
    const QString label="PPP "+(day.isValid()?pppjob::day_short(day,false):QString("solution"));
    //(the epoch its ITRF2020 is at: the day's mean epoch, else its noon)
    QDateTime epoch=pppjob::result_epoch(last_result);
    if(!epoch.isValid()&&day.isValid())epoch=QDateTime(day,QTime(12,0),QTimeZone::utc());
    map_all=false;
    map_day=day;
    map_file=last_file;
    emit show_on_map(lat,lon,h,last_result.sigma_enu[0],last_result.sigma_enu[1],label,epoch);
    set_status("Shown on the Map tab (a right click on the marker clears it).",last_file);
}

void PppTab::save_point()
{
    if(!have_result)return;
    double lat=0,lon=0,h=0;
    geodesy::ecef_to_lla(last_result.xyz[0],last_result.xyz[1],last_result.xyz[2],lat,lon,h);
    const QDate day=last_result.date.isValid()?last_result.date:last_day;
    //(the epoch its coordinates are at: the day's mean epoch, else its noon)
    QDateTime epoch=pppjob::result_epoch(last_result);
    if(!epoch.isValid()&&day.isValid())epoch=QDateTime(day,QTime(12,0),QTimeZone::utc());
    //(in the default datum (Settings, Map), from its ITRF2020 at the epoch
    //as the map converts it, kept as survey points keep datums, as the Time
    //series keeps its combined position: NZGD2000 (NZTM2000's too) with its
    //height above sea level; ITRF2020 at the epoch; WGS84 or ITRF2020 as at
    //today; any other as ITRF2020 as at today. The epoch is kept with it.
    //Until 8 Dec 2026 NZGD2000 whenever the result had it, else ITRF2020)
    const MapDatum *md=MapDatum::shared();
    const pppseries::Row row=pppseries::day_row(last_result,*md);
    const MapDatum::Display disp=md->display();
    //(the run's own NZGD2000 when the map has no model to convert with)
    const bool from_nz=row.shown_from_result;
    const pppseries::Kept k=from_nz
        ?pppseries::kept_in(*md,disp,MapDatum::Nzgd2000,"NZGD2000",row.nz_lat,row.nz_lon,row.nz_h,epoch,row.shown)
        :pppseries::kept_in(*md,disp,MapDatum::Itrf2020,"ITRF2020",lat,lon,h,epoch,row.shown);
    SurveyPoint sp;
    //(its UTC day, said: "PPP 6 Dec 2026 UTC"; until 9 Dec 2026 afternoon
    //"PPP 6 Dec 2026", a UTC day read as New Zealand's)
    sp.name="PPP "+(day.isValid()?pppjob::day_short(day):QString("solution"));
    QString frame=(last_result.frame=="apc")?"the antenna phase centre":"the antenna reference point";
    sp.note=QString("PPP, %1, %2").arg(frame,pppjob::set_plain_name(last_result.set));
    sp.datum=k.datum;
    sp.lat=k.lat;
    sp.lon=k.lon;
    sp.h=k.h;
    sp.h_msl=qQNaN();
    if(k.datum=="NZGD2000")
    {
        //(above sea level: NZVD2016, its NZGD2000 height less NZGeoid2016's
        //N there, the run's N, else the GUI's geoid's)
        double n=last_result.geoid_height;
        if(!std::isfinite(n)&&!md->geoid_n(k.lat,k.lon,n))n=qQNaN();
        if(std::isfinite(n)&&std::isfinite(k.h))sp.h_msl=k.h-n;
        sp.note+=QString("; NZGD2000 by LINZ's deformation model%1%2")
            .arg(last_result.model_version.isEmpty()?QString():" "+last_result.model_version,
                 std::isfinite(sp.h_msl)?QString(", heights above sea level NZVD2016"):QString());
    }
    if(!k.note.isEmpty())sp.note+="; "+k.note;
    const QDateTime kept_epoch=k.epoch;
    //a PPP point, a kind of its own (until 8 December "standalone": red,
    //"0.00", a metre's floor as a target); still one position over no time
    //for older builds, which read it as they did. What it was: its day, the
    //products' set and tier, how long, the ambiguities
    sp.mode=7;
    sp.n=1;
    sp.seen=1;
    sp.seconds=0;
    sp.height_system=std::isfinite(sp.h_msl)?QString("nzvd2016"):QString();
    {
        QJsonObject pi;
        if(day.isValid())pi["day"]=day.toString(Qt::ISODate);
        if(!last_result.set.isEmpty())
        {
            pi["set"]=last_result.set;
            const QString tier=pppjob::tier_word(pppjob::set_tier(last_result.set));
            if(!tier.isEmpty())pi["tier"]=tier;
        }
        const DayInfo *di=selected_info();
        const int interval=(di&&di->interval>0)?di->interval:last_interval;
        const double hours=(last_result.n_epochs>0)?pppjob::hours_used(last_result.n_epochs,interval):-1;
        if(hours>=0)pi["hours"]=std::round(hours*100)/100;
        if(last_result.n_epochs>0)pi["epochs"]=(double)last_result.n_epochs;
        if(!last_result.ar_state.isEmpty())pi["ar"]=last_result.ar_state;
        if(!last_result.frame.isEmpty())pi["frame"]=last_result.frame;
        sp.ppp=pi;
    }
    sp.sigma_h=std::hypot(last_result.sigma_enu[0],last_result.sigma_enu[1]);
    sp.sigma_v=last_result.sigma_enu[2];
    //(the coordinates' epoch: the day's, or today's noon for as at today;
    //when it was measured: the day's)
    sp.epoch=kept_epoch.isValid()?kept_epoch.toUTC().toString(Qt::ISODate):QString();
    sp.utc=epoch.isValid()?epoch.toUTC().toString(Qt::ISODate):QDateTime::currentDateTimeUtc().toString(Qt::ISODate);
    points->add(sp);
    const QString at=kept_epoch.isValid()?TimeShown::date_time(kept_epoch,false):QString("the solution's epoch");
    set_status((sp.datum=="NZGD2000")
        ?QString("Saved as the survey point \"%1\" (Points tab), in NZGD2000 (converted from the %2 position).").arg(sp.name,at)
        :QString("Saved as the survey point \"%1\" (Points tab), in %2 at %3.").arg(sp.name,sp.datum,at),last_file);
}

// ------------------------------------------------------------ delete days
bool PppTab::eventFilter(QObject *o,QEvent *e)
{
    //(the Days list's Delete key: Delete day...; the Result list's: Delete
    //result... (the chosen ones), and folded the best's line beside the
    //heading's, the list not shown; taken before any shortcut)
    //(the list's rows wrap again at a new width: its height follows)
    if((o==earlier_list)&&(e->type()==QEvent::Resize)&&(earlier_list->width()!=fitted_list_w))fit_results_list();
    if((o==result_box)&&(e->type()==QEvent::Resize))schedule_fit_table();
    const bool best_line=(o==results_count)&&heading_names_best;
    //(the deleted results' line: a click on its words opens or closes the
    //note, as its arrow does, as the Results heading's words do)
    if((o==res_deleted)&&(e->type()==QEvent::MouseButtonRelease)&&deleted_fold&&
       (static_cast<QMouseEvent*>(e)->button()==Qt::LeftButton))
    {
        deleted_fold->toggle();
        return true;
    }
    if(((o==day_list)||(o==earlier_list)||best_line)&&((e->type()==QEvent::KeyPress)||(e->type()==QEvent::ShortcutOverride)))
    {
        QKeyEvent *k=static_cast<QKeyEvent*>(e);
        if((k->key()==Qt::Key_Delete)&&(k->modifiers()==Qt::NoModifier||k->modifiers()==Qt::KeypadModifier))
        {
            e->accept();
            if(e->type()==QEvent::KeyPress)
            {
                if(o==day_list)delete_days();
                else delete_results(ResultsWhich::Chosen);
            }
            return true;
        }
    }
    return QWidget::eventFilter(o,e);
}

//(what couldn't go to the Recycle Bin, deleted for good only if the user
//says so)
static bool ask_for_good(QWidget *parent,const QStringList &failed)
{
    return QMessageBox::question(parent,"Delete for good?",
        QString("%1 couldn't be moved to %2:\n\n%3\n\nDelete %4 for good instead? This can't be undone.")
            .arg(failed.size()==1?QString("This"):QString("These %1 items").arg(failed.size()),pppdelete::trash_name(),
                 failed.join("\n"),failed.size()==1?QString("it"):QString("them")),
        QMessageBox::Yes|QMessageBox::No,QMessageBox::No)==QMessageBox::Yes;
}

void PppTab::delete_days()
{
    //(the days chosen, in the list's order; none chosen: the current one)
    QVector<int> rows;
    for(QListWidgetItem *it:day_list->selectedItems())
    {
        const int i=it->data(Qt::UserRole).toInt();
        if((i>=0)&&(i<infos.size())&&!rows.contains(i))rows<<i;
    }
    if(rows.isEmpty()&&selected_info())rows<<day_list->currentRow();
    if(rows.isEmpty())
    {
        note("choose a day in the Days list to delete first");
        return;
    }
    std::sort(rows.begin(),rows.end());
    const QString folder=pppjob::absolute_dir(station->text());
    const QString cache=cache_dir();
    const bool running=proc.active();
    const QDateTime now=QDateTime::currentDateTime();
    QVector<pppdelete::Day> plan;
    QStringList skipped;
    QSet<QString> seen;
    for(int i:rows)
    {
        const DayInfo &d=infos[i];
        const QString label=d.day.isValid()?pppjob::day_name(d.day):d.name;
        //(the day a run is processing: none of it, until it's stopped or done)
        if(running&&d.day.isValid()&&(d.day==last_day))
        {
            skipped<<QString("%1, because gnss_ppp is processing it now (press Stop first, or wait for it to finish)").arg(label);
            continue;
        }
        pppdelete::Day p=pppdelete::plan(folder,d.name,d.day,cache,gps_today(),now);
        //(a day's two files (.rnx and .rnx.gz) share its results and products:
        //listed once)
        QVector<pppdelete::Item> items;
        for(pppdelete::Item &it:p.items)
        {
            if(seen.contains(it.path))continue;
            seen.insert(it.path);
            //(a run going reads the products of the days next to its own too)
            if(running&&last_day.isValid()&&d.day.isValid()&&(it.kind==pppdelete::Kind::Products)&&
               (qAbs(d.day.daysTo(last_day))<=1))
                it.keep=QString("gnss_ppp may be reading them for %1, which it is processing now")
                    .arg(pppjob::day_short(last_day,false));
            items<<it;
        }
        p.items=items;
        plan<<p;
    }
    if(plan.isEmpty())
    {
        const QString why="Nothing was deleted: "+skipped.join("; ")+".";
        note(why);
        QMessageBox::information(this,"Delete day",why);
        return;
    }
    DeleteDaysDialog dlg(plan,skipped,this);
    if(dlg.exec()!=QDialog::Accepted)return;
    const QVector<pppdelete::Kind> kinds=dlg.kinds();
    if(kinds.isEmpty())return;

    //(where the selection goes after: the row next to the chosen ones)
    QStringList old_names;
    for(const DayInfo &d:infos)old_names<<d.name;
    const QString was_current=selected_name();
    QSet<QString> chosen;
    for(const pppdelete::Day &p:plan)chosen.insert(p.name);
    //(a look for better products reads and writes the cache: stopped, and
    //started again after)
    const bool had_check=check_active||(check_proc!=nullptr);
    const bool check_was_network=check_network;
    if(had_check&&kinds.contains(pppdelete::Kind::Products))stop_product_check();

    const pppdelete::Outcome o=pppdelete::remove(plan,kinds,[this](const QStringList &failed)
    {
        return ask_for_good(this,failed);
    });
    QStringList days_text;
    for(const pppdelete::Day &p:plan)days_text<<(p.day.isValid()?pppjob::day_short(p.day):p.name);
    QStringList kinds_text;
    for(pppdelete::Kind k:kinds)kinds_text<<pppdelete::kind_name(k);
    note(QString("Delete day: %1 (%2): %3 moved to the %4, %5 deleted for good, %6 kept, %7 failed; %8 in all")
        .arg(days_text.join(", "),kinds_text.join(", ")).arg(o.trashed)
#ifdef Q_OS_WIN
        .arg(QString("Recycle Bin"))
#else
        .arg(QString("trash"))
#endif
        .arg(o.deleted).arg(o.skipped).arg(o.failed).arg(pppdelete::size_text(o.bytes)));
    for(const QString &l:o.lines)note("  "+l);

    //(the days whose results went: their marks and this session's tries
    //forgotten, so they're processed again as new; the map's marker of one
    //of them taken off)
    if(kinds.contains(pppdelete::Kind::Results))
    {
        bool map_gone=false;
        for(const pppdelete::Day &p:plan)
        {
            bool had=false;
            for(const pppdelete::Item &it:p.items)if(it.kind==pppdelete::Kind::Results)had=true;
            if(!had)continue;
            upgrade_marks.remove(p.name);
            partly_marks.remove(p.name);
            full_marks.remove(p.name);
            auto_new_tries.remove(p.name);
            if(p.day.isValid())run_failures.remove(p.day);
            //(a finished run of the day goes from its box too)
            if(!running&&(p.name==run_box_name))run_box_on=false;
            //(the results deleted from its Result list forgotten too: the day
            //starts afresh, processed by itself as a new one)
            pppdelete::forget_deleted(p.day);
            hold_noted.remove(p.name);
            if(map_all||(map_day.isValid()&&(map_day==p.day)))map_gone=true;
        }
        if(map_gone)
        {
            map_all=false;
            map_day=QDate();
            emit map_result_deleted();
        }
    }
    refresh_days();
    //(the day chosen gone: the next one down the list, else the one above)
    bool current_left=false;
    for(const DayInfo &d:infos)if(d.name==was_current)current_left=true;
    if(!current_left&&!infos.isEmpty())
    {
        int first=-1,last=-1;
        for(int i=0;i<old_names.size();i++)
            if(chosen.contains(old_names[i])){if(first<0)first=i;last=i;}
        QString next;
        auto present=[this](const QString &n){for(const DayInfo &d:infos)if(d.name==n)return true;return false;};
        for(int i=last+1;(i>0)&&(i<old_names.size())&&next.isEmpty();i++)if(present(old_names[i]))next=old_names[i];
        for(int i=first-1;(i>=0)&&next.isEmpty();i--)if(present(old_names[i]))next=old_names[i];
        for(int i=0;i<infos.size();i++)
            if(infos[i].name==next)
            {
                day_list->setCurrentRow(i);
                break;
            }
    }
    update_buttons();
    if(had_check&&kinds.contains(pppdelete::Kind::Products))start_product_check(check_was_network);
}

// --------------------------------------------------------- delete results
QDate PppTab::processing_day() const
{
    if(proc.active())return last_day;
    //(another jgnss window's run: the day it wrote, the settings being shared)
    if(proc.other_running())
    {
        QSettings st;
        st.sync();
        return QDate::fromString(st.value("ppp_run/day").toString(),Qt::ISODate);
    }
    return QDate();
}

QString PppTab::results_block(const DayInfo &d) const
{
    if(!d.day.isValid())return QString();
    const bool mine=proc.active();
    if(!mine&&!proc.other_running())return QString();
    const QDate p=processing_day();
    const QString who=mine?QString("gnss_ppp"):QString("gnss_ppp (started from another JGNSS window)");
    if(!p.isValid())
        return QString("%1 is running, and which day it's processing isn't known: its results can't be deleted until it "
                       "ends. Stop it, or wait for it to finish.").arg(who);
    if(p!=d.day)return QString();
    return QString("%1 is processing %2 now, and may be writing one of its results: they can't be deleted until it ends. "
                   "Stop it, or wait for it to finish.").arg(who,pppjob::day_name(d.day));
}

void PppTab::update_result_actions()
{
    if(!del_results_act)return;
    const DayInfo *d=selected_info();
    //(folded: the best, the one shown)
    const int chosen=!results_open?((d&&!d->results.isEmpty())?1:0)
                                  :(earlier_list?earlier_list->selectedItems().size():0);
    const bool can=d&&!d->results.isEmpty()&&results_block(*d).isEmpty();
    del_results_act->setText(chosen>1?QString("Delete %1 results…").arg(chosen):QString("Delete result…"));
    del_results_act->setEnabled(can&&(chosen>0));
    keep_best_act->setEnabled(can&&(d->results.size()>1));
    const int n_short=d?pppdelete::too_short(d->results).size():0;
    del_short_act->setEnabled(can&&(n_short>0));
    del_short_act->setToolTip(n_short?QString("%1 of the day's results %2 on under %3 h of data (too little for PPP to "
                                              "settle: such a result can be metres out): to the Recycle Bin, after asking")
                                          .arg(n_short).arg(n_short==1?QString("is"):QString("are")).arg(pppjob::min_ppp_hours,0,'f',1)
                                     :QString("none of the day's results is on under %1 h of data").arg(pppjob::min_ppp_hours,0,'f',1));
}

QMenu *PppTab::show_results_menu(const QPoint &at)
{
    update_result_actions();
    //(at the list, or folded at the best's line beside the heading)
    QWidget *over=earlier_list->isVisible()?static_cast<QWidget*>(earlier_list->viewport()):results_count;
    QMenu *m=new QMenu(this);
    m->setObjectName("ppp_results_menu");
    m->setAttribute(Qt::WA_DeleteOnClose);
    m->setToolTipsVisible(true);
    const DayInfo *d=selected_info();
    const QString block=d?results_block(*d):QString();
    //(why nothing can go now, first, greyed: its tooltip says it whole)
    if(!block.isEmpty())
    {
        results_block_act->setText("Can't delete now: gnss_ppp is processing this day");
        results_block_act->setToolTip(block);
        m->addAction(results_block_act);
        m->addSeparator();
    }
    m->addAction(del_results_act);
    m->addSeparator();
    m->addAction(keep_best_act);
    m->addAction(del_short_act);
    m->popup(at.isNull()?over->mapToGlobal(over->rect().center()):at);
    return m;
}

bool PppTab::deleted_hold(const DayInfo &d) const
{
    if(d.deleted.isEmpty())return false;
    //(what a run would use now is at least the check's answer for the day,
    //and at least the products of any result left (newer runs and better
    //tiers only come out): either newer than every deleted one, and so is
    //the run's)
    const auto a=check_answers.constFind(d.name);
    if((a!=check_answers.constEnd())&&pppdelete::beyond_deleted(d.deleted,a->set,a->run))return false;
    for(const pppjob::DayResult &r:d.results)
        if(pppdelete::beyond_deleted(d.deleted,r.result.set,r.result.sp3))return false;
    return true;
}

void PppTab::note_hold(const DayInfo &d,const QString &what)
{
    if(hold_noted.contains(d.name))return;
    hold_noted.insert(d.name);
    QStringList l;
    for(const pppdelete::DeletedRun &r:d.deleted)l<<pppdelete::deleted_label(r);
    note(QString("not %1 by itself: you deleted its results of %2, and the products it would use now are no newer "
                 "(Process runs it)").arg(what,l.join("; ")));
}

void PppTab::delete_results(ResultsWhich which)
{
    const DayInfo *sel=selected_info();
    if(!sel||!sel->day.isValid()||sel->results.isEmpty())
    {
        note("choose a day with results in the Days list first");
        return;
    }
    //(a copy: the list is read again while the window is open, by a run
    //ending or a look for products)
    const DayInfo d=*sel;
    const QString block=results_block(d);
    if(!block.isEmpty())
    {
        note("Delete results: "+block);
        QMessageBox::information(this,"Delete results",block);
        return;
    }
    QStringList paths;
    QString what,none,lead;
    switch(which)
    {
    case ResultsWhich::Chosen:
        //(folded, the list shows the best alone: it's the one; unfolded, those
        //chosen)
        if(!results_open)paths<<d.results[0].path;
        else for(QListWidgetItem *it:earlier_list->selectedItems())
        {
            const int i=it->data(Qt::UserRole).toInt();
            if((i>=0)&&(i<d.results.size()))paths<<d.results[i].path;
        }
        what=(paths.size()==1)?QString("Delete a result"):QString("Delete %1 results").arg(paths.size());
        none="choose one or more results in the list first (Ctrl or Shift choose several)";
        break;
    case ResultsWhich::AllButBest:
        paths=pppdelete::all_but_best(d.results);
        what="Keep only the best result";
        lead="Keep only the best (★)";
        none="the day has only its best result";
        break;
    case ResultsWhich::TooShort:
        paths=pppdelete::too_short(d.results);
        what=QString("Delete the results on too little data (under %1 h)").arg(pppjob::min_ppp_hours,0,'f',1);
        lead=QString("Too little data (under %1 h)").arg(pppjob::min_ppp_hours,0,'f',1);
        none=QString("none of the day's results is on under %1 h of data").arg(pppjob::min_ppp_hours,0,'f',1);
        break;
    }
    if(paths.isEmpty())
    {
        note("Delete results: nothing to delete: "+none);
        QMessageBox::information(this,what,"Nothing to delete: "+none+".");
        return;
    }
    const QString rdir=pppjob::results_dir(cache_dir());
    const pppdelete::ResultsPlan plan=pppdelete::plan_results(rdir,d.day,d.results,paths);
    DeleteResultsDialog dlg(what,plan,lead,this);
    if(dlg.exec()!=QDialog::Accepted)return;
    //(a run may have started on the day while the window was open)
    const QString again=results_block(d);
    if(!again.isEmpty())
    {
        note("Delete results: nothing deleted: "+again);
        QMessageBox::information(this,"Delete results","Nothing was deleted: "+again);
        return;
    }
    const pppdelete::ResultsOutcome o=pppdelete::remove_results(plan,d.interval,ppp.predicted_hours,
        [this](const QStringList &failed){return ask_for_good(this,failed);});
    //(their products remembered for the day: the automatic processing won't
    //make them again)
    pppdelete::remember_deleted(d.day,o.gone);
    hold_noted.remove(d.name);
    note(QString("%1, %2: %3 moved to %4, %5 deleted for good, %6 left in place, %7 failed; %8 in all")
        .arg(what,pppjob::day_short(d.day)).arg(o.removed.trashed).arg(pppdelete::trash_name()).arg(o.removed.deleted)
        .arg(o.removed.skipped).arg(o.removed.failed).arg(pppdelete::size_text(o.removed.bytes)));
    for(const QString &l:o.removed.lines)note("  "+l);
    const QString main=pppjob::result_file(rdir,d.day);
    if(!o.promoted.isEmpty())
        note(QString("  the day's best is now %1: %2 renamed to %3")
            .arg(pppjob::archived_result_label(o.promoted),QDir::toNativeSeparators(o.promoted),QFileInfo(main).fileName()));
    if(!o.promote_error.isEmpty())note("  "+o.promote_error);
    if(!o.gone.isEmpty())note("  "+pppdelete::recreate_rule_text());
    //(the map's PPP marker: gone with its result, or with the Time series'
    //combined position when the day's RESULT went; a result renamed to the
    //day's RESULT followed)
    QSet<QString> gone;
    for(const pppjob::DayResult &r:o.gone)gone.insert(QFileInfo(r.path).absoluteFilePath());
    const QString main_abs=QFileInfo(main).absoluteFilePath();
    const bool map_gone=(!map_file.isEmpty()&&gone.contains(QFileInfo(map_file).absoluteFilePath()))||
                        (map_all&&gone.contains(main_abs));
    if(map_gone)
    {
        map_all=false;
        map_day=QDate();
        map_file.clear();
        emit map_result_deleted();
    }
    else if(!o.promoted.isEmpty()&&!map_file.isEmpty()&&
            (QFileInfo(map_file).absoluteFilePath()==QFileInfo(o.promoted).absoluteFilePath()))
        map_file=main;
    //(every result gone: its marks of better products too, as a day never
    //processed)
    if(o.gone.size()==d.results.size())
    {
        upgrade_marks.remove(d.name);
        partly_marks.remove(d.name);
        full_marks.remove(d.name);
    }
    //(a finished run of the day in its box: what it wrote may have
    //gone, so it goes too)
    if(!proc.active()&&(d.name==run_box_name))run_box_on=false;
    //(the list, the day's best and the Time series read again; the day stays
    //chosen, its best shown)
    refresh_days();
    update_buttons();
}
