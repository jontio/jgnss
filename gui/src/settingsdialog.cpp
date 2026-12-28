#include "settingsdialog.h"
#include "datumspage.h"
#include "look.h"
#include "mapdatum.h"
#include "marks.h"
#include "ntriptest.h"
#include "snapshot.h"
#include "tilesources.h"
#include "timeshown.h"

#include <algorithm>
#include <cmath>

#include <QAbstractScrollArea>
#include <QApplication>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QThread>
#include <QTimer>
#include <QTcpSocket>
#include <QButtonGroup>
#include <QCheckBox>
#include <QComboBox>
#include <QCoreApplication>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFontDatabase>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProcess>
#include <QPushButton>
#include <QRadioButton>
#include <QRegularExpression>
#include <QScreen>
#include <QScrollArea>
#include <QSet>
#include <QSettings>
#include <QSpinBox>
#include <QTableWidget>
#include <QHash>
#include <QHeaderView>
#include <QMenu>
#include <QNetworkInterface>
#include <QStackedWidget>
#include <QStandardItemModel>
#include <QToolButton>
#include <QUrl>
#include <QVBoxLayout>

//the kinds of path_row
enum {OpenFile,SaveFile,Folder,Program};

static void set_combo(QComboBox *c,const QString &data)
{
    const int i=c->findData(data);
    if(i>=0)c->setCurrentIndex(i);
    else if(c->isEditable())c->setEditText(data);
}

static QString combo_value(const QComboBox *c)
{
    //(an editable one: what's typed, unless it's one of its items)
    if(c->isEditable())
    {
        const int i=c->findText(c->currentText());
        return (i>=0)?c->itemData(i).toString():c->currentText().trimmed();
    }
    return c->currentData().toString();
}

QString listen_label(const QHostAddress &a,const QString &interface_name)
{
    if(a.isInSubnet(QHostAddress("100.64.0.0"),10))return "Tailscale";
    if(a.isInSubnet(QHostAddress("10.0.0.0"),8)||a.isInSubnet(QHostAddress("172.16.0.0"),12)||
       a.isInSubnet(QHostAddress("192.168.0.0"),16))return "local network";
    return interface_name;
}

QVector<ListenChoice> listen_choices(const QVector<QPair<QHostAddress,QString>> &found)
{
    QVector<ListenChoice> tailscale,others;
    QSet<QString> seen;
    for(const auto &f:found)
    {
        const QHostAddress &a=f.first;
        if((a.protocol()!=QAbstractSocket::IPv4Protocol)||a.isLoopback()||a.isNull())continue;
        const QString s=a.toString();
        if(seen.contains(s))continue;
        seen.insert(s);
        const QString label=listen_label(a,f.second);
        ((label=="Tailscale")?tailscale:others).push_back({s,label});
    }
    return tailscale+others;
}

QVector<QPair<QHostAddress,QString>> this_computers_addresses()
{
    QVector<QPair<QHostAddress,QString>> v;
    for(const QNetworkInterface &n:QNetworkInterface::allInterfaces())
    {
        if(!(n.flags()&QNetworkInterface::IsUp)||(n.flags()&QNetworkInterface::IsLoopBack))continue;
        for(const QNetworkAddressEntry &e:n.addressEntries())v.push_back({e.ip(),n.humanReadableName()});
    }
    return v;
}

bool is_this_computers(const QString &address)
{
    QString t=address.trimmed();
    if(t.startsWith('[')&&t.endsWith(']'))t=t.mid(1,t.size()-2);
    QHostAddress a;
    if(!a.setAddress(t))return true;
    if(a.isLoopback()||(a==QHostAddress(QHostAddress::AnyIPv4))||(a==QHostAddress(QHostAddress::AnyIPv6)))return true;
    a.setScopeId(QString());
    for(QHostAddress h:QNetworkInterface::allAddresses())
    {
        h.setScopeId(QString());
        if(h.isEqual(a,QHostAddress::TolerantConversion))return true;
    }
    return false;
}

static QDoubleSpinBox *dspin(double lo,double hi,int decimals,double step,const QString &suffix)
{
    QDoubleSpinBox *s=new QDoubleSpinBox();
    s->setRange(lo,hi);
    s->setDecimals(decimals);
    s->setSingleStep(step);
    s->setSuffix(suffix);
    return s;
}

static QSpinBox *spin(int lo,int hi,const QString &suffix)
{
    QSpinBox *s=new QSpinBox();
    s->setRange(lo,hi);
    s->setSuffix(suffix);
    return s;
}

static QLabel *note(const QString &t)
{
    QLabel *l=new QLabel(t);
    l->setWordWrap(true);
    QFont f=l->font();
    f.setPointSizeF(f.pointSizeF()*0.92);
    l->setFont(f);
    l->setForegroundRole(QPalette::PlaceholderText);
    return l;
}

//(the mouse wheel over a drop-down or number box that hasn't been clicked
//into scrolls the page it's on rather than changing it: user, "as I scroll
//down it catches on drop boxes and moves them")
class WheelGuard:public QObject
{
public:
    explicit WheelGuard(QObject *parent):QObject(parent){}
protected:
    bool eventFilter(QObject *o,QEvent *e) override
    {
        if(e->type()!=QEvent::Wheel)return QObject::eventFilter(o,e);
        QWidget *w=qobject_cast<QWidget *>(o);
        if(!w||w->hasFocus())return false;
        for(QWidget *p=w->parentWidget();p;p=p->parentWidget())
        {
            if(QAbstractScrollArea *sa=qobject_cast<QAbstractScrollArea *>(p))
            {
                QCoreApplication::sendEvent(sa->viewport(),e);
                break;
            }
        }
        return true;
    }
};

//(Defaults puts back the page shown, after asking, with what it changes
//listed: these read, compare and put back the window's settings whatever
//kind of box holds them)
namespace page_defaults {

//(the boxes under W that hold a setting: ticks and choices, line edits,
//lists and number boxes; not the line edit inside a list or a number box,
//which is theirs, nor a read-only one)
static QList<QWidget *> boxes(QWidget *w)
{
    QList<QWidget *> v;
    for(QWidget *c:w->findChildren<QWidget *>())
    {
        QWidget *p=c->parentWidget();
        if(qobject_cast<QComboBox *>(c)||qobject_cast<QAbstractSpinBox *>(c))v<<c;
        else if(QLineEdit *e=qobject_cast<QLineEdit *>(c))
        {
            if(!e->isReadOnly()&&!qobject_cast<QComboBox *>(p)&&!qobject_cast<QAbstractSpinBox *>(p))v<<c;
        }
        else if(qobject_cast<QCheckBox *>(c)||qobject_cast<QRadioButton *>(c))v<<c;
    }
    return v;
}

static QVariant value(QWidget *w)
{
    if(QComboBox *c=qobject_cast<QComboBox *>(w))return c->isEditable()?QVariant(c->currentText()):QVariant(c->currentIndex());
    if(QSpinBox *s=qobject_cast<QSpinBox *>(w))return s->value();
    if(QDoubleSpinBox *s=qobject_cast<QDoubleSpinBox *>(w))return s->value();
    if(QLineEdit *e=qobject_cast<QLineEdit *>(w))return e->text();
    if(QAbstractButton *b=qobject_cast<QAbstractButton *>(w))return b->isChecked();
    return QVariant();
}

//(a box set to V, only if it isn't: each change runs what depends on it)
static void put(QWidget *w,const QVariant &v)
{
    if(value(w)==v)return;
    if(QComboBox *c=qobject_cast<QComboBox *>(w))
    {
        if(c->isEditable())
        {
            const int i=c->findText(v.toString());
            if(i>=0)c->setCurrentIndex(i);
            c->setEditText(v.toString());
        }
        else c->setCurrentIndex(v.toInt());
    }
    else if(QSpinBox *s=qobject_cast<QSpinBox *>(w))s->setValue(v.toInt());
    else if(QDoubleSpinBox *s=qobject_cast<QDoubleSpinBox *>(w))s->setValue(v.toDouble());
    else if(QLineEdit *e=qobject_cast<QLineEdit *>(w))e->setText(v.toString());
    //(a choice of several: the one chosen is put back, which unchooses the rest)
    else if(QRadioButton *r=qobject_cast<QRadioButton *>(w)){if(v.toBool())r->setChecked(true);}
    else if(QAbstractButton *b=qobject_cast<QAbstractButton *>(w))b->setChecked(v.toBool());
}

//(what a box shows, for the question; never a password)
static QString shown(QWidget *w)
{
    if(QComboBox *c=qobject_cast<QComboBox *>(w))return c->currentText();
    if(QAbstractSpinBox *s=qobject_cast<QAbstractSpinBox *>(w))return s->text();
    if(QLineEdit *e=qobject_cast<QLineEdit *>(w))return (e->echoMode()==QLineEdit::Normal)?e->text():QString("(hidden)");
    if(QAbstractButton *b=qobject_cast<QAbstractButton *>(w))return b->isChecked()?QString("on"):QString("off");
    return QString();
}

//(a box's name: a tick's own text, else its row's label on the page (the
//row a path's box is in, beside its button), else its tooltip's first line)
static QString name(QWidget *w,QWidget *page)
{
    QString n;
    if(QAbstractButton *b=qobject_cast<QAbstractButton *>(w))n=b->text();
    for(QWidget *x=w;n.isEmpty()&&x&&(x!=page);x=x->parentWidget())
    {
        QWidget *p=x->parentWidget();
        if(!p)break;
        for(QFormLayout *f:p->findChildren<QFormLayout *>())
            if(QLabel *l=qobject_cast<QLabel *>(f->labelForField(x)))
            {
                n=l->text();
                break;
            }
    }
    n.remove(QRegularExpression("<[^>]*>"));
    n.remove('&');
    n=n.simplified();
    if(n.endsWith(':'))n.chop(1);
    if(n.isEmpty())n=w->toolTip().section('\n',0,0);
    if(n.isEmpty())if(QLineEdit *e=qobject_cast<QLineEdit *>(w))n=e->placeholderText();
    if(n.size()>70)n=n.left(68)+"...";
    return n;
}

static QString quoted(const QString &t)
{
    return t.isEmpty()?QString("(empty)"):t;
}

}

QToolButton *SettingsDialog::places_button(QLineEdit *box,bool need_height)
{
    QToolButton *b=new QToolButton();
    b->setIcon(look::icon("flag-green"));
    b->setText("A survey point");
    b->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    b->setPopupMode(QToolButton::InstantPopup);
    QMenu *m=new QMenu(b);
    b->setMenu(m);
    b->setEnabled(!places.isEmpty());
    b->setToolTip(places.isEmpty()?QString("No survey points yet: mark one, or drop or type one on the map."):
                  QString("One of your survey points%1, in its own datum (named beside it).").arg(need_height?QString(" that has a height"):QString()));
    //(the reference first, then the rest as they are)
    QVector<Place> v;
    for(const Place &p:places)if(p.reference)v.push_back(p);
    for(const Place &p:places)if(!p.reference)v.push_back(p);
    for(const Place &p:v)
    {
        QAction *a=m->addAction(p.reference?look::icon("flag-red"):QIcon(),QString("%1%2 (%3)").arg(p.name,p.reference?" - the reference":"",p.about));
        a->setToolTip(p.text);
        a->setEnabled(p.has_height||!need_height);
        const QString t=p.text;
        connect(a,&QAction::triggered,box,[box,t]{box->setText(t);});
    }
    return b;
}

SettingsDialog::SettingsDialog(const ReceiverSettings &s,const QVector<Place> &places_,QWidget *parent)
    :QDialog(parent),places(places_)
{
    setWindowTitle("Settings - JGNSS");
    setWindowIcon(look::icon("configure"));
    QVBoxLayout *l=new QVBoxLayout(this);
    QHBoxLayout *top=new QHBoxLayout();
    page_list=new QListWidget(this);
    //(24 px: the twelve pages' names fit in the list in Breeze too, whose
    //rows are taller; at 32 the list scrolled, Datums half hidden)
    page_list->setIconSize(QSize(24,24));
    page_list->setFixedWidth(150);
    page_list->setSpacing(2);
    pages=new QStackedWidget(this);
    top->addWidget(page_list);
    top->addWidget(pages,1);
    l->addLayout(top,1);
    add_page("network-wireless","Input","Where the signal comes from",page_input());
    add_page("weather-clear-night","Satellites","The satellites to track, and the start",page_satellites());
    add_page("applications-internet","Positions","How the positions are worked out",page_positions());
    add_page("document-save","Output","What the receiver writes",page_output());
    add_page("internet-web-browser","Corrections","RTK: a base station's corrections, from an NTRIP caster, a recording or our base's radio",page_corrections());
    add_page("network-connect","Base station","An RTCM 3 base: an NTRIP caster of its own, a file, and a radio",page_base());
    add_page("applications-science","Tracking","Tracking (these are for trying things out)",page_tracking());
    add_page("preferences-system-network","Program","The receiver program",page_program());
    add_page("office-chart-line","PPP","PPP: the daily files, products and antenna",page_ppp());
    add_page("draw-path","Map","The Map tab: the datum positions are shown in, the times, the fixes it keeps, the points it draws",page_map());
    datums_page=new DatumsPage([this]{return pppjob::absolute_dir(ppp_cache->text());},[this]{return ppp_rules();});
    add_page("go-home","Datums","Datums: ITRF2020, NZGD2000 and heights above sea level",datums_page);
    add_page("flag-green","Survey","Surveying: the antenna's height, staking out, the points' backups",page_survey());
    connect(page_list,&QListWidget::currentRowChanged,pages,&QStackedWidget::setCurrentIndex);
    page_list->setCurrentRow(0);
    //the command line it makes: folded behind its toggle unless it was left
    //open (four lines under every page took a page's room); what would stop
    //a start beside it, always
    QHBoxLayout *ch=new QHBoxLayout();
    command_toggle=new QToolButton(this);
    command_toggle->setObjectName("command line");
    command_toggle->setText("Command line");
    command_toggle->setCheckable(true);
    command_toggle->setAutoRaise(true);
    command_toggle->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    command_toggle->setToolTip("the receiver's command line these settings make: shown or folded (remembered)");
    connect(command_toggle,&QToolButton::toggled,this,[this](bool on)
    {
        show_command(on);
        QSettings().setValue("settings_window/command_line",on);
    });
    ch->addWidget(command_toggle);
    problem=new QLabel(this);
    problem->setStyleSheet("color:#c62828;font-weight:bold");
    problem->setWordWrap(true);
    ch->addWidget(problem,1);
    l->addLayout(ch);
    command=new QPlainTextEdit(this);
    command->setReadOnly(true);
    command->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    command->setLineWrapMode(QPlainTextEdit::NoWrap);
    command->setFixedHeight(QFontMetrics(command->font()).lineSpacing()*4+14);
    command->setToolTip("what the GUI runs: to run it in a terminal instead, copy it");
    l->addWidget(command);
    {
        const bool on=QSettings().value("settings_window/command_line",false).toBool();
        command_toggle->setChecked(on);
        show_command(on);
    }
    QDialogButtonBox *bb=new QDialogButtonBox(QDialogButtonBox::Ok|QDialogButtonBox::Cancel|QDialogButtonBox::RestoreDefaults,this);
    bb->button(QDialogButtonBox::RestoreDefaults)->setText("Defaults");
    bb->button(QDialogButtonBox::RestoreDefaults)->setToolTip("this page's defaults (it asks first, saying what changes); logins, ports and devices, "
                                                              "files and folders, positions, the antenna, the Program and the daily files' switch are kept");
    connect(bb,&QDialogButtonBox::accepted,this,[this]
    {
        QString error;
        if(!ppp_save(error))
        {
            QMessageBox::warning(this,"Settings",error);
            return;
        }
        map_save();
        datums_page->save();
        survey_save();
        accept();
    });
    connect(bb,&QDialogButtonBox::rejected,this,&QDialog::reject);
    //(Defaults: the page shown back to its defaults, asked first with what
    //changes. Never, on any page: the logins; the devices, ports and hosts;
    //the input chosen and the corrections' source; files and folders, the
    //Program's among them; positions and the antenna; the daily files'
    //switch; the PPP page's sources, which have their own Restore defaults.
    //Until 7 Dec it reset every page at once, unasked: the caster's login
    //and mount, the LC29H's port and the daily files went with a page's
    //experiments)
    connect(bb->button(QDialogButtonBox::RestoreDefaults),&QPushButton::clicked,this,[this]
    {
        const int page=pages->currentIndex();
        QWidget *shown_page=pages->currentWidget();
        const QString page_name=page_list->currentItem()?page_list->currentItem()->text():QString("this");
        const QSet<QWidget *> kept={ntrip_user,ntrip_password,rtk_user,rtk_password,
                                    lc29h_port,lc29h_baud,serial,rtl_serial,tcp,rtk_host,rtk_port,rtk_mount,ntrip_port,ntrip_mount,ntrip_relay_mount,port,nmea_tcp_port,
                                    in_sdrplay,in_file,in_raw,in_tcp,in_sim,in_rtlsdr,in_lc29h,rtk_caster,rtk_from_file,rtk_radio,radio_out_port,radio_in_port,
                                    file,raw,almanac,nav,obs,nav_out,nmea,csv_dir,state_dir,sbas_log,rtcm_file,rtk_record,rtk_file,
                                    lc29h_record,program,obs_daily,ppp_station,ppp_station_same,ppp_cache,
                                    approx,ref,base,ppp_antenna,ppp_arp,survey_antenna,obs_daily_on,
                                    base_from_point,base_typed,base_surveyed,base_point,base_datum,rtk_datum};
        auto ours=[&](QWidget *w){return shown_page->isAncestorOf(w)&&!kept.contains(w)&&!ppp_sources->isAncestorOf(w);};
        const QList<QWidget *> boxes=page_defaults::boxes(this);
        QHash<QWidget *,QVariant> before,after;
        QHash<QWidget *,QString> before_text;
        for(QWidget *w:boxes)
        {
            before.insert(w,page_defaults::value(w));
            before_text.insert(w,page_defaults::shown(w));
        }
        //(the defaults, then everything but this page's own back as it was:
        //what changes is read off, and the window put back until the answer)
        if(page==PageMap)map_set_defaults();
        else if(page==PageDatums)datums_page->set_defaults();
        else if(page==PageSurvey)survey_set_defaults();
        else
        {
            set_from(ReceiverSettings());
            if(page==PagePPP)ppp_set_defaults();
        }
        for(QWidget *w:boxes)if(!ours(w))page_defaults::put(w,before.value(w));
        QStringList changes;
        for(QWidget *w:boxes)
        {
            if(!ours(w)||(page_defaults::value(w)==before.value(w)))continue;
            after.insert(w,page_defaults::value(w));
            changes<<QString("%1: %2 to %3").arg(page_defaults::name(w,shown_page),page_defaults::quoted(before_text.value(w)),
                                                 page_defaults::quoted(page_defaults::shown(w)));
        }
        for(QWidget *w:boxes)page_defaults::put(w,before.value(w));
        update_command();
        const QString kept_text="Logins, ports and devices, files and folders, positions, the antenna, the Program and the daily files' "
                                "switch are never reset"+QString((page==PagePPP)?"; the sources have their own Restore defaults.":".");
        if(changes.isEmpty())
        {
            QMessageBox::information(this,"Defaults",QString("The %1 page has its defaults already.\n\n").arg(page_name)+kept_text);
            return;
        }
        QMessageBox box(QMessageBox::Question,"Defaults",QString("Put the %1 page back to its defaults?").arg(page_name),
                        QMessageBox::Yes|QMessageBox::Cancel,this);
        const int shown_n=12;
        QString what="These change:\n- "+changes.mid(0,shown_n).join("\n- ");
        if(changes.size()>shown_n)
        {
            what+=QString("\n- and %1 more (Show Details...)").arg(changes.size()-shown_n);
            box.setDetailedText(changes.join("\n"));
        }
        box.setInformativeText(what+"\n\n"+kept_text+" Nothing is saved until OK.");
        box.setDefaultButton(QMessageBox::Cancel);
        if(box.exec()!=QMessageBox::Yes)return;
        for(QWidget *w:boxes)if(after.contains(w))page_defaults::put(w,after.value(w));
        update_command();
    });
    l->addWidget(bb);
    set_from(s);
    //(anything changed: the command line again)
    for(QLineEdit *e:findChildren<QLineEdit *>())connect(e,&QLineEdit::textChanged,this,&SettingsDialog::update_command);
    for(QCheckBox *c:findChildren<QCheckBox *>())connect(c,&QCheckBox::toggled,this,&SettingsDialog::update_command);
    for(QRadioButton *r:findChildren<QRadioButton *>())connect(r,&QRadioButton::toggled,this,&SettingsDialog::update_command);
    for(QComboBox *c:findChildren<QComboBox *>())
    {
        connect(c,&QComboBox::currentIndexChanged,this,&SettingsDialog::update_command);
        if(c->isEditable())connect(c,&QComboBox::editTextChanged,this,&SettingsDialog::update_command);
    }
    for(QSpinBox *x:findChildren<QSpinBox *>())connect(x,&QSpinBox::valueChanged,this,&SettingsDialog::update_command);
    for(QDoubleSpinBox *x:findChildren<QDoubleSpinBox *>())connect(x,&QDoubleSpinBox::valueChanged,this,&SettingsDialog::update_command);
    //(the wheel only changes one that's been clicked into: a box the pointer
    //is just going over gives the wheel to the page's scroll area)
    WheelGuard *wheel=new WheelGuard(this);
    for(QComboBox *c:findChildren<QComboBox *>())
    {
        c->setFocusPolicy(Qt::StrongFocus);
        c->installEventFilter(wheel);
    }
    for(QAbstractSpinBox *x:findChildren<QAbstractSpinBox *>())
    {
        x->setFocusPolicy(Qt::StrongFocus);
        x->installEventFilter(wheel);
    }
    update_command();
    //(the size it was last closed at, else as tall as the screen allows)
    QSettings st;
    const QRect avail=screen()?screen()->availableGeometry():QRect(0,0,1366,768);
    resize(opening_size(avail,st.value("settings_window/size").toSize()));
}

QSize SettingsDialog::opening_size(const QRect &avail,const QSize &kept)
{
    const QSize least(880,640);
    //(kept: as it was, within the screen it opens on now (another, smaller
    //one: cut to it); a size too small to use, or none: the first time's)
    if(kept.isValid()&&(kept.width()>=400)&&(kept.height()>=300))
        return kept.boundedTo(avail.size()).expandedTo(QSize(400,300));
    QSize s(qBound(least.width(),(int)(avail.width()*0.55),1040),qMax(least.height(),(int)(avail.height()*0.9)));
    //(a screen under 880x640: all of it)
    return s.boundedTo(avail.size().expandedTo(QSize(400,300)));
}

void SettingsDialog::done(int r)
{
    QSettings().setValue("settings_window/size",size());
    QDialog::done(r);
}

void SettingsDialog::show_command(bool on)
{
    command->setVisible(on);
    command_toggle->setArrowType(on?Qt::DownArrow:Qt::RightArrow);
    if(command_toggle->isChecked()!=on)command_toggle->setChecked(on);
}

bool SettingsDialog::command_shown() const
{
    return command_toggle->isChecked();
}

void SettingsDialog::show_page(int i)
{
    page_list->setCurrentRow(i);
}

void SettingsDialog::turn_on_daily_files()
{
    //(the PPP page, its daily files ticked and the box focused and in view:
    //OK saves it, and asks to restart a receiver running without them)
    show_page(PagePPP);
    obs_daily_on->setChecked(true);
    obs_daily_on->setFocus(Qt::OtherFocusReason);
    for(QWidget *p=obs_daily_on->parentWidget();p;p=p->parentWidget())
        if(QScrollArea *sa=qobject_cast<QScrollArea *>(p))
        {
            sa->ensureWidgetVisible(obs_daily_on);
            break;
        }
}

void SettingsDialog::add_page(const QString &icon,const QString &name,const QString &title,QWidget *w)
{
    //(a page: its title over it, as KDE's settings windows have, and a scroll bar if it's needed)
    QWidget *p=new QWidget();
    QVBoxLayout *l=new QVBoxLayout(p);
    l->setContentsMargins(6,0,0,0);
    QHBoxLayout *h=new QHBoxLayout();
    QLabel *i=new QLabel();
    i->setPixmap(look::icon(icon).pixmap(32,32));
    h->addWidget(i);
    QLabel *t=new QLabel(title);
    QFont f=t->font();
    f.setPointSizeF(f.pointSizeF()*1.3);
    f.setBold(true);
    t->setFont(f);
    h->addWidget(t,1);
    l->addLayout(h);
    QFrame *line=new QFrame();
    line->setFrameShape(QFrame::HLine);
    line->setFrameShadow(QFrame::Sunken);
    l->addWidget(line);
    QScrollArea *sa=new QScrollArea();
    sa->setWidgetResizable(true);
    sa->setFrameShape(QFrame::NoFrame);
    sa->setWidget(w);
    l->addWidget(sa,1);
    pages->addWidget(p);
    new QListWidgetItem(look::icon(icon),name,page_list);
}

QWidget *SettingsDialog::path_row(QLineEdit *&e,const QString &placeholder,const QString &filter,int kind)
{
    QWidget *w=new QWidget();
    QHBoxLayout *h=new QHBoxLayout(w);
    h->setContentsMargins(0,0,0,0);
    e=new QLineEdit();
    e->setPlaceholderText(placeholder);
    e->setClearButtonEnabled(true);
    h->addWidget(e,1);
    QToolButton *b=new QToolButton();
    b->setIcon(look::icon((kind==SaveFile)?"document-save":"document-open"));
    b->setToolTip("choose");
    h->addWidget(b);
    QLineEdit *edit=e;
    connect(b,&QToolButton::clicked,this,[this,edit,filter,kind]
    {
        const QString now=edit->text();
        QString f;
        if(kind==Folder)f=QFileDialog::getExistingDirectory(this,"Choose a folder",now);
        else if(kind==SaveFile)f=QFileDialog::getSaveFileName(this,"Write it to",now,filter);
        else f=QFileDialog::getOpenFileName(this,"Choose",now,filter);
        if(!f.isEmpty())edit->setText(f);
    });
    return w;
}

QWidget *SettingsDialog::page_input()
{
    QWidget *w=new QWidget();
    QVBoxLayout *l=new QVBoxLayout(w);
    QGroupBox *src=new QGroupBox("The input");
    QVBoxLayout *sl=new QVBoxLayout(src);
    in_sdrplay=new QRadioButton("An SDRplay RSP");
    in_file=new QRadioButton("A recording (gnss_recorder's, SDRconnect's or SDRuno's wav)");
    in_raw=new QRadioButton("A raw IQ file");
    in_tcp=new QRadioButton("A TCP server sending raw IQ");
    in_sim=new QRadioButton("The simulator: 6 GPS and 4 Galileo satellites over Auckland (to try things)");
    in_rtlsdr=new QRadioButton("An RTL-SDR dongle");
    in_lc29h=new QRadioButton("A Quectel LC29H GNSS module on a serial port (L1 and L5, its own measurements: no SDR)");
    QButtonGroup *g=new QButtonGroup(w);
    for(QRadioButton *r:{in_sdrplay,in_file,in_raw,in_tcp,in_sim,in_rtlsdr,in_lc29h})
    {
        g->addButton(r);
        sl->addWidget(r);
    }
    //Find devices: the serial ports listened to, read only, for a GNSS
    //module (an LC29H), only when it's clicked (serialprobe.h); what's found
    //below it, an LC29H's "Use it"
    {
        QHBoxLayout *fh=new QHBoxLayout();
        find_b=new QPushButton(look::icon("zoom-in"),"Find devices");
        find_b->setObjectName("find_devices");
        find_b->setToolTip("Listen to the serial ports for a GNSS module. Nothing is sent to them.");
        connect(find_b,&QPushButton::clicked,this,&SettingsDialog::find_devices);
        fh->addWidget(find_b);
        fh->addStretch(1);
        sl->addLayout(fh);
        found_label=new QLabel();
        found_label->setObjectName("found_devices");
        found_label->setWordWrap(true);
        found_label->setTextFormat(Qt::RichText);
        found_label->setTextInteractionFlags(Qt::TextSelectableByMouse|Qt::LinksAccessibleByMouse);
        found_label->hide();
        //("use:PORT|BAUD": the LC29H input, that port and baud rate)
        connect(found_label,&QLabel::linkActivated,this,[this](const QString &link)
        {
            if(!link.startsWith("use:"))return;
            const QString v=link.mid(4);
            const int bar=v.lastIndexOf('|');
            if(bar<=0)return;
            in_lc29h->setChecked(true);
            lc29h_port->setEditText(v.left(bar));
            const int bi=lc29h_baud->findData(v.mid(bar+1).toInt());
            if(bi>=0)lc29h_baud->setCurrentIndex(bi);
        });
        sl->addWidget(found_label);
    }
    l->addWidget(src);
    //the SDRplay
    {
        QGroupBox *b=new QGroupBox("The RSP");
        QFormLayout *f=new QFormLayout(b);
        rf=dspin(1570,1582,3,0.001," MHz");
        rf->setToolTip("its centre frequency: 1575.920 puts L1 500 kHz below it, away from the DC spike");
        f->addRow("Centre frequency:",rf);
        bias_t=new QCheckBox("Power the antenna through the antenna socket (bias-T)");
        bias_t->setObjectName("bias_t");
        bias_t->setToolTip("for an active antenna (on by default: GNSS antennas nearly always are); not with anything that shorts DC. "
                           "The RSP1A and RSP1B only");
        f->addRow(bias_t);
        lna=spin(0,8,"");
        lna->setToolTip("0 is the most gain, 8 the least (default 3)");
        f->addRow("LNA state:",lna);
        gain=new QComboBox();
        gain->addItem("The RSP's AGC",true);
        gain->addItem("A fixed gain reduction",false);
        f->addRow("IF gain:",gain);
        agc_dbfs=spin(-60,-10," dBFS");
        agc_dbfs->setToolTip("the level the AGC holds the signal at (default -30)");
        f->addRow("AGC level:",agc_dbfs);
        gr=spin(20,59," dB");
        f->addRow("Gain reduction:",gr);
        sdr_rate=new QComboBox();
        sdr_rate->addItem("8 MS/s",8000);
        sdr_rate->addItem("4 MS/s (about half the CPU)",4000);
        sdr_rate->setToolTip("8 MS/s is best; 4 MS/s for a slower computer that can't keep up (the log says if samples\n"
                             "were lost or dropped). The IF filter is narrowed to suit (5 MHz at 4 MS/s)");
        f->addRow("Sample rate:",sdr_rate);
        bandwidth=new QComboBox();
        for(int k:{8000,7000,6000,5000})bandwidth->addItem(QString("%1 MHz").arg(k/1000),k);
        f->addRow("IF filter:",bandwidth);
        serial=new QLineEdit();
        serial->setPlaceholderText("the only one");
        f->addRow("Which RSP (serial):",serial);
        auto gains=[this]{const bool agc=gain->currentData().toBool();agc_dbfs->setEnabled(agc);gr->setEnabled(!agc);};
        connect(gain,&QComboBox::currentIndexChanged,this,gains);
        gains();
        in_boxes.push_back(b);
        l->addWidget(b);
    }
    //a recording
    {
        QGroupBox *b=new QGroupBox("The recording");
        QFormLayout *f=new QFormLayout(b);
        f->addRow("File:",path_row(file,"a wav file","wav recordings (*.wav *.WAV);;everything (*)",OpenFile));
        file_offset=dspin(0,1e6,1,1," s");
        f->addRow("Start at:",file_offset);
        f->addRow(note("Its start time and frequency come from the file (gnss_recorder's comment, or the name SDRconnect and SDRuno give it)."));
        in_boxes.push_back(b);
        l->addWidget(b);
    }
    //raw IQ, a file
    {
        QGroupBox *b=new QGroupBox("The raw IQ file");
        QFormLayout *f=new QFormLayout(b);
        f->addRow("File:",path_row(raw,"interleaved I and Q","everything (*)",OpenFile));
        in_boxes.push_back(b);
        l->addWidget(b);
    }
    //raw IQ, TCP
    {
        QGroupBox *b=new QGroupBox("The TCP server");
        QFormLayout *f=new QFormLayout(b);
        tcp=new QLineEdit();
        tcp->setPlaceholderText("host:port");
        f->addRow("Server:",tcp);
        in_boxes.push_back(b);
        l->addWidget(b);
    }
    //the simulator
    {
        QGroupBox *b=new QGroupBox("The simulator");
        QFormLayout *f=new QFormLayout(b);
        sim_seconds=spin(10,3600," s");
        f->addRow("Simulate:",sim_seconds);
        in_boxes.push_back(b);
        l->addWidget(b);
    }
    //an RTL-SDR (after the others: in_boxes goes by the buttons' order)
    {
        QGroupBox *b=new QGroupBox("The RTL-SDR");
        QFormLayout *f=new QFormLayout(b);
        rtl_rf=dspin(1570,1582,3,0.001," MHz");
        rtl_rf->setToolTip("its centre frequency (default 1575.420, L1): the receiver works out where its tuner really puts it");
        f->addRow("Centre frequency:",rtl_rf);
        rtl_bias_t=new QCheckBox("Power the antenna through the antenna socket (bias-T)");
        rtl_bias_t->setObjectName("rtl_bias_t");
        rtl_bias_t->setToolTip("on by default, for an active antenna: only a dongle with one (an RTL-SDR Blog V3 or V4); otherwise "
                               "untick it and put a bias-T between it and the antenna");
        f->addRow(rtl_bias_t);
        rtl_gain_auto=new QCheckBox("Gain chosen at the start (about 23 of 128 rms, no clipping)");
        f->addRow(rtl_gain_auto);
        rtl_gain=dspin(0,50,1,1," dB");
        f->addRow("Fixed gain:",rtl_gain);
        rtl_rate=dspin(1,3.2,3,0.048," MS/s");
        rtl_rate->setToolTip("2.4 MS/s is the most without losing samples");
        f->addRow("Sample rate:",rtl_rate);
        rtl_serial=new QLineEdit();
        rtl_serial->setPlaceholderText("the only one");
        f->addRow("Which dongle (serial):",rtl_serial);
        f->addRow(note("8 bit at up to 2.4 MS/s: GPS C/A as well as an RSP, Galileo and BeiDou a little weaker. Interpolated x3 for the tracking."));
        connect(rtl_gain_auto,&QCheckBox::toggled,this,[this](bool on){rtl_gain->setEnabled(!on);});
        in_boxes.push_back(b);
        l->addWidget(b);
    }
    //an LC29H (after the RTL-SDR: in_boxes goes by the buttons' order)
    {
        QGroupBox *b=new QGroupBox("The LC29H");
        QFormLayout *f=new QFormLayout(b);
        lc29h_port=new QComboBox();
        lc29h_port->setEditable(true);
        lc29h_port->setToolTip("its USB serial adapter's port: COM5 on Windows, /dev/ttyUSB0 on Linux");
        QToolButton *refresh=new QToolButton();
        refresh->setIcon(look::icon("view-refresh"));
        refresh->setToolTip("list the serial ports there are now");
        connect(refresh,&QToolButton::clicked,this,[this]{list_serial_ports();});
        QHBoxLayout *pr=new QHBoxLayout();
        pr->setContentsMargins(0,0,0,0);
        pr->addWidget(lc29h_port,1);
        pr->addWidget(refresh);
        QWidget *pw=new QWidget();
        pw->setLayout(pr);
        f->addRow("Serial port:",pw);
        lc29h_baud=new QComboBox();
        for(int x:{115200,460800,921600,230400,38400,9600})lc29h_baud->addItem(QString::number(x),x);
        lc29h_baud->setToolTip("the module's: 115200 unless it's been changed (Waveshare's boards: 460800). Others are tried if it says nothing readable");
        f->addRow("Baud rate:",lc29h_baud);
        f->addRow("Keep what it sends:",path_row(lc29h_record,"no","raw bytes (*.bin);;everything (*)",SaveFile));
        f->addRow(note("Its raw measurements (MSM7, once a second) go through this receiver's own fixes and RTK; its own position (its own RTK, with the same corrections sent to it) shows beside them. "
                       "It needs an L1+L5 antenna. Its settings are sent every start, not saved in it."));
        in_boxes.push_back(b);
        l->addWidget(b);
    }
    raw_box=new QGroupBox("The raw samples");
    {
        QFormLayout *f=new QFormLayout(raw_box);
        format=new QComboBox();
        format->addItem("16 bit signed (s16)","s16");
        format->addItem("8 bit unsigned (u8, rtl_sdr's)","u8");
        format->addItem("32 bit float (f32)","f32");
        f->addRow("Format:",format);
        rate=dspin(1,20,3,0.5," MS/s");
        f->addRow("Sample rate:",rate);
    }
    l->addWidget(raw_box);
    QGroupBox *more=new QGroupBox("For any input");
    QFormLayout *mf=new QFormLayout(more);
    realtime=new QCheckBox("No faster than real time (a file or the simulator played as if live)");
    mf->addRow(realtime);
    seconds=dspin(0,1e7,1,10," s");
    seconds->setSpecialValueText("all of it");
    mf->addRow("Use:",seconds);
    tuner_offset=new QLineEdit();
    tuner_offset->setPlaceholderText("from the RSP's frequency or the file's name, else -11000");
    tuner_offset->setToolTip("the frequency the SDR was tuned to minus L1 (1575.42 MHz), in Hz");
    mf->addRow("Tuner offset (Hz):",tuner_offset);
    l->addWidget(more);
    l->addStretch();
    auto which=[this]
    {
        const int i=in_sdrplay->isChecked()?0:(in_file->isChecked()?1:(in_raw->isChecked()?2:(in_tcp->isChecked()?3:(in_sim->isChecked()?4:(in_rtlsdr->isChecked()?5:6)))));
        for(int k=0;k<in_boxes.size();k++)in_boxes[k]->setVisible(k==i);
        raw_box->setVisible((i==2)||(i==3));
        realtime->setEnabled((i==1)||(i==2)||(i==4));
        tuner_offset->setEnabled(i!=6);
    };
    for(QRadioButton *r:{in_sdrplay,in_file,in_raw,in_tcp,in_sim,in_rtlsdr,in_lc29h})connect(r,&QRadioButton::toggled,this,which);
    return w;
}

//the serial ports there are now, from the receiver (--list-serial: its
//name, a tab, what it is), into the LC29H's port list
void SettingsDialog::list_serial_ports()
{
    const QString keep=lc29h_port->currentText();
    QString prog=program?program->text().trimmed():QString();
    if(prog.isEmpty())prog=ReceiverSettings().find_program();
    QStringList items;
    if(!prog.isEmpty())
    {
        QProcess p;
        p.start(prog,{"--list-serial"});
        if(p.waitForFinished(3000))
        {
            for(const QString &line:QString::fromUtf8(p.readAllStandardOutput()).split('\n',Qt::SkipEmptyParts))
            {
                const QStringList f=line.trimmed().split('\t');
                if(f.isEmpty()||f[0].isEmpty())continue;
                items<<((f.size()>1)&&!f[1].trimmed().isEmpty()?f[0]+"  "+f[1].trimmed():f[0]);
            }
        }
        else p.kill();
    }
    lc29h_port->blockSignals(true);
    lc29h_port->clear();
    lc29h_port->addItems(items);
    lc29h_port->setEditText(keep);
    lc29h_port->blockSignals(false);
}

QStringList SettingsDialog::serial_port_names()
{
    QStringList names;
    QString prog=program?program->text().trimmed():QString();
    if(prog.isEmpty())prog=ReceiverSettings().find_program();
    if(!prog.isEmpty())
    {
        //(the receiver's list: it names them without opening any)
        QProcess p;
        p.start(prog,{"--list-serial"});
        if(p.waitForFinished(3000))
            for(const QString &line:QString::fromUtf8(p.readAllStandardOutput()).split('\n',Qt::SkipEmptyParts))
            {
                const QString n=line.trimmed().section('\t',0,0).trimmed();
                if(!n.isEmpty())names<<n;
            }
        else p.kill();
    }
#ifdef Q_OS_LINUX
    if(names.isEmpty())
        for(const QString &n:QDir("/dev").entryList({"ttyUSB*","ttyACM*"},QDir::System|QDir::Files|QDir::Readable|QDir::Writable,QDir::Name))
            names<<"/dev/"+n;
#endif
    names.removeDuplicates();
    return names;
}

void SettingsDialog::find_devices()
{
    if(!find_b->isEnabled())return;
    const QStringList names=port_lister?port_lister():serial_port_names();
    found.clear();
    found_label->show();
    if(names.isEmpty())
    {
        found_label->setText("No serial ports here: a module's USB serial adapter shows as /dev/ttyUSB0 (Linux) or COM5 (Windows) "
                             "once it's plugged in.");
        return;
    }
    found_label->setText(QString("Listening to %1 serial port%2, read only (nothing is sent to them)...")
                         .arg(names.size()).arg((names.size()==1)?"":"s"));
    find_b->setEnabled(false);
    QApplication::setOverrideCursor(Qt::BusyCursor);
    //(in a thread of its own, a second or so a baud rate: the window answers meanwhile)
    QVector<serialprobe::Port> ports;
    const QStringList skip=ports_in_use;
    const int ms=probe_ms;
    QEventLoop loop;
    QThread *t=QThread::create([&ports,names,skip,ms]{ports=serialprobe::probe_all(names,skip,ms);});
    connect(t,&QThread::finished,&loop,&QEventLoop::quit);
    t->start();
    loop.exec();
    t->wait();
    delete t;
    QApplication::restoreOverrideCursor();
    find_b->setEnabled(true);
    found=ports;
    QStringList lines;
    const serialprobe::Port *best=nullptr;
    for(const serialprobe::Port &p:found)
    {
        const bool lc=(p.state=="found")&&serialprobe::lc29h(p.heard);
        lines<<(lc?"<b>"+p.text.toHtmlEscaped()+"</b>":p.text.toHtmlEscaped());
        if(lc&&!best)best=&p;
    }
    QString h=lines.join("<br>");
    if(best)h+=QString("<br><a href='use:%1|%2'>Use the LC29H on %3 at %2</a>").arg(best->name.toHtmlEscaped()).arg(best->baud)
               .arg(best->name.toHtmlEscaped());
    found_label->setText(h);
}

QWidget *SettingsDialog::page_satellites()
{
    QWidget *w=new QWidget();
    QVBoxLayout *l=new QVBoxLayout(w);
    QGroupBox *sys=new QGroupBox("The systems (searched for and tracked)");
    QVBoxLayout *sl=new QVBoxLayout(sys);
    gps=new QCheckBox("GPS (L1 C/A)");
    galileo=new QCheckBox("Galileo (E1)");
    beidou=new QCheckBox("BeiDou (B1C, the BDS-3 satellites)");
    qzss=new QCheckBox("QZSS (Japan's, found by the GPS search)");
    l1c=new QCheckBox("L1C too (GPS III's and QZSS's: its pilot, no half cycles)");
    l1c->setToolTip("Track L1C as well as L1 C/A on the GPS and QZSS satellites that send it: a sharper code, and no "
        "half cycle slips (--l1c).");
    for(QCheckBox *c:{gps,galileo,beidou,qzss,l1c})sl->addWidget(c);
    connect(gps,&QCheckBox::toggled,qzss,&QCheckBox::setEnabled);
    connect(gps,&QCheckBox::toggled,l1c,&QCheckBox::setEnabled);
    QFormLayout *sf=new QFormLayout();
    sbas=new QComboBox();
    sbas->setEditable(true);
    //each SBAS, given to the receiver by its name (--sbas WAAS: all its
    //satellites), with its satellites' PRNs as gps.gov's L1 C/A PRN code
    //assignments of January 2026 have them (they change as satellites are
    //replaced; the receiver has the same list)
    struct System
    {
        const char *name,*shown,*where,*prns;
    };
    static const System systems[]={
        {"A-SBAS","A-SBAS","Algeria","148"},
        {"ANGA","ANGA (ASECNA)","Africa and the Indian Ocean","120, 147"},
        {"BDSBAS","BDSBAS","China","130, 143, 144"},
        {"EGNOS","EGNOS","Europe","121, 123, 136, 150"},
        {"GAGAN","GAGAN","India","127, 128, 132"},
        {"KASS","KASS","Korea","134, 142"},
        {"MSAS","MSAS","Japan","129, 137, 139"},
        {"Pak-SBAS","Pak-SBAS","Pakistan","145"},
        {"SDCM","SDCM","Russia","125, 140, 141"},
        {"SouthPAN","SouthPAN","Australia and New Zealand","122, 124"},
        {"UK SBAS","UK SBAS","the United Kingdom","158"},
        {"WAAS","WAAS","North America","131, 133, 135, 138"},
    };
    sbas->addItem("auto: whichever covers you","auto");
    sbas->addItem("off","off");
    for(const System &x:systems)sbas->addItem(QString("%1: %2 (%3)").arg(x.shown,x.where,x.prns),x.name);
    sbas->setToolTip("Auto uses whichever system covers you best. Or choose one, or type names or PRNs with commas "
        "between, e.g. 122,124.");
    sf->addRow("SBAS:",sbas);
    sbas_service_area=new QCheckBox("Stop tracking SBAS satellites whose service area leaves you out");
    sbas_service_area->setToolTip("Stop tracking an SBAS satellite whose service area doesn't reach you: it saves about a tenth of "
        "the receiver's CPU for two of them.");
    sf->addRow("",sbas_service_area);
    connect(sbas,&QComboBox::currentTextChanged,this,[this](const QString &){sbas_service_area->setEnabled(combo_value(sbas)=="auto");});
    sl->addLayout(sf);
    l->addWidget(sys);
    QGroupBox *warm=new QGroupBox("The start (the satellites in view are predicted, so they're found quickly)");
    QFormLayout *wf=new QFormLayout(warm);
    QWidget *ar=new QWidget();
    QHBoxLayout *ah=new QHBoxLayout(ar);
    ah->setContentsMargins(0,0,0,0);
    approx=new QLineEdit();
    approx->setPlaceholderText("the last fix");
    approx->setToolTip("LAT,LON,H, within a few km. H is above the ellipsoid, or above EGM96 sea level with msl after it "
        "(21msl).");
    ah->addWidget(approx,1);
    ah->addWidget(places_button(approx,false));
    wf->addRow("Roughly where:",ar);
    time=new QLineEdit();
    time->setPlaceholderText("the recording's start, or the clock");
    time->setToolTip("UTC, YYYY-MM-DDTHH:MM:SS");
    wf->addRow("Roughly when (UTC):",time);
    wf->addRow("Almanac (YUMA):",path_row(almanac,"none","YUMA almanacs (*.alm *.txt);;everything (*)",OpenFile));
    wf->addRow("Nav file (RINEX):",path_row(nav,"none: the nav data comes from the satellites","RINEX nav (*.rnx *.nav *.??n *.??p *.??l);;everything (*)",OpenFile));
    cold=new QCheckBox("A cold start (no prediction: search everything)");
    wf->addRow(cold);
    l->addWidget(warm);
    l->addStretch();
    return w;
}

QWidget *SettingsDialog::page_positions()
{
    QWidget *w=new QWidget();
    QVBoxLayout *l=new QVBoxLayout(w);
    QGroupBox *how=new QGroupBox("The solution");
    QFormLayout *hf=new QFormLayout(how);
    dynamics=new QComboBox();
    dynamics->addItem("Static: the antenna stays put (the steadiest)","static");
    dynamics->addItem("Walking","walk");
    dynamics->addItem("In a car","car");
    dynamics->setToolTip("how the antenna moves: for the navigation filter, and the carrier loops' noise and bandwidth");
    hf->addRow("The antenna:",dynamics);
    fix_rate=new QComboBox();
    fix_rate->addItem("1 a second",1);
    fix_rate->addItem("2 a second",2);
    fix_rate->addItem("5 a second",5);
    fix_rate->addItem("10 a second",10);
    fix_rate->setToolTip("How often positions go to the map, the Navigate and RTK tabs and the NMEA output. Faster looks "
        "smoother when moving; it doesn't fix sooner.");
    hf->addRow("Positions:",fix_rate);
    solver=new QComboBox();
    solver->addItem("The navigation filter (Kalman)","filter");
    solver->addItem("Least squares, each epoch on its own","least-squares");
    solver->addItem("GRAPHIC: code and carrier together (settles over 20 to 30 minutes)","graphic");
    hf->addRow("Positions from:",solver);
    iono=new QComboBox();
    iono->addItem("Automatic: the best for each satellite at each moment","auto");
    iono->addItem("Klobuchar (GPS's model) for every satellite","klobuchar");
    iono->addItem("NeQuick G (Galileo's model) for every satellite","nequick");
    iono->addItem("BDGIM (BeiDou's model) for every satellite","bdgim");
    iono->addItem("Measured from two bands, always (an LC29H's; for testing)","dual");
    iono->setToolTip("How the ionosphere's delay is taken off. Automatic is best: an LC29H measures it from its two "
        "bands, an SDR uses the best model the satellites broadcast. The other choices are for comparing.");
    hf->addRow("Ionosphere:",iono);
    smoothing=dspin(0,1000,0,10," s");
    smoothing->setSpecialValueText("none");
    smoothing->setToolTip("carrier smoothing of the pseudoranges (Hatch filter)");
    hf->addRow("Smoothing:",smoothing);
    l->addWidget(how);
    QGroupBox *use=new QGroupBox("The satellites in the positions");
    QFormLayout *uf=new QFormLayout(use);
    QWidget *sr=new QWidget();
    QHBoxLayout *sh=new QHBoxLayout(sr);
    sh->setContentsMargins(0,0,0,0);
    fix_gps=new QCheckBox("GPS");
    fix_galileo=new QCheckBox("Galileo");
    fix_beidou=new QCheckBox("BeiDou");
    for(QCheckBox *c:{fix_gps,fix_galileo,fix_beidou})sh->addWidget(c);
    sh->addStretch();
    uf->addRow("Systems:",sr);
    uf->addRow(note("Every satellite tracked is still in the observations file."));
    //(each mask with how far under it a satellite in the fix stays in: else
    //one near a mask comes in and out of the fix, and the fix steps each time)
    auto mask_row=[&](QDoubleSpinBox *mask,QDoubleSpinBox *hyst)
    {
        QWidget *r=new QWidget();
        QHBoxLayout *h=new QHBoxLayout(r);
        h->setContentsMargins(0,0,0,0);
        h->addWidget(mask);
        h->addWidget(new QLabel("hysteresis"));
        h->addWidget(hyst);
        h->addStretch();
        hyst->setToolTip("A satellite joins the fix at the mask, and once in it stays in until it's this far under the mask");
        return r;
    };
    el_mask=dspin(0,40,1,1,QString::fromUtf8("°"));
    el_hyst=dspin(0,10,1,0.5,QString::fromUtf8("°"));
    uf->addRow("Elevation mask:",mask_row(el_mask,el_hyst));
    cn0_mask=dspin(10,45,1,1," dB-Hz");
    cn0_hyst=dspin(0,10,1,0.5," dB");
    uf->addRow("C/N0 mask:",mask_row(cn0_mask,cn0_hyst));
    cn0_deficit=new QCheckBox("Weight down satellites much weaker than their elevation should give");
    cn0_deficit->setToolTip("the direct signal blocked by buildings or trees, so the pseudorange can be metres out; hurts where weak satellites are just weak");
    uf->addRow(cn0_deficit);
    l->addWidget(use);
    QGroupBox *cmp=new QGroupBox("Compare with");
    QFormLayout *cf=new QFormLayout(cmp);
    QWidget *rr=new QWidget();
    QHBoxLayout *rh=new QHBoxLayout(rr);
    rh->setContentsMargins(0,0,0,0);
    ref=new QLineEdit();
    ref->setPlaceholderText("nothing");
    ref->setToolTip("LAT,LON,H. H is above the ellipsoid, or above EGM96 sea level with msl after it (21msl).");
    rh->addWidget(ref,1);
    rh->addWidget(places_button(ref,true));
    cf->addRow("Known position:",rr);
    l->addWidget(cmp);
    l->addStretch();
    return w;
}

QWidget *SettingsDialog::page_output()
{
    QWidget *w=new QWidget();
    QVBoxLayout *l=new QVBoxLayout(w);
    //(a path_row with where the receiver writes its file (or folder of
    //files) under it, when the name doesn't say: one without a folder is
    //in the home folder, which the receiver is started in (ReceiverProcess);
    //"-" is its own output, which goes to its log. E is made here, by
    //path_row, before it's used)
    auto written_row=[this](QLineEdit *&e,const QString &placeholder,const QString &filter,int kind)
    {
        QWidget *r=new QWidget();
        QVBoxLayout *v=new QVBoxLayout(r);
        v->setContentsMargins(0,0,0,0);
        v->setSpacing(1);
        v->addWidget(path_row(e,placeholder,filter,kind));
        QLabel *where=note(QString());
        where->setTextInteractionFlags(Qt::TextSelectableByMouse);
        v->addWidget(where);
        const bool folder=(kind==Folder);
        auto show=[where,folder](const QString &typed)
        {
            const QString t=typed.trimmed();
            QString s;
            if(t=="-")s="To the receiver's output (its log)";
            else if(!t.isEmpty()&&QDir::isRelativePath(t))s=QString(folder?"Written in %1":"Written to %1").arg(pppjob::receiver_path(t));
            where->setText(s);
            where->setVisible(!s.isEmpty());
        };
        QObject::connect(e,&QLineEdit::textChanged,where,show);
        show(e->text());
        return r;
    };
    //(each run's own files. The daily RINEX files are the PPP page's)
    QGroupBox *files=new QGroupBox("Files each run writes");
    QFormLayout *ff=new QFormLayout(files);
    ff->addRow("Observations (RINEX 3):",written_row(obs,"none","RINEX observations (*.obs *.rnx);;everything (*)",SaveFile));
    obs->setToolTip("one RINEX 3 observation file a run, at its own interval, from an SDR. From an LC29H none is written yet: "
                    "what it sends is kept beside it instead (NAME.time.lc29h.bin), to play back");
    obs_interval=dspin(0.1,60,1,1," s");
    obs_interval->setToolTip("the Observations file's interval (the daily files have their own: Settings, PPP)");
    ff->addRow("Every:",obs_interval);
    //(only with an Observations file: set_from's name enables it)
    connect(obs,&QLineEdit::textChanged,this,[this](const QString &t){obs_interval->setEnabled(!t.trimmed().isEmpty());});
    obs_interval->setEnabled(false);
    //(where the daily files' controls were: they're on the PPP page now,
    //beside the folder PPP processes)
    QLabel *daily=new QLabel(QString("<a href=\"ppp\">Settings → PPP</a>"));
    daily->setTextInteractionFlags(Qt::LinksAccessibleByMouse|Qt::LinksAccessibleByKeyboard);
    daily->setToolTip("one RINEX 3.05 file a GPS day for PPP: their switch, folder and interval are on the PPP page, "
                      "beside the folder PPP processes");
    connect(daily,&QLabel::linkActivated,this,[this]{show_page(PagePPP);});
    ff->addRow("Daily RINEX files for PPP:",daily);
    ff->addRow("Nav data at the end:",written_row(nav_out,"none","RINEX nav (*.rnx *.nav);;everything (*)",SaveFile));
    nav_out_version=new QComboBox();
    nav_out_version->addItem("RINEX 3.04 (BeiDou's B1C ephemerides fitted to B1I's form)",3);
    nav_out_version->addItem("RINEX 4.02 (each as it was sent, BeiDou's BDGIM and time offsets too)",4);
    nav_out_version->setToolTip("RINEX 3 is what most programs read (RTKLIB 2.4.3 doesn't read 4). RINEX 4 keeps B1C's ephemerides exactly");
    ff->addRow("Its version:",nav_out_version);
    ff->addRow("NMEA (GGA, RMC):",written_row(nmea,"none","NMEA (*.nmea *.txt);;everything (*)",SaveFile));
    ff->addRow("SBAS messages:",written_row(sbas_log,"none","SBAS messages, EMS (*.ems);;everything (*)",SaveFile));
    sbas_log->setToolTip("every SBAS message decoded, added to the end of this file (EMS, the EGNOS Message Server's format): gnss_postproc --sbas uses them");
    ff->addRow("CSV for plotting:",written_row(csv_dir,"none","",Folder));
    ff->addRow(note(QString("A name without a folder is written in the home folder, %1: the receiver is started there.")
                    .arg(QDir::toNativeSeparators(QDir::homePath()))));
    l->addWidget(files);
    //(NMEA over TCP: a phone's or tablet's GIS app takes the positions from
    //it, QField's TCP receiver)
    QGroupBox *apps=new QGroupBox("NMEA over TCP (a phone's GIS app: QField)");
    QFormLayout *af=new QFormLayout(apps);
    nmea_tcp=new QCheckBox("Serve the positions as NMEA over TCP");
    nmea_tcp->setToolTip("NMEA 4.11 at the fix rate: GGA, RMC, GST (the accuracy), VTG, and once a second GSA and GSV (the satellites used and "
                         "in view); at most 8 apps at once, one that falls behind dropped");
    af->addRow(nmea_tcp);
    nmea_tcp_port=spin(1,65535,"");
    nmea_tcp_port->setToolTip("10110 is NMEA's");
    af->addRow("Port:",nmea_tcp_port);
    QWidget *nr=new QWidget();
    QHBoxLayout *nh=new QHBoxLayout(nr);
    nh->setContentsMargins(0,0,0,0);
    nmea_tcp_listen_mode=new QComboBox();
    nmea_tcp_listen_mode->addItem("This computer only");
    nmea_tcp_listen_mode->addItem("Every address");
    nmea_tcp_listen_mode->addItem("One address:");
    nmea_tcp_listen_mode->setToolTip("Where apps can connect from: this computer only, every address, or one of its addresses.");
    //(One address: this computer's own, each with what it is, Tailscale's
    //first; typing one is allowed too)
    nmea_tcp_listen=new QComboBox();
    nmea_tcp_listen->setObjectName("nmea_tcp_listen");
    nmea_tcp_listen->setEditable(true);
    nmea_tcp_listen->setInsertPolicy(QComboBox::NoInsert);
    for(const ListenChoice &c:listen_choices(this_computers_addresses()))
        nmea_tcp_listen->addItem(c.label.isEmpty()?c.address:(c.address+" ("+c.label+")"),c.address);
    nmea_tcp_listen->setCurrentIndex(-1);
    nmea_tcp_listen->lineEdit()->setPlaceholderText("an address of this computer's: 192.168.1.10, or Tailscale's 100.x.y.z");
    nmea_tcp_listen->setToolTip("this computer's addresses (Tailscale's first: a phone on Tailscale reaches it from anywhere, and only "
                                "your Tailscale devices can), or type one");
    //(One address chosen with none yet: Tailscale's suggested, when there is one)
    connect(nmea_tcp_listen_mode,&QComboBox::currentIndexChanged,this,[this](int i)
    {
        if((i==2)&&combo_value(nmea_tcp_listen).isEmpty()&&(nmea_tcp_listen->count()>0)&&
           nmea_tcp_listen->itemText(0).endsWith("(Tailscale)"))
        {
            nmea_tcp_listen->setCurrentIndex(-1);
            nmea_tcp_listen->setCurrentIndex(0);
        }
    });
    nh->addWidget(nmea_tcp_listen_mode);
    nh->addWidget(nmea_tcp_listen,1);
    af->addRow("Listen on:",nr);
    nmea_extra=new QCheckBox("Also write these sentences to the NMEA file");
    nmea_extra->setToolTip("the NMEA file (above) then has what the apps get, NMEA 4.11 (GNGGA, GNRMC, GSA, GSV, GST, VTG), "
                           "not GPGGA and GPRMC alone");
    af->addRow(nmea_extra);
    nmea_tcp_open=note(QString());
    nmea_tcp_open->setStyleSheet("color:#c62828");
    af->addRow(nmea_tcp_open);
    af->addRow(note("In QField 2.6 or later: Settings, Positioning, add a TCP receiver with this computer's address as the phone or tablet "
                    "reaches it (the local network's, a hotspot's, Tailscale's) and this port. Its accuracy is GST's.\n"
                    "QField takes the positions as WGS84. In New Zealand, RTK from LINZ's PositioNZ-RT gives NZGD2000, which New Zealand's "
                    "map data are in and treat as WGS84, so the two line up. (The receiver's own fix, without RTK, is WGS84 now: about a "
                    "metre from NZGD2000.)"));
    auto nmea_on=[this]
    {
        const bool on=nmea_tcp->isChecked();
        nmea_tcp_port->setEnabled(on);
        nmea_tcp_listen_mode->setEnabled(on);
        nmea_tcp_listen->setEnabled(on&&(nmea_tcp_listen_mode->currentIndex()==2));
        nmea_extra->setEnabled(!nmea->text().trimmed().isEmpty());
        //(beyond this computer: no password, said plainly)
        const int m=nmea_tcp_listen_mode->currentIndex();
        const bool open=on&&(m!=0);
        QString t;
        if(open)t="No password (NMEA has none): anyone who can reach port "+QString::number(nmea_tcp_port->value())+
                  ((m==2)?QString(" on that address"):QString(" (the local network, a hotspot, a VPN's such as Tailscale's, the "
                                                              "internet if the port is forwarded)"))+" gets the antenna's positions.";
        //(one address that isn't this computer's (now): a saved one from a
        //network it's left, Tailscale off; the receiver couldn't listen there)
        const QString one=combo_value(nmea_tcp_listen);
        if(on&&(m==2)&&!one.isEmpty()&&!is_this_computers(one))
            t+="\n"+one+" isn't one of this computer's addresses now (Tailscale off, or a network it has left?): the receiver couldn't "
               "listen there, and wouldn't start. Pick one from the list.";
        nmea_tcp_open->setText(t);
        nmea_tcp_open->setVisible(!t.isEmpty());
    };
    connect(nmea_tcp,&QCheckBox::toggled,this,nmea_on);
    connect(nmea_tcp_listen_mode,&QComboBox::currentIndexChanged,this,nmea_on);
    connect(nmea_tcp_listen,&QComboBox::editTextChanged,this,nmea_on);
    connect(nmea_tcp_port,&QSpinBox::valueChanged,this,nmea_on);
    connect(nmea,&QLineEdit::textChanged,this,nmea_on);
    nmea_on();
    l->addWidget(apps);
    QGroupBox *state=new QGroupBox("What it remembers (nav data, almanacs, the last fix, what it's learnt about the receiver)");
    QFormLayout *sf=new QFormLayout(state);
    sf->addRow("Kept in:",path_row(state_dir,"~/.gnss_receiver","",Folder));
    state_dir->setToolTip("each input has a state of its own in this folder: an SDRplay's (by its serial), a recording's,\n"
                          "a raw file's, TCP's and the simulator's, as what one learns about its receiver isn't another's");
    no_state=new QCheckBox("Don't load or save it");
    sf->addRow(no_state);
    connect(no_state,&QCheckBox::toggled,this,[this](bool b){state_dir->parentWidget()->setEnabled(!b);update_state_here();});
    state_here=new QLabel();
    state_here->setTextInteractionFlags(Qt::TextSelectableByMouse);
    state_here->setWordWrap(true);
    sf->addRow("This input's:",state_here);
    QHBoxLayout *bl=new QHBoxLayout();
    forget_device=new QPushButton(look::icon("edit-clear-history"),"Forget this receiver");
    forget_device->setToolTip("Forget what was learnt about this SDR and antenna (its oscillator's offset and signal delays), "
        "for new ones. The satellites' data and the last fix stay.");
    delete_state=new QPushButton(look::icon("dialog-warning"),"Delete everything");
    delete_state->setToolTip("delete this input's state: what it's learnt and the satellites' data (its next start is a cold one)");
    bl->addWidget(forget_device);
    bl->addWidget(delete_state);
    bl->addStretch();
    sf->addRow(bl);
    connect(forget_device,&QPushButton::clicked,this,[this]{clear_state(true);});
    connect(delete_state,&QPushButton::clicked,this,[this]{clear_state(false);});
    l->addWidget(state);
    l->addStretch();
    return w;
}

QWidget *SettingsDialog::page_base()
{
    QWidget *w=new QWidget();
    QVBoxLayout *l=new QVBoxLayout(w);
    QGroupBox *cas=new QGroupBox("NTRIP caster");
    QFormLayout *cf=new QFormLayout(cas);
    ntrip=new QCheckBox("Serve RTCM 3 to NTRIP clients");
    ntrip->setToolTip("phones' NTRIP apps, RTKLIB, other receivers connect straight to this computer (NTRIP 1 and 2)");
    cf->addRow(ntrip);
    ntrip_port=spin(1,65535,"");
    ntrip_port->setToolTip("2101 is NTRIP's");
    cf->addRow("Port:",ntrip_port);
    ntrip_mount=new QLineEdit();
    ntrip_mount->setPlaceholderText("GNSS");
    cf->addRow("Mountpoint:",ntrip_mount);
    ntrip_user=new QLineEdit();
    ntrip_user->setPlaceholderText("anyone can connect");
    cf->addRow("User:",ntrip_user);
    ntrip_password=new QLineEdit();
    ntrip_password->setEchoMode(QLineEdit::Password);
#ifdef Q_OS_WIN
    ntrip_password->setToolTip("kept in the GUI's settings protected with Windows' own encryption for your account (DPAPI), and given to the receiver in its environment, not on its command line");
#else
    ntrip_password->setToolTip("kept in the GUI's settings file, which only your account can read (mode 0600), and given to the receiver in its environment, not on its command line");
#endif
    cf->addRow("Password:",ntrip_password);
    //(where clients can connect from)
    QWidget *lr=new QWidget();
    QHBoxLayout *lh=new QHBoxLayout(lr);
    lh->setContentsMargins(0,0,0,0);
    ntrip_listen_mode=new QComboBox();
    ntrip_listen_mode->addItem("Every address");
    ntrip_listen_mode->addItem("This computer only");
    ntrip_listen_mode->addItem("One address:");
    ntrip_listen_mode->setToolTip("Where clients can connect from: every address, this computer only, or one of its addresses.");
    //(One address: as NMEA over TCP's (the user, 9 Dec: "make the one
    //address on the ntrip caster behave the same"): this computer's own,
    //each with what it is, Tailscale's first and suggested; typing one is
    //allowed too)
    ntrip_listen=new QComboBox();
    ntrip_listen->setObjectName("ntrip_listen");
    ntrip_listen->setEditable(true);
    ntrip_listen->setInsertPolicy(QComboBox::NoInsert);
    for(const ListenChoice &c:listen_choices(this_computers_addresses()))
        ntrip_listen->addItem(c.label.isEmpty()?c.address:(c.address+" ("+c.label+")"),c.address);
    ntrip_listen->setCurrentIndex(-1);
    ntrip_listen->lineEdit()->setPlaceholderText("an address of this computer's: 192.168.1.10, or Tailscale's 100.x.y.z");
    ntrip_listen->setToolTip("this computer's addresses (Tailscale's first: a rover on Tailscale reaches it from anywhere, and only "
                             "your Tailscale devices can), or type one");
    connect(ntrip_listen_mode,&QComboBox::currentIndexChanged,this,[this](int i)
    {
        if((i==2)&&combo_value(ntrip_listen).isEmpty()&&(ntrip_listen->count()>0)&&
           ntrip_listen->itemText(0).endsWith("(Tailscale)"))
        {
            ntrip_listen->setCurrentIndex(-1);
            ntrip_listen->setCurrentIndex(0);
        }
    });
    lh->addWidget(ntrip_listen_mode);
    lh->addWidget(ntrip_listen,1);
    cf->addRow("Listen on:",lr);
    ntrip_require=new QCheckBox("Require a password");
    ntrip_require->setToolTip("the receiver doesn't start the caster without a user and password (--ntrip-require-password)");
    cf->addRow(ntrip_require);
    //(the user, 10 Dec: the corrections from the Corrections page's caster
    //(LINZ's) passed on as another mountpoint: one login there for several
    //rovers)
    QWidget *rr=new QWidget();
    QHBoxLayout *rh=new QHBoxLayout(rr);
    rh->setContentsMargins(0,0,0,0);
    ntrip_relay=new QCheckBox("Also pass on the corrections from (Settings, Corrections)");
    ntrip_relay->setObjectName("ntrip_relay");
    const QString relay_tip=
        "This computer connects to the NTRIP caster on the Corrections page, with your login there, and passes its stream on "
        "as it comes, at this mount point of this caster, to any number of your other receivers. They give this caster's user "
        "and password; your login to the other caster is never passed on or shown to them.\n"
        "The stream is that caster's data, not this receiver's: its terms of use apply to passing it on.\n"
        "For a single base station's mount point (as LINZ's are): what a rover sends back (its position) isn't passed on.\n"
        "With the corrections off (Corrections) they're passed on only, not used here: a base station passing them on beside its own.";
    ntrip_relay->setToolTip(relay_tip);
    rh->addWidget(ntrip_relay);
    rh->addWidget(new QLabel("as mount point"));
    ntrip_relay_mount=new QLineEdit();
    ntrip_relay_mount->setObjectName("ntrip_relay_mount");
    ntrip_relay_mount->setToolTip(relay_tip);
    rh->addWidget(ntrip_relay_mount,1);
    cf->addRow(rr);
    //(empty: the Corrections page's mount point's own name, shown as it is there)
    auto relay_placeholder=[this]
    {
        const QString m=rtk_mount->currentText().trimmed();
        ntrip_relay_mount->setPlaceholderText(m.isEmpty()?QString("the corrections' own mount point's name"):m);
    };
    connect(rtk_mount,&QComboBox::currentTextChanged,this,relay_placeholder);
    relay_placeholder();
    ntrip_open=note(QString());
    ntrip_open->setStyleSheet("color:#c62828");
    cf->addRow(ntrip_open);
    cf->addRow(note("Clients get the sourcetable from http://this computer:port/ and the stream from its mountpoint. "
                    "At most 32 at once; a wrong password's answer is held back, longer for each in a row."));
    l->addWidget(cas);
    QGroupBox *what=new QGroupBox("What's sent");
    QFormLayout *wf=new QFormLayout(what);
    rtcm_msm=new QComboBox();
    rtcm_msm->addItem("MSM4 (as LINZ's PositioNZ-RT)",4);
    rtcm_msm->addItem("MSM7 (finer, with Dopplers)",7);
    rtcm_msm->setToolTip("The signals sent, as the input measures them: an SDR's L1, or both bands of an LC29H.");
    wf->addRow("Observables:",rtcm_msm);
    QWidget *er=new QWidget();
    QHBoxLayout *eh=new QHBoxLayout(er);
    eh->setContentsMargins(0,0,0,0);
    rtcm_eph_gps=new QCheckBox("GPS (1019)");
    rtcm_eph_qzss=new QCheckBox("QZSS (1044)");
    rtcm_eph_gal=new QCheckBox("Galileo (1046)");
    rtcm_eph_bds=new QCheckBox("BeiDou (1042)");
    rtcm_eph_bds->setToolTip("an SDR's: B1C's ephemerides fitted to 1042's form (B1I's), the orbit to tens of mm, TGD1 B1C's group delay; "
                             "an LC29H's: its own B1I ones, as they came");
    for(QCheckBox *c:{rtcm_eph_gps,rtcm_eph_qzss,rtcm_eph_gal,rtcm_eph_bds})eh->addWidget(c);
    eh->addStretch();
    wf->addRow("Ephemerides:",er);
    rtcm_station=spin(0,4095,"");
    wf->addRow("Station ID:",rtcm_station);
    wf->addRow("Also to a file:",path_row(rtcm_file,"none","RTCM 3 (*.rtcm *.rtcm3);;everything (*)",SaveFile));
    l->addWidget(what);
    //(the user, 10 Dec: "one way broadcast info so multiple rovers can get
    //the ntrip info") the same stream to a one-way radio, compact and
    //lossless: gui/COMPACT.md
    {
        QGroupBox *rb=new QGroupBox("Radio");
        QFormLayout *rf=new QFormLayout(rb);
        radio_out=new QCheckBox("Send corrections to a radio (compact, lossless)");
        radio_out->setObjectName("radio_out");
        radio_out->setToolTip("Send the corrections, made compact, to a one-way radio on a serial port. Every rover listening "
        "gets them.");
        rf->addRow(radio_out);
        //(the user, 11 Dec: "how do we say we want to send the stuff from the
        //ntrip server we are connected to (ie a linz station as the base) vs our
        //corrections using our measurments") our own base's, or the
        //Corrections page's caster's (--compact-from corrections)
        radio_from=new QComboBox();
        radio_from->setObjectName("radio_from");
        radio_from->addItem("This receiver's measurements (our base station)",QString("base"));
        radio_from->addItem("The corrections it's connected to (Settings, Corrections)",QString("corrections"));
        radio_from->setToolTip("this receiver's measurements: it's the base station, as the caster's own mount point (where the antenna is, below). "
                               "The corrections it's connected to: the base station on the Corrections page (LINZ's PositioNZ-RT, say) passed on "
                               "by radio, exactly as that caster sends them, with RTK here or not; no base of its own needed. Its GPS, Galileo, "
                               "QZSS and BeiDou (no GLONASS), the signals our rovers use, the station's position, antenna and datum. "
                               "The stream is that caster's data: its terms of use apply");
        rf->addRow("Send:",radio_from);
        //(the corrections' mount point, when there's one)
        auto from_text=[this]
        {
            const QString m=rtk_mount?rtk_mount->currentText().trimmed():QString();
            radio_from->setItemText(1,m.isEmpty()?QString("The corrections it's connected to (Settings, Corrections)"):"The corrections it's connected to: "+m);
            update_radio_need();
        };
        if(rtk_mount)connect(rtk_mount,&QComboBox::currentTextChanged,this,from_text);
        from_text();
        radio_out_port=new QComboBox();
        radio_out_port->setObjectName("radio_out_port");
        radio_out_port->setEditable(true);
        radio_out_port->setToolTip("the radio module's USB serial port: COM5 on Windows, /dev/ttyUSB0 on Linux");
        QPushButton *find=new QPushButton(look::icon("zoom-in"),"Find devices");
        find->setToolTip("lists the serial ports there are now (only when clicked; nothing is opened or sent)");
        connect(find,&QPushButton::clicked,this,[this]{list_ports_into(radio_out_port);});
        QWidget *pw=new QWidget();
        QHBoxLayout *ph=new QHBoxLayout(pw);
        ph->setContentsMargins(0,0,0,0);
        ph->addWidget(radio_out_port,1);
        ph->addWidget(find);
        rf->addRow("Serial port:",pw);
        radio_out_baud=new QComboBox();
        for(int x:{9600,19200,38400,57600,115200,4800,2400,1200})radio_out_baud->addItem(QString::number(x),x);
        radio_out_baud->setToolTip("the module's serial (UART) speed: 9600 on most LoRa modules unless it's been changed. Not its air rate");
        rf->addRow("Baud rate:",radio_out_baud);
        radio_rate=new QComboBox();
        radio_rate->setObjectName("radio_rate");
        const struct {const char *name,*label;} presets[]=
        {
            {"air-0.3k","Air rate 0.3 kbit/s (about 26 B/s)"},
            {"air-1.2k","Air rate 1.2 kbit/s (about 105 B/s)"},
            {"air-2.4k","Air rate 2.4 kbit/s (about 210 B/s)"},
            {"air-4.8k","Air rate 4.8 kbit/s (about 420 B/s)"},
            {"air-9.6k","Air rate 9.6 kbit/s (about 840 B/s)"},
            {"air-19.2k","Air rate 19.2 kbit/s (about 1680 B/s)"},
            {"sf12-125","LoRa SF12, 125 kHz (about 26 B/s)"},
            {"sf11-125","LoRa SF11, 125 kHz (about 47 B/s)"},
            {"sf10-125","LoRa SF10, 125 kHz (about 85 B/s)"},
            {"sf9-125","LoRa SF9, 125 kHz (about 154 B/s)"},
            {"sf8-125","LoRa SF8, 125 kHz (about 273 B/s)"},
            {"sf7-125","LoRa SF7, 125 kHz (about 478 B/s)"},
            {"custom","Bytes a second:"},
        };
        for(const auto &p:presets)radio_rate->addItem(p.label,QString(p.name));
        radio_rate->setToolTip("What the radio link carries: its air rate, or bytes a second. The base never sends faster.");
        radio_rate_bps=dspin(5,20000,0,10," B/s");
        radio_rate_bps->setObjectName("radio_rate_bps");
        QWidget *cw=new QWidget();
        QHBoxLayout *ch=new QHBoxLayout(cw);
        ch->setContentsMargins(0,0,0,0);
        ch->addWidget(radio_rate,1);
        ch->addWidget(radio_rate_bps);
        rf->addRow("Link capacity:",cw);
        radio_eph=new QCheckBox("Ephemerides too, when there's room (a rover just switched on fixes sooner)");
        rf->addRow(radio_eph);
        radio_whole=new QCheckBox("Every epoch whole (a link that loses many packets)");
        radio_whole->setObjectName("radio_whole");
        radio_whole->setToolTip("Send every satellite whole in each epoch, every few seconds: a lost packet costs one epoch and a "
        "rover joins at once. Unticked: an epoch a second as changes.");
        rf->addRow(radio_whole);
        radio_all=new QCheckBox("All the caster's signals, not only those our rovers use");
        radio_all->setObjectName("radio_all_signals");
        radio_all->setToolTip("Pass on every signal the caster sends, about 1.7 times the bytes. Unticked: only the ones these "
        "rovers use.");
        rf->addRow(radio_all);
        radio_need=note("");
        radio_need->setObjectName("radio_need");
        rf->addRow(radio_need);
        l->addWidget(rb);
        auto ron=[this]
        {
            const bool on=radio_out->isChecked();
            for(QWidget *x:{(QWidget*)radio_from,(QWidget*)radio_out_port,(QWidget*)radio_out_baud,(QWidget*)radio_rate,(QWidget*)radio_eph,(QWidget*)radio_whole})x->setEnabled(on);
            radio_all->setVisible(radio_from_corrections());
            radio_all->setEnabled(on&&radio_from_corrections());
            radio_rate_bps->setEnabled(on&&(radio_rate->currentData().toString()=="custom"));
            radio_rate_bps->setVisible(radio_rate->currentData().toString()=="custom");
            update_radio_need();
        };
        connect(radio_out,&QCheckBox::toggled,this,ron);
        connect(radio_rate,&QComboBox::currentIndexChanged,this,ron);
        connect(radio_rate_bps,&QDoubleSpinBox::valueChanged,this,[this]{update_radio_need();});
        connect(radio_whole,&QCheckBox::toggled,this,[this]{update_radio_need();});
        connect(radio_all,&QCheckBox::toggled,this,[this]{update_radio_need();});
        connect(radio_from,&QComboBox::currentIndexChanged,this,ron);
        connect(rtcm_msm,&QComboBox::currentIndexChanged,this,[this]{update_radio_need();});
        connect(in_lc29h,&QRadioButton::toggled,this,[this]{update_radio_need();});
        ron();
    }
    //(where the antenna is: a survey point, the main way, its own datum
    //with it (the user, 9 Dec: "you should just select one of the survey
    //points, and it's already got the datum of each"); typed, with the
    //datum it's in beside it; or surveyed from the fixes. The datum goes to
    //the receiver (--base-datum-out), which tells rovers)
    QGroupBox *where=new QGroupBox("Where the antenna is (1006)");
    QVBoxLayout *pv=new QVBoxLayout(where);
    QButtonGroup *bg=new QButtonGroup(where);
    base_from_point=new QRadioButton("A survey point:");
    base_from_point->setObjectName("base_from_point");
    base_from_point->setToolTip("the antenna is at one of your survey points (the Points tab): its position, and the datum it was measured in, "
                                "as the point is when the receiver starts (an edit of the point follows)");
    base_point=new QComboBox();
    base_point->setObjectName("base_point");
    base_point->setMinimumContentsLength(30);
    base_point->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    {
        //(the reference first, then the rest as the Points tab has them;
        //each with its datum. One without a height can't be a base's)
        QVector<Place> v;
        for(const Place &p:places)if(p.reference)v.push_back(p);
        for(const Place &p:places)if(!p.reference)v.push_back(p);
        for(const Place &p:v)
        {
            const QString d=ReceiverSettings::datum_name(p.datum);
            base_point->addItem(p.reference?look::icon("flag-red"):look::icon("flag-green"),
                                QString("%1 — %2").arg(p.name.isEmpty()?QString("(no name)"):p.name,
                                                           d.isEmpty()?QString("its datum not known"):d),p.id);
            const int i=base_point->count()-1;
            base_point->setItemData(i,p.about+(p.has_height?QString():QString("; no height: it can't be a base's")),Qt::ToolTipRole);
            base_point->setItemData(i,p.name,Qt::UserRole+1);
            if(!p.has_height)
                if(QStandardItemModel *mo=qobject_cast<QStandardItemModel *>(base_point->model()))
                    if(QStandardItem *it=mo->item(i))it->setEnabled(false);
        }
    }
    base_point->setPlaceholderText(places.isEmpty()?QString("no survey points yet (Mark point, or drop or type one on the map)"):
                                                    QString("choose one"));
    base_point->setCurrentIndex(-1);
    QWidget *ppr=new QWidget();
    QHBoxLayout *pph=new QHBoxLayout(ppr);
    pph->setContentsMargins(0,0,0,0);
    pph->addWidget(base_from_point);
    pph->addWidget(base_point,1);
    pv->addWidget(ppr);
    base_typed=new QRadioButton("Typed:");
    base_typed->setObjectName("base_typed");
    base=new QLineEdit();
    base->setObjectName("base");
    base->setPlaceholderText("LAT,LON,H");
    base->setToolTip("LAT,LON,H. H is above the ellipsoid, or above EGM96 sea level with msl after it (21msl).");
    base_datum=new QComboBox();
    base_datum->setObjectName("base_datum");
    base_datum->addItem("As measured: not known","");
    for(const ReceiverSettings::DatumChoice &c:ReceiverSettings::datum_choices())base_datum->addItem(c.label,c.name);
    base_datum->setToolTip("The datum of the typed position, which rovers are told: NZGD2000 for a LINZ mark or a point from "
        "RTK against LINZ.");
    QWidget *tr=new QWidget();
    QHBoxLayout *th=new QHBoxLayout(tr);
    th->setContentsMargins(0,0,0,0);
    th->addWidget(base_typed);
    th->addWidget(base,1);
    th->addWidget(new QLabel("Its datum:"));
    th->addWidget(base_datum);
    pv->addWidget(tr);
    base_surveyed=new QRadioButton("Surveyed: the last one, if the fixes agree, else surveyed");
    base_surveyed->setObjectName("base_surveyed");
    base_surveyed->setToolTip("the median of the receiver's fixes over the survey time, saved and used again while the fixes agree with it");
    QWidget *sr=new QWidget();
    QHBoxLayout *sh=new QHBoxLayout(sr);
    sh->setContentsMargins(0,0,0,0);
    sh->addWidget(base_surveyed);
    sh->addStretch();
    sh->addWidget(new QLabel("Survey for:"));
    base_survey=dspin(10,86400,0,60," s");
    base_survey->setToolTip("the median of the fixes over this long: saved, and used again while the fixes agree with it");
    sh->addWidget(base_survey);
    pv->addWidget(sr);
    for(QRadioButton *r:{base_from_point,base_typed,base_surveyed})bg->addButton(r);
    base_datum_note=note("");
    base_datum_note->setObjectName("base_datum_note");
    base_datum_note->setTextFormat(Qt::RichText);
    base_datum_note->setToolTip("Tell rovers the datum of the base's position (RTCM 1029, every 30 s), so theirs is known to be "
        "in it.");
    //(two lines kept for it: its text changes after the page is laid out,
    //and a second line was cut off)
    base_datum_note->setMinimumHeight(2*base_datum_note->fontMetrics().lineSpacing()+4);
    pv->addWidget(base_datum_note);
    //(a point chosen: that's where the antenna is)
    connect(base_point,&QComboBox::activated,this,[this]{base_from_point->setChecked(true);});
    l->addWidget(where);
    auto on=[this]
    {
        //(the radio with our own measurements; the corrections it's
        //connected to need no base of ours)
        const bool any=ntrip->isChecked()||!rtcm_file->text().trimmed().isEmpty()||(radio_out&&radio_out->isChecked()&&!radio_from_corrections());
        for(QWidget *x:{(QWidget*)ntrip_port,(QWidget*)ntrip_mount,(QWidget*)ntrip_user,(QWidget*)ntrip_password,
                        (QWidget*)ntrip_listen_mode,(QWidget*)ntrip_require,(QWidget*)ntrip_relay})x->setEnabled(ntrip->isChecked());
        ntrip_listen->setEnabled(ntrip->isChecked()&&(ntrip_listen_mode->currentIndex()==2));
        ntrip_relay_mount->setEnabled(ntrip->isChecked()&&ntrip_relay->isChecked());
        for(QWidget *x:{(QWidget*)rtcm_msm,(QWidget*)rtcm_eph_gps,(QWidget*)rtcm_eph_qzss,(QWidget*)rtcm_eph_gal,(QWidget*)rtcm_eph_bds,(QWidget*)rtcm_station,
                        (QWidget*)base_from_point,(QWidget*)base_typed,(QWidget*)base_surveyed})x->setEnabled(any);
        //(each way's boxes only while it's the one chosen)
        base_point->setEnabled(any&&base_from_point->isChecked()&&(base_point->count()>0));
        base->setEnabled(any&&base_typed->isChecked());
        base_datum->setEnabled(any&&base_typed->isChecked());
        base_survey->setEnabled(any&&base_surveyed->isChecked());
        //(no password: said plainly while the caster is on)
        const bool open=ntrip->isChecked()&&ntrip_user->text().isEmpty()&&ntrip_password->text().isEmpty();
        const QString port=QString::number(ntrip_port->value());
        QString t;
        if(!open)t.clear();
        else if(ntrip_listen_mode->currentIndex()==1)
            t="No password: any program on this computer can take the stream (it listens on this computer only).";
        else
            t="No password: anyone who can reach port "+port+((ntrip_listen_mode->currentIndex()==2)?" on that address":
              " (the local network, a VPN's such as Tailscale's, the internet if the port is forwarded)")+
              " can take the stream, and with it the antenna's exact position (RTCM 1006). "
              "Set a user and password, or listen on this computer only.";
        //(one address that isn't this computer's (now), as NMEA over TCP's:
        //the receiver couldn't listen there)
        const QString one=combo_value(ntrip_listen);
        if(ntrip->isChecked()&&(ntrip_listen_mode->currentIndex()==2)&&!one.isEmpty()&&!is_this_computers(one))
            t+=QString(t.isEmpty()?"":"\n")+one+" isn't one of this computer's addresses now (Tailscale off, or a network it has left?): "
               "the receiver couldn't listen there, and wouldn't start. Pick one from the list.";
        ntrip_open->setText(t);
        ntrip_open->setVisible(!t.isEmpty());
    };
    connect(ntrip,&QCheckBox::toggled,this,on);
    connect(radio_out,&QCheckBox::toggled,this,on);
    connect(radio_from,&QComboBox::currentIndexChanged,this,on);
    connect(rtcm_file,&QLineEdit::textChanged,this,on);
    connect(ntrip_user,&QLineEdit::textChanged,this,on);
    connect(ntrip_password,&QLineEdit::textChanged,this,on);
    connect(ntrip_listen_mode,&QComboBox::currentIndexChanged,this,on);
    connect(ntrip_listen,&QComboBox::editTextChanged,this,on);
    connect(ntrip_port,&QSpinBox::valueChanged,this,on);
    connect(ntrip_relay,&QCheckBox::toggled,this,on);
    //(the Corrections page's caster box: enabled while the relay's on too)
    for(QCheckBox *c:{ntrip,ntrip_relay,radio_out})connect(c,&QCheckBox::toggled,this,[this]{emit rtk->toggled(rtk->isChecked());});
    connect(radio_from,&QComboBox::currentIndexChanged,this,[this]{emit rtk->toggled(rtk->isChecked());});
    for(QRadioButton *r:{base_from_point,base_typed,base_surveyed})connect(r,&QRadioButton::toggled,this,on);
    on();
    l->addStretch();
    return w;
}

//RTK: a base station's corrections, from an NTRIP caster or a recording
QWidget *SettingsDialog::page_corrections()
{
    QWidget *w=new QWidget();
    QVBoxLayout *l=new QVBoxLayout(w);
    rtk=new QCheckBox("Use a base station's corrections (RTK)");
    rtk->setToolTip("the receiver's carrier phase against a base station's a few km away: about 10 to 20 mm once its ambiguities are fixed");
    l->addWidget(rtk);
    QWidget *src=new QWidget();
    QHBoxLayout *sh=new QHBoxLayout(src);
    sh->setContentsMargins(0,0,0,0);
    rtk_caster=new QRadioButton("From an NTRIP caster");
    rtk_from_file=new QRadioButton("From a recorded RTCM 3 file");
    rtk_radio=new QRadioButton("From our base's radio (compact)");
    rtk_radio->setObjectName("rtk_radio");
    rtk_radio->setToolTip("our own base station's corrections from a one-way radio on a serial port (a LoRa module): the base sends them "
                          "with Settings, Base station: Send corrections to a radio");
    QButtonGroup *g=new QButtonGroup(w);
    g->addButton(rtk_caster);
    g->addButton(rtk_from_file);
    g->addButton(rtk_radio);
    sh->addWidget(rtk_caster);
    sh->addWidget(rtk_from_file);
    sh->addWidget(rtk_radio);
    sh->addStretch();
    l->addWidget(src);
    //(what static or kinematic means here, where it's seen)
    rtk_hint=note("");
    l->addWidget(rtk_hint);
    QGroupBox *cas=new QGroupBox("The caster");
    QFormLayout *cf=new QFormLayout(cas);
    QWidget *hr=new QWidget();
    QHBoxLayout *hh=new QHBoxLayout(hr);
    hh->setContentsMargins(0,0,0,0);
    rtk_host=new QLineEdit();
    rtk_host->setPlaceholderText("positionz-rt.linz.govt.nz");
    rtk_host->setToolTip("LINZ's PositioNZ-RT (New Zealand: free, with a login from LINZ) is positionz-rt.linz.govt.nz, port 2101");
    hh->addWidget(rtk_host,1);
    hh->addWidget(new QLabel("Port:"));
    rtk_port=spin(1,65535,"");
    hh->addWidget(rtk_port);
    cf->addRow("Address:",hr);
    QWidget *mr=new QWidget();
    QHBoxLayout *mh=new QHBoxLayout(mr);
    mh->setContentsMargins(0,0,0,0);
    rtk_mount=new QComboBox();
    rtk_mount->setEditable(true);
    rtk_mount->setMinimumContentsLength(14);
    rtk_mount->setToolTip("the base station's mount point (LINZ's are the station's name: AUCK00NZL0 is Auckland's)");
    mh->addWidget(rtk_mount,1);
    QPushButton *list=new QPushButton(look::icon("view-refresh"),"Get the list");
    list->setToolTip("the caster's sourcetable: its mount points (anyone can have it, no login)");
    connect(list,&QPushButton::clicked,this,[this]{fetch_sourcetable(false);});
    mh->addWidget(list);
    QPushButton *near=new QPushButton(look::icon("go-home"),"Nearest");
    near->setToolTip("the mount point nearest the reference survey point, else the last fix");
    connect(near,&QPushButton::clicked,this,[this]{fetch_sourcetable(true);});
    mh->addWidget(near);
    cf->addRow("Mount point:",mr);
    rtk_mount_about=note("");
    cf->addRow(rtk_mount_about);
    connect(rtk_mount,&QComboBox::currentTextChanged,this,[this]{show_mount();});
    rtk_user=new QLineEdit();
    rtk_user->setPlaceholderText("none");
    cf->addRow("User:",rtk_user);
    rtk_password=new QLineEdit();
    rtk_password->setEchoMode(QLineEdit::Password);
#ifdef Q_OS_WIN
    rtk_password->setToolTip("kept in the GUI's settings protected with Windows' own encryption for your account (DPAPI), and given to the receiver in its environment, not on its command line (where anyone could see it)");
#else
    rtk_password->setToolTip("kept in the GUI's settings file, which only your account can read (mode 0600), and given to the receiver in its environment, not on its command line (where anyone could see it)");
#endif
    cf->addRow("Password:",rtk_password);
    //(LINZ's login asked for by name, and where it comes from)
    rtk_login_note=note("");
    rtk_login_note->setTextFormat(Qt::RichText);
    cf->addRow(rtk_login_note);
    //Test the login: the caster's list, then the receiver's own request
    //for the mount point with the user and password, and its answer
    {
        QWidget *tr=new QWidget();
        QHBoxLayout *th=new QHBoxLayout(tr);
        th->setContentsMargins(0,0,0,0);
        rtk_test=new QPushButton(look::icon("network-connect"),"Test the login");
        rtk_test->setToolTip("Connect once as the receiver would and listen for 3 s, to check the address, the mount point and "
        "the login. No position is sent and nothing is saved.");
        connect(rtk_test,&QPushButton::clicked,this,&SettingsDialog::test_login);
        th->addWidget(rtk_test,0,Qt::AlignTop);
        rtk_test_result=new QLabel();
        rtk_test_result->setWordWrap(true);
        rtk_test_result->setTextFormat(Qt::RichText);
        rtk_test_result->setTextInteractionFlags(Qt::TextSelectableByMouse);
        th->addWidget(rtk_test_result,1);
        cf->addRow(tr);
    }
    rtk_gga=new QCheckBox("Send it where the antenna is (a GGA every 10 s)");
    rtk_gga->setToolTip("a network's virtual reference stations need it; single stations (LINZ's) don't");
    cf->addRow(rtk_gga);
    cf->addRow("Keep the stream:",path_row(rtk_record,"no","RTCM 3 (*.rtcm *.rtcm3);;everything (*)",SaveFile));
    l->addWidget(cas);
    QGroupBox *fg=new QGroupBox("The recording");
    QFormLayout *ff=new QFormLayout(fg);
    ff->addRow("RTCM 3 file:",path_row(rtk_file,"a stream kept, as the receiver's recording's","RTCM 3 (*.rtcm *.rtcm3);;everything (*)",OpenFile));
    l->addWidget(fg);
    QGroupBox *rg=new QGroupBox("The radio");
    QFormLayout *rgf=new QFormLayout(rg);
    radio_in_port=new QComboBox();
    radio_in_port->setObjectName("radio_in_port");
    radio_in_port->setEditable(true);
    radio_in_port->setToolTip("the radio module's USB serial port: COM5 on Windows, /dev/ttyUSB0 on Linux");
    {
        QPushButton *find=new QPushButton(look::icon("zoom-in"),"Find devices");
        find->setToolTip("lists the serial ports there are now (only when clicked; nothing is opened)");
        connect(find,&QPushButton::clicked,this,[this]{list_ports_into(radio_in_port);});
        QWidget *pw=new QWidget();
        QHBoxLayout *ph=new QHBoxLayout(pw);
        ph->setContentsMargins(0,0,0,0);
        ph->addWidget(radio_in_port,1);
        ph->addWidget(find);
        rgf->addRow("Serial port:",pw);
    }
    radio_in_baud=new QComboBox();
    for(int x:{9600,19200,38400,57600,115200,4800,2400,1200})radio_in_baud->addItem(QString::number(x),x);
    radio_in_baud->setToolTip("the module's serial (UART) speed: 9600 on most LoRa modules unless it's been changed. Not its air rate");
    rgf->addRow("Baud rate:",radio_in_baud);
    rgf->addRow(note("Our base's corrections, compact and lossless, as its radio broadcasts them: the base's position, antenna and datum come "
                     "with them. On a slow link the base sends an epoch every few seconds, and RTK pairs each of this receiver's epochs with the "
                     "base's last one (up to 30 s old). The RTK tab says what's heard: packets, losses, and when it has joined."));
    l->addWidget(rg);
    QGroupBox *how=new QGroupBox("The solution");
    QFormLayout *hf=new QFormLayout(how);
    rtk_mode=new QComboBox();
    rtk_mode->addItem("As the antenna moves (Positions): static if it doesn't","auto");
    rtk_mode->addItem("Static: the antenna doesn't move","static");
    rtk_mode->addItem("Kinematic: it moves","kinematic");
    hf->addRow("The antenna:",rtk_mode);
    //(the base's datum: RTK's positions are in it. Automatic: LINZ's
    //casters' NZGD2000, this receiver's own caster's announced one, else
    //not known; one chosen wins over what the base announces)
    rtk_datum=new QComboBox();
    rtk_datum->setObjectName("rtk_datum");
    rtk_datum->addItem("Automatic","auto");
    for(const ReceiverSettings::DatumChoice &c:ReceiverSettings::datum_choices())rtk_datum->addItem(c.label,c.name);
    rtk_datum->setToolTip("The datum of the base's position, and so of RTK's. Automatic knows LINZ's casters (NZGD2000) and "
        "this receiver's own. With Also pass on the corrections it's the datum the passed-on stream "
        "announces to its clients.");
    hf->addRow("The base's datum:",rtk_datum);
    rtk_float_only=new QCheckBox("Don't try to fix: use the float solution");
    rtk_float_only->setToolTip("the ambiguities aren't fixed to whole cycles (nor held): every epoch is Float, the float filter's own position. "
                               "For a base too far away to fix against, or to check what the float is doing");
    hf->addRow(rtk_float_only);
    rtk_bie=new QCheckBox("While float, give out the whole-cycle candidates weighed (BIE)");
    rtk_bie->setToolTip("Until RTK fixes, show the most likely position (often close well before the fix) instead of the "
        "plain float one. It doesn't change when RTK fixes.");
    hf->addRow(rtk_bie);
    //(the candidates weighed are a float's position: nothing to weigh with the fix off)
    connect(rtk_float_only,&QCheckBox::toggled,this,[this](bool f){rtk_bie->setEnabled(!f);});
    //(the distance guard: fixed only this near the base, one band and two;
    //1 to 30 km, never off. BIE too: no candidates are weighed beyond it)
    const double most=ReceiverSettings::rtk_max_km_most;
    rtk_max_km=dspin(1,most,0,1," km of the base");
    rtk_max_km->setObjectName("rtk_max_km");
    rtk_max_km->setToolTip(QString("With one band (an SDR, or a base that sends only L1): further than this from the base, RTK stays float. "
        "10 km by default, %1 at most.").arg(most));
    hf->addRow("Fix within, one band:",rtk_max_km);
    rtk_max_km2=dspin(1,most,0,1," km of the base");
    rtk_max_km2->setObjectName("rtk_max_km2");
    rtk_max_km2->setToolTip(QString("With two bands (an LC29H, and a base that sends L1 and L5, as LINZ's do): further than this from the base, RTK stays "
        "float. 15 km by default, %1 at most.").arg(most));
    hf->addRow("Fix within, two bands:",rtk_max_km2);
    hf->addRow(note(QString("Measured against GeoNet stations 20 to 50 km away (7 December): one band fixed wrong by up to 3.4 m, two bands by "
                            "up to 3.2 m, both saying Fixed; against a station a few km away, none. Any limit from 5 to 20 km stopped every wrong fix "
                            "measured: 10 and 15 come from GeoNet's own station pairs (one band right to about 20 km between geodetic receivers) "
                            "and the atmosphere left in the double differences, not from this antenna or roof. It fixes again 1 km back "
                            "inside. Raising a limit risks wrong fixes; %1 km is the most, and there's no off.").arg(most)));
    rtk_max_km_warn=new QLabel();
    rtk_max_km_warn->setWordWrap(true);
    rtk_max_km_warn->setTextFormat(Qt::RichText);
    rtk_max_km_warn->setObjectName("rtk_max_km_warn");
    hf->addRow(rtk_max_km_warn);
    connect(rtk_max_km,&QDoubleSpinBox::valueChanged,this,&SettingsDialog::update_max_km_warning);
    connect(rtk_max_km2,&QDoubleSpinBox::valueChanged,this,&SettingsDialog::update_max_km_warning);
    //(an SDR's one band or an LC29H's two: update_corrections_notes)
    rtk_solution_note=note("");
    hf->addRow(rtk_solution_note);
    l->addWidget(how);
    auto on=[this,cas,fg,rg,how,hf,src]
    {
        const bool r=rtk->isChecked();
        //(the caster's box also while the Base station's caster passes its
        //corrections on, or its radio sends them, RTK or not)
        const bool relay=(ntrip_relay&&ntrip->isChecked()&&ntrip_relay->isChecked())||(radio_out&&radio_out->isChecked()&&radio_from_corrections());
        src->setEnabled(r||relay);
        cas->setEnabled((r||relay)&&rtk_caster->isChecked());
        fg->setEnabled(r&&rtk_from_file->isChecked());
        rg->setEnabled(r&&rtk_radio->isChecked());
        //(RTK off but the relay on: of the solution, only the base's datum,
        //which the relay's 1029 announces to its clients)
        how->setEnabled(r||relay);
        for(QWidget *x:how->findChildren<QWidget*>(QString(),Qt::FindDirectChildrenOnly))
            if((x!=rtk_datum)&&(x!=hf->labelForField(rtk_datum)))x->setEnabled(r);
        if(r)rtk_bie->setEnabled(!rtk_float_only->isChecked());
    };
    connect(rtk,&QCheckBox::toggled,this,on);
    connect(rtk_caster,&QRadioButton::toggled,this,on);
    connect(rtk_from_file,&QRadioButton::toggled,this,on);
    connect(rtk_radio,&QRadioButton::toggled,this,on);
    l->addStretch();
    return w;
}

//(the serial ports there are now, from the receiver (--list-serial), into
//a box: only when Find devices is clicked)
void SettingsDialog::list_ports_into(QComboBox *box)
{
    const QString keep=box->currentText();
    QString prog=program?program->text().trimmed():QString();
    if(prog.isEmpty())prog=ReceiverSettings().find_program();
    QStringList items;
    if(!prog.isEmpty())
    {
        QProcess p;
        p.start(prog,{"--list-serial"});
        if(p.waitForFinished(3000))
        {
            for(const QString &line:QString::fromUtf8(p.readAllStandardOutput()).split('\n',Qt::SkipEmptyParts))
            {
                const QStringList f=line.trimmed().split('\t');
                if(f.isEmpty()||f[0].isEmpty())continue;
                items<<((f.size()>1)&&!f[1].trimmed().isEmpty()?f[0]+"  "+f[1].trimmed():f[0]);
            }
        }
        else p.kill();
    }
    box->blockSignals(true);
    box->clear();
    box->addItems(items);
    box->setEditText(keep.isEmpty()&&!items.isEmpty()?items.first():keep);
    box->blockSignals(false);
}

//(what the base needs against what the link carries: measured on recordings
//(gui/COMPACT.md), the receiver's own rule for the epoch interval; the
//receiver says what it really sends in the RTK tab)
bool SettingsDialog::radio_from_corrections() const
{
    return radio_from&&(radio_from->currentData().toString()=="corrections");
}

void SettingsDialog::update_radio_need()
{
    if(!radio_need||!radio_rate)return;
    const QString pr=radio_rate->currentData().toString();
    double cap=radio_rate_bps?radio_rate_bps->value():200;
    const struct {const char *name;double bps;} known[]={{"air-0.3k",26.25},{"air-1.2k",105},{"air-2.4k",210},{"air-4.8k",420},{"air-9.6k",840},
        {"air-19.2k",1680},{"sf12-125",25.6},{"sf11-125",47},{"sf10-125",85.5},{"sf9-125",153.8},{"sf8-125",273.4},{"sf7-125",478.5}};
    for(const auto &k:known)if(pr==k.name)cap=k.bps;
    const bool two=in_lc29h&&in_lc29h->isChecked();
    const bool m7=rtcm_msm&&(rtcm_msm->currentData().toInt()==7);
    //(the corrections it's connected to: measured on a LINZ station's,
    //kin1's 20 minutes, MSM4 (gnss_compact measure --relay): our rovers'
    //signals 226 B/s at an epoch a second, a whole epoch 477 B; all its
    //signals 391 B/s and 836 B. The whole epochs' sizes here, 490 and 1000
    //B, have the rule below choose what the encoder settled on: every 6 s
    //at air-1.2k and 10 s at 100 B/s (a SiK radio), all signals every 12 and
    //15 s. Another station's differ)
    const bool corr=radio_from_corrections();
    const bool all=corr&&radio_all&&radio_all->isChecked();
    //(an epoch a second, chained, the slow lane in it; an epoch sent whole)
    const double need=corr?(all?391:226):(two?(m7?446:227):(m7?227:119));
    //(a whole epoch costs more in a slow link's small packets: each its own framing)
    const bool small=(3*cap<200);
    const double whole=corr?(all?(small?1080:1000):(small?530:490)):(two?(m7?(small?900:700):(small?485:415)):(m7?(small?600:485):(small?265:238)));
    const double room=0.92*cap-std::max(2.5,0.12*cap);
    QString plan;
    bool fits=true;
    const bool all_whole=radio_whole&&radio_whole->isChecked();
    if(!all_whole&&(need<=0.92*cap))plan="an epoch a second";
    else
    {
        int n=0;
        for(int k:{1,2,3,4,5,6,10,12,15,20,30})if(((k>1)||all_whole)&&(whole/k<=room)){n=k;break;}
        if(n==1)plan="an epoch a second, each sent whole";
        else if(n>0)plan=QString("an epoch every %1 s, each sent whole (rovers hold the last one between them)").arg(n);
        else{plan=corr?QString("more than the link carries, even an epoch every 30 s: choose a faster air rate"):QString("more than the link carries, even an epoch every 30 s: choose MSM4, or a faster air rate");fits=false;}
    }
    if(corr)
    {
        const QString m=rtk_mount?rtk_mount->currentText().trimmed():QString();
        radio_need->setText(QString("The corrections%1 (%2) need about %3 B/s for an epoch a second, as a LINZ station's measured; "
                                    "another station's differ, and the receiver measures them as it runs (the RTK tab). The link carries about %4 B/s: %5.")
                            .arg(m.isEmpty()?QString():" from "+m)
                            .arg(all?QString("all their signals"):QString("the signals our rovers use"))
                            .arg(need,0,'f',0).arg(cap,0,'f',0).arg(plan));
    }
    else radio_need->setText(QString("This base (%1, MSM%2) needs about %3 B/s for an epoch a second; the link carries about %4 B/s: %5.")
                        .arg(two?QString("an LC29H's two bands"):QString("an SDR's L1"))
                        .arg(m7?7:4).arg(need,0,'f',0).arg(cap,0,'f',0).arg(plan));
    radio_need->setStyleSheet(fits?QString():QString("color:#c62828"));
}

//(LINZ's PositioNZ-RT: its address, or the box left empty for it)
static bool linz_host(const QString &host)
{
    const QString h=host.trimmed();
    return h.isEmpty()||h.contains("linz.govt.nz",Qt::CaseInsensitive);
}

void SettingsDialog::update_corrections_notes()
{
    if(!rtk_login_note||!rtk_solution_note)return;
    const bool linz=linz_host(rtk_host->text());
    rtk_user->setPlaceholderText(linz?QString("your PositioNZ-RT user name, from LINZ"):QString("none"));
    rtk_password->setPlaceholderText(linz?QString("its password"):QString());
    rtk_login_note->setText(linz?QString("<b>LINZ's caster needs a login of its own</b>: a PositioNZ-RT user name and password, which LINZ gives "
                                         "free on request (see PositioNZ-RT on LINZ's website). It isn't a LINZ Data Service key. Test the login "
                                         "checks it before Start.")
                                :QString("The caster's own user and password, if it has them (Get the list: a mount point that needs a login "
                                         "says so)."));
    //(the solution: an LC29H's two bands, or an SDR's one)
    const bool lc29h=in_lc29h&&in_lc29h->isChecked();
    rtk_solution_note->setText(lc29h
        ?QString("An LC29H's two bands (GPS and QZSS L1 C/A with L5, Galileo E1 with E5a, BeiDou B1I with B2a) against a base that "
                 "sends both, as LINZ's stations do: twice the carrier phases to fix by. Its first fixes go by how sure its best whole "
                 "cycles are and by its phases' coherence, not by the ratio alone. Measured on one roof against a base a few km "
                 "away: 62 cold starts fixed in 35 s (the median; 9 in 10 within 43 s), warm starts in a few seconds. Against stations "
                 "20 to 50 km away it fixed wrong (up to 3.2 m), so it fixes only within the two bands' limit below: the nearest "
                 "station is best. The corrections go to the LC29H too, and its own RTK shows beside this receiver's (the RTK tab). "
                 "The positions are in the base's datum; the NMEA's GGA says 4 (fixed), 5 (float) or 2 (code only).")
        :QString("Single frequency (GPS and QZSS L1 C/A, Galileo E1, BeiDou B1C where the base has it): fixed only within the one band's "
                 "limit below (10 km), float beyond. Static, or kinematic standing still, the first fix takes a minute to a few. The "
                 "positions are in the base's datum. The NMEA's GGA then says 4 (fixed), 5 (float) or 2 (code only), with the "
                 "corrections' age and the station."));
    show_mount();
}

void SettingsDialog::update_max_km_warning()
{
    if(!rtk_max_km||!rtk_max_km2||!rtk_max_km_warn)return;
    const ReceiverSettings d;
    const bool up1=rtk_max_km->value()>d.rtk_max_km,up2=rtk_max_km2->value()>d.rtk_max_km2;
    QStringList which;
    if(up1)which<<QString("one band past %1 km").arg(d.rtk_max_km);
    if(up2)which<<QString("two bands past %1 km").arg(d.rtk_max_km2);
    rtk_max_km_warn->setText(which.isEmpty()?QString():
        QString("<span style='color:#c62828'><b>Raised:</b> fixes with %1 weren't measured safe. At over 20 km one band's first fix was wrong in 2 "
                "starts of 13, and a whole recording gave out a fix 1.3 m low for 10 minutes; two bands held one 1.8 m out: a fix there can be "
                "metres out while it says Fixed.</span>")
            .arg(which.join(" or ")));
    rtk_max_km_warn->setVisible(!which.isEmpty());
}

void SettingsDialog::test_login()
{
    if(!login_test)
    {
        login_test=new NtripLoginTest(this);
        connect(login_test,&NtripLoginTest::progress,this,[this](const QString &t)
        {
            rtk_test_result->setText("<span style='color:gray'>"+t.toHtmlEscaped()+"</span>");
        });
        connect(login_test,&NtripLoginTest::finished,this,[this](const ntriptest::Result &r)
        {
            rtk_test->setText("Test the login");
            const bool neutral=(r.verdict==ntriptest::Verdict::NoChoice);
            const QString colour=r.good()?QString("#2e7d32"):(neutral?QString("#666666"):QString("#c62828"));
            const QString mark=r.good()?QString::fromUtf8("✔ "):(neutral?QString():QString::fromUtf8("✖ "));
            rtk_test_result->setText(QString("<span style='color:%1'>%2%3</span>").arg(colour,mark,r.text.toHtmlEscaped()));
            rtk_test_result->setToolTip(r.detail);
        });
    }
    //(a second press while it goes: stopped)
    if(login_test->running())
    {
        login_test->cancel();
        rtk_test->setText("Test the login");
        rtk_test_result->setText("<span style='color:gray'>Stopped.</span>");
        return;
    }
    //(what the receiver would be given: settings()'s)
    NtripLoginTest::Params p;
    p.host=rtk_host->text().trimmed().isEmpty()?QString("positionz-rt.linz.govt.nz"):rtk_host->text().trimmed();
    p.port=rtk_port->value();
    p.mount=rtk_mount->currentText().trimmed();
    p.user=rtk_user->text().trimmed();
    p.password=rtk_password->text();
    rtk_test->setText("Stop the test");
    rtk_test_result->setToolTip(QString());
    login_test->start(p);
}

bool SettingsDialog::here(double &lat,double &lon) const
{
    //(the reference survey point, else the state's last fix)
    for(const Place &q:places)if(q.reference)
    {
        const QStringList p=q.text.split(',');
        bool a=false,b=false;
        if(p.size()>=2)
        {
            lat=p[0].toDouble(&a);
            lon=p[1].toDouble(&b);
        }
        if(a&&b)return true;
    }
    const StateInfo st=StateInfo::from_folder(settings().input_state_dir(),0,qQNaN());
    if(std::isfinite(st.lat)&&std::isfinite(st.lon))
    {
        lat=st.lat;
        lon=st.lon;
        return true;
    }
    return false;
}

void SettingsDialog::fetch_sourcetable(bool nearest)
{
    const QString host=rtk_host->text().trimmed().isEmpty()?rtk_host->placeholderText():rtk_host->text().trimmed();
    const int port=rtk_port->value();
    //(NTRIP 2's GET /, HTTP/1.1; the sourcetable is free. Waited for in an
    //event loop of its own, the dialog disabled meanwhile: the rest of the
    //GUI goes on (its link to the receiver read, the map drawn), where the
    //blocking waits froze it for up to 25 s on a slow hotspot)
    QApplication::setOverrideCursor(Qt::WaitCursor);
    setEnabled(false);
    QTcpSocket sock;
    QEventLoop loop;
    QTimer timer;
    timer.setSingleShot(true);
    connect(&timer,&QTimer::timeout,&loop,&QEventLoop::quit);
    connect(&sock,&QTcpSocket::connected,&loop,&QEventLoop::quit);
    connect(&sock,&QTcpSocket::errorOccurred,&loop,&QEventLoop::quit);
    sock.connectToHost(host,(quint16)port);
    timer.start(8000);
    if(sock.state()!=QAbstractSocket::ConnectedState)loop.exec();
    QByteArray got;
    QString err;
    if(sock.state()!=QAbstractSocket::ConnectedState)err="couldn't connect: "+((sock.error()==QAbstractSocket::UnknownSocketError)?QString("no answer in 8 s"):sock.errorString());
    else
    {
        sock.write(QString("GET / HTTP/1.1\r\nHost: %1:%2\r\nNtrip-Version: Ntrip/2.0\r\nUser-Agent: NTRIP jgnss\r\nConnection: close\r\n\r\n").arg(host).arg(port).toLatin1());
        connect(&sock,&QTcpSocket::readyRead,&loop,[&]
        {
            got+=sock.readAll();
            if(got.contains("ENDSOURCETABLE"))loop.quit();
        });
        connect(&sock,&QTcpSocket::disconnected,&loop,&QEventLoop::quit);
        timer.start(15000);
        if(sock.state()==QAbstractSocket::ConnectedState)loop.exec();
        got+=sock.readAll();
        if(!got.contains("STR;"))err=got.isEmpty()?QString("no answer"):"no mount points in its answer ("+QString::fromLatin1(got.left(60)).simplified()+")";
    }
    sock.disconnect();
    setEnabled(true);
    QApplication::restoreOverrideCursor();
    if(!err.isEmpty())
    {
        QMessageBox::warning(this,"The caster's sourcetable",host+": "+err);
        return;
    }
    double la=0,lo=0;
    const bool have=here(la,lo);
    mounts.clear();
    for(const QByteArray &raw:got.split('\n'))
    {
        const QString line=QString::fromUtf8(raw).trimmed();
        if(!line.startsWith("STR;"))continue;
        const QStringList f=line.split(';');
        if(f.size()<12)continue;
        Mount m;
        m.name=f[1];
        m.identifier=f[2];
        m.format=f[3]+" "+f[4];
        m.systems=f[6];
        m.country=f[8];
        m.lat=f[9].toDouble();
        m.lon=f[10].toDouble();
        m.nmea=(f[11]=="1");
        if(have)
        {
            //(the great circle)
            const double r=M_PI/180,dl=(m.lon-lo)*r;
            const double c=std::sin(la*r)*std::sin(m.lat*r)+std::cos(la*r)*std::cos(m.lat*r)*std::cos(dl);
            m.km=6371.0*std::acos(std::clamp(c,-1.0,1.0));
        }
        mounts.push_back(m);
    }
    if(have)std::sort(mounts.begin(),mounts.end(),[](const Mount &a,const Mount &b){return a.km<b.km;});
    else std::sort(mounts.begin(),mounts.end(),[](const Mount &a,const Mount &b){return a.name<b.name;});
    const QString was=rtk_mount->currentText().trimmed();
    rtk_mount->blockSignals(true);
    rtk_mount->clear();
    for(const Mount &m:mounts)rtk_mount->addItem(m.name);
    rtk_mount->blockSignals(false);
    if(nearest&&!have)QMessageBox::information(this,"The nearest mount point","There's no reference survey point and no last fix to measure from: the list is by name.");
    rtk_mount->setEditText((nearest&&have&&!mounts.isEmpty())?mounts[0].name:was);
    show_mount();
}

void SettingsDialog::show_mount()
{
    const QString name=rtk_mount->currentText().trimmed();
    QString t;
    for(const Mount &m:mounts)if(m.name==name)
    {
        t=m.identifier.isEmpty()?m.name:m.identifier;
        if(m.km>=0)t+=QString(", %1 km away").arg(m.km,0,'f',1);
        t+=QString(": %1, %2").arg(m.format.simplified(),m.systems);
        if(m.nmea)t+=" (it needs a GGA)";
        //(beyond the distance guard's limit for the input's bands: float only.
        //An LC29H's two against LINZ's stations, which send both)
        const bool two=in_lc29h&&in_lc29h->isChecked();
        const double lim=two?(rtk_max_km2?rtk_max_km2->value():15.0):(rtk_max_km?rtk_max_km->value():10.0);
        if(m.km>lim)t+=QString(". Over the %1 km limit for %2 below: RTK there is float only (tenths of a metre); a nearer base fixes")
                           .arg(lim,0,'f',0).arg(two?"two bands":"one band");
    }
    if(t.isEmpty()&&!mounts.isEmpty()&&!name.isEmpty())t="not in the caster's list";
    rtk_mount_about->setText(t);
}

QWidget *SettingsDialog::page_tracking()
{
    QWidget *w=new QWidget();
    QVBoxLayout *l=new QVBoxLayout(w);
    QGroupBox *t=new QGroupBox("The loops");
    QVBoxLayout *tl=new QVBoxLayout(t);
    fixed_loops=new QCheckBox("Fixed bandwidth PLLs under 33 dB-Hz (rather than Kalman filter ones)");
    no_vector=new QCheckBox("No vector tracking (the fix doesn't help the channels)");
    octave_loops=new QCheckBox("The Octave's loops (a Costas loop and FLL straight from the search)");
    no_bit_prediction=new QCheckBox("Don't predict the GPS bits sent again");
    keep_repeats=new QCheckBox("Keep stretches of input that repeat (an SDR program's lost buffers)");
    narrow_channel_search=new QCheckBox("Channels search only where their satellites can be (once the oscillator's offset is known)");
    narrow_channel_search->setToolTip("Search only where a satellite can be once the oscillator's offset is known: about half the CPU "
        "at a cold start (--narrow-channel-search).");
    for(QCheckBox *c:{fixed_loops,no_vector,octave_loops,no_bit_prediction,keep_repeats,narrow_channel_search})tl->addWidget(c);
    l->addWidget(t);
    //(GPS and QZSS C/A's carrier half cycle, the receiver core review's R5:
    //each off by default until a live test, on the command line only when
    //ticked)
    QGroupBox *h=new QGroupBox("GPS and QZSS C/A: the carrier's half cycle");
    QVBoxLayout *hl=new QVBoxLayout(h);
    ca_half_reset=new QCheckBox("After a lost lock, its half cycle unknown until a subframe says");
    ca_half_reset->setToolTip("After a lost lock, keep the carrier out of RTK until its half cycle is known again "
        "(--ca-half-reset). Off by default until a live test.");
    hl->addWidget(ca_half_reset);
    QHBoxLayout *bits_row=new QHBoxLayout();
    ca_half_bits_on=new QCheckBox("Its half cycle from predicted bits in a row:");
    ca_half_bits=spin(20,40," bits");
    const QString bits_tip="Know the half cycle again from this many predicted bits in a row, about a second after a fade instead of 6 to 12 s "
                           "(--ca-half-bits). Off by default until a live test.";
    ca_half_bits_on->setToolTip(bits_tip);
    ca_half_bits->setToolTip(bits_tip);
    bits_row->addWidget(ca_half_bits_on);
    bits_row->addWidget(ca_half_bits);
    bits_row->addStretch(1);
    hl->addLayout(bits_row);
    connect(ca_half_bits_on,&QCheckBox::toggled,ca_half_bits,&QWidget::setEnabled);
    ca_half_tlm=new QCheckBox("A TLM word the other way up is a half cycle slip");
    ca_half_tlm->setToolTip("Start a new carrier arc when a known word comes out upside down (--ca-half-tlm). Off by default "
        "until a live test.");
    hl->addWidget(ca_half_tlm);
    hl->addWidget(note("Off by default until a live test. RTK's C/A phase check catches most half cycles while it has a reference; the observations file, "
                       "the daily files (PPP) and RTK's float before its first hold take the phase as it's flagged."));
    l->addWidget(h);
    QGroupBox *o=new QGroupBox("Other");
    QFormLayout *of=new QFormLayout(o);
    threads=spin(0,256,"");
    threads->setSpecialValueText("all the cores");
    of->addRow("Threads:",threads);
    extra=new QLineEdit();
    extra->setPlaceholderText("any other options, as on the command line");
    of->addRow("More options:",extra);
    of->addRow(note("gnss_receiver --help lists them all."));
    l->addWidget(o);
    l->addStretch();
    return w;
}

QWidget *SettingsDialog::page_program()
{
    QWidget *w=new QWidget();
    QVBoxLayout *l=new QVBoxLayout(w);
    QGroupBox *p=new QGroupBox("gnss_receiver");
    QFormLayout *pf=new QFormLayout(p);
    const QString found=ReceiverSettings().find_program();
    pf->addRow("Program:",path_row(program,found.isEmpty()?"not found: choose it":found,"",OpenFile));
    port=spin(1024,65535,"");
    port->setToolTip("the receiver's --gui-port, which the GUI connects to");
    pf->addRow("Port for the GUI:",port);
    pf->addRow(note("Started from here, the receiver keeps going if the GUI is closed, and the GUI finds it again when it's opened. "
                    "What it prints goes to ~/.cache/gnss_receiver/gnss_gui/receiver.log."));
    l->addWidget(p);
    l->addStretch();
    return w;
}

//(PPP: the daily RINEX files, the products and their sources, the signals,
//the antenna and the mask. Its settings are in the GUI's [ppp] group, not
//in ReceiverSettings; OK writes them (and CACHE/sources.conf).)
QWidget *SettingsDialog::page_ppp()
{
    QWidget *w=new QWidget();
    QVBoxLayout *l=new QVBoxLayout(w);
    QSettings st;
    const pppjob::Settings s=pppjob::load_settings(st);

    //(the daily files the receiver saves: ReceiverSettings' obs_daily_on,
    //obs_daily and obs_daily_interval, its --obs-daily, set and read with
    //the other pages' (set_from, settings()); on this page as they're what
    //PPP works from)
    QGroupBox *daily=new QGroupBox("Daily RINEX files (saved by the receiver)");
    const QString what="One RINEX 3 file per GPS day (a new one at midnight GPS time, 23:59:42 UTC): what the PPP tab works from. "
                       "The Output page's Observations file is another, one a run.";
    daily->setToolTip(what);
    QFormLayout *df=new QFormLayout(daily);
    obs_daily_on=new QCheckBox("Save one RINEX 3.05 file per GPS day");
    obs_daily_on->setToolTip(what);
    df->addRow(obs_daily_on);
    const QString daily_default=QDir::toNativeSeparators(ReceiverSettings::obs_daily_default());
    df->addRow("Save into:",path_row(obs_daily,daily_default,QString(),Folder));
    obs_daily->setToolTip("the folder the receiver saves the daily files into (made if it isn't there). Empty: "+daily_default);
    obs_daily_interval=new QComboBox();
    obs_daily_interval->addItem("30 s (the IGS's, for a day's file)",30.0);
    for(double x:{15.0,10.0,5.0,1.0})obs_daily_interval->addItem(QString("%1 s").arg(x),x);
    obs_daily_interval->setToolTip("How often an epoch is saved. 30 s is usual for a day's file; shorter makes bigger files and "
        "slower PPP.");
    df->addRow("Every:",obs_daily_interval);
    auto daily_on=[this](bool on)
    {
        obs_daily->parentWidget()->setEnabled(on);
        obs_daily_interval->setEnabled(on);
    };
    connect(obs_daily_on,&QCheckBox::toggled,this,daily_on);
    daily_on(false);
    l->addWidget(daily);

    //(the folder PPP processes: the receiver's daily folder by default,
    //followed as it changes; or a folder of its own)
    QGroupBox *station=new QGroupBox("Station: the daily files PPP processes");
    QFormLayout *stf=new QFormLayout(station);
    ppp_station_same=new QCheckBox("Process the folder the receiver saves daily files into");
    ppp_station_same->setToolTip("Unticked: a folder of its own, for another receiver's files or an archive.");
    stf->addRow(ppp_station_same);
    stf->addRow("Daily RINEX folder:",path_row(ppp_station,"the daily RINEX files' folder",QString(),Folder));
    ppp_station->setToolTip("The daily RINEX 3 files PPP processes (.rnx or .rnx.gz), a day each.");
    stf->addRow(note("One IGS-named RINEX 3 file a day: the receiver's daily files, or any (SSSS00CCC_R_YYYYDDD0000_01D_30S_MO.rnx)."));
    //(opt-in: each day processed by itself once it's over, as Process would,
    //while the GUI is open; better products later as the box below does)
    ppp_auto_process=new QCheckBox("Process each day by itself once its GPS day is over");
    ppp_auto_process->setToolTip("While this window is open, process each day a few minutes after its GPS day ends (midnight GPS "
        "time, 23:59:42 UTC), with the best products out then.");
    stf->addRow(ppp_auto_process);
    l->addWidget(station);
    //(ticked, the box shows the receiver's folder (ppp_update_station, from
    //set_from on); the folder of its own is kept meanwhile, for unticking)
    ppp_station_same->setChecked(s.station_same);
    ppp_station_own=s.station_same?QString():s.station_dir;
    connect(ppp_station_same,&QCheckBox::toggled,this,[this](bool on)
    {
        if(on)ppp_station_own=ppp_station->text();
        else ppp_station->setText(ppp_station_own.trimmed().isEmpty()?daily_dir():ppp_station_own);
        ppp_update_station();
    });
    connect(obs_daily,&QLineEdit::textChanged,this,[this]{ppp_update_station();});

    QGroupBox *products=new QGroupBox("Products");
    QFormLayout *pf=new QFormLayout(products);
    ppp_set=new QComboBox();
    ppp_set->setObjectName("ppp_set");
    //(the centres' sets gnss_ppp takes (--set), in the order Auto tries
    //them, CODE's final first (the user, 29 Dec))
    const struct {const char *label,*tag,*tip;} sets[]=
    {
        {"Auto (best available)","auto","the best that's out for the day"},
        {"CODE final (COD, Bern)","cod-fin","about two weeks after the day; Auto's first choice"},
        {"Wuhan final (WUM)","wum-fin","about two weeks after the day, sometimes later"},
        {"IGS final","igs-fin","the IGS's combined final, about two weeks after the day: GPS only"},
        {"GFZ rapid (Potsdam)","gfz-rap","about 15:30 UTC the day after"},
        {"Wuhan rapid (WUM)","wum-rap","about three days after the day"},
        {"Wuhan preliminary (WUM)","wum-nrt","a new one about every hour; better ones replace it"}
    };
    for(const auto &x:sets)
    {
        ppp_set->addItem(x.label,x.tag);
        ppp_set->setItemData(ppp_set->count()-1,x.tip,Qt::ToolTipRole);
    }
    ppp_set->setToolTip("Auto takes the best out for the day: final (CODE's first, then Wuhan's), else rapid, else "
        "preliminary. If a centre's servers don't answer the next is used.");
    pf->addRow("Product set:",ppp_set);
    pf->addRow("Cache:",path_row(ppp_cache,"the products' cache",QString(),Folder));
    ppp_cache->setToolTip("Where the downloaded products, their sources and the results are kept.");
    ppp_cache_only=new QCheckBox("Use only the cache (no downloads)");
    ppp_cache_only->setToolTip("Download nothing: a day whose products aren't in the cache can't be processed.");
    pf->addRow(ppp_cache_only);
    ppp_keep_superseded=new QCheckBox("Keep superseded products");
    ppp_keep_superseded->setToolTip("Keep a day's preliminary and rapid products after better ones have replaced them. Unticked, "
        "they're removed.");
    pf->addRow(ppp_keep_superseded);
    ppp_predicted_hours=dspin(0,24,1,0.5," h");
    ppp_predicted_hours->setObjectName("ppp_predicted_hours");
    ppp_predicted_hours->setToolTip(QString("Preliminary orbits and clocks are observed for 24 hours, then PREDICTED. This many hours of the predicted "
        "part are used; later data waits for a newer run. 0: only the observed part. The default is %1 h.")
        .arg(gnss::ppp_nrt_predicted_hours_default,0,'g',3));
    pf->addRow("Preliminary products: use their predicted part for up to",ppp_predicted_hours);
    ppp_auto_upgrade=new QCheckBox("Process again automatically when better products are out");
    ppp_auto_upgrade->setToolTip("Look once an hour for better products and process those days again, one at a time: rapid, then "
        "final. A final day is left alone, unless it was made without a file it needed. The earlier result is kept.");
    pf->addRow(ppp_auto_upgrade);
    l->addWidget(products);

    QGroupBox *sources_box=new QGroupBox("Sources (where each kind of product comes from)");
    QVBoxLayout *sv=new QVBoxLayout(sources_box);
    sv->addWidget(note("One rule a line: the file kind (SP3 CLK ERP BIA ATX GPT3 BIAS GIM DEFMODEL GEOID; MARKS and MARK, LINZ's geodetic marks "
                       "for the map; GRID, the datums' official grids, the PROJ CDN's by default, {file} a grid's name and the set a grid's "
                       "id, egm2008, for its own copy), the product set (or any), and the URL or local path. Placeholders: {week} {yyyy} {yy} {doy} {hh} {file}; "
                       "for the marks {key} (the LDS key, Settings, Map) and {code}. The first rule that has the file wins."));
    ppp_sources=new QTableWidget(0,3);
    ppp_sources->setHorizontalHeaderLabels({"Kind","Set","Template"});
    ppp_sources->horizontalHeader()->setSectionResizeMode(0,QHeaderView::ResizeToContents);
    ppp_sources->horizontalHeader()->setSectionResizeMode(1,QHeaderView::ResizeToContents);
    ppp_sources->horizontalHeader()->setSectionResizeMode(2,QHeaderView::Stretch);
    ppp_sources->verticalHeader()->setVisible(false);
    ppp_sources->setSelectionBehavior(QAbstractItemView::SelectRows);
    ppp_sources->setSelectionMode(QAbstractItemView::ExtendedSelection);
    ppp_sources->setEditTriggers(QAbstractItemView::DoubleClicked|QAbstractItemView::EditKeyPressed|QAbstractItemView::SelectedClicked);
    ppp_sources->setMinimumHeight(170);
    sv->addWidget(ppp_sources,1);
    QHBoxLayout *buttons=new QHBoxLayout;
    QPushButton *add=new QPushButton("Add",sources_box);
    QPushButton *remove=new QPushButton("Remove",sources_box);
    QPushButton *up=new QPushButton("Move up",sources_box);
    QPushButton *down=new QPushButton("Move down",sources_box);
    QPushButton *defs=new QPushButton("Restore defaults",sources_box);
    for(QPushButton *b:{add,remove,up,down,defs})buttons->addWidget(b);
    buttons->addStretch();
    sv->addLayout(buttons);
    l->addWidget(sources_box,1);
    connect(add,&QPushButton::clicked,this,[this]
    {
        const int at=ppp_sources->currentRow()>=0?ppp_sources->currentRow()+1:ppp_sources->rowCount();
        ppp_sources->insertRow(at);
        ppp_sources->setItem(at,0,new QTableWidgetItem("SP3"));
        ppp_sources->setItem(at,1,new QTableWidgetItem("any"));
        ppp_sources->setItem(at,2,new QTableWidgetItem(QString()));
        ppp_sources->setCurrentCell(at,2);
        ppp_sources->editItem(ppp_sources->item(at,2));
    });
    connect(remove,&QPushButton::clicked,this,[this]
    {
        QList<int> rows;
        for(const QModelIndex &i:ppp_sources->selectionModel()->selectedRows())rows<<i.row();
        std::sort(rows.begin(),rows.end(),std::greater<int>());
        for(int r:rows)ppp_sources->removeRow(r);
    });
    connect(up,&QPushButton::clicked,this,[this]
    {
        const int r=ppp_sources->currentRow(),t=r-1;
        if((r<0)||(t<0)||(t>=ppp_sources->rowCount()))return;
        QString a[3],b[3];
        for(int c=0;c<3;c++)
        {
            a[c]=ppp_sources->item(r,c)?ppp_sources->item(r,c)->text():QString();
            b[c]=ppp_sources->item(t,c)?ppp_sources->item(t,c)->text():QString();
        }
        for(int c=0;c<3;c++)
        {
            ppp_sources->setItem(r,c,new QTableWidgetItem(b[c]));
            ppp_sources->setItem(t,c,new QTableWidgetItem(a[c]));
        }
        ppp_sources->setCurrentCell(t,ppp_sources->currentColumn());
    });
    connect(down,&QPushButton::clicked,this,[this]
    {
        const int r=ppp_sources->currentRow(),t=r+1;
        if((r<0)||(t<0)||(t>=ppp_sources->rowCount()))return;
        QString a[3],b[3];
        for(int c=0;c<3;c++)
        {
            a[c]=ppp_sources->item(r,c)?ppp_sources->item(r,c)->text():QString();
            b[c]=ppp_sources->item(t,c)?ppp_sources->item(t,c)->text():QString();
        }
        for(int c=0;c<3;c++)
        {
            ppp_sources->setItem(r,c,new QTableWidgetItem(b[c]));
            ppp_sources->setItem(t,c,new QTableWidgetItem(a[c]));
        }
        ppp_sources->setCurrentCell(t,ppp_sources->currentColumn());
    });
    connect(defs,&QPushButton::clicked,this,[this]{ppp_fill_sources(pppjob::default_sources());});

    QGroupBox *signals_box=new QGroupBox("Signals");
    QFormLayout *gf=new QFormLayout(signals_box);
    ppp_signals=new QComboBox();
    ppp_signals->addItem("Automatic from the file","auto");
    ppp_signals->addItem("LC29H set (L5 + BeiDou)","lc29h");
    ppp_signals->addItem("GPS only","gps");
    ppp_signals->setToolTip("Automatic uses what the day's file has: L5 and E5a, and BeiDou, when they're there.");
    gf->addRow("Signals and systems:",ppp_signals);
    ppp_ar=new QComboBox();
    ppp_ar->addItem("Off","off");
    ppp_ar->addItem("When the products allow it","auto");
    ppp_ar->setToolTip("Fix the carrier phase's whole cycles when the products allow it: a better position, mostly in "
        "east. The result says fixed or float, and why.");
    gf->addRow("Ambiguity resolution:",ppp_ar);
    l->addWidget(signals_box);

    QGroupBox *antenna=new QGroupBox("Antenna");
    QFormLayout *af=new QFormLayout(antenna);
    ppp_antenna=new QLineEdit();
    ppp_antenna->setPlaceholderText("the RINEX header's (TYPE RADOME)");
    ppp_antenna->setToolTip("The antenna's ANTEX name and radome, e.g. \"LEIAR25.R4 NONE\". Empty: as in the RINEX file.");
    af->addRow("ANTEX type:",ppp_antenna);
    ppp_arp=new QLineEdit();
    ppp_arp->setPlaceholderText("the RINEX delta H");
    ppp_arp->setToolTip("The height of the antenna's reference point (the bottom of its mount) above the mark, in metres, "
        "in place of the RINEX file's. Empty: the file's.");
    af->addRow("ARP height (m):",ppp_arp);
    ppp_mask=dspin(0,90,1,1,QString::fromUtf8("°"));
    ppp_mask->setToolTip("Satellites lower than this are left out.");
    af->addRow("Elevation mask:",ppp_mask);
    l->addWidget(antenna);
    l->addStretch();

    ppp_station->setText(s.station_dir);
    set_combo(ppp_set,s.set);
    ppp_cache->setText(s.cache_dir);
    ppp_cache_only->setChecked(s.cache_only);
    ppp_keep_superseded->setChecked(s.keep_superseded);
    ppp_auto_upgrade->setChecked(s.auto_upgrade);
    ppp_auto_process->setChecked(s.auto_process);
    set_combo(ppp_signals,s.signals_mode);
    set_combo(ppp_ar,s.ar);
    ppp_antenna->setText(s.antenna);
    ppp_arp->setText(std::isfinite(s.arp_height)?QString::number(s.arp_height,'g',12):QString());
    ppp_mask->setValue(s.mask);
    ppp_predicted_hours->setValue(s.predicted_hours);
    ppp_load_sources();
    //(a new cache folder: its sources, not the old one's)
    connect(ppp_cache,&QLineEdit::editingFinished,this,[this]{ppp_load_sources();});
    if(QWidget *row=ppp_cache->parentWidget())
        if(QToolButton *b=row->findChild<QToolButton *>())
            connect(b,&QToolButton::clicked,this,[this]{ppp_load_sources();});
    return w;
}

void SettingsDialog::ppp_fill_sources(const QVector<pppjob::SourceRule> &rules)
{
    ppp_sources->setRowCount(rules.size());
    for(int i=0;i<rules.size();i++)
    {
        ppp_sources->setItem(i,0,new QTableWidgetItem(rules[i].kind));
        ppp_sources->setItem(i,1,new QTableWidgetItem(rules[i].set));
        ppp_sources->setItem(i,2,new QTableWidgetItem(rules[i].tmpl));
    }
    ppp_sources->resizeColumnsToContents();
    ppp_sources->horizontalHeader()->setSectionResizeMode(2,QHeaderView::Stretch);
}

void SettingsDialog::ppp_load_sources()
{
    const QString cache=pppjob::absolute_dir(ppp_cache->text());
    QString error;
    ppp_fill_sources(pppjob::load_sources_file(cache,error));
    QString tip=cache.isEmpty()
        ?QString("Choose the cache folder: the sources file lives in it, and gnss_ppp reads it from there; you never need to open it.")
        :QString("Saved in %1 (gnss_ppp reads it from there; you never need to open it).").arg(pppjob::sources_file(cache));
    if(!error.isEmpty())tip+="\n"+error;
    ppp_sources->setToolTip(tip);
}

QVector<pppjob::SourceRule> SettingsDialog::ppp_rules() const
{
    QVector<pppjob::SourceRule> r;
    for(int i=0;i<ppp_sources->rowCount();i++)
    {
        auto cell=[&](int c){const QTableWidgetItem *it=ppp_sources->item(i,c);return it?it->text().trimmed():QString();};
        pppjob::SourceRule x;
        x.kind=cell(0);
        x.set=cell(1);
        x.tmpl=cell(2);
        //(a row being added and left empty isn't a rule)
        if(x.kind.isEmpty()&&x.set.isEmpty()&&x.tmpl.isEmpty())continue;
        r.push_back(x);
    }
    return r;
}

QString SettingsDialog::daily_dir() const
{
    return pppjob::receiver_daily_dir(obs_daily->text());
}

void SettingsDialog::ppp_update_station()
{
    //(ticked: the receiver's daily folder, followed as it's changed; a box
    //that names it already is left as it was written)
    const bool same=ppp_station_same->isChecked();
    if(same&&!pppjob::same_dir(ppp_station->text(),daily_dir()))ppp_station->setText(daily_dir());
    if(QWidget *row=ppp_station->parentWidget())row->setEnabled(!same);
}

void SettingsDialog::ppp_set_defaults()
{
    //(the page's options alone, for Defaults: the folders and the antenna
    //are the user's, kept, and the sources have their own Restore defaults)
    set_combo(ppp_set,"auto");
    ppp_cache_only->setChecked(false);
    ppp_keep_superseded->setChecked(false);
    ppp_auto_upgrade->setChecked(true);
    ppp_auto_process->setChecked(false);
    set_combo(ppp_signals,"auto");
    set_combo(ppp_ar,"auto");
    ppp_mask->setValue(10);
    ppp_predicted_hours->setValue(gnss::ppp_nrt_predicted_hours_default);
}

bool SettingsDialog::ppp_save(QString &error)
{
    error.clear();
    const QVector<pppjob::SourceRule> rules=ppp_rules();
    static const QStringList kinds={"SP3","CLK","ERP","BIA","ATX","GPT3","BIAS","GIM","DEFMODEL","GEOID","MARKS","MARK","GRID","TILES"};
    for(int i=0;i<rules.size();i++)
    {
        const pppjob::SourceRule &x=rules[i];
        if(x.kind.isEmpty()||x.set.isEmpty()||x.tmpl.isEmpty())
        {
            error=QString("Sources row %1: a kind, a set and a template are needed.").arg(i+1);
            return false;
        }
        if(!kinds.contains(x.kind))
        {
            error=QString("Sources row %1: unknown kind \"%2\" (SP3 CLK ERP BIA ATX GPT3 BIAS GIM DEFMODEL GEOID MARKS MARK GRID TILES).").arg(i+1).arg(x.kind);
            return false;
        }
        if(x.tmpl.contains(QRegularExpression("\\s")))
        {
            error=QString("Sources row %1: a template can't contain spaces.").arg(i+1);
            return false;
        }
    }
    if(rules.isEmpty())
    {
        error="Sources: there are no rules. Add one, or Restore defaults.";
        return false;
    }
    const QString cache=pppjob::absolute_dir(ppp_cache->text());
    if(!cache.isEmpty()&&!pppjob::save_sources_file(cache,rules,error))return false;
    pppjob::Settings s;
    s.station_dir=ppp_station->text().trimmed();
    s.station_same=ppp_station_same->isChecked();
    s.cache_dir=ppp_cache->text().trimmed();
    s.set=ppp_set->currentData().toString();
    s.cache_only=ppp_cache_only->isChecked();
    s.keep_superseded=ppp_keep_superseded->isChecked();
    s.auto_upgrade=ppp_auto_upgrade->isChecked();
    s.auto_process=ppp_auto_process->isChecked();
    s.signals_mode=ppp_signals->currentData().toString();
    s.ar=ppp_ar->currentData().toString();
    s.antenna=ppp_antenna->text().trimmed();
    const QString arp=ppp_arp->text().trimmed();
    if(!arp.isEmpty())
    {
        bool ok=false;
        const double v=arp.toDouble(&ok);
        if(!ok)
        {
            error="Antenna: the ARP height is a number of metres, or empty for the RINEX header's.";
            return false;
        }
        s.arp_height=v;
    }
    s.mask=ppp_mask->value();
    s.predicted_hours=ppp_predicted_hours->value();
    QSettings st;
    pppjob::save_settings(st,s);
    return true;
}

void SettingsDialog::set_from(const ReceiverSettings &s)
{
    in_sdrplay->setChecked(s.input=="sdrplay");
    in_file->setChecked(s.input=="file");
    in_raw->setChecked(s.input=="raw");
    in_tcp->setChecked(s.input=="tcp");
    in_sim->setChecked(s.input=="sim");
    in_rtlsdr->setChecked(s.input=="rtlsdr");
    in_lc29h->setChecked(s.input=="lc29h");
    list_serial_ports();
    lc29h_port->setEditText(s.lc29h_port);
    {
        const int bi=lc29h_baud->findData(s.lc29h_baud);
        if(bi>=0)lc29h_baud->setCurrentIndex(bi);
    }
    lc29h_record->setText(s.lc29h_record);
    rtl_rf->setValue(s.rtl_rf_mhz);
    rtl_bias_t->setChecked(s.rtl_bias_t);
    rtl_gain_auto->setChecked(s.rtl_gain_auto);
    rtl_gain->setValue(s.rtl_gain);
    rtl_gain->setEnabled(!s.rtl_gain_auto);
    rtl_rate->setValue(s.rtl_rate_msps);
    rtl_serial->setText(s.rtl_serial);
    rf->setValue(s.rf_mhz);
    bias_t->setChecked(s.bias_t);
    lna->setValue(s.lna);
    gain->setCurrentIndex(s.agc?0:1);
    agc_dbfs->setValue(s.agc_dbfs);
    gr->setValue(s.gr);
    bandwidth->setCurrentIndex(qMax(0,bandwidth->findData(s.bandwidth_khz)));
    sdr_rate->setCurrentIndex(qMax(0,sdr_rate->findData(s.rate_khz)));
    serial->setText(s.serial);
    file->setText(s.file);
    file_offset->setValue(s.file_offset);
    raw->setText(s.raw);
    tcp->setText(s.tcp);
    set_combo(format,s.format);
    rate->setValue(s.rate_msps);
    sim_seconds->setValue((int)s.sim_seconds);
    realtime->setChecked(s.realtime);
    seconds->setValue(s.seconds);
    tuner_offset->setText(s.tuner_offset);
    gps->setChecked(s.gps);
    galileo->setChecked(s.galileo);
    beidou->setChecked(s.beidou);
    qzss->setChecked(s.qzss);
    qzss->setEnabled(s.gps);
    l1c->setChecked(s.l1c);
    l1c->setEnabled(s.gps);
    set_combo(sbas,s.sbas);
    sbas_service_area->setChecked(s.sbas_service_area);
    sbas_service_area->setEnabled(combo_value(sbas)=="auto");
    approx->setText(s.approx);
    time->setText(s.time);
    almanac->setText(s.almanac);
    nav->setText(s.nav);
    cold->setChecked(s.cold);
    set_combo(dynamics,s.dynamics);
    {
        const int i=fix_rate->findData(s.fix_rate);
        fix_rate->setCurrentIndex((i>=0)?i:0);
    }
    set_combo(solver,s.solver);
    set_combo(iono,s.iono);
    smoothing->setValue(s.smoothing);
    fix_gps->setChecked(s.fix_gps);
    fix_galileo->setChecked(s.fix_galileo);
    fix_beidou->setChecked(s.fix_beidou);
    el_mask->setValue(s.elevation_mask);
    cn0_mask->setValue(s.cn0_mask);
    el_hyst->setValue(s.elevation_hysteresis);
    cn0_hyst->setValue(s.cn0_hysteresis);
    cn0_deficit->setChecked(s.cn0_deficit);
    ref->setText(s.ref);
    obs->setText(s.obs);
    obs_interval->setValue(s.obs_interval);
    obs_daily_on->setChecked(s.obs_daily_on);
    obs_daily->setText(s.obs_daily);
    {
        //(an interval that isn't one of the list's: added, so it's kept)
        int i=obs_daily_interval->findData(s.obs_daily_interval);
        if(i<0)
        {
            obs_daily_interval->addItem(QString("%1 s").arg(s.obs_daily_interval),s.obs_daily_interval);
            i=obs_daily_interval->count()-1;
        }
        obs_daily_interval->setCurrentIndex(i);
    }
    //(the PPP page's station, when it's the receiver's daily folder)
    ppp_update_station();
    nav_out->setText(s.nav_out);
    nav_out_version->setCurrentIndex((s.nav_out_version==4)?1:0);
    nmea->setText(s.nmea);
    nmea_tcp->setChecked(s.nmea_tcp);
    nmea_tcp_port->setValue(s.nmea_tcp_port);
    {
        const QString lis=s.nmea_tcp_listen.trimmed();
        const bool local=lis.isEmpty()||(lis=="127.0.0.1")||(lis=="::1")||(lis=="[::1]")||(lis=="localhost");
        const bool every=(lis=="*")||(lis=="0.0.0.0")||(lis=="::")||(lis=="[::]");
        nmea_tcp_listen_mode->setCurrentIndex(local?0:(every?1:2));
        //(one of the list's shown as its choice, with what it is)
        nmea_tcp_listen->setCurrentIndex(-1);
        set_combo(nmea_tcp_listen,(local||every)?QString():lis);
    }
    nmea_extra->setChecked(s.nmea_extra);
    emit nmea_tcp->toggled(nmea_tcp->isChecked());
    sbas_log->setText(s.sbas_log);
    csv_dir->setText(s.csv_dir);
    state_dir->setText(s.state_dir);
    no_state->setChecked(s.no_state);
    ntrip->setChecked(s.ntrip);
    ntrip_port->setValue(s.ntrip_port);
    ntrip_mount->setText((s.ntrip_mount=="GNSS")?QString():s.ntrip_mount);
    ntrip_user->setText(s.ntrip_user);
    ntrip_password->setText(s.ntrip_password);
    {
        const QString lis=s.ntrip_listen.trimmed();
        const bool local=(lis=="127.0.0.1")||(lis=="::1")||(lis=="[::1]")||(lis=="localhost");
        ntrip_listen->setCurrentIndex(-1);
        ntrip_listen_mode->setCurrentIndex(lis.isEmpty()?0:(local?1:2));
        ntrip_listen->setCurrentIndex(-1);
        set_combo(ntrip_listen,(lis.isEmpty()||local)?QString():lis);
    }
    ntrip_require->setChecked(s.ntrip_require_password);
    ntrip_relay->setChecked(s.ntrip_relay);
    ntrip_relay_mount->setText(s.ntrip_relay_mount);
    rtcm_file->setText(s.rtcm_file);
    rtcm_msm->setCurrentIndex((s.rtcm_msm==7)?1:0);
    rtcm_station->setValue(s.rtcm_station);
    rtcm_eph_gps->setChecked(s.rtcm_eph_gps);
    rtcm_eph_qzss->setChecked(s.rtcm_eph_qzss);
    rtcm_eph_gal->setChecked(s.rtcm_eph_gal);
    rtcm_eph_bds->setChecked(s.rtcm_eph_bds);
    base->setText(s.base);
    base_survey->setValue(s.base_survey);
    {
        //(a datum by its name: the list's, or one the catalogue knows added)
        auto set_datum=[](QComboBox *c,const QString &d,int none)
        {
            const QString n=ReceiverSettings::datum_name(d);
            int i=n.isEmpty()?none:c->findData(n);
            if(i<0)
            {
                c->addItem(n,n);
                i=c->count()-1;
            }
            c->setCurrentIndex(i);
        };
        set_datum(base_datum,s.base_datum,0);
        set_datum(rtk_datum,s.rtk_datum,0);
        //(the survey point chosen, by its id; one that's gone kept by its
        //name, said: Start says so too)
        int pi=s.base_point.isEmpty()?-1:base_point->findData(s.base_point);
        if((pi<0)&&!s.base_point.isEmpty())
        {
            base_point->addItem(look::icon("dialog-warning"),QString("%1 — not in the survey points now").arg(s.base_point_name.isEmpty()?QString("(no name)"):s.base_point_name),
                                s.base_point);
            pi=base_point->count()-1;
            base_point->setItemData(pi,s.base_point_name,Qt::UserRole+1);
        }
        base_point->setCurrentIndex(pi);
        //(how: as chosen; from before 9 Dec, typed if there's a position.
        //A typed position that's exactly a survey point's as its menu put it
        //in (the user's base, 9 Dec): that point, with its datum, shown so
        //before OK keeps it)
        QString from=s.base_from;
        if((from!="point")&&(from!="survey"))from=s.base.trimmed().isEmpty()?QString("survey"):QString("typed");
        if((from=="typed")&&ReceiverSettings::datum_name(s.base_datum).isEmpty())
            for(const Place &p:places)
                if(!p.id.isEmpty()&&p.has_height&&(p.text==s.base.trimmed()))
                {
                    base_point->setCurrentIndex(base_point->findData(p.id));
                    from="point";
                    break;
                }
        ((from=="point")?base_from_point:((from=="typed")?base_typed:base_surveyed))->setChecked(true);
    }
    emit ntrip->toggled(ntrip->isChecked());
    radio_out->setChecked(s.radio_out);
    radio_out_port->setEditText(s.radio_out_port);
    {
        const int bi=radio_out_baud->findData(s.radio_out_baud);
        radio_out_baud->setCurrentIndex((bi>=0)?bi:0);
        const int ri=radio_rate->findData(s.radio_rate);
        radio_rate->setCurrentIndex((ri>=0)?ri:radio_rate->findData(QString("air-2.4k")));
        radio_rate_bps->setValue(s.radio_rate_bps);
        radio_eph->setChecked(s.radio_eph);
        radio_whole->setChecked(s.radio_whole);
        const int fi=radio_from->findData(s.radio_from);
        radio_from->setCurrentIndex((fi>=0)?fi:0);
        radio_all->setChecked(s.radio_all_signals);
        const int ii=radio_in_baud->findData(s.radio_in_baud);
        radio_in_baud->setCurrentIndex((ii>=0)?ii:0);
        radio_in_port->setEditText(s.radio_in_port);
    }
    emit radio_out->toggled(radio_out->isChecked());
    rtk->setChecked(s.rtk);
    ((s.rtk_source=="file")?rtk_from_file:((s.rtk_source=="radio")?rtk_radio:rtk_caster))->setChecked(true);
    rtk_host->setText((s.rtk_host=="positionz-rt.linz.govt.nz")?QString():s.rtk_host);
    rtk_port->setValue(s.rtk_port);
    rtk_mount->setEditText(s.rtk_mount);
    rtk_user->setText(s.rtk_user);
    rtk_password->setText(s.rtk_password);
    rtk_gga->setChecked(s.rtk_gga);
    rtk_record->setText(s.rtk_record);
    rtk_file->setText(s.rtk_file);
    rtk_mode->setCurrentIndex(qMax(0,rtk_mode->findData(s.rtk_mode)));
    rtk_float_only->setChecked(s.rtk_float_only);
    rtk_bie->setChecked(s.rtk_bie);
    rtk_bie->setEnabled(!s.rtk_float_only);
    rtk_max_km->setValue(std::isfinite(s.rtk_max_km)?s.rtk_max_km:ReceiverSettings().rtk_max_km);
    rtk_max_km2->setValue(std::isfinite(s.rtk_max_km2)?s.rtk_max_km2:ReceiverSettings().rtk_max_km2);
    update_max_km_warning();
    emit rtk->toggled(rtk->isChecked());
    state_dir->parentWidget()->setEnabled(!s.no_state);
    fixed_loops->setChecked(s.fixed_loops);
    no_vector->setChecked(s.no_vector);
    octave_loops->setChecked(s.octave_loops);
    no_bit_prediction->setChecked(s.no_bit_prediction);
    keep_repeats->setChecked(s.keep_repeats);
    narrow_channel_search->setChecked(s.narrow_channel_search);
    ca_half_reset->setChecked(s.ca_half_reset);
    ca_half_bits_on->setChecked(s.ca_half_bits_on);
    ca_half_bits->setValue(s.ca_half_bits);
    ca_half_bits->setEnabled(s.ca_half_bits_on);
    ca_half_tlm->setChecked(s.ca_half_tlm);
    threads->setValue(s.threads);
    extra->setText(s.extra);
    program->setText(s.program);
    port->setValue(s.port);
    update_command();
}

ReceiverSettings SettingsDialog::settings() const
{
    ReceiverSettings s;
    s.input=in_sdrplay->isChecked()?"sdrplay":(in_file->isChecked()?"file":(in_raw->isChecked()?"raw":(in_tcp->isChecked()?"tcp":(in_sim->isChecked()?"sim":(in_rtlsdr->isChecked()?"rtlsdr":"lc29h")))));
    {
        //(the port's name: the list's "COM5  description" shows both)
        QString p=lc29h_port->currentText().trimmed();
        const int sp=p.indexOf("  ");
        if(sp>0)p=p.left(sp);
        s.lc29h_port=p;
    }
    s.lc29h_baud=lc29h_baud->currentData().toInt();
    s.lc29h_record=lc29h_record->text().trimmed();
    s.rtl_rf_mhz=rtl_rf->value();
    s.rtl_bias_t=rtl_bias_t->isChecked();
    s.rtl_gain_auto=rtl_gain_auto->isChecked();
    s.rtl_gain=rtl_gain->value();
    s.rtl_rate_msps=rtl_rate->value();
    s.rtl_serial=rtl_serial->text().trimmed();
    s.rf_mhz=rf->value();
    s.bias_t=bias_t->isChecked();
    s.lna=lna->value();
    s.agc=gain->currentData().toBool();
    s.agc_dbfs=agc_dbfs->value();
    s.gr=gr->value();
    s.bandwidth_khz=bandwidth->currentData().toInt();
    s.rate_khz=sdr_rate->currentData().toInt();
    s.serial=serial->text().trimmed();
    s.file=file->text().trimmed();
    s.file_offset=file_offset->value();
    s.raw=raw->text().trimmed();
    s.tcp=tcp->text().trimmed();
    s.format=format->currentData().toString();
    s.rate_msps=rate->value();
    s.sim_seconds=sim_seconds->value();
    s.realtime=realtime->isChecked();
    s.seconds=seconds->value();
    s.tuner_offset=tuner_offset->text().trimmed();
    s.gps=gps->isChecked();
    s.galileo=galileo->isChecked();
    s.beidou=beidou->isChecked();
    s.qzss=qzss->isChecked();
    s.l1c=l1c->isChecked();
    s.sbas=combo_value(sbas);
    s.sbas_service_area=sbas_service_area->isChecked();
    s.approx=approx->text().trimmed();
    s.time=time->text().trimmed();
    s.almanac=almanac->text().trimmed();
    s.nav=nav->text().trimmed();
    s.cold=cold->isChecked();
    s.dynamics=dynamics->currentData().toString();
    s.fix_rate=fix_rate->currentData().toInt();
    s.solver=solver->currentData().toString();
    s.iono=iono->currentData().toString();
    s.smoothing=smoothing->value();
    s.fix_gps=fix_gps->isChecked();
    s.fix_galileo=fix_galileo->isChecked();
    s.fix_beidou=fix_beidou->isChecked();
    s.elevation_mask=el_mask->value();
    s.cn0_mask=cn0_mask->value();
    s.elevation_hysteresis=el_hyst->value();
    s.cn0_hysteresis=cn0_hyst->value();
    s.cn0_deficit=cn0_deficit->isChecked();
    s.ref=ref->text().trimmed();
    s.obs=obs->text().trimmed();
    s.obs_interval=obs_interval->value();
    s.obs_daily_on=obs_daily_on->isChecked();
    s.obs_daily=obs_daily->text().trimmed();
    s.obs_daily_interval=obs_daily_interval->currentData().toDouble();
    s.nav_out=nav_out->text().trimmed();
    s.nav_out_version=nav_out_version->currentData().toInt();
    s.nmea=nmea->text().trimmed();
    s.nmea_tcp=nmea_tcp->isChecked();
    s.nmea_tcp_port=nmea_tcp_port->value();
    {
        //(One address with none typed: this computer only, the safe default)
        const int lm=nmea_tcp_listen_mode->currentIndex();
        const QString typed=combo_value(nmea_tcp_listen);
        s.nmea_tcp_listen=(lm==1)?QString("*"):(((lm==2)&&!typed.isEmpty())?typed:QString("127.0.0.1"));
    }
    s.nmea_extra=nmea_extra->isChecked();
    s.sbas_log=sbas_log->text().trimmed();
    s.csv_dir=csv_dir->text().trimmed();
    s.state_dir=state_dir->text().trimmed();
    s.no_state=no_state->isChecked();
    s.ntrip=ntrip->isChecked();
    s.ntrip_port=ntrip_port->value();
    s.ntrip_mount=ntrip_mount->text().trimmed().isEmpty()?QString("GNSS"):ntrip_mount->text().trimmed();
    s.ntrip_user=ntrip_user->text();
    s.ntrip_password=ntrip_password->text();
    {
        //(One address with none typed: every address, as the receiver's default)
        const int lm=ntrip_listen_mode->currentIndex();
        s.ntrip_listen=(lm==1)?QString("127.0.0.1"):((lm==2)?combo_value(ntrip_listen):QString());
    }
    s.ntrip_require_password=ntrip_require->isChecked();
    s.ntrip_relay=ntrip_relay->isChecked();
    s.ntrip_relay_mount=ntrip_relay_mount->text().trimmed();
    s.rtcm_file=rtcm_file->text().trimmed();
    s.rtcm_msm=rtcm_msm->currentData().toInt();
    s.rtcm_station=rtcm_station->value();
    s.rtcm_eph_gps=rtcm_eph_gps->isChecked();
    s.rtcm_eph_qzss=rtcm_eph_qzss->isChecked();
    s.rtcm_eph_gal=rtcm_eph_gal->isChecked();
    s.rtcm_eph_bds=rtcm_eph_bds->isChecked();
    s.base=base->text().trimmed();
    s.base_survey=base_survey->value();
    s.base_from=base_from_point->isChecked()?QString("point"):(base_typed->isChecked()?QString("typed"):QString("survey"));
    s.base_datum=base_datum->currentData().toString();
    s.base_point=base_point->currentData().toString();
    s.base_point_name=base_point->currentData(Qt::UserRole+1).toString();
    s.rtk_datum=rtk_datum->currentData().toString();
    s.rtk=rtk->isChecked();
    s.rtk_source=rtk_from_file->isChecked()?"file":(rtk_radio->isChecked()?"radio":"caster");
    s.radio_in_port=radio_in_port->currentText().trimmed();
    s.radio_in_baud=radio_in_baud->currentData().toInt();
    s.radio_out=radio_out->isChecked();
    s.radio_out_port=radio_out_port->currentText().trimmed();
    s.radio_out_baud=radio_out_baud->currentData().toInt();
    s.radio_rate=radio_rate->currentData().toString();
    s.radio_rate_bps=radio_rate_bps->value();
    s.radio_eph=radio_eph->isChecked();
    s.radio_whole=radio_whole->isChecked();
    s.radio_from=radio_from->currentData().toString();
    s.radio_all_signals=radio_all->isChecked();
    s.rtk_host=rtk_host->text().trimmed().isEmpty()?QString("positionz-rt.linz.govt.nz"):rtk_host->text().trimmed();
    s.rtk_port=rtk_port->value();
    s.rtk_mount=rtk_mount->currentText().trimmed();
    s.rtk_user=rtk_user->text().trimmed();
    s.rtk_password=rtk_password->text();
    s.rtk_gga=rtk_gga->isChecked();
    s.rtk_record=rtk_record->text().trimmed();
    s.rtk_file=rtk_file->text().trimmed();
    s.rtk_mode=rtk_mode->currentData().toString();
    s.rtk_float_only=rtk_float_only->isChecked();
    s.rtk_bie=rtk_bie->isChecked();
    s.rtk_max_km=rtk_max_km->value();
    s.rtk_max_km2=rtk_max_km2->value();
    s.fixed_loops=fixed_loops->isChecked();
    s.no_vector=no_vector->isChecked();
    s.octave_loops=octave_loops->isChecked();
    s.no_bit_prediction=no_bit_prediction->isChecked();
    s.keep_repeats=keep_repeats->isChecked();
    s.narrow_channel_search=narrow_channel_search->isChecked();
    s.ca_half_reset=ca_half_reset->isChecked();
    s.ca_half_bits_on=ca_half_bits_on->isChecked();
    s.ca_half_bits=ca_half_bits->value();
    s.ca_half_tlm=ca_half_tlm->isChecked();
    s.threads=threads->value();
    s.extra=extra->text().trimmed();
    s.program=program->text().trimmed();
    s.port=port->value();
    return s;
}

void SettingsDialog::set_receiver_running(bool r)
{
    receiver_running=r;
    update_state_here();
}

void SettingsDialog::update_state_here()
{
    if(!state_here)return;
    const ReceiverSettings s=settings();
    const bool use=!s.no_state;
    const QString dir=s.input_state_dir();
    const bool there=QFileInfo(dir).isDir();
    state_here->setText(use?(dir+(there?QString():QString(" (none yet)"))):QString("none: it isn't loaded or saved"));
    const QString why=receiver_running?QString("stop the receiver first: it's using it"):QString();
    for(QPushButton *b:{forget_device,delete_state})
    {
        b->setEnabled(use&&there&&!receiver_running);
        if(!why.isEmpty())b->setToolTip(why);
    }
}

void SettingsDialog::clear_state(bool device_only)
{
    const ReceiverSettings s=settings();
    const QString dir=s.input_state_dir();
    if(receiver_running||!QFileInfo(dir).isDir())return;
    if(device_only)
    {
        if(QMessageBox::question(this,"Forget this receiver",
                                 "Forget what it's learnt about this receiver in\n"+dir+"\n\n"
                                 "(its oscillator's offset, its LO's against its sample clock, and its Galileo, BeiDou, QZSS and L1C delays)? "
                                 "The satellites' data and the last fix stay. It learns them again in its first minutes.")!=QMessageBox::Yes)return;
        //(last_fix.txt without those lines: written beside it and renamed over it)
        const QString f=dir+"/last_fix.txt";
        QFile in(f);
        if(!in.open(QIODevice::ReadOnly|QIODevice::Text))return;
        QStringList keep;
        const QStringList keys=ReceiverSettings::device_keys();
        while(!in.atEnd())
        {
            const QString l=QString::fromUtf8(in.readLine());
            if(!keys.contains(l.section(' ',0,0).trimmed()))keep<<l;
        }
        in.close();
        QFile out(f+".new");
        if(!out.open(QIODevice::WriteOnly|QIODevice::Text|QIODevice::Truncate))
        {
            QMessageBox::warning(this,"Forget this receiver","Couldn't write "+f+".new");
            return;
        }
        for(const QString &l:keep)out.write(l.toUtf8());
        out.close();
        QFile::remove(f);
        QFile::rename(f+".new",f);
    }
    else
    {
        if(QMessageBox::question(this,"Delete everything",
                                 "Delete this input's state in\n"+dir+"\n\n"
                                 "everything it's learnt and the satellites' data? Its next start is a cold one.")!=QMessageBox::Yes)return;
        //(the folder itself stays, empty: with no folder an SDRplay's next
        //start copies in the state from before each input had its own
        //(ReceiverSettings::prepare_state), and its 32 GPS and 28 Galileo
        //almanacs were back)
        for(const QString &f:ReceiverSettings::state_files())QFile::remove(dir+"/"+f);
        for(const QString &f:ReceiverSettings::state_files())QFile::remove(dir+"/"+f+".new");
    }
    update_state_here();
}

void SettingsDialog::update_command()
{
    if(!command)return;
    update_state_here();
    const ReceiverSettings s=settings();
    const QString prog=s.find_program();
    //(an option and its value together, lines of about 90 characters with
    //a \ to go on, so it can be pasted into a shell as it is)
    const QStringList a=s.args();
    QString text,line=ReceiverSettings::quote_arg(prog.isEmpty()?"gnss_receiver":prog);
    for(int i=0;i<a.size();)
    {
        QString unit=ReceiverSettings::quote_arg(a[i++]);
        while((i<a.size())&&!a[i].startsWith("--"))unit+=" "+ReceiverSettings::quote_arg(a[i++]);
        if(line.size()+1+unit.size()>90)
        {
            text+=line+" \\\n";
            line="    "+unit;
        }
        else line+=" "+unit;
    }
    command->setPlainText(text+line);
    problem->setText(s.problem());
    //(RTK kinematic, as it will be with Positions' walk or car: say what
    //that means for a still antenna)
    const bool kin=(s.rtk_mode=="kinematic")||((s.rtk_mode=="auto")&&(s.dynamics!="static"));
    rtk_hint->setText(!s.rtk?QString():
                      s.rtk_float_only?QString("<b>Floating only:</b> the ambiguities are never fixed: every position is RTK's float (tenths of a metre or better), "
                                               "the same float the receiver would compute with the fix turned down. Nothing waits for a first fix."):
                      kin?QString("<b>Kinematic</b>%1: <b>stand still to start</b>: still, it fixes as a still antenna does (a minute to a few), and once fixed "
                                  "and held it can move and stay fixed while the satellites stay in view. Moving from the start, the first fix takes much longer. "
                                  "The RTK and Navigate tabs say which. An antenna that never moves (on a roof) can be <b>Static</b> as well.")
                              .arg((s.rtk_mode=="auto")?QString(" (Positions' dynamics is %1)").arg(s.dynamics):QString()):
                      QString("<b>Static:</b> the antenna mustn't move while it runs."));
    //(LINZ's login, and the note that fits the input)
    update_corrections_notes();
    update_base_datum_note(s);
}

void SettingsDialog::update_base_datum_note(const ReceiverSettings &s)
{
    if(!base_datum_note)return;
    QString pos,d,t;
    const bool given=s.base_given(pos,d);
    //(short: a line or two. What rovers do with it in the tooltip)
    const QString told=": rovers are told it (--base-datum-out %1).";
    if(s.base_from=="point")
    {
        if(s.base_point.isEmpty())t=places.isEmpty()?QString("No survey points yet: mark one where the antenna is (Mark point), or type its position."):
                                                     QString("Choose the survey point the antenna is at.");
        else if(!given)t=QString("<span style='color:#c62828'>%1</span>").arg(s.problem().toHtmlEscaped());
        else if(d.isEmpty())t="This point's datum isn't known (RTK against a base whose datum wasn't): rovers aren't told one. Set its datum "
                              "(the Points tab), or type the position with its datum.";
        else t=QString("The base's datum: <b>%1</b>, the point's own").arg(d)+told.arg(d);
    }
    else if(given)
    {
        if(d.isEmpty())t="As measured: the typed position's datum isn't known, so rovers aren't told one. Choose the datum it's in beside it.";
        else t=QString("The base's datum: <b>%1</b>, as chosen").arg(d)+told.arg(d);
    }
    else t="Surveyed from the receiver's own fixes: rovers are told <b>WGS84</b> (the receiver's own fixes), now: ITRF2020 at the time.";
    base_datum_note->setText(t);
}

//(the Map tab's: the datum it draws in, the fixes its track keeps, and the
//most points it draws. In the GUI's [map] group (MapSettings), not
//ReceiverSettings; OK writes them, and the tab takes them at once)
QWidget *SettingsDialog::page_map()
{
    QWidget *w=new QWidget();
    QVBoxLayout *l=new QVBoxLayout(w);
    const MapSettings m=MapSettings::load();
    //the default datum (mapdatum.h): the map draws in it, the Points tab and
    //the tooltips show coordinates in it, comparisons are made in it; each
    //position converted from its own datum and date. NZGD2000 (which New
    //Zealand's photos and map data are in) by default
    QGroupBox *dg=new QGroupBox("The default datum");
    QVBoxLayout *dl=new QVBoxLayout(dg);
    QFormLayout *df=new QFormLayout();
    const MapDatum *md=MapDatum::shared();
    map_datum=new QComboBox();
    map_datum->setObjectName("map_datum");
    //(Automatic first, the default since 9 Dec: the local datum where the
    //receiver is, named with what it chooses here, and why below. Then what
    //the datum framework offers (src/gnss/datums.h), region-tested where the
    //receiver is (else where the map is): New Zealand's alone greyed
    //elsewhere, with the reason; the plates after a line)
    double here_lat=0,here_lon=0;
    bool here_rx=false;
    const bool have_here=md->here(here_lat,here_lon,&here_rx);
    QString auto_why;
    const MapDatum::Display auto_d=MapDatum::automatic_at(have_here?here_lat:qQNaN(),have_here?here_lon:qQNaN(),&auto_why);
    if(have_here)auto_why=(here_rx?"the receiver is ":"the map's view (no fix yet) is ")+auto_why;
    map_datum->addItem(QString("Automatic: the local datum where the receiver is (here %1)").arg(md->choice_name(auto_d)),"auto");
    map_datum->setItemData(0,"NZGD2000 in New Zealand; elsewhere, until other countries' datums are built in, ITRF2020 fixed to "
                           "the plate on whose stable interior the receiver is, else WGS84 now. Only datums that need no account, "
                           "approval or sign-up",Qt::ToolTipRole);
    map_datum->insertSeparator(map_datum->count());
    QStringList greyed;
    bool plates=false;
    for(const MapDatum::Display d:MapDatum::displays())
    {
        if((MapDatum::group_of(d)=="plates")&&!plates)
        {
            map_datum->insertSeparator(map_datum->count());
            plates=true;
        }
        map_datum->addItem(md->choice_name(d),MapDatum::display_key(d));
        QString why;
        if(have_here&&!MapDatum::available(d,here_lat,here_lon,&why))
        {
            const int i=map_datum->count()-1;
            if(QStandardItemModel *sm=qobject_cast<QStandardItemModel*>(map_datum->model()))sm->item(i)->setEnabled(false);
            map_datum->setItemData(i,why,Qt::ToolTipRole);
            greyed<<md->choice_name(d);
        }
        else if(MapDatum::group_of(d)=="plates")
            map_datum->setItemData(map_datum->count()-1,"Rigid plate motion (ITRF2020-PMM, Altamimi et al. 2023): fixed to the "
                                   "ground only on the plate's stable interior; where the ground deforms, as across New Zealand, "
                                   "positions drift by tens of mm a year",Qt::ToolTipRole);
    }
    set_combo(map_datum,m.datum);
    map_datum->setToolTip("The datum positions are shown in. Automatic: NZGD2000 in New Zealand, elsewhere one fixed to the "
        "local plate, or WGS84 where there's none.\nNZGD2000 and its grid NZTM2000 stay put on the "
        "ground, as LINZ's photos and marks do; WGS84 and ITRF2020 move with the plate, about 50 mm a "
        "year here.");
    df->addRow("Show positions in:",map_datum);
    dl->addLayout(df);
    //(what Automatic chooses here, and why: chosen, or as it would)
    QLabel *auto_note=note(QString());
    auto_note->setObjectName("map_auto_note");
    dl->addWidget(auto_note);
    auto say_auto=[this,auto_note,auto_d,auto_why,md]
    {
        const bool on=(map_datum->currentData().toString()=="auto");
        auto_note->setText(QString("%1 <b>%2</b> here: %3.").arg(on?QString("Automatic chooses"):QString("Automatic would choose"),
                                                                    md->choice_name(auto_d).toHtmlEscaped(),auto_why.toHtmlEscaped()));
    };
    say_auto();
    connect(map_datum,QOverload<int>::of(&QComboBox::currentIndexChanged),auto_note,say_auto);
    if(!greyed.isEmpty())
        dl->addWidget(note(QString("Greyed: %1, New Zealand's alone: the receiver (or, before a fix, the map) is outside New Zealand.")
                           .arg(greyed.join(", "))));
    dl->addWidget(note("The map draws in it; the status bar, the Points, Navigate and RTK tabs, tooltips and Copy coordinates show coordinates in it; distances, the "
                       "reference and the tape measure are compared in it (ITRF2020 at its own epoch: as at today). Each position is "
                       "converted from its own datum at its own date by LINZ's deformation model: the receiver's fixes from WGS84 at "
                       "their time, RTK's from its base's (LINZ's NZGD2000, as it is), PPP results and survey points from theirs. A point "
                       "can be shown in another (a right click on it), and each keeps the datum and date it was measured in."));
    const QString v=md->model_version();
    dl->addWidget(note(md->have_model()?QString("LINZ's deformation model%1, from the products' cache (Settings, PPP; its versions: Datums).")
                                          .arg(v.isEmpty()?QString():" "+v)
                                       :md->model_note()+"."));
    l->addWidget(dg);
    //the times shown (timeshown.h): UTC, always first and labelled (the
    //user's rule of 9 Dec: "UTC is the standard"); local time only in
    //brackets after it, when this is ticked (off by default)
    {
        QGroupBox *tg=new QGroupBox("Times");
        QVBoxLayout *tl=new QVBoxLayout(tg);
        map_local_too=new QCheckBox(TimeShown::local_choice_text());
        map_local_too->setObjectName("map_local_too");
        map_local_too->setToolTip("Times are UTC. Ticked, the local time follows in brackets: \"08:30:05 UTC (21:30:05 NZDT)\". The "
        "PPP tab names GPS days as UTC's, within 18 s.");
        map_local_too->setChecked(m.local_too);
        tl->addWidget(map_local_too);
        tl->addWidget(note("UTC is the standard: the status bar, the log's own lines, the RTK and PPP tabs, the plots' time axes, "
                           "the points, the map's popups and the rest show UTC, each time with \"UTC\" after it. What's stored "
                           "and written keeps its own time: RINEX files (GPS time), NMEA, points.json and the exports (UTC)."));
        l->addWidget(tg);
    }
    QGroupBox *track=new QGroupBox("The track");
    QFormLayout *f=new QFormLayout(track);
    map_track_points=spin(MapSettings::track_min,MapSettings::track_max," fixes");
    map_track_points->setSingleStep(1000);
    map_track_points->setGroupSeparatorShown(true);
    map_track_points->setToolTip("The newest fixes the track keeps, one a second at most (86,400 a day). Older ones are dropped "
        "from the map, the statistics and Export track. A million take 130 to 180 MB.");
    f->addRow("Fixes kept:",map_track_points);
    f->addRow(note("A fix a second at most: 86,400 is a day. The oldest go first; Export track writes every fix kept."));
    map_drawn_points=spin(MapSettings::drawn_min,MapSettings::drawn_max," points");
    map_drawn_points->setSingleStep(1000);
    map_drawn_points->setGroupSeparatorShown(true);
    map_drawn_points->setToolTip("The most points of the track the map draws, the newest first. Lower is quicker on a slow "
        "computer; the rest are kept.");
    f->addRow("Points drawn at most:",map_drawn_points);
    f->addRow(note("The newest drawn first. Zoomed out, a long track takes few points (fixes within a pixel of each other aren't drawn); "
                   "zoomed far in, the older fixes may not be drawn, and the map says from when it is."));
    l->addWidget(track);
    l->addWidget(map_backgrounds(m));
    //LINZ's geodetic marks (marks.h): an overlay of their own, the whole
    //country's downloaded from the LINZ Data Service with the user's key
    QGroupBox *mg=new QGroupBox("LINZ's geodetic marks");
    QVBoxLayout *ml=new QVBoxLayout(mg);
    map_marks=new QCheckBox("Show them on the map");
    map_marks->setObjectName("map_marks");
    map_marks->setToolTip("LINZ's geodetic marks on the map, apart from your own points. Right click one to measure to it "
        "or copy it.");
    ml->addWidget(map_marks);
    QFormLayout *mf=new QFormLayout();
    map_lds_key=new QLineEdit();
    map_lds_key->setObjectName("map_lds_key");
    map_lds_key->setEchoMode(QLineEdit::Password);
    map_lds_key->setPlaceholderText("your LINZ Data Service API key");
    map_lds_key->setToolTip("The free key of your LINZ Data Service account, needed to download the marks. It's sent only to LINZ, and never "
                            "logged or shown.");
    QWidget *key_row=new QWidget();
    QHBoxLayout *kh=new QHBoxLayout(key_row);
    kh->setContentsMargins(0,0,0,0);
    kh->addWidget(map_lds_key,1);
    QToolButton *peek=new QToolButton();
    peek->setText("Show");
    peek->setCheckable(true);
    peek->setToolTip("show the key as typed");
    connect(peek,&QToolButton::toggled,map_lds_key,[this](bool on){map_lds_key->setEchoMode(on?QLineEdit::Normal:QLineEdit::Password);});
    kh->addWidget(peek);
    mf->addRow("LDS API key:",key_row);
    marks_cached=new QLabel();
    marks_cached->setWordWrap(true);
    marks_cached->setTextInteractionFlags(Qt::TextSelectableByMouse);
    mf->addRow("In the cache:",marks_cached);
    marks_sources=new QLabel();
    marks_sources->setWordWrap(true);
    marks_sources->setTextInteractionFlags(Qt::TextSelectableByMouse);
    mf->addRow("From:",marks_sources);
    ml->addLayout(mf);
    QHBoxLayout *gb=new QHBoxLayout();
    marks_get=new QPushButton(look::icon("view-refresh"),"Download the whole country's");
    marks_get->setToolTip("about 45 MB: every mark, and the heights of those with one. The cached copy is replaced only once the new one has "
                          "come whole and reads; LINZ updates the layers daily, so download again now and then");
    gb->addWidget(marks_get);
    gb->addStretch();
    ml->addLayout(gb);
    marks_status=new QLabel();
    marks_status->setWordWrap(true);
    marks_status->setTextInteractionFlags(Qt::TextSelectableByMouse);
    ml->addWidget(marks_status);
    ml->addWidget(note("Only the whole country is ever asked for, never an area, so nothing sent says where you are; the key tells "
                       "LINZ whose account it is. Find a LINZ mark by code (the Map tab) sends the code alone. The marks are kept in "
                       "the products' cache (Settings, PPP), their sources on the PPP page (kinds MARKS and MARK). Each is LINZ's "
                       "published NZGD2000 position, coordinate order, condition and NZVD2016 height; those LINZ says are destroyed, "
                       "damaged or not found are greyed."));
    ml->addWidget(note(marks::credit()+"."));
    l->addWidget(mg);
    connect(marks_get,&QPushButton::clicked,this,[this]
    {
        GeodeticMarks *g=GeodeticMarks::shared();
        if(g->busy())
        {
            g->cancel();
            marks_status->setText("Stopped.");
            marks_get->setText("Download the whole country's");
            return;
        }
        marks_get->setText("Stop");
        marks_status->setText("Starting...");
        g->download(map_lds_key->text());
    });
    connect(GeodeticMarks::shared(),&GeodeticMarks::progress,this,[this](const QString &t){marks_status->setText(t);});
    connect(GeodeticMarks::shared(),&GeodeticMarks::done,this,[this](bool,const QString &t)
    {
        marks_status->setText(t);
        marks_get->setText("Download the whole country's");
        marks_show_info();
    });
    if(GeodeticMarks::shared()->busy())marks_get->setText("Stop");
    l->addStretch();
    map_track_points->setValue(m.track_points);
    map_drawn_points->setValue(m.drawn_points);
    map_marks->setChecked(m.marks);
    map_lds_key->setText(m.lds_key);
    marks_show_info();
    return w;
}

//(the map's backgrounds: LINZ Basemaps' key (kept as the LDS key is), what
//Settings makes of it as it's typed, how to get one, and each background's
//source, as the PPP page's sources have them)
QGroupBox *SettingsDialog::map_backgrounds(const MapSettings &m)
{
    QGroupBox *bg=new QGroupBox("Map backgrounds: LINZ aerial and LINZ Topo");
    QVBoxLayout *bl=new QVBoxLayout(bg);
    QFormLayout *bf=new QFormLayout();
    map_basemaps_key=new QLineEdit();
    map_basemaps_key->setObjectName("map_basemaps_key");
    map_basemaps_key->setEchoMode(QLineEdit::Password);
    map_basemaps_key->setPlaceholderText("your LINZ Basemaps API key: c and 26 letters and digits");
    map_basemaps_key->setToolTip("The key LINZ Basemaps asks for with its aerial and Topo maps (not the LINZ Data Service key). It's sent only to "
                                 "LINZ Basemaps, and never logged or shown.");
    QWidget *key_row=new QWidget();
    QHBoxLayout *kh=new QHBoxLayout(key_row);
    kh->setContentsMargins(0,0,0,0);
    kh->addWidget(map_basemaps_key,1);
    QToolButton *peek=new QToolButton();
    peek->setText("Show");
    peek->setCheckable(true);
    peek->setToolTip("show the key as typed");
    connect(peek,&QToolButton::toggled,map_basemaps_key,[this](bool on){map_basemaps_key->setEchoMode(on?QLineEdit::Normal:QLineEdit::Password);});
    kh->addWidget(peek);
    bf->addRow("Basemaps API key:",key_row);
    bl->addLayout(bf);
    //(the key's status and the sources: the page's full width, wrapped (in
    //the form's field column a wrapped label was cut short))
    basemaps_status=new QLabel();
    basemaps_status->setObjectName("basemaps_status");
    basemaps_status->setWordWrap(true);
    bl->addWidget(basemaps_status);
    tiles_sources=new QLabel();
    tiles_sources->setObjectName("tiles_sources");
    tiles_sources->setWordWrap(true);
    tiles_sources->setTextInteractionFlags(Qt::TextSelectableByMouse);
    bl->addWidget(tiles_sources);
    //(how to get one: from the site LINZ's tiles come from)
    const QString cache=pppjob::absolute_dir(ppp_cache->text());
    const QString host=QUrl(tiles::templates(cache,"linz-aerial").value(0)).host();
    bl->addWidget(note(tiles::how_to_get_key(host)+". Paste it here. LINZ can also issue a developer key that doesn't "
                       "expire, on request by email."));
    bl->addWidget(note("The Map tab's list has the backgrounds: Streets (OpenStreetMap), Satellite (Esri's imagery), LINZ aerial "
                       "(LINZ's latest aerial photos) and LINZ Topo (the NZ Topo50 and Topo250 maps). LINZ's are NZGD2000, as the map "
                       "draws by default, so they line up with the fixes and points. Each tile is kept on disk for a week, as LINZ's "
                       "server says, and the map asks for two at a time: well inside the 1,000 a minute LINZ allows a key. LINZ's "
                       "layers are CC BY 4.0: the map shows LINZ's credit, and a click on it opens LINZ's attribution page. The "
                       "sources are on the PPP page (kind TILES)."));
    connect(map_basemaps_key,&QLineEdit::textChanged,this,[this]{basemaps_status->setText("This key: "+tiles::key_status(map_basemaps_key->text())+".");});
    map_basemaps_key->setText(m.basemaps_key);
    basemaps_status->setText("This key: "+tiles::key_status(m.basemaps_key)+".");
    tiles_show_info();
    return bg;
}

void SettingsDialog::tiles_show_info()
{
    //(the sources, as the PPP page has them now)
    const QString cache=pppjob::absolute_dir(ppp_cache->text());
    QStringList s;
    for(const tiles::Layer &l:tiles::layers())
    {
        const QStringList t=tiles::templates(cache,l.id);
        s<<QString("%1: %2").arg(l.name,t.isEmpty()?QString("none: add a TILES %1 rule on the PPP page").arg(l.id):t.join(", then "));
    }
    tiles_sources->setText("From (the PPP page's TILES sources):\n"+s.join("\n"));
}

void SettingsDialog::marks_show_info()
{
    GeodeticMarks *g=GeodeticMarks::shared();
    g->ensure_loaded();
    marks_cached->setText(g->info_text()+".");
    //(the sources, as the PPP page has them now; the key as {key})
    const QString cache=pppjob::absolute_dir(ppp_cache->text());
    QStringList s;
    for(const QString &set:{QString("geodetic"),QString("vertical")})
        for(const QString &t:marks::templates(cache,"MARKS",set))s<<t;
    marks_sources->setText(s.isEmpty()?QString("none: add MARKS rules on the PPP page"):s.join("\n"));
}

QWidget *SettingsDialog::page_survey()
{
    QWidget *w=new QWidget();
    QVBoxLayout *l=new QVBoxLayout(w);
    const SurveySettings s=SurveySettings::load();
    QGroupBox *ant=new QGroupBox("The antenna");
    QFormLayout *af=new QFormLayout(ant);
    survey_antenna=dspin(0,SurveySettings::antenna_max,3,0.1," m");
    survey_antenna->setObjectName("survey_antenna");
    survey_antenna->setToolTip("The height of the antenna's reference point (the bottom of its mount) above the mark: the pole's "
        "length. 0 for an antenna on a roof or a car.");
    af->addRow("Height above the mark:",survey_antenna);
    af->addRow(note("Mark point takes it off the antenna's position, so the point is the mark's (it keeps the height too: a right click on "
                    "it can set it again). Navigate takes it off the antenna's height for cut and fill. Phase-centre offsets aren't applied."));
    l->addWidget(ant);
    QGroupBox *so=new QGroupBox("Staking out");
    QFormLayout *sf=new QFormLayout(so);
    survey_tolerance=dspin(SurveySettings::tolerance_min,SurveySettings::tolerance_max,0,5," mm");
    survey_tolerance->setObjectName("survey_tolerance");
    survey_tolerance->setToolTip("With RTK fixed, Navigate counts a point reached within this; without, within twice the "
        "position's own accuracy.");
    sf->addRow("Tolerance (RTK fixed):",survey_tolerance);
    sf->addRow(note("Within it, and the fix held, Navigate says IN TOLERANCE; an LC29H's RTK doesn't say whether it's held, and Navigate says so."));
    l->addWidget(so);
    QGroupBox *bk=new QGroupBox("The survey points' file");
    QFormLayout *bf=new QFormLayout(bk);
    survey_backups=spin(0,SurveySettings::backups_max," versions");
    survey_backups->setObjectName("survey_backups");
    survey_backups->setToolTip("points.json as it was before each change is kept beside it, in points-backups: the newest this many "
                               "(the Points tab's Backups... puts one back). 0: none kept");
    bf->addRow("Earlier versions kept:",survey_backups);
    bf->addRow(note("Undo (Edit, Ctrl+Z) takes back deletes and edits while the GUI runs; the versions are kept between runs. More than one "
                    "JGNSS can have the points open: each change merges the others' first, so none is lost."));
    l->addWidget(bk);
    l->addStretch();
    survey_antenna->setValue(s.antenna_height);
    survey_tolerance->setValue(s.tolerance_mm);
    survey_backups->setValue(s.backups);
    return w;
}

void SettingsDialog::survey_set_defaults()
{
    const SurveySettings d;
    survey_antenna->setValue(d.antenna_height);
    survey_tolerance->setValue(d.tolerance_mm);
    survey_backups->setValue(d.backups);
}

void SettingsDialog::survey_save() const
{
    SurveySettings s;
    s.antenna_height=survey_antenna->value();
    s.tolerance_mm=survey_tolerance->value();
    s.backups=survey_backups->value();
    s.save();
}

void SettingsDialog::map_set_defaults()
{
    set_combo(map_datum,"auto");
    map_track_points->setValue(MapSettings::track_default);
    map_drawn_points->setValue(MapSettings::drawn_default);
    //(the marks off; the key is the user's: kept)
    map_marks->setChecked(false);
    //(times in UTC alone)
    map_local_too->setChecked(false);
}

void SettingsDialog::map_save() const
{
    MapSettings m;
    m.datum=map_datum->currentData().toString();
    m.track_points=map_track_points->value();
    m.drawn_points=map_drawn_points->value();
    m.marks=map_marks->isChecked();
    m.lds_key=map_lds_key->text();
    m.basemaps_key=map_basemaps_key->text();
    m.local_too=map_local_too->isChecked();
    m.save();
    //(every time shown follows it now)
    TimeShown::set_local_too(m.local_too);
}
