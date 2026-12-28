//gnss_gui_daily_tests: daily use, round 2, offscreen, in folders of the test's own:
//
//  - keys: a key for each of the eleven tabs (Ctrl+1 ... Ctrl+9, Ctrl+0,
//    Ctrl+L), the View menu's actions showing their tab, the receiver's
//    Start, Stop and Restart and Export track; none taken twice, each in
//    its action's tooltip; the map's own + - and F while it has the focus.
//  - Clear track asks first, with how many fixes and over how long: Cancel
//    (the default) keeps it, Export first... exports and asks again, Clear
//    clears; no question with no track.
//  - the Settings window opens at the size it was closed at (the first time
//    90% of the screen's height), its command line folded until it's opened
//    (remembered), the twelve pages' names in view at its smallest.
//  - Mark point says the fix's state beside RTK fixed (held, not held,
//    re-checking, unchecked, carried) and what to wait for (float, code
//    only, the receiver's own fix while RTK has none); a mark's RTK fixed
//    positions' holds are counted and said.
//  - the Points table: a point that can't be put in the datum shown (no
//    model) says "as measured: WGS84 ... *", its numbers in orange, not
//    "default: NZGD2000" over WGS84's numbers.
//  - kept at exit (the user, 10 Dec): the Map tab's ticks and background,
//    Follow off by a drag with the view where it was left (a fix doesn't
//    move it; Follow on again follows), the Satellites tab's systems and
//    order, the Sky tab's divider and the Plots tab's Positions against,
//    each in a tab made again on the same settings; settings from before
//    without the keys keep the old defaults.

#include "mapdatum.h"
#include "maptab.h"
#include "plotstab.h"
#include "points.h"
#include "receiversettings.h"
#include "satellitetable.h"
#include "settingsdialog.h"
#include "shortcuts.h"
#include "skytab.h"
#include "snapshot.h"

#include <QAction>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QHeaderView>
#include <QLabel>
#include <QListWidget>
#include <QLocale>
#include <QMainWindow>
#include <QMenu>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScreen>
#include <QSettings>
#include <QSet>
#include <QSplitter>
#include <QTabBar>
#include <QTableView>
#include <QTableWidget>
#include <QTabWidget>
#include <QTemporaryDir>
#include <QTimer>
#include <QToolButton>

#include <cmath>
#include <cstdio>
#include <functional>

static int failures=0;
static QString tmp;

#define CHECK(c) do{\
    if(!(c)){std::fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#c);++failures;}\
}while(0)

static void check_text(const QString &got,const QString &want,const char *what)
{
    if(got==want)return;
    ++failures;
    std::fprintf(stderr,"FAIL %s:\n  got  %s\n  want %s\n",what,qPrintable(got),qPrintable(want));
}

//(the main window's tabs, in its order)
static const QStringList tab_names={"Sky","Satellites","Map","Navigate","RTK","PPP","Points","Routes","Plots","State","Log"};

//------------------------------------------------------------------ keys

static void test_keys()
{
    //a key for each of the eleven tabs, and none past them
    const QStringList want={"Ctrl+1","Ctrl+2","Ctrl+3","Ctrl+4","Ctrl+5","Ctrl+6","Ctrl+7","Ctrl+8","Ctrl+9","Ctrl+0","Ctrl+L"};
    for(int i=0;i<want.size();i++)check_text(shortcuts::tab_key(i).toString(QKeySequence::PortableText),want[i],"a tab's key");
    CHECK(shortcuts::tab_key(11).isEmpty());
    CHECK(shortcuts::tab_key(-1).isEmpty());
    //the receiver's and the track's
    check_text(shortcuts::key("start").toString(QKeySequence::PortableText),"F5","Start");
    check_text(shortcuts::key("stop").toString(QKeySequence::PortableText),"Shift+F5","Stop");
    check_text(shortcuts::key("restart").toString(QKeySequence::PortableText),"Ctrl+R","Restart");
    check_text(shortcuts::key("export-track").toString(QKeySequence::PortableText),"Ctrl+E","Export track");
    check_text(shortcuts::key("mark").toString(QKeySequence::PortableText),"Ctrl+M","Mark point");
    CHECK(shortcuts::key("no such").isEmpty());
    //none taken twice: the tabs', the window's and the map's
    QSet<QString> seen;
    QStringList all;
    for(int i=0;i<11;i++)all<<shortcuts::tab_key(i).toString(QKeySequence::PortableText);
    for(const shortcuts::Key &k:shortcuts::main_keys())if(!k.key.isEmpty())all<<k.key.toString(QKeySequence::PortableText);
    for(const QKeySequence &k:shortcuts::map_keys().zoom_in)all<<k.toString(QKeySequence::PortableText);
    for(const QKeySequence &k:shortcuts::map_keys().zoom_out)all<<k.toString(QKeySequence::PortableText);
    all<<shortcuts::map_keys().follow.toString(QKeySequence::PortableText);
    for(const QString &k:all)
    {
        if(seen.contains(k))std::fprintf(stderr,"FAIL: the key %s is taken twice\n",qPrintable(k));
        CHECK(!seen.contains(k));
        seen.insert(k);
    }
    //the tooltip says the key, once, as the desktop writes it
    QAction a("&Start receiver",nullptr);
    a.setShortcut(shortcuts::key("start"));
    shortcuts::tip_with_key(&a);
    check_text(a.toolTip(),"Start receiver (F5)","a tooltip made from the text");
    a.setToolTip("start gnss_receiver here with the settings");
    shortcuts::tip_with_key(&a);
    shortcuts::tip_with_key(&a);
    check_text(a.toolTip(),"start gnss_receiver here with the settings (F5)","the key said once");
    QAction none("Connect...",nullptr);
    none.setToolTip("which receiver");
    shortcuts::tip_with_key(&none);
    check_text(none.toolTip(),"which receiver","no key, nothing added");

    //the View menu: one action a tab, named as it, with its key, showing it
    QMainWindow w;
    QTabWidget *tabs=new QTabWidget(&w);
    for(const QString &n:tab_names)tabs->addTab(new QLabel(n),n);
    w.setCentralWidget(tabs);
    QMenu *view=new QMenu("&View",&w);
    const QList<QAction *> acts=shortcuts::tab_actions(tabs,view);
    CHECK(acts.size()==11);
    CHECK(view->actions().size()==11);
    for(int i=0;i<acts.size()&&i<11;i++)
    {
        check_text(acts[i]->text(),tab_names[i],"a View action's name");
        CHECK(acts[i]->shortcut()==shortcuts::tab_key(i));
        CHECK(acts[i]->toolTip().endsWith("("+shortcuts::tab_key(i).toString(QKeySequence::NativeText)+")"));
    }
    w.resize(800,600);
    w.show();
    QApplication::processEvents();
    for(const int i:{4,10,0,2,9})
    {
        acts[i]->trigger();
        CHECK(tabs->currentIndex()==i);
    }
    //(by the page, not its place: a tab put first keeps its key's page)
    QWidget *rtk=tabs->widget(4);
    tabs->tabBar()->moveTab(4,0);
    acts[4]->trigger();
    CHECK(tabs->currentWidget()==rtk);

    //the map's own, while it has the focus: + (and =) and - zoom, F follows
    MapTab map;
    QAction *zin=map.findChild<QAction *>("map zoom in");
    QAction *zout=map.findChild<QAction *>("map zoom out");
    QAction *fol=map.findChild<QAction *>("map follow");
    CHECK(zin&&zout&&fol);
    QCheckBox *follow=nullptr;
    for(QCheckBox *c:map.findChildren<QCheckBox *>())if(c->text()=="Follow the fix")follow=c;
    CHECK(follow);
    if(zin&&zout&&fol&&follow)
    {
        CHECK(zin->shortcuts().contains(QKeySequence(Qt::Key_Plus))&&zin->shortcuts().contains(QKeySequence(Qt::Key_Equal)));
        CHECK(zout->shortcut()==QKeySequence(Qt::Key_Minus));
        CHECK(fol->shortcut()==QKeySequence(Qt::Key_F));
        //(only while the map or what's beside it has the focus: a box typed
        //in elsewhere keeps its + - and F)
        CHECK(zin->shortcutContext()==Qt::WidgetWithChildrenShortcut);
        CHECK(fol->shortcutContext()==Qt::WidgetWithChildrenShortcut);
        CHECK(map.actions().contains(zin));
        const int z=map.map_view()->zoom_level();
        zin->trigger();
        CHECK(map.map_view()->zoom_level()==z+1);
        zout->trigger();
        zout->trigger();
        CHECK(map.map_view()->zoom_level()==z-1);
        const bool f=follow->isChecked();
        fol->trigger();
        CHECK(follow->isChecked()==!f);
        fol->trigger();
        CHECK(follow->isChecked()==f);
        //(the View menu's Map gives the map the focus: its proxy is the map itself)
        CHECK(map.focusProxy()==map.map_view());
    }
    std::printf("keys: the eleven tabs, the receiver's, the track's and the map's, none twice, each in its tooltip: ok\n");
}

//------------------------------------------------------------ Clear track

//(the receiver's own fix at second T, a metre a fix further east)
static Snapshot fix_at(double t)
{
    Snapshot s;
    s.t=t;
    s.utc=QString("2026-12-08T01:%1:%2.0Z").arg((int)(t/60)%60,2,10,QChar('0')).arg((int)t%60,2,10,QChar('0'));
    s.fix.ok=true;
    s.fix.lat=-41.2888;
    s.fix.lon=174.7770+t*1e-5;
    s.fix.height=30;
    s.fix.height_msl=17;
    s.fix.sigma[0]=s.fix.sigma[1]=0.5;
    s.fix.sigma[2]=1;
    return s;
}

//(F run, the modal boxes it opens answered in turn: a button's object name
//or "cancel"; their questions returned. One still open after the answers
//is cancelled, and counted)
static QStringList answering(const QStringList &answers,const std::function<void()> &f,int *left_open=nullptr)
{
    QStringList seen,left=answers;
    int extra=0;
    QTimer t;
    QObject::connect(&t,&QTimer::timeout,[&]
    {
        QMessageBox *b=qobject_cast<QMessageBox *>(QApplication::activeModalWidget());
        if(!b||!b->isVisible())return;
        seen<<b->text();
        QString want="cancel";
        if(left.isEmpty())extra++;
        else want=left.takeFirst();
        QAbstractButton *p=(want=="cancel")?b->button(QMessageBox::Cancel):b->findChild<QPushButton *>(want);
        if(p)p->click();
        else b->reject();
    });
    t.start(20);
    f();
    t.stop();
    if(left_open)*left_open=extra;
    return seen;
}

static void test_clear_track()
{
    MapDatum *md=MapDatum::shared();
    QString err;
    md->use_model(QString(),err);
    md->set_display(MapDatum::ShowNzgd2000);
    MapTab map;
    int exports=0;
    QObject::connect(&map,&MapTab::export_requested,[&]{exports++;});
    //no track: nothing asked, nothing done
    int extra=0;
    CHECK(answering({},[&]{map.ask_clear_track();},&extra).isEmpty());
    CHECK(exports==0);
    //two hours of fixes, one each 10 s: 721
    for(int i=0;i<=720;i++)map.update_position(fix_at(100+i*10.0));
    CHECK(map.points()==721);
    check_text(map.clear_question(),"Clear the track ("+QLocale().toString(721)+" fixes over 2.0 h) and its median?","the question");
    //the box: Export first..., Clear, Cancel the default (Enter keeps the track)
    {
        QMessageBox *b=map.clear_box(nullptr);
        CHECK(b->findChild<QPushButton *>("export first")&&(b->findChild<QPushButton *>("export first")->text()=="Export first..."));
        CHECK(b->findChild<QPushButton *>("clear")&&(b->findChild<QPushButton *>("clear")->text()=="Clear"));
        CHECK(b->defaultButton()==b->button(QMessageBox::Cancel));
        CHECK(b->informativeText().contains("can't be undone"));
        delete b;
    }
    //Cancel keeps it
    QStringList seen=answering({"cancel"},[&]{map.ask_clear_track();},&extra);
    CHECK(seen.size()==1);
    CHECK(extra==0);
    CHECK(map.points()==721);
    if(!seen.isEmpty())check_text(seen[0],map.clear_question(),"the box's question");
    //Export first... exports, then asks again: Cancel keeps it
    seen=answering({"export first","cancel"},[&]{map.ask_clear_track();},&extra);
    CHECK(seen.size()==2);
    CHECK(exports==1);
    CHECK(map.points()==721);
    //Export first..., then Clear
    seen=answering({"export first","clear"},[&]{map.ask_clear_track();},&extra);
    CHECK(seen.size()==2);
    CHECK(exports==2);
    CHECK(map.points()==0);
    CHECK(extra==0);
    //(shorter: a minute's; one fix alone)
    for(int i=0;i<=60;i++)map.update_position(fix_at(2000+i));
    check_text(map.clear_question(),"Clear the track (61 fixes over 1 min) and its median?","a minute's");
    seen=answering({"clear"},[&]{map.ask_clear_track();},&extra);
    CHECK(map.points()==0);
    map.update_position(fix_at(5000));
    check_text(map.clear_question(),"Clear the track (1 fix) and its median?","one fix");
    std::printf("Clear track: asked with how many fixes and how long; Cancel (the default) keeps it, Export first... exports and asks again, Clear clears: ok\n");
}

//--------------------------------------------------------- Settings window

static void test_settings_window()
{
    //the size it opens at the first time: 90% of the screen's height, up to
    //1040 wide, never under 880x640 (a screen smaller still: all of it)
    auto sz=[](int w,int h){return QString("%1x%2").arg(w).arg(h);};
    auto got=[](const QSize &s){return QString("%1x%2").arg(s.width()).arg(s.height());};
    check_text(got(SettingsDialog::opening_size(QRect(0,0,1920,1040),QSize())),sz(1040,936),"1920x1080's first size");
    check_text(got(SettingsDialog::opening_size(QRect(0,0,1366,728),QSize())),sz(880,655),"1366x768's first size");
    check_text(got(SettingsDialog::opening_size(QRect(0,0,2560,1400),QSize())),sz(1040,1260),"2560x1440's first size");
    check_text(got(SettingsDialog::opening_size(QRect(0,0,1024,560),QSize())),sz(880,560),"a short screen's");
    //then the size it was closed at, within the screen it opens on
    check_text(got(SettingsDialog::opening_size(QRect(0,0,1920,1040),QSize(1200,900))),sz(1200,900),"kept");
    check_text(got(SettingsDialog::opening_size(QRect(0,0,1366,728),QSize(1200,900))),sz(1200,728),"kept, on a smaller screen");
    check_text(got(SettingsDialog::opening_size(QRect(0,0,1920,1040),QSize(120,90))),sz(1040,936),"a size too small to use: the first time's");

    QSettings().remove("settings_window");
    ReceiverSettings s;
    QSize first;
    {
        SettingsDialog d(s,{});
        const QRect avail=d.screen()?d.screen()->availableGeometry():QRect();
        first=d.size();
        check_text(got(first),got(SettingsDialog::opening_size(avail,QSize())),"the first opening");
        //(the command line folded at first, its toggle there)
        QPlainTextEdit *cmd=d.findChild<QPlainTextEdit *>();
        QToolButton *t=d.findChild<QToolButton *>("command line");
        CHECK(cmd&&t);
        CHECK(!d.command_shown());
        if(cmd)CHECK(cmd->isHidden());
        if(t)CHECK(t->text()=="Command line");
        //(the page list's twelve names at 24 px icons, all in view at the
        //smallest size: no scrolling for Datums or Survey)
        QListWidget *list=d.findChild<QListWidget *>();
        CHECK(list&&(list->count()==12)&&(list->iconSize()==QSize(24,24)));
        d.resize(880,640);
        d.show();
        QApplication::processEvents();
        if(list)
        {
            const QRect last=list->visualItemRect(list->item(list->count()-1));
            CHECK(last.bottom()<=list->viewport()->height());
        }
        //(opened: what the command line says, still made while it's folded)
        if(t)t->click();
        CHECK(d.command_shown());
        if(cmd)CHECK(!cmd->isHidden()&&cmd->toPlainText().contains("--gui-port"));
        d.resize(860,600);
        d.reject();
    }
    {
        //(kept: the size it was closed at, within the screen; the command line as it was left)
        SettingsDialog d(s,{});
        const QRect avail=d.screen()?d.screen()->availableGeometry():QRect();
        check_text(got(d.size()),got(SettingsDialog::opening_size(avail,QSize(860,600))),"the second opening");
        CHECK(d.command_shown());
        QToolButton *t=d.findChild<QToolButton *>("command line");
        if(t)t->click();
        CHECK(!d.command_shown());
        d.accept();
    }
    {
        SettingsDialog d(s,{});
        CHECK(!d.command_shown());
    }
    QSettings().remove("settings_window");
    std::printf("Settings window: opens at the size it was closed at (the first time 90%% of the screen's height), the command line folded until opened, twelve pages in view: ok\n");
}

//------------------------------------------------------------ Mark point

//(RTK at second T in a state: "held", "not held", "re-checking",
//"unchecked" (held at the known place), "carried", "old" (a receiver that
//doesn't say), "lc29h" (held, no DDs said), "float"; "own": the
//receiver's own fix, RTK asked for with no position)
static Snapshot rtk_in(double t,const QString &state)
{
    Snapshot s;
    s.t=t;
    s.utc=QString("2026-12-08T02:00:%1.0Z").arg((int)t%60,2,10,QChar('0'));
    s.fix.ok=true;
    s.fix.lat=-41.2888;
    s.fix.lon=174.7770;
    s.fix.height=30;
    s.fix.height_msl=17;
    s.fix.sigma[0]=s.fix.sigma[1]=0.5;
    s.fix.sigma[2]=1;
    RtkInfo &r=s.rtk;
    r.have=true;
    if(state=="own")
    {
        r.mode="none";
        return s;
    }
    r.mode=(state=="float")?"float":"fixed";
    r.t=t;
    r.age=1;
    r.lat=-41.2888+t*1e-9;
    r.lon=174.7770;
    r.height=30;
    r.datum="NZGD2000";
    r.base_name="TEST";
    r.sigma_enu[0]=r.sigma_enu[1]=0.004;
    r.sigma_enu[2]=0.01;
    r.says_still=(state!="old");
    r.holding=(state=="held")||(state=="unchecked")||(state=="lc29h")||(state=="carried");
    r.says_held=(state!="old")&&(state!="lc29h");
    r.held_dd=r.holding?14:0;
    r.held_s=r.holding?42:qQNaN();
    r.rechecking=(state=="re-checking");
    r.known_unchecked=(state=="unchecked");
    r.solved=t;
    if(state=="carried")
    {
        r.carried=true;
        r.solved=t-4;
    }
    return s;
}

static void test_mark_state()
{
    //the word beside RTK fixed, and what to wait for
    struct Case {const char *state,*word;bool good;const char *advice;};
    const Case cases[]={
        {"held","HELD 14 DDs",true,""},
        {"lc29h","HELD",true,""},
        {"not held","NOT HELD",false,"Fixed, not held yet"},
        {"re-checking","RE-CHECKING",false,"Re-checking"},
        {"unchecked","HELD 14 DDs · UNCHECKED",false,"Held at the known place"},
        {"carried","HELD 14 DDs · CARRIED",false,"Carried on: no epoch solved for 4 s"},
        {"old","",false,"doesn't say whether its fix is held"},
        {"float","",false,"RTK float"},
        {"own","",false,"No RTK position"}};
    for(const Case &c:cases)
    {
        const Snapshot s=rtk_in(100,c.state);
        const Position p=s.position();
        CHECK(p.ok);
        check_text(markstate::word(p,s.rtk),QString::fromUtf8(c.word),c.state);
        CHECK(markstate::good(p,s.rtk)==c.good);
        const QString a=markstate::advice(p,s.rtk);
        if(!*c.advice)check_text(a,QString(),c.state);
        else if(!a.startsWith(c.advice)&&!a.contains(c.advice))check_text(a,c.advice,c.state);
    }
    //(no RTK asked for: the receiver's own fix, nothing to wait for)
    {
        Snapshot s=rtk_in(100,"own");
        s.rtk=RtkInfo();
        CHECK(markstate::advice(s.position(),s.rtk).isEmpty());
    }

    //marking: how its RTK fixed positions were held, as it goes and after
    SurveyPoints pts(nullptr,tmp+"/mark/points.json");
    pts.start_mark("M1","",4,0.0);
    pts.update_from(rtk_in(200,"held"));
    pts.update_from(rtk_in(201,"not held"));
    pts.update_from(rtk_in(202,"held"));
    CHECK(pts.marking());
    CHECK(pts.progress().contains("RTK fixed, held for 2 of 3 positions"));
    if(!pts.progress().contains("held for 2 of 3"))std::fprintf(stderr,"  progress: %s\n",qPrintable(pts.progress()));
    pts.update_from(rtk_in(203,"re-checking"));
    CHECK(!pts.marking());
    check_text(pts.last_mark_hold(),"held for 2 of 4 positions, re-checking for 1","the mark's holds");
    pts.start_mark("M2","",3,0.0);
    for(int k=0;k<3;k++)pts.update_from(rtk_in(210+k,"held"));
    check_text(pts.last_mark_hold(),"held throughout","held throughout");
    pts.start_mark("M3","",2,0.0);
    for(int k=0;k<2;k++)pts.update_from(rtk_in(220+k,"not held"));
    check_text(pts.last_mark_hold(),"not held (2 positions)","not held");
    //(the latest alone, 0 s: its state then)
    pts.update_from(rtk_in(230,"held"));
    pts.start_mark("M4","",0,0.0);
    check_text(pts.last_mark_hold(),"held throughout","the latest alone");
    //(a float point, or a receiver that doesn't say: nothing said)
    pts.start_mark("M5","",2,0.0);
    for(int k=0;k<2;k++)pts.update_from(rtk_in(240+k,"float"));
    check_text(pts.last_mark_hold(),QString(),"float");
    pts.start_mark("M6","",2,0.0);
    for(int k=0;k<2;k++)pts.update_from(rtk_in(250+k,"old"));
    check_text(pts.last_mark_hold(),QString(),"a receiver that doesn't say");

    //the window: the word in the Now line, the advice under it (hidden when none)
    pts.update_from(rtk_in(300,"not held"));
    {
        MarkDialog *d=new MarkDialog(&pts);
        QLabel *now=d->findChild<QLabel *>("mark now");
        QLabel *adv=d->findChild<QLabel *>("mark advice");
        CHECK(now&&adv);
        if(now&&adv)
        {
            CHECK(now->text().contains("RTK fixed")&&now->text().contains("NOT HELD"));
            CHECK(!adv->isHidden()&&adv->text().startsWith("Fixed, not held yet"));
        }
        delete d;
    }
    pts.update_from(rtk_in(301,"held"));
    {
        MarkDialog *d=new MarkDialog(&pts);
        QLabel *now=d->findChild<QLabel *>("mark now");
        QLabel *adv=d->findChild<QLabel *>("mark advice");
        if(now&&adv)
        {
            CHECK(now->text().contains("HELD 14 DDs")&&!now->text().contains("NOT HELD"));
            CHECK(adv->isHidden());
        }
        delete d;
    }
    std::printf("Mark point: the fix's state beside it (held, not held, re-checking, unchecked, carried), what to wait for, and the mark's holds said: ok\n");
}

//------------------------------------------------- Points: as measured

static SurveyPoint a_point(const QString &name,int mode,const QString &datum)
{
    SurveyPoint p;
    p.id=name;
    p.name=name;
    p.lat=-41.2888;
    p.lon=174.7770;
    p.h=30;
    p.h_msl=17;
    p.mode=mode;
    p.datum=datum;
    p.n=p.seen=10;
    p.seconds=9;
    p.sigma_h=(mode==4)?0.006:0.8;
    p.sigma_v=(mode==4)?0.012:1.5;
    p.utc="2026-12-07T01:00:00Z";
    return p;
}

static void test_points_as_measured()
{
    //(no deformation model: a standalone point's WGS84 can't be put in
    //NZGD2000; an RTK point's NZGD2000 is in it as it is)
    MapDatum *md=MapDatum::shared();
    QString err;
    md->use_model(QString(),err);
    md->set_display(MapDatum::ShowNzgd2000);
    SurveyPoints pts(nullptr,tmp+"/asmeasured/points.json");
    pts.add(a_point("RTK1",4,"NZGD2000"));
    pts.add(a_point("OWN1",1,"WGS84"));
    PointsTab tab(&pts);
    QTableWidget *t=tab.findChild<QTableWidget *>();
    CHECK(t&&(t->rowCount()==2));
    if(!t||(t->rowCount()!=2))return;
    //(the columns: Name, Mode, Shown in, Latitude, Longitude, ..., Height (ellipsoid) the 7th)
    const QColor orange(230,81,0);
    for(int r=0;r<2;r++)
    {
        const QString name=t->item(r,0)->text();
        QComboBox *c=qobject_cast<QComboBox *>(t->cellWidget(r,2));
        CHECK(c);
        if(!c)continue;
        if(name=="RTK1")
        {
            check_text(c->currentText(),"default: "+md->display_name(),"an RTK point in NZGD2000");
            CHECK(t->item(r,3)->foreground().color()!=orange);
            CHECK(!t->item(r,3)->toolTip().contains("As measured"));
        }
        else
        {
            CHECK(c->currentText().startsWith("as measured: WGS84"));
            CHECK(c->currentText().endsWith(" *"));
            if(!c->currentText().startsWith("as measured: WGS84"))std::fprintf(stderr,"  shown in: %s\n",qPrintable(c->currentText()));
            for(const int col:{3,4,6})CHECK(t->item(r,col)->foreground().color()==orange);
            CHECK(t->item(r,3)->toolTip().contains("As measured"));
            CHECK(t->item(r,3)->toolTip().contains("not in "+md->display_name()));
            //(its other choices as they are: the default's still there to choose)
            CHECK(c->findData(QString())>=0);
            //(and its numbers are the measured ones, which the box now says)
            CHECK(std::fabs(t->item(r,3)->text().toDouble()-(-41.2888))<1e-9);
        }
    }
    std::printf("Points: a point that can't be put in the datum shown says \"as measured: WGS84 ... *\" in orange, not \"default: NZGD2000\": ok\n");
}

//----------------------------------------------------------- kept at exit

//(a left drag on W from A to B, its own coordinates as it was when the drag
//began: as the mouse does it. The screen's places from there, not from where
//W is after each move: a splitter's handle moves with the mouse)
static void drag(QWidget *w,QPointF a,QPointF b)
{
    const QPointF ga=w->mapToGlobal(a);
    QMouseEvent press(QEvent::MouseButtonPress,a,ga,Qt::LeftButton,Qt::LeftButton,Qt::NoModifier);
    QApplication::sendEvent(w,&press);
    for(int k=1;k<=4;k++)
    {
        const QPointF p=a+(b-a)*(k/4.0);
        QMouseEvent move(QEvent::MouseMove,p,ga+(p-a),Qt::NoButton,Qt::LeftButton,Qt::NoModifier);
        QApplication::sendEvent(w,&move);
    }
    QMouseEvent release(QEvent::MouseButtonRelease,b,ga+(b-a),Qt::LeftButton,Qt::NoButton,Qt::NoModifier);
    QApplication::sendEvent(w,&release);
}

static bool same_place(QPointF a,QPointF b)
{
    return (std::abs(a.x()-b.x())<1e-9)&&(std::abs(a.y()-b.y())<1e-9);
}

//(the Map tab's side panel: its ticks and its background)
struct MapBoxes
{
    QCheckBox *follow,*track,*median,*route;
    QComboBox *source;
    explicit MapBoxes(const MapTab &m):
        follow(m.findChild<QCheckBox *>("map_follow")),track(m.findChild<QCheckBox *>("map_show_track")),
        median(m.findChild<QCheckBox *>("map_median")),route(m.findChild<QCheckBox *>("map_show_route")),
        source(m.findChild<QComboBox *>("map_source")) {}
    bool ok() const {return follow&&track&&median&&route&&source;}
    bool all_ticked() const {return follow->isChecked()&&track->isChecked()&&median->isChecked()&&route->isChecked();}
};

static void test_kept_at_exit()
{
    //(settings from before: none of the keys)
    {
        QSettings st;
        for(const char *k:{"map/follow","map/show_track","map/median","map/show_route","map/source","map/cx","map/cy","map/zoom",
                           "satellites","sky","plots/against"})st.remove(k);
    }

    //the Map tab: the old defaults without the keys; then the user's choices,
    //Follow turned off by dragging the map
    QPointF left_at;
    int left_zoom=0;
    {
        MapTab map;
        MapBoxes b(map);
        CHECK(b.ok());
        if(!b.ok())return;
        CHECK(b.all_ticked());
        CHECK(b.source->currentIndex()==0);
        map.map_view()->centre_on(-37.0,175.0,14);
        drag(map.map_view(),QPointF(60,40),QPointF(180,100));
        CHECK(!b.follow->isChecked());
        left_at=map.map_view()->centre();
        left_zoom=map.map_view()->zoom_level();
        CHECK(left_zoom==14);
        CHECK(!same_place(left_at,QPointF(-37.0,175.0)));
        b.track->click();
        b.median->click();
        b.route->click();
        b.source->setCurrentIndex(1);
    }
    //a new one on the same settings: all as it was left, the map where it was
    {
        MapTab map;
        MapBoxes b(map);
        CHECK(b.ok());
        if(!b.ok())return;
        CHECK(!b.follow->isChecked());
        CHECK(!b.track->isChecked()&&!b.median->isChecked()&&!b.route->isChecked());
        CHECK(b.source->currentIndex()==1);
        CHECK(map.map_view()->current_source()==MapView::Satellite);
        CHECK(map.map_view()->zoom_level()==left_zoom);
        CHECK(same_place(map.map_view()->centre(),left_at));
        //(a fix while not following: the map stays put)
        map.update_position(fix_at(100));
        CHECK(map.points()==1);
        CHECK(same_place(map.map_view()->centre(),left_at));
        CHECK(map.map_view()->zoom_level()==left_zoom);
        //Follow on again: the map on the fix, as before
        b.follow->click();
        CHECK(same_place(map.map_view()->centre(),QPointF(map.track_points().lat(0),map.track_points().lon(0))));
        //(the others put back)
        b.track->click();
        b.median->click();
        b.route->click();
        b.source->setCurrentIndex(0);
    }
    //Follow on at exit: the first fix centres the map, as before
    {
        MapTab map;
        MapBoxes b(map);
        CHECK(b.ok());
        if(!b.ok())return;
        CHECK(b.all_ticked());
        CHECK(b.source->currentIndex()==0);
        map.update_position(fix_at(200));
        CHECK(same_place(map.map_view()->centre(),QPointF(map.track_points().lat(0),map.track_points().lon(0))));
        CHECK(map.map_view()->zoom_level()==18);
    }
    std::printf("kept at exit: the Map tab's ticks, its background, Follow off by a drag with the map where it was left, Follow on following: ok\n");

    //the Satellites tab: every system, by C/N0 at first; the systems and the
    //order chosen (a click on Elevation's header, then again) kept
    {
        SatelliteTable t;
        QTableView *v=t.findChild<QTableView *>();
        CHECK(v);
        if(!v)return;
        CHECK(v->horizontalHeader()->sortIndicatorSection()==SatModel::Cn0);
        CHECK(v->horizontalHeader()->sortIndicatorOrder()==Qt::DescendingOrder);
        for(const char *c:{"G","E","C","J","S"})
        {
            QCheckBox *b=t.findChild<QCheckBox *>(QString("sats_show_")+c);
            CHECK(b&&b->isChecked());
        }
        for(const char *c:{"E","S"})if(QCheckBox *b=t.findChild<QCheckBox *>(QString("sats_show_")+c))b->click();
        v->horizontalHeader()->setSortIndicator(SatModel::El,Qt::DescendingOrder);
        v->horizontalHeader()->setSortIndicator(SatModel::El,Qt::AscendingOrder);
    }
    {
        SatelliteTable t;
        QTableView *v=t.findChild<QTableView *>();
        CHECK(v);
        if(!v)return;
        CHECK(v->horizontalHeader()->sortIndicatorSection()==SatModel::El);
        CHECK(v->horizontalHeader()->sortIndicatorOrder()==Qt::AscendingOrder);
        for(const char *c:{"G","E","C","J","S"})
        {
            QCheckBox *b=t.findChild<QCheckBox *>(QString("sats_show_")+c);
            CHECK(b&&(b->isChecked()==((QString(c)!="E")&&(QString(c)!="S"))));
        }
    }
    std::printf("kept at exit: the Satellites tab's systems and order: ok\n");

    //the Sky tab: its divider dragged, where it was left in a new one
    int sky_left=-1;
    {
        SkyTab sky;
        sky.resize(1000,600);
        sky.show();
        QApplication::processEvents();
        QSplitter *sp=sky.findChild<QSplitter *>("sky_split");
        CHECK(sp&&(sp->count()==2));
        if(!sp||(sp->count()!=2))return;
        const int was=sp->sizes().value(0);
        QWidget *h=sp->handle(1);
        const QPointF mid(h->width()/2.0,h->height()/2.0);
        drag(h,mid,mid+QPointF(-150,0));
        sky_left=sp->sizes().value(0);
        CHECK(std::abs(sky_left-(was-150))<=4);
        if(std::abs(sky_left-(was-150))>4)std::fprintf(stderr,"  the sky's divider dragged from %d to %d\n",was,sky_left);
    }
    {
        SkyTab sky;
        sky.resize(1000,600);
        sky.show();
        QApplication::processEvents();
        QSplitter *sp=sky.findChild<QSplitter *>("sky_split");
        CHECK(sp);
        if(!sp)return;
        CHECK(std::abs(sp->sizes().value(0)-sky_left)<=2);
        if(std::abs(sp->sizes().value(0)-sky_left)>2)std::fprintf(stderr,"  the sky's divider at %d, left at %d\n",sp->sizes().value(0),sky_left);
    }
    std::printf("kept at exit: the Sky tab's divider: ok\n");

    //the Plots tab: Positions against the reference, when there's one
    {
        PlotsTab p;
        QComboBox *a=p.findChild<QComboBox *>("plots_against");
        CHECK(a);
        if(!a)return;
        CHECK(a->currentIndex()==0);
        p.set_reference(true,-37.0,175.0,10,"AUCK",30);
        CHECK(a->currentIndex()==0);
        //(chosen as the box does it)
        a->setCurrentIndex(1);
        emit a->activated(1);
    }
    {
        PlotsTab p;
        QComboBox *a=p.findChild<QComboBox *>("plots_against");
        CHECK(a);
        if(!a)return;
        //(no reference yet: the median; the reference once there's one, and
        //again after one's gone for a while)
        CHECK(a->currentIndex()==0);
        p.set_reference(true,-37.0,175.0,10,"AUCK",30);
        CHECK(a->currentIndex()==1);
        p.set_reference(false,0,0,0,QString());
        CHECK(a->currentIndex()==0);
        p.set_reference(true,-37.0,175.0,10,"AUCK",30);
        CHECK(a->currentIndex()==1);
        //(the median chosen again: kept too)
        a->setCurrentIndex(0);
        emit a->activated(0);
    }
    {
        PlotsTab p;
        QComboBox *a=p.findChild<QComboBox *>("plots_against");
        CHECK(a);
        if(!a)return;
        p.set_reference(true,-37.0,175.0,10,"AUCK",30);
        CHECK(a->currentIndex()==0);
    }
    std::printf("kept at exit: the Plots tab's Positions against: ok\n");
}

int main(int argc,char *argv[])
{
    //(the GUI's folders and settings in a folder of the test's own, never the user's)
    QTemporaryDir dir;
    if(!dir.isValid())
    {
        std::fprintf(stderr,"no temporary folder\n");
        return 1;
    }
    tmp=dir.path();
    for(const char *v:{"HOME","XDG_CONFIG_HOME","XDG_DATA_HOME","XDG_CACHE_HOME"})qputenv(v,dir.path().toLocal8Bit());
    if(qEnvironmentVariableIsEmpty("QT_QPA_PLATFORM"))qputenv("QT_QPA_PLATFORM","offscreen");
    QApplication app(argc,argv);
    QCoreApplication::setOrganizationName("gnss_receiver_tests");
    QCoreApplication::setApplicationName("gnss_gui_daily_tests");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,dir.path());
    test_keys();
    test_clear_track();
    test_settings_window();
    test_mark_state();
    test_points_as_measured();
    test_kept_at_exit();
    if(failures)
    {
        std::fprintf(stderr,"gnss_gui_daily_tests: %d check(s) FAILED\n",failures);
        return 1;
    }
    std::printf("gnss_gui_daily_tests: all passed\n");
    return 0;
}
