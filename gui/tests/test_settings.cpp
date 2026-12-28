//gnss_gui_settings_tests: the Settings window (ctest, offscreen) with
//settings an older GUI saved, from before the daily RINEX files moved from
//the Output page to the PPP page: they load into the pages unchanged, the
//receiver's command line is the one that GUI made, through the window and
//after its OK, the keys they were saved under keep their values, and the
//folder PPP processes is the one it was. And the PPP page's station: it
//follows the receiver's daily folder while ticked and keeps a folder of
//its own; the Output page says where a name without a folder is written.

#include "pppjob.h"
#include "receiversettings.h"
#include "settingsdialog.h"
#include "serialprobe.h"
#include "starthelp.h"
#include "timeshown.h"
#include "timescan.h"
#include "unitscan.h"

#include "../../src/gnss/sources.h"

#include <QAbstractItemView>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDir>
#include <QElapsedTimer>
#include <QDoubleSpinBox>
#include <QFile>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QProcess>
#include <QPushButton>
#include <QRadioButton>
#include <QSettings>
#include <QSpinBox>
#include <QStandardItemModel>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <QThread>
#include <QTimer>

#include <cmath>
#include <cstdio>

static int failures=0;

#define CHECK(c) do{\
    if(!(c)){std::fprintf(stderr,"FAIL %s:%d: %s\n",__FILE__,__LINE__,#c);++failures;}\
}while(0)

static void check_list(const QStringList &got,const QStringList &want,const QString &what)
{
    if(got==want)return;
    ++failures;
    std::fprintf(stderr,"FAIL %s:\n  got  %s\n  want %s\n",qPrintable(what),
                 qPrintable(got.join('|')),qPrintable(want.join('|')));
}

typedef QList<QPair<QString,QVariant>> Keys;

//(the test's own settings file, cleared and filled)
static void store(const Keys &keys)
{
    QSettings st;
    st.clear();
    for(const auto &k:keys)st.setValue(k.first,k.second);
    st.sync();
}

static pppjob::Settings ppp_now()
{
    QSettings st;
    return pppjob::load_settings(st);
}

//(the window's OK, as the main window has it: its own pages (PPP, Map,
//Datums) saved by the window, then the receiver's settings)
static bool ok(SettingsDialog &d)
{
    QDialogButtonBox *bb=d.findChild<QDialogButtonBox *>();
    if(!bb)return false;
    bb->button(QDialogButtonBox::Ok)->click();
    if(d.result()!=QDialog::Accepted)return false;
    d.settings().save();
    return true;
}

struct Case
{
    QString name;
    Keys keys;              //(as the older GUI saved them)
    QStringList want;       //(the receiver's command line it made)
    bool station_same;      //(the PPP page's tick they come in with)
    QString station;        //(the folder PPP processes, before and after)
};

static void run_case(const Case &c,const QString &cache)
{
    Keys keys=c.keys;
    keys<<qMakePair(QString("ppp/cache_dir"),QVariant(cache));
    store(keys);
    ReceiverSettings before;
    before.load();
    check_list(before.args(),c.want,c.name+": the command line, loaded");
    const pppjob::Settings p0=ppp_now();
    CHECK((p0.station_same==c.station_same)&&(p0.station_dir==c.station));
    if((p0.station_same!=c.station_same)||(p0.station_dir!=c.station))
        std::fprintf(stderr,"  %s: station %d %s\n",qPrintable(c.name),p0.station_same,qPrintable(p0.station_dir));
    {
        SettingsDialog d(before,{});
        check_list(d.settings().args(),c.want,c.name+": through the window");
        CHECK(ok(d));
    }
    ReceiverSettings after;
    after.load();
    check_list(after.args(),c.want,c.name+": after OK, loaded again");
    //(the keys the older GUI saved keep their values)
    QSettings st;
    for(const auto &k:keys)
    {
        if(st.value(k.first).toString()==k.second.toString())continue;
        ++failures;
        std::fprintf(stderr,"FAIL %s: %s was \"%s\", now \"%s\"\n",qPrintable(c.name),qPrintable(k.first),
                     qPrintable(k.second.toString()),qPrintable(st.value(k.first).toString()));
    }
    const pppjob::Settings p1=ppp_now();
    CHECK((p1.station_same==c.station_same)&&(p1.station_dir==c.station));
}

static void test_old_settings(const QString &cache)
{
    const QString home=QDir::homePath();
    const QString state=home+"/.gnss_receiver";
    const QString daily=ReceiverSettings::obs_daily_default();
    const QString nat_daily=QDir::toNativeSeparators(daily);
    const QStringList tail={"--gui-port","7790","--quiet"};
    QVector<Case> cases;
    //(the user's 07n: an Observations file without a folder, the daily
    //files on in the default folder (left empty), and the PPP station the
    //PPP page's OK saved: that folder)
    cases.push_back({"07n",
                     {{"run/input","sdrplay"},{"run/bias_t",false},{"run/obs","sdrplay_obs.rnx"},{"run/obs_interval",1.0},
                      {"run/obs_daily_on",true},{"run/obs_daily",QString()},{"run/nav_out",QString()},
                      {"run/nmea",QString()},{"run/csv_dir",QString()},{"run/port",7790},
                      {"ppp/station_dir",daily}},
                     QStringList{"--sdrplay","--search","all","--dynamics","walk","--obs","sdrplay_obs.rnx",
                                 "--obs-daily",daily,"--state",state+"/sdrplay"}+tail,
                     true,daily});
    //(from before the switch had its own key (6 Dec): a folder was on. The
    //antenna power not saved: the GUI's default since 9 Dec, on)
    cases.push_back({"before obs_daily_on",
                     {{"run/obs_daily","/data/rinex"}},
                     QStringList{"--sdrplay","--bias-t","--search","all","--dynamics","walk","--obs-daily","/data/rinex",
                                 "--state",state+"/sdrplay"}+tail,
                     true,QDir::toNativeSeparators("/data/rinex")});
    //(the daily files off with a folder kept, and PPP's station a folder
    //of its own)
    cases.push_back({"daily off, PPP's own folder",
                     {{"run/obs_daily_on",false},{"run/obs_daily","/data/rinex"},{"ppp/station_dir","/archive/rinex"},{"run/bias_t",true}},
                     QStringList{"--sdrplay","--bias-t","--search","all","--dynamics","walk","--state",state+"/sdrplay"}+tail,
                     false,"/archive/rinex"});
    //(an LC29H, every file: names without folders (the home folder's),
    //NMEA to the receiver's output, the Observations file at 0.5 s; the
    //daily folder relative too)
    cases.push_back({"LC29H, every file",
                     {{"run/input","lc29h"},{"run/lc29h_port","/dev/ttyUSB0"},{"run/dynamics","static"},
                      {"run/obs","/data/run.rnx"},{"run/obs_interval",0.5},{"run/obs_daily_on",true},
                      {"run/obs_daily","rinex"},{"run/nav_out","nav.rnx"},{"run/nav_out_version",4},
                      {"run/nmea","-"},{"run/sbas_log","sbas.ems"},{"run/csv_dir","csv"}},
                     QStringList{"--lc29h","/dev/ttyUSB0","--search","all","--dynamics","static",
                                 "--obs","/data/run.rnx","--obs-daily","rinex","--obs-interval","0.5",
                                 "--nav-out","nav.rnx","--nav-out-version","4","--nmea","-","--sbas-log","sbas.ems",
                                 "--out","csv","--state",state+"/lc29h"}+tail,
                     true,QDir::toNativeSeparators(home+"/rinex")});
    //(nothing saved at all: the defaults, the antenna powered since 9 Dec)
    cases.push_back({"nothing saved",{},
                     QStringList{"--sdrplay","--bias-t","--search","all","--dynamics","walk","--state",state+"/sdrplay"}+tail,
                     true,nat_daily});
    for(const Case &c:cases)run_case(c,cache);
}

//(the daily files' interval, a newer key: on the command line only when
//it isn't the receiver's 30 s, kept through the window; one not in the
//list too)
static void test_interval(const QString &cache)
{
    const QString daily=ReceiverSettings::obs_daily_default();
    for(double iv:{15.0,20.0,30.0})
    {
        store({{"run/obs_daily_on",true},{"run/obs_daily_interval",iv},{"ppp/cache_dir",cache}});
        ReceiverSettings s;
        s.load();
        const QStringList a=s.args();
        const int i=a.indexOf("--obs-daily");
        CHECK((i>=0)&&(i+1<a.size())&&(a[i+1]==daily));
        CHECK(a.contains("--obs-daily-interval")==(iv!=30.0));
        if(iv!=30.0)CHECK((i+3<a.size())&&(a[i+2]=="--obs-daily-interval")&&(a[i+3]==QString::number(iv)));
        SettingsDialog d(s,{});
        check_list(d.settings().args(),a,QString("the daily interval %1 s through the window").arg(iv));
    }
    //(not with the daily files off)
    store({{"run/obs_daily_on",false},{"run/obs_daily_interval",15.0},{"ppp/cache_dir",cache}});
    ReceiverSettings s;
    s.load();
    CHECK(!s.args().contains("--obs-daily-interval"));
}

//(the distance guard's limits on the Corrections page: on the command line
//only when they aren't the receiver's 10 and 15 km, through the window and
//after OK; 1 to 30 km (no off), a saved one outside taken as the nearest;
//the warning while one is raised past its default; not without RTK)
static void test_max_km(const QString &cache)
{
    store({{"run/rtk",true},{"run/rtk_mount","AUCK00NZL0"},{"ppp/cache_dir",cache}});
    ReceiverSettings s;
    s.load();
    CHECK(!s.args().contains("--rtk-max-km"));
    {
        SettingsDialog d(s,{});
        QLabel *warn=d.findChild<QLabel *>("rtk_max_km_warn");
        QDoubleSpinBox *one=d.findChild<QDoubleSpinBox *>("rtk_max_km"),*two=d.findChild<QDoubleSpinBox *>("rtk_max_km2");
        CHECK(warn&&one&&two);
        if(!warn||!one||!two)return;
        CHECK((one->value()==10)&&(two->value()==15)&&(one->maximum()==30)&&(two->maximum()==30)&&(one->minimum()==1)&&(two->minimum()==1));
        CHECK(warn->isHidden());
        check_list(d.settings().args(),s.args(),"the limits as they are, through the window");
        one->setValue(12);
        CHECK(!warn->isHidden()&&warn->text().contains("one band past 10 km"));
        const QStringList a=d.settings().args();
        const int i=a.indexOf("--rtk-max-km");
        CHECK((i>=0)&&(i+1<a.size())&&(a[i+1]=="12,15"));
        one->setValue(8);
        CHECK(warn->isHidden());
        two->setValue(45);
        CHECK((two->value()==30)&&!warn->isHidden()&&warn->text().contains("two bands past 15 km"));
        CHECK(ok(d));
    }
    ReceiverSettings after;
    after.load();
    const QStringList a=after.args();
    const int i=a.indexOf("--rtk-max-km");
    CHECK((after.rtk_max_km==8)&&(after.rtk_max_km2==30)&&(i>=0)&&(i+1<a.size())&&(a[i+1]=="8,30"));
    //(saved outside 1 to 30: the nearest of them, never off)
    store({{"run/rtk",true},{"run/rtk_max_km",100.0},{"run/rtk_max_km2",0.0},{"ppp/cache_dir",cache}});
    ReceiverSettings big;
    big.load();
    const QStringList b=big.args();
    const int k=b.indexOf("--rtk-max-km");
    CHECK((k>=0)&&(k+1<b.size())&&(b[k+1]=="30,1"));
    big.rtk=false;
    CHECK(!big.args().contains("--rtk-max-km"));
}

static void test_defaults(const QString &cache);

//(the PPP page's station and the Output page's lines, by hand)
static void test_pages(const QString &cache)
{
    store({{"run/obs_daily_on",true},{"run/obs","sdrplay_obs.rnx"},{"run/nav_out","/abs/nav.rnx"},{"ppp/cache_dir",cache}});
    ReceiverSettings s;
    s.load();
    SettingsDialog d(s,{});
    QCheckBox *same=nullptr,*save_daily=nullptr;
    for(QCheckBox *c:d.findChildren<QCheckBox *>())
    {
        if(c->text().startsWith("Process the folder the receiver saves"))same=c;
        if(c->text().startsWith("Save one RINEX 3.05 file"))save_daily=c;
    }
    QLineEdit *station=nullptr,*daily=nullptr;
    for(QLineEdit *e:d.findChildren<QLineEdit *>())
    {
        if(e->placeholderText()=="the daily RINEX files' folder")station=e;
        if(e->placeholderText()==QDir::toNativeSeparators(ReceiverSettings::obs_daily_default()))daily=e;
    }
    CHECK(same&&save_daily&&station&&daily);
    if(!(same&&save_daily&&station&&daily))return;
    //(as saved: the daily files on, the station the receiver's folder, greyed)
    CHECK(save_daily->isChecked()&&daily->isEnabled());
    CHECK(same->isChecked());
    CHECK(station->text()==pppjob::receiver_daily_dir(QString()));
    CHECK(!station->isEnabled());
    //(the receiver's folder changed: followed)
    daily->setText("/new/daily");
    CHECK(station->text()==QDir::toNativeSeparators("/new/daily"));
    //(unticked: a folder of its own, kept while it's ticked again)
    same->setChecked(false);
    CHECK(station->isEnabled());
    station->setText("/own/rinex");
    same->setChecked(true);
    CHECK(station->text()==QDir::toNativeSeparators("/new/daily"));
    CHECK(!station->isEnabled());
    same->setChecked(false);
    CHECK(station->text()=="/own/rinex");
    //(the daily files off: their folder greyed; on again)
    save_daily->setChecked(false);
    CHECK(!daily->isEnabled());
    save_daily->setChecked(true);
    CHECK(daily->isEnabled());
    //(the Output page: where the Observations file without a folder is
    //written, and nothing more for one with its folder)
    int to_obs=0,to_nav=0;
    for(QLabel *l:d.findChildren<QLabel *>())
    {
        if(l->isHidden())continue;
        if(l->text()=="Written to "+pppjob::receiver_path("sdrplay_obs.rnx"))to_obs++;
        if(l->text().startsWith("Written to")&&l->text().contains("nav.rnx"))to_nav++;
    }
    CHECK(to_obs==1);
    CHECK(to_nav==0);
    //(OK: the receiver's new folder on its command line; PPP's own folder,
    //the tick off)
    CHECK(ok(d));
    const ReceiverSettings now=d.settings();
    CHECK(now.obs_daily=="/new/daily");
    const QStringList a=now.args();
    const int i=a.indexOf("--obs-daily");
    CHECK((i>=0)&&(i+1<a.size())&&(a[i+1]=="/new/daily"));
    pppjob::Settings p=ppp_now();
    CHECK(!p.station_same&&(p.station_dir=="/own/rinex"));
    test_defaults(cache);
}

//(the question Defaults asks, answered with B by main's guard when it shows
//(a timer of its own raced the guard's: under load the click's work outlasted
//both, and the guard took the box for an unexpected one); its text kept)
static QString asked;
static QMessageBox::StandardButton pending_answer=QMessageBox::NoButton;
static void answer_next(QMessageBox::StandardButton b)
{
    asked.clear();
    pending_answer=b;
}

//(the box shown now answered, if an answer is waiting: true if it was)
static bool answer_pending()
{
    QMessageBox *m=qobject_cast<QMessageBox *>(QApplication::activeModalWidget());
    if(!m||(pending_answer==QMessageBox::NoButton))return false;
    asked=m->text()+"\n"+m->informativeText()+"\n"+m->detailedText();
    QAbstractButton *x=m->button(pending_answer);
    pending_answer=QMessageBox::NoButton;
    if(x)x->click();
    return x!=nullptr;
}

//(Defaults: the page shown alone, asked first with what changes; Cancel
//changes nothing; the logins, the LC29H's port, the daily files, the
//folders and the PPP sources are never reset. Until 7 Dec it reset every
//page, unasked)
static void test_defaults(const QString &cache)
{
    QSettings().setValue("ppp/mask",15.0);
    ReceiverSettings s;
    s.load();
    s.input="lc29h";
    s.lc29h_port="/dev/ttyUSB7";
    s.rtk=true;
    s.rtk_user="someone";
    s.rtk_password="secret";
    s.rtk_mount="AUCK00NZL0";
    s.fixed_loops=true;
    s.threads=3;
    s.elevation_mask=15;
    s.rtk_max_km=20;
    SettingsDialog d(s,{});
    QPushButton *defaults=nullptr;
    if(QDialogButtonBox *bb=d.findChild<QDialogButtonBox *>())defaults=bb->button(QDialogButtonBox::RestoreDefaults);
    CHECK(defaults);
    if(!defaults)return;
    const QStringList args0=d.settings().args();
    //(the Tracking page, Cancel: nothing changes, and it said what would)
    d.show_page(6);
    answer_next(QMessageBox::Cancel);
    defaults->click();
    CHECK(asked.contains("Tracking")&&asked.contains("Fixed bandwidth PLLs")&&asked.contains("Threads: 3 to all the cores"));
    CHECK(!asked.contains("someone")&&!asked.contains("secret"));
    check_list(d.settings().args(),args0,"Defaults, cancelled");
    //(Yes: the page's own options alone)
    answer_next(QMessageBox::Yes);
    defaults->click();
    ReceiverSettings r=d.settings();
    CHECK(!r.fixed_loops&&(r.threads==0));
    CHECK(r.elevation_mask==15);
    CHECK((r.input=="lc29h")&&(r.lc29h_port=="/dev/ttyUSB7"));
    CHECK(r.rtk&&(r.rtk_user=="someone")&&(r.rtk_password=="secret")&&(r.rtk_mount=="AUCK00NZL0"));
    CHECK((r.obs_daily_on==s.obs_daily_on)&&(r.obs_daily==s.obs_daily));
    //(the Corrections page: RTK's options, never its login, mount or source)
    d.show_page(4);
    answer_next(QMessageBox::Yes);
    defaults->click();
    CHECK(!asked.contains("someone")&&!asked.contains("secret")&&!asked.contains("AUCK00NZL0"));
    CHECK(asked.contains("Fix within, one band: 20 km of the base to 10 km of the base"));
    r=d.settings();
    CHECK((r.rtk_user=="someone")&&(r.rtk_password=="secret")&&(r.rtk_mount=="AUCK00NZL0"));
    CHECK((r.rtk_max_km==10)&&(r.rtk_max_km2==15));
    CHECK((r.input=="lc29h")&&(r.lc29h_port=="/dev/ttyUSB7")&&(r.elevation_mask==15));
    //(the PPP page: the mask back to 10; the station (a folder of its own
    //here), the cache and the sources kept)
    const pppjob::Settings p0=ppp_now();
    d.show_page(SettingsDialog::PagePPP);
    answer_next(QMessageBox::Yes);
    defaults->click();
    CHECK(asked.contains("15")&&asked.contains("sources have their own"));
    CHECK(ok(d));
    const pppjob::Settings p1=ppp_now();
    CHECK(p1.mask==10.0);
    CHECK((p1.station_same==p0.station_same)&&(p1.station_dir==p0.station_dir)&&(p1.cache_dir==p0.cache_dir));
    CHECK(p1.cache_dir==cache);
    //(a page with its defaults already: said, nothing asked)
    {
        ReceiverSettings s2;
        s2.load();
        SettingsDialog d2(s2,{});
        QPushButton *def2=d2.findChild<QDialogButtonBox *>()->button(QDialogButtonBox::RestoreDefaults);
        d2.show_page(6);
        answer_next(QMessageBox::Ok);
        def2->click();
        CHECK(asked.contains("has its defaults already"));
    }
}

//(the antenna power, bias-T: on by default for the RSP and the RTL-SDR
//since 9 Dec, the GUI's default alone (the receiver's stays off, so
//--bias-t is on the command line); ticked in the window for settings never
//saved; settings saved with it off keep it off, through the window, OK and
//loaded again; the Input page's Defaults ticks it, asked first)
static void test_bias_t(const QString &cache)
{
    store({{"ppp/cache_dir",cache}});
    ReceiverSettings s;
    s.load();
    CHECK(s.bias_t&&s.rtl_bias_t);
    CHECK(s.args().mid(0,2)==QStringList({"--sdrplay","--bias-t"}));
    ReceiverSettings r=s;
    r.input="rtlsdr";
    CHECK(r.args().mid(0,2)==QStringList({"--rtlsdr","--bias-t"}));
    {
        SettingsDialog d(s,{});
        QCheckBox *rsp=d.findChild<QCheckBox *>("bias_t"),*rtl=d.findChild<QCheckBox *>("rtl_bias_t");
        CHECK(rsp&&rtl&&rsp->isChecked()&&rtl->isChecked());
        CHECK(ok(d));
    }
    {
        QSettings st;
        CHECK(st.value("run/bias_t").toBool()&&st.value("run/rtl_bias_t").toBool());
    }
    //(saved off, as a user had them: kept off)
    store({{"ppp/cache_dir",cache},{"run/bias_t",false},{"run/rtl_bias_t",false}});
    ReceiverSettings off;
    off.load();
    CHECK(!off.bias_t&&!off.rtl_bias_t&&!off.args().contains("--bias-t"));
    {
        SettingsDialog d(off,{});
        QCheckBox *rsp=d.findChild<QCheckBox *>("bias_t"),*rtl=d.findChild<QCheckBox *>("rtl_bias_t");
        CHECK(rsp&&rtl&&!rsp->isChecked()&&!rtl->isChecked());
        CHECK(!d.settings().args().contains("--bias-t"));
        CHECK(ok(d));
    }
    ReceiverSettings again;
    again.load();
    CHECK(!again.bias_t&&!again.rtl_bias_t);
    {
        QSettings st;
        CHECK(st.contains("run/bias_t")&&!st.value("run/bias_t").toBool()&&!st.value("run/rtl_bias_t").toBool());
    }
    //(the Input page's Defaults: ticked again)
    {
        SettingsDialog d(again,{});
        QPushButton *defaults=d.findChild<QDialogButtonBox *>()->button(QDialogButtonBox::RestoreDefaults);
        d.show_page(SettingsDialog::PageInput);
        answer_next(QMessageBox::Yes);
        defaults->click();
        CHECK(asked.contains("bias-T"));
        QCheckBox *rsp=d.findChild<QCheckBox *>("bias_t");
        CHECK(rsp&&rsp->isChecked());
        CHECK(d.settings().bias_t&&d.settings().rtl_bias_t);
    }
}

//(Settings, Map's "Also show local time" (the user, 9 Dec: "UTC is the
//standard"; "any local time should be in brackets"): off by default, UTC
//alone; its words name the local zone and say the brackets; its tooltip
//says the PPP tab's days and products are UTC's; ticked, OK saves it under
//its key and every time shown follows at once (TimeShown::changed, once);
//the Map page's Defaults turns it off again. A "Show times in" of local
//time saved before 9 Dec midday reads as ticked)
static void test_times_setting(const QString &cache)
{
    store({{"ppp/cache_dir",cache}});
    TimeShown::load();
    CHECK(!TimeShown::local_too()&&!MapSettings::load().local_too);
    ReceiverSettings s;
    s.load();
    //(the rule over the whole window, every page's words and tooltips
    //(timescan.h): every time and date followed by UTC, New Zealand's zone
    //only in the brackets after a UTC time; with local time shown and not.
    //Until 9 Dec 2026 afternoon the Map page's "ITRF2020 as at today (7 Dec
    //2026)" said a UTC day without UTC)
    {
        const QStringList zones{"NZDT","NZST","UTC+13","UTC+12"};
        TimeShown::set_local_zone(QTimeZone("Pacific/Auckland"));
        for(bool local:{false,true})
        {
            TimeShown::set_local_too(local);
            SettingsDialog d(s,{});
            int n=0;
            const QStringList bad=timescan::check(&d,zones,&n);
            for(const QString &b:bad)std::fprintf(stderr,"  time rule, Settings (local time %s): %s\n",local?"on":"off",qPrintable(b));
            CHECK(bad.isEmpty()&&(n>100));
            std::printf("the time rule over Settings (local time %s): %d texts read, %d breaks\n",local?"on":"off",n,(int)bad.size());
            //(and no cm: mm, or m (the user, 10 Dec 2026; unitscan.h))
            const QStringList cm=unitscan::check(&d,&n);
            for(const QString &b:cm)std::fprintf(stderr,"  a cm unit, Settings: %s\n",qPrintable(b));
            CHECK(cm.isEmpty()&&(n>100));
        }
        TimeShown::set_local_zone(QTimeZone());
        TimeShown::set_local_too(false);
    }
    {
        SettingsDialog d(s,{});
        QCheckBox *c=d.findChild<QCheckBox *>("map_local_too");
        CHECK(c);
        if(!c)return;
        CHECK(!c->isChecked()&&c->text().startsWith("Also show local time, in brackets after UTC (")&&
              c->toolTip().contains("PPP tab")&&c->toolTip().contains("UTC"));
        int changed=0;
        QObject::connect(TimeShown::shared(),&TimeShown::changed,&d,[&changed]{changed++;});
        c->setChecked(true);
        CHECK(ok(d));
        CHECK(TimeShown::local_too()&&(changed==1));
        CHECK(QSettings().value(TimeShown::key).toBool()&&MapSettings::load().local_too);
    }
    {
        ReceiverSettings again;
        again.load();
        SettingsDialog d(again,{});
        QCheckBox *c=d.findChild<QCheckBox *>("map_local_too");
        CHECK(c&&c->isChecked());
        QPushButton *defaults=d.findChild<QDialogButtonBox *>()->button(QDialogButtonBox::RestoreDefaults);
        d.show_page(SettingsDialog::PageMap);
        answer_next(QMessageBox::Yes);
        defaults->click();
        CHECK(asked.contains("Also show local time"));
        CHECK(c&&!c->isChecked());
        CHECK(ok(d));
        CHECK(!TimeShown::local_too()&&QSettings().contains(TimeShown::key)&&!QSettings().value(TimeShown::key).toBool());
    }
    //(the earlier choice of local time: ticked, and kept under the new key)
    {
        QSettings().remove(TimeShown::key);
        QSettings().setValue(TimeShown::old_key,"local");
        ReceiverSettings again;
        again.load();
        SettingsDialog d(again,{});
        QCheckBox *c=d.findChild<QCheckBox *>("map_local_too");
        CHECK(c&&c->isChecked());
        CHECK(ok(d));
        CHECK(TimeShown::local_too()&&QSettings().value(TimeShown::key).toBool()&&!QSettings().contains(TimeShown::old_key));
        TimeShown::set_local_too(false);
        QSettings().remove(TimeShown::key);
    }
}

//(Settings, Datums: "Download LINZ's datum files when needed" (9 Dec 2026),
//on by default; OK keeps it off; Defaults puts it back on, asked first)
static void test_datums_tick(const QString &cache)
{
    store({{"ppp/cache_dir",cache}});
    QSettings().remove("datums/auto_download");
    CHECK(DatumSettings::load().auto_download);
    ReceiverSettings s;
    s.load();
    {
        SettingsDialog d(s,{});
        QCheckBox *c=d.findChild<QCheckBox *>("datums_auto_download");
        CHECK(c);
        if(!c)return;
        CHECK(c->isChecked()&&(c->text()=="Download LINZ's datum files when needed")&&c->toolTip().contains("no key"));
        c->setChecked(false);
        CHECK(ok(d));
        CHECK(!DatumSettings::load().auto_download&&QSettings().contains("datums/auto_download"));
    }
    {
        SettingsDialog d(s,{});
        QCheckBox *c=d.findChild<QCheckBox *>("datums_auto_download");
        CHECK(c&&!c->isChecked());
        QPushButton *defaults=d.findChild<QDialogButtonBox *>()->button(QDialogButtonBox::RestoreDefaults);
        d.show_page(SettingsDialog::PageDatums);
        answer_next(QMessageBox::Yes);
        defaults->click();
        CHECK(asked.contains("Download LINZ's datum files when needed"));
        CHECK(c&&c->isChecked());
        CHECK(ok(d));
        CHECK(DatumSettings::load().auto_download);
    }
    std::printf("Settings, Datums: Download LINZ's datum files when needed, on by default, kept off by OK, on again by Defaults\n");
}

//(Settings, PPP's products: CODE's beside Wuhan's (the user, 9 Dec): its
//final right after Wuhan's, named; chosen, OK keeps it as the PPP set, and
//gnss_ppp is run with --set cod-fin, which it takes; CODE's sources (AIUB,
//IGN, Wuhan, ESA) in the built-in list gnss_ppp writes)
static void test_code_products(const QString &cache)
{
    store({{"ppp/cache_dir",cache}});
    ReceiverSettings s;
    s.load();
    SettingsDialog d(s,{});
    QComboBox *set=d.findChild<QComboBox *>("ppp_set");
    CHECK(set);
    if(!set)return;
    CHECK((set->itemData(0).toString()=="auto")&&(set->itemData(1).toString()=="cod-fin")&&(set->itemData(2).toString()=="wum-fin"));
    CHECK(set->itemText(1).startsWith("CODE final")&&set->itemText(2).startsWith("Wuhan final"));
    CHECK(set->itemData(1,Qt::ToolTipRole).toString().contains("Auto's first choice"));
    set->setCurrentIndex(1);
    CHECK(ok(d));
    CHECK(ppp_now().set=="cod-fin");
    const QStringList a=pppjob::run_args("day.rnx",cache,cache+"/results",ppp_now().set,true,true);
    const int i=a.indexOf("--set");
    CHECK((i>=0)&&(a.value(i+1)=="cod-fin"));
    CHECK(pppjob::set_plain_name("cod-fin")=="CODE final");
    int code_rules=0;
    //(kept while its rules are read)
    const gnss::Sources defaults=gnss::Sources::defaults();
    for(const gnss::SourceRule &r:defaults.rules())if(r.set=="cod-fin")code_rules++;
    CHECK(code_rules>=3);
}

//------------------------------------------------------------ Find devices

//(an NMEA sentence with its checksum)
static QByteArray nmea(const QByteArray &body)
{
    uchar x=0;
    for(char c:body)x^=(uchar)c;
    return "$"+body+"*"+QByteArray::number(x,16).toUpper().rightJustified(2,'0')+"\r\n";
}

//(an RTCM 3 frame: D3, the length, the message, CRC-24Q)
static QByteArray rtcm(const QByteArray &msg)
{
    QByteArray f;
    f+=(char)0xD3;
    f+=(char)((msg.size()>>8)&3);
    f+=(char)(msg.size()&0xff);
    f+=msg;
    quint32 crc=0;
    for(char c:f)
    {
        crc^=(quint32)(uchar)c<<16;
        for(int b=0;b<8;b++){crc<<=1;if(crc&0x1000000)crc^=0x1864CFB;}
    }
    f+=(char)((crc>>16)&0xff);
    f+=(char)((crc>>8)&0xff);
    f+=(char)(crc&0xff);
    return f;
}

//(an MSM7 GPS message's first bytes: its type, a mask of one satellite and
//the signals 1C (id 2) and, with l5, 5Q (id 23))
static QByteArray msm(int type,bool l5)
{
    QByteArray m(40,0);
    auto put=[&](int pos,int n,quint64 v){for(int i=0;i<n;i++)if((v>>(n-1-i))&1)m[(pos+i)/8]=(char)(m[(pos+i)/8]|(0x80>>((pos+i)%8)));};
    put(0,12,(quint64)type);
    put(73,64,1ull<<63);
    put(137,32,(1u<<(32-2))|(l5?(1u<<(32-23)):0u));
    return m;
}

//what an LC29H sends: GGA, RMC, GSV of L1 and L5 (NMEA 4.11's signal ids
//1 and 8), Quectel's PQTMEPE
static QByteArray lc29h_bytes()
{
    return nmea("GNGGA,083005.00,3636.17064,S,17450.06316,E,1,20,0.6,99.0,M,33.7,M,,")+
           nmea("GNRMC,083005.00,A,3636.17064,S,17450.06316,E,0.0,,091226,,,A,V")+
           nmea("GPGSV,1,1,02,07,45,120,44,08,30,200,40,1")+
           nmea("GPGSV,1,1,02,07,45,120,41,08,30,200,38,8")+
           nmea("PQTMEPE,2,1.000,1.000,2.000,1.414,2.449");
}

#ifdef Q_OS_LINUX
#include <atomic>
#include <cerrno>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <thread>
#include <unistd.h>

//a pseudo terminal: its master end the "module", its slave's name the
//port; FEED sent every 50 ms from AFTER_MS on, until it's gone. RAW: its
//port side raw from the start (set through the master), so what's sent
//before anything opens it isn't echoed back by the terminal itself; not
//raw, a terminal's defaults (echo on), for the probe to turn off
struct Pty
{
    int master=-1;
    QString name;
    std::thread feeder;
    std::atomic<bool> stop{false};
    explicit Pty(const QByteArray &feed=QByteArray(),int after_ms=0,bool raw=true)
    {
        master=posix_openpt(O_RDWR|O_NOCTTY|O_NONBLOCK);
        if((master<0)||(grantpt(master)!=0)||(unlockpt(master)!=0))return;
        name=QString::fromLocal8Bit(ptsname(master));
        termios t;
        if(raw&&(tcgetattr(master,&t)==0))
        {
            cfmakeraw(&t);
            tcsetattr(master,TCSANOW,&t);
        }
        if(feed.isEmpty())return;
        const int fd=master;
        feeder=std::thread([this,feed,after_ms,fd]
        {
            for(int t=0;(t<after_ms)&&!stop;t+=10)usleep(10000);
            while(!stop)
            {
                if(::write(fd,feed.constData(),feed.size())<0){}
                usleep(50000);
            }
        });
    }
    ~Pty()
    {
        stop=true;
        if(feeder.joinable())feeder.join();
        if(master>=0)::close(master);
    }
    //(what the port side sent back: nothing, if nothing was sent)
    QByteArray sent_back()
    {
        QByteArray b;
        char buf[4096];
        for(;;)
        {
            const ssize_t k=::read(master,buf,sizeof buf);
            if(k<=0)break;
            b.append(buf,(int)k);
        }
        return b;
    }
};
#endif

//Find devices (the user, 9 Dec): serial ports listened to, read only, for a
//GNSS module, and only when it's clicked. What's heard (NMEA, RTCM 3, an
//LC29H's L5 and Quectel's sentences); pseudo terminals as the ports (never
//a real one: the user's LC29H is on COM43 of their PC): an LC29H found at
//115200, nothing sent back; a silent one; one another process has open,
//one opened exclusively, one locked, the GUI's own receiver's: left alone;
//the Settings window probes nothing until Find devices, then says what it
//found and Use it fills in the LC29H's port and baud rate
static void test_find_devices(const QString &cache)
{
    using namespace serialprobe;
    //(what's heard)
    {
        Heard h=listen(lc29h_bytes());
        CHECK((h.nmea==5)&&h.dual&&(h.quectel==1)&&is_gnss(h)&&lc29h(h));
        CHECK(what(h).startsWith("an LC29H (NMEA, L1 and L5, Quectel's own sentences)"));
        //(L1 alone, a u-blox's say: GNSS, not an LC29H)
        h=listen(nmea("GNGGA,083005.00,3636.17064,S,17450.06316,E,1,08,1.0,99.0,M,33.7,M,,")+nmea("GPGSV,1,1,01,07,45,120,44,1"));
        CHECK(is_gnss(h)&&!lc29h(h)&&what(h).contains("not an LC29H"));
        //(a bad checksum isn't a sentence; noise isn't GNSS)
        QByteArray bad=nmea("GNGGA,1,2,3");
        bad[bad.size()-3]='0';
        bad[bad.size()-4]='0';
        CHECK(listen(bad+bad).nmea==0);
        CHECK(!is_gnss(listen(QByteArray(5000,'\x5a'))));
        //(RTCM 3: an MSM7 with L5, as the receiver sets an LC29H up; one
        //without; a broken CRC)
        h=listen(rtcm(msm(1077,true)));
        CHECK((h.rtcm==1)&&h.rtcm_l5&&lc29h(h));
        h=listen(rtcm(msm(1077,false))+rtcm(QByteArray("\x3e\xd0",2)));
        CHECK((h.rtcm==2)&&!h.rtcm_l5&&!lc29h(h));
        QByteArray broken=rtcm(msm(1077,true));
        broken[broken.size()-1]=(char)(broken[broken.size()-1]^1);
        CHECK(listen(broken).rtcm==0);
    }
#ifdef Q_OS_LINUX
    const int ms=400;
    const QList<int> rates=bauds();
    CHECK((rates.value(0)==115200)&&rates.contains(460800)&&rates.contains(9600));
    //an LC29H: found at the first baud rate, its words; nothing sent back.
    //(Its port a terminal's defaults, echo on: the probe makes it raw as it
    //opens it; the module sends only once it's open)
    {
        Pty m(lc29h_bytes(),800,false);
        CHECK(!m.name.isEmpty());
        const Port p=probe(m.name,rates,2000);
        CHECK(p.state=="found");
        CHECK(p.baud==115200);
        CHECK(p.text.startsWith("LC29H on "+m.name+" at 115200"));
        if(!p.text.startsWith("LC29H on "+m.name+" at 115200"))std::fprintf(stderr,"  said: %s\n",qPrintable(p.text));
        QThread::msleep(100);
        CHECK(m.sent_back().isEmpty());
    }
    //(an RTCM-only LC29H, as the receiver leaves one)
    {
        Pty m(rtcm(msm(1077,true))+rtcm(msm(1127,true)));
        const Port p=probe(m.name,rates,ms);
        CHECK((p.state=="found")&&p.text.startsWith("LC29H on "+m.name+" at 115200 (RTCM 3, L1 and L5)"));
    }
    //a silent port: said at once, after the first rate alone
    {
        Pty m;
        QElapsedTimer t;
        t.start();
        const Port p=probe(m.name,rates,ms);
        CHECK((p.state=="silent")&&p.text.contains("nothing heard"));
        CHECK(t.elapsed()<3*ms);
    }
    //another process has it open: left alone, never read
    {
        Pty m(lc29h_bytes());
        QProcess holder;
        holder.start("sh",{"-c","exec sleep 30 < "+m.name});
        CHECK(holder.waitForStarted(5000));
        QThread::msleep(300);
        QString why;
        CHECK(busy_elsewhere(m.name,&why)&&why.contains(QString::number(holder.processId())));
        const Port p=probe(m.name,rates,ms);
        CHECK((p.state=="busy")&&p.text.contains("in use by another program")&&p.text.contains("left alone"));
        holder.kill();
        holder.waitForFinished(5000);
    }
    //opened exclusively (TIOCEXCL, as gnss_receiver opens its port), and
    //locked (flock): both left alone
    {
        Pty m(lc29h_bytes());
        const int fd=::open(QFile::encodeName(m.name).constData(),O_RDONLY|O_NOCTTY|O_NONBLOCK);
        CHECK(fd>=0);
        if(fd>=0)
        {
            ::ioctl(fd,TIOCEXCL);
            const Port p=probe(m.name,rates,ms);
            CHECK((p.state=="busy")&&p.text.contains("left alone"));
            ::ioctl(fd,TIOCNXCL);
            CHECK(::flock(fd,LOCK_EX|LOCK_NB)==0);
            const Port q=probe(m.name,rates,ms);
            CHECK((q.state=="busy")&&q.text.contains("locked"));
            ::flock(fd,LOCK_UN);
            ::close(fd);
        }
    }
    //the GUI's own receiver's port: skipped, not even opened
    {
        Pty m(lc29h_bytes());
        const int before=probes_run();
        const QVector<Port> v=probe_all({m.name},{m.name},ms);
        CHECK((v.size()==1)&&(v[0].state=="skipped")&&v[0].text.contains("this GUI's receiver uses it"));
        CHECK(probes_run()==before);
    }
    //the Settings window: nothing probed by itself (opened, on the LC29H's
    //input, shown a while); Find devices then finds the LC29H, skips the
    //receiver's port, and Use it fills in the port and baud rate
    {
        Pty lc(lc29h_bytes()),quiet,receivers(lc29h_bytes());
        store({{"ppp/cache_dir",cache},{"run/input","lc29h"},{"run/lc29h_port",receivers.name}});
        ReceiverSettings s;
        s.load();
        const int before=probes_run();
        SettingsDialog d(s,{});
        d.show();
        {
            QEventLoop wait;
            QTimer::singleShot(1500,&wait,&QEventLoop::quit);
            wait.exec();
        }
        CHECK(probes_run()==before);
        CHECK(receivers.sent_back().isEmpty());
        d.port_lister=[&]{return QStringList{quiet.name,lc.name,receivers.name};};
        d.probe_ms=ms;
        d.set_ports_in_use({receivers.name});
        QPushButton *find=d.findChild<QPushButton *>("find_devices");
        QLabel *said=d.findChild<QLabel *>("found_devices");
        CHECK(find&&said);
        if(!find||!said)return;
        find->click();
        CHECK(probes_run()==before+2);
        const QVector<Port> &f=d.found_ports();
        CHECK((f.size()==3)&&(f.value(0).state=="silent")&&(f.value(1).state=="found")&&(f.value(2).state=="skipped"));
        CHECK(said->text().contains("LC29H on "+lc.name+" at 115200"));
        CHECK(said->text().contains("use:"+lc.name+"|115200"));
        std::printf("  Find devices said: %s\n",qPrintable(QString(said->text()).replace("<br>"," / ")));
        emit said->linkActivated("use:"+lc.name+"|115200");
        CHECK(d.settings().input=="lc29h");
        CHECK((d.settings().lc29h_port==lc.name)&&(d.settings().lc29h_baud==115200));
        CHECK(lc.sent_back().isEmpty()&&quiet.sent_back().isEmpty());
    }
#else
    (void)cache;
#endif
}

//(the PPP page's near-real-time window (8 Dec 2026): the default from
//ppp_limits.h shown, 0 to 24 h in half hours, and not stored; a choice
//saved through OK and loaded again, 0 included; back at the default the
//key goes (a later default reaches it); a stored value out of range, or
//not a number, is the default; Defaults puts it back)
static void test_predicted_hours(const QString &cache)
{
    store({{"ppp/cache_dir",cache}});
    ReceiverSettings s;
    s.load();
    auto box=[](SettingsDialog &d){return d.findChild<QDoubleSpinBox *>("ppp_predicted_hours");};
    const double def=gnss::ppp_nrt_predicted_hours_default;
    {
        SettingsDialog d(s,{});
        QDoubleSpinBox *h=box(d);
        CHECK(h);
        if(!h)return;
        CHECK(h->value()==def);
        CHECK((h->minimum()==0)&&(h->maximum()==24)&&(h->singleStep()==0.5));
        CHECK(h->toolTip().contains("PREDICTED")&&h->toolTip().contains("0: only the observed part"));
        h->setValue(1.5);
        CHECK(ok(d));
    }
    CHECK(ppp_now().predicted_hours==1.5);
    CHECK(QSettings().value("ppp/predicted_hours").toDouble()==1.5);
    {
        SettingsDialog d(s,{});
        QDoubleSpinBox *h=box(d);
        CHECK(h&&(h->value()==1.5));
        if(h)h->setValue(0);
        CHECK(ok(d));
    }
    CHECK(ppp_now().predicted_hours==0.0);
    CHECK(QSettings().contains("ppp/predicted_hours"));
    {
        SettingsDialog d(s,{});
        QDoubleSpinBox *h=box(d);
        CHECK(h&&(h->value()==0.0));
        if(h)h->setValue(def);
        CHECK(ok(d));
    }
    CHECK(!QSettings().contains("ppp/predicted_hours"));
    CHECK(ppp_now().predicted_hours==def);
    QSettings().setValue("ppp/predicted_hours",99.0);
    CHECK(ppp_now().predicted_hours==def);
    QSettings().setValue("ppp/predicted_hours","soon");
    CHECK(ppp_now().predicted_hours==def);
    //(Defaults on the PPP page: back to the default)
    QSettings().setValue("ppp/predicted_hours",6.0);
    {
        SettingsDialog d(s,{});
        QDoubleSpinBox *h=box(d);
        CHECK(h&&(h->value()==6.0));
        QPushButton *defaults=d.findChild<QDialogButtonBox *>()->button(QDialogButtonBox::RestoreDefaults);
        d.show_page(SettingsDialog::PagePPP);
        answer_next(QMessageBox::Yes);
        defaults->click();
        CHECK(h&&(h->value()==def));
        CHECK(ok(d));
    }
    CHECK(!QSettings().contains("ppp/predicted_hours"));
    std::printf("the PPP page's near-real-time window: default %.1f h, a choice saved and loaded (0 too), the default "
                "not stored, out of range read as the default, Defaults puts it back\n",def);
}

//(the daily-use additions: the pages' names as the errors give them; the
//Corrections page asks for LINZ's login by name and fits its note to the
//input; Turn them on ticks the daily files on the PPP page; the opt-in to
//process each finished day saved, off by default)
static void test_daily_use(const QString &cache)
{
    store({{"ppp/cache_dir",cache},{"run/rtk",true},{"run/rtk_mount","AUCK00NZL0"},{"run/input","lc29h"},{"run/lc29h_port","/dev/ttyUSB0"}});
    ReceiverSettings s;
    s.load();
    SettingsDialog d(s,{});
    //the pages, in the order the errors' words name them
    {
        //(the pages' list: the one that starts with Input, whatever its length,
        //so a page added to the window and not here fails the comparison)
        QListWidget *list=nullptr;
        for(QListWidget *l:d.findChildren<QListWidget *>())if((l->count()>0)&&(l->item(0)->text()=="Input"))list=l;
        CHECK(list);
        if(list)
        {
            QStringList names;
            for(int i=0;i<list->count();i++)names<<list->item(i)->text();
            check_list(names,starthelp::page_names(),"the Settings pages, as starthelp names them");
        }
        CHECK(starthelp::page_names().value(SettingsDialog::PageCorrections)=="Corrections");
        CHECK(starthelp::page_names().value(SettingsDialog::PageInput)=="Input");
        CHECK(starthelp::page_names().value(SettingsDialog::PageProgram)=="Program");
        CHECK(starthelp::page_names().value(SettingsDialog::PagePPP)=="PPP");
    }
    //LINZ's login asked for by name; the LC29H's note (two bands), Test the login there
    QLineEdit *user=nullptr;
    for(QLineEdit *e:d.findChildren<QLineEdit *>())if(e->placeholderText().contains("PositioNZ-RT user"))user=e;
    CHECK(user);
    bool linz_note=false,lc29h_note=false,test_button=false;
    for(QLabel *l:d.findChildren<QLabel *>())
    {
        if(l->text().contains("LINZ's caster needs a login of its own"))linz_note=true;
        if(l->text().contains("two bands")&&l->text().contains("L5"))lc29h_note=true;
    }
    for(QPushButton *b:d.findChildren<QPushButton *>())if(b->text()=="Test the login")test_button=true;
    CHECK(linz_note&&lc29h_note&&test_button);
    //(the problem line: LINZ's caster with no user)
    bool problem=false;
    for(QLabel *l:d.findChildren<QLabel *>())if(l->text().startsWith("LINZ's caster needs your PositioNZ-RT user"))problem=true;
    CHECK(problem);
    //Turn them on: the daily files ticked, on the PPP page; saved with OK,
    //with the opt-in (off by default) ticked too
    QCheckBox *daily=nullptr,*auto_process=nullptr;
    for(QCheckBox *c:d.findChildren<QCheckBox *>())
    {
        if(c->text().startsWith("Save one RINEX 3.05 file"))daily=c;
        if(c->text().startsWith("Process each day by itself"))auto_process=c;
    }
    CHECK(daily&&auto_process);
    if(!daily||!auto_process)return;
    CHECK(!daily->isChecked()&&!auto_process->isChecked());
    d.turn_on_daily_files();
    CHECK(daily->isChecked());
    auto_process->setChecked(true);
    //(a user, so OK's problem line is clear)
    user->setText("someone");
    CHECK(ok(d));
    CHECK(ppp_now().auto_process);
    ReceiverSettings after;
    after.load();
    CHECK(after.obs_daily_on);
    CHECK(after.args().contains("--obs-daily"));
}

//(the passwords at rest, 7 December's review: the settings file its
//owner's alone (0600) whatever wrote it first, and still so after QSettings
//writes it again; a plain password an older GUI saved loads as it was and,
//where it can be protected (Windows' DPAPI; here the tests' stand-in), is
//protected on that load, the plain one removed only once the protected one
//opens to the same text; a protected one that won't open falls back to a
//plain one beside it; a password typed into More options stays out of the
//log's command line)
static void test_passwords()
{
#ifndef Q_OS_WIN
    const QString f=QSettings().fileName();
    const QFileDevice::Permissions others=QFileDevice::ReadGroup|QFileDevice::WriteGroup|QFileDevice::ExeGroup|
                                          QFileDevice::ReadOther|QFileDevice::WriteOther|QFileDevice::ExeOther;
    auto owner_only=[&]{return !(QFile::permissions(f)&others)&&(QFile::permissions(f)&QFileDevice::ReadOwner);};
    {
        QSettings st;
        st.clear();
        st.setValue("map/source",1);
        st.sync();
    }
    QFile::setPermissions(f,QFileDevice::ReadOwner|QFileDevice::WriteOwner|QFileDevice::ReadGroup|QFileDevice::WriteGroup|QFileDevice::ReadOther);
    CHECK(!owner_only());
    ReceiverSettings::secure_settings_file();
    CHECK(owner_only());
    {
        QSettings st;
        st.setValue("plots/span",2);
        st.sync();
    }
    CHECK(owner_only());
    //(Linux's way: plain, in that file)
    qunsetenv("GNSS_GUI_TEST_PROTECT");
    store({{"run/rtk_password","linz pass"},{"run/ntrip_password","caster pass"},{"map/lds_key","lds-plain"}});
    ReceiverSettings p;
    p.load();
    CHECK((p.rtk_password=="linz pass")&&(p.ntrip_password=="caster pass"));
    CHECK(MapSettings::load().lds_key=="lds-plain");
    p.save();
    {
        QSettings st;
        CHECK(st.value("run/rtk_password").toString()=="linz pass");
        CHECK(!st.contains("run/rtk_password_protected"));
    }
    CHECK(owner_only());
#endif
    //(protected where it can be)
    qputenv("GNSS_GUI_TEST_PROTECT","1");
    store({{"run/rtk_password","linz pass"},{"run/ntrip_password","caster pass"},{"run/rtk_user","me"}});
    ReceiverSettings m;
    m.load();
    CHECK((m.rtk_password=="linz pass")&&(m.ntrip_password=="caster pass"));
    {
        QSettings st;
        CHECK(!st.contains("run/rtk_password")&&!st.contains("run/ntrip_password"));
        CHECK(st.contains("run/rtk_password_protected")&&st.contains("run/ntrip_password_protected"));
        CHECK(!st.value("run/rtk_password_protected").toString().contains("linz"));
        CHECK(st.value("run/rtk_user").toString()=="me");
    }
    ReceiverSettings again;
    again.load();
    CHECK((again.rtk_password=="linz pass")&&(again.ntrip_password=="caster pass"));
    again.rtk_password="new pass";
    again.save();
    {
        QSettings st;
        CHECK(!st.contains("run/rtk_password")&&st.contains("run/rtk_password_protected"));
    }
    ReceiverSettings third;
    third.load();
    CHECK(third.rtk_password=="new pass");
    third.rtk=true;
    third.ntrip=true;
    CHECK(third.environment().value("GNSS_NTRIP_PASSWORD")=="new pass");
    CHECK(third.environment().value("GNSS_NTRIP_CASTER_PASSWORD")=="caster pass");
    //(one that won't open (another account's): the plain one beside it)
    store({{"run/rtk_password_protected","bm90IG9uZQ=="},{"run/rtk_password","kept"}});
    ReceiverSettings broken;
    broken.load();
    CHECK(broken.rtk_password=="kept");
    //(the LINZ Data Service's API key (Settings, Map) the same way: a plain
    //one protected on load, a new one saved protected, an empty one gone)
    store({{"map/lds_key","lds-api-key-1"},{"map/datum","nzgd2000"}});
    MapSettings ms=MapSettings::load();
    CHECK(ms.lds_key=="lds-api-key-1");
    {
        QSettings st;
        CHECK(!st.contains("map/lds_key")&&st.contains("map/lds_key_protected"));
        CHECK(!st.value("map/lds_key_protected").toString().contains("lds-api"));
    }
    ms.lds_key="lds-api-key-2";
    ms.save();
    CHECK(MapSettings::load().lds_key=="lds-api-key-2");
    {
        QSettings st;
        CHECK(!st.contains("map/lds_key")&&st.contains("map/lds_key_protected"));
    }
    ms.lds_key.clear();
    ms.save();
    {
        QSettings st;
        CHECK(!st.contains("map/lds_key")&&!st.contains("map/lds_key_protected"));
    }
    qunsetenv("GNSS_GUI_TEST_PROTECT");
    CHECK(ReceiverSettings::redacted({"--sdrplay","--ntrip-user","me:secret","--x"})==
          QStringList({"--sdrplay","--ntrip-user","me:...","--x"}));
}

//(the Base station page, 7 December's review: the caster on every address
//as before (the port alone on the command line), this computer only, one
//address (an IPv6 one in brackets), Require a password; the warning while it
//has no password, gone once it has one)
static void test_caster_page(const QString &cache)
{
    store({{"run/ntrip",true},{"run/ntrip_port",2101},{"ppp/cache_dir",cache}});
    ReceiverSettings s;
    s.load();
    auto caster_arg=[](const QStringList &a)
    {
        const int i=a.indexOf("--ntrip-caster");
        return ((i>=0)&&(i+1<a.size()))?a[i+1]:QString();
    };
    auto warning=[](SettingsDialog &d)
    {
        for(QLabel *l:d.findChildren<QLabel *>())
            if(!l->isHidden()&&l->text().startsWith("No password:"))return l->text();
        return QString();
    };
    CHECK(caster_arg(s.args())=="2101");
    CHECK(!s.args().contains("--ntrip-require-password")&&s.caster_open());
    {
        SettingsDialog d(s,{});
        CHECK(warning(d).startsWith("No password: anyone who can reach port 2101"));
        check_list(d.settings().args(),s.args(),"the caster on every address through the window");
    }
    ReceiverSettings local=s;
    local.ntrip_listen="127.0.0.1";
    CHECK(caster_arg(local.args())=="127.0.0.1:2101");
    {
        SettingsDialog d(local,{});
        CHECK(warning(d).startsWith("No password: any program on this computer"));
        CHECK(d.settings().ntrip_listen=="127.0.0.1");
    }
    ReceiverSettings one=s;
    one.ntrip_listen="::1";
    CHECK(caster_arg(one.args())=="[::1]:2101");
    one.ntrip_listen="100.64.1.2";
    {
        SettingsDialog d(one,{});
        CHECK(d.settings().ntrip_listen=="100.64.1.2");
        CHECK(caster_arg(d.settings().args())=="100.64.1.2:2101");
        //(One address as NMEA over TCP's, the user 9 Dec: the same list of
        //this computer's addresses, editable, a typed one kept; one that
        //isn't this computer's said)
        QComboBox *cl=d.findChild<QComboBox*>("ntrip_listen");
        QComboBox *nl=d.findChild<QComboBox*>("nmea_tcp_listen");
        CHECK(cl&&nl&&cl->isEditable());
        if(cl&&nl)
        {
            CHECK(cl->count()==nl->count());
            for(int i=0;(i<cl->count())&&(i<nl->count());i++)CHECK(cl->itemData(i)==nl->itemData(i));
        }
        CHECK(warning(d).contains("100.64.1.2 isn't one of this computer's addresses now"));
    }
    ReceiverSettings locked=s;
    locked.ntrip_require_password=true;
    CHECK(locked.problem().contains("need a password"));
    locked.ntrip_user="u";
    locked.ntrip_password="p";
    CHECK(!locked.problem().contains("need a password")&&!locked.caster_open());
    CHECK(locked.args().contains("--ntrip-require-password"));
    {
        SettingsDialog d(locked,{});
        CHECK(warning(d).isEmpty());
        check_list(d.settings().args(),locked.args(),"the caster with a password, Require a password ticked, through the window");
    }
}

//(the compact radio link, 10 December: Base station's "Send corrections
//to a radio (compact, lossless)" and Corrections' "From our base's radio
//(compact)". Off at first, nothing on the command line. A base:
//--compact-out serial:PORT@BAUD and --compact-rate (a preset, or bytes a
//second), the base's MSM and position as for the caster; a rover:
//--compact-in serial:PORT@BAUD, no caster login in its environment. Never
//without a port, or the same port both ways. Through the window, its
//need-against-capacity line, and saved and loaded back)
static void test_radio_page(const QString &cache)
{
    store({{"ppp/cache_dir",cache}});
    ReceiverSettings s;
    s.load();
    auto after=[](const QStringList &a,const QString &k){const int i=a.indexOf(k);return ((i>=0)&&(i+1<a.size()))?a[i+1]:QString();};
    CHECK(!s.radio_out&&!s.args().contains("--compact-out")&&!s.args().contains("--compact-in"));
    ReceiverSettings base=s;
    base.radio_out=true;
    base.radio_out_port="/dev/ttyUSB0  usb-Silicon_Labs_CP2102";
    base.radio_rate="air-0.3k";
    base.rtcm_msm=7;
    base.base_from="typed";
    base.base="-36.85,174.76,35";
    QStringList ba=base.args();
    CHECK((after(ba,"--compact-out")=="serial:/dev/ttyUSB0@9600")&&(after(ba,"--compact-rate")=="air-0.3k"));
    CHECK((after(ba,"--rtcm-msm")=="7")&&(after(ba,"--base")=="-36.85,174.76,35")&&!ba.contains("--compact-eph"));
    CHECK(!base.problem().contains("Base station")&&!base.problem().contains("radio"));
    base.radio_rate="custom";
    base.radio_rate_bps=40;
    base.radio_eph=false;
    base.radio_out_baud=19200;
    ba=base.args();
    CHECK((after(ba,"--compact-rate")=="40")&&(after(ba,"--compact-eph")=="off")&&(after(ba,"--compact-out")=="serial:/dev/ttyUSB0@19200"));
    ReceiverSettings p=base;
    p.radio_out_port.clear();
    CHECK(p.problem().contains("radio's serial port"));
    ReceiverSettings rover=s;
    rover.rtk=true;
    rover.rtk_source="radio";
    rover.radio_in_port="COM5";
    rover.rtk_user="someone";
    rover.rtk_password="secret";
    const QStringList ra=rover.args();
    CHECK((after(ra,"--compact-in")=="serial:COM5@9600")&&!ra.contains("--ntrip-client")&&!ra.contains("--base-rtcm"));
    CHECK(!rover.environment().contains("GNSS_NTRIP_USER")&&!rover.problem().contains("Corrections")&&!rover.problem().contains("radio"));
    p=rover;
    p.radio_in_port.clear();
    CHECK(p.problem().contains("From our base's radio"));
    p=rover;
    p.radio_out=true;
    p.radio_out_port="COM5";
    CHECK(p.problem().contains("can't both send"));
    //(through the window: the boxes, the line, and back as set)
    {
        SettingsDialog d(base,{});
        QCheckBox *ro=d.findChild<QCheckBox*>("radio_out");
        QLabel *need=d.findChild<QLabel*>("radio_need");
        QComboBox *rate=d.findChild<QComboBox*>("radio_rate");
        CHECK(ro&&need&&rate&&ro->isChecked());
        if(need)CHECK(need->text().contains("needs about")&&need->text().contains("the link carries about 40 B/s"));
        if(rate)
        {
            rate->setCurrentIndex(rate->findData(QString("air-2.4k")));
            CHECK(need->text().contains("B/s for an epoch a second"));
        }
        CHECK(after(d.settings().args(),"--compact-rate")=="air-2.4k");
    }
    {
        SettingsDialog d(rover,{});
        QRadioButton *rr=d.findChild<QRadioButton*>("rtk_radio");
        CHECK(rr&&rr->isChecked());
        check_list(d.settings().args(),rover.args(),"corrections from our base's radio, through the window");
    }
    rover.save();
    ReceiverSettings back;
    back.load();
    CHECK((back.rtk_source=="radio")&&(back.radio_in_port=="COM5"));
}

//(the radio's source, 11 December: Base station, Radio, "Send:" this
//receiver's measurements (as before, and for settings from before it) or
//the corrections it's connected to, the Corrections page's caster's. With
//corrections: --compact-from corrections and that caster's --ntrip-client,
//with RTK or for this alone (--ntrip-relay-only, its datum chosen there);
//no base of our own (no --base, --rtcm-msm); its login in the environment;
//--compact-signals all only when ticked. Never with a recorded file or
//our base's radio for RTK, nor Send where the receiver is, nor without a
//mount point. Through the window: the combo shows the mount point, the
//need line speaks of the corrections, the caster's box is on with RTK
//off; saved and loaded back)
static void test_radio_corrections(const QString &cache)
{
    store({{"run/radio_out",true},{"run/radio_out_port","/dev/ttyUSB0"},{"run/radio_out_baud",57600},{"run/radio_rate","custom"},{"run/radio_rate_bps",100},
           {"run/rtk_mount","AUCK00NZL0"},{"run/rtk_user","someone"},{"ppp/cache_dir",cache}});
    ReceiverSettings s;
    s.load();
    s.rtk_password="secret";
    auto after=[](const QStringList &a,const QString &k){const int i=a.indexOf(k);return ((i>=0)&&(i+1<a.size()))?a[i+1]:QString();};
    //(settings from before 11 Dec: our base's, as they were)
    CHECK((s.radio_from=="base")&&!s.radio_corrections()&&s.base_on());
    QStringList a=s.args();
    CHECK(!a.contains("--compact-from")&&!a.contains("--ntrip-client")&&(after(a,"--compact-out")=="serial:/dev/ttyUSB0@57600")&&(after(a,"--compact-rate")=="100"));
    //(the corrections, RTK on: the client once, no relay-only, no base of ours)
    ReceiverSettings rover=s;
    rover.radio_from="corrections";
    rover.rtk=true;
    a=rover.args();
    CHECK(rover.radio_corrections()&&!rover.base_on());
    CHECK((after(a,"--compact-from")=="corrections")&&(after(a,"--compact-out")=="serial:/dev/ttyUSB0@57600")&&(after(a,"--compact-rate")=="100"));
    CHECK((after(a,"--ntrip-client")=="positionz-rt.linz.govt.nz:2101/AUCK00NZL0")&&(a.count("--ntrip-client")==1)&&!a.contains("--ntrip-relay-only"));
    CHECK(!a.contains("--base")&&!a.contains("--rtcm-msm")&&!a.contains("--compact-signals")&&!a.contains("--base-survey"));
    CHECK(rover.problem().isEmpty()||(!rover.problem().contains("Base station")&&!rover.problem().contains("Corrections")));
    CHECK(rover.environment().value("GNSS_NTRIP_USER")=="someone");
    //(RTK off: the client for the radio alone, the datum chosen there)
    ReceiverSettings relay=s;
    relay.radio_from="corrections";
    relay.rtk_datum="nzgd2000";
    a=relay.args();
    CHECK((after(a,"--compact-from")=="corrections")&&(after(a,"--ntrip-client")=="positionz-rt.linz.govt.nz:2101/AUCK00NZL0")&&a.contains("--ntrip-relay-only"));
    CHECK((after(a,"--base-datum")=="NZGD2000")&&!a.contains("--ntrip-relay-mount")&&!a.contains("--base")&&!a.contains("--rtk"));
    const QProcessEnvironment re=relay.environment();
    CHECK((re.value("GNSS_NTRIP_USER")=="someone")&&(re.value("GNSS_NTRIP_PASSWORD")=="secret")&&!a.join(' ').contains("secret"));
    CHECK(relay.problem().isEmpty()||(!relay.problem().contains("Base station")&&!relay.problem().contains("Corrections")));
    //(every signal, when ticked)
    ReceiverSettings every=relay;
    every.radio_all_signals=true;
    CHECK(after(every.args(),"--compact-signals")=="all");
    //(what it can't be)
    ReceiverSettings p=relay;
    p.rtk_mount.clear();
    CHECK(p.problem().contains("mount point (Corrections)"));
    p=rover;
    p.rtk_source="radio";
    p.radio_in_port="/dev/ttyUSB1";
    CHECK(p.problem().contains("The radio sends the corrections from an NTRIP caster"));
    p=relay;
    p.rtk_gga=true;
    CHECK(p.problem().contains("single base"));
    p=relay;
    p.rtk_user.clear();
    CHECK(p.problem().contains("PositioNZ-RT user name"));
    //(the radio off: nothing of it, whatever's chosen)
    p=relay;
    p.radio_out=false;
    CHECK(!p.args().contains("--compact-from")&&!p.args().contains("--ntrip-client"));
    //(through the window)
    {
        SettingsDialog d(relay,{});
        QComboBox *from=d.findChild<QComboBox*>("radio_from");
        QLabel *need=d.findChild<QLabel*>("radio_need");
        QCheckBox *all=d.findChild<QCheckBox*>("radio_all_signals");
        CHECK(from&&need&&all);
        if(from&&need&&all)
        {
            CHECK((from->currentData().toString()=="corrections")&&from->isEnabled()&&(from->itemText(1)=="The corrections it's connected to: AUCK00NZL0"));
            CHECK(from->itemText(0)=="This receiver's measurements (our base station)");
            CHECK(need->text().contains("The corrections from AUCK00NZL0")&&need->text().contains("226 B/s")&&need->text().contains("carries about 100 B/s")&&need->text().contains("an epoch every 10 s"));
            CHECK(all->isEnabled()&&!all->isChecked());
            check_list(d.settings().args(),relay.args(),"the radio sending the corrections, RTK off, through the window");
            //(the caster's box on, the RTK off)
            QComboBox *rd=d.findChild<QComboBox*>("rtk_datum");
            CHECK(rd&&rd->isEnabled());
            all->setChecked(true);
            CHECK(need->text().contains("391 B/s")&&(after(d.settings().args(),"--compact-signals")=="all"));
            all->setChecked(false);
            //(our base's again: the base's line)
            from->setCurrentIndex(0);
            CHECK(need->text().startsWith("This base")&&!d.settings().args().contains("--compact-from"));
            from->setCurrentIndex(1);
            CHECK(ok(d));
        }
    }
    ReceiverSettings back;
    back.load();
    CHECK((back.radio_from=="corrections")&&!back.radio_all_signals&&back.args().contains("--ntrip-relay-only")&&(after(back.args(),"--compact-from")=="corrections"));
    {
        SettingsDialog d(rover,{});
        check_list(d.settings().args(),rover.args(),"the radio sending the corrections, RTK on, through the window");
    }
}

//(the Base station page's relay, 10 December: "Also pass on the corrections
//from (Settings, Corrections)" as a mount point. Off at first, nothing on
//the command line. On with RTK: --ntrip-relay-mount, its name the
//corrections' mount point's unless typed, beside RTK's --ntrip-client.
//With corrections off: --ntrip-client for it alone (--ntrip-relay-only),
//the Corrections page's login in the environment and its datum chosen
//(--base-datum). Never with Send where the receiver is, a recorded file,
//the caster's own mount point's name, or LINZ without a login. Through the
//window, its tooltip on the terms of use, and saved and loaded back)
static void test_relay_page(const QString &cache)
{
    store({{"run/ntrip",true},{"run/ntrip_port",2101},{"run/ntrip_user","rov"},{"run/rtk_mount","AUCK00NZL0"},{"run/rtk_user","someone"},{"ppp/cache_dir",cache}});
    ReceiverSettings s;
    s.load();
    s.ntrip_password="rov pw";
    s.rtk_password="secret";
    CHECK(!s.ntrip_relay&&s.ntrip_relay_mount.isEmpty()&&!s.relay_on());
    CHECK(!s.args().contains("--ntrip-relay-mount")&&!s.args().contains("--ntrip-client")&&!s.environment().contains("GNSS_NTRIP_USER"));
    auto after=[](const QStringList &a,const QString &k){const int i=a.indexOf(k);return ((i>=0)&&(i+1<a.size()))?a[i+1]:QString();};
    //(with RTK: beside its client)
    ReceiverSettings rover=s;
    rover.rtk=true;
    rover.ntrip_relay=true;
    CHECK(rover.relay_on()&&(rover.relay_mount_name()=="AUCK00NZL0"));
    CHECK(after(rover.args(),"--ntrip-relay-mount")=="AUCK00NZL0");
    CHECK(after(rover.args(),"--ntrip-client")=="positionz-rt.linz.govt.nz:2101/AUCK00NZL0");
    CHECK(!rover.args().contains("--ntrip-relay-only")&&(rover.args().count("--ntrip-client")==1));
    CHECK(rover.problem().isEmpty()||!rover.problem().contains("Base station"));
    rover.ntrip_relay_mount="LINZ_AUCK";
    CHECK(after(rover.args(),"--ntrip-relay-mount")=="LINZ_AUCK");
    //(a base: the corrections off, the client for the relay alone)
    ReceiverSettings base=s;
    base.ntrip_relay=true;
    base.rtk_datum="nzgd2000";
    const QStringList ba=base.args();
    CHECK((after(ba,"--ntrip-relay-mount")=="AUCK00NZL0")&&(after(ba,"--ntrip-client")=="positionz-rt.linz.govt.nz:2101/AUCK00NZL0"));
    CHECK(ba.contains("--ntrip-relay-only")&&(after(ba,"--base-datum")=="NZGD2000"));
    CHECK(!ba.contains("--rtk")&&!ba.contains("--ntrip-gga")&&!ba.contains("--ntrip-record"));
    const QProcessEnvironment be=base.environment();
    CHECK((be.value("GNSS_NTRIP_USER")=="someone")&&(be.value("GNSS_NTRIP_PASSWORD")=="secret")&&(be.value("GNSS_NTRIP_CASTER_PASSWORD")=="rov pw"));
    //(nor the login on the command line)
    CHECK(!ba.join(' ').contains("secret")&&!ba.join(' ').contains("someone"));
    //(the caster off: no relay, whatever's ticked)
    ReceiverSettings off=base;
    off.ntrip=false;
    CHECK(!off.relay_on()&&!off.args().contains("--ntrip-relay-mount")&&!off.args().contains("--ntrip-client"));
    //(what it can't be)
    ReceiverSettings p=base;
    p.rtk_gga=true;
    CHECK(p.problem().contains("single base"));
    p=base;
    p.ntrip_relay_mount="GNSS";
    CHECK(p.problem().contains("mount point of their own"));
    p=base;
    p.ntrip_relay_mount="A B";
    CHECK(p.problem().contains("letters, digits"));
    p=base;
    p.rtk_source="file";
    CHECK(p.problem().contains("From an NTRIP caster"));
    p=base;
    p.rtk_user.clear();
    CHECK(p.problem().contains("PositioNZ-RT user name"));
    //(through the window: the box, its tooltip, the name; then saved)
    {
        SettingsDialog d(base,{});
        QCheckBox *rc=d.findChild<QCheckBox*>("ntrip_relay");
        QLineEdit *rm=d.findChild<QLineEdit*>("ntrip_relay_mount");
        CHECK(rc&&rm&&rc->isChecked()&&rc->isEnabled()&&rm->isEnabled());
        if(rc)CHECK(rc->text().startsWith("Also pass on the corrections from")&&rc->toolTip().contains("terms of use")&&rc->toolTip().contains("never passed on"));
        if(rm)CHECK(rm->text().isEmpty()&&(rm->placeholderText()=="AUCK00NZL0"));
        check_list(d.settings().args(),base.args(),"the relay with the corrections off, through the window");
        //(RTK off, the relay on: of the Corrections page's solution, only the
        //base's datum can be chosen, the datum the relay's 1029 announces;
        //the relay off, none; RTK on, all of it again)
        QComboBox *rd=d.findChild<QComboBox*>("rtk_datum");
        QCheckBox *fo=nullptr;
        for(QCheckBox *c:d.findChildren<QCheckBox*>())if(c->text().startsWith("Don't try to fix"))fo=c;
        CHECK(rd&&fo);
        if(rd&&fo&&rc)
        {
            CHECK(rd->isEnabled()&&!fo->isEnabled());
            CHECK(rd->toolTip().contains("the datum the passed-on stream announces to its clients"));
            rc->setChecked(false);
            CHECK(!rd->isEnabled()&&!fo->isEnabled());
            rc->setChecked(true);
            CHECK(rd->isEnabled()&&!fo->isEnabled());
            rd->setCurrentIndex(rd->findData("ITRF2014"));
            CHECK((after(d.settings().args(),"--base-datum")=="ITRF2014")&&d.settings().args().contains("--ntrip-relay-only"));
            rd->setCurrentIndex(rd->findData("NZGD2000"));
            QCheckBox *on=nullptr;
            for(QCheckBox *c:d.findChildren<QCheckBox*>())if(c->text().startsWith("Use a base station's corrections"))on=c;
            if(on)
            {
                on->setChecked(true);
                CHECK(rd->isEnabled()&&fo->isEnabled());
                on->setChecked(false);
                CHECK(rd->isEnabled()&&!fo->isEnabled());
            }
            else CHECK(on);
        }
        if(rm)rm->setText("LINZ_AUCK");
        CHECK(d.settings().ntrip_relay_mount=="LINZ_AUCK");
        CHECK(ok(d));
    }
    ReceiverSettings back;
    back.load();
    CHECK(back.ntrip_relay&&(back.ntrip_relay_mount=="LINZ_AUCK")&&(after(back.args(),"--ntrip-relay-mount")=="LINZ_AUCK")&&back.args().contains("--ntrip-relay-only"));
}

//(the Output page's NMEA over TCP, 8 December: off at first, nothing on the
//command line; on, the port alone (this computer only, no warning); every
//address as * (the warning); one address (an IPv6 one in brackets); the
//NMEA file's sentences only with a file; a port another server has said;
//all through the window and saved and loaded back)
static void test_nmea_tcp_page(const QString &cache)
{
    store({{"ppp/cache_dir",cache}});
    ReceiverSettings s;
    s.load();
    auto arg=[](const QStringList &a,const QString &k)
    {
        const int i=a.indexOf(k);
        return ((i>=0)&&(i+1<a.size()))?a[i+1]:QString();
    };
    auto warning=[](SettingsDialog &d)
    {
        for(QLabel *l:d.findChildren<QLabel *>())
            if(!l->isHidden()&&l->text().startsWith("No password (NMEA has none)"))return l->text();
        return QString();
    };
    CHECK(!s.nmea_tcp&&(s.nmea_tcp_port==10110)&&(s.nmea_tcp_listen=="127.0.0.1")&&!s.nmea_extra);
    CHECK(!s.args().contains("--nmea-tcp")&&!s.args().contains("--nmea-extra"));
    {
        SettingsDialog d(s,{});
        check_list(d.settings().args(),s.args(),"NMEA over TCP off through the window");
    }
    s.nmea_tcp=true;
    CHECK(arg(s.args(),"--nmea-tcp")=="10110");
    {
        SettingsDialog d(s,{});
        CHECK(warning(d).isEmpty());
        check_list(d.settings().args(),s.args(),"NMEA over TCP on this computer only through the window");
    }
    ReceiverSettings every=s;
    every.nmea_tcp_listen="*";
    CHECK(arg(every.args(),"--nmea-tcp")=="*:10110");
    {
        SettingsDialog d(every,{});
        CHECK(warning(d).startsWith("No password (NMEA has none): anyone who can reach port 10110 (the local network"));
        CHECK(d.settings().nmea_tcp_listen=="*");
        check_list(d.settings().args(),every.args(),"NMEA over TCP on every address through the window");
    }
    ReceiverSettings one=s;
    one.nmea_tcp_listen="fd7a:115c:a1e0::5";
    CHECK(arg(one.args(),"--nmea-tcp")=="[fd7a:115c:a1e0::5]:10110");
    one.nmea_tcp_listen="100.64.1.2";
    one.nmea_tcp_port=5000;
    {
        SettingsDialog d(one,{});
        CHECK(d.settings().nmea_tcp_listen=="100.64.1.2");
        CHECK(arg(d.settings().args(),"--nmea-tcp")=="100.64.1.2:5000");
        CHECK(warning(d).contains("on that address"));
    }
    //(the NMEA file's sentences: only with a file)
    ReceiverSettings x=s;
    x.nmea_extra=true;
    CHECK(!x.args().contains("--nmea-extra"));
    x.nmea="fix.nmea";
    CHECK(x.args().contains("--nmea-extra")&&(x.args().indexOf("--nmea-extra")==x.args().indexOf("--nmea")+2));
    {
        SettingsDialog d(x,{});
        CHECK(d.settings().nmea_extra);
        check_list(d.settings().args(),x.args(),"NMEA over TCP and the NMEA file's sentences through the window");
        CHECK(ok(d));
    }
    ReceiverSettings back;
    back.load();
    CHECK(back.nmea_tcp&&(back.nmea_tcp_port==10110)&&(back.nmea_tcp_listen=="127.0.0.1")&&back.nmea_extra&&(back.nmea=="fix.nmea"));
    //(a port another server has)
    ReceiverSettings clash=s;
    clash.ntrip=true;
    clash.ntrip_port=10110;
    CHECK(clash.problem().contains("can't both have port 10110"));
    clash.ntrip=false;
    clash.nmea_tcp_port=clash.port;
    CHECK(clash.problem().contains("the GUI talks to the receiver on it"));
    clash.nmea_tcp_port=10110;
    clash.nmea_tcp_listen="1.2.3.4 5.6.7.8";
    CHECK(clash.problem().contains("one address"));
}

//(One address's list, 8 December: sample addresses labelled (Tailscale for
//100.64.0.0/10, local network for the private ranges, otherwise the
//interface's name), IPv4 only, no loopback, each once, Tailscale's first;
//whether an address is this computer's)
static void test_listen_labels()
{
    auto label=[](const char *a,const char *n){return listen_label(QHostAddress(QString(a)),QString(n));};
    CHECK(label("100.101.102.103","tailscale0")=="Tailscale");
    CHECK(label("100.64.0.1","utun4")=="Tailscale");
    CHECK(label("100.127.255.254","Tailscale")=="Tailscale");
    CHECK(label("100.128.0.1","eth0")=="eth0");
    CHECK(label("100.63.255.255","eth0")=="eth0");
    CHECK(label("192.168.1.10","wlan0")=="local network");
    CHECK(label("10.0.0.5","Ethernet")=="local network");
    CHECK(label("172.16.0.1","docker0")=="local network");
    CHECK(label("172.31.255.1","br0")=="local network");
    CHECK(label("172.32.0.1","br0")=="br0");
    CHECK(label("203.0.113.5","Ethernet 2")=="Ethernet 2");
    CHECK(label("169.254.3.4","Wi-Fi")=="Wi-Fi");
    const QVector<QPair<QHostAddress,QString>> found={
        {QHostAddress("192.168.1.10"),"wlan0"},{QHostAddress("127.0.0.1"),"lo"},{QHostAddress("fe80::1"),"eth0"},
        {QHostAddress("203.0.113.5"),"Ethernet 2"},{QHostAddress("100.101.102.103"),"tailscale0"},
        {QHostAddress("fd7a:115c:a1e0::5"),"tailscale0"},{QHostAddress("192.168.1.10"),"wlan0"},{QHostAddress("10.0.0.5"),"eth0"}};
    const QVector<ListenChoice> c=listen_choices(found);
    QStringList got;
    for(const ListenChoice &x:c)got<<(x.address+"="+x.label);
    check_list(got,{"100.101.102.103=Tailscale","192.168.1.10=local network","203.0.113.5=Ethernet 2","10.0.0.5=local network"},
               "One address's choices from sample addresses");
    //(none of Tailscale's: as found)
    got.clear();
    for(const ListenChoice &x:listen_choices({{QHostAddress("10.0.0.5"),"eth0"},{QHostAddress("203.0.113.5"),"ppp0"}}))
        got<<(x.address+"="+x.label);
    check_list(got,{"10.0.0.5=local network","203.0.113.5=ppp0"},"One address's choices without Tailscale");
    CHECK(listen_choices({}).isEmpty());
    //(this computer's: loopback always; TEST-NET-1's never; a name can't be told)
    CHECK(is_this_computers("127.0.0.1")&&is_this_computers("::1")&&is_this_computers("[::1]"));
    CHECK(!is_this_computers("192.0.2.7")&&!is_this_computers("2001:db8::7"));
    CHECK(is_this_computers("myhost"));
    for(const ListenChoice &x:listen_choices(this_computers_addresses()))CHECK(is_this_computers(x.address));
}

//(One address's list in the window: this computer's addresses, Tailscale's
//first and suggested; a choice, a typed one and one that isn't this
//computer's saved and loaded back exactly as the address (the last warned
//of in the red note); 127.0.0.1, * and IPv6 as before)
static void test_listen_pick(const QString &cache)
{
    store({{"ppp/cache_dir",cache}});
    ReceiverSettings s;
    s.load();
    s.nmea_tcp=true;
    const QVector<ListenChoice> mine=listen_choices(this_computers_addresses());
    std::printf("this computer's addresses offered:");
    for(const ListenChoice &x:mine)std::printf(" %s (%s)",qPrintable(x.address),qPrintable(x.label));
    std::printf("\n");
    auto note_text=[](SettingsDialog &d)
    {
        for(QLabel *l:d.findChildren<QLabel *>())
            if(!l->isHidden()&&l->styleSheet().contains("#c62828")&&!l->text().isEmpty())return l->text();
        return QString();
    };
    {
        SettingsDialog d(s,{});
        QComboBox *list=d.findChild<QComboBox *>("nmea_tcp_listen");
        CHECK(list&&list->isEditable());
        if(!list)return;
        QStringList got,want;
        for(int i=0;i<list->count();i++)got<<(list->itemData(i).toString()+"|"+list->itemText(i));
        for(const ListenChoice &x:mine)want<<(x.address+"|"+x.address+" ("+x.label+")");
        check_list(got,want,"One address's list in the window");
        CHECK(!list->isEnabled()&&list->currentText().isEmpty());
        CHECK(d.settings().nmea_tcp_listen=="127.0.0.1");
        //(One address: Tailscale's suggested when there is one, else none)
        QComboBox *mode=nullptr;
        for(QComboBox *c:d.findChildren<QComboBox *>())if((c->count()==3)&&(c->itemText(2)=="One address:"))mode=c;
        CHECK(mode);
        if(!mode)return;
        mode->setCurrentIndex(2);
        CHECK(list->isEnabled());
        const bool ts=!mine.isEmpty()&&(mine[0].label=="Tailscale");
        CHECK(d.settings().nmea_tcp_listen==(ts?mine[0].address:QString("127.0.0.1")));
        CHECK(!note_text(d).contains("isn't one of"));
        //(each choice picked: its address alone saved)
        for(int i=0;i<list->count();i++)
        {
            list->setCurrentIndex(i);
            CHECK(d.settings().nmea_tcp_listen==mine[i].address);
        }
        //(typed: as typed, and warned of when it isn't this computer's)
        list->lineEdit()->setText(" 192.0.2.7 ");
        CHECK(d.settings().nmea_tcp_listen=="192.0.2.7");
        CHECK(note_text(d).contains("192.0.2.7 isn't one of this computer's addresses now")&&
              note_text(d).contains("the receiver couldn't listen there"));
        list->lineEdit()->clear();
        CHECK(d.settings().nmea_tcp_listen=="127.0.0.1");
        CHECK(!note_text(d).contains("isn't one of"));
    }
    //(saved and loaded back: each exactly as it was)
    QStringList cases={"127.0.0.1","*","fd7a:115c:a1e0::5","192.0.2.7","10.1.2.3"};
    for(const ListenChoice &x:mine)cases<<x.address;
    for(const QString &c:cases)
    {
        ReceiverSettings one=s;
        one.nmea_tcp_listen=c;
        {
            SettingsDialog d(one,{});
            CHECK(d.settings().nmea_tcp_listen==c);
            check_list(d.settings().args(),one.args(),"NMEA over TCP on "+c+" through the window");
            const bool warned=note_text(d).contains("isn't one of this computer's addresses now");
            const bool one_address=(c!="127.0.0.1")&&(c!="*");
            CHECK(warned==(one_address&&!is_this_computers(c)));
            if(c=="192.0.2.7")CHECK(note_text(d).contains("couldn't listen there"));
            if(!mine.isEmpty()&&(c==mine[0].address))
                CHECK(d.findChild<QComboBox *>("nmea_tcp_listen")->currentText()==mine[0].address+" ("+mine[0].label+")");
            CHECK(ok(d));
        }
        ReceiverSettings back;
        back.load();
        CHECK(back.nmea_tcp_listen==c);
        if(back.nmea_tcp_listen!=c)std::fprintf(stderr,"  saved %s, loaded %s\n",qPrintable(c),qPrintable(back.nmea_tcp_listen));
    }
}

//(the Tracking page's GPS and QZSS C/A half cycle options, the receiver core
//review's R5: off by default, so the default command line is as it was; each
//on the command line only when ticked, the bits' count held to 20..40;
//through the window, OK and loaded again; Defaults takes them off)
static void test_ca_half(const QString &cache)
{
    const QStringList opts={"--ca-half-reset","--ca-half-bits","--ca-half-tlm"};
    auto has_any=[&](const QStringList &a){for(const QString &o:opts)if(a.contains(o))return true;return false;};
    //(nothing saved: none of them, and the command line the one before them)
    store({{"ppp/cache_dir",cache}});
    ReceiverSettings s;
    s.load();
    CHECK(!s.ca_half_reset&&!s.ca_half_bits_on&&!s.ca_half_tlm&&(s.ca_half_bits==20));
    CHECK(!has_any(s.args()));
    const QString state=QDir::homePath()+"/.gnss_receiver";
    check_list(s.args(),QStringList{"--sdrplay","--bias-t","--search","all","--dynamics","walk","--state",state+"/sdrplay","--gui-port","7790","--quiet"},
               "the C/A half cycle options off: the default command line");
    //(each alone, where the tracking options go: before --threads and the GUI's own)
    auto with=[&](bool reset,bool bits_on,int bits,bool tlm){ReceiverSettings x;x.load();x.ca_half_reset=reset;x.ca_half_bits_on=bits_on;x.ca_half_bits=bits;x.ca_half_tlm=tlm;x.threads=2;return x;};
    const QStringList head={"--sdrplay","--bias-t","--search","all","--dynamics","walk","--state",state+"/sdrplay"};
    const QStringList tail={"--threads","2","--gui-port","7790","--quiet"};
    check_list(with(true,false,20,false).args(),head+QStringList{"--ca-half-reset"}+tail,"--ca-half-reset alone");
    check_list(with(false,true,20,false).args(),head+QStringList{"--ca-half-bits","20"}+tail,"--ca-half-bits 20 alone");
    check_list(with(false,true,33,false).args(),head+QStringList{"--ca-half-bits","33"}+tail,"--ca-half-bits 33");
    check_list(with(false,true,7,false).args(),head+QStringList{"--ca-half-bits","20"}+tail,"--ca-half-bits under 20 given as 20");
    check_list(with(false,true,99,false).args(),head+QStringList{"--ca-half-bits","40"}+tail,"--ca-half-bits over 40 given as 40");
    check_list(with(false,false,33,false).args(),head+tail,"a count kept with --ca-half-bits off: not on the command line");
    check_list(with(false,false,20,true).args(),head+QStringList{"--ca-half-tlm"}+tail,"--ca-half-tlm alone");
    check_list(with(true,true,25,true).args(),head+QStringList{"--ca-half-reset","--ca-half-bits","25","--ca-half-tlm"}+tail,"all three");
    //(the page: unticked, the count greyed at 20; ticking them makes the
    //command line; OK saves them under their keys; loaded again the same)
    {
        SettingsDialog d(s,{});
        QCheckBox *reset=nullptr,*bits_on=nullptr,*tlm=nullptr;
        for(QCheckBox *c:d.findChildren<QCheckBox *>())
        {
            if(c->text().startsWith("After a lost lock, its half cycle"))reset=c;
            if(c->text().startsWith("Its half cycle from predicted bits"))bits_on=c;
            if(c->text().startsWith("A TLM word the other way up"))tlm=c;
        }
        QSpinBox *bits=nullptr;
        for(QSpinBox *x:d.findChildren<QSpinBox *>())if(x->suffix()==" bits")bits=x;
        CHECK(reset&&bits_on&&tlm&&bits);
        if(!(reset&&bits_on&&tlm&&bits))return;
        CHECK(!reset->isChecked()&&!bits_on->isChecked()&&!tlm->isChecked());
        CHECK((bits->value()==20)&&!bits->isEnabled()&&(bits->minimum()==20)&&(bits->maximum()==40));
        CHECK(reset->toolTip().contains("--ca-half-reset")&&reset->toolTip().contains("Off by default until a live test"));
        CHECK(bits_on->toolTip().contains("--ca-half-bits")&&bits_on->toolTip().contains("Off by default until a live test"));
        CHECK(tlm->toolTip().contains("--ca-half-tlm")&&tlm->toolTip().contains("Off by default until a live test"));
        check_list(d.settings().args(),s.args(),"the C/A half cycle options off, through the window");
        bits_on->setChecked(true);
        CHECK(bits->isEnabled());
        bits->setValue(30);
        tlm->setChecked(true);
        const QStringList a=d.settings().args();
        CHECK(!a.contains("--ca-half-reset")&&a.contains("--ca-half-tlm"));
        const int i=a.indexOf("--ca-half-bits");
        CHECK((i>=0)&&(i+1<a.size())&&(a[i+1]=="30"));
        CHECK(ok(d));
    }
    {
        QSettings st;
        CHECK(!st.value("run/ca_half_reset").toBool()&&st.value("run/ca_half_bits_on").toBool()&&
              (st.value("run/ca_half_bits").toInt()==30)&&st.value("run/ca_half_tlm").toBool());
    }
    ReceiverSettings after;
    after.load();
    CHECK(!after.ca_half_reset&&after.ca_half_bits_on&&(after.ca_half_bits==30)&&after.ca_half_tlm);
    {
        SettingsDialog d(after,{});
        check_list(d.settings().args(),after.args(),"the C/A half cycle options on, through the window again");
        //(Defaults on the Tracking page: asked with them listed, then off)
        QPushButton *defaults=d.findChild<QDialogButtonBox *>()->button(QDialogButtonBox::RestoreDefaults);
        d.show_page(6);
        answer_next(QMessageBox::Yes);
        defaults->click();
        CHECK(asked.contains("Its half cycle from predicted bits")&&asked.contains("A TLM word the other way up"));
        const ReceiverSettings r=d.settings();
        CHECK(!r.ca_half_reset&&!r.ca_half_bits_on&&!r.ca_half_tlm&&(r.ca_half_bits==20));
        CHECK(!has_any(r.args()));
    }
}

//the Map page's default datum (the user, 9 Dec): Automatic first and the
//default, named with what it chooses here; the note under it saying what
//and why (as chosen, or as it would choose); another chosen is saved; the
//map's view before a fix (Sydney: the Australian plate's frame); Defaults
//back to Automatic
static void test_map_automatic(const QString &cache)
{
    store({{"ppp/cache_dir",cache}});
    {
        ReceiverSettings s;
        s.load();
        SettingsDialog d(s,{});
        QComboBox *c=d.findChild<QComboBox *>("map_datum");
        QLabel *n=d.findChild<QLabel *>("map_auto_note");
        CHECK(c&&n);
        if(!c||!n)return;
        CHECK(c->itemData(0).toString()=="auto");
        CHECK(c->currentData().toString()=="auto");
        CHECK(c->itemText(0)=="Automatic: the local datum where the receiver is (here NZGD2000)");
        CHECK(n->text().startsWith("Automatic chooses <b>NZGD2000</b> here: where the receiver is isn't known yet"));
        c->setCurrentIndex(c->findData("wgs84"));
        CHECK(n->text().startsWith("Automatic would choose <b>NZGD2000</b> here"));
        CHECK(ok(d));
        CHECK(MapSettings::load().datum=="wgs84");
    }
    {
        //(no fix, the map's view in Sydney, Web Mercator's world 256 across)
        const double lat=-33.8688,lon=151.2093;
        QSettings st;
        st.setValue("map/cx",(lon+180.0)/360.0*256.0);
        st.setValue("map/cy",(0.5-std::log(std::tan(M_PI/4+lat*M_PI/360.0))/(2*M_PI))*256.0);
        ReceiverSettings s;
        s.load();
        SettingsDialog d(s,{});
        QComboBox *c=d.findChild<QComboBox *>("map_datum");
        QLabel *n=d.findChild<QLabel *>("map_auto_note");
        QDialogButtonBox *bb=d.findChild<QDialogButtonBox *>();
        CHECK(c&&n&&bb);
        if(!c||!n||!bb)return;
        CHECK(c->currentData().toString()=="wgs84");
        CHECK(c->itemText(0)=="Automatic: the local datum where the receiver is (here ITRF2020 fixed to the Australian plate (2020.0))");
        CHECK(n->text().contains("the map's view (no fix yet) is in Australia, on the Australian plate's stable interior"));
        //(Defaults: Automatic again)
        d.show_page(SettingsDialog::PageMap);
        answer_next(QMessageBox::Yes);
        bb->button(QDialogButtonBox::RestoreDefaults)->click();
        CHECK(c->currentData().toString()=="auto");
        CHECK(n->text().startsWith("Automatic chooses <b>ITRF2020 fixed to the Australian plate (2020.0)</b> here"));
        CHECK(ok(d));
        CHECK(MapSettings::load().datum=="auto");
        st.remove("map/cx");
        st.remove("map/cy");
    }
    std::printf("the Map page: Automatic first and the default, what it chooses here and why said, another kept, Defaults back to it: ok\n");
}

//(the base's datum, 9 Dec. Corrections: The base's datum, Automatic by
//default (nothing passed: LINZ's NZGD2000 or what the base announces), one
//chosen as --base-datum. Base station: where the antenna is, a survey point
//(the user: "you should just select one of the survey points, and it's
//already got the datum of each"), its position and its own datum as
//--base and --base-datum-out, kept by id so an edit of the point follows;
//one gone or without a height said; typed with its datum beside it (as
//measured: none passed); surveyed, none passed (the receiver says its own
//fixes', WGS84); settings from before 9 Dec as they were, a typed
//position that's exactly a point's taken as that point.
//GNSS_SETTINGS_SHOTS=DIR: the pages as pictures)
static void test_base_datum(const QString &cache)
{
    struct Pt {QString id,name,text,datum;bool height;};
    QVector<Pt> pts={{"p1","Roof base","-36.848500000,174.762200000,16.250msl","NZGD2000",true},
                     {"p2","Garden (fix)","-36.848600000,174.762300000,13.100msl","WGS84",true},
                     {"p3","Dropped pin","-36.849000000,174.763000000,0msl","NZGD2000",false},
                     {"p4","Against GeoNet","-36.850000000,174.764000000,20.000msl","",true}};
    ReceiverSettings::point_lookup=[&pts](const QString &id,ReceiverSettings::BasePoint &b)
    {
        for(const Pt &p:pts)
            if(p.id==id)
            {
                b.text=p.text;
                b.datum=p.datum;
                b.name=p.name;
                b.has_height=p.height;
                return true;
            }
        return false;
    };
    auto places=[&pts]
    {
        QVector<SettingsDialog::Place> v;
        for(const Pt &p:pts)
        {
            SettingsDialog::Place q;
            q.name=p.name;
            q.text=p.text;
            q.about="RTK fixed, "+(p.datum.isEmpty()?QString("the base's"):p.datum);
            q.has_height=p.height;
            q.reference=(p.id=="p1");
            q.id=p.id;
            q.datum=p.datum;
            v.push_back(q);
        }
        return v;
    };
    auto value=[](const QStringList &a,const QString &k)
    {
        const int i=a.indexOf(k);
        return ((i>=0)&&(i+1<a.size()))?a[i+1]:QString();
    };
    const QString shots=qEnvironmentVariable("GNSS_SETTINGS_SHOTS");
    auto shoot=[&shots](SettingsDialog &d,int page,const QString &name)
    {
        if(shots.isEmpty())return;
        d.resize(1000,1000);
        d.show_page(page);
        d.show();
        QApplication::processEvents();
        d.grab().save(QDir(shots).filePath(name));
    };
    //(the survey points' list as it drops down)
    auto shoot_list=[&shots](QComboBox *c,const QString &name)
    {
        if(shots.isEmpty())return;
        c->showPopup();
        QApplication::processEvents();
        c->view()->window()->grab().save(QDir(shots).filePath(name));
        c->hidePopup();
    };
    //Corrections: Automatic passes nothing; NZGD2000 chosen: --base-datum
    store({{"run/rtk",true},{"run/rtk_mount","AUCK00NZL0"},{"ppp/cache_dir",cache}});
    {
        ReceiverSettings s;
        s.load();
        CHECK((s.rtk_datum=="auto")&&!s.args().contains("--base-datum"));
        SettingsDialog d(s,{});
        QComboBox *c=d.findChild<QComboBox *>("rtk_datum");
        CHECK(c);
        if(!c)return;
        CHECK((c->itemText(0)=="Automatic")&&(c->currentData().toString()=="auto"));
        QStringList names;
        for(int i=0;i<c->count();i++)names<<c->itemData(i).toString();
        check_list(names,{"auto","NZGD2000","WGS84","ITRF2014","ITRF2008","ITRF2005","ITRF2000"},"Corrections: the base's datum's choices");
        CHECK(c->itemText(c->findData("WGS84"))=="WGS84 now / ITRF2020");
        check_list(d.settings().args(),s.args(),"Corrections: Automatic through the window");
        c->setCurrentIndex(c->findData("NZGD2000"));
        CHECK(value(d.settings().args(),"--base-datum")=="NZGD2000");
        shoot(d,4,"settings_corrections_datum.png");
        CHECK(ok(d));
    }
    {
        ReceiverSettings s;
        s.load();
        CHECK((s.rtk_datum=="NZGD2000")&&(value(s.args(),"--base-datum")=="NZGD2000"));
        s.rtk=false;
        CHECK(!s.args().contains("--base-datum"));
    }
    //Base station: the survey points listed with their datums; one chosen
    store({{"run/ntrip",true},{"ppp/cache_dir",cache}});
    {
        ReceiverSettings s;
        s.load();
        CHECK(!s.args().contains("--base")&&!s.args().contains("--base-datum-out"));
        SettingsDialog d(s,places());
        QComboBox *bp=d.findChild<QComboBox *>("base_point");
        QComboBox *bd=d.findChild<QComboBox *>("base_datum");
        QRadioButton *from_point=d.findChild<QRadioButton *>("base_from_point");
        QRadioButton *typed=d.findChild<QRadioButton *>("base_typed");
        QRadioButton *surveyed=d.findChild<QRadioButton *>("base_surveyed");
        QLabel *note=d.findChild<QLabel *>("base_datum_note");
        QLineEdit *base=d.findChild<QLineEdit *>("base");
        CHECK(bp&&bd&&from_point&&typed&&surveyed&&note&&base);
        if(!bp||!bd||!from_point||!typed||!surveyed||!note||!base)return;
        CHECK(surveyed->isChecked()&&(bp->count()==4)&&(bp->currentIndex()<0));
        CHECK(bp->itemText(0)==QString::fromUtf8("Roof base — NZGD2000"));
        CHECK(bp->itemText(bp->findData("p2"))==QString::fromUtf8("Garden (fix) — WGS84"));
        CHECK(bp->itemText(bp->findData("p4"))==QString::fromUtf8("Against GeoNet — its datum not known"));
        //(one without a height can't be chosen)
        if(QStandardItemModel *mo=qobject_cast<QStandardItemModel *>(bp->model()))CHECK(!mo->item(bp->findData("p3"))->isEnabled());
        CHECK(note->text().contains("Surveyed from the receiver's own fixes: rovers are told <b>WGS84</b>"));
        from_point->setChecked(true);
        shoot(d,5,"settings_base_picker.png");
        shoot_list(bp,"settings_base_point_list.png");
        bp->setCurrentIndex(bp->findData("p1"));
        QStringList a=d.settings().args();
        CHECK((value(a,"--base")=="-36.848500000,174.762200000,16.250msl")&&(value(a,"--base-datum-out")=="NZGD2000"));
        CHECK(note->text().contains("The base's datum: <b>NZGD2000</b>, the point's own: rovers are told it (--base-datum-out NZGD2000)"));
        shoot(d,5,"settings_base_point.png");
        CHECK(ok(d));
    }
    {
        ReceiverSettings s;
        s.load();
        CHECK((s.base_from=="point")&&(s.base_point=="p1")&&(s.base_point_name=="Roof base"));
        QStringList a=s.args();
        CHECK((value(a,"--base")=="-36.848500000,174.762200000,16.250msl")&&(value(a,"--base-datum-out")=="NZGD2000"));
        //(the point edited: the receiver gets it as it is now)
        pts[0].text="-36.848501000,174.762201000,16.300msl";
        CHECK(value(s.args(),"--base")=="-36.848501000,174.762201000,16.300msl");
        {
            //(nothing said of the base: another page's may be, here)
            const QString pr=s.problem();
            CHECK(!pr.contains("(Base station)"));
            if(!pr.isEmpty())std::printf("  (the test's settings say, not of the base: %s)\n",qPrintable(pr));
        }
        //(a point whose datum isn't known: its position alone)
        s.base_point="p4";
        a=s.args();
        CHECK((value(a,"--base")=="-36.850000000,174.764000000,20.000msl")&&!a.contains("--base-datum-out"));
        //(one without a height, one gone: said, and not passed)
        s.base_point="p3";
        CHECK(s.problem().contains("has no height")&&!s.args().contains("--base"));
        s.base_point="p1";
        s.base_point_name="Roof base";
        pts.remove(0);
        CHECK(s.problem().contains("\"Roof base\" isn't in the survey points now")&&!s.args().contains("--base"));
        SettingsDialog d(s,places());
        QComboBox *bp=d.findChild<QComboBox *>("base_point");
        CHECK(bp&&(bp->currentData().toString()=="p1")&&bp->currentText().contains("not in the survey points now"));
        CHECK(d.settings().base_point=="p1");
        pts.insert(0,Pt{"p1","Roof base","-36.848500000,174.762200000,16.250msl","NZGD2000",true});
    }
    //(typed: its datum beside it, as measured by default)
    {
        ReceiverSettings s;
        s.load();
        s.base_from="typed";
        s.base="-37.1,175.1,30";
        QStringList a=s.args();
        CHECK((value(a,"--base")=="-37.1,175.1,30")&&!a.contains("--base-datum-out"));
        SettingsDialog d(s,places());
        QComboBox *bd=d.findChild<QComboBox *>("base_datum");
        QLabel *note=d.findChild<QLabel *>("base_datum_note");
        CHECK(bd&&note&&d.findChild<QRadioButton *>("base_typed")->isChecked());
        if(!bd||!note)return;
        CHECK((bd->currentIndex()==0)&&(bd->currentText()=="As measured: not known"));
        CHECK(note->text().startsWith("As measured: the typed position's datum isn't known"));
        bd->setCurrentIndex(bd->findData("WGS84"));
        a=d.settings().args();
        CHECK((value(a,"--base")=="-37.1,175.1,30")&&(value(a,"--base-datum-out")=="WGS84"));
        shoot(d,5,"settings_base_typed.png");
        CHECK(ok(d));
        ReceiverSettings r;
        r.load();
        CHECK((r.base_from=="typed")&&(r.base_datum=="WGS84")&&(value(r.args(),"--base-datum-out")=="WGS84"));
    }
    //(surveyed: nothing passed, its own RTK against LINZ or not: the
    //receiver says its own fixes' datum, WGS84 now, itself)
    {
        ReceiverSettings s;
        s.ntrip=true;
        s.base_from="survey";
        s.base="-37.1,175.1,30";
        CHECK(!s.args().contains("--base")&&!s.args().contains("--base-datum-out"));
        s.rtk=true;
        s.rtk_mount="AUCK00NZL0";
        CHECK(!s.args().contains("--base")&&!s.args().contains("--base-datum-out"));
        s.rtk_datum="ITRF2014";
        CHECK(!s.args().contains("--base-datum-out")&&(value(s.args(),"--base-datum")=="ITRF2014"));
        s.rtk_datum="auto";
        SettingsDialog d(s,places());
        QLabel *note=d.findChild<QLabel *>("base_datum_note");
        CHECK(note&&note->text().contains("Surveyed from the receiver's own fixes: rovers are told <b>WGS84</b> (the receiver's own fixes)"));
        CHECK(!d.settings().args().contains("--base-datum-out"));
        shoot(d,5,"settings_base_surveyed.png");
    }
    //(settings from before 9 Dec: a typed position, no base_from: the command
    //line as it was; one that's exactly a point's: that point in the window)
    store({{"run/ntrip",true},{"run/base","-36.848500000,174.762200000,16.250msl"},{"ppp/cache_dir",cache}});
    {
        ReceiverSettings s;
        s.load();
        QStringList a=s.args();
        CHECK(s.base_from.isEmpty()&&(value(a,"--base")=="-36.848500000,174.762200000,16.250msl")&&!a.contains("--base-datum-out"));
        {
            SettingsDialog d(s,{});
            check_list(d.settings().args(),a,"a typed base from before 9 Dec, through the window");
            CHECK(d.findChild<QRadioButton *>("base_typed")->isChecked());
        }
        SettingsDialog d(s,places());
        CHECK(d.findChild<QRadioButton *>("base_from_point")->isChecked());
        a=d.settings().args();
        CHECK((value(a,"--base")=="-36.848500000,174.762200000,16.250msl")&&(value(a,"--base-datum-out")=="NZGD2000"));
        CHECK(d.settings().base_point=="p1");
    }
    ReceiverSettings::point_lookup=nullptr;
    std::printf("the base's datum: Corrections' choice (--base-datum), Base station's survey point with its datum "
                "(--base, --base-datum-out), typed with its datum, surveyed, old settings: ok\n");
}

int main(int argc,char *argv[])
{
    if(qEnvironmentVariableIsEmpty("QT_QPA_PLATFORM"))qputenv("QT_QPA_PLATFORM","offscreen");
    QApplication app(argc,argv);
    //(the settings in a test folder's INI file, never the user's; Qt's
    //other folders its test ones)
    QTemporaryDir dir;
    if(!dir.isValid())
    {
        std::fprintf(stderr,"gnss_gui_settings_tests: no temporary folder\n");
        return 1;
    }
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,dir.path());
    QStandardPaths::setTestModeEnabled(true);
    QCoreApplication::setOrganizationName("gnss_receiver_tests");
    QCoreApplication::setApplicationName("gnss_gui_settings_tests");
    //(a message box the window shows (an error on OK) would wait for a
    //click: closed, and a failure; one a test waits for (answer_next) is
    //answered instead)
    QTimer guard;
    guard.setInterval(100);
    QObject::connect(&guard,&QTimer::timeout,[]
    {
        if(answer_pending())return;
        if(QWidget *m=QApplication::activeModalWidget())
        {
            std::fprintf(stderr,"FAIL: the window asked: %s\n",qPrintable(m->windowTitle()));
            ++failures;
            m->close();
        }
    });
    guard.start();
    const QString cache=QDir(dir.path()).filePath("cache");
    test_old_settings(cache);
    test_interval(cache);
    test_pages(cache);
    test_daily_use(cache);
    test_predicted_hours(cache);
    test_passwords();
    test_caster_page(cache);
    test_relay_page(cache);
    test_radio_page(cache);
    test_radio_corrections(cache);
    test_nmea_tcp_page(cache);
    test_listen_labels();
    test_listen_pick(cache);
    test_max_km(cache);
    test_ca_half(cache);
    test_map_automatic(cache);
    test_bias_t(cache);
    test_times_setting(cache);
    test_datums_tick(cache);
    test_find_devices(cache);
    test_code_products(cache);
    test_base_datum(cache);
    if(failures)
    {
        std::fprintf(stderr,"gnss_gui_settings_tests: %d check(s) FAILED\n",failures);
        return 1;
    }
    std::printf("gnss_gui_settings_tests: all checks passed\n");
    return 0;
}
